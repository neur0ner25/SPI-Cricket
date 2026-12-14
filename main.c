/**
 * Copyright (C) 2021, Mate Kukri <km@mkukri.xyz>
 * Based on "pico-serprog" by Thomas Roth <code@stacksmashing.net>
 * 
 * Licensed under GPLv3
 *
 * Also based on stm32-vserprog:
 *  https://github.com/dword1511/stm32-vserprog
 * 
 */

#include "pico/stdlib.h"
#include "pico/time.h"
#include "hardware/clocks.h"
#include "hardware/spi.h"
#include "hardware/watchdog.h"
#ifdef PICO_DEFAULT_WS2812_PIN
#include "hardware/pio.h"
#include "ws2812.pio.h"
#endif
#include "tusb.h"
#include "serprog.h"

#define CDC_ITF     0           // USB CDC interface no

#define SPI_IF      spi0        // Which PL022 to use
#define SPI_BAUD    10000000    // Default baudrate (10 MHz)
#define SPI_CS      5
#define SPI_MISO    4
#define SPI_MOSI    3
#define SPI_SCK     2
#define SPI_BUF_SIZE 4096
#define SPI_CHUNK_SIZE 256
#define SPI_MAX_XFER_LEN 65536u
#define IO_TIMEOUT_MS 2000
#define PINS_IDLE_TIMEOUT_MS 3000
#define WATCHDOG_TIMEOUT_MS 3000

static uint8_t spi_buf[SPI_BUF_SIZE];
static bool spi_enabled = false;
static absolute_time_t spi_idle_deadline;
static volatile bool spi_off_requested = false;
static volatile bool session_aborted = false;
static bool cdc_dtr_seen = false;

#ifdef PICO_DEFAULT_WS2812_PIN
static PIO led_pio = pio0;
static uint led_sm = 0;
static bool led_initialized = false;
static bool led_target = false;
static bool led_rendered = false;
static absolute_time_t led_next_update;

static void status_led_poll(void)
{
    if (!led_initialized || led_rendered == led_target) {
        return;
    }
    if (!time_reached(led_next_update) || pio_sm_is_tx_fifo_full(led_pio, led_sm)) {
        return;
    }

    // Use blue channel (lowest byte in both GRB and RGB WS2812 variants)
    uint32_t pixel = led_target ? 0x000020u : 0x000000u;
    pio_sm_put(led_pio, led_sm, pixel << 8u);
    led_rendered = led_target;
    led_next_update = make_timeout_time_us(350);
}

static void status_led_init(void)
{
    int sm = pio_claim_unused_sm(led_pio, false);
    if (sm < 0 || !pio_can_add_program(led_pio, &ws2812_program)) {
        return;
    }

    led_sm = (uint) sm;
    uint offset = pio_add_program(led_pio, &ws2812_program);
    ws2812_program_init(led_pio, led_sm, offset, PICO_DEFAULT_WS2812_PIN, 800000.0f);
    sleep_us(350);

    pio_sm_put(led_pio, led_sm, 0);
    led_initialized = true;
    led_target = false;
    led_rendered = false;
    led_next_update = make_timeout_time_us(350);
}

static void status_led_set(bool active)
{
    led_target = active;
    status_led_poll();
}
#elif defined(PICO_DEFAULT_LED_PIN)
static void status_led_poll(void)
{
}

static void status_led_init(void)
{
    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_put(PICO_DEFAULT_LED_PIN, 0);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
}

static void status_led_set(bool active)
{
    gpio_put(PICO_DEFAULT_LED_PIN, active);
}
#else
static void status_led_poll(void)
{
}

static void status_led_init(void)
{
}

static void status_led_set(bool active)
{
    (void) active;
}
#endif

static inline void refresh_spi_idle_deadline(void)
{
    spi_idle_deadline = make_timeout_time_ms(PINS_IDLE_TIMEOUT_MS);
}

static void enable_spi(uint baud)
{
    refresh_spi_idle_deadline();
    if (spi_enabled) {
        return;
    }

    // Setup chip select GPIO
    gpio_init(SPI_CS);
    gpio_put(SPI_CS, 1);
    gpio_set_dir(SPI_CS, GPIO_OUT);
    gpio_set_slew_rate(SPI_CS, GPIO_SLEW_RATE_FAST);
    gpio_set_drive_strength(SPI_CS, GPIO_DRIVE_STRENGTH_8MA);

    // Setup PL022
    spi_init(SPI_IF, baud);
    gpio_set_function(SPI_MISO, GPIO_FUNC_SPI);
    gpio_set_function(SPI_MOSI, GPIO_FUNC_SPI);
    gpio_set_function(SPI_SCK,  GPIO_FUNC_SPI);
    gpio_set_slew_rate(SPI_MOSI, GPIO_SLEW_RATE_FAST);
    gpio_set_slew_rate(SPI_SCK,  GPIO_SLEW_RATE_FAST);
    gpio_set_drive_strength(SPI_MOSI, GPIO_DRIVE_STRENGTH_8MA);
    gpio_set_drive_strength(SPI_SCK,  GPIO_DRIVE_STRENGTH_8MA);

    spi_enabled = true;
    status_led_set(true);
}

static void disable_spi(void)
{
    if (spi_enabled) {
        gpio_put(SPI_CS, 1);
    }

    // Set all pins to SIO inputs
    gpio_init(SPI_CS);
    gpio_init(SPI_MISO);
    gpio_init(SPI_MOSI);
    gpio_init(SPI_SCK);

    // Disable all pulls and restore default pad drive settings
    gpio_set_pulls(SPI_CS, 0, 0);
    gpio_set_pulls(SPI_MISO, 0, 0);
    gpio_set_pulls(SPI_MOSI, 0, 0);
    gpio_set_pulls(SPI_SCK, 0, 0);
    gpio_set_slew_rate(SPI_CS, GPIO_SLEW_RATE_SLOW);
    gpio_set_slew_rate(SPI_MOSI, GPIO_SLEW_RATE_SLOW);
    gpio_set_slew_rate(SPI_SCK, GPIO_SLEW_RATE_SLOW);
    gpio_set_drive_strength(SPI_CS, GPIO_DRIVE_STRENGTH_4MA);
    gpio_set_drive_strength(SPI_MOSI, GPIO_DRIVE_STRENGTH_4MA);
    gpio_set_drive_strength(SPI_SCK, GPIO_DRIVE_STRENGTH_4MA);

    // Disable SPI peripheral
    spi_deinit(SPI_IF);
    spi_enabled = false;
    status_led_set(false);
}

static uint configure_spi_baudrate(uint want_baud)
{
    uint32_t freq_in = clock_get_hz(clk_peri);
    uint32_t min_baud = (freq_in + (254u * 256u) - 1u) / (254u * 256u);
    uint32_t max_baud = freq_in / 2u;

    if (want_baud < min_baud) {
        want_baud = min_baud;
    } else if (want_baud > max_baud) {
        want_baud = max_baud;
    }

    if (spi_enabled) {
        return spi_set_baudrate(SPI_IF, want_baud);
    }

    // Temporarily unreset SPI peripheral to compute actual hardware baudrate
    // without configuring or enabling any GPIO pins.
    spi_init(SPI_IF, want_baud);
    uint actual_baud = spi_get_baudrate(SPI_IF);
    spi_deinit(SPI_IF);
    return actual_baud;
}

void tud_cdc_line_state_cb(uint8_t itf, bool dtr, bool rts)
{
    (void) rts;
    if (itf != CDC_ITF) {
        return;
    }
    if (dtr) {
        cdc_dtr_seen = true;
        session_aborted = false;
    } else {
        spi_off_requested = true;
        if (cdc_dtr_seen) {
            session_aborted = true;
        }
    }
}

void tud_mount_cb(void)
{
    session_aborted = false;
}

void tud_umount_cb(void)
{
    cdc_dtr_seen = false;
    spi_off_requested = true;
    session_aborted = true;
}

void tud_suspend_cb(bool remote_wakeup)
{
    (void) remote_wakeup;
    spi_off_requested = true;
    session_aborted = true;
}

void tud_resume_cb(void)
{
    session_aborted = false;
}

static inline void cs_select(uint cs_pin) {
    if (!spi_enabled) {
        return;
    }
    busy_wait_at_least_cycles(12);
    gpio_put(cs_pin, 0);
    busy_wait_at_least_cycles(12);
}

static inline void cs_deselect(uint cs_pin) {
    if (!spi_enabled) {
        return;
    }
    busy_wait_at_least_cycles(12);
    gpio_put(cs_pin, 1);
    busy_wait_at_least_cycles(12);
}

static uint8_t read_command_byte(void)
{
    while (!tud_cdc_n_available(CDC_ITF)) {
        watchdog_update();
        status_led_poll();
        if (spi_off_requested) {
            spi_off_requested = false;
            disable_spi();
        }
        if (spi_enabled && time_reached(spi_idle_deadline)) {
            disable_spi();
        }
        tud_task();
    }
    watchdog_update();
    status_led_poll();
    if (spi_off_requested) {
        spi_off_requested = false;
        disable_spi();
    }
    session_aborted = false;

    uint8_t b = 0;
    tud_cdc_n_read(CDC_ITF, &b, 1);
    return b;
}

static bool wait_for_read(void)
{
    absolute_time_t deadline = make_timeout_time_ms(IO_TIMEOUT_MS);
    while (!tud_cdc_n_available(CDC_ITF)) {
        watchdog_update();
        status_led_poll();
        tud_task();
        if (session_aborted || time_reached(deadline)) {
            spi_off_requested = true;
            return false;
        }
    }
    watchdog_update();
    return true;
}

static inline bool readbytes_blocking(void *b, uint32_t len)
{
    uint8_t *p = (uint8_t *) b;
    while (len) {
        if (!wait_for_read()) {
            return false;
        }
        uint32_t r = tud_cdc_n_read(CDC_ITF, p, len);
        p += r;
        len -= r;
    }
    return true;
}

static inline bool readbyte_blocking(uint8_t *b)
{
    if (!wait_for_read()) {
        return false;
    }
    return tud_cdc_n_read(CDC_ITF, b, 1) == 1;
}

static bool wait_for_write(void)
{
    absolute_time_t deadline = make_timeout_time_ms(IO_TIMEOUT_MS);
    while (!tud_cdc_n_write_available(CDC_ITF)) {
        watchdog_update();
        status_led_poll();
        tud_cdc_n_write_flush(CDC_ITF);
        tud_task();
        if (session_aborted || time_reached(deadline)) {
            spi_off_requested = true;
            return false;
        }
    }
    watchdog_update();
    return true;
}

static inline bool sendbytes_blocking(const void *b, uint32_t len)
{
    const uint8_t *p = (const uint8_t *) b;
    while (len) {
        if (!wait_for_write()) {
            return false;
        }
        uint32_t w = tud_cdc_n_write(CDC_ITF, p, len);
        p += w;
        len -= w;
    }
    return true;
}

static inline bool sendbyte_blocking(uint8_t b)
{
    if (!wait_for_write()) {
        return false;
    }
    return tud_cdc_n_write(CDC_ITF, &b, 1) == 1;
}

static void command_loop(void)
{
    uint baud = SPI_BAUD;

    for (;;) {
        switch (read_command_byte()) {
        case S_CMD_NOP:
            sendbyte_blocking(S_ACK);
            break;
        case S_CMD_Q_IFACE:
            sendbyte_blocking(S_ACK);
            sendbyte_blocking(0x01);
            sendbyte_blocking(0x00);
            break;
        case S_CMD_Q_RDNMAXLEN:
        case S_CMD_Q_WRNMAXLEN:
            {
                uint32_t max_len = SPI_MAX_XFER_LEN;
                sendbyte_blocking(S_ACK);
                sendbytes_blocking(&max_len, 3);
                break;
            }
        case S_CMD_Q_CMDMAP:
            {
                static const uint32_t cmdmap[8] = {
                      (1 << S_CMD_NOP)         |
                      (1 << S_CMD_Q_IFACE)     |
                      (1 << S_CMD_Q_CMDMAP)    |
                      (1 << S_CMD_Q_PGMNAME)   |
                      (1 << S_CMD_Q_SERBUF)    |
                      (1 << S_CMD_Q_BUSTYPE)   |
                      (1 << S_CMD_Q_WRNMAXLEN) |
                      (1 << S_CMD_SYNCNOP)     |
                      (1 << S_CMD_Q_RDNMAXLEN) |
                      (1 << S_CMD_S_BUSTYPE)   |
                      (1 << S_CMD_O_SPIOP)     |
                      (1 << S_CMD_S_SPI_FREQ)  |
                      (1 << S_CMD_S_PIN_STATE)
                };

                sendbyte_blocking(S_ACK);
                sendbytes_blocking(cmdmap, sizeof(cmdmap));
                break;
            }
        case S_CMD_Q_PGMNAME:
            {
                static const char progname[16] = "pico-serprog";

                sendbyte_blocking(S_ACK);
                sendbytes_blocking(progname, sizeof(progname));
                break;
            }
        case S_CMD_Q_SERBUF:
            {
                uint16_t serbuf_size = CFG_TUD_CDC_RX_BUFSIZE;
                sendbyte_blocking(S_ACK);
                sendbytes_blocking(&serbuf_size, 2);
                break;
            }
        case S_CMD_Q_BUSTYPE:
            sendbyte_blocking(S_ACK);
            sendbyte_blocking((1 << 3)); // BUS_SPI
            break;
        case S_CMD_SYNCNOP:
            sendbyte_blocking(S_NAK);
            sendbyte_blocking(S_ACK);
            break;
        case S_CMD_S_BUSTYPE:
            {
                uint8_t bustype = 0;
                if (!readbyte_blocking(&bustype)) {
                    break;
                }
                // Succeed only if exactly BUS_SPI is requested
                if (bustype == (1 << 3))
                    sendbyte_blocking(S_ACK);
                else
                    sendbyte_blocking(S_NAK);
                break;
            }
        case S_CMD_O_SPIOP:
            {
                uint32_t wlen = 0;
                uint32_t rlen = 0;
                if (!readbytes_blocking(&wlen, 3) || !readbytes_blocking(&rlen, 3)) {
                    disable_spi();
                    break;
                }

                // Perform SPI operation
                enable_spi(baud);
                cs_select(SPI_CS);

                bool ok = true;
                while (wlen) {
                    uint32_t cur = MIN(wlen, sizeof(spi_buf));
                    if (!readbytes_blocking(spi_buf, cur)) {
                        ok = false;
                        break;
                    }
                    uint32_t off = 0;
                    while (off < cur) {
                        uint32_t step = MIN(cur - off, SPI_CHUNK_SIZE);
                        spi_write_blocking(SPI_IF, spi_buf + off, step);
                        off += step;
                        watchdog_update();
                        status_led_poll();
                        tud_task();
                        if (session_aborted) {
                            ok = false;
                            break;
                        }
                    }
                    if (!ok) {
                        break;
                    }
                    wlen -= cur;
                }

                if (ok && !sendbyte_blocking(S_ACK)) {
                    ok = false;
                }

                while (ok && rlen) {
                    uint32_t cur = MIN(rlen, sizeof(spi_buf));
                    uint32_t off = 0;
                    while (off < cur) {
                        uint32_t step = MIN(cur - off, SPI_CHUNK_SIZE);
                        spi_read_blocking(SPI_IF, 0, spi_buf + off, step);
                        off += step;
                        watchdog_update();
                        status_led_poll();
                        tud_task();
                        if (session_aborted) {
                            ok = false;
                            break;
                        }
                    }
                    if (!ok || !sendbytes_blocking(spi_buf, cur)) {
                        ok = false;
                        break;
                    }
                    rlen -= cur;
                }

                cs_deselect(SPI_CS);
                if (ok) {
                    refresh_spi_idle_deadline();
                } else {
                    disable_spi();
                }
                break;
            }
        case S_CMD_S_SPI_FREQ:
            {
                uint32_t want_baud = 0;
                if (!readbytes_blocking(&want_baud, 4)) {
                    break;
                }
                if (want_baud) {
                    // Set frequence
                    baud = configure_spi_baudrate(want_baud);
                    if (spi_enabled) {
                        refresh_spi_idle_deadline();
                    }
                    // Send back actual value
                    sendbyte_blocking(S_ACK);
                    sendbytes_blocking(&baud, 4);
                } else {
                    // 0 Hz is reserved
                    sendbyte_blocking(S_NAK);
                }
                break;
            }
        case S_CMD_S_PIN_STATE:
            {
                uint8_t state = 0;
                if (!readbyte_blocking(&state)) {
                    break;
                }
                if (state)
                    enable_spi(baud);
                else
                    disable_spi();
                sendbyte_blocking(S_ACK);
                break;
            }
        default:
            sendbyte_blocking(S_NAK);
            break;
        }

        tud_cdc_n_write_flush(CDC_ITF);
    }
}

int main(void)
{
    // Keep SPI GPIOs in high-impedance state as early as possible
    disable_spi();
    status_led_init();
    tusb_init();
    watchdog_enable(WATCHDOG_TIMEOUT_MS, true);

    command_loop();
}
