/**
 * Copyright (C) 2021, Mate Kukri <km@mkukri.xyz>
 * Based on "pico-serprog" by Thomas Roth <code@stacksmashing.net>
 *
 * Licensed under GPLv3
 *
 * Also based on stm32-vserprog:
 *  https://github.com/dword1511/stm32-vserprog
 *
 * Hardware target: pico_norspi_prog_ver2 rev V1.2 (Waveshare RP2040-Zero +
 * switched 1.8V/3.3V LDO MIC5233 + SN74AVC4T774 Ioff level-shifting transceiver
 * + Q2 BSS138 open-drain SPI_PROG# target isolation line).
 */

#include <ctype.h>
#include <stdio.h>
#include <string.h>

#include "pico/stdlib.h"
#include "pico/time.h"
#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/pio.h"
#include "hardware/spi.h"
#include "hardware/watchdog.h"
#include "ws2812.pio.h"
#include "tusb.h"
#include "serprog.h"

#ifndef PICO_DEFAULT_WS2812_PIN
#error "This firmware targets waveshare_rp2040_zero only (PICO_DEFAULT_WS2812_PIN is required)."
#endif

#define CDC_SERPROG_ITF      0           // USB CDC interface for flashrom serprog
#define CDC_CTRL_ITF         1           // USB CDC interface for voltage control CLI

#define SPI_IF               spi0        // Hardware PL022 instance
#define SPI_BAUD             10000000    // Default SPI clock (10 MHz)
#define SPI_MAX_BAUD         16000000u   // Maximum SPI clock (16 MHz)
#define SPI_SCK              2           // J1.3 -> U2.A1
#define SPI_MOSI             3           // J1.4 -> U2.A2
#define SPI_MISO             4           // J1.5 <- U2.A3
#define SPI_CS               5           // J1.6 -> U2.A4

#define PIN_EN_3V3               6           // J1.7 -> U3.A (XOR) + Q1 gate (BSS138)
#define PIN_EN_1V8               7           // J1.8 -> U3.B (XOR)
#define PIN_SPI_PROG_EN          8           // J1.9 -> Q2 gate (BSS138) -> J2.8 SPI_PROG# (open-drain, active-LOW)
#define PWR_EN_MASK              ((1u << PIN_EN_3V3) | (1u << PIN_EN_1V8))
#define PWR_CTRL_MASK            (PWR_EN_MASK | (1u << PIN_SPI_PROG_EN))

#define SPI_DMA_BUF_SIZE         1024u
#define SPI_MAX_XFER_LEN         65536u
#define IO_TIMEOUT_MS            2000
#define PINS_IDLE_TIMEOUT_MS     3000
#define WATCHDOG_TIMEOUT_MS      3000
#define SPI_ISOLATE_DELAY_MS     10          // Wait after GP8=1 (SPI_PROG# LOW) before enabling VCC_SW
#define RAIL_SETTLE_DELAY_MS     15          // Wait after EN_3V3/EN_1V8 before driving SPI pins
#define RAIL_DISCHARGE_DELAY_MS  75          // R7 (2.2k) discharge of ~6.0uF (programmer + target, 5*tau = 66ms)
#define TEST_HOLD_TIMEOUT_MS     30000       // Auto-off timeout for manual multimeter test
#define LED_WARN_MS              250
#define CTRL_WRITE_TIMEOUT_MS    100

enum pwr_mode {
    PWR_MODE_OFF = 0,
    PWR_MODE_1V8,
    PWR_MODE_3V3,
};

static uint8_t spi_buf[2][SPI_DMA_BUF_SIZE];
static uint spi_dma_tx;
static uint spi_dma_rx;
static const uint8_t spi_dma_dummy_tx = 0x00u;
static uint8_t spi_dma_dummy_rx;
static bool spi_enabled = false;
static bool target_isolated = false;
static enum pwr_mode selected_voltage = PWR_MODE_OFF;
static enum pwr_mode active_voltage = PWR_MODE_OFF;
static absolute_time_t spi_idle_deadline;
static absolute_time_t rail_discharge_deadline;
static bool test_power_hold = false;
static absolute_time_t test_power_deadline;

static volatile bool spi_off_requested = false;
static volatile bool session_aborted = false;
static volatile bool reset_mode_requested = false;
static bool cdc_dtr_seen = false;

static bool led_warn_active = false;
static absolute_time_t led_warn_until;

static const char *pwr_mode_name(enum pwr_mode m)
{
    switch (m) {
    case PWR_MODE_1V8:
        return "1V8";
    case PWR_MODE_3V3:
        return "3V3";
    default:
        return "OFF";
    }
}

static bool status_led_is_warning(void)
{
    if (!led_warn_active) {
        return false;
    }
    if (time_reached(led_warn_until)) {
        led_warn_active = false;
        return false;
    }
    return true;
}

static PIO led_pio = pio0;
static uint led_sm = 0;
static bool led_initialized = false;
static uint32_t led_rendered_pixel = 0;
static absolute_time_t led_next_update;

static uint32_t status_led_desired_pixel(void)
{
    // Symmetric R==G palettes look identical on both GRB and RGB WS2812 batches:
    // - 0x202020: white flash (command rejected because voltage is OFF)
    // - 0x000028: blue        (3.3V active)
    // - 0x181800: yellow      (1.8V active)
    // - 0x000000: off         (0V, U2 in Ioff Hi-Z)
    if (status_led_is_warning()) {
        return 0x202020u;
    }
    if (active_voltage == PWR_MODE_3V3) {
        return 0x000028u;
    }
    if (active_voltage == PWR_MODE_1V8) {
        return 0x181800u;
    }
    return 0x000000u;
}

static void status_led_poll(void)
{
    if (!led_initialized) {
        return;
    }
    uint32_t want = status_led_desired_pixel();
    if (want == led_rendered_pixel) {
        return;
    }
    if (!time_reached(led_next_update) || pio_sm_is_tx_fifo_full(led_pio, led_sm)) {
        return;
    }

    pio_sm_put(led_pio, led_sm, want << 8u);
    led_rendered_pixel = want;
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
    led_rendered_pixel = 0;
    led_next_update = make_timeout_time_us(350);
}

static void status_led_warn(void)
{
    led_warn_until = make_timeout_time_ms(LED_WARN_MS);
    led_warn_active = true;
    status_led_poll();
}

static inline void refresh_spi_idle_deadline(void)
{
    spi_idle_deadline = make_timeout_time_ms(PINS_IDLE_TIMEOUT_MS);
}

static void wait_until_servicing(absolute_time_t target)
{
    while (!time_reached(target)) {
        watchdog_update();
        status_led_poll();
        tud_task();
        sleep_us(200);
    }
    watchdog_update();
    status_led_poll();
}

static void spi_dma_init(void)
{
    spi_dma_tx = (uint) dma_claim_unused_channel(true);
    spi_dma_rx = (uint) dma_claim_unused_channel(true);
}

static void spi_dma_start_write(const uint8_t *src, uint32_t len)
{
    if (len == 0) {
        return;
    }

    dma_channel_config tx_cfg = dma_channel_get_default_config(spi_dma_tx);
    channel_config_set_transfer_data_size(&tx_cfg, DMA_SIZE_8);
    channel_config_set_dreq(&tx_cfg, spi_get_dreq(SPI_IF, true));
    channel_config_set_read_increment(&tx_cfg, true);
    channel_config_set_write_increment(&tx_cfg, false);
    dma_channel_configure(spi_dma_tx, &tx_cfg, &spi_get_hw(SPI_IF)->dr, src, len, false);

    // Drain PL022 RX FIFO in parallel so it never overflows or leaves stale bytes
    dma_channel_config rx_cfg = dma_channel_get_default_config(spi_dma_rx);
    channel_config_set_transfer_data_size(&rx_cfg, DMA_SIZE_8);
    channel_config_set_dreq(&rx_cfg, spi_get_dreq(SPI_IF, false));
    channel_config_set_read_increment(&rx_cfg, false);
    channel_config_set_write_increment(&rx_cfg, false);
    dma_channel_configure(spi_dma_rx, &rx_cfg, &spi_dma_dummy_rx, &spi_get_hw(SPI_IF)->dr, len, false);

    dma_start_channel_mask((1u << spi_dma_tx) | (1u << spi_dma_rx));
}

static void spi_dma_start_read(uint8_t *dst, uint32_t len)
{
    if (len == 0) {
        return;
    }

    // Ensure no stale bytes remain in the PL022 RX FIFO before capturing read data
    while (spi_is_readable(SPI_IF)) {
        (void) spi_get_hw(SPI_IF)->dr;
    }

    dma_channel_config tx_cfg = dma_channel_get_default_config(spi_dma_tx);
    channel_config_set_transfer_data_size(&tx_cfg, DMA_SIZE_8);
    channel_config_set_dreq(&tx_cfg, spi_get_dreq(SPI_IF, true));
    channel_config_set_read_increment(&tx_cfg, false);
    channel_config_set_write_increment(&tx_cfg, false);
    dma_channel_configure(spi_dma_tx, &tx_cfg, &spi_get_hw(SPI_IF)->dr, &spi_dma_dummy_tx, len, false);

    dma_channel_config rx_cfg = dma_channel_get_default_config(spi_dma_rx);
    channel_config_set_transfer_data_size(&rx_cfg, DMA_SIZE_8);
    channel_config_set_dreq(&rx_cfg, spi_get_dreq(SPI_IF, false));
    channel_config_set_read_increment(&rx_cfg, false);
    channel_config_set_write_increment(&rx_cfg, true);
    dma_channel_configure(spi_dma_rx, &rx_cfg, dst, &spi_get_hw(SPI_IF)->dr, len, false);

    dma_start_channel_mask((1u << spi_dma_tx) | (1u << spi_dma_rx));
}

static void spi_dma_abort(void)
{
    dma_channel_abort(spi_dma_tx);
    dma_channel_abort(spi_dma_rx);
    if (spi_enabled) {
        while (spi_is_busy(SPI_IF)) {
            watchdog_update();
            tight_loop_contents();
        }
        while (spi_is_readable(SPI_IF)) {
            (void) spi_get_hw(SPI_IF)->dr;
        }
        spi_get_hw(SPI_IF)->icr = SPI_SSPICR_RORIC_BITS;
    }
}

static bool spi_dma_wait(void)
{
    while (dma_channel_is_busy(spi_dma_tx) || dma_channel_is_busy(spi_dma_rx)) {
        watchdog_update();
        status_led_poll();
        tud_task();
        if (session_aborted || reset_mode_requested) {
            spi_dma_abort();
            return false;
        }
    }
    return true;
}

static void spi_pins_hi_z(void)
{
    if (spi_enabled) {
        gpio_put(SPI_CS, 1);
        busy_wait_at_least_cycles(12);
    }

    // Keep GP2 (SCK), GP3 (MOSI), GP4 (MISO), GP5 (CS#) as inputs while idle.
    // U2 A-side stays powered at +3V3: pull SCK/MOSI low and CS# high so its
    // inputs never float. GP4 keeps no internal pulls (external R9 = 10 kOhm PD).
    gpio_init(SPI_CS);
    gpio_init(SPI_SCK);
    gpio_init(SPI_MOSI);
    gpio_init(SPI_MISO);

    gpio_set_pulls(SPI_CS,   true,  false);
    gpio_set_pulls(SPI_SCK,  false, true);
    gpio_set_pulls(SPI_MOSI, false, true);
    gpio_set_pulls(SPI_MISO, false, false);

    spi_deinit(SPI_IF);
    spi_enabled = false;
}

static void spi_pins_enable(uint baud)
{
    // Preload CS# output latch HIGH before enabling push-pull output driver
    gpio_init(SPI_CS);
    gpio_set_pulls(SPI_CS, false, false);
    gpio_set_slew_rate(SPI_CS, GPIO_SLEW_RATE_SLOW);
    gpio_set_drive_strength(SPI_CS, GPIO_DRIVE_STRENGTH_4MA);
    gpio_put(SPI_CS, 1);
    gpio_set_dir(SPI_CS, GPIO_OUT);

    spi_init(SPI_IF, baud);
    gpio_set_pulls(SPI_MISO, false, false);
    gpio_set_pulls(SPI_MOSI, false, false);
    gpio_set_pulls(SPI_SCK,  false, false);
    gpio_set_slew_rate(SPI_MOSI, GPIO_SLEW_RATE_SLOW);
    gpio_set_slew_rate(SPI_SCK,  GPIO_SLEW_RATE_SLOW);
    gpio_set_drive_strength(SPI_MOSI, GPIO_DRIVE_STRENGTH_4MA);
    gpio_set_drive_strength(SPI_SCK,  GPIO_DRIVE_STRENGTH_4MA);
    gpio_set_function(SPI_MISO, GPIO_FUNC_SPI);
    gpio_set_function(SPI_MOSI, GPIO_FUNC_SPI);
    gpio_set_function(SPI_SCK,  GPIO_FUNC_SPI);

    spi_enabled = true;
}

static void board_power_pins_init(void)
{
    // Safe idle at boot: SPI pins parked as inputs, GP6 = 0, GP7 = 0, GP8 = 0
    spi_pins_hi_z();

    gpio_init_mask(PWR_CTRL_MASK);
    gpio_put_masked(PWR_CTRL_MASK, 0);
    gpio_set_dir_out_masked(PWR_CTRL_MASK);

    selected_voltage = PWR_MODE_OFF;
    active_voltage = PWR_MODE_OFF;
    target_isolated = false;
    rail_discharge_deadline = make_timeout_time_ms(RAIL_DISCHARGE_DELAY_MS);
}

static void disable_spi(void)
{
    test_power_hold = false;

    // 1. De-initialize / park SPI pins (GP2/GP3/GP4/GP5) as inputs
    spi_pins_hi_z();

    // 2. Cut VCC_SW rail: GP6 = 0, GP7 = 0 (U2 B-port enters Ioff Hi-Z)
    bool rail_was_on = (active_voltage != PWR_MODE_OFF) ||
                       gpio_get_out_level(PIN_EN_3V3) ||
                       gpio_get_out_level(PIN_EN_1V8);
    bool was_isolated = target_isolated || gpio_get_out_level(PIN_SPI_PROG_EN);

    gpio_put_masked(PWR_EN_MASK, 0);
    active_voltage = PWR_MODE_OFF;
    status_led_poll();

    if (rail_was_on) {
        // 3. Sleep RAIL_DISCHARGE_DELAY_MS (75 ms) while R7 (2.2 kOhm) discharges ~6.0 uF
        rail_discharge_deadline = make_timeout_time_ms(RAIL_DISCHARGE_DELAY_MS);
        wait_until_servicing(rail_discharge_deadline);
    }

    if (rail_was_on || was_isolated) {
        // 4. Release SPI_PROG# back to target (GP8 = 0 -> Q2 OFF -> J2.8 Hi-Z)
        gpio_put(PIN_SPI_PROG_EN, 0);
        target_isolated = false;
    }

    status_led_poll();
}

static bool enable_spi(uint baud)
{
    if (selected_voltage != PWR_MODE_1V8 && selected_voltage != PWR_MODE_3V3) {
        status_led_warn();
        return false;
    }

    if (reset_mode_requested || (!test_power_hold && (session_aborted || spi_off_requested))) {
        if (reset_mode_requested) {
            reset_mode_requested = false;
            selected_voltage = PWR_MODE_OFF;
        }
        spi_off_requested = false;
        disable_spi();
        return false;
    }

    refresh_spi_idle_deadline();
    if (spi_enabled && target_isolated && active_voltage == selected_voltage) {
        return true;
    }

    if (active_voltage != PWR_MODE_OFF) {
        // Voltage Switch (3.3V <-> 1.8V): keep GP8 = 1 throughout transition
        // 1. De-initialize / park SPI pins as inputs
        spi_pins_hi_z();

        // 2. Set GP6 = 0, GP7 = 0 while keeping GP8 = 1
        gpio_put_masked(PWR_EN_MASK, 0);
        active_voltage = PWR_MODE_OFF;
        rail_discharge_deadline = make_timeout_time_ms(RAIL_DISCHARGE_DELAY_MS);
        status_led_poll();

        if (!target_isolated) {
            gpio_put(PIN_SPI_PROG_EN, 1);
            target_isolated = true;
        }

        // 3. Sleep RAIL_DISCHARGE_DELAY_MS (75 ms)
        wait_until_servicing(rail_discharge_deadline);
    } else {
        // Power ON (OFF -> 1.8V or OFF -> 3.3V)
        // 1. Ensure SPI pins are parked as inputs and GP6 = 0, GP7 = 0
        spi_pins_hi_z();
        gpio_put_masked(PWR_EN_MASK, 0);
        active_voltage = PWR_MODE_OFF;

        // Finish any post-boot/reset discharge guard window if still active
        wait_until_servicing(rail_discharge_deadline);

        // 2. Assert GP8 = 1 (Q2 ON -> J2.8 SPI_PROG# LOW -> isolate target)
        gpio_put(PIN_SPI_PROG_EN, 1);
        target_isolated = true;

        // 3. Sleep SPI_ISOLATE_DELAY_MS (10 ms) before enabling VCC_SW
        wait_until_servicing(make_timeout_time_ms(SPI_ISOLATE_DELAY_MS));
    }

    if (reset_mode_requested || (!test_power_hold && (session_aborted || spi_off_requested))) {
        if (reset_mode_requested) {
            reset_mode_requested = false;
            selected_voltage = PWR_MODE_OFF;
        }
        spi_off_requested = false;
        disable_spi();
        return false;
    }

    // 4. Atomically enable requested rail: (GP6=0, GP7=1) for 1.8V or (GP6=1, GP7=0) for 3.3V
    // Single-cycle SIO XOR write ensures (GP6=1, GP7=1) never occurs.
    uint32_t en_bits = (selected_voltage == PWR_MODE_3V3)
                       ? (1u << PIN_EN_3V3)
                       : (1u << PIN_EN_1V8);
    gpio_put_masked(PWR_EN_MASK, en_bits);
    active_voltage = selected_voltage;
    status_led_poll();

    // 5. Sleep RAIL_SETTLE_DELAY_MS (15 ms) before driving SPI pins
    wait_until_servicing(make_timeout_time_ms(RAIL_SETTLE_DELAY_MS));

    if (reset_mode_requested || (!test_power_hold && (session_aborted || spi_off_requested))) {
        if (reset_mode_requested) {
            reset_mode_requested = false;
            selected_voltage = PWR_MODE_OFF;
        }
        spi_off_requested = false;
        disable_spi();
        return false;
    }

    // 6. Initialize/enable SPI pins (CS# idle HIGH) and allow SPI transactions
    spi_pins_enable(baud);
    refresh_spi_idle_deadline();
    status_led_poll();
    return true;
}

static uint configure_spi_baudrate(uint want_baud)
{
    uint32_t freq_in = clock_get_hz(clk_peri);
    uint32_t min_baud = (freq_in + (254u * 256u) - 1u) / (254u * 256u);
    uint32_t max_baud = MIN(freq_in / 2u, SPI_MAX_BAUD);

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
    if (itf != CDC_SERPROG_ITF) {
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
    reset_mode_requested = true;
    spi_off_requested = true;
    session_aborted = true;
}

void tud_suspend_cb(bool remote_wakeup)
{
    (void) remote_wakeup;
    reset_mode_requested = true;
    spi_off_requested = true;
    session_aborted = true;
}

void tud_resume_cb(void)
{
    session_aborted = false;
}

static void ctrl_send_str(const char *s)
{
    size_t len = strlen(s);
    const uint8_t *p = (const uint8_t *) s;
    absolute_time_t deadline = make_timeout_time_ms(CTRL_WRITE_TIMEOUT_MS);

    while (len > 0) {
        watchdog_update();
        status_led_poll();
        uint32_t avail = tud_cdc_n_write_available(CDC_CTRL_ITF);
        if (avail == 0) {
            tud_cdc_n_write_flush(CDC_CTRL_ITF);
            tud_task();
            if (time_reached(deadline)) {
                break;
            }
            continue;
        }
        uint32_t w = tud_cdc_n_write(CDC_CTRL_ITF, p, len);
        p += w;
        len -= w;
    }
    tud_cdc_n_write_flush(CDC_CTRL_ITF);
}

static void ctrl_handle_command(char *cmd, uint current_baud)
{
    while (*cmd == ' ' || *cmd == '\t') {
        cmd++;
    }
    size_t n = strlen(cmd);
    while (n > 0 && (cmd[n - 1] == ' ' || cmd[n - 1] == '\t')) {
        cmd[--n] = '\0';
    }
    if (n == 0) {
        return;
    }

    char resp[128];

    if (strcmp(cmd, "1v8") == 0 || strcmp(cmd, "1.8v") == 0 || strcmp(cmd, "1.8") == 0 ||
        strcmp(cmd, "set 1v8") == 0 || strcmp(cmd, "mode 1v8") == 0) {
        disable_spi();
        selected_voltage = PWR_MODE_1V8;
        ctrl_send_str("OK MODE=1V8 ACTIVE=OFF\r\n");
    } else if (strcmp(cmd, "3v3") == 0 || strcmp(cmd, "3.3v") == 0 || strcmp(cmd, "3.3") == 0 ||
               strcmp(cmd, "set 3v3") == 0 || strcmp(cmd, "mode 3v3") == 0) {
        disable_spi();
        selected_voltage = PWR_MODE_3V3;
        ctrl_send_str("OK MODE=3V3 ACTIVE=OFF\r\n");
    } else if (strcmp(cmd, "off") == 0 || strcmp(cmd, "0") == 0 ||
               strcmp(cmd, "set off") == 0 || strcmp(cmd, "mode off") == 0) {
        selected_voltage = PWR_MODE_OFF;
        disable_spi();
        ctrl_send_str("OK MODE=OFF ACTIVE=OFF\r\n");
    } else if (strcmp(cmd, "test 1v8") == 0 || strcmp(cmd, "test 1.8v") == 0 || strcmp(cmd, "test 1.8") == 0) {
        selected_voltage = PWR_MODE_1V8;
        test_power_hold = true;
        test_power_deadline = make_timeout_time_ms(TEST_HOLD_TIMEOUT_MS);
        if (enable_spi(current_baud)) {
            ctrl_send_str("OK MODE=1V8 ACTIVE=1V8 TEST=1\r\n");
        } else {
            test_power_hold = false;
            ctrl_send_str("ERR POWER_ON_ABORTED\r\n");
        }
    } else if (strcmp(cmd, "test 3v3") == 0 || strcmp(cmd, "test 3.3v") == 0 || strcmp(cmd, "test 3.3") == 0) {
        selected_voltage = PWR_MODE_3V3;
        test_power_hold = true;
        test_power_deadline = make_timeout_time_ms(TEST_HOLD_TIMEOUT_MS);
        if (enable_spi(current_baud)) {
            ctrl_send_str("OK MODE=3V3 ACTIVE=3V3 TEST=1\r\n");
        } else {
            test_power_hold = false;
            ctrl_send_str("ERR POWER_ON_ABORTED\r\n");
        }
    } else if (strcmp(cmd, "test off") == 0 || strcmp(cmd, "test 0") == 0) {
        disable_spi();
        snprintf(resp, sizeof(resp), "OK MODE=%s ACTIVE=OFF TEST=0\r\n", pwr_mode_name(selected_voltage));
        ctrl_send_str(resp);
    } else if (strcmp(cmd, "status") == 0 || strcmp(cmd, "?") == 0) {
        snprintf(resp, sizeof(resp),
                 "OK MODE=%s ACTIVE=%s SPI=%d FREQ=%u TEST=%d ISOL=%d\r\n",
                 pwr_mode_name(selected_voltage),
                 pwr_mode_name(active_voltage),
                 spi_enabled ? 1 : 0,
                 current_baud,
                 test_power_hold ? 1 : 0,
                 target_isolated ? 1 : 0);
        ctrl_send_str(resp);
    } else if (strcmp(cmd, "ping") == 0) {
        ctrl_send_str("OK PONG HW=VER2 FW=0.2\r\n");
    } else if (strcmp(cmd, "help") == 0) {
        ctrl_send_str("CMDS: 1v8 | 3v3 | off | status | ping | test 1v8 | test 3v3 | test off\r\nOK HELP\r\n");
    } else {
        ctrl_send_str("ERR UNKNOWN_CMD\r\n");
    }
}

static void ctrl_cdc_task(uint current_baud)
{
    static char ctrl_line[64];
    static size_t ctrl_len = 0;
    static bool ctrl_overflow = false;

    while (tud_cdc_n_available(CDC_CTRL_ITF)) {
        char ch = 0;
        if (tud_cdc_n_read(CDC_CTRL_ITF, &ch, 1) != 1) {
            break;
        }
        if (ch == '\r' || ch == '\n') {
            if (ctrl_overflow) {
                ctrl_overflow = false;
                ctrl_len = 0;
                ctrl_send_str("ERR LINE_TOO_LONG\r\n");
            } else if (ctrl_len > 0) {
                ctrl_line[ctrl_len] = '\0';
                ctrl_len = 0;
                ctrl_handle_command(ctrl_line, current_baud);
            }
        } else if (ch == '\b' || ch == 0x7F) {
            if (!ctrl_overflow && ctrl_len > 0) {
                ctrl_len--;
            }
        } else if (!ctrl_overflow) {
            if (ctrl_len + 1 < sizeof(ctrl_line)) {
                ctrl_line[ctrl_len++] = (char) tolower((unsigned char) ch);
            } else {
                ctrl_overflow = true;
            }
        }
    }
}

static inline void cs_select(uint cs_pin)
{
    if (!spi_enabled) {
        return;
    }
    busy_wait_at_least_cycles(12);
    gpio_put(cs_pin, 0);
    busy_wait_at_least_cycles(12);
}

static inline void cs_deselect(uint cs_pin)
{
    if (!spi_enabled) {
        return;
    }
    busy_wait_at_least_cycles(12);
    gpio_put(cs_pin, 1);
    busy_wait_at_least_cycles(12);
}

static void service_idle_housekeeping(uint current_baud)
{
    watchdog_update();
    status_led_poll();
    if (reset_mode_requested) {
        reset_mode_requested = false;
        spi_off_requested = false;
        selected_voltage = PWR_MODE_OFF;
        disable_spi();
    }
    if (spi_off_requested) {
        spi_off_requested = false;
        if (!test_power_hold) {
            disable_spi();
        }
    }
    if (test_power_hold) {
        if (time_reached(test_power_deadline)) {
            disable_spi();
        }
    } else if ((spi_enabled || active_voltage != PWR_MODE_OFF || target_isolated) &&
               time_reached(spi_idle_deadline)) {
        disable_spi();
    }
    ctrl_cdc_task(current_baud);
}

static uint8_t read_command_byte(uint current_baud)
{
    uint8_t b = 0;
    for (;;) {
        tud_task();
        service_idle_housekeeping(current_baud);
        if (reset_mode_requested || spi_off_requested) {
            continue;
        }
        if (tud_cdc_n_available(CDC_SERPROG_ITF) &&
            tud_cdc_n_read(CDC_SERPROG_ITF, &b, 1) == 1) {
            session_aborted = false;
            return b;
        }
    }
}

static bool wait_for_read(void)
{
    absolute_time_t deadline = make_timeout_time_ms(IO_TIMEOUT_MS);
    while (!tud_cdc_n_available(CDC_SERPROG_ITF)) {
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
        uint32_t r = tud_cdc_n_read(CDC_SERPROG_ITF, p, len);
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
    return tud_cdc_n_read(CDC_SERPROG_ITF, b, 1) == 1;
}

static bool wait_for_write(void)
{
    absolute_time_t deadline = make_timeout_time_ms(IO_TIMEOUT_MS);
    while (!tud_cdc_n_write_available(CDC_SERPROG_ITF)) {
        watchdog_update();
        status_led_poll();
        tud_cdc_n_write_flush(CDC_SERPROG_ITF);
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
        uint32_t w = tud_cdc_n_write(CDC_SERPROG_ITF, p, len);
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
    return tud_cdc_n_write(CDC_SERPROG_ITF, &b, 1) == 1;
}

static void command_loop(void)
{
    uint baud = SPI_BAUD;

    for (;;) {
        switch (read_command_byte(baud)) {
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
                    disable_spi();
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

                test_power_hold = false;
                if (!enable_spi(baud)) {
                    // Drain wlen payload bytes so serial framing stays synchronized
                    bool drained = true;
                    while (wlen) {
                        uint32_t cur = MIN(wlen, SPI_DMA_BUF_SIZE);
                        if (!readbytes_blocking(spi_buf[0], cur)) {
                            drained = false;
                            break;
                        }
                        wlen -= cur;
                    }
                    if (drained) {
                        sendbyte_blocking(S_NAK);
                    }
                    break;
                }

                // Perform SPI operation
                cs_select(SPI_CS);

                bool ok = true;
                while (wlen) {
                    uint32_t cur = MIN(wlen, SPI_DMA_BUF_SIZE);
                    if (!readbytes_blocking(spi_buf[0], cur)) {
                        ok = false;
                        break;
                    }
                    spi_dma_start_write(spi_buf[0], cur);
                    if (!spi_dma_wait()) {
                        ok = false;
                        break;
                    }
                    wlen -= cur;
                }

                if (ok && !sendbyte_blocking(S_ACK)) {
                    ok = false;
                }

                // Ping-pong DMA read pipeline: overlap next SPI block with USB bulk IN
                if (ok && rlen) {
                    uint8_t active = 0;
                    uint32_t cur = MIN(rlen, SPI_DMA_BUF_SIZE);
                    rlen -= cur;
                    spi_dma_start_read(spi_buf[active], cur);

                    for (;;) {
                        if (!spi_dma_wait()) {
                            ok = false;
                            break;
                        }

                        uint32_t next_len = 0;
                        if (rlen) {
                            next_len = MIN(rlen, SPI_DMA_BUF_SIZE);
                            rlen -= next_len;
                            spi_dma_start_read(spi_buf[active ^ 1u], next_len);
                        }

                        if (!sendbytes_blocking(spi_buf[active], cur)) {
                            if (next_len) {
                                spi_dma_abort();
                            }
                            ok = false;
                            break;
                        }

                        if (next_len == 0) {
                            break;
                        }

                        tud_cdc_n_write_flush(CDC_SERPROG_ITF);
                        tud_task();
                        active ^= 1u;
                        cur = next_len;
                    }
                }

                if (ok) {
                    while (spi_is_busy(SPI_IF)) {
                        watchdog_update();
                        tight_loop_contents();
                    }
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
                    disable_spi();
                    break;
                }
                if (want_baud) {
                    baud = configure_spi_baudrate(want_baud);
                    if (spi_enabled) {
                        refresh_spi_idle_deadline();
                    }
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
                    disable_spi();
                    break;
                }
                if (state) {
                    test_power_hold = false;
                    if (enable_spi(baud)) {
                        sendbyte_blocking(S_ACK);
                    } else {
                        sendbyte_blocking(S_NAK);
                    }
                } else {
                    disable_spi();
                    sendbyte_blocking(S_ACK);
                }
                break;
            }
        default:
            sendbyte_blocking(S_NAK);
            break;
        }

        tud_cdc_n_write_flush(CDC_SERPROG_ITF);
    }
}

int main(void)
{
    // Safe idle immediately on boot: SPI pins parked as inputs, EN_3V3=0, EN_1V8=0, SPI_PROG_EN=0
    board_power_pins_init();
    status_led_init();
    spi_dma_init();
    tusb_init();
    watchdog_enable(WATCHDOG_TIMEOUT_MS, true);

    command_loop();
}
