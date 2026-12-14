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
#include "hardware/spi.h"
#include "tusb.h"
#include "serprog.h"

#define CDC_ITF     0           // USB CDC interface no

#define SPI_IF      spi0        // Which PL022 to use
#define SPI_BAUD    10000000    // Default baudrate (4 MHz - SPI default)
#define SPI_CS      5
#define SPI_MISO    4
#define SPI_MOSI    3
#define SPI_SCK     2
#define MAX_BUFFER_SIZE 256
#define MAX_OPBUF_SIZE 64
#define SERIAL_BUFFER_SIZE 64
#define SPI_BUF_SIZE 4096
#define IO_TIMEOUT_MS 2000

// Define a global operation buffer and a pointer to track the current position
uint8_t opbuf[MAX_OPBUF_SIZE];
uint32_t opbuf_pos = 0;
static uint8_t spi_buf[SPI_BUF_SIZE];
static bool spi_enabled = false;
static volatile bool spi_off_requested = false;
static volatile bool session_aborted = false;
static bool cdc_dtr_seen = false;

static void enable_spi(uint baud)
{
    if (spi_enabled) {
        return;
    }

    // Setup chip select GPIO
    gpio_init(SPI_CS);
    gpio_put(SPI_CS, 1);
    gpio_set_dir(SPI_CS, GPIO_OUT);

    // Setup PL022
    spi_init(SPI_IF, baud);
    gpio_set_function(SPI_MISO, GPIO_FUNC_SPI);
    gpio_set_function(SPI_MOSI, GPIO_FUNC_SPI);
    gpio_set_function(SPI_SCK,  GPIO_FUNC_SPI);

    spi_enabled = true;
}

static void disable_spi(void)
{
    // Set all pins to SIO inputs
    gpio_init(SPI_CS);
    gpio_init(SPI_MISO);
    gpio_init(SPI_MOSI);
    gpio_init(SPI_SCK);

    // Disable all pulls
    gpio_set_pulls(SPI_CS, 0, 0);
    gpio_set_pulls(SPI_MISO, 0, 0);
    gpio_set_pulls(SPI_MOSI, 0, 0);
    gpio_set_pulls(SPI_SCK, 0, 0);

    // Disable SPI peripheral
    spi_deinit(SPI_IF);
    spi_enabled = false;
}

static uint configure_spi_baudrate(uint want_baud)
{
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
    sleep_us(1); // 1 microsecond delay; adjust as needed
    gpio_put(cs_pin, 0);
    sleep_us(1); // Additional delay after CS is pulled low
}

static inline void cs_deselect(uint cs_pin) {
    sleep_us(1); // Delay before pulling CS high
    gpio_put(cs_pin, 1);
    sleep_us(1); // Additional delay after CS is pulled high
}

static uint8_t read_command_byte(void)
{
    while (!tud_cdc_n_available(CDC_ITF)) {
        if (spi_off_requested) {
            spi_off_requested = false;
            disable_spi();
        }
        tud_task();
    }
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
        tud_task();
        if (session_aborted || time_reached(deadline)) {
            spi_off_requested = true;
            return false;
        }
    }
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
        tud_cdc_n_write_flush(CDC_ITF);
        tud_task();
        if (session_aborted || time_reached(deadline)) {
            spi_off_requested = true;
            return false;
        }
    }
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
                sendbyte_blocking(S_ACK);

                // Break down MAX_BUFFER_SIZE into three bytes (24 bits) in little-endian format
                sendbyte_blocking(32 & 0xFF);         // LSB
                sendbyte_blocking((32 >> 8) & 0xFF);  // Middle byte
                sendbyte_blocking((32 >> 16) & 0xFF); // MSB

                break;
            }
        case S_CMD_Q_CMDMAP:
            {
                static const uint32_t cmdmap[8] = {
                      (1 << S_CMD_NOP)       |
                      (1 << S_CMD_Q_IFACE)   |
                      (1 << S_CMD_Q_RDNMAXLEN)   |
                      (1 << S_CMD_Q_WRNMAXLEN)   |
                      (1 << S_CMD_Q_CMDMAP)  |
                      (1 << S_CMD_Q_PGMNAME) |
                      (1 << S_CMD_Q_SERBUF)  |
                      (1 << S_CMD_Q_BUSTYPE) |
                      (1 << S_CMD_SYNCNOP)   |
                      (1 << S_CMD_O_SPIOP)   |
                      (1 << S_CMD_S_BUSTYPE) |
                      (1 << S_CMD_S_SPI_FREQ)|
                      (1 << S_CMD_S_PIN_STATE)|
                      (1 << S_CMD_R_BYTE)|
                      (1 << S_CMD_O_WRITEB)|
                      (1 << S_CMD_O_INIT)|
                      (1 << S_CMD_O_EXEC)
                };

                sendbyte_blocking(S_ACK);
                sendbytes_blocking((uint8_t *) cmdmap, sizeof cmdmap);
                break;
            }
        case S_CMD_Q_PGMNAME:
            {
                static const char progname[16] = "pico-serprog";

                sendbyte_blocking(S_ACK);
                sendbytes_blocking(progname, sizeof progname);
                break;
            }
        case S_CMD_Q_SERBUF:
            {
                sendbyte_blocking(S_ACK);

                // Send the buffer size as a 16-bit little-endian value
                uint16_t bufferSizeLE = SERIAL_BUFFER_SIZE & 0xFFFF;
                sendbyte_blocking((uint8_t)(bufferSizeLE & 0xFF));        // Lower byte
                sendbyte_blocking((uint8_t)((bufferSizeLE >> 8) & 0xFF)); // Upper byte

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
                // If SPI is among the requsted bus types we succeed, fail otherwise
                if (bustype & (1 << 3))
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
                    spi_write_blocking(SPI_IF, spi_buf, cur);
                    wlen -= cur;
                }

                if (ok && !sendbyte_blocking(S_ACK)) {
                    ok = false;
                }

                while (ok && rlen) {
                    uint32_t cur = MIN(rlen, sizeof(spi_buf));
                    spi_read_blocking(SPI_IF, 0, spi_buf, cur);
                    if (!sendbytes_blocking(spi_buf, cur)) {
                        ok = false;
                        break;
                    }
                    rlen -= cur;
                }

                cs_deselect(SPI_CS);
                if (!ok) {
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
        case S_CMD_R_BYTE:
            {
                uint32_t addr = 0;
                if (!readbytes_blocking(&addr, 3)) {
                    break;
                }
                uint8_t data = 0;

                enable_spi(baud);
                cs_select(SPI_CS);
                spi_write_blocking(SPI_IF, (uint8_t*)&addr, 3); // Send address
                spi_read_blocking(SPI_IF, 0, &data, 1); // Read one byte
                cs_deselect(SPI_CS);

                sendbyte_blocking(S_ACK);
                sendbyte_blocking(data);
                break;
            }
        case S_CMD_R_NBYTES:
            {
                uint32_t addr = 0, len = 0;
                if (!readbytes_blocking(&addr, 3) || !readbytes_blocking(&len, 3)) {
                    break;
                }

                uint8_t buffer[MAX_BUFFER_SIZE]; // Define MAX_BUFFER_SIZE based on your hardware capability

                enable_spi(baud);
                cs_select(SPI_CS);
                spi_write_blocking(SPI_IF, (uint8_t*)&addr, 3); // Send address

                bool ok = true;
                while (len > 0) {
                    uint32_t chunk_size = (len < MAX_BUFFER_SIZE) ? len : MAX_BUFFER_SIZE;
                    spi_read_blocking(SPI_IF, 0, buffer, chunk_size);
                    if (!sendbytes_blocking(buffer, chunk_size)) {
                        ok = false;
                        break;
                    }
                    len -= chunk_size;
                }

                cs_deselect(SPI_CS);
                if (ok) {
                    sendbyte_blocking(S_ACK);
                } else {
                    disable_spi();
                }
                break;
            }
        case S_CMD_O_WRITEB:
            {
                if (opbuf_pos + 5 > MAX_OPBUF_SIZE) {
                    sendbyte_blocking(S_NAK);
                    break;
                }

                uint32_t addr = 0;
                uint8_t byte = 0;
                if (!readbytes_blocking(&addr, 3) || !readbyte_blocking(&byte)) {
                    break;
                }

                // Store in operation buffer (assuming format: 1-byte command, 3-byte address, 1-byte data)
                opbuf[opbuf_pos++] = S_CMD_O_WRITEB;
                memcpy(&opbuf[opbuf_pos], &addr, 3);
                opbuf_pos += 3;
                opbuf[opbuf_pos++] = byte;

                sendbyte_blocking(S_ACK);
                break;
            }
        case S_CMD_O_INIT:
            {
                opbuf_pos = 0; // Reset the operation buffer position
                memset(opbuf, 0, MAX_OPBUF_SIZE); // Clear the buffer (optional)
                sendbyte_blocking(S_ACK);
                break;
            }
        case S_CMD_O_EXEC:
            {
                if (opbuf_pos == 0) {
                    sendbyte_blocking(S_NAK);
                    break;
                }

                // Send ACK before handling the operation buffer
                sendbyte_blocking(S_ACK);

                enable_spi(baud);

                // Handle the operation buffer
                uint32_t i = 0;
                while (i < opbuf_pos) {
                    uint8_t cmd = opbuf[i++];
                    uint32_t addr;
                    uint8_t byte;

                    switch (cmd) {
                    case S_CMD_O_WRITEB:
                        memcpy(&addr, &opbuf[i], 3);
                        i += 3;
                        byte = opbuf[i++];
                        cs_select(SPI_CS);
                        spi_write_blocking(SPI_IF, (uint8_t*)&addr, 3); // Send address
                        spi_write_blocking(SPI_IF, &byte, 1); // Send data
                        cs_deselect(SPI_CS);
                        break;
                    default:
                        sendbyte_blocking(S_NAK);
                        break;
                    }
                }

                // Send ACK after handling the operation buffer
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

int main()
{
    // Setup USB
    tusb_init();
    // Keep SPI GPIOs in high-impedance state until flashing starts
    disable_spi();

    command_loop();
}
