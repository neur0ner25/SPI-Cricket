# pico-serprog

Serprog SPI flash programmer firmware for RP2040 boards (default target:
**Waveshare RP2040-Zero**, also supports Raspberry Pi Pico).
Based on `pico-serprog` by Thomas Roth (`stacksmashing`), improved by
Mate Kukri (`kukrimate`).

## GPIO Safety & Idle Behavior

This firmware is designed to stay physically connected to a motherboard's SPI
flash bus without blocking normal system boot:

- **High-impedance by default**: Immediately at boot, `GP2`–`GP5` are placed
  into `GPIO_IN` (Hi-Z) with internal pull-up and pull-down resistors disabled
  and `spi0` held in reset.
- **Activated only during flashing**: SPI outputs (`CS`, `MOSI`, `SCK`) are
  enabled only on `S_CMD_S_PIN_STATE(1)` (sent by `flashrom` before chip
  access) or when an SPI transfer (`S_CMD_O_SPIOP`) starts.
- **Automatic release**: SPI GPIOs automatically return to Hi-Z on:
  - `S_CMD_S_PIN_STATE(0)` (sent by `flashrom` on exit)
  - serial port close (`DTR` drop), USB unmount, or USB suspend
  - **3 seconds** of inactivity between SPI commands
  - **3-second hardware watchdog** reset if the firmware ever stalls
- **Status LED**:
  - Waveshare RP2040-Zero (`GP16` WS2812): **Blue** when SPI GPIOs are active,
    **OFF** when in Hi-Z.
  - Raspberry Pi Pico (`GP25`): **ON** when SPI GPIOs are active, **OFF** when
    in Hi-Z.

> [!CAUTION]
> **Hardware notes for in-circuit permanent wiring:**
> 1. RP2040 GPIOs are **not fail-safe** when RP2040 is unpowered (`VDDIO = 0V`):
>    external 3.3V signals on the motherboard SPI bus will clamp through internal
>    ESD diodes unless the RP2040 remains USB-powered or is isolated via an
>    `Ioff`-capable tri-state buffer (e.g., `74LVC125` / `74LVC1G125`).
> 2. Never run `flashrom` while the motherboard itself is actively driving the
>    SPI bus. Adding `100–330 Ω` series resistors on `SCK`, `MOSI`, `MISO`, and
>    `CS` provides extra protection against accidental bus contention.
> 3. During the brief RP2040 boot ROM window right at power-on (before `main()`
>    runs), RP2040 pads have weak default pull-downs until firmware disables them.

## Pinout

| SPI Function | RP2040 GPIO | Pico Physical Pin |
|--------------|-------------|-------------------|
| CS           | GP5         | Pin 7             |
| MISO         | GP4         | Pin 6             |
| MOSI         | GP3         | Pin 5             |
| SCK          | GP2         | Pin 4             |

Note: `GP2`–`GP5` are located directly along the right-hand header edge on the
Waveshare RP2040-Zero as well.

![Pico pinout](pinout.png)

## Compiling

Requires `cmake`, `make`, `arm-none-eabi-gcc`, and `pico-sdk` (v1.5.1 recommended):

```bash
# Using build.sh (fetches pico-sdk v1.5.1 if PICO_SDK_PATH is not set)
./build.sh

# Or manually (defaults to PICO_BOARD=waveshare_rp2040_zero)
cmake -B build -DPICO_SDK_PATH=/path/to/pico-sdk
cmake --build build -j"$(nproc)"

# For standard Raspberry Pi Pico:
cmake -B build -DPICO_SDK_PATH=/path/to/pico-sdk -DPICO_BOARD=pico
cmake --build build -j"$(nproc)"
```

On CMake 4.x with `pico-sdk` 1.5.x, prefix commands with
`CMAKE_POLICY_VERSION_MINIMUM=3.5` (handled automatically by `./build.sh`).

Hold the `BOOT` / `BOOTSEL` button while plugging in USB, then copy
`build/pico_serprog.uf2` onto the `RPI-RP2` drive.

## Usage

Find the CDC ACM serial device (`dmesg -wH` or `/dev/serial/by-id/*pico-serprog*`):

Read chip:
```bash
flashrom -p serprog:dev=/dev/ttyACM0,spispeed=32M -r flash.bin
```

Write chip:
```bash
flashrom -p serprog:dev=/dev/ttyACM0,spispeed=32M -w flash.bin
```

## License

As a lot of the code itself was heavily inspired/influenced by `stm32-vserprog`
this code is licensed under GPLv3.

`pinout.png` is based on
[pico-pinout.svg](https://www.raspberrypi.com/documentation/microcontrollers/images/pico-pinout.svg)
by Raspberry Pi Ltd, under the
[Creative Commons Attribution-ShareAlike 4.0 International](https://creativecommons.org/licenses/by-sa/4.0/)
license.
