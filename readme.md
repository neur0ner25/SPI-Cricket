# SPI-Cricket (`pico_norspi_prog_ver2`)

Tiny **1.8 V / 3.3 V** in-system SPI NOR flash programmer — like the Noisy
Cricket, only silent on the bus. Built around the **Waveshare
RP2040-Zero** and the `pico_norspi_prog_ver2` carrier PCB (`45 × 35 mm`,
2-layer, `4 × Ø1.8 mm` grounded mounting holes on `40.6 × 30.6 mm` centers). It
is designed to stay permanently connected to a motherboard's SPI flash ISP
header without backfeeding or blocking normal system boot.

- Switched **1.8 V / 3.3 V** supply (`MIC5233YM5-TR` adjustable LDO + `BSS138`
  feedback switch)
- Hardware **XOR interlock** (`SN74LVC1G86DBVR`): invalid `(0, 0)` and `(1, 1)`
  control states keep the LDO disabled
- True **`Ioff` Hi-Z bus isolation** (`SN74AVC4T774PWR` dual-supply transceiver)
  whenever `VCC_SW = 0 V`
- **Active target isolation (`SPI_PROG#`, PCB rev V1.2)**: `GP8` (`J1.9`,
  `SPI_PROG_EN`) drives open-drain N-MOSFET `Q2` (`BSS138`, `R14 = 10 kΩ` gate
  pull-down) on `J2.8` (`SPI_PROG#`, active-LOW) to isolate the target board's
  flash power/bus switches before `VCC_SW` rises and release them only after
  `VCC_SW` discharges
- **DMA ping-pong SPI reads & 4 KB CDC FIFOs**: overlapping `1024`-byte dual-DMA
  SPI read buffers with `4096`-byte TinyUSB RX/TX FIFOs (`CFG_TUD_CDC_EP_BUFSIZE = 64`
  to prevent Full-Speed `ep_out` ZLP stalls on exact 64-byte multiples)
- **Dual USB CDC ACM** interface: dedicated pure `serprog` data port for
  unmodified `flashrom` + ASCII control port for explicit voltage selection
- EasyEDA Pro hardware project (updated `2026-12-21`, PCB rev V1.2 with `Q2`/`R14` and mounting holes):
  [`ProPrj_pico_norspi_prog_ver2_2026-12-21.epro2`](ProPrj_pico_norspi_prog_ver2_2026-12-21.epro2)

> [!IMPORTANT]
> Firmware builds **exclusively for `waveshare_rp2040_zero`** mounted on
> `pico_norspi_prog_ver2`. Base Raspberry Pi Pico builds are no longer
> supported and are rejected by `CMakeLists.txt` and `main.c`.

Based on `pico-serprog` by Thomas Roth (`stacksmashing`), improved by
Mate Kukri (`kukrimate`).

## Architecture

```mermaid
flowchart LR
    HOST["Host PC (USB)"] -->|"CDC 0: Serprog Data"| MCU["Waveshare RP2040-Zero"]
    HOST -->|"CDC 1: Serprog Control"| MCU
    MCU -->|"GP8 SPI_PROG_EN"| Q2["Q2 BSS138 (R14 10 kΩ)"]
    Q2 -->|"SPI_PROG# (open-drain)"| J2["J2 2x4 ISP Header"]
    MCU -->|"GP6 EN_3V3 / GP7 EN_1V8"| XOR["U3 SN74LVC1G86 (XOR)"]
    XOR -->|"LDO_EN"| LDO["U1 MIC5233YM5 (LDO)"]
    MCU -->|"GP6 EN_3V3"| Q1["Q1 BSS138 (R6 switch)"]
    Q1 --> LDO
    LDO -->|"VCC_SW (0 / 1.8 / 3.3 V)"| R7["R7 2.2 kΩ bleed"]
    LDO -->|"VCC_SW"| BUF["U2 SN74AVC4T774 (Ioff)"]
    MCU -->|"GP2-GP5 SPI (3.3 V)"| BUF
    BUF -->|"22 Ω R10-R13"| J2
    LDO -->|"VCC_SW"| J2
```

### Schematic

![pico_norspi_prog_ver2 Schematic](docs/schematic.png)

### PCB Layout (Top & Bottom Copper)

![pico_norspi_prog_ver2 PCB Layout](docs/pcb.png)

### 3D-Printed Enclosure (`RP2040_Case/`)

Snap-fit enclosure modeled in FreeCAD for `pico_norspi_prog_ver2`, featuring a recessed USB-C cutout, `J2` ISP header opening with pin-1 marker, and a central light pipe over the WS2812 status LED.

![RP2040_Case Assembled](RP2040_Case/RP2040_Case_assembled.png)

![RP2040_Case Exploded](RP2040_Case/RP2040_Case_exploded.png)

- **Print-ready STLs**: [`RP2040_Case_Base.stl`](RP2040_Case/RP2040_Case_Base.stl), [`RP2040_Case_Lid.stl`](RP2040_Case/RP2040_Case_Lid.stl), [`RP2040_Case_LightPipe.stl`](RP2040_Case/RP2040_Case_LightPipe.stl)
- **3MF profile (Bambu Lab A1, PLA Basic, 0.08 mm)**: [`RP2040_Case_Lid_A1_PLA-Basic_0.08mm.3mf`](RP2040_Case/RP2040_Case_Lid_A1_PLA-Basic_0.08mm.3mf)
- **CAD sources**: [`RP2040_Case.FCStd`](RP2040_Case/RP2040_Case.FCStd) (FreeCAD), [`RP2040_Case.step`](RP2040_Case/RP2040_Case.step) (STEP)
- **Additional renders & earlier revisions**: `RP2040_Case/*.png`, [`RP2040_Case/v1/`](RP2040_Case/v1/), [`RP2040_Case/v2/`](RP2040_Case/v2/)

## Hardware Overview

### Voltage Switching Truth Table

`U3` (`SN74LVC1G86DBVR`) drives `LDO_EN = EN_3V3 ^ EN_1V8`. Pull-downs `R1`,
`R2`, and `R3` (`10 kΩ`) keep `U1` disabled during power-up before firmware
starts, while `R14` (`10 kΩ`) keeps `Q2` OFF (`SPI_PROG#` Hi-Z). When connected
to the target board, total capacitance on `VCC_SW` is `~6.0 µF` (`4.9 µF` on
the programmer + `1.1 µF` on the target) discharging through `R7` (`2.2 kΩ`,
$\tau \approx 13.2\text{ ms}$, $5\tau \approx 66\text{ ms}$; firmware waits
`75 ms`).

| `EN_3V3` (`GP6`) | `EN_1V8` (`GP7`) | `LDO_EN` | `Q1` (`BSS138`) | `VCC_SW` Output | `U2` B-Port State |
|:---:|:---:|:---:|:---:|:---:|:---:|
| `0` | `0` | `0` | OFF | **`0 V`** (discharged via `R7`) | **`Ioff` Hi-Z** |
| `0` | `1` | `1` | OFF | **`~1.80 V`** ($R_4 = 10\text{ k}\Omega, R_5 = 22\text{ k}\Omega$) | Active `1.8 V` |
| `1` | `0` | `1` | ON | **`~3.32 V`** ($R_4 = 10\text{ k}\Omega, R_5 \parallel R_6 \approx 5.97\text{ k}\Omega$) | Active `3.3 V` |
| `1` | `1` | `0` | ON | **`0 V`** (hardware interlock) | **`Ioff` Hi-Z** |

### Key Components (BOM Summary)

| Designator | Part / Value | Role |
|---|---|---|
| `U1` | `MIC5233YM5-TR` (100 mA max) | Adjustable LDO generating `VCC_SW` from `+5V` (schematic symbol pin 4 is labeled `BYP`, which is `ADJ` on the adjustable part) |
| `U2` | `SN74AVC4T774PWR` | 4-bit dual-supply transceiver (`VCCA=+3V3`, `VCCB=VCC_SW`, `OE#=GND`) with hardware `Ioff` isolation when `VCC_SW = 0 V` |
| `U3` | `SN74LVC1G86DBVR` | XOR interlock gate (`LDO_EN = EN_3V3 ^ EN_1V8`) |
| `Q1` | `BSS138` | N-channel MOSFET switching `R6` (`8.2 kΩ`) in parallel with `R5` (`22 kΩ`) for `3.3 V` mode |
| `Q2` | `BSS138` (PCB rev V1.2) | Open-drain N-channel MOSFET driving `J2.8` `SPI_PROG#` LOW when `GP8` (`SPI_PROG_EN`) is HIGH |
| `R1`–`R3`, `R14` | `10 kΩ` | Pull-downs on `EN_3V3`, `EN_1V8`, `LDO_EN`, and `SPI_PROG_EN` (`R14`, V1.2) for fail-safe OFF during reset/bootloader |
| `R4`, `R5`, `R6` | `10 kΩ`, `22 kΩ`, `8.2 kΩ` | `U1` feedback divider (`1.24 V` reference → `1.804 V` / `3.316 V`) |
| `R7` | `2.2 kΩ` | Active bleed resistor discharging `VCC_SW` to `0 V` |
| `R8` | `10 kΩ` | Pull-up on `MISO_B` to `VCC_SW` |
| `R9` | `10 kΩ` | Pull-down on `SPI_MISO_IN` (`GP4`) to `GND` |
| `R10`–`R13` | `22 Ω` | Series damping resistors on `SCK`, `MOSI`, `CS`, `MISO` |
| `C1`, `C2` | `4.7 µF` | Input (`+5V`) and output (`VCC_SW`) LDO capacitors |
| `C3`–`C6` | `100 nF` | Local decoupling on `+3V3` (`C3`, `C5`) and `VCC_SW` (`C4`, `C6`) |
| `J0`, `J1` | `1×9` headers | Waveshare RP2040-Zero socket (left/right edges, USB-C facing up) |
| `J2` | `2×4` header | Target SPI NOR flash ISP output |

> [!CAUTION]
> `U1` (`MIC5233YM5-TR`) is rated up to **100 mA** max. Connect `VCC_SW` only to
> an isolated flash `VCC` pin / ISP header (with a blocking diode on the
> motherboard), and never flash while the motherboard itself is powered on and
> driving the SPI bus.

## Pinout (`Waveshare RP2040-Zero` ↔ `pico_norspi_prog_ver2`)

| RP2040-Zero Pad | Carrier Header | Net | Function | Output `J2` (2×4) |
|---|---|---|---|---|
| `5V` | `J0.1` | `+5V` | `U1` LDO input | `J2.1`: `VCC_SW` (`0 / 1.8 / 3.3 V`) |
| `GND` | `J0.2` | `GND` | Common ground | `J2.2`: `GND` |
| `3V3` | `J0.3` | `+3V3` | `U2.VCCA`, `U3.VCC` | — |
| `GP2` | `J1.3` | `SPI_SCK_IN` | `U2.A1 → B1 → R10 (22 Ω)` | `J2.4`: `SPI_SCK_OUT` |
| `GP3` | `J1.4` | `SPI_MOSI_IN` | `U2.A2 → B2 → R11 (22 Ω)` | `J2.6`: `SPI_MOSI_OUT` |
| `GP4` | `J1.5` | `SPI_MISO_IN` | `U2.A3 ← B3 ← R13 (22 Ω)` | `J2.5`: `SPI_MISO_OUT` |
| `GP5` | `J1.6` | `SPI_CS_IN` | `U2.A4 → B4 → R12 (22 Ω)` | `J2.3`: `SPI_CS_OUT` |
| `GP6` | `J1.7` | `EN_3V3` | `U3.A` + `Q1` gate (`3.3 V`) | `J2.7`: `NC` |
| `GP7` | `J1.8` | `EN_1V8` | `U3.B` (`1.8 V`) | — |
| `GP8` | `J1.9` | `SPI_PROG_EN` | `Q2` gate (`BSS138`, `R14 = 10 kΩ` PD, active-HIGH) | `J2.8`: `SPI_PROG#` (open-drain, active-LOW) |

Unused header pins: `J0.4–9` (`NC`), `J1.1–2` (`NC`), `J2.7` (`NC`).

## Firmware Safety & Isolation Behavior

- **Boot / Safe Idle (`OFF`)**: Immediately on boot, SPI pins (`GP2`/`GP3` pulled
  down, `GP5` pulled up) are configured as inputs so `U2`'s A-side never floats,
  `GP4` (`MISO`) keeps internal pulls disabled (pulled low externally by
  `R9 = 10 kΩ`), and `GP6 = 0`,
  `GP7 = 0`, `GP8 = 0` (`Q2` OFF → `J2.8` `SPI_PROG#` Hi-Z so the target board
  retains ownership of the SPI flash).
- **Explicit voltage selection required (`MODE=OFF` default)**: At boot and
  after USB unmount/suspend, the selected voltage preset is `OFF`. If `flashrom`
  runs before `1v8` or `3v3` is selected on the control port, firmware keeps
  `VCC_SW = 0 V` and `GP8 = 0`, flashes the LED white, and responds `S_NAK`
  (draining any `S_CMD_O_SPIOP` payload bytes to preserve framing).
- **Exact power & isolation sequencing**:
  - **Power ON (`OFF → 1.8 V / 3.3 V`)**: SPI pins Hi-Z & `GP6 = GP7 = 0` →
    assert `GP8 = 1` (`SPI_PROG#` LOW, isolate target) → wait **`10 ms`**
    (`SPI_ISOLATE_DELAY_MS`) → atomically enable `(0, 1)` or `(1, 0)` (never
    `(1, 1)`) → wait **`15 ms`** (`RAIL_SETTLE_DELAY_MS`) → enable SPI pins
    (`CS#` idle HIGH).
  - **Voltage Switch (`3.3 V ↔ 1.8 V`)**: keep `GP8 = 1` asserted throughout →
    SPI pins parked (`GP2`/`GP3` PD, `GP5` PU) → `GP6 = GP7 = 0` → wait **`75 ms`**
    (`RAIL_DISCHARGE_DELAY_MS`) → assert new rail → wait **`15 ms`**
    (`RAIL_SETTLE_DELAY_MS`) → re-enable SPI pins (`CS#` idle HIGH).
  - **Power OFF (`1.8 V / 3.3 V → OFF`)**: SPI pins parked (`GP2`/`GP3` PD, `GP5` PU) →
    `GP6 = GP7 = 0` → wait **`75 ms`** (`RAIL_DISCHARGE_DELAY_MS`) →
    set `GP8 = 0` (release `SPI_PROG#` Hi-Z back to target).
- **Automatic shutoff**: The full Power OFF sequence (`75 ms` discharge before
  releasing `GP8 = 0`) runs automatically on:
  - `S_CMD_S_PIN_STATE(0)` (sent by `flashrom` on exit)
  - `CDC 0` port close (`DTR` drop), protocol I/O error/timeout, USB unmount, or USB suspend
  - **3 seconds** of inactivity between SPI commands (`30 s` in manual `test` mode)
  - **3-second hardware watchdog** reset if firmware ever stalls (`R1`/`R2`/`R3`/`R14` pull-downs enforce hardware-safe OFF)

### WS2812 Status LED (`GP16`)

| LED Color | State |
|---|---|
| **OFF** | `VCC_SW = 0 V`, `U2` in `Ioff` Hi-Z (safe for motherboard power-on) |
| **Yellow** | `VCC_SW = 1.8 V` active |
| **Blue** | `VCC_SW = 3.3 V` active |
| **White flash** (250 ms) | SPI command rejected because voltage mode is `OFF` |

## USB Interfaces & Control Protocol

The device enumerates as a composite USB dual-CDC device (`SPI-Cricket`,
placeholder `VID:PID 0xCafe:0x4021` pending `0x2E8A` PID allocation via
`raspberrypi/usb-pid`, `bcdDevice 0x0200`) with unique serial number from the
RP2040 flash ID:

1. **CDC 0 (`/dev/ttyACM0`, `"Serprog Data"`)** — binary `serprog` protocol
   for unmodified `flashrom` / `flashprog`.
2. **CDC 1 (`/dev/ttyACM1`, `"Serprog Control"`)** — line-oriented (`\n` or
   `\r\n`, case-insensitive) ASCII control CLI for a host wrapper/GUI or
   serial terminal:

| Command | Response | Description |
|---|---|---|
| `1v8` | `OK MODE=1V8 ACTIVE=OFF` | Arm `1.8 V` preset (`VCC_SW` stays `0 V` until flashing) |
| `3v3` | `OK MODE=3V3 ACTIVE=OFF` | Arm `3.3 V` preset (`VCC_SW` stays `0 V` until flashing) |
| `off` | `OK MODE=OFF ACTIVE=OFF` | Disarm preset and immediately drop `VCC_SW` to `0 V` |
| `status` | `OK MODE=... ACTIVE=... SPI=... FREQ=... TEST=... ISOL=...` | Query current mode, active rail, SPI state, clock, and `GP8` isolation |
| `ping` | `OK PONG HW=VER2 FW=0.4` | Identify the control port from a host wrapper/GUI |
| `test 1v8` / `test 3v3` | `OK MODE=... ACTIVE=... TEST=1` | Hold `VCC_SW` ON (`30 s` auto-off) for multimeter check |
| `test off` | `OK MODE=... ACTIVE=OFF TEST=0` | Stop multimeter test while keeping the selected preset |
| `help` | `CMDS: ...` / `OK HELP` | List supported commands |

## Usage

### 1. First-Time Voltage Check (Disconnect Target Board First)

```bash
echo "test 1v8" > /dev/ttyACM1   # Yellow LED, measure ~1.80 V on J2.1
echo "test 3v3" > /dev/ttyACM1   # Blue LED, measure ~3.32 V on J2.1
echo "test off" > /dev/ttyACM1   # LED OFF, measure 0.00 V on J2.1
```

### 2. Normal Flashing Workflow

```bash
# Select target voltage preset on the control port (/dev/ttyACM1)
echo 3v3 > /dev/ttyACM1

# Run flashrom on the serprog data port (/dev/ttyACM0)
flashrom -p serprog:dev=/dev/ttyACM0,spispeed=16M -r flash.bin

# Optional: disarm preset after session (VCC_SW already drops to 0 V automatically)
echo off > /dev/ttyACM1
```

## Building & Flashing

Requires `cmake`, `make`, `arm-none-eabi-gcc`, and `pico-sdk` (v1.5.1
recommended). Target board is fixed to `waveshare_rp2040_zero` (`Release` build):

```bash
# Fetches pico-sdk v1.5.1 automatically if PICO_SDK_PATH is not set
./build.sh
```

On CMake 4.x with `pico-sdk` 1.5.x, `./build.sh` automatically sets
`CMAKE_POLICY_VERSION_MINIMUM=3.5` for `pioasm` / `elf2uf2`.

Hold the `BOOT` button on the **Waveshare RP2040-Zero** while plugging in USB,
then copy `build/spi_cricket.uf2` onto the `RPI-RP2` drive.

## License

As a lot of the code itself was heavily inspired/influenced by `stm32-vserprog`,
this project is licensed under **GPLv3** (see [`COPYING`](COPYING)).
