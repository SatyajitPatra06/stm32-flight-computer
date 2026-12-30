# STM32 Flight Computer for Small UAVs and Satellites

A 72 x 52 mm flight computer built around a 168 MHz STM32F405: a four-layer PCB designed in KiCad, and FreeRTOS firmware in C.
It measures motion, air pressure and position, logs everything to a microSD card, reports over CAN, and drives four servos.

![Render of the flight computer PCB](hardware/board.png)

*Render of the board from KiCad.*

## Highlights

- **PCB:** 4 layers, 74 components, fully routed with 0 KiCad rule-check errors
- **Firmware:** 6 FreeRTOS tasks at up to 1 kHz, with DMA for GPS reception and SD card logging
- **Fault handling:** supervised watchdog, crash records that survive a reset, SAFE mode after repeated crashes, 500 ms servo failsafe
- **Communication:** 500 kbit/s CAN, with every message defined in one DBC file
- **Tests:** 34 C unit tests (227 checks) run with address and undefined-behaviour sanitizers, plus a Python CAN test suite for the board

## How it fits together

```mermaid
flowchart LR
    IMU[IMU] -- "SPI, 1 kHz" --> MCU
    BARO[Barometer] -- "I2C, 25 Hz" --> MCU
    GPS[GPS module] -- "UART + DMA" --> MCU
    MCU["STM32F405<br/>FreeRTOS"] -- "SDIO + DMA" --> SD[microSD log]
    MCU <-- "CAN, 500 kbit/s" --> BUS[Ground station or other boards]
    MCU -- "PWM, 50 Hz" --> SERVO[4 servos]
```

## Hardware

Files: [schematic PDF](hardware/flight_computer_schematic.pdf), [KiCad project](hardware/flight_computer.kicad_pro) (KiCad 10), [parts list](hardware/bom.csv).

The board is 72 x 52 mm with four copper layers: signals, ground, 3.3 V, signals. All parts are on the top. The narrowest track is 0.2 mm, the smallest gap 0.15 mm and the smallest hole 0.3 mm.

| Function | Part | Connection |
|---|---|---|
| Processor | STM32F405RGT6, 168 MHz | |
| IMU | IIM-42652 or ICM-42688-P | SPI, 21 MHz |
| Barometer | MS5611 | I2C, 400 kHz |
| GPS | External u-blox M10 module (other NMEA receivers also work) | UART with DMA |
| Storage | microSD | 4-bit SDIO with DMA |
| CAN | SN65HVD230, 500 kbit/s | Two connectors for daisy-chaining |
| Servos | 4 outputs, 50 Hz | Powered from a separate supply |
| Power | 5 V from USB-C, the CAN cable or a header | 3.3 V regulator |

There is no autopilot: the servos follow commands sent over CAN.

`5V IN` and `SERVO PWR` use the same type of header. Servo voltage on `5V IN` would damage the board.

Close the `TERMINATE` solder jumper only on the two boards at the ends of the CAN cable.

![Schematic](images/schematic.png)

## Firmware

| Task | Priority | Rate | If it hangs |
|---|---|---|---|
| health | 6 | 20 Hz | reset |
| imu | 5 | 1 kHz | reset |
| can | 4 | 500 Hz | reset |
| baro | 3 | 25 Hz | keeps flying, reports DEGRADED |
| gps | 3 | on data | keeps flying, reports DEGRADED |
| log | 2 | 50 Hz | keeps flying, reports DEGRADED |

- **Watchdog:** only the health task refreshes it, and only while the critical tasks are checking in.
- **Crashes:** the cause, address and task are kept in RAM through the reset, then sent over CAN and written to the log.
- **Boot loops:** three crashes in a row without 60 s of normal running start SAFE mode, which runs only CAN and health.
- **Servos:** return to centre if commands stop for 500 ms.

Every CAN message is defined in [fc_bus.dbc](protocol/fc_bus.dbc). Run `protocol/generate.sh` after changing it.

## Folders

| Folder | Contents |
|---|---|
| `hardware/` | KiCad schematic and PCB, parts list |
| `firmware/app/` | STM32 code: FreeRTOS tasks, drivers, crash handling |
| `firmware/common/` | Portable C code: GPS parser, sensor maths, log format, health and boot logic |
| `protocol/` | CAN message definitions (DBC) |
| `tests/` | C unit tests and Python CAN tests |
| `tools/` | Log decoder |

## Build

Needs CMake, Ninja, Python 3.9+ and the Arm GNU toolchain (`arm-none-eabi-gcc`).

```bash
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt
firmware/scripts/fetch_deps.sh
cmake -S firmware -B firmware/build/flight -G Ninja -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake
cmake --build firmware/build/flight
```

Add `-DARM_TOOLCHAIN=/path/to/bin` if the compiler is not on your PATH. For a test build that can be crashed on command, use `-B firmware/build/test -DFC_ENABLE_FAULT_INJECTION=ON`. Never fly a test build.

To load it, hold BOOT, tap RESET and send `fc.bin` over USB with STM32CubeProgrammer, or use an ST-Link on the SWD header.

## Test

```bash
make -C tests/unit                                    # C unit tests, on the PC
.venv/bin/python -m pytest tests/board                # checks that need no board
.venv/bin/python -m pytest tests/board --sim --faults # try the scripts on a simulated board
.venv/bin/python -m pytest tests/board --can slcan --channel /dev/tty.usbmodemXXXX           # real board
.venv/bin/python -m pytest tests/board --can slcan --channel /dev/tty.usbmodemXXXX --faults  # real board, test build
```

`--sim` checks the test scripts themselves against a simulated board. Read a log with `python tools/decode_log.py LOG00001.BIN out`.
