# Exhaust valve controller

An ESP32-S3 board that drives two 12 V electric exhaust Y-pipe valves on an Audi A6 C7 (4G). It reads the car's CAN bus and is controlled over BLE. Designed in KiCad 10 as a 4-layer, 90 × 60 mm board for JLCPCB assembly.

![Board, top](docs/images/board-top.png)

## Repository layout

```
hardware/                  KiCad 10 project (schematic, PCB, project symbol and footprint libraries)
  fab/jlcpcb/              Gerbers, drill files, BOM and CPL used for the JLCPCB order
firmware/
  valve_controller/        valve control firmware: CAN, BLE, button (ESP-IDF, PlatformIO)
  can_sniffer/             listen-only CAN sniffer firmware (ESP-IDF, PlatformIO)
tools/
  capture.py               save the sniffer output to a log, with typed MARKs
  find_signal.py           find the CAN bits that change at your MARKs (e.g. drive select)
docs/
  schematic.pdf            exported schematic
  design_plan.md           original design plan
  images/                  board renders
```

To open the board, open `hardware/exhaust_valve_controller.kicad_pro` in KiCad 10. The project's own symbol and footprint libraries are referenced via `${KIPRJMOD}`, so the project works from any folder.

## Hardware

| Block | Parts |
|---|---|
| MCU | ESP32-S3-WROOM-1-N8 (BLE 5, TWAI CAN controller, native USB) |
| CAN | TJA1042T/3 (5 V bus side, 3.3 V I/O, standby pin), PESD1CAN ESD, solder jumper JP1 for 120 Ω split termination |
| Valve drivers | 2 × DRV8876 H-bridge with IPROPI current sense to the ADC, nFAULT, shared nSLEEP |
| Power | reverse-polarity P-FET and TVS, LMR36510 low-Iq 5 V buck, TLV75733P 3.3 V LDO, USB-C bench power via a diode-OR |
| Inputs and outputs | ignition and AUX 12 V inputs (divider + clamp); two 12 V open-drain PWM outputs; button-LED driver |

### Connectors

**J1 – Molex Mini-Fit Jr 2×4 (power and valves)**

| Pin | Signal | Pin | Signal |
|---|---|---|---|
| 1 | VALVE1_PWM (open drain) | 5 | VALVE2_PWM (open drain) |
| 2 | +12 V in (fused in the car) | 6 | GND |
| 3 | VALVE1_A | 7 | VALVE1_B |
| 4 | VALVE2_A | 8 | VALVE2_B |

**J2 – Molex Mini-Fit Jr 2×3 (car signals)**

| Pin | Signal | Pin | Signal |
|---|---|---|---|
| 1 | CAN_H | 4 | CAN_L |
| 2 | IGN_IN (12 V = on) | 5 | AUX_IN |
| 3 | GND | 6 | BTN_LED (high-side output) |

**J3 – USB-C:** firmware flashing, serial output and 5 V bench power.

**JP1:** CAN termination. Leave it **open** in the car (the bus is already terminated); bridge it only for bench tests with no other termination.

### ESP32-S3 pin map

| GPIO | Function | GPIO | Function |
|---|---|---|---|
| 15 | CAN TX | 38 / 39 | valve 1 IN1 / IN2 |
| 16 | CAN RX | 41 / 42 | valve 2 IN1 / IN2 |
| 17 | CAN STB (high = standby) | 40 / 21 | valve 1 / 2 nFAULT |
| 18 | DRV8876 nSLEEP (both) | 4 / 5 | valve 1 / 2 IPROPI (ADC) |
| 11 / 12 | valve 1 / 2 PWM output | 6 / 7 | IGN / AUX input |
| 47 | status LED D12 | 48 | button LED |
| 0 | BOOT button | 19 / 20 | USB D− / D+ |

Both firmwares use the same map, in `main/board.h` ([valve controller](firmware/valve_controller/main/board.h), [sniffer](firmware/can_sniffer/main/board.h)).

## Manufacturing

`hardware/fab/jlcpcb/` holds the files for JLCPCB PCB plus assembly:
- `exhaust_valve_controller-gerbers.zip`: Gerbers and drill files (also unzipped in `gerbers/`).
- `BOM-exhaust_valve_controller.csv`: BOM with LCSC part numbers.
- `CPL-exhaust_valve_controller-corrected-v7.csv`: placement file, with rotations corrected for JLCPCB's part orientations.

DRC: 0 errors and 0 unconnected items. The remaining warnings are silkscreen overlaps and footprints that differ from their library version.

## Firmware

- [`firmware/can_sniffer`](firmware/can_sniffer/README.md): listen-only CAN sniffer that keeps the valves off. It outputs a candump log, or SLCAN for PC tools. Use it to find the drive select message.
- [`firmware/valve_controller`](firmware/valve_controller/README.md): the valve control firmware. Auto mode from Drive Select and RPM over CAN (listen-only), manual Open/Closed from the cabin button, BLE control with passkey pairing, a valve self-test at every wake-up, and deep sleep with the ignition off. Compiles, but is not yet tested on hardware. The Audi CAN signals come from an MLB DBC file and still need to be confirmed on the car with the sniffer.

## Finding the drive select CAN message

The valve firmware's Audi signals come from an Audi MLB DBC file (see [the firmware README](firmware/valve_controller/README.md#audi-a6-c7)). The first step is to check that they reach the J2 tap: with the sniffer on J2 and the engine running, type `only 5F8 105 107`. If Drive Select doesn't show up there, find it on the car itself. With the sniffer flashed:

```sh
pip install pyserial
python tools/capture.py COM5                      # type a mode name + Enter, then switch modes
python tools/find_signal.py captures/<log>.log --start-label comfort
```

See [`firmware/can_sniffer/README.md`](firmware/can_sniffer/README.md#finding-the-drive-select-message) for the full procedure. Captures stay in `captures/`, which is git-ignored because car logs can contain the VIN.

## Safety

This is a hobby project that connects to a car's CAN bus and wiring. Neither firmware ever transmits on the bus. The valve controller parks the valves (closed by default) when the ignition goes off, and in Auto mode it holds that position whenever Drive Select or RPM is missing from CAN. Use at your own risk.
