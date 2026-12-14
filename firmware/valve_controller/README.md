# Valve controller firmware

ESP-IDF firmware that drives the two exhaust valves. It follows the car's Drive Select mode and engine RPM from the CAN bus, and can be controlled with the cabin valve button and over BLE. It only listens on CAN and never transmits.

Status: compiles; **not yet tested on hardware**. The Audi CAN signals come from an Audi MLB DBC file, but it isn't confirmed yet that they reach the J2 tap; see [Audi A6 C7](#audi-a6-c7). Whenever Drive Select or RPM is missing, Auto mode holds the park position. The button and BLE work regardless.

## Build and flash

Needs PlatformIO (it installs ESP-IDF 6.x itself).

```sh
cd firmware/valve_controller
pio run -e evc -t upload     # build and flash over the USB-C port
pio device monitor           # log and console
```

| Environment | Car | Valves |
|---|---|---|
| `evc` (default) | Audi A6 C7 (4G) | OEM Audi 3-pin PWM (4H0133246J) |
| `evc_motor` | Audi A6 C7 (4G) | 2-wire reversing motor |
| `evc_bench` | none: button and BLE only, CAN off | OEM 3-pin PWM |
| `evc_bench_motor` | none | 2-wire reversing motor |

Car, valve type and all tuning values are Kconfig options in `main/Kconfig.projbuild` (menu "Exhaust valve controller"). Change them with `pio run -e evc -t menuconfig`, or put them in `sdkconfig.defaults` / `config/*.defaults`. After editing a defaults file, delete the generated `sdkconfig.<env>` so it is rebuilt.

Plain ESP-IDF works too: `idf.py set-target esp32s3 build`.

### BLE passkey

Phones pair with a 6-digit passkey fixed at build time. Keep it out of git:

```sh
export EVC_BLE_PASSKEY=123456        # Windows PowerShell: $env:EVC_BLE_PASSKEY = "123456"
# or put the 6 digits in firmware/valve_controller/ble_passkey.txt (git-ignored)
```

With neither, the build uses **111111**. It still builds, but warns during the build, and the firmware logs a warning at every boot. Under plain ESP-IDF, run `idf.py reconfigure` after changing the environment variable; PlatformIO picks up the change by itself.

## Wiring

**OEM 3-pin PWM valves:** each valve's +12 V goes to VALVEx_A, its GND to VALVEx_B and its signal to VALVEx_PWM (J1, see the root README). While the board is awake, the H-bridge holds A at +12 V and B at GND, so the valves have no supply while it sleeps and the firmware can measure each valve's current.

> **Check before connecting a valve:** I found no published pinout or PWM spec for 4H0133246J. Find which plug pin is +12 V, GND and signal (ELSA wiring diagram, or measure on a car). The PWM defaults (100 Hz, 10 % = open, 90 % = closed, duty = time the line is pulled low) come from forum reports for similar flaps. Confirm them on the bench with the `pwm` and `freq` commands before relying on them.

**2-wire motor valves:** motor on VALVEx_A / VALVEx_B. If a valve runs the wrong way, enable "Swap open and close direction".

**Valve button:** cabin button between J2.5 (AUX_IN) and GND, lamp on J2.6 (BTN_LED). The BOOT button on the board works the same way.

## How it behaves

**Modes:** Auto, Open, Closed. In Auto, each Drive Select mode has an open RPM and a close RPM: the valves open at or above the open RPM and close at or below the close RPM. An open RPM of 0 means always open in that mode; 65535 means never. Auto moves at most once every 2 s.

| Drive Select | Default |
|---|---|
| Comfort | never open |
| Auto | open 3000, close 2500 |
| Dynamic | always open |
| Individual | open 2500, close 2000 (not used on the A6 C7, see [Audi A6 C7](#audi-a6-c7)) |
| Efficiency | never open |

Change them over BLE or with the `map` command. They are saved in flash.

**Priority:**
1. Manual Open or Closed, from the button or BLE. Turning the ignition off ends it and goes back to Auto. It also works with the ignition off, so the board can be tried on the bench without an ignition signal.
2. Auto. The valves go to the park position (closed by default) while the ignition is off, or while Drive Select or RPM is missing from CAN. Otherwise the RPM map decides.

**Valve button:**

| Action | Effect |
|---|---|
| Short press (< 1 s) | toggle Open / Closed. In Auto it switches to the opposite of the current position |
| Hold 1 s | back to Auto |
| Hold 5 s | open the pairing window for 60 s |
| Hold 15 s | forget all paired phones |

Holds act on release. The lamp flashes once as each threshold (1, 5, 15 s) passes, so you know when to let go.

**Button lamp:** on = valves open, off = closed, including in Auto. It blinks while the pairing window is open.

**Status LED (D12):**
- Steady on: awake and fine.
- Fast blink: self-test running.
- N blinks then a pause: fault code N (see the table below).

**Self-test at every wake-up:** the valves go closed, then open, then back to the target.
- PWM valves: every move must cause a motor current pulse. No current at all means unplugged; current but no pulse means the valve doesn't respond, so check the PWM settings.
- 2-wire motors: each end stop must be reached by stall current. This also re-learns the travel time.

The result goes to the log, BLE Diagnostics and the status LED. The board keeps working after a failed test.

| Code | Fault |
|---|---|
| 1 | driver fault: DRV8876 overcurrent, overtemperature or undervoltage |
| 2 | no current: unplugged or no supply |
| 3 | no motor current when commanded (PWM valves; check the PWM settings) |
| 4 | jammed (2-wire motors: stalled too early, twice) |
| 5 | no end stop reached (2-wire motors: timeout) |

**Sleep:** the board sleeps when all of these hold for 30 s:
- ignition off
- no CAN traffic
- no phone connected and the pairing window closed
- no button use and no USB host connected

Before sleeping it parks the valves, cuts the valve supply and puts the CAN transceiver in standby. It wakes on ignition, CAN activity or the valve button, and then runs the self-test.

## BLE

The board advertises as `EVC-XXXX`, where XXXX is the end of its MAC address.

**Pairing:**
- New phones can pair only while the pairing window is open. It opens on a 5 s button hold, and also at wake-up if no phone is paired yet.
- Pairing uses LE Secure Connections with the passkey; Just Works pairing is refused.
- Up to 4 phones; a fifth replaces the oldest.

Everything in the EVC service needs a paired, authenticated link. iOS and Android show the passkey prompt the first time an app reads or writes it.

Service `5e3c0001-8f6a-4c2b-9d17-3a6e0b5f7c21`. All values are little-endian.

| UUID `5e3cXXXX-...` | Name | Access | Value |
|---|---|---|---|
| `0002` | Mode | read, write, notify | 1 byte: 0 Auto, 1 Open, 2 Closed |
| `0003` | Valve state | read, notify | 4 bytes: position 1, position 2, fault 1, fault 2. Position: 0 unknown, 1 closed, 2 opening, 3 open, 4 closing. Fault: see the table above (0 = none) |
| `0004` | Drive Select | read, notify | 1 byte: 0 Comfort, 1 Auto, 2 Dynamic, 3 Individual, 4 Efficiency, 255 unknown |
| `0005` | RPM | read, notify | uint16, 65535 = unknown. Notifies at most every 0.5 s, on changes of 50 or more |
| `0006` | Auto map | read, write, notify | 5 × (uint16 open RPM, uint16 close RPM), in Drive Select order. Writes with close ≥ open are rejected |
| `0007` | Diagnostics | read, notify (every 1 s) | 19 bytes, see below |

Diagnostics:

| Byte | Content |
|---|---|
| 0 | format version (1) |
| 1 | flags: bit 0 ignition, 1 CAN traffic, 2 pairing window open, 3 bench override, 4 Drive Select valid, 5 RPM valid, 6 generic passkey, 7 Auto holding park (CAN data missing) |
| 2, 3 | self-test valve 1, 2: 0 not run, 1 running, 2 passed, 3 failed |
| 4, 5 | self-test fault valve 1, 2 |
| 6–9 | current valve 1, 2 (uint16 mA) |
| 10–13 | learned travel time valve 1, 2 (uint16 ms, 2-wire motors) |
| 14–17 | uptime (uint32 s) |
| 18 | number of paired phones |

The standard Device Information service (manufacturer, model, firmware version) is readable without pairing. A generic app such as nRF Connect is enough to try everything.

## USB console

Open the serial monitor and type `help`. The main commands are `status`, `mode auto|open|closed`, `map`, `selftest`, `pair`, `unpair` and `can`. Bench tools for PWM valves:

- `pwm <1|2|all> <duty>`: drive the PWM line directly. This overrides everything until `pwm off`.
- `freq <hz>`: change the PWM frequency until the next reboot.

## Car definitions

Each car is one file in `main/cars/`. It gives the bus bitrate and these signals:
- **Drive Select:** CAN ID, byte, bit mask, the value for each mode, and optionally a timeout for slow messages. Values are `data[byte] & mask` exactly as `tools/find_signal.py` prints them, so its output can be copied in directly. For a DBC signal `start|len@1` that fits in one byte: byte = start / 8, mask = ((1 << len) − 1) << (start % 8).
- **Mode flag (optional):** one bit that, while set, overrides the Drive Select value with one mode. Use it for a mode the main signal doesn't report.
- **Engine RPM:** described the DBC way (start bit, length, byte order, scale, offset), so a line from an existing DBC file can be copied over. Optionally add the raw error value and a quality bit (VAG "QBit"). Either one makes the RPM unknown instead of a bogus number.

To add a car, add a file, add its `extern` in `car.h`, add a Kconfig choice, and select it in `car.c`.

### Audi A6 C7

The signals are from an Audi MLB DBC for the powertrain CAN (B8 / Q5 / D4 / C7). The valves follow Drive Select's **Engine sound** setting, as reported by the interior sound actuator:

| Use | Message | Signal | Decoding |
|---|---|---|---|
| Engine sound | `SAK_01` 0x5F8, 1 s | `SAK_Charisma_FahrPr` | byte 2 & 0x07: 1 Comfort, 2 Auto, 3 Dynamic (numbering assumed, see below). Valid for 2.5 s |
| Efficiency | `Motor_04` 0x107, 20 ms | `MO_Effizienzmodus` | byte 4 & 0x10 set = Efficiency, overrides the sound setting |
| RPM | `Motor_03` 0x105, 10–20 ms | `MO_Drehzahl_01` | bytes 2–3 little-endian × 0.25. 0xFFFF = error; `MO_QBit_Drehzahl_01` (byte 1 & 0x80) = substitute value |

"Charisma" is VAG's internal name for Drive Select.

**Individual:** the sound actuator reports the Engine sound chosen in Individual (Comfort, Auto or Dynamic), so the valves follow that, and the Individual line of the RPM map isn't used on this car.

**Requires the sound actuator.** Only cars that offer Engine sound in Drive Select have one. Without it, 0x5F8 never appears and Auto holds the park position. The DBC gives program numbers 1/2/3 = Comfort/Auto/Dynamic for the engine, gearbox and dampers, but not for the sound actuator, so the same numbering is assumed.

**Still to check on the car:** these are powertrain CAN messages, and the gateway may not forward them to the bus at the J2 tap. With the sniffer on J2 and the engine running, type `only 5F8 105 107`:
- All three should appear, and 105's bytes 2–3 should follow the revs.
- Then switch Engine sound through Comfort, Auto and Dynamic in Individual, and check that 5F8's byte 2 reads 1, 2, 3.

**Alternatives:**
- RPM: `Motor_12` (0xA8) carries the same signal at start bit 48.
- Drive Select: the engine's own program, `Motor_05` (0x30E) `MO_Charisma_FahrPr`, byte 5 & 0x07. With that one, Individual follows the Engine setting instead of Engine sound.
- If neither shows up, find Drive Select with `tools/find_signal.py` as described in the root README.
