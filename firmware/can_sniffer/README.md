# CAN sniffer firmware

Turns the exhaust valve controller board into a **listen-only USB-CAN sniffer**. Use it to find the CAN messages you need, such as the Audi drive select mode, before writing the real valve firmware.

- **Listen-only:** the ESP32-S3 TWAI controller runs in listen-only mode (`esp_twai` driver). It never transmits and never ACKs, so the car can't see it on the bus. SLCAN transmit commands are refused.
- **Valves held off:** both DRV8876 drivers stay asleep (nSLEEP low), the H-bridge inputs are low, and the 12 V PWM outputs are off.
- **Output over USB-C:** everything goes over the native USB port (USB-Serial-JTAG); no extra driver is needed on Windows 10/11, macOS or Linux.

## Build and flash

Use [PlatformIO](https://platformio.org/) (VS Code extension or `pip install platformio`):

```sh
cd firmware/can_sniffer
pio run -t upload          # first time: hold BOOT, tap EN, release BOOT if upload can't connect
pio device monitor         # 'help' + Enter for commands
```

Plain ESP-IDF works too: `idf.py set-target esp32s3 build flash monitor`. It needs ESP-IDF 5.5 or newer, for the `esp_twai` driver; it was built with 6.1.1.

## Connecting to the car

| Board | Car |
|---|---|
| J2.1 CAN_H | CAN high |
| J2.4 CAN_L | CAN low |
| J2.3 GND | chassis or vehicle ground |
| J1.2 +12V_IN / J1.6 GND | fused 12 V (or power the board from USB-C on the bench) |

- **Leave the 120 Ω termination jumper JP1 open.** The car's bus is already terminated.
- **Don't use the OBD port.** On the A6 C7 it sits behind the gateway (J533) and normally carries only diagnostic traffic. Tap the bus you want to watch (powertrain, comfort, etc.) directly, e.g. at a module connector.
- **Use a laptop on battery power.** A mains-powered laptop plus the car's ground can create a ground loop through the USB cable.
- **Check the bitrate.** Most VAG high-speed buses of this era run at 500 kbit/s. If you see no frames, run `bitrate auto`.

## Output modes

There are two output modes.

`mode candump` (the default) prints every frame in Linux can-utils log format. Lines starting with `#` are comments:

```
(12.003456) can0 3C0#0102030405060708
# MARK 3 15.250000 dynamic
```

`mode slcan`, or any SLCAN command such as `S6` / `O`, switches to the LAWICEL/SLCAN protocol. That lets PC tools use the board as a listen-only USB-CAN adapter, for example python-can (`interface="slcan"`), cangaroo, SavvyCAN (LAWICEL connection) or Linux `slcand`. `mode candump` switches back.

## Commands

| Command | |
|---|---|
| `help` | list commands |
| `mode candump\|slcan` | output mode |
| `bitrate [kbit/s\|auto]` | show or set the bitrate (saved in flash); `auto` probes 500, 250, 125, 100, 1000, 800 and 50 kbit/s |
| `mark [label]`, `m` | insert a MARK line; the **BOOT button** does the same |
| `only <id> [id …]`, `only off` | candump mode: show only these IDs (hex) |
| `ids` | every ID seen, with frame count, rate and last data |
| `stats` | counters, bus state, error counters, ignition input |

The status LED (D12) flickers while frames arrive, blinks briefly every 2 s when the bus is quiet, and stays on for 0.4 s after a MARK.

## Finding the drive select message

1. Connect, switch the ignition on, and check that `stats` shows frames.
2. Run `python tools/capture.py COM5` and start in Comfort. For each mode change, type its name and press Enter (e.g. `dynamic`), then switch. Wait about 10 s per mode and go through every mode twice. Then run:

   ```sh
   python tools/find_signal.py captures/can-....log --start-label comfort
   ```

   It ranks the bits that are constant within each mode, change at every mark, and repeat the same value for the same mode.
3. Confirm with `only <ID>` while switching again.

Logs are saved to `captures/`, which is git-ignored. Car logs can contain the VIN and other identifying data, so check before sharing one.
