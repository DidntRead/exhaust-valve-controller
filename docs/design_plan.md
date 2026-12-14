# Audi A6 C7 Dual Exhaust Valve Controller — PCB Design Plan

> [!NOTE]
> This is the original plan, kept for reference. The finished board in `hardware/` differs in a few places:
> - **Power:** LMR36510 low-Iq 5 V buck, then a TLV75733P 3.3 V LDO (not a 3.3 V buck plus 5 V LDO).
> - **Size:** 90 × 60 mm, 4 layers.
> - **J1** (Mini-Fit Jr 2×4): 12 V, GND, both valve outputs and two 12 V open-drain PWM outputs.
> - **J2** (Mini-Fit Jr 2×3): CAN-H/L, GND, IGN, AUX input and a button-LED output.
> - **No fuse on the board:** the fuse goes in the car's fuse box.
>
> The root `README.md` has the current pinout.

This plan outlines an automotive-grade PCB designed for the **Audi A6 C7 (4G)** rear-trunk fuse/module compartment to drive **two 2-wire 12V polarity-reversing electric Y-pipe cutout valves** via **Audi CAN bus** and **Bluetooth Low Energy (BLE)**.

All parts are chosen in **hand-solderable SMD packages** (0805 passives, SOIC-8, HTSSOP-16, DPAK, castellated module) that are also stocked for **turnkey JLCPCB PCBA**.

---

## 1. System Architecture

```mermaid
flowchart LR
    subgraph Car["Audi A6 C7 Rear Trunk"]
        BATT["+12V Fuse Tap (Term 30/15)"]
        IGN["IGN Sense (Term 15)"]
        CANBUS["A6 C7 CAN H / CAN L"]
    end

    subgraph Power["Power & Protection"]
        PROT["TVS + Ideal Diode Reverse-Pol + Bulk Filter"]
        BUCK["40V Sync Buck -> +3.3V"]
        LDO5["+5V LDO (CAN Bus Driver)"]
        USBC["USB-C (Bench Power & Native Flash)"]
    end

    subgraph Core["Control & Comms"]
        MCU["ESP32-S3-WROOM-1 (BLE 5 + TWAI CAN + Native USB)"]
        CANTX["Automotive CAN Transceiver (3.3V VIO + Standby)"]
    end

    subgraph Drivers["Dual Valve Power Stage"]
        HB1["H-Bridge #1 (DRV8876) + Current Sense"]
        HB2["H-Bridge #2 (DRV8876) + Current Sense"]
    end

    subgraph Exhaust["Underbody Harness"]
        V1["Left Y-Pipe Valve (2-Wire 12V)"]
        V2["Right Y-Pipe Valve (2-Wire 12V)"]
    end

    BATT --> PROT
    PROT --> BUCK --> MCU
    PROT --> LDO5 --> CANTX
    PROT --> HB1 & HB2
    USBC --> MCU
    IGN --> MCU
    CANBUS <--> CANTX <--> MCU
    MCU --> HB1 --> V1
    MCU --> HB2 --> V2
```

---

## 2. Key Circuit Blocks & Component Choices

### A. Automotive 12V Power Entry & Protection
- **Transient & Load-Dump Clamping**: Bidirectional automotive TVS (`SMBJ24CA` / `SMCJ24A`) + input fuse protection (7.5A–10A).
- **Zero-Loss Reverse-Polarity Protection**: High-side P-channel MOSFET (`AOD403` / `AO4407A`, 30V–40V low-$R_{DS(on)}$) with 12V gate-source Zener clamp, avoiding the ~2W heat loss of a series diode when both valves move simultaneously.
- **Rail Filtering**: Bulk low-ESR electrolytic capacitor (`220µF–470µF 35V`) + ceramic decoupling (`10µF 50V 1206 X7R` + `100nF 50V 0805 X7R`) placed close to the H-bridge motor supply pins.
- **Logic Supplies**:
  - **`+3.3V` Rail**: ≥36V-rated synchronous buck converter (SOIC-8, e.g., `LMR14020` / `TPS54360B` / `XL1509-3.3`, verified against live JLCPCB stock) so ESP32 BLE radio draw (~150 mA peaks) creates negligible heat even at 14.4V alternator voltage.
  - **`+5V` Auxiliary Rail**: Small high-voltage LDO (`HT7550` / `CJ78L05`, 50–100 mA) dedicated to the CAN transceiver's 5V bus side for true ISO 11898-2 VAG differential voltage levels.
  - **Bench USB-C Power**: 16-pin USB-C 2.0 receptacle with `5.1kΩ` CC resistors, ESD array (`USBLC6-2SC6`), and Schottky OR-ing to a small 3.3V LDO (`AP2112K-3.3` / `AMS1117-3.3`) so you can flash and test on your desk without 12V attached.

### B. Dual 2-Wire Y-Pipe Valve Drivers (Stall-Current Protected)
> [!IMPORTANT]
> Aftermarket 2-wire Y-pipe cutout motors typically lack feedback wires and hit hard mechanical end-stops (3A–5A stall). Relying purely on fixed timers wears out gears or leaves valves partially open.

- **2× Integrated H-Bridge Drivers (`DRV8876PWPR` or `DRV8874PWPR`, 4.5V–37V, 3.5A–6A peak, HTSSOP-16-EP)**:
  - **Proportional Current Mirror (`IPROPI`)**: Feeds directly into two ESP32-S3 ADC channels so firmware detects mechanical end-stops in milliseconds, auto-calibrates travel time, and alerts the smartphone app if a valve unplugs (`I ≈ 0`) or jams.
  - **Hardware Current Regulation (`VREF` / `ITRIP`)**: Caps peak inrush/stall current automatically in hardware even before firmware reacts.
  - **Fault & Sleep Pins (`nFAULT`, `nSLEEP`)**: Hardware overtemperature/short-circuit reporting and < 5 µA sleep current when parked.
  - **Harness Output Protection**: `22nF 100V` EMI snubber capacitors + `SMBJ24CA` TVS diodes across `V1+/V1-` and `V2+/V2-` to clamp inductive kickback from the 2–3 m underbody cables.

### C. Audi A6 C7 CAN Bus Interface
- **Transceiver**: Automotive High-Speed CAN transceiver in SOIC-8 with **3.3V `VIO`** and **Standby (`STB`)** control (e.g., `TJA1042T/3` or `TCAN1042HGV`).
  - *Why 5V `VCC` + 3.3V `VIO`?* Audi A6 C7 Comfort/Drive-Select/Powertrain CAN buses expect strict 5V differential dominant levels, while `VIO = 3.3V` interfaces directly to the ESP32-S3 TWAI pins without level shifters.
- **Bus Protection & Optional Termination**:
  - Dedicated CAN ESD protector (`PESD1CAN` / `NUP2105L`, SOT-23).
  - Common-mode choke (`ACT45B-510-2P` or `0Ω` bypass pads) for RF noise immunity.
  - **Jumper-selectable `120Ω` split termination** (`2 × 60.4Ω` + `4.7nF` to GND) — **OFF** when tapping the A6 C7 trunk CAN splice block (which is already terminated on the vehicle), **ON** for bench testing.

### D. MCU, Ignition Sense & Auxiliary Inputs
- **MCU**: **`ESP32-S3-WROOM-1-N8`** (BLE 5.0 for iOS/Android control, Wi-Fi for OTA firmware updates, built-in TWAI CAN 2.0B controller, and native USB-JTAG/Serial — no external UART bridge IC needed).
- **Protected `IGN_SENSE` + `AUX_IN` Channels**: Two opto/divider-clamped 12V digital inputs (`100kΩ / 22kΩ` divider + `100nF` filter + `3.3V` clamp) allowing:
  1. Ignition Terminal 15 wake/shutoff detection (e.g., auto-close valves for quiet cold starts when powered from constant Terminal 30).
  2. Optional physical cabin override switch if ever desired later.
- **Status LEDs**: `3.3V_PWR`, `CAN_RX`, and bidirectional polarity LEDs across `VALVE_1` and `VALVE_2` outputs (green = opening, red = closing) for instant visual diagnostics in the trunk.

---

## 3. Connectors & Mechanical Layout

| Connector / Feature | Proposed Default | Purpose |
| :--- | :--- | :--- |
| **Main Harness (`J1`)** | **8-pin Pluggable Terminal Block (3.81mm or 5.08mm Phoenix-style)** *or* **Molex Mini-Fit Jr. 2×4** | `+12V`, `GND`, `IGN_SENSE`, `AUX_IN`, `V1+`, `V1-`, `V2+`, `V2-` |
| **CAN Tap (`J2`)** | **3-pin Pluggable Terminal Block / JST-XH / Mini-Fit** | `CAN_H`, `CAN_L`, `CAN_GND` |
| **USB (`J3`)** | **USB Type-C (16-pin SMD)** | Firmware flashing, serial CAN monitor, bench power |
| **PCB Stackup & Size** | **4-Layer PCB (`85 mm × 55 mm`, 1.6 mm FR-4)** with 4× M3 mounting holes | Unbroken internal `GND` plane for H-bridge thermal spreading, clean CAN/BLE signal integrity, and standard JLCPCB promo pricing (< 100×100 mm) |

---

## 4. Execution Steps in KiCad

Once you approve this plan, I will execute the full design directly in the project workspace:

1. **Part Verification & Project Setup**: Query live JLCPCB/LCSC stock and footprints for every IC and connector, then initialize the KiCad project.
2. **Schematic Capture**: Build clean hierarchical or multi-block schematic sheets (Power & Protection, ESP32-S3 + USB-C + CAN, Dual DRV8876 Valve Drivers & Connectors) with LCSC part numbers attached.
3. **Electrical Verification (ERC & Design Audit)**: Run KiCad ERC, power-rail derating checks, and decoupling audits until zero errors remain.
4. **PCB Layout & Routing**: Define the 85×55 mm board outline, place high-current motor paths isolated from BLE antenna keep-out and differential CAN traces, pour thermal/ground planes with stitching vias, and route all nets.
5. **DRC & Manufacturing Package**: Run full JLCPCB DRC and export Gerbers, Drill files, BOM, and Pick-and-Place (CPL) files ready to upload.
