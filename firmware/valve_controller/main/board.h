// Pin map of the exhaust valve controller board (ESP32-S3-WROOM-1-N8).
// Same map as firmware/can_sniffer/main/board.h. Keep both in sync with hardware/exhaust_valve_controller.kicad_sch.
#pragma once

#include "driver/gpio.h"

// CAN: U6 TJA1042T/3 (VCC 5 V, VIO 3.3 V)
#define PIN_CAN_TX      GPIO_NUM_15   // U6.1 TXD
#define PIN_CAN_RX      GPIO_NUM_16   // U6.4 RXD, also signals bus wake-up (low) while in standby
#define PIN_CAN_STB     GPIO_NUM_17   // U6.8 STB, R22 pull-up = standby. LOW = normal (receive) mode.

// Valve drivers: U4 / U5 DRV8876 (PMODE tied high = IN1/IN2 PWM mode, IMODE to GND = nFAULT on faults only)
#define PIN_DRV_NSLEEP  GPIO_NUM_18   // both nSLEEP, R20 pull-down = asleep
#define PIN_V1_IN1      GPIO_NUM_38   // IN1 high / IN2 low = OUT1 (VALVE1_A) +12 V, OUT2 (VALVE1_B) GND
#define PIN_V1_IN2      GPIO_NUM_39
#define PIN_V2_IN1      GPIO_NUM_41
#define PIN_V2_IN2      GPIO_NUM_42
#define PIN_V1_NFAULT   GPIO_NUM_40   // R15 pull-up, low = fault
#define PIN_V2_NFAULT   GPIO_NUM_21   // R19 pull-up, low = fault
#define PIN_V1_IPROPI   GPIO_NUM_4    // ADC1, current sense
#define PIN_V2_IPROPI   GPIO_NUM_5

// IPROPI mirrors 1000 uA per A of high-side current into R13 / R17 (1 kOhm): 1 mV at the ADC = 1 mA.
// VREF (R11 / R12 divider, 2.76 V) sets the DRV8876 current limit to about 2.7 A.
#define IPROPI_MA_PER_MV 1

// 12 V open-drain valve PWM outputs (Q2 / Q3, 2.2 kOhm pull-up to +12 V). GPIO high = line pulled low.
#define PIN_V1_PWM      GPIO_NUM_11   // J1.1
#define PIN_V2_PWM      GPIO_NUM_12   // J1.5

// Inputs from the car harness
#define PIN_IGN         GPIO_NUM_6    // J2.2 IGN_IN, divider + clamp, high = ignition on
#define PIN_AUX         GPIO_NUM_7    // J2.5 AUX_IN, cabin valve button to GND, low = pressed

// User interface
#define PIN_STATUS_LED  GPIO_NUM_47   // D12 (yellow) via R27, active high
#define PIN_BTN_LED     GPIO_NUM_48   // Q4/Q5 high-side driver to J2.6 BTN_LED (button lamp), active high
#define PIN_BOOT_BTN    GPIO_NUM_0    // SW2 BOOT, R8 pull-up, low = pressed. Works like the valve button after boot.
