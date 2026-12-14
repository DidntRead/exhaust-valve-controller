// The two valves: DRV8876 H-bridges, PWM outputs and current sense, one state machine per valve, and the
// self-test. Both valves always get the same target. The numeric enum values are part of the BLE protocol.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define VALVE_COUNT 2

typedef enum {
    VPOS_UNKNOWN = 0,
    VPOS_CLOSED = 1,
    VPOS_OPENING = 2,
    VPOS_OPEN = 3,
    VPOS_CLOSING = 4,
} vpos_t;

typedef enum {
    VFAULT_NONE = 0,
    VFAULT_DRIVER = 1,       // DRV8876 nFAULT: overcurrent, overtemperature or undervoltage
    VFAULT_NO_CURRENT = 2,   // no current at all: unplugged or no supply
    VFAULT_NO_MOTION = 3,    // PWM valve powered but no motor current when commanded (check PWM settings)
    VFAULT_JAMMED = 4,       // 2-wire motor stalled too early, twice
    VFAULT_TIMEOUT = 5,      // 2-wire motor never reached a stall
} vfault_t;

typedef enum {
    SELFTEST_NOT_RUN = 0,
    SELFTEST_RUNNING = 1,
    SELFTEST_PASSED = 2,
    SELFTEST_FAILED = 3,
} selftest_t;

typedef struct {
    vpos_t pos;
    vfault_t fault;            // current fault (VFAULT_NONE when fine)
    selftest_t selftest;
    vfault_t selftest_fault;   // first fault seen during the last self-test
    uint16_t current_ma;       // filtered supply current
    uint16_t travel_ms;        // 2-wire motor: learned full-travel time (0 = not learned)
} valve_status_t;

void valves_init(void);

// Wakes the drivers. PWM valves: also switches their 12 V supply on (H-bridge held at A = +12 V, B = GND).
void valves_power(bool on);
bool valves_powered(void);

// Moves both valves. Ignored while the self-test or the bench override runs, or while unpowered.
void valves_set_target(bool open);

// Self-test: closed, then open, then final_open. Results in valve_status_t.
void valves_selftest_start(bool final_open);
bool valves_selftest_running(void);

// A move or the self-test is in progress.
bool valves_busy(void);

void valves_get(int valve, valve_status_t *out);

// For the button lamp: true when a valve is open or opening.
bool valves_any_open(void);

// Bench tools (PWM valves only). valve: 0, 1, or -1 for both. duty_pct < 0 ends the override.
bool valves_bench_duty(int valve, int duty_pct);
bool valves_bench_active(void);
bool valves_set_pwm_freq(uint32_t hz);
uint32_t valves_pwm_freq(void);

const char *vpos_name(vpos_t p);
const char *vfault_name(vfault_t f);
const char *selftest_name(selftest_t s);
