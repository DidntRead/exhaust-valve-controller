// Decides where the valves go (the arbiter) and when the board sleeps.
//
// Priority: ignition rules (park when the ignition is off), then the manual override (button or BLE), then
// Auto (Drive Select + RPM thresholds). The override ends when the ignition goes off. Faults are reported
// but don't block commands.
#pragma once

#include <stdbool.h>

#include "car_can.h"
#include "evc.h"
#include "sdkconfig.h"

#ifdef CONFIG_EVC_PARK_OPEN
#define EVC_PARK_IS_OPEN true
#else
#define EVC_PARK_IS_OPEN false
#endif

typedef struct {
    evc_mode_t mode;
    bool ignition;
    bool target_open;      // where the valves are being sent
    bool failsafe;         // Auto holds the park position because Drive Select or RPM is missing
    car_status_t car;
} control_status_t;

void control_start(void);

void control_set_mode(evc_mode_t mode);
evc_mode_t control_get_mode(void);

// Short press of the valve button: manual Open <-> Closed, opposite of where the valves are going now.
void control_button_toggle(void);

// Keeps the board awake for the sleep delay (button, BLE or console use).
void control_activity(void);

void control_get_status(control_status_t *out);
