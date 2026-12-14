// Types shared by the modules. The numeric values are part of the BLE protocol (see README.md): don't renumber.
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    EVC_MODE_AUTO = 0,     // follow Drive Select and RPM
    EVC_MODE_OPEN = 1,     // manual override
    EVC_MODE_CLOSED = 2,   // manual override
    EVC_MODE_COUNT
} evc_mode_t;

typedef enum {
    DRIVE_COMFORT = 0,
    DRIVE_AUTO = 1,
    DRIVE_DYNAMIC = 2,
    DRIVE_INDIVIDUAL = 3,
    DRIVE_EFFICIENCY = 4,
    DRIVE_MODE_COUNT = 5,
    DRIVE_UNKNOWN = 0xFF,
} drive_mode_t;

// Auto mode, per Drive Select mode: open at RPM >= open_rpm, close at RPM <= close_rpm.
typedef struct {
    uint16_t open_rpm;
    uint16_t close_rpm;
} rpm_pair_t;

#define RPM_ALWAYS_OPEN 0u        // open_rpm value: always open in this mode
#define RPM_NEVER_OPEN  0xFFFFu   // open_rpm value: never open in this mode
#define RPM_UNKNOWN     0xFFFFu   // RPM value when CAN gives none

const char *evc_mode_name(evc_mode_t m);
const char *drive_mode_name(drive_mode_t d);
bool drive_mode_parse(const char *s, drive_mode_t *out);
