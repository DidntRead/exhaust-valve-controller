// Per-car CAN message definitions. Each car is one file in cars/ holding a car_def_t; car.c picks the one
// selected in Kconfig. The firmware only listens: it never transmits on the car's bus.
//
// To add or finish a car, record captures with firmware/can_sniffer and tools/capture.py, then:
//  - Drive Select: run tools/find_signal.py. Copy the ID, byte, mask and the value printed for each mode
//    straight into a car_enum_signal_t. Values are compared as (data[byte] & mask), unshifted, which is how
//    find_signal.py prints them.
//  - RPM: find the value that tracks the revs and describe it the DBC way (start bit, length, byte order,
//    scale, offset). Definitions from an existing DBC file can be copied as they are.
//  - A DBC signal "start|len@1" (Intel) of 8 bits or fewer within one byte is byte = start / 8 and
//    mask = ((1 << len) - 1) << (start % 8).
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "evc.h"

#define CAR_SIGNAL_TODO 0xFFFFFFFFu   // id of a signal that is not decoded yet: never valid

typedef struct {
    uint8_t value;      // data[byte] & mask
    drive_mode_t mode;
} car_enum_value_t;

typedef struct {
    uint32_t id;                      // CAN ID, or CAR_SIGNAL_TODO
    bool ext;                         // 29-bit ID
    uint8_t byte;                     // 0..7
    uint8_t mask;                     // bits of that byte that hold the signal
    const car_enum_value_t *values;   // value -> mode; unlisted values count as unknown
    size_t value_count;
    uint16_t timeout_ms;              // stale after this long; 0 = CONFIG_EVC_CAN_TIMEOUT_MS. Set above the cycle time
} car_enum_signal_t;

typedef struct {
    uint8_t byte;
    uint8_t mask;                     // 0 = not used
} car_bit_t;

typedef struct {
    uint32_t id;                      // CAN ID, or CAR_SIGNAL_TODO
    bool ext;                         // 29-bit ID
    uint8_t start_bit;                // DBC numbering: LSB for Intel, MSB for Motorola
    uint8_t length;                   // 1..32 bits
    bool big_endian;                  // true = Motorola (DBC "@0"), false = Intel (DBC "@1")
    float scale;                      // physical = raw * scale + offset
    float offset;
    uint16_t timeout_ms;              // stale after this long; 0 = CONFIG_EVC_CAN_TIMEOUT_MS. Set above the cycle time
    bool has_error_raw;
    uint32_t error_raw;               // raw value that means "error" (DBC VAL_ "Fehler"/"Error"), if has_error_raw
    car_bit_t invalid_bit;            // same frame: set = substitute/init/error value (VAG "QBit"); mask 0 = none
} car_num_signal_t;

// Optional: a flag that, when set, overrides the Drive Select value with one mode (for modes the main
// signal does not report).
typedef struct {
    uint32_t id;                      // CAN ID
    bool ext;
    car_bit_t bit;                    // mask 0 (left out) = not used
    drive_mode_t mode;
} car_mode_flag_t;

typedef struct {
    const char *name;
    uint32_t bitrate;                 // bit/s of the bus at the J2 tap
    car_enum_signal_t drive_mode;     // required for Auto mode
    car_mode_flag_t mode_flag;        // optional, overrides drive_mode while set
    car_num_signal_t rpm;             // required for Auto mode (engine RPM)
} car_def_t;

// The car selected in Kconfig, or NULL for "None".
extern const car_def_t *const g_car;

// One extern per file in cars/.
extern const car_def_t car_audi_a6_c7;

static inline bool car_signal_defined(uint32_t id)
{
    return id != CAR_SIGNAL_TODO;
}
