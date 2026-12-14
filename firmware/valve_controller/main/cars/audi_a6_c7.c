// Audi A6 C7 (4G), 2011-2018.
//
// No public source documents these messages for this car, so they have to be decoded from captures taken
// on the car (see the root README, "Finding the drive select CAN message"). Until they are filled in, both
// signals stay CAR_SIGNAL_TODO: Auto mode then holds the park position, and the button and BLE still work.
//
// Example of a filled-in Drive Select signal, for find_signal.py output like
//      ID  byte  bits  mask  changes  same-label  values per segment
//     3C0    b2   0-2  0x07    5/5       yes      01 | 02 | 03 | 01 | 02 | 03
// with segments labelled comfort, auto, dynamic, ...:
//
//     static const car_enum_value_t k_drive_values[] = {
//         { 0x01, DRIVE_COMFORT }, { 0x02, DRIVE_AUTO }, { 0x03, DRIVE_DYNAMIC },
//     };
//     .drive_mode = { .id = 0x3C0, .byte = 2, .mask = 0x07,
//                     .values = k_drive_values, .value_count = sizeof k_drive_values / sizeof k_drive_values[0] },
//
// (0x3C0 and the values above are made up, not real Audi data.)

#include "car.h"

const car_def_t car_audi_a6_c7 = {
    .name = "Audi A6 C7 (4G)",
    .bitrate = 500000,
    .drive_mode = {
        .id = CAR_SIGNAL_TODO,   // TODO: decode from captures
    },
    .rpm = {
        .id = CAR_SIGNAL_TODO,   // TODO: decode from captures
        .length = 16,
        .scale = 1.0f,
    },
};
