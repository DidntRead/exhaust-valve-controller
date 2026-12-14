// Listen-only CAN reception and decoding of the selected car's signals (car.h). Never transmits or ACKs.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "evc.h"

typedef struct {
    bool running;                // CAN is on (a car is selected and the node started)
    drive_mode_t drive_mode;     // DRIVE_UNKNOWN when missing or stale
    uint16_t rpm;                // RPM_UNKNOWN when missing or stale
    bool drive_valid;
    bool rpm_valid;
    bool bus_alive;              // any frame within the last second
    int64_t last_frame_us;       // esp_timer time of the last frame of any ID, 0 = none since start
    uint32_t frames;             // all frames received since start
} car_status_t;

// Starts listening when a car is selected; otherwise keeps the transceiver in standby.
void car_can_start(void);

// Stops the node and puts the transceiver in standby (it then signals bus wake-up on RXD).
void car_can_stop(void);

void car_can_get(car_status_t *out);
