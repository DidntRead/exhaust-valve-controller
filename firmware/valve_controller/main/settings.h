// Settings kept in flash (NVS namespace "evc"): the Auto mode RPM map and the learned motor travel times.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "evc.h"

void settings_init(void);

void settings_get_auto_map(rpm_pair_t out[DRIVE_MODE_COUNT]);

// True when every mode is "always", "never", or has close_rpm < open_rpm.
bool settings_auto_map_valid(const rpm_pair_t map[DRIVE_MODE_COUNT]);

// Checks and saves. Returns false (and changes nothing) when the map is invalid.
bool settings_set_auto_map(const rpm_pair_t map[DRIVE_MODE_COUNT]);

void settings_reset_auto_map(void);

// Learned full-travel time of a 2-wire motor valve (0 = not learned yet).
uint16_t settings_get_travel_ms(int valve);

// Saves only when the value moved by more than 10 %, to spare the flash.
void settings_set_travel_ms(int valve, uint16_t ms);
