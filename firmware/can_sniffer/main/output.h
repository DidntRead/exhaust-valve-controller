// Everything the sniffer prints goes through one ring buffer to the native USB port (USB-Serial-JTAG).
// Lines are queued whole or not at all, so a slow or absent host drops lines instead of cutting them.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"

void out_init(void);

// Queue a complete line without waiting. Counts a drop when the buffer is full.
bool out_try(const char *s, size_t n);

// Same, but does not count a drop (used for the "lines dropped" notice itself).
bool out_try_nocount(const char *s, size_t n);

// Queue a complete line, waiting up to `wait` for space (command replies, notes).
bool out_wait(const char *s, size_t n, TickType_t wait);

// printf into the output (max 255 characters), waiting up to 200 ms for space.
void out_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

// Read bytes the host sent. Returns the number of bytes read (0 on timeout).
int in_read(uint8_t *buf, size_t n, TickType_t wait);

// Total number of lines dropped since boot because the host did not keep up.
uint32_t out_total_drops(void);
