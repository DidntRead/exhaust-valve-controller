// Valve button (cabin button on AUX_IN, or BOOT) and the two LEDs.
//
// Button: short press (< 1 s) toggles Open / Closed. Hold 1 s: back to Auto. Hold 5 s: pairing window.
// Hold 15 s: forget all phones. Holds act on release; the lamp flashes once as each threshold passes.
// Button lamp: on = valves open, off = closed (also in Auto); blinks while the pairing window is open.
// Status LED (D12): on = awake and fine, fast blink = self-test, N blinks + pause = fault code N.
#pragma once

#include <stdbool.h>

void ui_start(void);
bool ui_button_pressed(void);
void ui_off(void);   // both LEDs off and the UI task stopped (before deep sleep)
