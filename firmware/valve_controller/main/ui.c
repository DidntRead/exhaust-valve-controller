#include "ui.h"

#include "ble.h"
#include "board.h"
#include "control.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "valves.h"

#define UI_TICK_MS       10
#define DEBOUNCE_TICKS   3
#define FLASH_US         150000
#define HOLD_AUTO_MS     1000
#define HOLD_PAIR_MS     5000
#define HOLD_FORGET_MS   15000

static const char *TAG = "ui";

static volatile bool s_pressed;
static volatile bool s_off;

bool ui_button_pressed(void)
{
    return s_pressed;
}

static int hold_stage(int64_t held_ms)
{
    return held_ms >= HOLD_FORGET_MS ? 3 : held_ms >= HOLD_PAIR_MS ? 2 : held_ms >= HOLD_AUTO_MS ? 1 : 0;
}

static void on_release(int stage)
{
    switch (stage) {
    case 0:
        control_button_toggle();
        break;
    case 1:
        control_set_mode(EVC_MODE_AUTO);
        break;
    case 2:
        ble_pairing_open();
        break;
    default:
        ble_forget_all();
        break;
    }
}

// Status LED: fast blink during the self-test, else a blink code for the first valve fault, else steady on.
static bool status_led(int64_t now)
{
    if (valves_selftest_running()) {
        return (now / 100000) % 2 == 0;
    }
    int code = 0;
    for (int i = 0; i < VALVE_COUNT && code == 0; i++) {
        valve_status_t v;
        valves_get(i, &v);
        code = (int)v.fault;
    }
    if (code == 0) {
        return true;
    }
    int period_ms = code * 500 + 1500;   // code x (200 ms on, 300 ms off), then 1.5 s off
    int t = (int)((now / 1000) % period_ms);
    return t < code * 500 && t % 500 < 200;
}

static void ui_task(void *arg)
{
    (void)arg;
    bool stable = false;
    int cnt = 0;
    int64_t press_us = 0;
    int stage = 0;
    int64_t flash_until = 0;

    while (!s_off) {
        vTaskDelay(pdMS_TO_TICKS(UI_TICK_MS));
        int64_t now = esp_timer_get_time();

        bool raw = gpio_get_level(PIN_AUX) == 0 || gpio_get_level(PIN_BOOT_BTN) == 0;
        if (raw != stable) {
            if (++cnt >= DEBOUNCE_TICKS) {
                stable = raw;
                cnt = 0;
                if (stable) {
                    press_us = now;
                    stage = 0;
                } else {
                    ESP_LOGI(TAG, "button released after %lld ms", (long long)((now - press_us) / 1000));
                    on_release(stage);
                }
                control_activity();
            }
        } else {
            cnt = 0;
        }
        if (stable) {
            int s = hold_stage((now - press_us) / 1000);
            if (s > stage) {
                stage = s;
                flash_until = now + FLASH_US;   // tell the user this threshold has passed
            }
        }
        s_pressed = stable;

        bool lamp = valves_any_open();
        if (ble_pairing_is_open()) {
            lamp = (now / 250000) % 2 == 0;     // 2 Hz
        }
        if (now < flash_until) {
            lamp = !lamp;
        }
        gpio_set_level(PIN_BTN_LED, lamp ? 1 : 0);
        gpio_set_level(PIN_STATUS_LED, status_led(now) ? 1 : 0);
    }
    gpio_set_level(PIN_BTN_LED, 0);
    gpio_set_level(PIN_STATUS_LED, 0);
    vTaskDelete(NULL);
}

void ui_start(void)
{
    xTaskCreatePinnedToCore(ui_task, "ui", 3072, NULL, 4, NULL, 1);
}

void ui_off(void)
{
    s_off = true;   // the task turns the LEDs off and ends within one tick
    vTaskDelay(pdMS_TO_TICKS(3 * UI_TICK_MS));
    gpio_set_level(PIN_BTN_LED, 0);
    gpio_set_level(PIN_STATUS_LED, 0);
}
