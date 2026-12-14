#include "control.h"

#include <string.h>
#include <strings.h>

#include "ble.h"
#include "board.h"
#include "car.h"
#include "driver/usb_serial_jtag.h"
#include "esp_log.h"
#include "esp_sleep.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "settings.h"
#include "ui.h"
#include "valves.h"

#define CONTROL_TICK_MS  20
#define IGN_DEBOUNCE     3      // samples (60 ms)
#define PARK_TIMEOUT_US  (15 * 1000000LL)

static const char *TAG = "control";

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static evc_mode_t s_mode = EVC_MODE_AUTO;
static bool s_ign;
static bool s_target = EVC_PARK_IS_OPEN;
static bool s_failsafe;
static car_status_t s_car;
static bool s_auto_open = EVC_PARK_IS_OPEN;
static int64_t s_last_auto_move_us = -(int64_t)CONFIG_EVC_MIN_MOVE_INTERVAL_MS * 1000;
static int64_t s_activity_us;          // last button, BLE or console use (s_mux)

const char *evc_mode_name(evc_mode_t m)
{
    switch (m) {
    case EVC_MODE_AUTO: return "auto";
    case EVC_MODE_OPEN: return "open";
    case EVC_MODE_CLOSED: return "closed";
    default: return "?";
    }
}

static const char *const k_drive_names[DRIVE_MODE_COUNT] = {
    [DRIVE_COMFORT] = "comfort",
    [DRIVE_AUTO] = "auto",
    [DRIVE_DYNAMIC] = "dynamic",
    [DRIVE_INDIVIDUAL] = "individual",
    [DRIVE_EFFICIENCY] = "efficiency",
};

const char *drive_mode_name(drive_mode_t d)
{
    return d < DRIVE_MODE_COUNT ? k_drive_names[d] : "unknown";
}

bool drive_mode_parse(const char *s, drive_mode_t *out)
{
    for (int i = 0; i < DRIVE_MODE_COUNT; i++) {
        if (strcasecmp(s, k_drive_names[i]) == 0) {
            *out = (drive_mode_t)i;
            return true;
        }
    }
    return false;
}

void control_activity(void)
{
    int64_t now = esp_timer_get_time();
    taskENTER_CRITICAL(&s_mux);
    s_activity_us = now;
    taskEXIT_CRITICAL(&s_mux);
}

void control_set_mode(evc_mode_t mode)
{
    if (mode >= EVC_MODE_COUNT) {
        return;
    }
    taskENTER_CRITICAL(&s_mux);
    s_mode = mode;
    taskEXIT_CRITICAL(&s_mux);
    ESP_LOGI(TAG, "mode %s", evc_mode_name(mode));
    control_activity();
}

evc_mode_t control_get_mode(void)
{
    return s_mode;
}

void control_button_toggle(void)
{
    taskENTER_CRITICAL(&s_mux);
    evc_mode_t mode = s_target ? EVC_MODE_CLOSED : EVC_MODE_OPEN;
    s_mode = mode;
    taskEXIT_CRITICAL(&s_mux);
    ESP_LOGI(TAG, "button: mode %s", evc_mode_name(mode));
    control_activity();
}

void control_get_status(control_status_t *out)
{
    taskENTER_CRITICAL(&s_mux);
    out->mode = s_mode;
    out->ignition = s_ign;
    out->target_open = s_target;
    out->failsafe = s_failsafe;
    out->car = s_car;
    taskEXIT_CRITICAL(&s_mux);
}

// Auto mode with valid data: hysteresis between the open and close RPM of the current Drive Select mode.
static bool auto_wants_open(rpm_pair_t p, uint16_t rpm, bool open_now)
{
    if (p.open_rpm == RPM_ALWAYS_OPEN) {
        return true;
    }
    if (p.open_rpm == RPM_NEVER_OPEN) {
        return false;
    }
    return open_now ? rpm > p.close_rpm : rpm >= p.open_rpm;
}

#if CONFIG_EVC_SLEEP_DELAY_S > 0
static void go_to_sleep(void)
{
    ESP_LOGI(TAG, "ignition off and CAN quiet: parking the valves, then deep sleep");
    valves_set_target(EVC_PARK_IS_OPEN);
    int64_t t0 = esp_timer_get_time();
    while (valves_busy() && esp_timer_get_time() - t0 < PARK_TIMEOUT_US) {
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    valves_power(false);   // drivers asleep: PWM valves lose their supply
    car_can_stop();        // transceiver standby: RXD goes low on bus activity
    ui_off();
    vTaskDelay(pdMS_TO_TICKS(20));

    esp_sleep_enable_ext0_wakeup(PIN_IGN, 1);
    uint64_t low_pins = 1ULL << PIN_AUX;   // valve button
    if (g_car != NULL) {
        low_pins |= 1ULL << PIN_CAN_RX;
    }
    esp_sleep_enable_ext1_wakeup_io(low_pins, ESP_EXT1_WAKEUP_ANY_LOW);
    esp_deep_sleep_start();
}
#endif

static void control_task(void *arg)
{
    (void)arg;
    bool ign = gpio_get_level(PIN_IGN) != 0;
    bool ign_raw_prev = ign;
    int ign_cnt = 0;
    int64_t quiet_since = esp_timer_get_time();
    TickType_t last = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(CONTROL_TICK_MS));
        int64_t now = esp_timer_get_time();

        // Ignition input, debounced
        bool raw = gpio_get_level(PIN_IGN) != 0;
        ign_cnt = raw == ign_raw_prev ? ign_cnt + 1 : 0;
        ign_raw_prev = raw;
        if (ign_cnt >= IGN_DEBOUNCE && raw != ign) {
            ign = raw;
            ESP_LOGI(TAG, "ignition %s", ign ? "on" : "off");
            control_activity();
            if (!ign) {
                taskENTER_CRITICAL(&s_mux);
                s_mode = EVC_MODE_AUTO;   // the manual override ends at ignition off
                taskEXIT_CRITICAL(&s_mux);
            }
        }

        car_status_t car;
        car_can_get(&car);
        rpm_pair_t map[DRIVE_MODE_COUNT];
        settings_get_auto_map(map);

        taskENTER_CRITICAL(&s_mux);
        evc_mode_t mode = s_mode;
        bool target;
        bool failsafe = false;
        if (mode == EVC_MODE_OPEN) {
            target = true;
        } else if (mode == EVC_MODE_CLOSED) {
            target = false;
        } else if (!ign) {
            target = EVC_PARK_IS_OPEN;
            s_auto_open = target;
        } else if (!car.drive_valid || !car.rpm_valid) {
            failsafe = true;
            target = EVC_PARK_IS_OPEN;
            s_auto_open = target;
        } else {
            bool want = auto_wants_open(map[car.drive_mode], car.rpm, s_auto_open);
            if (want != s_auto_open && now - s_last_auto_move_us >= (int64_t)CONFIG_EVC_MIN_MOVE_INTERVAL_MS * 1000) {
                s_auto_open = want;
                s_last_auto_move_us = now;
            }
            target = s_auto_open;
        }
        s_ign = ign;
        s_target = target;
        s_failsafe = failsafe;
        s_car = car;
        int64_t activity_us = s_activity_us;
        taskEXIT_CRITICAL(&s_mux);

        if (!valves_selftest_running() && !valves_bench_active()) {
            valves_set_target(target);
        }

#if CONFIG_EVC_SLEEP_DELAY_S > 0
        const int64_t delay_us = (int64_t)CONFIG_EVC_SLEEP_DELAY_S * 1000000;
        bool can_active = car.running && car.last_frame_us != 0 && now - car.last_frame_us < delay_us;
        bool stay = ign || can_active || ble_connection_count() > 0 || ble_pairing_is_open() ||
                    ui_button_pressed() || now - activity_us < delay_us || usb_serial_jtag_is_connected() ||
                    valves_busy() || valves_bench_active();
        if (stay) {
            quiet_since = now;
        } else if (now - quiet_since >= delay_us) {
            go_to_sleep();
        }
#else
        (void)quiet_since;
        (void)activity_us;
#endif
    }
}

void control_start(void)
{
    control_activity();
    xTaskCreatePinnedToCore(control_task, "control", 4096, NULL, 5, NULL, 1);
}
