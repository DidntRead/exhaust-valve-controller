// Valve controller firmware for the exhaust valve controller board. See ../README.md.
//
// Start-up (power-on and every wake from deep sleep): safe outputs, settings, valve drivers on, CAN in
// listen-only mode, valve self-test, then the controller, BLE, button/LEDs and the USB console.

#include "ble.h"
#include "board.h"
#include "car.h"
#include "car_can.h"
#include "console.h"
#include "control.h"
#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_sleep.h"
#include "nvs_flash.h"
#include "settings.h"
#include "ui.h"
#include "valves.h"
#include "version.h"

#if CONFIG_EVC_VALVE_OEM_PWM
#define VALVE_TYPE_NAME "OEM 3-pin PWM"
#else
#define VALVE_TYPE_NAME "2-wire motor"
#endif

static const char *TAG = "main";

static void board_safe_init(void)
{
    // Driven LOW: valve drivers asleep, H-bridge inputs low (coast), PWM outputs off, LEDs off.
    static const gpio_num_t k_low_outputs[] = {
        PIN_DRV_NSLEEP, PIN_V1_IN1, PIN_V1_IN2, PIN_V2_IN1, PIN_V2_IN2,
        PIN_V1_PWM, PIN_V2_PWM, PIN_BTN_LED, PIN_STATUS_LED,
    };
    for (size_t i = 0; i < sizeof k_low_outputs / sizeof k_low_outputs[0]; i++) {
        gpio_num_t pin = k_low_outputs[i];
        gpio_set_level(pin, 0);
        gpio_config_t c = {
            .pin_bit_mask = 1ULL << pin,
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        ESP_ERROR_CHECK(gpio_config(&c));
        gpio_set_level(pin, 0);
    }

    // CAN transceiver in standby until CAN starts.
    gpio_set_level(PIN_CAN_STB, 1);
    gpio_config_t stb = {
        .pin_bit_mask = 1ULL << PIN_CAN_STB,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&stb));
    gpio_set_level(PIN_CAN_STB, 1);

    // Inputs; all have external pull resistors or dividers on the board.
    gpio_config_t in = {
        .pin_bit_mask = (1ULL << PIN_BOOT_BTN) | (1ULL << PIN_IGN) | (1ULL << PIN_AUX) |
                        (1ULL << PIN_V1_NFAULT) | (1ULL << PIN_V2_NFAULT),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&in));
}

static void log_wake_reason(void)
{
    uint32_t causes = esp_sleep_get_wakeup_causes();
    if (causes & (1u << ESP_SLEEP_WAKEUP_EXT0)) {
        ESP_LOGI(TAG, "woke up: ignition on");
    } else if (causes & (1u << ESP_SLEEP_WAKEUP_EXT1)) {
        uint64_t pins = esp_sleep_get_ext1_wakeup_status();
        ESP_LOGI(TAG, "woke up: %s", (pins & (1ULL << PIN_AUX)) ? "valve button" : "CAN bus activity");
    } else {
        ESP_LOGI(TAG, "power-on or reset");
    }
}

void app_main(void)
{
    board_safe_init();

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    ESP_LOGI(TAG, "%s %s | car: %s | valves: %s", FW_NAME, FW_VERSION, g_car ? g_car->name : "none (bench)",
             VALVE_TYPE_NAME);
    log_wake_reason();
    if (ble_passkey_is_default()) {
        ESP_LOGW(TAG, "built with the generic BLE passkey 111111: set EVC_BLE_PASSKEY or ble_passkey.txt and rebuild");
    }

    settings_init();
    valves_init();
    valves_power(true);
    car_can_start();
    valves_selftest_start(EVC_PARK_IS_OPEN);   // runs in the background; the controller takes over after it
    control_start();
    ble_start();
    ui_start();
    console_start();
}
