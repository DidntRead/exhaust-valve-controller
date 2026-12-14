// CAN bus sniffer for the exhaust valve controller board.
//
// Puts every output in a safe state (valve drivers asleep, PWM outputs off), takes the TJA1042 out of
// standby and listens to the bus in TWAI listen-only mode. Frames go to the USB-C port as a candump log
// or as SLCAN for PC tools. See ../README.md.

#include "board.h"
#include "console.h"
#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "output.h"
#include "sniffer.h"

static void board_safe_init(void)
{
    // Outputs driven LOW: valve drivers asleep, H-bridge inputs low (coast), 12 V PWM outputs off,
    // LEDs off, and CAN STB low = TJA1042 normal mode (needed to receive; TX stays recessive).
    static const gpio_num_t k_low_outputs[] = {
        PIN_DRV_NSLEEP, PIN_V1_IN1, PIN_V1_IN2, PIN_V2_IN1, PIN_V2_IN2,
        PIN_V1_PWM, PIN_V2_PWM, PIN_BTN_LED, PIN_STATUS_LED, PIN_CAN_STB,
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

void app_main(void)
{
    board_safe_init();

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    esp_log_level_set("*", ESP_LOG_WARN);   // keep IDF log lines out of the capture

    out_init();
    sniffer_start(sniffer_saved_bitrate());
    console_start();
    console_banner();
}
