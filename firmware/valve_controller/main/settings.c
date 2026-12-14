#include "settings.h"

#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "nvs.h"

#define NVS_NS       "evc"
#define MAP_KEY      "automap"
#define MAP_VERSION  1

static const char *TAG = "settings";

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static rpm_pair_t s_map[DRIVE_MODE_COUNT];
static uint16_t s_travel[2];

// Defaults agreed for the Audi: Comfort and Efficiency never open, Dynamic always open.
static const rpm_pair_t k_default_map[DRIVE_MODE_COUNT] = {
    [DRIVE_COMFORT] = { RPM_NEVER_OPEN, 0 },
    [DRIVE_AUTO] = { 3000, 2500 },
    [DRIVE_DYNAMIC] = { RPM_ALWAYS_OPEN, 0 },
    [DRIVE_INDIVIDUAL] = { 2500, 2000 },
    [DRIVE_EFFICIENCY] = { RPM_NEVER_OPEN, 0 },
};

typedef struct __attribute__((packed)) {
    uint8_t version;
    rpm_pair_t map[DRIVE_MODE_COUNT];
} map_blob_t;

static const char *travel_key(int valve)
{
    return valve == 0 ? "travel1" : "travel2";
}

static void save_map(const rpm_pair_t map[DRIVE_MODE_COUNT])
{
    map_blob_t blob = { .version = MAP_VERSION };
    memcpy(blob.map, map, sizeof blob.map);
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGE(TAG, "can't open NVS");
        return;
    }
    if (nvs_set_blob(h, MAP_KEY, &blob, sizeof blob) != ESP_OK || nvs_commit(h) != ESP_OK) {
        ESP_LOGE(TAG, "can't save the auto map");
    }
    nvs_close(h);
}

void settings_init(void)
{
    memcpy(s_map, k_default_map, sizeof s_map);
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) {
        return;   // nothing saved yet
    }
    map_blob_t blob;
    size_t len = sizeof blob;
    if (nvs_get_blob(h, MAP_KEY, &blob, &len) == ESP_OK && len == sizeof blob && blob.version == MAP_VERSION) {
        rpm_pair_t map[DRIVE_MODE_COUNT];
        memcpy(map, blob.map, sizeof map);   // aligned copy of the packed field
        if (settings_auto_map_valid(map)) {
            memcpy(s_map, map, sizeof s_map);
        }
    }
    for (int i = 0; i < 2; i++) {
        uint16_t v = 0;
        if (nvs_get_u16(h, travel_key(i), &v) == ESP_OK) {
            s_travel[i] = v;
        }
    }
    nvs_close(h);
}

void settings_get_auto_map(rpm_pair_t out[DRIVE_MODE_COUNT])
{
    taskENTER_CRITICAL(&s_mux);
    memcpy(out, s_map, sizeof s_map);
    taskEXIT_CRITICAL(&s_mux);
}

bool settings_auto_map_valid(const rpm_pair_t map[DRIVE_MODE_COUNT])
{
    for (int i = 0; i < DRIVE_MODE_COUNT; i++) {
        uint16_t open = map[i].open_rpm;
        if (open != RPM_ALWAYS_OPEN && open != RPM_NEVER_OPEN && map[i].close_rpm >= open) {
            return false;
        }
    }
    return true;
}

bool settings_set_auto_map(const rpm_pair_t map[DRIVE_MODE_COUNT])
{
    if (!settings_auto_map_valid(map)) {
        return false;
    }
    taskENTER_CRITICAL(&s_mux);
    memcpy(s_map, map, sizeof s_map);
    taskEXIT_CRITICAL(&s_mux);
    save_map(map);
    return true;
}

void settings_reset_auto_map(void)
{
    settings_set_auto_map(k_default_map);
}

uint16_t settings_get_travel_ms(int valve)
{
    return (valve == 0 || valve == 1) ? s_travel[valve] : 0;
}

void settings_set_travel_ms(int valve, uint16_t ms)
{
    if (valve != 0 && valve != 1) {
        return;
    }
    uint16_t old = s_travel[valve];
    s_travel[valve] = ms;
    if (old != 0 && abs((int)ms - (int)old) * 10 <= (int)old) {
        return;   // within 10 %: keep the flash copy
    }
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u16(h, travel_key(valve), ms);
        nvs_commit(h);
        nvs_close(h);
    }
}
