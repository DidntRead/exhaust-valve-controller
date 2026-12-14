#include "car_can.h"

#include <string.h>

#include "board.h"
#include "car.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#define RX_QUEUE_LEN 32

static const char *TAG = "can";

typedef struct {
    uint32_t id;
    uint8_t dlc;
    bool ext;
    uint8_t data[8];
} rx_frame_t;

// Read by the interrupt handler, which runs from IRAM even while flash is busy: keep these in DRAM
// (copies of the car definition, which lives in flash).
static uint32_t s_drive_id = CAR_SIGNAL_TODO;
static bool s_drive_ext;
static uint32_t s_rpm_id = CAR_SIGNAL_TODO;
static bool s_rpm_ext;
static uint32_t s_flag_id = CAR_SIGNAL_TODO;
static bool s_flag_ext;
static QueueHandle_t s_rxq;
static volatile uint32_t s_frames;

static twai_node_handle_t s_node;
static TaskHandle_t s_task;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static bool s_running;
static drive_mode_t s_drive = DRIVE_UNKNOWN;
static int64_t s_drive_us;
static uint16_t s_rpm = RPM_UNKNOWN;     // RPM_UNKNOWN also when the car reported an error value
static int64_t s_rpm_us;
static bool s_flag;
static int64_t s_flag_us;
static int64_t s_last_frame_us;

static bool IRAM_ATTR on_rx_done(twai_node_handle_t node, const twai_rx_done_event_data_t *edata, void *user_ctx)
{
    (void)edata;
    (void)user_ctx;
    rx_frame_t f;
    twai_frame_t frame = {
        .buffer = f.data,
        .buffer_len = sizeof f.data,
    };
    if (twai_node_receive_from_isr(node, &frame) != ESP_OK) {
        return false;
    }
    s_frames++;
    f.id = frame.header.id;
    f.ext = frame.header.ide;
    f.dlc = frame.header.dlc > 8u ? 8u : (uint8_t)frame.header.dlc;
    bool wanted = (f.id == s_drive_id && f.ext == s_drive_ext) || (f.id == s_rpm_id && f.ext == s_rpm_ext) ||
                  (f.id == s_flag_id && f.ext == s_flag_ext);
    if (frame.header.rtr || !wanted) {
        return false;
    }
    BaseType_t woken = pdFALSE;
    xQueueSendFromISR(s_rxq, &f, &woken);   // a full queue drops the frame; the next one replaces it
    return woken == pdTRUE;
}

// Bits of a DBC-style signal. Returns false when the signal does not fit in the frame.
static bool extract_bits(const uint8_t *d, uint8_t dlc, uint8_t start, uint8_t len, bool big_endian, uint32_t *out)
{
    if (len == 0u || len > 32u) {
        return false;
    }
    uint32_t v = 0;
    int bit = start;
    for (uint8_t i = 0; i < len; i++) {
        if (bit < 0 || bit >= dlc * 8) {
            return false;
        }
        uint32_t b = (d[bit / 8] >> (bit % 8)) & 1u;
        if (big_endian) {
            // Motorola: start is the MSB; walk down within a byte, then to the top bit of the next byte.
            v = (v << 1) | b;
            bit = (bit % 8 == 0) ? bit + 15 : bit - 1;
        } else {
            v |= b << i;
            bit++;
        }
    }
    *out = v;
    return true;
}

static void decode(const rx_frame_t *f, int64_t now)
{
    const car_enum_signal_t *dm = &g_car->drive_mode;
    if (car_signal_defined(dm->id) && f->id == dm->id && f->ext == dm->ext && dm->byte < f->dlc) {
        uint8_t v = f->data[dm->byte] & dm->mask;
        drive_mode_t mode = DRIVE_UNKNOWN;
        for (size_t i = 0; i < dm->value_count; i++) {
            if (dm->values[i].value == v) {
                mode = dm->values[i].mode;
                break;
            }
        }
        taskENTER_CRITICAL(&s_mux);
        s_drive = mode;
        s_drive_us = now;
        taskEXIT_CRITICAL(&s_mux);
    }
    const car_mode_flag_t *mf = &g_car->mode_flag;
    if (car_signal_defined(s_flag_id) && f->id == s_flag_id && f->ext == s_flag_ext && mf->bit.byte < f->dlc) {
        bool set = (f->data[mf->bit.byte] & mf->bit.mask) != 0;
        taskENTER_CRITICAL(&s_mux);
        s_flag = set;
        s_flag_us = now;
        taskEXIT_CRITICAL(&s_mux);
    }
    const car_num_signal_t *r = &g_car->rpm;
    uint32_t raw;
    if (car_signal_defined(r->id) && f->id == r->id && f->ext == r->ext &&
        extract_bits(f->data, f->dlc, r->start_bit, r->length, r->big_endian, &raw)) {
        float rpm = (float)raw * r->scale + r->offset;
        uint16_t v = rpm < 0.0f ? 0u : rpm > 65534.0f ? 65534u : (uint16_t)rpm;
        bool error = (r->has_error_raw && raw == r->error_raw) ||
                     (r->invalid_bit.mask != 0 && r->invalid_bit.byte < f->dlc &&
                      (f->data[r->invalid_bit.byte] & r->invalid_bit.mask) != 0);
        if (error) {
            v = RPM_UNKNOWN;   // the car says the value is not valid: don't act on it
        }
        taskENTER_CRITICAL(&s_mux);
        s_rpm = v;
        s_rpm_us = now;
        taskEXIT_CRITICAL(&s_mux);
    }
}

static void can_task(void *arg)
{
    (void)arg;
    uint32_t seen = 0;
    for (;;) {
        rx_frame_t f;
        bool got = xQueueReceive(s_rxq, &f, pdMS_TO_TICKS(100)) == pdTRUE;
        int64_t now = esp_timer_get_time();
        if (got) {
            decode(&f, now);
        }
        uint32_t n = s_frames;
        if (n != seen) {
            seen = n;
            taskENTER_CRITICAL(&s_mux);
            s_last_frame_us = now;
            taskEXIT_CRITICAL(&s_mux);
        }
    }
}

void car_can_start(void)
{
    if (g_car == NULL) {
        gpio_set_level(PIN_CAN_STB, 1);   // standby
        ESP_LOGI(TAG, "no car selected: CAN off");
        return;
    }
    if (s_running) {
        return;
    }
    s_drive_id = g_car->drive_mode.id;
    s_drive_ext = g_car->drive_mode.ext;
    s_rpm_id = g_car->rpm.id;
    s_rpm_ext = g_car->rpm.ext;
    // A car that leaves mode_flag out has id 0 and mask 0: treat a zero mask as "not used".
    s_flag_id = g_car->mode_flag.bit.mask != 0 ? g_car->mode_flag.id : CAR_SIGNAL_TODO;
    s_flag_ext = g_car->mode_flag.ext;
    if (s_rxq == NULL) {
        s_rxq = xQueueCreate(RX_QUEUE_LEN, sizeof(rx_frame_t));
        configASSERT(s_rxq != NULL);
    }

    gpio_set_level(PIN_CAN_STB, 0);   // TJA1042 normal mode (needed to receive; TX stays recessive)
    twai_onchip_node_config_t cfg = {
        .io_cfg = {
            .tx = PIN_CAN_TX,
            .rx = PIN_CAN_RX,
            .quanta_clk_out = GPIO_NUM_NC,      // must be NC: 0 would claim GPIO0 (BOOT button)
            .bus_off_indicator = GPIO_NUM_NC,
        },
        .bit_timing = { .bitrate = g_car->bitrate },
        .tx_queue_depth = 0,                    // no TX queue: listen-only
        .flags = {
            .enable_listen_only = 1,            // no transmissions and no acknowledgements
        },
    };
    twai_event_callbacks_t cbs = {
        .on_rx_done = on_rx_done,
    };
    if (twai_new_node_onchip(&cfg, &s_node) != ESP_OK) {
        ESP_LOGE(TAG, "can't create the TWAI node");
        return;
    }
    if (twai_node_register_event_callbacks(s_node, &cbs, NULL) != ESP_OK || twai_node_enable(s_node) != ESP_OK) {
        ESP_LOGE(TAG, "can't start the TWAI node");
        twai_node_delete(s_node);
        s_node = NULL;
        return;
    }
    s_running = true;
    if (s_task == NULL) {
        xTaskCreatePinnedToCore(can_task, "can", 3072, NULL, 6, &s_task, 1);
    }
    ESP_LOGI(TAG, "%s, %u kbit/s, listen-only. Drive Select %s, RPM %s", g_car->name,
             (unsigned)(g_car->bitrate / 1000u), car_signal_defined(s_drive_id) ? "defined" : "TODO",
             car_signal_defined(s_rpm_id) ? "defined" : "TODO");
}

void car_can_stop(void)
{
    if (s_running) {
        s_running = false;
        twai_node_disable(s_node);
        twai_node_delete(s_node);
        s_node = NULL;
    }
    gpio_set_level(PIN_CAN_STB, 1);
}

void car_can_get(car_status_t *out)
{
    int64_t now = esp_timer_get_time();
    const int64_t timeout_us = (int64_t)CONFIG_EVC_CAN_TIMEOUT_MS * 1000;
    int64_t drive_timeout_us = timeout_us;
    int64_t rpm_timeout_us = timeout_us;
    if (g_car != NULL && g_car->drive_mode.timeout_ms != 0) {
        drive_timeout_us = (int64_t)g_car->drive_mode.timeout_ms * 1000;
    }
    if (g_car != NULL && g_car->rpm.timeout_ms != 0) {
        rpm_timeout_us = (int64_t)g_car->rpm.timeout_ms * 1000;
    }
    taskENTER_CRITICAL(&s_mux);
    drive_mode_t drive = s_drive;
    int64_t drive_us = s_drive_us;
    uint16_t rpm = s_rpm;
    int64_t rpm_us = s_rpm_us;
    bool flag = s_flag;
    int64_t flag_us = s_flag_us;
    int64_t last = s_last_frame_us;
    taskEXIT_CRITICAL(&s_mux);

    // The mode flag, while fresh and set, overrides the Drive Select value.
    if (s_running && flag && flag_us != 0 && now - flag_us < timeout_us) {
        drive = g_car->mode_flag.mode;
        drive_us = flag_us;
        drive_timeout_us = timeout_us;
    }

    memset(out, 0, sizeof *out);
    out->running = s_running;
    out->frames = s_frames;
    out->last_frame_us = last;
    out->bus_alive = s_running && last != 0 && now - last < 1000000;
    out->drive_valid = s_running && drive_us != 0 && now - drive_us < drive_timeout_us && drive != DRIVE_UNKNOWN;
    out->drive_mode = out->drive_valid ? drive : DRIVE_UNKNOWN;
    out->rpm_valid = s_running && rpm_us != 0 && now - rpm_us < rpm_timeout_us && rpm != RPM_UNKNOWN;
    out->rpm = out->rpm_valid ? rpm : RPM_UNKNOWN;
}
