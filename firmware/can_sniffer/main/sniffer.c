#include "sniffer.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "board.h"
#include "esp_attr.h"
#include "esp_timer.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"
#include "fmt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"
#include "output.h"

#define DEFAULT_BITRATE   500000u
#define RX_QUEUE_LEN      512            // frames buffered between the TWAI interrupt and the CAN task

#define TBL_SLOTS         512u           // hash table size, power of two
#define TBL_MAX           384u           // max IDs tracked (cars use ~50-200 per bus)
#define KEY_USED          (1u << 30)
#define KEY_EXT           (1u << 31)
#define ID_MASK           0x1FFFFFFFu

#define MAX_ONLY          16

// One received frame, as handed from the TWAI interrupt to the CAN task.
typedef struct {
    int64_t t_us;                        // receive time, esp_timer microseconds (same clock as MARK lines)
    uint32_t id;
    uint8_t dlc;                         // data length, clamped to 8
    bool ext;
    bool rtr;
    uint8_t data[8];
} rx_frame_t;

typedef struct {
    uint32_t key;                        // 0 = empty slot, else id | KEY_USED | KEY_EXT
    uint32_t count;
    int64_t first_us;
    int64_t last_us;
    uint8_t dlc;
    uint8_t data[8];
} id_entry_t;

static id_entry_t s_tbl[TBL_SLOTS];
static volatile uint32_t s_tbl_count;

static volatile out_mode_t s_mode = MODE_CANDUMP;
static volatile bool s_slcan_open;
static volatile bool s_slcan_ts;

static volatile uint32_t s_req_bitrate;
static volatile bool s_req_autobaud;

static uint32_t s_only[MAX_ONLY];
static volatile int s_only_n;
static uint32_t s_mark_no;
static uint32_t s_drops_reported;

static SemaphoreHandle_t s_drv_lock;
static twai_node_handle_t s_node;
static QueueHandle_t s_rxq;
static volatile uint32_t s_rx_missed;    // frames lost because the RX queue was full
static volatile bool s_running;
static volatile uint32_t s_bitrate;
static volatile uint32_t s_frames;
static volatile uint32_t s_frames_ext;
static volatile uint32_t s_frames_rtr;
static volatile int64_t s_last_rx_us;

// ---------------------------------------------------------------- helpers

// Informational line ("# ..."), suppressed in SLCAN mode so it cannot confuse PC tools.
static void note(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void note(const char *fmt, ...)
{
    if (s_mode == MODE_SLCAN) {
        return;
    }
    char buf[200];
    buf[0] = '#';
    buf[1] = ' ';
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf + 2, sizeof buf - 3, fmt, ap);
    va_end(ap);
    if (n < 0) {
        return;
    }
    size_t len = 2 + ((size_t)n < sizeof buf - 4 ? (size_t)n : sizeof buf - 4);
    buf[len++] = '\n';
    out_wait(buf, len, pdMS_TO_TICKS(100));
}

static char *put_id(char *p, uint32_t key)
{
    return (key & KEY_EXT) ? fmt_hex(p, key & ID_MASK, 8) : fmt_hex(p, key & ID_MASK, 3);
}

bool sniffer_rate_supported(uint32_t bps)
{
    switch (bps) {
    case 10000: case 20000: case 25000: case 50000: case 100000:
    case 125000: case 250000: case 500000: case 800000: case 1000000:
        return true;
    default:
        return false;
    }
}

// ---------------------------------------------------------------- NVS

#define NVS_NS "sniffer"

static void save_bitrate(uint32_t bps)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u32(h, "bitrate", bps);
        nvs_commit(h);
        nvs_close(h);
    }
}

uint32_t sniffer_saved_bitrate(void)
{
    uint32_t v = DEFAULT_BITRATE;
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        uint32_t stored = 0;
        if (nvs_get_u32(h, "bitrate", &stored) == ESP_OK && sniffer_rate_supported(stored)) {
            v = stored;
        }
        nvs_close(h);
    }
    return v;
}

// ---------------------------------------------------------------- TWAI driver (esp_twai)
// Only the CAN task creates/deletes the node; s_drv_lock keeps sniffer_get_stats() out meanwhile.

// Runs in the TWAI interrupt: copy the frame out and queue it for the CAN task.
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
    f.t_us = (int64_t)frame.header.timestamp;   // 1 MHz resolution, see can_install()
    f.id = frame.header.id;
    f.dlc = frame.header.dlc > 8u ? 8u : (uint8_t)frame.header.dlc;
    f.ext = frame.header.ide;
    f.rtr = frame.header.rtr;
    BaseType_t woken = pdFALSE;
    if (xQueueSendFromISR(s_rxq, &f, &woken) != pdTRUE) {
        s_rx_missed++;
    }
    return woken == pdTRUE;
}

static bool can_install(uint32_t bps)
{
    if (!sniffer_rate_supported(bps)) {
        return false;
    }
    twai_onchip_node_config_t cfg = {
        .io_cfg = {
            .tx = PIN_CAN_TX,
            .rx = PIN_CAN_RX,
            .quanta_clk_out = GPIO_NUM_NC,      // must be NC: 0 would claim GPIO0 (BOOT button)
            .bus_off_indicator = GPIO_NUM_NC,
        },
        .bit_timing = { .bitrate = bps },
        .timestamp_resolution_hz = 1000000,     // timestamps in microseconds
        .tx_queue_depth = 0,                    // no TX queue: listen-only
        .flags = {
            // No transmissions and no acknowledgements: the car never sees this node.
            .enable_listen_only = 1,
        },
    };
    twai_node_handle_t node = NULL;
    if (twai_new_node_onchip(&cfg, &node) != ESP_OK) {
        return false;
    }
    twai_event_callbacks_t cbs = {
        .on_rx_done = on_rx_done,
    };
    xQueueReset(s_rxq);   // drop anything left over from the previous bitrate
    if (twai_node_register_event_callbacks(node, &cbs, NULL) != ESP_OK || twai_node_enable(node) != ESP_OK) {
        twai_node_delete(node);
        return false;
    }
    s_node = node;
    s_bitrate = bps;
    s_running = true;
    return true;
}

static void can_uninstall(void)
{
    if (!s_running) {
        return;
    }
    s_running = false;
    twai_node_disable(s_node);
    twai_node_delete(s_node);
    s_node = NULL;
}

static bool can_reinstall(uint32_t bps)
{
    xSemaphoreTake(s_drv_lock, portMAX_DELAY);
    can_uninstall();
    bool ok = can_install(bps);
    xSemaphoreGive(s_drv_lock);
    return ok;
}

// ---------------------------------------------------------------- ID table (for 'ids')

static id_entry_t *tbl_find(uint32_t key, bool *created)
{
    uint32_t h = (key * 2654435761u) >> 23;   // 9 bits = 512 slots
    for (uint32_t i = 0; i < TBL_SLOTS; i++) {
        id_entry_t *e = &s_tbl[(h + i) & (TBL_SLOTS - 1u)];
        if (e->key == key) {
            return e;
        }
        if (e->key == 0u) {
            if (s_tbl_count >= TBL_MAX) {
                return NULL;
            }
            memset(e, 0, sizeof *e);
            e->key = key;
            s_tbl_count++;
            *created = true;
            return e;
        }
    }
    return NULL;
}

static bool only_pass(uint32_t key)
{
    int n = s_only_n;
    if (n == 0) {
        return true;
    }
    uint32_t id = key & ID_MASK;
    for (int i = 0; i < n; i++) {
        if (s_only[i] == id) {
            return true;
        }
    }
    return false;
}

// ---------------------------------------------------------------- frame handling

static void emit_candump(const rx_frame_t *f)
{
    // Linux can-utils log format: "(1.234567) can0 123#DEADBEEF"
    char line[48];
    char *p = line;
    *p++ = '(';
    p = fmt_time_us(p, f->t_us);
    p = fmt_str(p, ") can0 ");
    p = f->ext ? fmt_hex(p, f->id & ID_MASK, 8) : fmt_hex(p, f->id & 0x7FFu, 3);
    *p++ = '#';
    if (f->rtr) {
        *p++ = 'R';
        if (f->dlc != 0u) {
            *p++ = (char)('0' + f->dlc);
        }
    } else {
        for (uint8_t b = 0; b < f->dlc; b++) {
            p = fmt_hex(p, f->data[b], 2);
        }
    }
    *p++ = '\n';
    out_try(line, (size_t)(p - line));
}

static void emit_slcan(const rx_frame_t *f)
{
    // LAWICEL: tIIILDD..[TTTT]\r  /  TIIIIIIIILDD..[TTTT]\r  /  r.. R.. for remote frames
    char line[40];
    char *p = line;
    *p++ = f->rtr ? (f->ext ? 'R' : 'r') : (f->ext ? 'T' : 't');
    p = f->ext ? fmt_hex(p, f->id & ID_MASK, 8) : fmt_hex(p, f->id & 0x7FFu, 3);
    *p++ = (char)('0' + f->dlc);
    if (!f->rtr) {
        for (uint8_t b = 0; b < f->dlc; b++) {
            p = fmt_hex(p, f->data[b], 2);
        }
    }
    if (s_slcan_ts) {
        p = fmt_hex(p, (uint32_t)((f->t_us / 1000) % 60000), 4);
    }
    *p++ = '\r';
    out_try(line, (size_t)(p - line));
}

static void handle_frame(const rx_frame_t *f)
{
    uint32_t key = (f->id & ID_MASK) | KEY_USED | (f->ext ? KEY_EXT : 0u);

    s_frames++;
    if (f->ext) {
        s_frames_ext++;
    }
    if (f->rtr) {
        s_frames_rtr++;
    }
    s_last_rx_us = f->t_us;

    bool created = false;
    id_entry_t *e = tbl_find(key, &created);
    if (e != NULL) {
        if (created) {
            e->first_us = f->t_us;
        }
        e->count++;
        e->last_us = f->t_us;
        if (!f->rtr) {
            e->dlc = f->dlc;
            memcpy(e->data, f->data, f->dlc);
        }
    }

    if (s_mode == MODE_SLCAN) {
        if (s_slcan_open) {
            emit_slcan(f);
        }
        return;
    }

    uint32_t drops = out_total_drops();
    if (drops != s_drops_reported) {
        char msg[64];
        int n = snprintf(msg, sizeof msg, "# DROPPED %u lines (USB host too slow or not reading)\n",
                         (unsigned)(drops - s_drops_reported));
        if (n > 0 && out_try_nocount(msg, (size_t)n)) {
            s_drops_reported = drops;
        }
    }
    if (only_pass(key)) {
        emit_candump(f);
    }
}

// ---------------------------------------------------------------- auto-baud

static void autobaud(void)
{
    static const uint32_t k_probe[] = { 500000, 250000, 125000, 100000, 1000000, 800000, 50000 };
    uint32_t old = s_bitrate;
    note("auto-baud: listening ~0.4 s at each bitrate ...");
    for (size_t i = 0; i < sizeof k_probe / sizeof k_probe[0]; i++) {
        if (!can_reinstall(k_probe[i])) {
            continue;
        }
        int got = 0;
        int64_t end = esp_timer_get_time() + 400000;
        rx_frame_t f;
        while (got < 5 && esp_timer_get_time() < end) {
            if (xQueueReceive(s_rxq, &f, pdMS_TO_TICKS(20)) == pdTRUE) {
                got++;
            }
        }
        note("  %4u kbit/s: %s", (unsigned)(k_probe[i] / 1000u), got >= 3 ? "frames received" : "nothing");
        if (got >= 3) {
            save_bitrate(k_probe[i]);
            note("auto-baud: %u kbit/s (saved)", (unsigned)(k_probe[i] / 1000u));
            return;
        }
    }
    can_reinstall(old);
    note("auto-baud: no valid frames at any bitrate. Is the bus awake (ignition on), CAN-H/CAN-L the right way "
         "round, and ground connected? Staying at %u kbit/s.", (unsigned)(old / 1000u));
}

// ---------------------------------------------------------------- CAN task

static void can_task(void *arg)
{
    uint32_t want = (uint32_t)(uintptr_t)arg;
    if (!can_reinstall(want)) {
        can_reinstall(DEFAULT_BITRATE);
    }
    for (;;) {
        if (s_req_autobaud) {
            s_req_autobaud = false;
            autobaud();
        }
        uint32_t br = s_req_bitrate;
        if (br != 0u) {
            s_req_bitrate = 0;
            uint32_t old = s_bitrate;
            if (can_reinstall(br)) {
                save_bitrate(br);
                note("bitrate %u kbit/s (saved)", (unsigned)(br / 1000u));
            } else {
                can_reinstall(old);
                note("could not set %u bit/s", (unsigned)br);
            }
        }
        if (!s_running) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        rx_frame_t f;
        if (xQueueReceive(s_rxq, &f, pdMS_TO_TICKS(20)) == pdTRUE) {
            handle_frame(&f);
        }
    }
}

void sniffer_start(uint32_t bitrate)
{
    s_drv_lock = xSemaphoreCreateMutex();
    s_rxq = xQueueCreate(RX_QUEUE_LEN, sizeof(rx_frame_t));
    configASSERT(s_drv_lock != NULL && s_rxq != NULL);
    s_bitrate = bitrate;
    xTaskCreatePinnedToCore(can_task, "can", 6144, (void *)(uintptr_t)bitrate, 10, NULL, 1);
}

// ---------------------------------------------------------------- control (called from the console task)

void sniffer_set_mode(out_mode_t m)
{
    s_mode = m;
    if (m != MODE_SLCAN) {
        s_slcan_open = false;
    }
}

out_mode_t sniffer_get_mode(void)
{
    return s_mode;
}

const char *sniffer_mode_name(out_mode_t m)
{
    return m == MODE_SLCAN ? "slcan" : "candump";
}

bool sniffer_request_bitrate(uint32_t bps)
{
    if (!sniffer_rate_supported(bps)) {
        return false;
    }
    s_req_bitrate = bps;
    return true;
}

void sniffer_request_autobaud(void)
{
    s_req_autobaud = true;
}

void sniffer_mark(const char *label)
{
    if (s_mode == MODE_SLCAN) {
        return;
    }
    // "# MARK <n> <seconds> [label]" - tools/find_signal.py splits the log at these lines
    uint32_t n = ++s_mark_no;
    char line[128];
    char *p = fmt_str(line, "# MARK ");
    p = fmt_udec(p, n);
    *p++ = ' ';
    p = fmt_time_us(p, esp_timer_get_time());
    if (label != NULL && label[0] != '\0') {
        *p++ = ' ';
        p = fmt_strn(p, label, 60);
    }
    *p++ = '\n';
    out_wait(line, (size_t)(p - line), pdMS_TO_TICKS(100));
}

static int cmp_slot(const void *a, const void *b)
{
    uint32_t ka = s_tbl[*(const uint16_t *)a].key;
    uint32_t kb = s_tbl[*(const uint16_t *)b].key;
    // standard IDs first, then extended; each sorted by ID
    uint64_t sa = ((uint64_t)((ka & KEY_EXT) != 0u) << 32) | (ka & ID_MASK);
    uint64_t sb = ((uint64_t)((kb & KEY_EXT) != 0u) << 32) | (kb & ID_MASK);
    return sa < sb ? -1 : (sa > sb ? 1 : 0);
}

void sniffer_list_ids(void)
{
    static uint16_t idx[TBL_SLOTS];
    int n = 0;
    for (uint32_t i = 0; i < TBL_SLOTS; i++) {
        if (s_tbl[i].key != 0u) {
            idx[n++] = (uint16_t)i;
        }
    }
    qsort(idx, (size_t)n, sizeof idx[0], cmp_slot);
    out_printf("# %d IDs (ID, frames, rate, last data):\n", n);
    for (int i = 0; i < n; i++) {
        id_entry_t e = s_tbl[idx[i]];   // snapshot; the CAN task keeps updating the table
        char id[9];
        *put_id(id, e.key) = '\0';
        double hz = 0.0;
        if (e.count > 1u && e.last_us > e.first_us) {
            hz = (double)(e.count - 1u) * 1e6 / (double)(e.last_us - e.first_us);
        }
        char data[3 * 8 + 1];
        char *p = data;
        for (uint8_t b = 0; b < e.dlc && b < 8u; b++) {
            *p++ = ' ';
            p = fmt_hex(p, e.data[b], 2);
        }
        *p = '\0';
        out_printf("#   %-8s %9u %7.1f Hz  |%s\n", id, (unsigned)e.count, hz, data);
    }
}

void sniffer_set_only(const uint32_t *ids, int n)
{
    if (n > MAX_ONLY) {
        n = MAX_ONLY;
    }
    s_only_n = 0;
    for (int i = 0; i < n; i++) {
        s_only[i] = ids[i] & ID_MASK;
    }
    s_only_n = n;
}

int sniffer_get_only(uint32_t *ids, int max)
{
    int n = s_only_n;
    if (n > max) {
        n = max;
    }
    for (int i = 0; i < n; i++) {
        ids[i] = s_only[i];
    }
    return n;
}

void sniffer_slcan_set_open(bool open)
{
    s_slcan_open = open;
}

bool sniffer_slcan_is_open(void)
{
    return s_slcan_open;
}

void sniffer_slcan_set_timestamps(bool on)
{
    s_slcan_ts = on;
}

static const char *state_name(twai_error_state_t s)
{
    switch (s) {
    case TWAI_ERROR_ACTIVE: return "error-active";
    case TWAI_ERROR_WARNING: return "error-warning";
    case TWAI_ERROR_PASSIVE: return "error-passive";
    case TWAI_ERROR_BUS_OFF: return "bus-off";
    default: return "?";
    }
}

void sniffer_get_stats(sniffer_stats_t *st)
{
    memset(st, 0, sizeof *st);
    st->bitrate = s_bitrate;
    st->frames = s_frames;
    st->frames_ext = s_frames_ext;
    st->frames_rtr = s_frames_rtr;
    st->ids = s_tbl_count;
    st->last_rx_us = s_last_rx_us;
    st->rx_missed = s_rx_missed;
    st->bus_state = "stopped";
    if (xSemaphoreTake(s_drv_lock, pdMS_TO_TICKS(500)) == pdTRUE) {
        st->running = s_running;
        twai_node_status_t ns;
        twai_node_record_t rec;
        if (s_running && twai_node_get_info(s_node, &ns, &rec) == ESP_OK) {
            st->bus_state = state_name(ns.state);
            st->rec = ns.rx_error_count;
            st->bus_errors = rec.bus_err_num;
        }
        xSemaphoreGive(s_drv_lock);
    }
}

uint32_t sniffer_frame_count(void)
{
    return s_frames;
}

int64_t sniffer_last_rx_us(void)
{
    return s_last_rx_us;
}
