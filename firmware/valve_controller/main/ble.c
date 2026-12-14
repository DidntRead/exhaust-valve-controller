#include "ble.h"

#include <stdio.h>
#include <string.h>

#include "car.h"
#include "control.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "host/ble_hs.h"
#include "host/ble_uuid.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "sdkconfig.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "settings.h"
#include "valves.h"
#include "version.h"

// main/CMakeLists.txt defines these from EVC_BLE_PASSKEY / ble_passkey.txt.
#ifndef EVC_BLE_PASSKEY
#define EVC_BLE_PASSKEY 111111
#define EVC_BLE_PASSKEY_IS_DEFAULT 1
#endif
#if EVC_BLE_PASSKEY_IS_DEFAULT
#pragma message("BLE passkey is the generic 111111: set EVC_BLE_PASSKEY or put 6 digits in ble_passkey.txt")
#endif

void ble_store_config_init(void);   // NimBLE's NVS bond store; not declared in a public header

#define MAX_CONN               CONFIG_BT_NIMBLE_MAX_CONNECTIONS
#define NOTIFY_PERIOD_MS       250
#define RPM_NOTIFY_US          500000
#define DIAG_NOTIFY_US         1000000
#define UNENCRYPTED_LIMIT_US   (30 * 1000000LL)   // drop links that never pair or encrypt
#define DIAG_VERSION           1

static const char *TAG = "ble";

// 128-bit UUIDs 5e3cXXXX-8f6a-4c2b-9d17-3a6e0b5f7c21, little-endian as NimBLE wants them.
#define EVC_UUID(n) BLE_UUID128_INIT(0x21, 0x7c, 0x5f, 0x0b, 0x6e, 0x3a, 0x17, 0x9d, 0x2b, 0x4c, 0x6a, 0x8f, \
                                     (n) & 0xff, ((n) >> 8) & 0xff, 0x3c, 0x5e)

static const ble_uuid128_t k_svc_uuid = EVC_UUID(0x0001);
static const ble_uuid128_t k_mode_uuid = EVC_UUID(0x0002);
static const ble_uuid128_t k_state_uuid = EVC_UUID(0x0003);
static const ble_uuid128_t k_drive_uuid = EVC_UUID(0x0004);
static const ble_uuid128_t k_rpm_uuid = EVC_UUID(0x0005);
static const ble_uuid128_t k_map_uuid = EVC_UUID(0x0006);
static const ble_uuid128_t k_diag_uuid = EVC_UUID(0x0007);

enum { CHR_MODE = 1, CHR_STATE, CHR_DRIVE, CHR_RPM, CHR_MAP, CHR_DIAG, CHR_DIS_MFR, CHR_DIS_MODEL, CHR_DIS_FW };

static uint16_t s_h_mode, s_h_state, s_h_drive, s_h_rpm, s_h_map, s_h_diag;

typedef struct {
    bool used;
    bool pairing;          // a passkey was handed out on this link
    uint16_t handle;
    int64_t t_us;
} conn_t;

static conn_t s_conns[MAX_CONN];
static volatile int s_conn_count;
static volatile int s_bonds;
static uint8_t s_own_addr_type;
static char s_name[24];
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static int64_t s_pair_until_us;

static bool s_started;
static struct ble_npl_callout s_notify_co;
static struct ble_npl_event s_ev_pair;
static struct ble_npl_event s_ev_forget;

// Last values sent, to notify only on change.
static uint8_t s_sent_mode = 0xFF, s_sent_drive = 0xFF;
static uint8_t s_sent_state[4] = { 0xFF, 0xFF, 0xFF, 0xFF };
static uint16_t s_sent_rpm = 0xFFFE;
static int64_t s_sent_rpm_us, s_sent_diag_us;

static void adv_start(void);

// ---------------------------------------------------------------- pairing window

static bool pairing_open_now(int64_t now)
{
    taskENTER_CRITICAL(&s_mux);
    bool open = now < s_pair_until_us;
    taskEXIT_CRITICAL(&s_mux);
    return open;
}

bool ble_pairing_is_open(void)
{
    return pairing_open_now(esp_timer_get_time());
}

static void pairing_set(bool open)
{
    int64_t until = open ? esp_timer_get_time() + (int64_t)CONFIG_EVC_PAIRING_WINDOW_S * 1000000 : 0;
    taskENTER_CRITICAL(&s_mux);
    s_pair_until_us = until;
    taskEXIT_CRITICAL(&s_mux);
}

static void refresh_bond_count(void)
{
    int n = 0;
    ble_store_util_count(BLE_STORE_OBJ_TYPE_PEER_SEC, &n);
    s_bonds = n;
}

// Runs on the NimBLE host task.
static void ev_pair_cb(struct ble_npl_event *ev)
{
    (void)ev;
    pairing_set(true);
    ESP_LOGI(TAG, "pairing window open for %d s: pair as %s with passkey%s", CONFIG_EVC_PAIRING_WINDOW_S, s_name,
             EVC_BLE_PASSKEY_IS_DEFAULT ? " 111111 (generic)" : " set at build time");
    adv_start();
}

static void ev_forget_cb(struct ble_npl_event *ev)
{
    (void)ev;
    for (int i = 0; i < MAX_CONN; i++) {
        if (s_conns[i].used) {
            ble_gap_terminate(s_conns[i].handle, BLE_ERR_REM_USER_CONN_TERM);
        }
    }
    ble_store_clear();
    refresh_bond_count();
    pairing_set(false);
    ESP_LOGW(TAG, "all paired phones forgotten");
}

void ble_pairing_open(void)
{
    if (s_started) {
        ble_npl_eventq_put(nimble_port_get_dflt_eventq(), &s_ev_pair);
    }
}

void ble_forget_all(void)
{
    if (s_started) {
        ble_npl_eventq_put(nimble_port_get_dflt_eventq(), &s_ev_forget);
    }
}

int ble_connection_count(void)
{
    return s_conn_count;
}

int ble_bond_count(void)
{
    return s_bonds;
}

const char *ble_name(void)
{
    return s_name;
}

bool ble_passkey_is_default(void)
{
    return EVC_BLE_PASSKEY_IS_DEFAULT != 0;
}

// ---------------------------------------------------------------- connections

static conn_t *conn_find(uint16_t handle)
{
    for (int i = 0; i < MAX_CONN; i++) {
        if (s_conns[i].used && s_conns[i].handle == handle) {
            return &s_conns[i];
        }
    }
    return NULL;
}

static void conn_add(uint16_t handle)
{
    for (int i = 0; i < MAX_CONN; i++) {
        if (!s_conns[i].used) {
            s_conns[i] = (conn_t){ .used = true, .handle = handle, .t_us = esp_timer_get_time() };
            s_conn_count++;
            return;
        }
    }
}

static void conn_remove(uint16_t handle)
{
    conn_t *c = conn_find(handle);
    if (c != NULL) {
        c->used = false;
        s_conn_count--;
    }
}

// ---------------------------------------------------------------- characteristic values

static void put16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static void put32(uint8_t *p, uint32_t v)
{
    put16(p, (uint16_t)v);
    put16(p + 2, (uint16_t)(v >> 16));
}

static size_t value_state(uint8_t *buf)
{
    for (int i = 0; i < VALVE_COUNT; i++) {
        valve_status_t v;
        valves_get(i, &v);
        buf[i] = (uint8_t)v.pos;
        buf[2 + i] = (uint8_t)v.fault;
    }
    return 4;
}

static size_t value_map(uint8_t *buf)
{
    rpm_pair_t map[DRIVE_MODE_COUNT];
    settings_get_auto_map(map);
    for (int i = 0; i < DRIVE_MODE_COUNT; i++) {
        put16(buf + 4 * i, map[i].open_rpm);
        put16(buf + 4 * i + 2, map[i].close_rpm);
    }
    return 4 * DRIVE_MODE_COUNT;
}

static size_t value_diag(uint8_t *buf)
{
    control_status_t cs;
    control_get_status(&cs);
    valve_status_t v[VALVE_COUNT];
    for (int i = 0; i < VALVE_COUNT; i++) {
        valves_get(i, &v[i]);
    }
    uint8_t flags = 0;
    flags |= cs.ignition ? 0x01 : 0;
    flags |= cs.car.bus_alive ? 0x02 : 0;
    flags |= ble_pairing_is_open() ? 0x04 : 0;
    flags |= valves_bench_active() ? 0x08 : 0;
    flags |= cs.car.drive_valid ? 0x10 : 0;
    flags |= cs.car.rpm_valid ? 0x20 : 0;
    flags |= EVC_BLE_PASSKEY_IS_DEFAULT ? 0x40 : 0;
    flags |= cs.failsafe ? 0x80 : 0;
    buf[0] = DIAG_VERSION;
    buf[1] = flags;
    buf[2] = (uint8_t)v[0].selftest;
    buf[3] = (uint8_t)v[1].selftest;
    buf[4] = (uint8_t)v[0].selftest_fault;
    buf[5] = (uint8_t)v[1].selftest_fault;
    put16(buf + 6, v[0].current_ma);
    put16(buf + 8, v[1].current_ma);
    put16(buf + 10, v[0].travel_ms);
    put16(buf + 12, v[1].travel_ms);
    put32(buf + 14, (uint32_t)(esp_timer_get_time() / 1000000));
    buf[18] = (uint8_t)s_bonds;
    return 19;
}

static int append_str(struct os_mbuf *om, const char *s)
{
    return os_mbuf_append(om, s, strlen(s)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

static int chr_read(int which, struct os_mbuf *om)
{
    uint8_t buf[32];
    size_t n = 0;
    control_status_t cs;
    switch (which) {
    case CHR_MODE:
        buf[0] = (uint8_t)control_get_mode();
        n = 1;
        break;
    case CHR_STATE:
        n = value_state(buf);
        break;
    case CHR_DRIVE:
        control_get_status(&cs);
        buf[0] = (uint8_t)cs.car.drive_mode;
        n = 1;
        break;
    case CHR_RPM:
        control_get_status(&cs);
        put16(buf, cs.car.rpm);
        n = 2;
        break;
    case CHR_MAP:
        n = value_map(buf);
        break;
    case CHR_DIAG:
        n = value_diag(buf);
        break;
    case CHR_DIS_MFR:
        return append_str(om, "DIY");
    case CHR_DIS_MODEL:
        return append_str(om, "Exhaust valve controller (" CONFIG_EVC_BLE_NAME ")");
    case CHR_DIS_FW:
        return append_str(om, FW_VERSION);
    default:
        return BLE_ATT_ERR_UNLIKELY;
    }
    return os_mbuf_append(om, buf, n) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

static int chr_write(int which, struct os_mbuf *om)
{
    uint8_t buf[4 * DRIVE_MODE_COUNT];
    uint16_t len = 0;
    if (OS_MBUF_PKTLEN(om) > sizeof buf) {
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }
    if (ble_hs_mbuf_to_flat(om, buf, sizeof buf, &len) != 0) {
        return BLE_ATT_ERR_UNLIKELY;
    }
    switch (which) {
    case CHR_MODE:
        if (len != 1) {
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }
        if (buf[0] >= EVC_MODE_COUNT) {
            return BLE_ATT_ERR_VALUE_NOT_ALLOWED;
        }
        control_set_mode((evc_mode_t)buf[0]);
        return 0;
    case CHR_MAP: {
        if (len != sizeof buf) {
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }
        rpm_pair_t map[DRIVE_MODE_COUNT];
        for (int i = 0; i < DRIVE_MODE_COUNT; i++) {
            map[i].open_rpm = (uint16_t)(buf[4 * i] | (buf[4 * i + 1] << 8));
            map[i].close_rpm = (uint16_t)(buf[4 * i + 2] | (buf[4 * i + 3] << 8));
        }
        if (!settings_set_auto_map(map)) {
            return BLE_ATT_ERR_VALUE_NOT_ALLOWED;   // close RPM must be below open RPM
        }
        ESP_LOGI(TAG, "auto map updated");
        control_activity();
        return 0;
    }
    default:
        return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
    }
}

static int chr_access(uint16_t conn_handle, uint16_t attr_handle, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle;
    (void)attr_handle;
    int which = (int)(uintptr_t)arg;
    switch (ctxt->op) {
    case BLE_GATT_ACCESS_OP_READ_CHR:
        return chr_read(which, ctxt->om);
    case BLE_GATT_ACCESS_OP_WRITE_CHR:
        return chr_write(which, ctxt->om);
    default:
        return BLE_ATT_ERR_UNLIKELY;
    }
}

// Everything in the EVC service needs an encrypted, authenticated (passkey-paired) link.
#define F_R (BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC | BLE_GATT_CHR_F_READ_AUTHEN)
#define F_W (BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_ENC | BLE_GATT_CHR_F_WRITE_AUTHEN)
#define F_N (BLE_GATT_CHR_F_NOTIFY | BLE_GATT_CHR_F_NOTIFY_INDICATE_ENC | BLE_GATT_CHR_F_NOTIFY_INDICATE_AUTHEN)
#define CHR_ARG(x) ((void *)(uintptr_t)(x))

static const struct ble_gatt_svc_def k_services[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &k_svc_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]){
            { .uuid = &k_mode_uuid.u, .access_cb = chr_access, .arg = CHR_ARG(CHR_MODE),
              .flags = F_R | F_W | F_N, .val_handle = &s_h_mode },
            { .uuid = &k_state_uuid.u, .access_cb = chr_access, .arg = CHR_ARG(CHR_STATE),
              .flags = F_R | F_N, .val_handle = &s_h_state },
            { .uuid = &k_drive_uuid.u, .access_cb = chr_access, .arg = CHR_ARG(CHR_DRIVE),
              .flags = F_R | F_N, .val_handle = &s_h_drive },
            { .uuid = &k_rpm_uuid.u, .access_cb = chr_access, .arg = CHR_ARG(CHR_RPM),
              .flags = F_R | F_N, .val_handle = &s_h_rpm },
            { .uuid = &k_map_uuid.u, .access_cb = chr_access, .arg = CHR_ARG(CHR_MAP),
              .flags = F_R | F_W | F_N, .val_handle = &s_h_map },
            { .uuid = &k_diag_uuid.u, .access_cb = chr_access, .arg = CHR_ARG(CHR_DIAG),
              .flags = F_R | F_N, .val_handle = &s_h_diag },
            { 0 },
        },
    },
    {
        // Device Information: readable without pairing
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = BLE_UUID16_DECLARE(0x180A),
        .characteristics = (struct ble_gatt_chr_def[]){
            { .uuid = BLE_UUID16_DECLARE(0x2A29), .access_cb = chr_access, .arg = CHR_ARG(CHR_DIS_MFR),
              .flags = BLE_GATT_CHR_F_READ },
            { .uuid = BLE_UUID16_DECLARE(0x2A24), .access_cb = chr_access, .arg = CHR_ARG(CHR_DIS_MODEL),
              .flags = BLE_GATT_CHR_F_READ },
            { .uuid = BLE_UUID16_DECLARE(0x2A26), .access_cb = chr_access, .arg = CHR_ARG(CHR_DIS_FW),
              .flags = BLE_GATT_CHR_F_READ },
            { 0 },
        },
    },
    { 0 },
};

// ---------------------------------------------------------------- notifications (host task)

static void notify_cb(struct ble_npl_event *ev)
{
    (void)ev;
    int64_t now = esp_timer_get_time();

    // Drop links that neither pair nor encrypt within the limit, so they can't hold the connection slots.
    for (int i = 0; i < MAX_CONN; i++) {
        struct ble_gap_conn_desc desc;
        if (s_conns[i].used && now - s_conns[i].t_us > UNENCRYPTED_LIMIT_US &&
            ble_gap_conn_find(s_conns[i].handle, &desc) == 0 && !desc.sec_state.encrypted) {
            ESP_LOGW(TAG, "dropping a link that never paired");
            ble_gap_terminate(s_conns[i].handle, BLE_ERR_REM_USER_CONN_TERM);
            s_conns[i].t_us = now;   // don't repeat before the disconnect event
        }
    }

    if (s_conn_count > 0) {
        uint8_t mode = (uint8_t)control_get_mode();
        if (mode != s_sent_mode) {
            s_sent_mode = mode;
            ble_gatts_chr_updated(s_h_mode);
        }
        uint8_t state[4];
        value_state(state);
        if (memcmp(state, s_sent_state, sizeof state) != 0) {
            memcpy(s_sent_state, state, sizeof state);
            ble_gatts_chr_updated(s_h_state);
        }
        control_status_t cs;
        control_get_status(&cs);
        if ((uint8_t)cs.car.drive_mode != s_sent_drive) {
            s_sent_drive = (uint8_t)cs.car.drive_mode;
            ble_gatts_chr_updated(s_h_drive);
        }
        uint16_t rpm = cs.car.rpm;
        int diff = (int)rpm - (int)s_sent_rpm;
        bool rpm_changed = (rpm == RPM_UNKNOWN) != (s_sent_rpm == RPM_UNKNOWN) || diff >= 50 || diff <= -50;
        if (rpm_changed && now - s_sent_rpm_us >= RPM_NOTIFY_US) {
            s_sent_rpm = rpm;
            s_sent_rpm_us = now;
            ble_gatts_chr_updated(s_h_rpm);
        }
        if (now - s_sent_diag_us >= DIAG_NOTIFY_US) {
            s_sent_diag_us = now;
            ble_gatts_chr_updated(s_h_diag);
        }
    }
    ble_npl_callout_reset(&s_notify_co, ble_npl_time_ms_to_ticks32(NOTIFY_PERIOD_MS));
}

// ---------------------------------------------------------------- GAP

static int gap_event(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    struct ble_gap_conn_desc desc;
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            conn_add(event->connect.conn_handle);
            ESP_LOGI(TAG, "connected (%d)", s_conn_count);
            control_activity();
        }
        adv_start();   // keep advertising while a slot is free
        return 0;

    case BLE_GAP_EVENT_DISCONNECT:
        conn_remove(event->disconnect.conn.conn_handle);
        ESP_LOGI(TAG, "disconnected, reason 0x%x (%d left)", event->disconnect.reason, s_conn_count);
        adv_start();
        return 0;

    case BLE_GAP_EVENT_ADV_COMPLETE:
        adv_start();
        return 0;

    case BLE_GAP_EVENT_PASSKEY_ACTION: {
        uint16_t h = event->passkey.conn_handle;
        if (event->passkey.params.action == BLE_SM_IOACT_DISP && ble_pairing_is_open()) {
            conn_t *c = conn_find(h);
            if (c != NULL) {
                c->pairing = true;
            }
            struct ble_sm_io io = { .action = BLE_SM_IOACT_DISP, .passkey = EVC_BLE_PASSKEY };
            ble_sm_inject_io(h, &io);
        } else {
            ESP_LOGW(TAG, "pairing refused: the pairing window is closed (hold the valve button 5 s)");
            ble_gap_terminate(h, BLE_ERR_REM_USER_CONN_TERM);
        }
        return 0;
    }

    case BLE_GAP_EVENT_ENC_CHANGE: {
        uint16_t h = event->enc_change.conn_handle;
        if (event->enc_change.status != 0 || ble_gap_conn_find(h, &desc) != 0) {
            return 0;
        }
        if (!desc.sec_state.authenticated) {
            // Pairing without the passkey (Just Works) gives no protection: refuse it.
            ESP_LOGW(TAG, "unauthenticated link refused");
            if (desc.sec_state.bonded) {
                ble_store_util_delete_peer(&desc.peer_id_addr);
            }
            ble_gap_terminate(h, BLE_ERR_REM_USER_CONN_TERM);
            return 0;
        }
        conn_t *c = conn_find(h);
        if (c != NULL && c->pairing) {
            c->pairing = false;
            refresh_bond_count();
            pairing_set(false);
            ESP_LOGI(TAG, "phone paired (%d paired)", s_bonds);
        }
        return 0;
    }

    case BLE_GAP_EVENT_REPEAT_PAIRING:
        // The phone lost its bond but we kept ours. Allow pairing again only while the window is open.
        if (!ble_pairing_is_open()) {
            return BLE_GAP_REPEAT_PAIRING_IGNORE;
        }
        if (ble_gap_conn_find(event->repeat_pairing.conn_handle, &desc) == 0) {
            ble_store_util_delete_peer(&desc.peer_id_addr);
        }
        return BLE_GAP_REPEAT_PAIRING_RETRY;

    default:
        return 0;
    }
}

static void adv_start(void)
{
    if (s_conn_count >= MAX_CONN || ble_gap_adv_active()) {
        return;
    }
    struct ble_hs_adv_fields fields;
    memset(&fields, 0, sizeof fields);
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.uuids128 = &k_svc_uuid;
    fields.num_uuids128 = 1;
    fields.uuids128_is_complete = 1;
    int rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) {
        ESP_LOGE(TAG, "advertising data rejected (%d)", rc);
        return;
    }
    struct ble_hs_adv_fields rsp;
    memset(&rsp, 0, sizeof rsp);
    rsp.name = (const uint8_t *)s_name;
    rsp.name_len = (uint8_t)strlen(s_name);
    rsp.name_is_complete = 1;
    rc = ble_gap_adv_rsp_set_fields(&rsp);
    if (rc != 0) {
        ESP_LOGE(TAG, "scan response rejected (%d)", rc);
        return;
    }
    struct ble_gap_adv_params params;
    memset(&params, 0, sizeof params);
    params.conn_mode = BLE_GAP_CONN_MODE_UND;
    params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    params.itvl_min = BLE_GAP_ADV_ITVL_MS(200);
    params.itvl_max = BLE_GAP_ADV_ITVL_MS(250);
    rc = ble_gap_adv_start(s_own_addr_type, NULL, BLE_HS_FOREVER, &params, gap_event, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "can't start advertising (%d)", rc);
    }
}

static void on_sync(void)
{
    ble_hs_util_ensure_addr(0);
    ble_hs_id_infer_auto(0, &s_own_addr_type);
    refresh_bond_count();
    if (s_bonds == 0) {
        pairing_set(true);   // first setup: no phone paired yet
        ESP_LOGI(TAG, "no phone paired yet: pairing window open for %d s as %s", CONFIG_EVC_PAIRING_WINDOW_S,
                 s_name);
    } else {
        ESP_LOGI(TAG, "advertising as %s, %d phone(s) paired", s_name, s_bonds);
    }
    adv_start();
    ble_npl_callout_reset(&s_notify_co, ble_npl_time_ms_to_ticks32(NOTIFY_PERIOD_MS));
}

static void on_reset(int reason)
{
    ESP_LOGE(TAG, "BLE host reset, reason %d", reason);
}

static void host_task(void *param)
{
    (void)param;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

void ble_start(void)
{
    uint8_t mac[6] = { 0 };
    esp_read_mac(mac, ESP_MAC_BT);
    snprintf(s_name, sizeof s_name, "%s-%02X%02X", CONFIG_EVC_BLE_NAME, mac[4], mac[5]);

    if (nimble_port_init() != ESP_OK) {
        ESP_LOGE(TAG, "NimBLE init failed: BLE off");
        return;
    }
    ble_hs_cfg.reset_cb = on_reset;
    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;   // when full, the oldest bond makes room

    // Passkey entry: the board "displays" the build-time passkey, the phone user types it.
    ble_hs_cfg.sm_io_cap = BLE_SM_IO_CAP_DISP_ONLY;
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_mitm = 1;
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_sc_only = 1;
    ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;

    ble_svc_gap_init();
    ble_svc_gatt_init();
    if (ble_gatts_count_cfg(k_services) != 0 || ble_gatts_add_svcs(k_services) != 0) {
        ESP_LOGE(TAG, "GATT table rejected: BLE off");
        return;
    }
    ble_svc_gap_device_name_set(s_name);
    ble_store_config_init();

    ble_npl_callout_init(&s_notify_co, nimble_port_get_dflt_eventq(), notify_cb, NULL);
    ble_npl_event_init(&s_ev_pair, ev_pair_cb, NULL);
    ble_npl_event_init(&s_ev_forget, ev_forget_cb, NULL);
    s_started = true;

    nimble_port_freertos_init(host_task);
}
