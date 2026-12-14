#include "valves.h"

#include <string.h>

#include "board.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sdkconfig.h"
#include "settings.h"

#define TICK_MS           5
#define NFAULT_TICKS      4        // nFAULT low for 20 ms = driver fault
#define NO_CURRENT_MS     200      // 2-wire motor: below the minimum current this long = unplugged
#define RETRY_PAUSE_MS    300      // 2-wire motor: pause before retrying an early stall
#define POWER_SETTLE_US   10000    // ignore nFAULT this long after waking the drivers

#if CONFIG_EVC_VALVE_OEM_PWM
#define VALVE_IS_PWM 1
#define PWM_RES      LEDC_TIMER_14_BIT
#define PWM_FULL     (1u << 14)
#else
#define VALVE_IS_PWM 0
#endif

static const char *TAG = "valves";

typedef struct {
    // hardware
    gpio_num_t in1, in2, nfault, pwm, ipropi;
    ledc_channel_t lc;
    adc_channel_t ch;
    adc_cali_handle_t cali;

    // position and faults
    vpos_t pos;
    vfault_t fault;
    bool drv_fault;          // nFAULT low right now
    bool drv_latched;        // nFAULT seen since the current move started
    uint8_t nf_ticks;

    // target requested by the controller; a new move starts only when it changes
    bool has_target;
    bool target_open;

    // the move in progress
    bool moving;
    bool move_open;
    bool eval;               // started from a known end position, so the result can be checked
    uint8_t retries;
    int64_t t0_us;
    int64_t stall_us;
    int64_t low_us;
    int64_t retry_us;        // 2-wire motor: restart time after an early stall, 0 = none
    int32_t base_ma;
    int32_t peak_ma;

    int32_t ma_x16;          // filtered current in mA, x16

    selftest_t st;
    vfault_t st_fault;
    uint16_t travel_ms;
    bool travel_dirty;
} valve_t;

static valve_t s_v[VALVE_COUNT] = {
    { .in1 = PIN_V1_IN1, .in2 = PIN_V1_IN2, .nfault = PIN_V1_NFAULT, .pwm = PIN_V1_PWM, .ipropi = PIN_V1_IPROPI,
      .lc = LEDC_CHANNEL_0 },
    { .in1 = PIN_V2_IN1, .in2 = PIN_V2_IN2, .nfault = PIN_V2_NFAULT, .pwm = PIN_V2_PWM, .ipropi = PIN_V2_IPROPI,
      .lc = LEDC_CHANNEL_1 },
};

static SemaphoreHandle_t s_lock;
static adc_oneshot_unit_handle_t s_adc;
static bool s_powered;
static int64_t s_power_us;
static bool s_bench;
static uint32_t s_pwm_hz;
static int s_st_step;            // self-test step, 0 = not running
static bool s_st_final_open;

static inline int32_t current_ma(const valve_t *v)
{
    return v->ma_x16 / 16;
}

static inline int valve_no(const valve_t *v)
{
    return (int)(v - s_v) + 1;
}

// ---------------------------------------------------------------- outputs

// dir: +1 = A high / B low, -1 = A low / B high, 0 = both low (coast).
// PWM valves keep +1 while powered: that is their 12 V supply.
static void bridge(valve_t *v, int dir)
{
#if !VALVE_IS_PWM && CONFIG_EVC_MOTOR_REVERSE
    dir = -dir;
#endif
    gpio_set_level(v->in1, dir > 0 ? 1 : 0);
    gpio_set_level(v->in2, dir < 0 ? 1 : 0);
}

#if VALVE_IS_PWM
// gpio_pct: share of each period the GPIO is high, which is when the line is pulled low.
static void pwm_gpio(valve_t *v, uint32_t gpio_pct)
{
    uint32_t duty = gpio_pct >= 100u ? PWM_FULL : gpio_pct * PWM_FULL / 100u;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, v->lc, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, v->lc);
}

// duty_pct as configured (EVC_PWM_DUTY_IS_LOW_TIME). Negative = line released, idling at 12 V.
static void pwm_line(valve_t *v, int duty_pct)
{
    if (duty_pct < 0) {
        pwm_gpio(v, 0);
        return;
    }
    if (duty_pct > 100) {
        duty_pct = 100;
    }
#if CONFIG_EVC_PWM_DUTY_IS_LOW_TIME
    pwm_gpio(v, (uint32_t)duty_pct);
#else
    pwm_gpio(v, 100u - (uint32_t)duty_pct);
#endif
}
#endif

// ---------------------------------------------------------------- moves

static void set_fault(valve_t *v, vfault_t f)
{
    if (f != VFAULT_NONE && f != v->fault) {
        ESP_LOGW(TAG, "valve %d: %s", valve_no(v), vfault_name(f));
    }
    v->fault = f;
    if (s_st_step != 0 && f != VFAULT_NONE && v->st_fault == VFAULT_NONE) {
        v->st_fault = f;
    }
}

static void move_start(valve_t *v, bool open)
{
    if (v->moving && v->move_open == open) {
        return;
    }
    if ((open && v->pos == VPOS_OPEN) || (!open && v->pos == VPOS_CLOSED)) {
        v->moving = false;
        return;
    }
    v->eval = v->pos == VPOS_OPEN || v->pos == VPOS_CLOSED;
    v->moving = true;
    v->move_open = open;
    v->retries = 0;
    v->t0_us = esp_timer_get_time();
    v->stall_us = 0;
    v->low_us = 0;
    v->retry_us = 0;
    v->base_ma = current_ma(v);
    v->peak_ma = v->base_ma;
    v->drv_latched = v->drv_fault;
    v->pos = open ? VPOS_OPENING : VPOS_CLOSING;
#if VALVE_IS_PWM
    pwm_line(v, open ? CONFIG_EVC_PWM_DUTY_OPEN : CONFIG_EVC_PWM_DUTY_CLOSED);
#else
    bridge(v, open ? 1 : -1);
#endif
}

static void move_end(valve_t *v, vpos_t pos)
{
    v->moving = false;
    v->pos = pos;
#if !VALVE_IS_PWM
    bridge(v, 0);
#endif
}

#if VALVE_IS_PWM
// PWM valves have their own position control. A move is judged by the motor current pulse it causes.
static void tick_pwm(valve_t *v, int64_t now)
{
    int32_t m = current_ma(v);
    if (m > v->peak_ma) {
        v->peak_ma = m;
    }
    if ((now - v->t0_us) / 1000 < CONFIG_EVC_PWM_TRAVEL_MS) {
        return;
    }
    move_end(v, v->move_open ? VPOS_OPEN : VPOS_CLOSED);
    if (!v->eval) {
        return;   // started from an unknown position: it may not have needed to move
    }
    if (v->peak_ma - v->base_ma >= CONFIG_EVC_PWM_MOTION_MA) {
        set_fault(v, VFAULT_NONE);
    } else if (v->peak_ma < CONFIG_EVC_PWM_IDLE_MIN_MA) {
        set_fault(v, VFAULT_NO_CURRENT);
    } else {
        set_fault(v, VFAULT_NO_MOTION);
    }
}
#else
// 2-wire motors run until they stall against the end stop.
static void tick_motor(valve_t *v, int64_t now)
{
    if (v->retry_us != 0) {
        if (now < v->retry_us) {
            return;
        }
        v->retry_us = 0;
        v->t0_us = now;
        v->stall_us = 0;
        v->low_us = 0;
        bridge(v, v->move_open ? 1 : -1);
        return;
    }
    int32_t m = current_ma(v);
    int64_t el_ms = (now - v->t0_us) / 1000;
    if (el_ms >= CONFIG_EVC_MOTOR_MAX_TRAVEL_MS) {
        move_end(v, VPOS_UNKNOWN);
        set_fault(v, VFAULT_TIMEOUT);
        return;
    }
    if (el_ms < CONFIG_EVC_MOTOR_BLANK_MS) {
        return;   // inrush
    }
    if (m < CONFIG_EVC_MOTOR_MIN_MA) {
        if (v->low_us == 0) {
            v->low_us = now;
        } else if (now - v->low_us >= NO_CURRENT_MS * 1000) {
            move_end(v, VPOS_UNKNOWN);
            set_fault(v, VFAULT_NO_CURRENT);
        }
        return;
    }
    v->low_us = 0;
    if (m < CONFIG_EVC_MOTOR_STALL_MA) {
        v->stall_us = 0;
        return;
    }
    if (v->stall_us == 0) {
        v->stall_us = now;
        return;
    }
    if (now - v->stall_us < CONFIG_EVC_MOTOR_STALL_MS * 1000) {
        return;
    }
    int travel = (int)((v->stall_us - v->t0_us) / 1000);
    if (v->eval && travel < CONFIG_EVC_MOTOR_MIN_TRAVEL_MS) {
        bridge(v, 0);
        if (v->retries++ == 0) {
            v->retry_us = now + RETRY_PAUSE_MS * 1000;   // pause, then try once more
            return;
        }
        move_end(v, VPOS_UNKNOWN);
        set_fault(v, VFAULT_JAMMED);
        return;
    }
    move_end(v, v->move_open ? VPOS_OPEN : VPOS_CLOSED);
    set_fault(v, VFAULT_NONE);
    if (v->eval) {
        v->travel_ms = (uint16_t)travel;
        v->travel_dirty = true;
    }
}
#endif

static void check_nfault(valve_t *v, int64_t now)
{
    bool low = s_powered && now - s_power_us > POWER_SETTLE_US && gpio_get_level(v->nfault) == 0;
    if (!low) {
        v->nf_ticks = 0;
        v->drv_fault = false;
        return;
    }
    if (v->nf_ticks < NFAULT_TICKS) {
        v->nf_ticks++;
        return;
    }
    if (!v->drv_fault) {
        v->drv_fault = true;
        v->drv_latched = true;
        ESP_LOGW(TAG, "valve %d: driver fault (nFAULT)", valve_no(v));
        if (s_st_step != 0 && v->st_fault == VFAULT_NONE) {
            v->st_fault = VFAULT_DRIVER;
        }
#if !VALVE_IS_PWM
        if (v->moving) {
            move_end(v, VPOS_UNKNOWN);
        }
#endif
    }
}

static void sample(valve_t *v)
{
    int mv = 0;
    if (v->cali != NULL) {
        if (adc_oneshot_get_calibrated_result(s_adc, v->cali, v->ch, &mv) != ESP_OK) {
            return;
        }
    } else {
        int raw = 0;
        if (adc_oneshot_read(s_adc, v->ch, &raw) != ESP_OK) {
            return;
        }
        mv = raw * 3100 / 4095;
    }
    int32_t target = (int32_t)mv * IPROPI_MA_PER_MV * 16;
    v->ma_x16 += (target - v->ma_x16) / 4;   // about 20 ms time constant at 200 Hz
}

// ---------------------------------------------------------------- self-test

static void selftest_finish(void)
{
    for (int i = 0; i < VALVE_COUNT; i++) {
        valve_t *v = &s_v[i];
        v->st = v->st_fault == VFAULT_NONE ? SELFTEST_PASSED : SELFTEST_FAILED;
        if (v->st == SELFTEST_PASSED) {
            ESP_LOGI(TAG, "valve %d self-test passed", i + 1);
        } else {
            ESP_LOGW(TAG, "valve %d self-test FAILED: %s", i + 1, vfault_name(v->st_fault));
        }
    }
    s_st_step = 0;
}

static void selftest_step_all(bool open)
{
    for (int i = 0; i < VALVE_COUNT; i++) {
        s_v[i].has_target = true;
        s_v[i].target_open = open;
        move_start(&s_v[i], open);
    }
}

// Steps: 1 = closing, 2 = opening, 3 = going to the final target.
static void selftest_tick(void)
{
    if (s_st_step == 0 || s_v[0].moving || s_v[1].moving) {
        return;
    }
    switch (s_st_step) {
    case 1:
        selftest_step_all(true);
        s_st_step = 2;
        break;
    case 2:
        if (s_st_final_open) {
            selftest_finish();
        } else {
            selftest_step_all(false);
            s_st_step = 3;
        }
        break;
    default:
        selftest_finish();
        break;
    }
}

// ---------------------------------------------------------------- task

static void valves_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(TICK_MS));
        int64_t now = esp_timer_get_time();
        bool save[VALVE_COUNT] = { false };
        uint16_t travel[VALVE_COUNT] = { 0 };

        xSemaphoreTake(s_lock, portMAX_DELAY);
        for (int i = 0; i < VALVE_COUNT; i++) {
            valve_t *v = &s_v[i];
            sample(v);
            check_nfault(v, now);
            if (v->moving && s_powered && !s_bench) {
#if VALVE_IS_PWM
                tick_pwm(v, now);
#else
                tick_motor(v, now);
#endif
            }
            if (v->travel_dirty) {
                v->travel_dirty = false;
                save[i] = true;
                travel[i] = v->travel_ms;
            }
        }
        selftest_tick();
        xSemaphoreGive(s_lock);

        for (int i = 0; i < VALVE_COUNT; i++) {
            if (save[i]) {
                settings_set_travel_ms(i, travel[i]);   // flash write outside the lock
            }
        }
    }
}

// ---------------------------------------------------------------- API

void valves_init(void)
{
    s_lock = xSemaphoreCreateMutex();
    configASSERT(s_lock != NULL);

    adc_oneshot_unit_init_cfg_t ucfg = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&ucfg, &s_adc));
    for (int i = 0; i < VALVE_COUNT; i++) {
        valve_t *v = &s_v[i];
        adc_unit_t unit;
        ESP_ERROR_CHECK(adc_oneshot_io_to_channel(v->ipropi, &unit, &v->ch));
        adc_oneshot_chan_cfg_t ccfg = {
            .atten = ADC_ATTEN_DB_12,
            .bitwidth = ADC_BITWIDTH_DEFAULT,
        };
        ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc, v->ch, &ccfg));
        adc_cali_curve_fitting_config_t cal = {
            .unit_id = ADC_UNIT_1,
            .chan = v->ch,
            .atten = ADC_ATTEN_DB_12,
            .bitwidth = ADC_BITWIDTH_DEFAULT,
        };
        if (adc_cali_create_scheme_curve_fitting(&cal, &v->cali) != ESP_OK) {
            v->cali = NULL;
            ESP_LOGW(TAG, "no ADC calibration in eFuse: current readings are approximate");
        }
        v->travel_ms = settings_get_travel_ms(i);
    }

#if VALVE_IS_PWM
    s_pwm_hz = CONFIG_EVC_PWM_FREQ_HZ;
    ledc_timer_config_t tcfg = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = PWM_RES,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = s_pwm_hz,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&tcfg));
    for (int i = 0; i < VALVE_COUNT; i++) {
        ledc_channel_config_t ccfg = {
            .gpio_num = s_v[i].pwm,
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = s_v[i].lc,
            .timer_sel = LEDC_TIMER_0,
            .duty = 0,   // line released
            .hpoint = 0,
        };
        ESP_ERROR_CHECK(ledc_channel_config(&ccfg));
    }
#endif

    xTaskCreatePinnedToCore(valves_task, "valves", 4096, NULL, 7, NULL, 1);
}

void valves_power(bool on)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (on && !s_powered) {
        gpio_set_level(PIN_DRV_NSLEEP, 1);
        s_power_us = esp_timer_get_time();
        s_powered = true;
        vTaskDelay(pdMS_TO_TICKS(2));   // DRV8876 wake-up time
#if VALVE_IS_PWM
        for (int i = 0; i < VALVE_COUNT; i++) {
            bridge(&s_v[i], 1);         // valve supply: A = +12 V, B = GND
        }
#endif
    } else if (!on && s_powered) {
        for (int i = 0; i < VALVE_COUNT; i++) {
            valve_t *v = &s_v[i];
            v->moving = false;
            v->retry_us = 0;
            v->pos = VPOS_UNKNOWN;
            v->has_target = false;
#if VALVE_IS_PWM
            pwm_line(v, -1);
#endif
            bridge(v, 0);
        }
        gpio_set_level(PIN_DRV_NSLEEP, 0);
        s_powered = false;
        s_bench = false;
        s_st_step = 0;
    }
    xSemaphoreGive(s_lock);
}

bool valves_powered(void)
{
    return s_powered;
}

void valves_set_target(bool open)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_powered && s_st_step == 0 && !s_bench) {
        for (int i = 0; i < VALVE_COUNT; i++) {
            valve_t *v = &s_v[i];
            if (!v->has_target || v->target_open != open) {
                v->has_target = true;
                v->target_open = open;
                move_start(v, open);
            }
        }
    }
    xSemaphoreGive(s_lock);
}

void valves_selftest_start(bool final_open)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_powered) {
        s_bench = false;
        for (int i = 0; i < VALVE_COUNT; i++) {
            s_v[i].st = SELFTEST_RUNNING;
            s_v[i].st_fault = VFAULT_NONE;
        }
        s_st_final_open = final_open;
        s_st_step = 1;
        selftest_step_all(false);
        ESP_LOGI(TAG, "self-test: closed, open%s", final_open ? "" : ", closed");
    }
    xSemaphoreGive(s_lock);
}

bool valves_selftest_running(void)
{
    return s_st_step != 0;
}

bool valves_busy(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool busy = s_st_step != 0 || s_v[0].moving || s_v[1].moving;
    xSemaphoreGive(s_lock);
    return busy;
}

void valves_get(int valve, valve_status_t *out)
{
    memset(out, 0, sizeof *out);
    if (valve < 0 || valve >= VALVE_COUNT) {
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    const valve_t *v = &s_v[valve];
    out->pos = v->pos;
    out->fault = (v->drv_fault || v->drv_latched) ? VFAULT_DRIVER : v->fault;
    out->selftest = v->st;
    out->selftest_fault = v->st_fault;
    int32_t m = current_ma(v);
    out->current_ma = m < 0 ? 0 : m > 65535 ? 65535 : (uint16_t)m;
    out->travel_ms = v->travel_ms;
    xSemaphoreGive(s_lock);
}

bool valves_any_open(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool open = false;
    for (int i = 0; i < VALVE_COUNT; i++) {
        open = open || s_v[i].pos == VPOS_OPEN || s_v[i].pos == VPOS_OPENING;
    }
    xSemaphoreGive(s_lock);
    return open;
}

bool valves_bench_duty(int valve, int duty_pct)
{
#if VALVE_IS_PWM
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool ok = s_powered;
    if (ok && duty_pct < 0) {
        s_bench = false;
        for (int i = 0; i < VALVE_COUNT; i++) {
            s_v[i].pos = VPOS_UNKNOWN;
            s_v[i].has_target = false;   // the controller's next target moves the valves again
        }
    } else if (ok) {
        if (s_st_step != 0) {
            s_st_step = 0;
            for (int i = 0; i < VALVE_COUNT; i++) {
                s_v[i].st = SELFTEST_NOT_RUN;
            }
        }
        s_bench = true;
        for (int i = 0; i < VALVE_COUNT; i++) {
            if (valve < 0 || valve == i) {
                s_v[i].moving = false;
                s_v[i].pos = VPOS_UNKNOWN;
                pwm_line(&s_v[i], duty_pct);
            }
        }
    }
    xSemaphoreGive(s_lock);
    return ok;
#else
    (void)valve;
    (void)duty_pct;
    return false;
#endif
}

bool valves_bench_active(void)
{
    return s_bench;
}

bool valves_set_pwm_freq(uint32_t hz)
{
#if VALVE_IS_PWM
    if (hz < 10u || hz > 2000u) {
        return false;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool ok = ledc_set_freq(LEDC_LOW_SPEED_MODE, LEDC_TIMER_0, hz) == ESP_OK;
    if (ok) {
        s_pwm_hz = hz;
    }
    xSemaphoreGive(s_lock);
    return ok;
#else
    (void)hz;
    return false;
#endif
}

uint32_t valves_pwm_freq(void)
{
    return s_pwm_hz;
}

const char *vpos_name(vpos_t p)
{
    switch (p) {
    case VPOS_CLOSED: return "closed";
    case VPOS_OPENING: return "opening";
    case VPOS_OPEN: return "open";
    case VPOS_CLOSING: return "closing";
    default: return "unknown";
    }
}

const char *vfault_name(vfault_t f)
{
    switch (f) {
    case VFAULT_NONE: return "none";
    case VFAULT_DRIVER: return "driver fault (overcurrent, overtemperature or undervoltage)";
    case VFAULT_NO_CURRENT: return "no current (unplugged or no supply)";
    case VFAULT_NO_MOTION: return "no motor current when commanded (check PWM settings)";
    case VFAULT_JAMMED: return "jammed";
    case VFAULT_TIMEOUT: return "no end stop reached (timeout)";
    default: return "?";
    }
}

const char *selftest_name(selftest_t s)
{
    switch (s) {
    case SELFTEST_RUNNING: return "running";
    case SELFTEST_PASSED: return "passed";
    case SELFTEST_FAILED: return "FAILED";
    default: return "not run";
    }
}
