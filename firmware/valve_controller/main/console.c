#include "console.h"

#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <unistd.h>

#include "ble.h"
#include "car.h"
#include "control.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"
#include "settings.h"
#include "valves.h"
#include "version.h"

#define MAX_ARGS 6

#if CONFIG_EVC_VALVE_OEM_PWM
#define VALVE_TYPE_NAME "OEM 3-pin PWM"
#else
#define VALVE_TYPE_NAME "2-wire motor"
#endif

#if CONFIG_EVC_PWM_DUTY_IS_LOW_TIME
#define DUTY_MEANING "share of time pulled low"
#else
#define DUTY_MEANING "share of time high"
#endif

static void cmd_help(void)
{
    printf("commands (finish with Enter):\n"
           "  status                      mode, valves, ignition, CAN, BLE\n"
           "  mode auto|open|closed       same as the button or the BLE Mode characteristic\n"
           "  map                         show the Auto mode RPM map\n"
           "  map <mode> <open> <close>   set one Drive Select mode, e.g. 'map auto 3000 2500'\n"
           "  map <mode> always|never     always or never open in that mode\n"
           "  map reset                   back to the defaults\n"
           "  selftest                    run the valve self-test again\n"
           "  pair                        open the pairing window\n"
           "  unpair                      forget all paired phones\n"
           "  pwm <1|2|all> <duty %%>      bench: drive the PWM line directly (overrides everything)\n"
           "  pwm off                     end the bench override\n"
           "  freq [hz]                   show or set the PWM frequency (not saved)\n"
           "  can                         CAN frames and decoded signals\n"
           "  reboot\n");
}

static void print_map(void)
{
    rpm_pair_t map[DRIVE_MODE_COUNT];
    settings_get_auto_map(map);
    printf("Auto mode RPM map (open at >= open, close at <= close):\n");
    for (int i = 0; i < DRIVE_MODE_COUNT; i++) {
        printf("  %-10s ", drive_mode_name((drive_mode_t)i));
        if (map[i].open_rpm == RPM_ALWAYS_OPEN) {
            printf("always open\n");
        } else if (map[i].open_rpm == RPM_NEVER_OPEN) {
            printf("never open\n");
        } else {
            printf("open %u, close %u\n", map[i].open_rpm, map[i].close_rpm);
        }
    }
}

static void print_car(const car_status_t *c)
{
    if (!c->running) {
        printf("CAN: off (%s)\n", g_car == NULL ? "no car selected" : "not started");
        return;
    }
    int64_t now = esp_timer_get_time();
    if (c->last_frame_us == 0) {
        printf("CAN: %s, listen-only, no frames yet\n", g_car->name);
    } else {
        printf("CAN: %s, listen-only, %lu frames, last %.1f s ago\n", g_car->name, (unsigned long)c->frames,
               (double)(now - c->last_frame_us) / 1e6);
    }
    printf("  drive select: %s%s | rpm: ", drive_mode_name(c->drive_mode),
           car_signal_defined(g_car->drive_mode.id) ? "" : " (not decoded yet: TODO in cars/)");
    if (c->rpm_valid) {
        printf("%u\n", c->rpm);
    } else {
        printf("unknown%s\n", car_signal_defined(g_car->rpm.id) ? "" : " (not decoded yet: TODO in cars/)");
    }
}

static void cmd_status(void)
{
    control_status_t cs;
    control_get_status(&cs);
    printf("%s %s | car %s | valves %s | up %lld s\n", FW_NAME, FW_VERSION, g_car ? g_car->name : "none",
           VALVE_TYPE_NAME, (long long)(esp_timer_get_time() / 1000000));
    printf("mode %s%s | ignition %s | target %s%s\n", evc_mode_name(cs.mode),
           cs.failsafe ? " (holding the park position: no Drive Select or RPM from CAN)" : "",
           cs.ignition ? "on" : "off", cs.target_open ? "open" : "closed",
           valves_bench_active() ? " | BENCH OVERRIDE ('pwm off' ends it)" : "");
    for (int i = 0; i < VALVE_COUNT; i++) {
        valve_status_t v;
        valves_get(i, &v);
        printf("valve %d: %s, %u mA, fault: %s, self-test %s", i + 1, vpos_name(v.pos), v.current_ma,
               vfault_name(v.fault), selftest_name(v.selftest));
        if (v.selftest == SELFTEST_FAILED) {
            printf(" (%s)", vfault_name(v.selftest_fault));
        }
        if (v.travel_ms != 0) {
            printf(", travel %u ms", v.travel_ms);
        }
        printf("\n");
    }
    print_car(&cs.car);
    printf("BLE: %s, %d connected, %d paired, pairing window %s\n", ble_name(), ble_connection_count(),
           ble_bond_count(), ble_pairing_is_open() ? "OPEN" : "closed");
    if (ble_passkey_is_default()) {
        printf("WARNING: built with the generic BLE passkey 111111\n");
    }
}

static void cmd_mode(int argc, char **argv)
{
    static const char *const names[EVC_MODE_COUNT] = { "auto", "open", "closed" };
    if (argc >= 2) {
        for (int i = 0; i < EVC_MODE_COUNT; i++) {
            if (strcasecmp(argv[1], names[i]) == 0) {
                control_set_mode((evc_mode_t)i);
                printf("mode %s\n", names[i]);
                return;
            }
        }
    }
    printf("usage: mode auto|open|closed\n");
}

static bool parse_rpm(const char *s, uint16_t *out)
{
    char *end;
    long v = strtol(s, &end, 10);
    if (*end != '\0' || v < 1 || v > 65534) {
        return false;
    }
    *out = (uint16_t)v;
    return true;
}

static void cmd_map(int argc, char **argv)
{
    if (argc == 1) {
        print_map();
        return;
    }
    if (argc == 2 && strcasecmp(argv[1], "reset") == 0) {
        settings_reset_auto_map();
        print_map();
        return;
    }
    drive_mode_t dm;
    if (argc < 3 || !drive_mode_parse(argv[1], &dm)) {
        printf("usage: map <comfort|auto|dynamic|individual|efficiency> <open> <close> | always | never\n");
        return;
    }
    rpm_pair_t map[DRIVE_MODE_COUNT];
    settings_get_auto_map(map);
    if (argc == 3 && strcasecmp(argv[2], "always") == 0) {
        map[dm] = (rpm_pair_t){ RPM_ALWAYS_OPEN, 0 };
    } else if (argc == 3 && strcasecmp(argv[2], "never") == 0) {
        map[dm] = (rpm_pair_t){ RPM_NEVER_OPEN, 0 };
    } else if (argc == 4 && parse_rpm(argv[2], &map[dm].open_rpm) && parse_rpm(argv[3], &map[dm].close_rpm)) {
        // checked below
    } else {
        printf("usage: map <mode> <open rpm> <close rpm>   (1-65534, close below open)\n");
        return;
    }
    if (!settings_set_auto_map(map)) {
        printf("rejected: the close RPM must be below the open RPM\n");
        return;
    }
    control_activity();
    print_map();
}

static void cmd_pwm(int argc, char **argv)
{
#if CONFIG_EVC_VALVE_OEM_PWM
    if (argc == 2 && strcasecmp(argv[1], "off") == 0) {
        valves_bench_duty(-1, -1);
        printf("bench override off\n");
        return;
    }
    if (argc == 3) {
        int valve = strcasecmp(argv[1], "all") == 0 ? -1 : atoi(argv[1]) - 1;
        char *end;
        long duty = strtol(argv[2], &end, 10);
        if ((valve == -1 || valve == 0 || valve == 1) && *end == '\0' && duty >= 0 && duty <= 100) {
            if (valves_bench_duty(valve, (int)duty)) {
                printf("bench override: valve %s at %ld %% (%s), %lu Hz. 'pwm off' to end\n", argv[1], duty,
                       DUTY_MEANING, (unsigned long)valves_pwm_freq());
            } else {
                printf("valves not powered\n");
            }
            control_activity();
            return;
        }
    }
    printf("usage: pwm <1|2|all> <duty 0-100> | pwm off\n");
#else
    (void)argc;
    (void)argv;
    printf("pwm: only for the OEM 3-pin PWM valve type\n");
#endif
}

static void cmd_freq(int argc, char **argv)
{
#if CONFIG_EVC_VALVE_OEM_PWM
    if (argc >= 2) {
        long hz = strtol(argv[1], NULL, 10);
        if (!valves_set_pwm_freq((uint32_t)(hz > 0 ? hz : 0))) {
            printf("frequency must be 10-2000 Hz\n");
            return;
        }
    }
    printf("PWM frequency %lu Hz (build default %d Hz)\n", (unsigned long)valves_pwm_freq(), CONFIG_EVC_PWM_FREQ_HZ);
#else
    (void)argc;
    (void)argv;
    printf("freq: only for the OEM 3-pin PWM valve type\n");
#endif
}

static void handle(char *line)
{
    char *argv[MAX_ARGS];
    int argc = 0;
    for (char *tok = strtok(line, " \t"); tok != NULL && argc < MAX_ARGS; tok = strtok(NULL, " \t")) {
        argv[argc++] = tok;
    }
    if (argc == 0) {
        return;
    }
    control_activity();
    const char *c = argv[0];
    if (strcasecmp(c, "help") == 0 || strcmp(c, "?") == 0) {
        cmd_help();
    } else if (strcasecmp(c, "status") == 0 || strcasecmp(c, "s") == 0) {
        cmd_status();
    } else if (strcasecmp(c, "mode") == 0) {
        cmd_mode(argc, argv);
    } else if (strcasecmp(c, "map") == 0) {
        cmd_map(argc, argv);
    } else if (strcasecmp(c, "selftest") == 0) {
        control_status_t cs;
        control_get_status(&cs);
        valves_selftest_start(cs.target_open);
    } else if (strcasecmp(c, "pair") == 0) {
        ble_pairing_open();
    } else if (strcasecmp(c, "unpair") == 0) {
        ble_forget_all();
    } else if (strcasecmp(c, "pwm") == 0) {
        cmd_pwm(argc, argv);
    } else if (strcasecmp(c, "freq") == 0) {
        cmd_freq(argc, argv);
    } else if (strcasecmp(c, "can") == 0) {
        control_status_t cs;
        control_get_status(&cs);
        print_car(&cs.car);
    } else if (strcasecmp(c, "reboot") == 0) {
        printf("rebooting\n");
        fflush(stdout);
        vTaskDelay(pdMS_TO_TICKS(100));
        esp_restart();
    } else {
        printf("unknown command '%s', type 'help'\n", c);
    }
    fflush(stdout);
}

static void console_task(void *arg)
{
    (void)arg;
    int fd = fileno(stdin);
    int fl = fcntl(fd, F_GETFL, 0);
    fcntl(fd, F_SETFL, fl | O_NONBLOCK);
    char line[96];
    size_t n = 0;
    for (;;) {
        char ch;
        if (read(fd, &ch, 1) != 1) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        if (ch == '\r' || ch == '\n') {
            if (n > 0) {
                line[n] = '\0';
                handle(line);
                n = 0;
            }
        } else if (ch == '\b' || ch == 0x7f) {
            if (n > 0) {
                n--;
            }
        } else if (n < sizeof line - 1 && isprint((unsigned char)ch)) {
            line[n++] = ch;
        }
    }
}

void console_start(void)
{
    xTaskCreatePinnedToCore(console_task, "console", 4096, NULL, 3, NULL, 0);
}
