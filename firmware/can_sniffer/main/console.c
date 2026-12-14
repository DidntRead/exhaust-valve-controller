#include "console.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "board.h"
#include "driver/gpio.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "output.h"
#include "sniffer.h"
#include "version.h"

static int64_t s_led_mark_until;
static uint32_t s_fps;
static uint32_t s_slcan_drops_seen;
static uint32_t s_slcan_missed_seen;

static void say(const char *s)
{
    out_wait(s, strlen(s), pdMS_TO_TICKS(200));
}

void console_banner(void)
{
    sniffer_stats_t st;
    sniffer_get_stats(&st);
    out_printf("# %s %s | ESP32-S3 TWAI in listen-only mode: never transmits or ACKs\n", FW_NAME, FW_VERSION);
    out_printf("# bitrate %u kbit/s | mode %s | type 'help' + Enter for commands | BOOT button = MARK\n",
               (unsigned)(st.bitrate / 1000u), sniffer_mode_name(sniffer_get_mode()));
}

static void cmd_help(void)
{
    static const char *const k_lines[] = {
        "# commands (finish with Enter):",
        "#   mode candump|slcan        output: every frame as a candump log line, or SLCAN for PC tools",
        "#   bitrate [kbit/s|auto]     show or set the bus bitrate (saved); auto = probe for traffic",
        "#   mark [label]  (or m)      insert a marker line; the BOOT button does the same",
        "#   only <id> [id ...] | off  candump: show only these IDs (hex)",
        "#   ids                       every ID seen: frames, rate, last data",
        "#   stats                     counters, bus state, ignition input",
        "#   ver                       firmware version",
        "# SLCAN/LAWICEL commands (S6, O, L, C, V, N, F, Z1 ...) switch to SLCAN mode for PC tools;",
        "# 'mode candump' switches back. Transmit commands are refused: this firmware never sends.",
    };
    for (size_t i = 0; i < sizeof k_lines / sizeof k_lines[0]; i++) {
        out_printf("%s\n", k_lines[i]);
    }
}

static void cmd_stats(void)
{
    sniffer_stats_t st;
    sniffer_get_stats(&st);
    int64_t up_ms = esp_timer_get_time() / 1000;
    out_printf("# up %lld.%01d s | %u kbit/s listen-only | bus %s, rx-err %u | frames %u (%u/s, ext %u, rtr %u)\n",
               (long long)(up_ms / 1000), (int)((up_ms % 1000) / 100), (unsigned)(st.bitrate / 1000u),
               st.bus_state, (unsigned)st.rec, (unsigned)st.frames, (unsigned)s_fps, (unsigned)st.frames_ext,
               (unsigned)st.frames_rtr);
    out_printf("# IDs %u | rx-missed %u | bus-errors %u | usb-dropped %u | ign %d aux %d | mode %s\n",
               (unsigned)st.ids, (unsigned)st.rx_missed, (unsigned)st.bus_errors, (unsigned)out_total_drops(),
               gpio_get_level(PIN_IGN), gpio_get_level(PIN_AUX), sniffer_mode_name(sniffer_get_mode()));
    if (st.frames == 0u && st.bus_errors > 0u) {
        out_printf("# hint: bus errors but no frames -> probably the wrong bitrate, try 'bitrate auto'\n");
    } else if (st.frames == 0u) {
        out_printf("# hint: no traffic -> bus asleep (ignition off), wiring, or CAN-H/CAN-L swapped\n");
    }
    if (st.rx_missed > 0u) {
        out_printf("# note: rx-missed > 0 means frames were lost before the CAN task could read them\n");
    }
}

static void cmd_mode(int argc, char **argv)
{
    if (argc < 2) {
        out_printf("# mode %s\n", sniffer_mode_name(sniffer_get_mode()));
        return;
    }
    const char *m = argv[1];
    if (!strcmp(m, "candump") || !strcmp(m, "log")) {
        sniffer_set_mode(MODE_CANDUMP);
    } else if (!strcmp(m, "slcan")) {
        sniffer_set_mode(MODE_SLCAN);
        return;   // no '#' output in SLCAN mode
    } else {
        out_printf("# unknown mode '%s' (candump or slcan)\n", m);
        return;
    }
    out_printf("# mode %s\n", sniffer_mode_name(sniffer_get_mode()));
}

static void cmd_bitrate(int argc, char **argv)
{
    if (argc < 2) {
        sniffer_stats_t st;
        sniffer_get_stats(&st);
        out_printf("# bitrate %u kbit/s\n", (unsigned)(st.bitrate / 1000u));
        return;
    }
    if (!strcmp(argv[1], "auto")) {
        sniffer_request_autobaud();
        return;
    }
    char *end = NULL;
    unsigned long v = strtoul(argv[1], &end, 10);
    if (end != NULL && (*end == 'k' || *end == 'K')) {
        v *= 1000ul;
    } else if (v <= 1000ul) {
        v *= 1000ul;   // plain numbers up to 1000 are kbit/s
    }
    if (!sniffer_request_bitrate((uint32_t)v)) {
        out_printf("# unsupported bitrate; use 1000, 800, 500, 250, 125, 100, 50 (kbit/s) or auto\n");
    }
}

static void cmd_only(int argc, char **argv)
{
    uint32_t ids[16];
    if (argc < 2) {
        int n = sniffer_get_only(ids, 16);
        if (n == 0) {
            out_printf("# only: off (all IDs shown)\n");
            return;
        }
        char buf[160];
        char *p = buf;
        for (int i = 0; i < n; i++) {
            p += sprintf(p, " %X", (unsigned)ids[i]);
        }
        out_printf("# only:%s\n", buf);
        return;
    }
    if (!strcmp(argv[1], "off") || !strcmp(argv[1], "all")) {
        sniffer_set_only(NULL, 0);
        out_printf("# only: off (all IDs shown)\n");
        return;
    }
    int n = 0;
    for (int i = 1; i < argc && n < 16; i++) {
        char *end = NULL;
        unsigned long v = strtoul(argv[i], &end, 16);
        if (end == argv[i] || *end != '\0') {
            out_printf("# not a hex ID: %s\n", argv[i]);
            return;
        }
        ids[n++] = (uint32_t)v;
    }
    sniffer_set_only(ids, n);
    out_printf("# only: %d ID(s)\n", n);
}

static void cmd_mark(int argc, char **argv)
{
    char label[64];
    size_t len = 0;
    label[0] = '\0';
    for (int i = 1; i < argc; i++) {
        int n = snprintf(label + len, sizeof label - len, "%s%s", len ? " " : "", argv[i]);
        if (n < 0 || (size_t)n >= sizeof label - len) {
            break;
        }
        len += (size_t)n;
    }
    sniffer_mark(label);
    s_led_mark_until = esp_timer_get_time() + 400000;
}

static void text_cmd(char *s)
{
    char *argv[12];
    int argc = 0;
    char *save = NULL;
    for (char *tok = strtok_r(s, " \t", &save); tok != NULL && argc < 12; tok = strtok_r(NULL, " \t", &save)) {
        argv[argc++] = tok;
    }
    if (argc == 0) {
        return;
    }
    for (char *c = argv[0]; *c; c++) {
        *c = (char)tolower((unsigned char)*c);
    }
    if (argc > 1 && strcmp(argv[0], "mark") != 0 && strcmp(argv[0], "m") != 0) {
        for (char *c = argv[1]; *c; c++) {
            *c = (char)tolower((unsigned char)*c);
        }
    }
    const char *cmd = argv[0];
    if (!strcmp(cmd, "help") || !strcmp(cmd, "?") || !strcmp(cmd, "h")) {
        cmd_help();
    } else if (!strcmp(cmd, "ver") || !strcmp(cmd, "version")) {
        console_banner();
    } else if (!strcmp(cmd, "mode")) {
        cmd_mode(argc, argv);
    } else if (!strcmp(cmd, "bitrate") || !strcmp(cmd, "baud")) {
        cmd_bitrate(argc, argv);
    } else if (!strcmp(cmd, "mark") || !strcmp(cmd, "m")) {
        cmd_mark(argc, argv);
    } else if (!strcmp(cmd, "only") || !strcmp(cmd, "filter")) {
        cmd_only(argc, argv);
    } else if (!strcmp(cmd, "ids")) {
        sniffer_list_ids();
    } else if (!strcmp(cmd, "stats") || !strcmp(cmd, "status")) {
        cmd_stats();
    } else {
        out_printf("# unknown command '%s' (type 'help')\n", cmd);
    }
}

// ---------------------------------------------------------------- SLCAN / LAWICEL

static bool all_hex(const char *s, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        if (!isxdigit((unsigned char)s[i])) {
            return false;
        }
    }
    return true;
}

static bool is_slcan(const char *l, size_t n)
{
    switch (l[0]) {
    case 'O': case 'L': case 'C': case 'V': case 'v': case 'N': case 'F':
        return n == 1;
    case 'S':
        return n == 2 && l[1] >= '0' && l[1] <= '8';
    case 's':
        return n == 5 && all_hex(l + 1, 4);
    case 'Z': case 'X': case 'Q': case 'W':
        return n == 2 && l[1] >= '0' && l[1] <= '2';
    case 'M': case 'm':
        return n == 9 && all_hex(l + 1, 8);
    case 't': case 'r':
        return n >= 5 && all_hex(l + 1, 3) && l[4] >= '0' && l[4] <= '8';
    case 'T': case 'R':
        return n >= 10 && all_hex(l + 1, 8) && l[9] >= '0' && l[9] <= '8';
    default:
        return false;
    }
}

static void slcan_cmd(const char *s)
{
    static const uint32_t k_rates[] = { 10000, 20000, 50000, 100000, 125000, 250000, 500000, 800000, 1000000 };
    if (sniffer_get_mode() != MODE_SLCAN) {
        sniffer_set_mode(MODE_SLCAN);
    }
    bool open = sniffer_slcan_is_open();
    char buf[12];
    switch (s[0]) {
    case 'S':
        say(!open && sniffer_request_bitrate(k_rates[s[1] - '0']) ? "\r" : "\a");
        break;
    case 'O':
    case 'L':   // both open the channel; the controller is always listen-only
        if (open) {
            say("\a");
        } else {
            sniffer_slcan_set_open(true);
            say("\r");
        }
        break;
    case 'C':
        sniffer_slcan_set_open(false);
        say("\r");
        break;
    case 'V':
        say("V0100\r");
        break;
    case 'v':
        say("v0100\r");
        break;
    case 'N': {
        uint8_t mac[6] = { 0 };
        esp_efuse_mac_get_default(mac);
        snprintf(buf, sizeof buf, "N%02X%02X\r", mac[4], mac[5]);
        say(buf);
        break;
    }
    case 'F': {
        sniffer_stats_t st;
        sniffer_get_stats(&st);
        uint32_t drops = out_total_drops();
        unsigned flags = 0;
        if (drops != s_slcan_drops_seen || st.rx_missed != s_slcan_missed_seen) {
            flags |= 0x08u;   // data overrun
        }
        if (st.rec > 127u) {
            flags |= 0x20u;   // error passive
        }
        s_slcan_drops_seen = drops;
        s_slcan_missed_seen = st.rx_missed;
        snprintf(buf, sizeof buf, "F%02X\r", flags);
        say(buf);
        break;
    }
    case 'Z':
        sniffer_slcan_set_timestamps(s[1] == '1');
        say("\r");
        break;
    case 's':                         // custom bit timing: not supported
    case 't': case 'T':               // transmit: refused, listen-only firmware
    case 'r': case 'R':
        say("\a");
        break;
    default:                          // M, m, X, W, Q: accepted and ignored
        say("\r");
        break;
    }
}

// ---------------------------------------------------------------- task

static void dispatch(char *line)
{
    char *s = line;
    while (*s != '\0' && isspace((unsigned char)*s)) {
        s++;
    }
    size_t n = strlen(s);
    while (n > 0u && isspace((unsigned char)s[n - 1u])) {
        s[--n] = '\0';
    }
    if (n == 0u) {
        return;
    }
    if (is_slcan(s, n)) {
        slcan_cmd(s);
    } else {
        text_cmd(s);
    }
}

static void led_update(int64_t now)
{
    int on;
    if (now < s_led_mark_until) {
        on = 1;                                   // solid after a MARK
    } else {
        int64_t last = sniffer_last_rx_us();
        if (last != 0 && now - last < 200000) {
            on = (int)((now / 40000) & 1);        // fast flicker while frames arrive
        } else {
            on = (now % 2000000) < 60000;         // short heartbeat blink when the bus is quiet
        }
    }
    gpio_set_level(PIN_STATUS_LED, (uint32_t)on);
}

static void console_task(void *arg)
{
    (void)arg;
    char line[128];
    size_t len = 0;
    uint8_t buf[64];
    int btn_raw = 1;
    int btn_state = 1;
    int64_t btn_t = 0;
    int64_t fps_t = esp_timer_get_time();
    uint32_t fps_frames = 0;

    for (;;) {
        int n = in_read(buf, sizeof buf, pdMS_TO_TICKS(10));
        for (int i = 0; i < n; i++) {
            char c = (char)buf[i];
            if (c == '\r' || c == '\n') {
                if (len > 0u) {
                    line[len] = '\0';
                    dispatch(line);
                    len = 0;
                }
            } else if (c == 8 || c == 127) {
                if (len > 0u) {
                    len--;
                }
            } else if ((unsigned char)c >= 0x20u && len < sizeof line - 1u) {
                line[len++] = c;
            }
        }

        int64_t now = esp_timer_get_time();

        // BOOT button as MARK (debounced, on press)
        int lvl = gpio_get_level(PIN_BOOT_BTN);
        if (lvl != btn_raw) {
            btn_raw = lvl;
            btn_t = now;
        } else if (lvl != btn_state && now - btn_t > 30000) {
            btn_state = lvl;
            if (lvl == 0) {
                sniffer_mark(NULL);
                s_led_mark_until = now + 400000;
            }
        }

        if (now - fps_t >= 1000000) {
            uint32_t f = sniffer_frame_count();
            s_fps = f - fps_frames;
            fps_frames = f;
            fps_t = now;
        }

        led_update(now);
    }
}

void console_start(void)
{
    xTaskCreatePinnedToCore(console_task, "console", 6144, NULL, 4, NULL, 0);
}
