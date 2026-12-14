// CAN reception (TWAI, always listen-only), per-ID bookkeeping and the two output formats.
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    MODE_CANDUMP = 0,   // every frame as a Linux candump log line
    MODE_SLCAN,         // LAWICEL / SLCAN protocol for PC tools
} out_mode_t;

typedef struct {
    uint32_t bitrate;
    bool running;
    uint32_t frames;
    uint32_t frames_ext;
    uint32_t frames_rtr;
    uint32_t ids;
    int64_t last_rx_us;
    // From the TWAI driver (valid when running)
    const char *bus_state;
    uint32_t rx_missed;
    uint32_t bus_errors;
    uint32_t rec;          // receive error counter
} sniffer_stats_t;

uint32_t sniffer_saved_bitrate(void);          // from NVS, default 500 kbit/s
void sniffer_start(uint32_t bitrate);
bool sniffer_rate_supported(uint32_t bps);

void sniffer_set_mode(out_mode_t m);
out_mode_t sniffer_get_mode(void);
const char *sniffer_mode_name(out_mode_t m);

bool sniffer_request_bitrate(uint32_t bps);    // false if the rate is not supported
void sniffer_request_autobaud(void);

void sniffer_mark(const char *label);          // label may be NULL
void sniffer_list_ids(void);
void sniffer_set_only(const uint32_t *ids, int n);   // n = 0 shows all IDs
int sniffer_get_only(uint32_t *ids, int max);

void sniffer_slcan_set_open(bool open);
bool sniffer_slcan_is_open(void);
void sniffer_slcan_set_timestamps(bool on);

void sniffer_get_stats(sniffer_stats_t *st);
uint32_t sniffer_frame_count(void);
int64_t sniffer_last_rx_us(void);
