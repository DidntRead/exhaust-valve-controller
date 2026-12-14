#include "output.h"

#include <stdarg.h>
#include <stdio.h>

#include "driver/usb_serial_jtag.h"
#include "esp_err.h"
#include "freertos/ringbuf.h"
#include "freertos/task.h"

#define OUT_RING_BYTES (32 * 1024)   // ~200 ms of a fully loaded 500 kbit/s bus in candump text
#define OUT_CHUNK      2048

static RingbufHandle_t s_rb;
static uint32_t s_drops_total;

static void usb_tx_task(void *arg)
{
    (void)arg;
    for (;;) {
        size_t len = 0;
        uint8_t *p = (uint8_t *)xRingbufferReceiveUpTo(s_rb, &len, portMAX_DELAY, OUT_CHUNK);
        if (p == NULL) {
            continue;
        }
        size_t off = 0;
        while (off < len) {
            // Blocks while no host has the port open; the ring buffer then fills and new lines are dropped.
            int n = usb_serial_jtag_write_bytes(p + off, len - off, portMAX_DELAY);
            if (n > 0) {
                off += (size_t)n;
            }
        }
        vRingbufferReturnItem(s_rb, p);
    }
}

void out_init(void)
{
    usb_serial_jtag_driver_config_t cfg = {
        .tx_buffer_size = 4096,
        .rx_buffer_size = 1024,
    };
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&cfg));
    s_rb = xRingbufferCreate(OUT_RING_BYTES, RINGBUF_TYPE_BYTEBUF);
    configASSERT(s_rb != NULL);
    xTaskCreatePinnedToCore(usb_tx_task, "usb_tx", 3072, NULL, 5, NULL, 0);
}

static bool send(const char *s, size_t n, TickType_t wait, bool count_drop)
{
    if (s_rb != NULL && xRingbufferSend(s_rb, s, n, wait) == pdTRUE) {
        return true;
    }
    if (count_drop) {
        __atomic_fetch_add(&s_drops_total, 1u, __ATOMIC_RELAXED);
    }
    return false;
}

bool out_try(const char *s, size_t n)
{
    return send(s, n, 0, true);
}

bool out_try_nocount(const char *s, size_t n)
{
    return send(s, n, 0, false);
}

bool out_wait(const char *s, size_t n, TickType_t wait)
{
    return send(s, n, wait, true);
}

void out_printf(const char *fmt, ...)
{
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    if (n <= 0) {
        return;
    }
    if (n >= (int)sizeof buf) {
        n = (int)sizeof buf - 1;
        buf[n - 1] = '\n';
    }
    out_wait(buf, (size_t)n, pdMS_TO_TICKS(200));
}

int in_read(uint8_t *buf, size_t n, TickType_t wait)
{
    int r = usb_serial_jtag_read_bytes(buf, (uint32_t)n, wait);
    return r > 0 ? r : 0;
}

uint32_t out_total_drops(void)
{
    return __atomic_load_n(&s_drops_total, __ATOMIC_RELAXED);
}
