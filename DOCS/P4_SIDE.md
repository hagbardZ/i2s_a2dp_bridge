# P4 side (ESP32-P4 / retro-go) — Bluetooth UART link development file

Everything needed to develop the main-MCU side of the WROOM↔P4 Bluetooth
command link is in this file: wiring, the exact protocol the WROOM firmware
implements, a drop-in ESP-IDF driver for retro-go, integration points in the
mp3-player app, and a bench-test checklist.

## 1. Do we have all information? — yes, with these assumptions

Known/confirmed:

- **Wiring** (board connections as specified): WROOM GPIO23 ↔ P4 IO9,
  WROOM GPIO18 ↔ P4 IO8, common GND, 3.3 V logic both sides.
- **P4 pins IO8/IO9/IO29/IO30 are free in retro-go** — verified against all
  Martendo32 targets (`retro-go/components/retro-go/targets/martendo32*/config.h`):
  display SPI2 = IO17–23, SD card = SDMMC IO39–44, I²S audio = IO47–50,
  gamepad = IO2–5/11–14/26–27/45–46. Console is UART0 (IO37/38) + USB-Serial/JTAG
  (`targets/martendo32-ips-hdmi/sdkconfig`), and retro-go installs no UART driver
  anywhere. So a new UART2 on IO8/IO9 conflicts with nothing.
  (SPI2HDMI note: the RP2350 HDMI bridge taps the *same* LCD SPI bus + I²S;
  it adds no P4 pins.)
- **WROOM firmware behaviour** is fully specified by `src/main.cpp` in this
  repository (see §3). Autonomous mode (boot auto-reconnect, pairing button)
  is unchanged; the P4 link is an addition, not a requirement for operation.

Assumptions (changeable if your board/revision differs):

1. The board really routes WROOM IO23→P4 IO9 and WROOM IO18→P4 IO8 (the
   connections list this project started from) and a shared GND exists.
2. P4 firmware = retro-go on ESP32-P4 (ESP-IDF, WT0132P4-A1 core board),
   most likely UI integration point = `retro-go/mp3-player`.
3. Pairing a *new* device needs no PIN-entry UI: device in pairing mode →
   select it → connect; the Bluetooth stack handles SSP/PIN (default "1234")
   exactly like the WROOM's pairing button does today. If you later need
   PIN entry, that is a protocol extension on both sides.
4. No hardware flow control (RTS/CTS), no CRC — the link is a short internal
   board connection carrying short text lines; reliability comes from
   request/response + unsolicited events + timeouts on the P4 side.

## 2. Hardware

| Signal | WROOM-32 | ↔ | WT0132P4 (ESP32-P4) | Notes |
|---|---|---|---|---|
| WROOM TX → P4 RX | GPIO23 (IO23) | → | IO9 | P4 UART2 RX |
| P4 TX → WROOM RX | GPIO18 (IO18) | ← | IO8 | P4 UART2 TX |
| GND | GND | ↔ | GND | common ground, mandatory |
| (spare, unused) | IO2 / IO5 | ↔ | IO29 / IO30 | strapping pins on WROOM — leave alone for now |

- 115200 baud, 8N1, no flow control. 3.3 V only (both chips are 3.3 V IO).
- On the P4 use **UART2** with `uart_set_pin(UART_NUM_2, /*tx=*/8, /*rx=*/9, ...)`.
  UART2 has no fixed IO_MUX pins on ESP32-P4; the driver routes IO8/IO9 through
  the GPIO matrix. Do **not** use UART0 (IO37/38) — that is the P4 console/download port.
- Flashing the WROOM keeps using its UART0 programming interface (GPIO1/GPIO3);
  the command link uses different pins and does not interfere.

## 3. Protocol (implemented by the WROOM firmware)

Plain-text lines, `\n`-terminated (WROOM tolerates `\r\n`), ASCII.
Commands are case-insensitive. Responses and unsolicited events interleave —
the P4 side must be a line-based receiver, not a strict request/response exchange.

**Parsing rules**

- `DEV`/`STATUS`/`EVT CONNECTED` lines end with `name=<free text>`; the name may
  contain spaces. Parse all `key=value` fields *before* `name=`, then take the
  rest of the line as the name.
- MACs are printed `AA:BB:CC:DD:EE:FF` (uppercase). `CONNECT` also accepts
  12 hex digits without separators.
- Lines starting with `EVT` are unsolicited notifications; `DEV` additionally
  arrives streamed during a scan and as `LIST` replies.

**Commands (P4 → WROOM)**

| Command | Reply / effect |
|---|---|
| `PING` | `PONG` (use for handshake/retry after boot) |
| `VERSION` | `OK VERSION proto=1 name=MARTENDO32-BLUE` |
| `HELP` | `OK HELP PING STATUS SCAN LIST CONNECT DISCONNECT RECONNECT STOP VERSION` |
| `STATUS` | `STATUS bt=<CONNECTED\|CONNECTING\|DISCONNECTING\|DISCONNECTED> mac=<mac> mode=<AUTO\|SCAN\|TARGET\|IDLE> scanned=<n> name=<name>` |
| `SCAN [secs]` | Start manual scan (default 30 s, clamped 5–120). `OK SCANNING secs=<n>`, then `DEV` lines as devices are found, finally `EVT SCAN_END n=<count>`. Clears the device list on both sides. |
| `LIST` | Stored devices as `DEV` lines, then `OK ENDLIST n=<count>` |
| `CONNECT <mac\|index>` | Connect by MAC or 0-based list index. `OK CONNECTING mac=...`, result async via `EVT CONNECTED` / `EVT CONNECT_FAILED` / `EVT CONNECT_TIMEOUT` (30 s). On success the device becomes the persisted last device. |
| `DISCONNECT` | Intentional disconnect, no auto-reconnect afterwards. `OK DISCONNECTING` |
| `RECONNECT` | Reconnect last device: `OK RECONNECTING` or `ERR no_last_device` |
| `STOP` | Abort scan/target wait (audio connection untouched). `EVT SCAN_END n=<count>` if scanning, plus `OK STOPPED` |

**Unsolicited events (WROOM → P4)**

- `EVT READY proto=1` — once, right after the WROOM boots its BT stack
- `DEV mac=... rssi=<dBm> name=<name>` — during scan, once per new device (max 16 kept)
- `EVT CONNECTING mac=...`, `EVT CONNECTED mac=... name=...`,
  `EVT DISCONNECTING`, `EVT DISCONNECTED`
- `EVT SCAN_END n=<count>`, `EVT CONNECT_FAILED mac=...`, `EVT CONNECT_TIMEOUT mac=...`

**Timing / behaviour notes**

- Neither side owns the other: the WROOM also runs autonomously (boot
  auto-reconnect to last device, pairing button = fresh autonomous discovery).
  `SCAN`/`CONNECT` only take over while the P4 drives them. After a manual
  connection succeeds the WROOM returns to autonomous behaviour.
- After a *restart* of the BT stack (scan/connect while connected, or after
  `STOP`+new scan), the first `DEV` line can take ~10 s (ESP32-A2DP library
  stack-up delay). Show "scanning…" in the UI meanwhile. Switching modes while
  a scan is already running (e.g. `CONNECT` during `SCAN`) is immediate.
- `CONNECT` to a device that is not discoverable right now waits up to 30 s
  for it to appear in inquiry, then `EVT CONNECT_TIMEOUT`. The target device
  must be in pairing mode (or discoverable) for pairing to succeed.
- Switching away from a playing device (`SCAN`/`CONNECT` while connected)
  briefly interrupts audio — same as pressing the WROOM pairing button.

## 4. Drop-in P4 driver (ESP-IDF, for retro-go)

Copy the two files below into `retro-go/mp3-player/main/`, add `"btlink.c"` to
`COMPONENT_SRCS` in `retro-go/mp3-player/main/CMakeLists.txt`, and call
`btlink_init()` in `app_main()` (see §5). The driver owns UART2, runs its own
receive task, mirrors the WROOM device list (deduplicated by MAC, cleared on
each new `SCAN`), and delivers parsed events through a queue.

### `btlink.h`

```c
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BTLINK_UART_NUM   2
#define BTLINK_TX_GPIO    8    // P4 IO8  -> WROOM GPIO18 (RX)
#define BTLINK_RX_GPIO    9    // P4 IO9  <- WROOM GPIO23 (TX)
#define BTLINK_BAUD       115200
#define BTLINK_MAX_DEVS   16

typedef enum {
    BTLINK_EVT_NONE = 0,
    BTLINK_EVT_READY,
    BTLINK_EVT_DEV,              // new device found (also mirrored in device list)
    BTLINK_EVT_CONNECTED,
    BTLINK_EVT_CONNECTING,
    BTLINK_EVT_DISCONNECTED,
    BTLINK_EVT_DISCONNECTING,
    BTLINK_EVT_SCAN_END,
    BTLINK_EVT_CONNECT_FAILED,
    BTLINK_EVT_CONNECT_TIMEOUT,
    BTLINK_EVT_STATUS,
    BTLINK_EVT_PONG,
    BTLINK_EVT_OK,               // generic OK reply; check raw / n for details
    BTLINK_EVT_ERR,
    BTLINK_EVT_RAW,              // anything else (raw field holds the line)
} btlink_event_type_t;

typedef struct {
    char mac[18];                // "AA:BB:CC:DD:EE:FF"
    int  rssi;                   // dBm, DEV lines only
    char name[64];
} btlink_device_t;

typedef struct {
    btlink_event_type_t type;
    btlink_device_t device;      // valid for DEV / CONNECTED
    char mac[18];                // valid for CONNECTING / CONNECT_FAILED / CONNECT_TIMEOUT
    int  n;                      // SCAN_END / ENDLIST device count
    char bt_state[16];           // STATUS: CONNECTED/CONNECTING/DISCONNECTING/DISCONNECTED
    char mode[8];                // STATUS: AUTO/SCAN/TARGET/IDLE
    char name[64];               // STATUS / CONNECTED device name
    char raw[192];               // full line, always filled
} btlink_event_t;

esp_err_t btlink_init(void);
/** True once the WROOM answered PING or sent EVT READY since boot. */
bool btlink_ready(void);

esp_err_t btlink_send_line(const char *line);
esp_err_t btlink_ping(void);
esp_err_t btlink_status(void);
esp_err_t btlink_scan(unsigned secs);          // 0 = WROOM default (30 s)
esp_err_t btlink_list(void);
esp_err_t btlink_connect_mac(const char *mac); // "AA:BB:..." or 12 hex digits
esp_err_t btlink_connect_index(int index);     // 0-based, into btlink_get_devices()
esp_err_t btlink_disconnect(void);
esp_err_t btlink_reconnect(void);
esp_err_t btlink_stop(void);
esp_err_t btlink_version(void);

/** Copy the mirrored device list. Returns number of entries copied. */
int btlink_get_devices(btlink_device_t *out, int max_out);

/** Non-blocking: pop one parsed event. Returns false if none pending.
 *  Call from a single consumer (e.g. the UI loop). */
bool btlink_poll(btlink_event_t *ev_out);

#ifdef __cplusplus
}
#endif
```

### `btlink.c`

```c
#include "btlink.h"

#include <string.h>
#include <strings.h>
#include <stdlib.h>
#include <stdio.h>

#include "driver/uart.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

#define TAG "btlink"
#define RX_BUF_SIZE   1024
#define TX_BUF_SIZE   512
#define EVENT_QUEUE_LEN 16
#define LINE_MAX      192

static QueueHandle_t    s_queue;
static SemaphoreHandle_t s_dev_mutex;
static btlink_device_t  s_devices[BTLINK_MAX_DEVS];
static int              s_device_count;
static volatile bool    s_ready;
static bool             s_inited;

/* ---- small parsing helpers ------------------------------------------- */

/* Copy value of "key=" (must be at line start or after a space) up to the
 * next space or end of line. Returns false if key not present. */
static bool field_token(const char *line, const char *key, char *out, size_t out_len)
{
    const char *p = line;
    size_t klen = strlen(key);
    while (p) {
        p = strstr(p, key);
        if (!p) return false;
        if (p == line || p[-1] == ' ') break;
        p += klen;
    }
    p += klen;
    size_t n = 0;
    while (p[n] && p[n] != ' ' && p[n] != '\n' && n + 1 < out_len) {
        out[n] = p[n];
        n++;
    }
    out[n] = '\0';
    return n > 0;
}

/* Copy the rest of the line after "name=" (free text, may contain spaces). */
static bool field_name(const char *line, char *out, size_t out_len)
{
    const char *p = strstr(line, "name=");
    if (!p) return false;
    p += 5;
    strncpy(out, p, out_len - 1);
    out[out_len - 1] = '\0';
    /* strip trailing CR/LF */
    size_t n = strlen(out);
    while (n > 0 && (out[n - 1] == '\n' || out[n - 1] == '\r')) out[--n] = '\0';
    return true;
}

static void parse_line(const char *line, btlink_event_t *ev)
{
    memset(ev, 0, sizeof(*ev));
    strncpy(ev->raw, line, sizeof(ev->raw) - 1);
    ev->device.rssi = -127;

    if (strncmp(line, "EVT ", 4) == 0) {
        const char *kind = line + 4;
        if      (strncmp(kind, "READY", 5) == 0)         { ev->type = BTLINK_EVT_READY; s_ready = true; }
        else if (strncmp(kind, "CONNECTED", 9) == 0)     { ev->type = BTLINK_EVT_CONNECTED; }
        else if (strncmp(kind, "CONNECTING", 10) == 0)   { ev->type = BTLINK_EVT_CONNECTING; }
        else if (strncmp(kind, "DISCONNECTED", 12) == 0) { ev->type = BTLINK_EVT_DISCONNECTED; }
        else if (strncmp(kind, "DISCONNECTING", 13) == 0){ ev->type = BTLINK_EVT_DISCONNECTING; }
        else if (strncmp(kind, "SCAN_END", 8) == 0)      { ev->type = BTLINK_EVT_SCAN_END; }
        else if (strncmp(kind, "CONNECT_FAILED", 14) == 0){ ev->type = BTLINK_EVT_CONNECT_FAILED; }
        else if (strncmp(kind, "CONNECT_TIMEOUT", 15) == 0){ ev->type = BTLINK_EVT_CONNECT_TIMEOUT; }
        else ev->type = BTLINK_EVT_RAW;
    } else if (strncmp(line, "DEV ", 4) == 0) {
        ev->type = BTLINK_EVT_DEV;
    } else if (strncmp(line, "STATUS ", 7) == 0) {
        ev->type = BTLINK_EVT_STATUS;
    } else if (strcmp(line, "PONG") == 0) {
        ev->type = BTLINK_EVT_PONG;
        s_ready = true;
    } else if (strncmp(line, "OK ", 3) == 0) {
        ev->type = BTLINK_EVT_OK;
    } else if (strncmp(line, "ERR", 3) == 0) {
        ev->type = BTLINK_EVT_ERR;
    } else {
        ev->type = BTLINK_EVT_RAW;
    }

    char tok[24];
    if (field_token(line, "mac=", tok, sizeof(tok)))
        strncpy(ev->mac, tok, sizeof(ev->mac) - 1);
    strncpy(ev->device.mac, ev->mac, sizeof(ev->device.mac) - 1);
    if (field_name(line, ev->name, sizeof(ev->name)))
        strncpy(ev->device.name, ev->name, sizeof(ev->device.name) - 1);
    if (field_token(line, "rssi=", tok, sizeof(tok)))
        ev->device.rssi = atoi(tok);
    if (ev->type == BTLINK_EVT_SCAN_END || strstr(line, "ENDLIST")) {
        if (field_token(line, "n=", tok, sizeof(tok)))
            ev->n = atoi(tok);
    }
    if (ev->type == BTLINK_EVT_STATUS) {
        field_token(line, "bt=", ev->bt_state, sizeof(ev->bt_state));
        field_token(line, "mode=", ev->mode, sizeof(ev->mode));
        ev->device.rssi = -127;
    }
    if (ev->type == BTLINK_EVT_CONNECTED)
        strncpy(ev->device.name, ev->name, sizeof(ev->device.name) - 1);
}

/* ---- device-list mirror ---------------------------------------------- */

static void mirror_add(const btlink_device_t *dev)
{
    if (xSemaphoreTake(s_dev_mutex, pdMS_TO_TICKS(100)) != pdTRUE) return;
    for (int i = 0; i < s_device_count; i++) {
        if (strcmp(s_devices[i].mac, dev->mac) == 0) {
            s_devices[i].rssi = dev->rssi;
            if (dev->name[0]) strncpy(s_devices[i].name, dev->name, sizeof(s_devices[i].name) - 1);
            xSemaphoreGive(s_dev_mutex);
            return;
        }
    }
    if (s_device_count < BTLINK_MAX_DEVS)
        s_devices[s_device_count++] = *dev;
    xSemaphoreGive(s_dev_mutex);
}

static void mirror_clear(void)
{
    if (xSemaphoreTake(s_dev_mutex, pdMS_TO_TICKS(100)) != pdTRUE) return;
    s_device_count = 0;
    xSemaphoreGive(s_dev_mutex);
}

/* ---- receive task ----------------------------------------------------- */

static void btlink_task(void *arg)
{
    (void)arg;
    char line[LINE_MAX];
    int len = 0;
    uint8_t buf[256];

    for (;;) {
        int n = uart_read_bytes(BTLINK_UART_NUM, buf, sizeof(buf), pdMS_TO_TICKS(200));
        for (int i = 0; i < n; i++) {
            char c = (char)buf[i];
            if (c == '\n' || c == '\r') {
                if (len > 0) {
                    line[len] = '\0';
                    btlink_event_t ev;
                    parse_line(line, &ev);
                    if (ev.type == BTLINK_EVT_DEV)
                        mirror_add(&ev.device);
                    if (xQueueSend(s_queue, &ev, 0) != pdTRUE)
                        ESP_LOGW(TAG, "event queue full, dropping: %s", line);
                    len = 0;
                }
            } else if (len < (int)sizeof(line) - 1) {
                line[len++] = c;
            }
        }
    }
}

/* ---- public API -------------------------------------------------------- */

esp_err_t btlink_init(void)
{
    if (s_inited) return ESP_OK;

    uart_config_t cfg = {
        .baud_rate = BTLINK_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 0,
    };
    ESP_ERROR_CHECK(uart_param_config(BTLINK_UART_NUM, &cfg));
    /* UART2: no IO_MUX fixed pins on ESP32-P4, routed via GPIO matrix. */
    ESP_ERROR_CHECK(uart_set_pin(BTLINK_UART_NUM, BTLINK_TX_GPIO, BTLINK_RX_GPIO,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_driver_install(BTLINK_UART_NUM, RX_BUF_SIZE, TX_BUF_SIZE, 0, NULL, 0));

    s_queue = xQueueCreate(EVENT_QUEUE_LEN, sizeof(btlink_event_t));
    s_dev_mutex = xSemaphoreCreateMutex();
    if (!s_queue || !s_dev_mutex) return ESP_ERR_NO_MEM;

    xTaskCreate(btlink_task, "btlink", 4096, NULL, 5, NULL);
    s_inited = true;
    ESP_LOGI(TAG, "UART%d TX=IO%d RX=IO%d @%d ready", BTLINK_UART_NUM,
             BTLINK_TX_GPIO, BTLINK_RX_GPIO, BTLINK_BAUD);
    return ESP_OK;
}

bool btlink_ready(void) { return s_ready; }

esp_err_t btlink_send_line(const char *line)
{
    if (!s_inited) return ESP_ERR_INVALID_STATE;
    size_t len = strlen(line);
    uart_write_bytes(BTLINK_UART_NUM, line, len);
    uart_write_bytes(BTLINK_UART_NUM, "\n", 1);
    return ESP_OK;
}

esp_err_t btlink_ping(void)     { return btlink_send_line("PING"); }
esp_err_t btlink_status(void)   { return btlink_send_line("STATUS"); }
esp_err_t btlink_list(void)     { return btlink_send_line("LIST"); }
esp_err_t btlink_disconnect(void){ return btlink_send_line("DISCONNECT"); }
esp_err_t btlink_reconnect(void){ return btlink_send_line("RECONNECT"); }
esp_err_t btlink_stop(void)     { return btlink_send_line("STOP"); }
esp_err_t btlink_version(void)  { return btlink_send_line("VERSION"); }

esp_err_t btlink_scan(unsigned secs)
{
    mirror_clear();   /* WROOM clears its list on SCAN too — keep indices in sync */
    char buf[32];
    if (secs == 0) return btlink_send_line("SCAN");
    snprintf(buf, sizeof(buf), "SCAN %u", secs);
    return btlink_send_line(buf);
}

esp_err_t btlink_connect_mac(const char *mac)
{
    char buf[48];
    snprintf(buf, sizeof(buf), "CONNECT %s", mac);
    return btlink_send_line(buf);
}

esp_err_t btlink_connect_index(int index)
{
    char buf[32];
    snprintf(buf, sizeof(buf), "CONNECT %d", index);
    return btlink_send_line(buf);
}

int btlink_get_devices(btlink_device_t *out, int max_out)
{
    int copied = 0;
    if (!s_dev_mutex) return 0;
    if (xSemaphoreTake(s_dev_mutex, pdMS_TO_TICKS(100)) != pdTRUE) return 0;
    copied = s_device_count < max_out ? s_device_count : max_out;
    memcpy(out, s_devices, copied * sizeof(btlink_device_t));
    xSemaphoreGive(s_dev_mutex);
    return copied;
}

bool btlink_poll(btlink_event_t *ev_out)
{
    return s_queue && xQueueReceive(s_queue, ev_out, 0) == pdTRUE;
}
```

## 5. Integration into retro-go mp3-player

1. Copy `btlink.h`/`btlink.c` (above) into `retro-go/mp3-player/main/`.
2. In `retro-go/mp3-player/main/CMakeLists.txt` change:

   ```cmake
   set(COMPONENT_SRCS "main.c" "btlink.c")
   ```

3. In `retro-go/mp3-player/main/main.c` add `#include "btlink.h"` with the other
   includes, and start the link in `app_main()` right after `rg_system_init(...)`
   (or next to the existing `session-save` task creation):

   ```c
   if (btlink_init() != ESP_OK)
       RG_LOGE("app_main: btlink init failed");
   ```

4. Drive it from the UI event loop — poll events each frame/tick and act:

   ```c
   btlink_event_t ev;
   while (btlink_poll(&ev)) {
       switch (ev.type) {
           case BTLINK_EVT_READY:
           case BTLINK_EVT_PONG:
               btlink_status();            // refresh connection state in UI
               break;
           case BTLINK_EVT_DEV:
               /* ev.device: mac / rssi / name — list already mirrored,
                  redraw device list from btlink_get_devices() */
               break;
           case BTLINK_EVT_SCAN_END:
               /* ev.n devices found; enable LIST/select interactions */
               break;
           case BTLINK_EVT_CONNECTED:
               /* show ev.device.name/mac as active output */
               break;
           case BTLINK_EVT_DISCONNECTED:
               /* clear "active output" indicator */
               break;
           case BTLINK_EVT_CONNECT_FAILED:
           case BTLINK_EVT_CONNECT_TIMEOUT:
               /* show error for ev.mac */
               break;
           default:
               break;
       }
   }
   ```

5. Typical user flow to wire to buttons/menu entries:

   - BT menu opens → `btlink_ping()` + `btlink_status()` (retry ping a few times
     if `btlink_ready()` is false — WROOM may still be booting).
   - "Search devices" → `btlink_scan(30)`; list updates live from `DEV` events /
     `btlink_get_devices()`.
   - User selects a row → `btlink_connect_index(i)` (indices match: both sides
     clear on `SCAN` and append in arrival order; `LIST` replies are deduplicated
     by MAC in the mirror).
   - "Disconnect" → `btlink_disconnect()`; "Reconnect last" → `btlink_reconnect()`;
     leaving the menu mid-scan → `btlink_stop()`.

## 6. Bench-test checklist

Do this before wiring the P4 UI — it isolates cabling/protocol from UI work:

1. Flash the WROOM with the current firmware (UART0 programming interface,
   GPIO1/GPIO3 — see README "Flashing the Wroom module").
2. Connect a 3.3 V USB-UART adapter: adapter RX ← WROOM GPIO23, adapter TX → GPIO18,
   GND ↔ GND. Terminal 115200 8N1, send `PING` + Enter → expect `PONG`.
   Also expect `EVT READY proto=1` shortly after WROOM boot.
3. Put a Bluetooth speaker/headphone in pairing mode near the WROOM.
   Send `SCAN 30` → expect `OK SCANNING`, then `DEV` lines within ~10–40 s,
   then `EVT SCAN_END n=<count>`. Send `LIST` to re-dump.
4. Send `CONNECT 0` (or the MAC from a `DEV` line) → expect `OK CONNECTING`,
   then `EVT CONNECTING`, then `EVT CONNECTED mac=... name=...` and audio routing.
   Power-cycle the WROOM → it should auto-reconnect to that device.
5. Now put the P4 driver in: flash retro-go mp3-player with btlink linked in
   (even before any UI), wire P4 IO8→WROOM GPIO18 and P4 IO9←WROOM GPIO23,
   and log `btlink_poll()` events to the retro-go console for one session:
   boot → `READY`; menu action → `SCAN` → `DEV`/`SCAN_END`; select →
   `CONNECTED`. If nothing arrives: check TX/RX not swapped (IO8 is P4 *TX*,
   IO9 is P4 *RX*), common GND, 3.3 V levels, and that you used UART2
   (IO8/IO9), not UART0 (IO37/IO38, the P4 console).
6. Regression: with the link idle (no commands), verify autonomous behaviour
   still works — boot reconnect and the WROOM pairing button on GPIO4.

## 7. Known limitations / future options

- No CRC/checksum and no hardware flow control by design (short internal link,
  low command rate). If line corruption is ever observed, add a checksum as a
  protocol-v2 extension — `VERSION`/`proto=` already versions the protocol.
- Device names are truncated to 32 chars on the WROOM and 63 on the P4 mirror.
- The spare connections WROOM IO2/IO5 ↔ P4 IO29/IO30 could later become
  RTS/CTS flow control or a WROOM-reset line; IO2/IO5 are WROOM strapping
  pins, so treat their levels carefully during WROOM reset if ever used.
- WROOM firmware updates remain a manual UART0 flashing procedure
  (see README); the P4 command link cannot (and need not) flash the WROOM.
