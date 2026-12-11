#include <Arduino.h>
#include <driver/i2s.h>
#include <BluetoothA2DPSource.h>
#include <freertos/stream_buffer.h>
#include <Adafruit_NeoPixel.h>
#include <nvs.h>
#include <nvs_flash.h>
#include <ctype.h>
#include <string.h>
#include <stdarg.h>

// ── M5 Echo I2S RX pin mapping (retro-go input) ──────────────
#define PIN_RX_BCK      19
#define PIN_RX_WS       33
#define PIN_RX_DATA     22

#define PIN_BTN         4   // press this button to pair a new device
#define PIN_LED         27      // SK6812 RGB LED (NEOPIXEL)
#define PIN_STATUS_LED  12//13      // plain status LED (flash rate = BT state)

// ── UART2 command link to the Martendo32 main MCU (ESP32-P4) ──
// WROOM TX (GPIO23) -> P4 IO9 (RX),  WROOM RX (GPIO18) <- P4 IO8 (TX).
// UART0 (GPIO1/GPIO3) stays untouched: programming + Serial debug logs.
#define PIN_LINK_TX     23
#define PIN_LINK_RX     18
#define LINK_BAUD       115200
#define PROTO_VERSION   1
#define SCAN_TIMEOUT_MS_DEFAULT 30000UL
#define TARGET_TIMEOUT_MS       30000UL
// PLAIN LED STATE
// connected = ON
// connecting = medium blink 250ms
// Disconnecting = slow blink 500ms
// Disconneced= fast blink 100ms



// ── Bluetooth ─────────────────────────────────────────────────
#define BT_DEVICE_NAME  "MARTENDO32-BLUE"

// ── Fixed sample rate (optional) ──────────────────────────────
// Uncomment and set to lock the software to a single sample rate
// (e.g. 44100, 48000). When defined, the input-rate scanner is
// disabled and the software only works at the given rate.
// When commented out, the software auto-detects the input rate.
//#define FIXED_SAMPLE_RATE 44100

// ── Tuning ────────────────────────────────────────────────────
#define A2DP_BUF_SIZE       16384
#define I2S_READ_BYTES      2048

// ── Globals ───────────────────────────────────────────────────
static BluetoothA2DPSource a2dp_source;
static StreamBufferHandle_t a2dp_buf;
static Adafruit_NeoPixel   led(1, PIN_LED, NEO_GRB + NEO_KHZ800);
static HardwareSerial      BTLink(2);   // UART2 -> ESP32-P4 command link

// ── P4 command-link state ─────────────────────────────────────
// MODE_AUTO:   autonomous (boot / button): connect first sink found.
// MODE_SCAN:   P4 requested a scan: collect devices, keep scanning.
// MODE_TARGET: P4 selected a device: connect when its MAC appears.
// MODE_IDLE:   scan/target stopped, not scanning (until next command).
enum LinkMode { MODE_AUTO = 0, MODE_SCAN, MODE_TARGET, MODE_IDLE };
static volatile int      link_mode     = MODE_AUTO;
static esp_bd_addr_t     target_peer;                    // valid if target_valid
static volatile bool     target_valid  = false;
static volatile bool     target_failed = false;          // set by BT cb on failed connect
static uint32_t          window_started_ms = 0;          // scan/target window start
static uint32_t          window_timeout_ms = SCAN_TIMEOUT_MS_DEFAULT;
static char              current_peer_name[33] = "";

#define MAX_SCANNED 16
struct ScannedDevice { esp_bd_addr_t bda; char name[33]; int rssi; };
static ScannedDevice     scanned[MAX_SCANNED];
static volatile int      scanned_count = 0;
static SemaphoreHandle_t scanned_mutex = nullptr;

#ifdef FIXED_SAMPLE_RATE
static volatile uint32_t input_hz            = FIXED_SAMPLE_RATE;
#define SINK_TARGET_HZ  ((float)FIXED_SAMPLE_RATE)
#else
static volatile uint32_t input_hz            = 44100;   // live-measured input rate (smoothed)
#define SINK_TARGET_HZ  44100.0f                          // nominal sink rate
#endif
static volatile bool     audio_detected      = false;
static volatile bool     user_disconnect_req  = false;  // set when button forces a switch
static esp_bd_addr_t     current_peer;                  // MAC of the sink we are paired to
static volatile esp_a2d_connection_state_t bt_state = ESP_A2D_CONNECTION_STATE_DISCONNECTED;
static volatile uint32_t measured_rate = 0;
static volatile uint32_t sink_frames_consumed = 0;      // total frames pulled by sink callback
static volatile uint32_t input_frames_since_print = 0;
static int16_t           read_buf[I2S_READ_BYTES / 2];
static int16_t           resampled[4096];
static float             resample_step;                 // input frames per output frame (adaptive)
static float             src_pos = 0.0f;                // resampler phase (input frames)
static float             servo_scale = 1.0f;            // buffer-level rate trim (1.0 = nominal)

// ── Last-device persistence ───────────────────────────────────
// Persist the current sink's address to NVS under the exact namespace/key the
// ESP32-A2DP library reads on boot ("connected_bda"/"src_bda"). This is needed
// because a fresh-discovery connection (button) never writes NVS itself, so
// "last_connection" stays stale across reboots (e.g. M5 restarts straight back
// to an old speaker instead of the headphones you last used).
static void persist_last_connection(const esp_bd_addr_t &bda) {
    nvs_handle h;
    if (nvs_open("connected_bda", NVS_READWRITE, &h) == ESP_OK) {
        if (nvs_set_blob(h, "src_bda", bda, ESP_BD_ADDR_LEN) == ESP_OK)
            nvs_commit(h);
        nvs_close(h);
    }
}

// ── P4 link helpers ───────────────────────────────────────────
static void mac_to_str(const uint8_t *bda, char *out, size_t out_len) {
    snprintf(out, out_len, "%02X:%02X:%02X:%02X:%02X:%02X",
             bda[0], bda[1], bda[2], bda[3], bda[4], bda[5]);
}

static bool mac_is_zero(const uint8_t *bda) {
    for (int i = 0; i < ESP_BD_ADDR_LEN; i++) if (bda[i]) return false;
    return true;
}

// Send one complete protocol line (single write, safe from BT callbacks).
static void link_send(const char *line) {
    BTLink.write(reinterpret_cast<const uint8_t *>(line), strlen(line));
}

static void link_printf(const char *fmt, ...) {
    char buf[192];
    va_list ap; va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    link_send(buf);
}

// Accept "AA:BB:CC:DD:EE:FF", "AA-BB-..." or 12 hex digits. Returns false on garbage.
static bool parse_mac(const char *s, esp_bd_addr_t out) {
    char hex[13];
    int n = 0;
    for (const char *p = s; *p; p++) {
        if (*p == ':' || *p == '-') continue;
        if (!isxdigit((unsigned char)*p)) return false;
        if (n >= 12) return false;
        hex[n++] = *p;
    }
    if (n != 12) return false;
    hex[12] = '\0';
    for (int i = 0; i < ESP_BD_ADDR_LEN; i++) {
        char byte_str[3] = {hex[2 * i], hex[2 * i + 1], '\0'};
        out[i] = (uint8_t)strtoul(byte_str, nullptr, 16);
    }
    return true;
}

static const char *link_mode_name(int m) {
    switch (m) {
        case MODE_SCAN:   return "SCAN";
        case MODE_TARGET: return "TARGET";
        case MODE_IDLE:   return "IDLE";
        default:          return "AUTO";
    }
}

// Add/update device in scan list. Returns true if newly added.
static bool scanned_add(const uint8_t *bda, const char *name, int rssi) {
    bool added = false;
    if (scanned_mutex && xSemaphoreTake(scanned_mutex, pdMS_TO_TICKS(20)) != pdTRUE)
        return false;
    int idx = -1;
    for (int i = 0; i < scanned_count; i++)
        if (memcmp(scanned[i].bda, bda, ESP_BD_ADDR_LEN) == 0) { idx = i; break; }
    if (idx < 0 && scanned_count < MAX_SCANNED) {
        idx = scanned_count++;
        memcpy(scanned[idx].bda, bda, ESP_BD_ADDR_LEN);
        added = true;
    }
    if (idx >= 0) {
        scanned[idx].rssi = rssi;
        if (name && name[0]) {
            strncpy(scanned[idx].name, name, sizeof(scanned[idx].name) - 1);
            scanned[idx].name[sizeof(scanned[idx].name) - 1] = '\0';
        }
    }
    if (scanned_mutex) xSemaphoreGive(scanned_mutex);
    return added;
}

static void scanned_clear(void) {
    if (scanned_mutex && xSemaphoreTake(scanned_mutex, pdMS_TO_TICKS(20)) != pdTRUE)
        return;
    scanned_count = 0;
    if (scanned_mutex) xSemaphoreGive(scanned_mutex);
}

// ── LED status ────────────────────────────────────────────────
static void led_set(uint8_t r, uint8_t g, uint8_t b) {
    led.setPixelColor(0, led.Color(r, g, b));
    led.show();
}

static void led_update(void) {
    // Fading pulse for "searching" states
    static uint8_t pulse = 0;
    static int8_t  pulse_dir = 4;
    pulse += pulse_dir;
    if (pulse >= 128 || pulse == 0) pulse_dir = -pulse_dir;

    switch (bt_state) {
        case ESP_A2D_CONNECTION_STATE_CONNECTED:
            if (audio_detected)
                led_set(0, 64, 0);                         // green — streaming
            else
                led_set(0, 0, 64);                         // blue — connected, no audio
            break;
        case ESP_A2D_CONNECTION_STATE_CONNECTING:
            led_set(pulse, pulse / 2, 0);                  // orange pulse — connecting
            break;
        case ESP_A2D_CONNECTION_STATE_DISCONNECTING:
            led_set(pulse / 2, 0, pulse / 2);              // purple pulse — disconnecting
            break;
        case ESP_A2D_CONNECTION_STATE_DISCONNECTED:
        default:
            led_set(pulse, 0, 0);                          // red pulse — searching
            break;
    }
}

// ── Plain status LED (GPIO13) ────────────────────────────────
// Connected = steady ON; otherwise the flash rate encodes the state:
//   connecting   -> medium blink  (250 ms)
//   disconnecting-> slow blink    (500 ms)
//   disconnected -> fast blink    (100 ms)
// Called every loop iteration; millis()-based so it never blocks audio.
static void status_led_update(void) {
    static uint32_t last_toggle = 0;
    static bool     on = false;
    bool     steady_on = false;
    uint32_t period_ms = 0;

    switch (bt_state) {
        case ESP_A2D_CONNECTION_STATE_CONNECTED:
            steady_on = true;
            break;
        case ESP_A2D_CONNECTION_STATE_CONNECTING:
            period_ms = 250;
            break;
        case ESP_A2D_CONNECTION_STATE_DISCONNECTING:
            period_ms = 500;
            break;
        case ESP_A2D_CONNECTION_STATE_DISCONNECTED:
        default:
            period_ms = 100;
            break;
    }

    if (steady_on) {
        if (!on) {
            on = true;
            digitalWrite(PIN_STATUS_LED, HIGH);
        }
    } else if (millis() - last_toggle >= period_ms) {
        last_toggle = millis();
        on = !on;
        digitalWrite(PIN_STATUS_LED, on ? HIGH : LOW);
    }
}

// ── A2DP source callback (runs on BT task, core 0) ───────────
static int32_t a2dp_callback(uint8_t *data, int32_t length)
{
    // The A2DP stack may invoke this with a NULL/length-0 request (e.g. on
    // media stop or during reconfiguration). xStreamBufferReceive asserts on
    // a NULL destination, which crashed the M5 mid-stream — guard it here.
    if (data == nullptr || length <= 0)
        return 0;
    int32_t got = xStreamBufferReceive(a2dp_buf, data, length, pdMS_TO_TICKS(5));
    if (got < 0) got = 0;
    // Always hand the SBC encoder a COMPLETE PCM buffer. A short read would
    // become a truncated SBC frame -> audible clicks. Pad the remainder with
    // silence so the media task can never underrun or glitch.
    if (got < length)
        memset(data + got, 0, length - got);
    sink_frames_consumed += length / 4;
    return length;
}

// ── Bluetooth connection callbacks ────────────────────────────
static void on_bt_state_changed(esp_a2d_connection_state_t state, void*) {
    bt_state = state;
    Serial.printf("[BT] State: %s\n",
                  state == ESP_A2D_CONNECTION_STATE_CONNECTED    ? "Connected" :
                  state == ESP_A2D_CONNECTION_STATE_DISCONNECTED ? "Disconnected" :
                  state == ESP_A2D_CONNECTION_STATE_CONNECTING   ? "Connecting" :
                  state == ESP_A2D_CONNECTION_STATE_DISCONNECTING? "Disconnecting" : "?");
    if (state == ESP_A2D_CONNECTION_STATE_CONNECTED) {
        Serial.println("[BT] Sink connected");
        // The library's last_connection is the device we just connected to
        // (discovery match or NVS reconnect) — more reliable than current_peer,
        // which the ssid callback never sets on the boot-reconnect path.
        esp_bd_addr_t *lib_peer = a2dp_source.get_last_peer_address();
        if (lib_peer && !mac_is_zero(*lib_peer))
            memcpy(current_peer, *lib_peer, ESP_BD_ADDR_LEN);
        char mac[18]; mac_to_str(current_peer, mac, sizeof(mac));
        link_printf("EVT CONNECTED mac=%s name=%s\n", mac, current_peer_name);
        // A manual target connection completed: back to autonomous behaviour.
        if (link_mode == MODE_TARGET) { link_mode = MODE_AUTO; target_valid = false; }
        // Re-enable auto-reconnect now that we are paired with a real sink, so
        // a future drop (or reboot) healthily reconnects to this device. This
        // is deliberately NOT done in the button handler (see there for why).
        a2dp_source.set_auto_reconnect(true);
        // persist the current sink so a reboot resumes THIS device instead of
        // whatever stale address the library kept in NVS (boot auto-reconnect
        // reads exactly this blob).
        persist_last_connection(current_peer);
        // A fresh connection completes a user-initiated device switch, so we
        // can safely arm the drop-reconnect logic again.
        user_disconnect_req = false;
        // Flush stale pre-connect audio so the buffer starts clean
        uint8_t b;
        while (xStreamBufferReceive(a2dp_buf, &b, 1, 0) != 0) {}
    } else if (state == ESP_A2D_CONNECTION_STATE_CONNECTING) {
        // The button's fresh discovery is now actively trying a new sink; the
        // user-switch intent is satisfied, so subsequent drops are real drops
        // and should auto-reconnect.
        user_disconnect_req = false;
        const esp_bd_addr_t &peer = target_valid ? target_peer : current_peer;
        char mac[18]; mac_to_str(peer, mac, sizeof(mac));
        link_printf("EVT CONNECTING mac=%s\n", mac);
    } else if (state == ESP_A2D_CONNECTION_STATE_DISCONNECTING) {
        link_send("EVT DISCONNECTING\n");
    } else if (state == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
        link_send("EVT DISCONNECTED\n");
        // Genuine connect failure (not our own teardown, where
        // user_disconnect_req is still set): let loop() end the target wait.
        if (link_mode == MODE_TARGET && !user_disconnect_req)
            target_failed = true;
        // A connection dropped. If this was NOT a user-initiated switch (button
        // press), kick off the library's native reconnect to the last device.
        // Discovery-initiated connections never arm the library's internal
        // is_autoreconnect_allowed flag, so without this the M5 would sit in
        // "waiting" forever after e.g. a Philips power-cycle. reconnect() arms
        // that flag and retries connect_to(last_connection), which is exactly
        // the path that already works for the MS425.
        if (!user_disconnect_req && link_mode == MODE_AUTO) {
            Serial.println("[BT] Sink dropped - reconnecting to last device...");
            a2dp_source.reconnect();
        }
    }
}

// ── Bluetooth discovery filter ────────────────────────────────
// Called for every A2DP-compatible device found during inquiry. The library
// already filters out incompatible classes-of-device before invoking this.
// Return value steers the library: true = stop discovery and connect to this
// device, false = keep scanning. Behaviour depends on the link mode:
//   MODE_AUTO   -> accept first sink (original autonomous/button behaviour)
//   MODE_SCAN   -> record device, stream "DEV ..." to P4, keep scanning
//   MODE_TARGET -> accept only the MAC the P4 selected, keep scanning otherwise
//   MODE_IDLE   -> never auto-connect
static bool on_ssid(const char *ssid, esp_bd_addr_t address, int rssi) {
    char mac[18];
    snprintf(mac, sizeof(mac), "%02x:%02x:%02x:%02x:%02x:%02x",
             address[0], address[1], address[2],
             address[3], address[4], address[5]);
    Serial.printf("[SSID] Found sink: \"%s\" (%s) RSSI=%d\n", ssid, mac, rssi);
    memcpy(current_peer, address, ESP_BD_ADDR_LEN);
    if (ssid) {
        strncpy(current_peer_name, ssid, sizeof(current_peer_name) - 1);
        current_peer_name[sizeof(current_peer_name) - 1] = '\0';
    }
    switch (link_mode) {
        case MODE_SCAN: {
            if (scanned_add(address, ssid, rssi)) {
                char umac[18]; mac_to_str(address, umac, sizeof(umac));
                link_printf("DEV mac=%s rssi=%d name=%s\n", umac, rssi, ssid ? ssid : "");
            }
            return false;
        }
        case MODE_TARGET: {
            // Silently remember other sinks too (LIST/index stays usable).
            scanned_add(address, ssid, rssi);
            if (target_valid && memcmp(address, target_peer, ESP_BD_ADDR_LEN) == 0)
                return true;   // library cancels discovery and connects
            return false;
        }
        case MODE_IDLE:
            return false;
        default:   // MODE_AUTO
            return true;
    }
}

// ── P4 command-link handling (loop context) ───────────────────
// Line protocol, 115200 8N1, '\n'-terminated, case-insensitive commands:
//   PING | STATUS | SCAN [secs] | LIST | CONNECT <mac|index>
//   DISCONNECT | RECONNECT | STOP | VERSION | HELP
// Responses: PONG / STATUS ... / DEV ... / OK ... / ERR ...
// Unsolicited: EVT READY|CONNECTED|CONNECTING|DISCONNECTED|SCAN_END|...
// See README.md "P4 UART command interface" for the full specification.

static void bt_restart_discovery(int mode) {
    // Same teardown/start sequence as the pairing button handler.
    link_mode = mode;
    window_started_ms = millis();
    target_failed = false;
    user_disconnect_req = true;
    a2dp_source.set_auto_reconnect(false);
    a2dp_source.end(false);
    delay(300);
    a2dp_source.start(BT_DEVICE_NAME);
}

// Enter scan/target mode, reusing an already-running discovery if possible.
static void ensure_discovery_mode(int mode) {
    if (bt_state == ESP_A2D_CONNECTION_STATE_CONNECTED ||
        bt_state == ESP_A2D_CONNECTION_STATE_CONNECTING) {
        bt_restart_discovery(mode);          // switch away from current sink
    } else if (a2dp_source.is_discovery_active()) {
        link_mode = mode;                    // just steer the ssid callback
        window_started_ms = millis();
        target_failed = false;
    } else {
        bt_restart_discovery(mode);          // idle/stopped: fresh start
    }
}

static void stop_scan_window(bool announce) {
    if (a2dp_source.is_discovery_active())
        a2dp_source.cancel_discovery();
    link_mode = MODE_IDLE;
    target_valid = false;
    target_failed = false;
    if (announce)
        link_printf("EVT SCAN_END n=%d\n", scanned_count);
}

static void cmd_status(void) {
    const char *bt = "DISCONNECTED";
    if (bt_state == ESP_A2D_CONNECTION_STATE_CONNECTED)         bt = "CONNECTED";
    else if (bt_state == ESP_A2D_CONNECTION_STATE_CONNECTING)   bt = "CONNECTING";
    else if (bt_state == ESP_A2D_CONNECTION_STATE_DISCONNECTING) bt = "DISCONNECTING";
    const esp_bd_addr_t &peer =
        (link_mode == MODE_TARGET && target_valid) ? target_peer : current_peer;
    char mac[18]; mac_to_str(peer, mac, sizeof(mac));
    // name goes last: it is free text and may contain spaces; take rest of line.
    link_printf("STATUS bt=%s mac=%s mode=%s scanned=%d name=%s\n",
                bt, mac, link_mode_name(link_mode), scanned_count, current_peer_name);
}

static void cmd_list(void) {
    int n = scanned_count;
    for (int i = 0; i < n; i++) {
        ScannedDevice d;
        bool locked = scanned_mutex &&
                      xSemaphoreTake(scanned_mutex, pdMS_TO_TICKS(20)) == pdTRUE;
        d = scanned[i];
        if (locked) xSemaphoreGive(scanned_mutex);
        char umac[18]; mac_to_str(d.bda, umac, sizeof(umac));
        link_printf("DEV mac=%s rssi=%d name=%s\n", umac, d.rssi, d.name);
    }
    link_printf("OK ENDLIST n=%d\n", n);
}

static void btlink_handle_command(char *line) {
    while (*line == ' ' || *line == '\t') line++;
    if (!*line) return;
    char *arg = line;
    while (*arg && *arg != ' ' && *arg != '\t') arg++;
    if (*arg) { *arg++ = '\0'; while (*arg == ' ' || *arg == '\t') arg++; }
    char cmd[24];
    strncpy(cmd, line, sizeof(cmd) - 1); cmd[sizeof(cmd) - 1] = '\0';
    for (char *p = cmd; *p; p++) *p = toupper((unsigned char)*p);

    if (strcmp(cmd, "PING") == 0) {
        link_send("PONG\n");
    } else if (strcmp(cmd, "VERSION") == 0) {
        link_printf("OK VERSION proto=%d name=%s\n", PROTO_VERSION, BT_DEVICE_NAME);
    } else if (strcmp(cmd, "HELP") == 0) {
        link_send("OK HELP PING STATUS SCAN LIST CONNECT DISCONNECT RECONNECT STOP VERSION\n");
    } else if (strcmp(cmd, "STATUS") == 0) {
        cmd_status();
    } else if (strcmp(cmd, "LIST") == 0) {
        cmd_list();
    } else if (strcmp(cmd, "SCAN") == 0) {
        unsigned long secs = SCAN_TIMEOUT_MS_DEFAULT / 1000;
        if (*arg) {
            secs = strtoul(arg, nullptr, 10);
            if (secs < 5) secs = 5;
            if (secs > 120) secs = 120;
        }
        window_timeout_ms = secs * 1000UL;
        target_valid = false;
        scanned_clear();
        ensure_discovery_mode(MODE_SCAN);
        link_printf("OK SCANNING secs=%lu\n", secs);
    } else if (strcmp(cmd, "CONNECT") == 0) {
        esp_bd_addr_t mac;
        bool ok = false;
        // Short all-digit argument = index into the scanned list (0-based).
        bool all_digits = *arg != '\0';
        for (const char *p = arg; *p; p++) if (!isdigit((unsigned char)*p)) all_digits = false;
        if (all_digits && strlen(arg) <= 2) {
            int idx = atoi(arg);
            if (idx >= 0 && idx < scanned_count && scanned_mutex &&
                xSemaphoreTake(scanned_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
                memcpy(mac, scanned[idx].bda, ESP_BD_ADDR_LEN);
                xSemaphoreGive(scanned_mutex);
                ok = true;
            }
        } else {
            ok = parse_mac(arg, mac);
        }
        char umac[18];
        if (!ok) { link_send("ERR bad_arg\n"); return; }
        mac_to_str(mac, umac, sizeof(umac));
        if (bt_state == ESP_A2D_CONNECTION_STATE_CONNECTED &&
            memcmp(mac, current_peer, ESP_BD_ADDR_LEN) == 0) {
            link_printf("OK CONNECTED mac=%s\n", umac);
            return;
        }
        memcpy(target_peer, mac, ESP_BD_ADDR_LEN);
        target_valid = true;
        window_timeout_ms = TARGET_TIMEOUT_MS;
        ensure_discovery_mode(MODE_TARGET);
        link_printf("OK CONNECTING mac=%s\n", umac);
    } else if (strcmp(cmd, "DISCONNECT") == 0) {
        if (a2dp_source.is_discovery_active())
            a2dp_source.cancel_discovery();
        target_valid = false;
        user_disconnect_req = true;
        link_mode = MODE_IDLE;
        a2dp_source.set_auto_reconnect(false);
        a2dp_source.disconnect();
        link_send("OK DISCONNECTING\n");
    } else if (strcmp(cmd, "RECONNECT") == 0) {
        if (a2dp_source.is_discovery_active())
            a2dp_source.cancel_discovery();
        target_valid = false;
        user_disconnect_req = false;
        link_mode = MODE_AUTO;
        link_send(a2dp_source.reconnect() ? "OK RECONNECTING\n" : "ERR no_last_device\n");
    } else if (strcmp(cmd, "STOP") == 0) {
        if (link_mode == MODE_SCAN || link_mode == MODE_TARGET)
            stop_scan_window(true);   // sends EVT SCAN_END
        link_send("OK STOPPED\n");
    } else {
        link_send("ERR unknown_cmd\n");
    }
}

static void btlink_poll(void) {
    static char line[128];
    static uint8_t len = 0;
    while (BTLink.available() > 0) {
        int c = BTLink.read();
        if (c == '\n' || c == '\r') {
            if (len > 0) { line[len] = '\0'; len = 0; btlink_handle_command(line); }
        } else if (len < sizeof(line) - 1) {
            line[len++] = (char)c;
        }
    }
}

static void btlink_check_timeouts(void) {
    // Watchdog: if discovery silently died (e.g. a STOP's cancel landed just
    // before a CONNECT switched modes), restart it. 15 s is safely above the
    // library's ~10 s stack-up delay after start(), so a fresh restart in
    // progress is never mistaken for a dead discovery.
    if ((link_mode == MODE_SCAN || link_mode == MODE_TARGET) &&
        bt_state == ESP_A2D_CONNECTION_STATE_DISCONNECTED &&
        !a2dp_source.is_discovery_active() &&
        millis() - window_started_ms > 15000UL) {
        bt_restart_discovery(link_mode);
        return;
    }
    if (link_mode == MODE_SCAN) {
        if (millis() - window_started_ms >= window_timeout_ms)
            stop_scan_window(true);
    } else if (link_mode == MODE_TARGET) {
        bool failed = target_failed;
        bool timed_out = (millis() - window_started_ms >= window_timeout_ms);
        if (failed || timed_out) {
            char umac[18]; mac_to_str(target_peer, umac, sizeof(umac));
            stop_scan_window(false);
            link_printf("EVT %s mac=%s\n", failed ? "CONNECT_FAILED" : "CONNECT_TIMEOUT", umac);
        }
    }
}

// ── Setup ─────────────────────────────────────────────────────
void setup(void)
{
    Serial.begin(115200);
    BTLink.setRxBufferSize(512);
    BTLink.begin(LINK_BAUD, SERIAL_8N1, PIN_LINK_RX, PIN_LINK_TX);
    scanned_mutex = xSemaphoreCreateMutex();
    delay(1000);
    Serial.println("\n=== M5 Echo  I2S -> BT Speaker ===");
    Serial.printf("RX pins: BCK=%d  WS=%d  DATA=%d\n",
                  PIN_RX_BCK, PIN_RX_WS, PIN_RX_DATA);

    pinMode(PIN_BTN, INPUT_PULLUP);
    pinMode(PIN_STATUS_LED, OUTPUT);
    digitalWrite(PIN_STATUS_LED, LOW);
    led.begin();
    led.setBrightness(32);
    led_set(64, 0, 0);  // red while booting

    a2dp_buf = xStreamBufferCreate(A2DP_BUF_SIZE, 256);

    // I2S0 RX — slave mode (retro-go provides BCK & WS)
    i2s_config_t rx_cfg = {};
    rx_cfg.mode                 = (i2s_mode_t)(I2S_MODE_SLAVE | I2S_MODE_RX);
#ifdef FIXED_SAMPLE_RATE
    rx_cfg.sample_rate          = FIXED_SAMPLE_RATE;
#else
    rx_cfg.sample_rate          = 44100;
#endif
    rx_cfg.bits_per_sample      = I2S_BITS_PER_SAMPLE_16BIT;
    rx_cfg.channel_format       = I2S_CHANNEL_FMT_RIGHT_LEFT;
    rx_cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
    rx_cfg.intr_alloc_flags     = ESP_INTR_FLAG_LEVEL1;
    rx_cfg.dma_buf_count        = 8;
    rx_cfg.dma_buf_len          = 512;
    rx_cfg.use_apll             = false;
    rx_cfg.tx_desc_auto_clear   = false;
    rx_cfg.fixed_mclk           = 0;

    i2s_pin_config_t rx_pins = {};
    rx_pins.mck_io_num     = I2S_PIN_NO_CHANGE;
    rx_pins.bck_io_num     = PIN_RX_BCK;
    rx_pins.ws_io_num      = PIN_RX_WS;
    rx_pins.data_out_num   = I2S_PIN_NO_CHANGE;
    rx_pins.data_in_num    = PIN_RX_DATA;

    ESP_ERROR_CHECK(i2s_driver_install(I2S_NUM_0, &rx_cfg, 0, NULL));
    ESP_ERROR_CHECK(i2s_set_pin(I2S_NUM_0, &rx_pins));

    // Bluetooth A2DP Source
    a2dp_source.set_data_callback(a2dp_callback);
    a2dp_source.set_on_connection_state_changed(on_bt_state_changed);
    a2dp_source.set_ssid_callback(on_ssid);
    a2dp_source.set_auto_reconnect(true);
    a2dp_source.start(BT_DEVICE_NAME);
    link_printf("EVT READY proto=%d\n", PROTO_VERSION);

    Serial.println("[Ready] Waiting for retro-go I2S audio...\n");
}

// ── Main loop (core 1) ───────────────────────────────────────
void loop(void)
{
    // Read PCM from retro-go via I2S RX
    size_t  bytes_read = 0;
    int in_frames = 0, out_frames = 0;
    i2s_read(I2S_NUM_0, read_buf, sizeof(read_buf), &bytes_read, pdMS_TO_TICKS(10));

    if (bytes_read > 0) {
        in_frames = bytes_read / 4;
        input_frames_since_print += in_frames;

#ifndef FIXED_SAMPLE_RATE
        // Live input-rate measurement (1 s window), low-pass filtered to stop
        // per-second quantization jitter from pitching the audio. retro-go
        // switches format (48k / 44.1k / lower), so we adapt to what's present.
        static uint32_t rate_win_start = 0;
        static uint32_t rate_win_frames = 0;
        if (rate_win_start == 0) rate_win_start = millis();
        rate_win_frames += in_frames;
        audio_detected = true;
        if (millis() - rate_win_start >= 1000) {
            uint32_t hz = rate_win_frames * 1000UL / (millis() - rate_win_start);
            if (hz >= 8000 && hz <= 96000) {
                bool big_jump =
                    (input_hz > hz ? input_hz - hz : hz - input_hz) > 2000;
                if (big_jump) {
                    // Format switch: snap instantly and reset the resampler
                    // phase. Keep the buffer level (flushing would starve the
                    // sink, since input and sink run at the same rate once the
                    // new format is active -> empty buffer never rebuilds).
                    input_hz = hz;
                    src_pos = 0.0f;
                } else {
                    input_hz = (uint32_t)(0.5f * input_hz + 0.5f * hz);
                }
            }
            rate_win_frames = 0;
            measured_rate = hz;
            rate_win_start = millis();
        }
#else
        audio_detected = true;
#endif

        // Step: input frames per output frame, to reach the nominal sink rate,
        // trimmed by the buffer-level servo (servo_scale) so the buffer stays
        // near target without clicky drop/duplicate bursts.
        resample_step = (float)input_hz / SINK_TARGET_HZ * servo_scale;

        // Phase-continuous linear-interpolation resampler. src_pos is a global
        // fractional input position carried across blocks for continuity.
        const int max_out = 2047;
        int out_frames = 0;
        while (out_frames < max_out) {
            int idx = (int)src_pos;
            if (idx >= in_frames - 1) break;
            float frac = src_pos - idx;
            resampled[out_frames*2]   = (int16_t)(read_buf[idx*2]   * (1.0f - frac) +
                                                  read_buf[(idx+1)*2] * frac);
            resampled[out_frames*2+1] = (int16_t)(read_buf[idx*2+1] * (1.0f - frac) +
                                                  read_buf[(idx+1)*2+1] * frac);
            out_frames++;
            src_pos += resample_step;
        }
        src_pos -= in_frames;                // carry remainder into next input block

        if (out_frames > 0) {
            // Small timeout instead of 0: if the buffer is momentarily full we
            // wait for the sink to drain a little rather than throwing away an
            // entire block (which caused ~46ms audio gaps).
            xStreamBufferSend(a2dp_buf, resampled, out_frames * 4, pdMS_TO_TICKS(20));
        }
    }

    // Rate servo — replaces the old drop/duplicate burst guard. It nudges the
    // resampler ratio very slightly to keep the buffer near target. Correcting
    // 128-frame bursts repeatedly produces clicks; a slow (<0.1%) change in the
    // interpolation ratio is inaudible.
    static float servo_integr = 0.0f;
    static bool  servo_inited = false;
    static uint32_t last_servo = 0;
    if (millis() - last_servo >= 200) {
        int fill = (int)xStreamBufferBytesAvailable(a2dp_buf);
        int target = (int)(A2DP_BUF_SIZE * 70 / 100);          // 70% cushion
        float error = (float)(fill - target) / (float)A2DP_BUF_SIZE; // -1..+1
        if (!servo_inited) {
            servo_integr = 0.0f;
            servo_inited = true;
        }
        servo_integr += 0.00004f * error;                      // slow integral
        if (servo_integr >  0.02f) servo_integr =  0.02f;
        if (servo_integr < -0.02f) servo_integr = -0.02f;
        float factor = 1.0f + servo_integr + 0.0008f * error;  // small proportional
        if (factor > 1.05f) factor = 1.05f;
        if (factor < 0.95f) factor = 0.95f;
        servo_scale = factor;
        last_servo = millis();
    }

    // P4 command link (UART2): non-blocking line input + scan/target timeouts.
    btlink_poll();
    btlink_check_timeouts();

    // Button → reconnect BT: force a fresh discovery (instead of always
    // reconnecting to the last-paired device). auto-reconnect must be off
    // during the scan so start() performs an inquiry instead of connecting
    // straight to the stored address. Re-enable it once a sink is found.
    if (digitalRead(PIN_BTN) == LOW) {
        delay(50);
        if (digitalRead(PIN_BTN) == LOW) {
            Serial.println("[BTN] Reconnecting BT (fresh discovery)...");
            // Mark this as a user-initiated switch so the DISCONNECTED callback
            // doesn't immediately auto-reconnect to the device we are leaving.
            // Cleared below once the new discovery connection is established.
            user_disconnect_req = true;
            link_mode = MODE_AUTO;    // button = autonomous first-found pairing
            target_valid = false;
            target_failed = false;
            // Do a clean full restart of the A2DP source. A bare
            // disconnect()+start() can leave the library's internal state
            // machine stuck in DISCOVERING when the old sink completes its
            // connection mid-scan, so the CONNECTED event gets dropped and
            // the media stream never starts (sinkHz stays 0). end(false)
            // tears down and resets A2DP/state without turning off the
            // Bluetooth controller, and clears last_connection so start()
            // does a true inquiry instead of bouncing back to a saved device.
            a2dp_source.set_auto_reconnect(false);
            a2dp_source.end(false);
            delay(500);
            a2dp_source.start(BT_DEVICE_NAME);
            // NOTE: user_disconnect_req stays true through discovery and is only
            // cleared once a new sink reports CONNECTED (in on_bt_state_changed),
            // so any stale DISCONNECTED events from the teardown won't trigger an
            // unwanted reconnect() to the device we just left.
            while (digitalRead(PIN_BTN) == LOW) delay(10);
        }
    }

    // Periodic status + LED refresh (moved out of the hot loop so the
    // NeoPixel/RMT update doesn't interfere with the audio pipeline)
    static uint32_t last_print = 0;
    static uint32_t last_sink  = 0;
    if (millis() - last_print > 1000) {
        led_update();
        uint32_t dt = millis() - last_print;
        uint32_t sinkHz = (sink_frames_consumed - last_sink) * 1000UL / dt;
        uint32_t inHz   = input_frames_since_print * 1000UL / dt;
        Serial.printf("inHz=%u sinkHz=%u | buf: %d/%d | sv=%d.%04d | BT: %s\n",
                      inHz, sinkHz,
                      (int)xStreamBufferBytesAvailable(a2dp_buf),
                      (int)A2DP_BUF_SIZE,
                      (int)servo_scale,
                      (int)(servo_scale * 10000) % 10000,
                      bt_state == ESP_A2D_CONNECTION_STATE_CONNECTED ? "Connected" : "waiting");
        input_frames_since_print = 0;
        last_sink  = sink_frames_consumed;
        last_print = millis();
    }

    delay(1);
    status_led_update();
}
