/*
 * ESP8266 BRIDGE – CẦU NỐI TCP ↔ UART CHO ROBOT MECANUM
 *
 * Chức năng:
 * - Kết nối WiFi STA (SSID/mật khẩu trong secrets.h, xem secrets.example.h)
 * - Lắng nghe TCP port 8080
 * - Chuyển byte TCP → UART0 (TX/RX với STM32)
 * - Chuyển byte UART0 → TCP (telemetry)
 * - Không xử lý logic, chỉ bridge trong suốt
 *
 * Kết nối:
 * - GPIO13 (RX) ← PA2 (TX của STM32)
 * - GPIO15 (TX) → PA3 (RX của STM32)
 *
 * QUAN TRỌNG: ESP8266 chỉ có MỘT UART phần cứng đầy đủ (UART0).
 * UART1 (Serial1) chỉ truyền được và không có RX, nên bridge dùng UART0
 * qua Serial.swap() → RX=GPIO13, TX=GPIO15. USB (GPIO1/GPIO3) bị ngắt
 * khỏi UART0 sau swap; log debug đi ra UART1 TX GPIO2 và cũng gửi qua TCP.
 */

#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <ESP8266mDNS.h>
#include <WiFiUdp.h>
#include <stdarg.h>
#include <stdio.h>

#include "secrets.h"

/* ============================================================
 * CẤU HÌNH
 * ============================================================ */
#define TCP_PORT        8080
#define LINK_BAUD       115200
#define DISCOVERY_PORT  8266
#define DEBUG_BAUD      115200

#ifdef DEBUG_USB
#define DEBUG_SERIAL Serial
#else
#define DEBUG_SERIAL Serial1
#endif

#define WIFI_CONNECT_TIMEOUT_MS   15000u
#define WIFI_RETRY_INTERVAL_MS    5000u
#define WIFI_STATUS_LOG_INTERVAL_MS 2000u

#define WIFI_STATE_WAIT_RETRY 0u
#define WIFI_STATE_CONNECTING 1u
#define WIFI_STATE_CONNECTED  2u

/* UART0 sau swap: GPIO13 (RX), GPIO15 (TX) – kết nối STM32 */
#define STM32_RX_PIN    13   /* ESP RX ← STM32 TX (PA2) */
#define STM32_TX_PIN    15   /* ESP TX → STM32 RX (PA3) */

/* Hàng đợi TCP chung cho telemetry và log debug */
#define TCP_TX_QUEUE_LINES 8u
#define TCP_TX_FRAME_MAX   256u

/* ============================================================
 * BIẾN TOÀN CỤC
 * ============================================================ */
WiFiServer server(TCP_PORT);
WiFiClient client;
WiFiUDP udp;

/* Theo dõi hoạt động của client TCP: nếu client BỊ TREO (không nhận/gửi byte
 * nào trong CLIENT_IDLE_TIMEOUT_MS) thì gỡ client xuống và phục vụ client
 * mới. Không dùng client.connected() đơn thuần vì TCP có thể treo không FIN
 * khiến ESP không bao giờ nhận client mới (GUI đứng im nhưng connected). */
#define CLIENT_IDLE_TIMEOUT_MS 10000u
#define STATS_LOG_INTERVAL_MS 30000u
static uint32_t last_activity_ms;
static uint32_t g_write_short;
static uint32_t g_write_zero;
static uint32_t g_pending_drops;
static uint32_t g_uart_line_overflows;
static uint32_t g_idle_drops;
static volatile uint32_t g_wifi_disconnects;
static uint32_t g_frames_uart_accepted;
static uint32_t g_frames_tcp_complete;
static uint32_t g_last_stats_ms;

/* Bộ đệm lọc dòng UART -> TCP: chuyển tiếp dòng bắt đầu bằng 'T', 'V' hoặc 'F' */
static char uart_line[256];
static size_t uart_line_len;
static uint8_t uart_line_overflow;

static char tcp_tx_queue[TCP_TX_QUEUE_LINES][TCP_TX_FRAME_MAX + 1u];
static uint8_t tcp_tx_head;
static uint8_t tcp_tx_count;
static size_t tcp_tx_len;
static size_t tcp_tx_off;

static volatile int g_last_disconnect_reason;
static uint32_t g_wifi_attempt_ms;
static uint32_t g_wifi_last_status_ms;
static uint32_t g_wifi_retry_ms;
static uint8_t g_wifi_state = WIFI_STATE_WAIT_RETRY;
static uint8_t g_wifi_reason_logged;
static uint8_t g_services_started;

static const char *wifi_status_name(wl_status_t status)
{
    switch (status) {
        case WL_IDLE_STATUS:     return "IDLE";
        case WL_NO_SSID_AVAIL:   return "NO_SSID_AVAIL";
        case WL_SCAN_COMPLETED:  return "SCAN_COMPLETED";
        case WL_CONNECTED:       return "CONNECTED";
        case WL_CONNECT_FAILED:  return "CONNECT_FAILED";
        case WL_CONNECTION_LOST: return "CONNECTION_LOST";
        case WL_WRONG_PASSWORD:  return "WRONG_PASSWORD";
        case WL_DISCONNECTED:    return "DISCONNECTED";
        default:                 return "UNKNOWN";
    }
}

static const char *wifi_reason_name(WiFiDisconnectReason reason)
{
    switch (reason) {
        case WIFI_DISCONNECT_REASON_UNSPECIFIED:            return "UNSPECIFIED";
        case WIFI_DISCONNECT_REASON_AUTH_EXPIRE:            return "AUTH_EXPIRE";
        case WIFI_DISCONNECT_REASON_AUTH_LEAVE:             return "AUTH_LEAVE";
        case WIFI_DISCONNECT_REASON_ASSOC_EXPIRE:           return "ASSOC_EXPIRE";
        case WIFI_DISCONNECT_REASON_ASSOC_TOOMANY:          return "ASSOC_TOOMANY";
        case WIFI_DISCONNECT_REASON_NOT_AUTHED:             return "NOT_AUTHED";
        case WIFI_DISCONNECT_REASON_NOT_ASSOCED:            return "NOT_ASSOCED";
        case WIFI_DISCONNECT_REASON_ASSOC_LEAVE:            return "ASSOC_LEAVE";
        case WIFI_DISCONNECT_REASON_ASSOC_NOT_AUTHED:       return "ASSOC_NOT_AUTHED";
        case WIFI_DISCONNECT_REASON_BEACON_TIMEOUT:         return "BEACON_TIMEOUT";
        case WIFI_DISCONNECT_REASON_NO_AP_FOUND:            return "NO_AP_FOUND";
        case WIFI_DISCONNECT_REASON_AUTH_FAIL:              return "AUTH_FAIL";
        case WIFI_DISCONNECT_REASON_ASSOC_FAIL:             return "ASSOC_FAIL";
        case WIFI_DISCONNECT_REASON_HANDSHAKE_TIMEOUT:      return "HANDSHAKE_TIMEOUT";
        default:                                            return "UNKNOWN";
    }
}

static void on_sta_disconnected(const WiFiEventStationModeDisconnected &event)
{
    g_last_disconnect_reason = (int)event.reason;
    g_wifi_disconnects++;
}

/* ============================================================
 * TCP WRITE: một writer duy nhất cho telemetry và log debug
 * ============================================================ */
static void logf(const char *fmt, ...);

static void tcp_clear_pending(void)
{
    tcp_tx_len = 0u;
    tcp_tx_off = 0u;
}

static void tcp_drop_client(void)
{
    if (client) {
        client.stop();
    }
    client = WiFiClient();
    tcp_tx_head = 0u;
    tcp_tx_count = 0u;
    tcp_clear_pending();
}

static void tcp_enqueue(const char *line, size_t len, bool count_frame)
{
    uint8_t slot;

    if (len == 0u || len > TCP_TX_FRAME_MAX) {
        g_pending_drops++;
        return;
    }
    if (tcp_tx_count >= TCP_TX_QUEUE_LINES) {
        g_pending_drops++;
        return;
    }
    slot = (uint8_t)((tcp_tx_head + tcp_tx_count) % TCP_TX_QUEUE_LINES);
    memcpy(tcp_tx_queue[slot], line, len);
    tcp_tx_queue[slot][len] = '\0';
    tcp_tx_count++;
    if (count_frame) {
        g_frames_uart_accepted++;
    }
}

static void tcp_queue_frame(const char *line, size_t len, bool count_frame)
{
    tcp_enqueue(line, len, count_frame);
}

static void tcp_queue_log(const char *line)
{
    char framed[TCP_TX_FRAME_MAX + 1u];
    int length = snprintf(framed, sizeof(framed), "%s\n", line);

    if (length <= 0 || (size_t)length >= sizeof(framed)) {
        g_pending_drops++;
        return;
    }
    tcp_enqueue(framed, (size_t)length, false);
}

static void tcp_flush_pending(void)
{
    while (client && client.connected() && tcp_tx_count > 0u) {
        const char *frame = tcp_tx_queue[tcp_tx_head];
        size_t remaining;
        size_t written;

        if (tcp_tx_len == 0u) {
            tcp_tx_len = strlen(frame);
            tcp_tx_off = 0u;
        }
        if (tcp_tx_off >= tcp_tx_len) {
            tcp_tx_head = (uint8_t)((tcp_tx_head + 1u) % TCP_TX_QUEUE_LINES);
            tcp_tx_count--;
            g_frames_tcp_complete++;
            tcp_clear_pending();
            continue;
        }

        remaining = tcp_tx_len - tcp_tx_off;
        written = client.write((const uint8_t *)frame + tcp_tx_off, remaining);
        if (written == 0u) {
            g_write_zero++;
            tcp_drop_client();
            logf("[TCP] Pending write to host failed, disconnect");
            return;
        }
        if (written < remaining) {
            g_write_short++;
        }
        tcp_tx_off += written;
        last_activity_ms = millis();
    }
}

static void logf(const char *fmt, ...)
{
    char line[96];
    va_list args;

    va_start(args, fmt);
    vsnprintf(line, sizeof(line), fmt, args);
    va_end(args);

    DEBUG_SERIAL.println(line);
    tcp_queue_log(line);
}

static void log_link_stats(const char *label)
{
    DEBUG_SERIAL.print("[STAT] ");
    DEBUG_SERIAL.print(label);
    DEBUG_SERIAL.print(" A write_short=");
    DEBUG_SERIAL.print(g_write_short);
    DEBUG_SERIAL.print(" write_zero=");
    DEBUG_SERIAL.println(g_write_zero);

    DEBUG_SERIAL.print("[STAT] ");
    DEBUG_SERIAL.print(label);
    DEBUG_SERIAL.print(" B pending_drops=");
    DEBUG_SERIAL.print(g_pending_drops);
    DEBUG_SERIAL.print(" uart_line_overflows=");
    DEBUG_SERIAL.println(g_uart_line_overflows);

    DEBUG_SERIAL.print("[STAT] ");
    DEBUG_SERIAL.print(label);
    DEBUG_SERIAL.print(" C idle_drops=");
    DEBUG_SERIAL.print(g_idle_drops);
    DEBUG_SERIAL.print(" wifi_disconnects=");
    DEBUG_SERIAL.println(g_wifi_disconnects);

    DEBUG_SERIAL.print("[STAT] ");
    DEBUG_SERIAL.print(label);
    DEBUG_SERIAL.print(" D frames_uart_accepted=");
    DEBUG_SERIAL.print(g_frames_uart_accepted);
    DEBUG_SERIAL.print(" frames_tcp_complete=");
    DEBUG_SERIAL.println(g_frames_tcp_complete);

    DEBUG_SERIAL.print("[STAT] ");
    DEBUG_SERIAL.print(label);
    DEBUG_SERIAL.print(" E pending_off=");
    DEBUG_SERIAL.print(tcp_tx_off);
    DEBUG_SERIAL.print(" pending_len=");
    DEBUG_SERIAL.println(tcp_tx_len);
}

static void start_services(void)
{
    if (g_services_started) {
        return;
    }
    server.begin();
    server.setNoDelay(true);
    udp.begin(DISCOVERY_PORT);
    if (MDNS.begin("robot")) {
        MDNS.addService("robot", "tcp", TCP_PORT);
    }
    g_services_started = 1u;
    logf("[TCP] Server started port %d", TCP_PORT);
    logf("[UDP] Discovery started port %d", DISCOVERY_PORT);
    logf("[READY] Robot communication ready");
}

#ifdef DEBUG_USB
static const char *wifi_enc_name(uint8_t enc)
{
    switch (enc) {
        case ENC_TYPE_NONE: return "NONE";
        case ENC_TYPE_WEP:  return "WEP";
        case ENC_TYPE_TKIP: return "TKIP";
        case ENC_TYPE_CCMP: return "CCMP";
        case ENC_TYPE_AUTO: return "AUTO";
        default:            return "UNKNOWN";
    }
}

static void log_scan_hex(const char *label, uint8_t index, uint8_t start,
                         uint8_t end, const uint8_t *bytes)
{
    char hex[49];
    uint8_t count = (uint8_t)(end - start);

    for (uint8_t j = 0u; j < count; ++j) {
        snprintf(hex + j * 3u, sizeof(hex) - j * 3u, "%02X ", bytes[start + j]);
    }
    if (count > 0u) {
        hex[count * 3u - 1u] = '\0';
    } else {
        hex[0] = '\0';
    }
    logf("[SCAN] %s %02d hex[%02d..%02d]=%s", label, index, start,
         count > 0u ? (uint8_t)(end - 1u) : start, hex);
}

static void wifi_scan_debug(void)
{
    int8_t found = WiFi.scanNetworks(false, true);
    size_t target_len = strlen(WIFI_SSID);
    bool target_valid = target_len > 0u && target_len <= 32u;

    logf("[SCAN] start count=%d target_len=%d valid=%s",
         (int)found, (int)target_len, target_valid ? "YES" : "NO");
    if (found < 0) {
        logf("[SCAN] failed code=%d", (int)found);
        return;
    }

    for (int8_t i = 0; i < found; ++i) {
        const bss_info *info = WiFi.getScanInfoByIndex((uint8_t)i);
        uint8_t ssid_len;
        uint8_t enc;
        char ssid_text[33];
        bool match;

        if (info == nullptr) {
            continue;
        }
        ssid_len = info->ssid_len;
        if (ssid_len > 32u) {
            ssid_len = 32u;
        }
        memcpy(ssid_text, info->ssid, ssid_len);
        ssid_text[ssid_len] = '\0';
        match = target_valid && ((size_t)ssid_len == target_len) &&
                (memcmp(info->ssid, WIFI_SSID, target_len) == 0);
        enc = WiFi.encryptionType((uint8_t)i);

        logf("[SCAN] %02d ssid='%s' len=%d", (int)i, ssid_text, (int)ssid_len);
        logf("[SCAN] %02d rssi=%d ch=%d enc=%s(%d) hidden=%s match=%s",
             (int)i, (int)info->rssi, (int)info->channel,
             wifi_enc_name(enc), (int)enc,
             info->is_hidden ? "YES" : "NO", match ? "YES" : "NO");
        if (ssid_len == 0u) {
            logf("[SCAN] %02d hex=-", (int)i);
        } else {
            for (uint8_t start = 0u; start < ssid_len; start += 16u) {
                uint8_t end = (uint8_t)(start + 16u);
                if (end > ssid_len) {
                    end = ssid_len;
                }
                log_scan_hex("ap", (uint8_t)i, start, end, info->ssid);
            }
        }
    }
    logf("[SCAN] done");
    WiFi.scanDelete();
}
#endif

static void begin_wifi_connect(uint32_t now)
{
#ifdef DEBUG_USB
    wifi_scan_debug();
#endif
    g_wifi_state = WIFI_STATE_CONNECTING;
    g_wifi_attempt_ms = now;
    g_wifi_last_status_ms = 0u;
    g_last_disconnect_reason = 0;
    g_wifi_reason_logged = 0u;
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    logf("[WIFI] Bắt đầu kết nối.");
}

static void handle_wifi(uint32_t now)
{
    wl_status_t status = WiFi.status();
    int reason = g_last_disconnect_reason;

    if (reason != 0 && g_wifi_reason_logged == 0u) {
        logf("[WIFI] Disconnect reason. %s (%d)",
             wifi_reason_name((WiFiDisconnectReason)reason), reason);
        g_wifi_reason_logged = 1u;
    }

    if (status == WL_CONNECTED) {
        if (g_wifi_state != WIFI_STATE_CONNECTED) {
            g_last_disconnect_reason = 0;
            g_wifi_state = WIFI_STATE_CONNECTED;
            logf("[WIFI] Connected.");
            logf("[WIFI] Local IP. %s", WiFi.localIP().toString().c_str());
            start_services();
        }
        return;
    }

    if (g_wifi_state == WIFI_STATE_CONNECTED) {
        g_last_disconnect_reason = 0;
        g_wifi_state = WIFI_STATE_WAIT_RETRY;
        g_wifi_retry_ms = now;
        tcp_drop_client();
        logf("[WIFI] Failed. status=%s", wifi_status_name(status));
        return;
    }

    if (g_wifi_state == WIFI_STATE_CONNECTING) {
        if ((uint32_t)(now - g_wifi_last_status_ms) >= WIFI_STATUS_LOG_INTERVAL_MS) {
            g_wifi_last_status_ms = now;
            logf("[WIFI] Đang kết nối. status=%s", wifi_status_name(status));
        }
        if ((uint32_t)(now - g_wifi_attempt_ms) >= WIFI_CONNECT_TIMEOUT_MS) {
            logf("[WIFI] Failed. timeout status=%s reason=%s (%d)",
                 wifi_status_name(status),
                 wifi_reason_name((WiFiDisconnectReason)reason), reason);
            g_last_disconnect_reason = 0;
            g_wifi_state = WIFI_STATE_WAIT_RETRY;
            g_wifi_retry_ms = now;
        }
        return;
    }

    if (g_wifi_state == WIFI_STATE_WAIT_RETRY &&
        (uint32_t)(now - g_wifi_retry_ms) >= WIFI_RETRY_INTERVAL_MS) {
        begin_wifi_connect(now);
    }
}

/* ============================================================
 * SETUP
 * ============================================================ */
void setup() {
#ifdef DEBUG_USB
    Serial.begin(DEBUG_BAUD, SERIAL_8N1, SERIAL_FULL);
#else
    Serial1.begin(DEBUG_BAUD, SERIAL_8N1, SERIAL_TX_ONLY);
#endif
    logf("[BOOT] Firmware bắt đầu.");

#ifndef DEBUG_USB
    Serial.begin(LINK_BAUD, SERIAL_8N1, SERIAL_FULL);
    Serial.swap();
    while (Serial.available()) {
        (void)Serial.read();
    }
#endif

    logf("========================================");
    logf("  ESP8266 BRIDGE – ROBOT MECANUM");
    logf("========================================");
#ifdef DEBUG_USB
    logf("[UART] Debug USB UART0 @ %d (TX=GPIO1, RX=GPIO3)", DEBUG_BAUD);
#else
    logf("[UART] UART0 @ %d (RX=GPIO%d, TX=GPIO%d)", LINK_BAUD, STM32_RX_PIN, STM32_TX_PIN);
    logf("[UART] Debug UART1 TX GPIO2 @ %d", DEBUG_BAUD);
#endif

    WiFi.mode(WIFI_STA);
    WiFi.setSleepMode(WIFI_NONE_SLEEP);
    WiFi.setAutoReconnect(false);
    WiFi.onStationModeDisconnected(on_sta_disconnected);
    begin_wifi_connect(millis());
}

/* ============================================================
 * LOOP
 * ============================================================ */
/* Trả lời gói dò tìm "ROBOT?" của host: "ROBOT!<ip>:<port>\n" */
static void handle_discovery(void)
{
    int size = udp.parsePacket();
    if (size <= 0) {
        return;
    }
    char request[16];
    int length = udp.read(request, sizeof(request) - 1);
    if (length <= 0) {
        return;
    }
    request[length] = '\0';
    if (strncmp(request, "ROBOT?", 6) == 0) {
        udp.beginPacket(udp.remoteIP(), udp.remotePort());
        udp.printf("ROBOT!%s:%d\n", WiFi.localIP().toString().c_str(), TCP_PORT);
        udp.endPacket();
    }
}

void loop() {
    uint32_t now = millis();

    handle_wifi(now);
    handle_discovery();
    MDNS.update();

    /* --- Chấp nhận client mới --- */
    if (!client || !client.connected()) {
        tcp_clear_pending();
        WiFiClient newClient = server.available();
        if (newClient) {
            client = newClient;
            client.setNoDelay(true);
            client.setTimeout(10);
            last_activity_ms = now;
            g_last_stats_ms = now;
            logf("[TCP] Client connected: %s", client.remoteIP().toString().c_str());
            log_link_stats("connect");
        }
    }

    /* --- Gỡ client treo (không byte nào 2 chiều trong 10 s) --- */
    if (client && client.connected()) {
        if ((uint32_t)(now - last_activity_ms) > CLIENT_IDLE_TIMEOUT_MS) {
            g_idle_drops++;
            logf("[TCP] Client idle > %lus, dropped", CLIENT_IDLE_TIMEOUT_MS / 1000u);
            log_link_stats("idle");
            tcp_drop_client();
        }
    }

    if (client && client.connected() &&
        (uint32_t)(now - g_last_stats_ms) >= STATS_LOG_INTERVAL_MS) {
        g_last_stats_ms = now;
        log_link_stats("periodic");
    }

    tcp_flush_pending();

#ifndef DEBUG_USB
    /* --- TCP → UART0 (lệnh từ host) --- */
    if (client && client.connected()) {
        uint8_t buf[128];
        size_t n = 0;
        while (client.available()) {
            if (n == sizeof(buf)) {
                Serial.write(buf, n);
                n = 0;
            }
            buf[n++] = (uint8_t)client.read();
        }
        if (n > 0u) {
            Serial.write(buf, n);
            /* Ghi nhận activity để client sống còn không bị gỡ nhầm */
            last_activity_ms = millis();
        }
    }

    /* --- UART0 → TCP (telemetry từ STM32), lọc bỏ ký tự rác --- */
    {
        while (Serial.available()) {
            char c = (char)Serial.read();
            if (c == '\r') {
                continue;
            }
            if (uart_line_overflow) {
                if (c == '\n') {
                    uart_line_len = 0u;
                    uart_line_overflow = 0u;
                }
                continue;
            }
            if (uart_line_len < sizeof(uart_line) - 1u) {
                uart_line[uart_line_len++] = c;
            } else {
                if (uart_line_overflow == 0u) {
                    g_uart_line_overflows++;
                }
                uart_line_overflow = 1u;
                continue;
            }
            if (c == '\n') {
                uint8_t forward = 0u;
                if (uart_line_len > 0u &&
                    (uart_line[0] == 'T' || uart_line[0] == 'V' ||
                     uart_line[0] == 'F' ||
                     (uart_line_len >= 4u && memcmp(uart_line, "PONG", 4) == 0))) {
                    forward = 1u;
                }
                if (forward) {
                    tcp_queue_frame(uart_line, uart_line_len, true);
                }
                uart_line_len = 0u;
                uart_line_overflow = 0u;
            }
        }
    }
#endif
}
