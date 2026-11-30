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

#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#ifdef TCP_LOGIC_TEST
#define TCP_TX_QUEUE_LINES 8u
#define TCP_TX_FRAME_MAX 256u
#define TCP_WRITE_ZERO_RETRY_MAX 3u
#else
#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <ESP8266mDNS.h>
#include <WiFiUdp.h>

#include "secrets.h"
#endif

#ifndef TCP_TX_QUEUE_LINES
#define TCP_TX_QUEUE_LINES 8u
#endif
#ifndef TCP_TX_FRAME_MAX
#define TCP_TX_FRAME_MAX   256u
#endif
#ifndef TCP_WRITE_ZERO_RETRY_MAX
#define TCP_WRITE_ZERO_RETRY_MAX 3u
#endif

#define TCP_DROP_NONE              0u
#define TCP_DROP_PEER_DISCONNECT   1u
#define TCP_DROP_WRITE_STALLED     2u
#define TCP_DROP_QUEUE_OVERFLOW    3u
#define TCP_DROP_FRAME_TOO_LARGE   4u

typedef struct {
    char queue[TCP_TX_QUEUE_LINES][TCP_TX_FRAME_MAX + 1u];
    uint8_t is_data[TCP_TX_QUEUE_LINES];
    uint8_t head;
    uint8_t count;
    size_t tx_len;
    size_t tx_off;
    uint8_t write_zero_retries;
} TcpTxQueue;

typedef struct {
    uint32_t write_zero;
    uint32_t write_partial;
    uint32_t write_retry;
    uint32_t peer_disconnect;
    uint32_t drop_stalled;
    uint32_t write_zero_sndbuf_zero;
    uint32_t pending_drops;
    uint32_t frames_accepted;
    uint32_t frames_complete;
    uint8_t drop_reason;
} TcpSessionStats;

typedef enum {
    TCP_WRITE_ZERO_RETRY = 0,
    TCP_WRITE_ZERO_DROP_PEER = 1,
    TCP_WRITE_ZERO_DROP_STALLED = 2
} TcpWriteZeroAction;

static void tcp_queue_reset(TcpTxQueue *q)
{
    memset(q->is_data, 0, sizeof(q->is_data));
    q->head = 0u;
    q->count = 0u;
    q->tx_len = 0u;
    q->tx_off = 0u;
    q->write_zero_retries = 0u;
}

static void tcp_queue_clear_pending(TcpTxQueue *q)
{
    q->tx_len = 0u;
    q->tx_off = 0u;
}

static void tcp_session_reset(TcpSessionStats *stats)
{
    memset(stats, 0, sizeof(*stats));
}

static void tcp_queue_prepare_session(TcpTxQueue *q, TcpSessionStats *stats,
                                      size_t *cmd_len, uint8_t *authenticated)
{
    tcp_queue_clear_pending(q);
    q->write_zero_retries = 0u;
    tcp_session_reset(stats);
    *cmd_len = 0u;
    *authenticated = 0u;
}

static int tcp_queue_enqueue(TcpTxQueue *q, TcpSessionStats *stats,
                             const char *line, size_t len, int count_frame)
{
    uint8_t slot;

    if (len == 0u || len > TCP_TX_FRAME_MAX) {
        stats->pending_drops++;
        stats->drop_reason = TCP_DROP_FRAME_TOO_LARGE;
        return 0;
    }
    if (q->count >= TCP_TX_QUEUE_LINES) {
        stats->pending_drops++;
        stats->drop_reason = TCP_DROP_QUEUE_OVERFLOW;
        return 0;
    }
    slot = (uint8_t)((q->head + q->count) % TCP_TX_QUEUE_LINES);
    memcpy(q->queue[slot], line, len);
    q->queue[slot][len] = '\0';
    q->is_data[slot] = count_frame ? 1u : 0u;
    q->count++;
    if (count_frame) {
        stats->frames_accepted++;
    }
    return 1;
}

static int tcp_queue_framed_line(TcpTxQueue *q, TcpSessionStats *stats,
                                 const char *line, int count_frame)
{
    char framed[TCP_TX_FRAME_MAX + 1u];
    int framed_len = snprintf(framed, sizeof(framed), "%s\n", line);

    if (framed_len <= 0 || (size_t)framed_len >= sizeof(framed)) {
        stats->pending_drops++;
        stats->drop_reason = TCP_DROP_FRAME_TOO_LARGE;
        return 0;
    }
    return tcp_queue_enqueue(q, stats, framed, (size_t)framed_len, count_frame);
}

static void tcp_queue_complete_frame(TcpTxQueue *q, TcpSessionStats *stats)
{
    q->head = (uint8_t)((q->head + 1u) % TCP_TX_QUEUE_LINES);
    if (q->count > 0u) {
        q->count--;
    }
    stats->frames_complete++;
    tcp_queue_clear_pending(q);
    q->write_zero_retries = 0u;
}

static void tcp_queue_drop_data_frames(TcpTxQueue *q)
{
    uint8_t read_index;
    uint8_t write_index = 0u;

    for (read_index = 0u; read_index < q->count; read_index++) {
        uint8_t src = (uint8_t)((q->head + read_index) % TCP_TX_QUEUE_LINES);
        if (q->is_data[src] != 0u) {
            q->is_data[src] = 0u;
            continue;
        }
        if (write_index != read_index) {
            uint8_t dst = (uint8_t)((q->head + write_index) % TCP_TX_QUEUE_LINES);
            memcpy(q->queue[dst], q->queue[src], strlen(q->queue[src]) + 1u);
            q->is_data[dst] = q->is_data[src];
        }
        write_index++;
    }
    q->count = write_index;
    tcp_queue_clear_pending(q);
    q->write_zero_retries = 0u;
}

static void tcp_queue_advance_write(TcpTxQueue *q, size_t written, size_t remaining,
                                     TcpSessionStats *stats)
{
    if (written < remaining) {
        stats->write_partial++;
    }
    q->tx_off += written;
    q->write_zero_retries = 0u;
}

static TcpWriteZeroAction tcp_classify_write_zero(TcpTxQueue *q, TcpSessionStats *stats,
                                                  int socket_alive)
{
    stats->write_zero++;
    if (!socket_alive) {
        stats->peer_disconnect++;
        stats->drop_reason = TCP_DROP_PEER_DISCONNECT;
        return TCP_WRITE_ZERO_DROP_PEER;
    }
    q->write_zero_retries++;
    stats->write_retry++;
    if (q->write_zero_retries > TCP_WRITE_ZERO_RETRY_MAX) {
        stats->drop_stalled++;
        stats->drop_reason = TCP_DROP_WRITE_STALLED;
        return TCP_WRITE_ZERO_DROP_STALLED;
    }
    return TCP_WRITE_ZERO_RETRY;
}

#ifndef TCP_LOGIC_TEST
/* ============================================================
 * CẤU HÌNH
 * ============================================================ */
#define TCP_PORT        8080
#define LINK_BAUD       230400
#define DISCOVERY_PORT  8266
#define DEBUG_BAUD      115200
#define TCP_CMD_LINE_MAX 128u

#ifndef ROBOT_CONTROL_TOKEN
#define ROBOT_CONTROL_TOKEN ""
#endif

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
static uint32_t g_auth_rejects;
static uint32_t g_cmd_rejects;
static uint32_t g_last_stats_ms;

/* AUTH handshake và whitelist lệnh TCP -> UART */
static char tcp_cmd_line[TCP_CMD_LINE_MAX];
static size_t tcp_cmd_len;
static uint8_t tcp_authenticated;

/* Bộ đệm lọc dòng UART -> TCP: chuyển tiếp dòng bắt đầu bằng 'T', 'V' hoặc 'F' */
static char uart_line[256];
static size_t uart_line_len;
static uint8_t uart_line_overflow;

static TcpTxQueue tcp_tx;
static TcpSessionStats tcp_session;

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
static void log_link_stats(const char *label);

static void tcp_reset_client_state(void)
{
    tcp_queue_reset(&tcp_tx);
    tcp_session_reset(&tcp_session);
    tcp_cmd_len = 0u;
    tcp_authenticated = 0u;
}

static void tcp_prepare_client_state(void)
{
    tcp_queue_prepare_session(&tcp_tx, &tcp_session, &tcp_cmd_len, &tcp_authenticated);
}

static void tcp_drop_client(void)
{
    if (client) {
        client.stop();
    }
    client = WiFiClient();
    tcp_reset_client_state();
}

static void tcp_enqueue_line(const char *line, size_t len, bool count_frame)
{
    if (len == 0u || len > TCP_TX_FRAME_MAX) {
        g_pending_drops++;
        tcp_session.pending_drops++;
        tcp_session.drop_reason = TCP_DROP_FRAME_TOO_LARGE;
        return;
    }
    if (tcp_queue_enqueue(&tcp_tx, &tcp_session, line, len, count_frame ? 1 : 0)) {
        g_frames_uart_accepted += count_frame ? 1u : 0u;
    } else {
        g_pending_drops++;
    }
}

static void tcp_queue_frame(const char *line, size_t len, bool count_frame)
{
    tcp_enqueue_line(line, len, count_frame);
}

static void tcp_queue_auth_reply(const char *line)
{
    if (!tcp_queue_framed_line(&tcp_tx, &tcp_session, line, 1)) {
        g_pending_drops++;
    }
}

static const char *tcp_drop_reason_name(uint8_t reason)
{
    switch (reason) {
        case TCP_DROP_PEER_DISCONNECT: return "PEER_DISCONNECT";
        case TCP_DROP_WRITE_STALLED:   return "WRITE_STALLED";
        case TCP_DROP_QUEUE_OVERFLOW:  return "QUEUE_OVERFLOW";
        case TCP_DROP_FRAME_TOO_LARGE: return "FRAME_TOO_LARGE";
        default:                       return "NONE";
    }
}

static void tcp_flush_pending(void)
{
    while (client && client.connected() && tcp_tx.count > 0u) {
        const char *frame = tcp_tx.queue[tcp_tx.head];
        size_t remaining;
        size_t written;
        uint8_t alive;
        TcpWriteZeroAction action;
        unsigned retries;

        if (tcp_tx.tx_len == 0u) {
            tcp_tx.tx_len = strlen(frame);
            tcp_tx.tx_off = 0u;
        }
        if (tcp_tx.tx_off >= tcp_tx.tx_len) {
            tcp_queue_complete_frame(&tcp_tx, &tcp_session);
            g_frames_tcp_complete++;
            continue;
        }

        remaining = tcp_tx.tx_len - tcp_tx.tx_off;
        written = client.write((const uint8_t *)frame + tcp_tx.tx_off, remaining);
        if (written > 0u) {
            if (written < remaining) {
                g_write_short++;
            }
            tcp_queue_advance_write(&tcp_tx, written, remaining, &tcp_session);
            last_activity_ms = millis();
            continue;
        }

        g_write_zero++;
        {
            uint8_t st = (uint8_t)client.status();
            uint8_t conn = (uint8_t)client.connected();
            int av = client.available();
            int afw = client.availableForWrite();
            uint32_t heap_free = ESP.getFreeHeap();
#if defined(UMM_INFO)
            uint32_t heap_maxblk = ESP.getMaxFreeBlockSize();
            uint8_t heap_frag = ESP.getHeapFragmentation();
#endif
            if (afw == 0) {
                tcp_session.write_zero_sndbuf_zero++;
            }
            DEBUG_SERIAL.print("[WZ] ms=");
            DEBUG_SERIAL.print(millis());
            DEBUG_SERIAL.print(" st=");
            DEBUG_SERIAL.print(st);
            DEBUG_SERIAL.print(" conn=");
            DEBUG_SERIAL.print(conn);
            DEBUG_SERIAL.print(" av=");
            DEBUG_SERIAL.print(av);
            DEBUG_SERIAL.print(" afw=");
            DEBUG_SERIAL.print(afw);
            DEBUG_SERIAL.print(" cnt=");
            DEBUG_SERIAL.print(tcp_tx.count);
            DEBUG_SERIAL.print(" off=");
            DEBUG_SERIAL.print(tcp_tx.tx_off);
            DEBUG_SERIAL.print(" len=");
            DEBUG_SERIAL.print(tcp_tx.tx_len);
            DEBUG_SERIAL.print(" retry=");
            DEBUG_SERIAL.print(tcp_tx.write_zero_retries);
            DEBUG_SERIAL.print(" heap_free=");
            DEBUG_SERIAL.print(heap_free);
            DEBUG_SERIAL.print(" heap_maxblk=");
#if defined(UMM_INFO)
            DEBUG_SERIAL.print(heap_maxblk);
#else
            DEBUG_SERIAL.print("na");
#endif
            DEBUG_SERIAL.print(" heap_frag=");
#if defined(UMM_INFO)
            DEBUG_SERIAL.println(heap_frag);
#else
            DEBUG_SERIAL.println("na");
#endif
        }
        alive = (uint8_t)((client.status() != CLOSED) && client.connected() ? 1u : 0u);
        action = tcp_classify_write_zero(&tcp_tx, &tcp_session, alive ? 1 : 0);
        if (action == TCP_WRITE_ZERO_RETRY) {
            yield();
            return;
        }
        retries = (unsigned)tcp_tx.write_zero_retries;
        log_link_stats("write_zero");
        tcp_drop_client();
        if (action == TCP_WRITE_ZERO_DROP_PEER) {
            logf("[TCP] Peer disconnect at write, drop");
        } else {
            logf("[TCP] Write stalled after %u retries, drop", retries);
        }
        return;
    }
}

static void logf(const char *fmt, ...)
{
    char line[96];
    char framed[TCP_TX_FRAME_MAX + 1u];
    int framed_len;
    va_list args;

    va_start(args, fmt);
    vsnprintf(line, sizeof(line), fmt, args);
    va_end(args);

    DEBUG_SERIAL.println(line);
    framed_len = snprintf(framed, sizeof(framed), "%s\n", line);
    if (framed_len <= 0 || (size_t)framed_len >= sizeof(framed)) {
        g_pending_drops++;
        tcp_session.pending_drops++;
        tcp_session.drop_reason = TCP_DROP_FRAME_TOO_LARGE;
        return;
    }
    tcp_enqueue_line(framed, (size_t)framed_len, false);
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
    DEBUG_SERIAL.print(tcp_tx.tx_off);
    DEBUG_SERIAL.print(" pending_len=");
    DEBUG_SERIAL.print(tcp_tx.tx_len);
    DEBUG_SERIAL.print(" auth_rejects=");
    DEBUG_SERIAL.print(g_auth_rejects);
    DEBUG_SERIAL.print(" cmd_rejects=");
    DEBUG_SERIAL.println(g_cmd_rejects);

    DEBUG_SERIAL.print("[STAT] ");
    DEBUG_SERIAL.print(label);
    DEBUG_SERIAL.print(" F sess_write_zero=");
    DEBUG_SERIAL.print(tcp_session.write_zero);
    DEBUG_SERIAL.print(" sess_write_partial=");
    DEBUG_SERIAL.print(tcp_session.write_partial);
    DEBUG_SERIAL.print(" sess_write_retry=");
    DEBUG_SERIAL.print(tcp_session.write_retry);
    DEBUG_SERIAL.print(" sess_peer_disconnect=");
    DEBUG_SERIAL.print(tcp_session.peer_disconnect);
    DEBUG_SERIAL.print(" sess_drop_stalled=");
    DEBUG_SERIAL.print(tcp_session.drop_stalled);
    DEBUG_SERIAL.print(" sess_sndbuf0=");
    DEBUG_SERIAL.print(tcp_session.write_zero_sndbuf_zero);
    DEBUG_SERIAL.print(" sess_pending_drops=");
    DEBUG_SERIAL.print(tcp_session.pending_drops);
    DEBUG_SERIAL.print(" drop_reason=");
    DEBUG_SERIAL.println(tcp_drop_reason_name(tcp_session.drop_reason));
}

static uint8_t tcp_auth_line_ok(const char *line, size_t len)
{
    const char prefix[] = "AUTH,";
    const size_t prefix_len = sizeof(prefix) - 1u;
    const char *token = ROBOT_CONTROL_TOKEN;
    const size_t token_len = strlen(token);

    if (token_len == 0u || len != prefix_len + token_len) {
        return 0u;
    }
    if (memcmp(line, prefix, prefix_len) != 0) {
        return 0u;
    }
    return memcmp(line + prefix_len, token, token_len) == 0u ? 1u : 0u;
}

static uint8_t tcp_command_allowed(const char *line, size_t len)
{
    static const char *prefixes[] = {
        "V,", "R,", "STOP", "FRST", "PING", "P,", "D,", "M,",
        "v,", "r,", "p,", "d,", "m,",
    };
    size_t index;

    for (index = 0u; index < sizeof(prefixes) / sizeof(prefixes[0]); index++) {
        size_t prefix_len = strlen(prefixes[index]);
        if (len < prefix_len || memcmp(line, prefixes[index], prefix_len) != 0) {
            continue;
        }
        if (prefixes[index][prefix_len - 1u] == ',' || len == prefix_len) {
            return 1u;
        }
    }
    return 0u;
}

static void tcp_consume_client(void)
{
    while (client && client.connected() && client.available()) {
        char value = (char)client.read();
        last_activity_ms = millis();

        if (value == '\r') {
            continue;
        }
        if (value == '\n') {
            if (!tcp_authenticated) {
                if (tcp_auth_line_ok(tcp_cmd_line, tcp_cmd_len)) {
                    tcp_authenticated = 1u;
                    logf("[TCP] Client authenticated");
                    {
                        uint32_t heap_free = ESP.getFreeHeap();
#if defined(UMM_INFO)
                        uint32_t heap_maxblk = ESP.getMaxFreeBlockSize();
                        uint8_t heap_frag = ESP.getHeapFragmentation();
#endif
                        DEBUG_SERIAL.print("[TCP] AUTH baseline avail_write=");
                        DEBUG_SERIAL.print(client.availableForWrite());
                        DEBUG_SERIAL.print(" heap_free=");
                        DEBUG_SERIAL.print(heap_free);
                        DEBUG_SERIAL.print(" heap_maxblk=");
#if defined(UMM_INFO)
                        DEBUG_SERIAL.print(heap_maxblk);
#else
                        DEBUG_SERIAL.print("na");
#endif
                        DEBUG_SERIAL.print(" heap_frag=");
#if defined(UMM_INFO)
                        DEBUG_SERIAL.println(heap_frag);
#else
                        DEBUG_SERIAL.println("na");
#endif
                    }
                    tcp_queue_auth_reply("AUTH,OK");
                } else {
                    g_auth_rejects++;
                    tcp_session.drop_reason = TCP_DROP_PEER_DISCONNECT;
                    logf("[TCP] Auth failed, disconnect");
                    tcp_queue_auth_reply("AUTH,ERR");
                    tcp_flush_pending();
                    tcp_drop_client();
                    logf("[TCP] Auth failed, client dropped");
                    return;
                }
            } else if (tcp_command_allowed(tcp_cmd_line, tcp_cmd_len)) {
                Serial.write(tcp_cmd_line, tcp_cmd_len);
                Serial.write('\n');
                g_frames_uart_accepted++;
            } else {
                g_cmd_rejects++;
            }
            tcp_cmd_len = 0u;
            continue;
        }
        if (tcp_cmd_len >= sizeof(tcp_cmd_line) - 1u) {
            g_cmd_rejects++;
            tcp_drop_client();
            return;
        }
        tcp_cmd_line[tcp_cmd_len++] = value;
    }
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
        tcp_session.drop_reason = TCP_DROP_PEER_DISCONNECT;
        log_link_stats("wifi_lost");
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
        tcp_queue_drop_data_frames(&tcp_tx);
        tcp_prepare_client_state();
        WiFiClient newClient = server.available();
        if (newClient) {
            client = newClient;
            client.setNoDelay(true);
            client.setTimeout(10);
            last_activity_ms = now;
            g_last_stats_ms = now;
            tcp_prepare_client_state();
            logf("[TCP] Client connected: %s", client.remoteIP().toString().c_str());
            log_link_stats("connect");
        }
    }

    /* --- Gỡ client treo (không byte nào 2 chiều trong 10 s) --- */
    if (client && client.connected()) {
        if ((uint32_t)(now - last_activity_ms) > CLIENT_IDLE_TIMEOUT_MS) {
            g_idle_drops++;
            tcp_session.drop_reason = TCP_DROP_PEER_DISCONNECT;
            log_link_stats("idle");
            tcp_drop_client();
            logf("[TCP] Client idle > %lus, dropped", CLIENT_IDLE_TIMEOUT_MS / 1000u);
        }
    }

    if (client && client.connected() &&
        (uint32_t)(now - g_last_stats_ms) >= STATS_LOG_INTERVAL_MS) {
        g_last_stats_ms = now;
        log_link_stats("periodic");
    }

    tcp_flush_pending();

#ifndef DEBUG_USB
    /* --- TCP → UART0: AUTH handshake + whitelist lệnh điều khiển --- */
    tcp_consume_client();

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
                if (tcp_authenticated && uart_line_len > 0u &&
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

#endif
