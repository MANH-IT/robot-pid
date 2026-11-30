#include "../../../esp8266/src/main.cpp"

#include <stdio.h>
#include <string.h>

static int check(int ok, const char *name)
{
    if (!ok) {
        printf("FAIL %s\n", name);
        return 1;
    }
    return 0;
}

static void prepare(TcpTxQueue *q, TcpSessionStats *s)
{
    memset(q, 0xAA, sizeof(*q));
    memset(s, 0xAA, sizeof(*s));
    tcp_queue_reset(q);
    tcp_session_reset(s);
}

static int enqueue_log(TcpTxQueue *q, TcpSessionStats *s, const char *line)
{
    return tcp_queue_enqueue(q, s, line, strlen(line), 0);
}

static int enqueue_data(TcpTxQueue *q, TcpSessionStats *s, const char *line)
{
    return tcp_queue_enqueue(q, s, line, strlen(line), 1);
}

static int check_log_sequence(TcpTxQueue *q, uint8_t head,
                              const char *expected[], uint8_t count)
{
    uint8_t i;

    if (check(q->head == head && q->count == count, "log sequence head/count")) return 1;
    for (i = 0u; i < count; i++) {
        uint8_t slot = (uint8_t)((head + i) % TCP_TX_QUEUE_LINES);
        if (check(strcmp(q->queue[slot], expected[i]) == 0 && q->is_data[slot] == 0u,
                  "log sequence order/kind")) return 1;
    }
    return 0;
}

static int test_queue_reset(void)
{
    TcpTxQueue q;
    TcpSessionStats s;
    const char *line = "T,1,10\n";

    prepare(&q, &s);
    if (check(tcp_queue_enqueue(&q, &s, line, strlen(line), 1), "enqueue")) return 1;
    q.tx_len = strlen(line);
    q.tx_off = 2u;
    q.write_zero_retries = 2u;
    tcp_queue_reset(&q);
    tcp_session_reset(&s);
    if (check(q.head == 0u && q.count == 0u && q.tx_len == 0u && q.tx_off == 0u &&
              q.write_zero_retries == 0u, "queue reset fields")) return 1;
    if (check(s.write_zero == 0u && s.drop_reason == TCP_DROP_NONE &&
              s.frames_accepted == 0u, "session reset stats")) return 1;
    return 0;
}

static int test_queue_lifecycle(void)
{
    TcpTxQueue q;
    TcpSessionStats s;
    const char *a = "T,1,10\n";
    const char *b = "T,2,20\n";

    prepare(&q, &s);
    if (check(tcp_queue_enqueue(&q, &s, a, strlen(a), 1), "enqueue a")) return 1;
    if (check(tcp_queue_enqueue(&q, &s, b, strlen(b), 1), "enqueue b")) return 1;
    if (check(q.count == 2u && q.head == 0u, "queue count")) return 1;
    if (check(s.frames_accepted == 2u, "frames accepted")) return 1;
    tcp_queue_complete_frame(&q, &s);
    if (check(q.head == 1u && q.count == 1u && q.tx_len == 0u && q.tx_off == 0u,
              "complete first frame")) return 1;
    if (check(strcmp(q.queue[1], b) == 0, "second frame preserved")) return 1;
    if (check(s.frames_complete == 1u, "frames complete")) return 1;
    return 0;
}

static int test_partial_write_offset(void)
{
    TcpTxQueue q;
    TcpSessionStats s;
    const char *line = "T,1,10,0,0,0,0,0,0,0\n";
    size_t remaining;

    prepare(&q, &s);
    if (check(tcp_queue_enqueue(&q, &s, line, strlen(line), 1), "enqueue")) return 1;
    q.tx_len = strlen(q.queue[q.head]);
    remaining = q.tx_len - q.tx_off;
    tcp_queue_advance_write(&q, 5u, remaining, &s);
    if (check(q.tx_off == 5u, "partial offset")) return 1;
    if (check(s.write_partial == 1u, "partial counter")) return 1;
    remaining = q.tx_len - q.tx_off;
    tcp_queue_advance_write(&q, 3u, remaining, &s);
    if (check(q.tx_off == 8u && s.write_partial == 2u, "second partial")) return 1;
    tcp_queue_advance_write(&q, remaining - 3u, remaining - 3u, &s);
    if (check(q.tx_off == q.tx_len && s.write_partial == 2u, "full write")) return 1;
    return 0;
}

static int test_write_zero_retry_bounded(void)
{
    TcpTxQueue q;
    TcpSessionStats s;
    uint8_t i;
    TcpWriteZeroAction action = TCP_WRITE_ZERO_RETRY;

    prepare(&q, &s);
    for (i = 0u; i < TCP_WRITE_ZERO_RETRY_MAX; i++) {
        action = tcp_classify_write_zero(&q, &s, 1);
        if (check(action == TCP_WRITE_ZERO_RETRY, "bounded retry")) return 1;
    }
    if (check(q.write_zero_retries == TCP_WRITE_ZERO_RETRY_MAX, "retry count")) return 1;
    action = tcp_classify_write_zero(&q, &s, 1);
    if (check(action == TCP_WRITE_ZERO_DROP_STALLED, "stalled drop")) return 1;
    if (check(s.write_zero == TCP_WRITE_ZERO_RETRY_MAX + 1u, "write zero counter")) return 1;
    if (check(s.write_retry == TCP_WRITE_ZERO_RETRY_MAX + 1u, "retry counter")) return 1;
    if (check(s.drop_stalled == 1u && s.drop_reason == TCP_DROP_WRITE_STALLED,
              "stalled stats")) return 1;
    return 0;
}

static int test_write_zero_peer_disconnect(void)
{
    TcpTxQueue q;
    TcpSessionStats s;
    TcpWriteZeroAction action;

    prepare(&q, &s);
    action = tcp_classify_write_zero(&q, &s, 0);
    if (check(action == TCP_WRITE_ZERO_DROP_PEER, "peer drop action")) return 1;
    if (check(s.write_zero == 1u && s.peer_disconnect == 1u, "peer counters")) return 1;
    if (check(s.write_retry == 0u && q.write_zero_retries == 0u, "no retry on peer close")) return 1;
    if (check(s.drop_reason == TCP_DROP_PEER_DISCONNECT, "peer reason")) return 1;
    return 0;
}

static int test_retry_resets_after_progress(void)
{
    TcpTxQueue q;
    TcpSessionStats s;
    const char *line = "T,1,10\n";

    prepare(&q, &s);
    if (check(tcp_queue_enqueue(&q, &s, line, strlen(line), 1), "enqueue")) return 1;
    if (check(tcp_classify_write_zero(&q, &s, 1) == TCP_WRITE_ZERO_RETRY,
              "first retry")) return 1;
    tcp_queue_advance_write(&q, 2u, strlen(line), &s);
    if (check(q.write_zero_retries == 0u, "progress resets retries")) return 1;
    if (check(tcp_classify_write_zero(&q, &s, 1) == TCP_WRITE_ZERO_RETRY,
              "retry after progress")) return 1;
    return 0;
}

static int test_queue_reconnect_no_stale(void)
{
    TcpTxQueue q;
    TcpSessionStats s;
    const char *old_line = "[TCP] old drop\n";
    const char *new_line = "AUTH,OK\n";

    prepare(&q, &s);
    if (check(tcp_queue_enqueue(&q, &s, old_line, strlen(old_line), 0), "enqueue old")) return 1;
    q.tx_len = strlen(old_line);
    q.tx_off = 3u;
    tcp_queue_reset(&q);
    tcp_session_reset(&s);
    if (check(q.count == 0u && q.tx_len == 0u && q.tx_off == 0u,
              "old queue cleared before reconnect")) return 1;
    if (check(tcp_queue_enqueue(&q, &s, new_line, strlen(new_line), 0), "enqueue new")) return 1;
    if (check(q.head == 0u && q.count == 1u && strcmp(q.queue[0], new_line) == 0,
              "new client sees only new frame")) return 1;
    return 0;
}

static int test_prepare_session_preserves_queue(void)
{
    TcpTxQueue q;
    TcpSessionStats s;
    size_t cmd_len = 5u;
    uint8_t authenticated = 1u;
    const char *boot_log = "[WIFI] Connected, IP=1.2.3.4\n";
    const char *telemetry = "T,1,10,0,0,0,0,0,0,0\n";

    prepare(&q, &s);
    if (check(tcp_queue_enqueue(&q, &s, boot_log, strlen(boot_log), 0),
              "enqueue boot log")) return 1;
    if (check(tcp_queue_enqueue(&q, &s, telemetry, strlen(telemetry), 1),
              "enqueue telemetry")) return 1;
    q.tx_len = strlen(boot_log);
    q.tx_off = 3u;
    q.write_zero_retries = 2u;
    s.write_zero = 1u;
    tcp_queue_prepare_session(&q, &s, &cmd_len, &authenticated);
    if (check(q.head == 0u && q.count == 2u, "queued lines preserved")) return 1;
    if (check(strcmp(q.queue[0], boot_log) == 0 && strcmp(q.queue[1], telemetry) == 0,
              "boot log and telemetry preserved")) return 1;
    if (check(q.is_data[0] == 0u && q.is_data[1] == 1u, "frame kinds preserved")) return 1;
    if (check(q.tx_len == 0u && q.tx_off == 0u && q.write_zero_retries == 0u,
              "partial write cleared")) return 1;
    if (check(s.write_zero == 0u && s.frames_accepted == 0u &&
              s.drop_reason == TCP_DROP_NONE, "session stats reset")) return 1;
    if (check(cmd_len == 0u && authenticated == 0u, "auth state cleared")) return 1;
    return 0;
}

static int test_drop_data_frames_keeps_logs(void)
{
    TcpTxQueue q;
    TcpSessionStats s;
    const char *stale_telemetry = "T,1,2,3,0,0,0,0,0,0\n";
    const char *boot_log = "[WIFI] status=CONNECTED\n";

    prepare(&q, &s);
    if (check(tcp_queue_enqueue(&q, &s, stale_telemetry, strlen(stale_telemetry), 1),
              "enqueue stale telemetry")) return 1;
    if (check(tcp_queue_enqueue(&q, &s, boot_log, strlen(boot_log), 0),
              "enqueue boot log")) return 1;
    q.tx_len = strlen(stale_telemetry);
    q.tx_off = 2u;
    q.write_zero_retries = 2u;
    tcp_queue_drop_data_frames(&q);
    if (check(q.head == 0u && q.count == 1u, "only log remains")) return 1;
    if (check(strcmp(q.queue[0], boot_log) == 0 && q.is_data[0] == 0u,
              "log preserved")) return 1;
    if (check(q.tx_len == 0u && q.tx_off == 0u && q.write_zero_retries == 0u,
              "pending state cleared")) return 1;
    return 0;
}

static int test_auth_reply_session_scoped(void)
{
    TcpTxQueue q;
    TcpSessionStats s;
    const char *boot_log = "[TCP] Client connected\n";

    prepare(&q, &s);
    if (check(tcp_queue_framed_line(&q, &s, "AUTH,OK", 1), "queue AUTH OK")) return 1;
    if (check(enqueue_log(&q, &s, boot_log), "queue boot log")) return 1;
    if (check(q.count == 2u && q.is_data[0] == 1u && q.is_data[1] == 0u,
              "AUTH OK marked data")) return 1;
    tcp_queue_drop_data_frames(&q);
    if (check(q.count == 1u && strcmp(q.queue[0], boot_log) == 0 && q.is_data[0] == 0u,
              "new session drops AUTH OK and keeps log")) return 1;

    prepare(&q, &s);
    if (check(tcp_queue_framed_line(&q, &s, "AUTH,ERR", 1), "queue AUTH ERR")) return 1;
    if (check(enqueue_log(&q, &s, boot_log), "queue boot log for reject")) return 1;
    if (check(q.is_data[0] == 1u, "AUTH ERR marked data")) return 1;
    tcp_queue_drop_data_frames(&q);
    if (check(q.count == 1u && strcmp(q.queue[0], boot_log) == 0,
              "new session drops AUTH ERR and keeps log")) return 1;
    return 0;
}

static int test_compaction_sequence_head_zero(void)
{
    TcpTxQueue q;
    TcpSessionStats s;
    const char *expected[] = {"LOG_A", "LOG_B", "LOG_C"};

    prepare(&q, &s);
    if (check(enqueue_log(&q, &s, "LOG_A"), "enqueue LOG_A")) return 1;
    if (check(enqueue_data(&q, &s, "TELEMETRY_1"), "enqueue TELEMETRY_1")) return 1;
    if (check(enqueue_log(&q, &s, "LOG_B"), "enqueue LOG_B")) return 1;
    if (check(enqueue_data(&q, &s, "TELEMETRY_2"), "enqueue TELEMETRY_2")) return 1;
    if (check(enqueue_log(&q, &s, "LOG_C"), "enqueue LOG_C")) return 1;
    tcp_queue_drop_data_frames(&q);
    return check_log_sequence(&q, 0u, expected, 3u);
}

static int test_compaction_sequence_wrap(void)
{
    TcpTxQueue q;
    TcpSessionStats s;
    const char *expected[] = {"LOG_A", "LOG_B", "LOG_C"};

    prepare(&q, &s);
    q.head = 6u;
    if (check(enqueue_log(&q, &s, "LOG_A"), "enqueue wrapped LOG_A")) return 1;
    if (check(enqueue_data(&q, &s, "TELEMETRY_1"), "enqueue wrapped TELEMETRY_1")) return 1;
    if (check(enqueue_log(&q, &s, "LOG_B"), "enqueue wrapped LOG_B")) return 1;
    if (check(enqueue_data(&q, &s, "TELEMETRY_2"), "enqueue wrapped TELEMETRY_2")) return 1;
    if (check(enqueue_log(&q, &s, "LOG_C"), "enqueue wrapped LOG_C")) return 1;
    tcp_queue_drop_data_frames(&q);
    return check_log_sequence(&q, 6u, expected, 3u);
}

static int test_compaction_repeated_metadata(void)
{
    TcpTxQueue q;
    TcpSessionStats s;
    const char *expected_2[] = {"L1", "L2"};
    const char *expected_3[] = {"L1", "L2", "L3"};
    const char *expected_4[] = {"L1", "L2", "L3", "L4"};

    prepare(&q, &s);
    if (check(enqueue_log(&q, &s, "L1"), "enqueue L1")) return 1;
    if (check(enqueue_data(&q, &s, "D1"), "enqueue D1")) return 1;
    if (check(enqueue_log(&q, &s, "L2"), "enqueue L2")) return 1;
    tcp_queue_drop_data_frames(&q);
    if (check_log_sequence(&q, 0u, expected_2, 2u)) return 1;

    if (check(enqueue_data(&q, &s, "D2"), "enqueue D2")) return 1;
    if (check(enqueue_log(&q, &s, "L3"), "enqueue L3")) return 1;
    tcp_queue_drop_data_frames(&q);
    if (check_log_sequence(&q, 0u, expected_3, 3u)) return 1;

    if (check(enqueue_data(&q, &s, "D3"), "enqueue D3")) return 1;
    if (check(enqueue_log(&q, &s, "L4"), "enqueue L4")) return 1;
    if (check(enqueue_data(&q, &s, "D4"), "enqueue D4")) return 1;
    tcp_queue_drop_data_frames(&q);
    return check_log_sequence(&q, 0u, expected_4, 4u);
}

static int test_compaction_empty(void)
{
    TcpTxQueue q;
    TcpSessionStats s;

    prepare(&q, &s);
    q.tx_len = 5u;
    q.tx_off = 2u;
    q.write_zero_retries = 2u;
    tcp_queue_drop_data_frames(&q);
    if (check(q.head == 0u && q.count == 0u, "empty queue unchanged")) return 1;
    if (check(q.tx_len == 0u && q.tx_off == 0u && q.write_zero_retries == 0u,
              "empty queue pending cleared")) return 1;
    return 0;
}

static int test_compaction_all_logs(void)
{
    TcpTxQueue q;
    TcpSessionStats s;
    const char *expected[] = {"L1", "L2", "L3"};

    prepare(&q, &s);
    if (check(enqueue_log(&q, &s, "L1"), "enqueue L1")) return 1;
    if (check(enqueue_log(&q, &s, "L2"), "enqueue L2")) return 1;
    if (check(enqueue_log(&q, &s, "L3"), "enqueue L3")) return 1;
    tcp_queue_drop_data_frames(&q);
    return check_log_sequence(&q, 0u, expected, 3u);
}

static int test_compaction_all_telemetry(void)
{
    TcpTxQueue q;
    TcpSessionStats s;
    uint8_t i;

    prepare(&q, &s);
    if (check(enqueue_data(&q, &s, "D1"), "enqueue D1")) return 1;
    if (check(enqueue_data(&q, &s, "D2"), "enqueue D2")) return 1;
    if (check(enqueue_data(&q, &s, "D3"), "enqueue D3")) return 1;
    tcp_queue_drop_data_frames(&q);
    if (check(q.head == 0u && q.count == 0u, "all telemetry dropped")) return 1;
    for (i = 0u; i < 3u; i++) {
        if (check(q.is_data[i] == 0u, "dropped metadata cleared")) return 1;
    }
    return 0;
}

static int test_compaction_full_queue(void)
{
    TcpTxQueue q;
    TcpSessionStats s;
    const char *expected[] = {"L1", "L2", "L3", "L4"};
    uint8_t i;

    prepare(&q, &s);
    for (i = 0u; i < 4u; i++) {
        if (check(enqueue_log(&q, &s, expected[i]), "fill log")) return 1;
        if (check(enqueue_data(&q, &s, "D"), "fill telemetry")) return 1;
    }
    if (check(q.count == TCP_TX_QUEUE_LINES, "queue full")) return 1;
    if (check(!tcp_queue_enqueue(&q, &s, "EXTRA", 5u, 1), "full rejection")) return 1;
    if (check(s.drop_reason == TCP_DROP_QUEUE_OVERFLOW, "overflow reason")) return 1;
    tcp_queue_drop_data_frames(&q);
    if (check_log_sequence(&q, 0u, expected, 4u)) return 1;
    if (check(enqueue_log(&q, &s, "L5"), "enqueue after compaction")) return 1;
    return 0;
}

static int test_disconnect_log_after_reset(void)
{
    TcpTxQueue q;
    TcpSessionStats s;
    const char *stale = "T,1,10,0,0,0,0,0,0,0\n";
    const char *reason = "[TCP] Client idle > 10s, dropped\n";

    prepare(&q, &s);
    if (check(enqueue_data(&q, &s, stale), "enqueue stale telemetry")) return 1;
    q.tx_len = strlen(stale);
    q.tx_off = 2u;
    tcp_queue_reset(&q);
    tcp_session_reset(&s);
    if (check(enqueue_log(&q, &s, reason), "enqueue reason after reset")) return 1;
    if (check(q.head == 0u && q.count == 1u, "reason queue count")) return 1;
    if (check(strcmp(q.queue[0], reason) == 0 && q.is_data[0] == 0u,
              "reason kept as log")) return 1;
    return 0;
}

static int test_queue_overflow_and_bounds(void)
{
    TcpTxQueue q;
    TcpSessionStats s;
    char big[TCP_TX_FRAME_MAX + 2u];
    uint8_t i;

    prepare(&q, &s);
    for (i = 0u; i < TCP_TX_QUEUE_LINES; i++) {
        if (check(tcp_queue_enqueue(&q, &s, "T\n", 2u, 1), "fill queue")) return 1;
    }
    if (check(!tcp_queue_enqueue(&q, &s, "T\n", 2u, 1), "queue full rejection")) return 1;
    if (check(s.drop_reason == TCP_DROP_QUEUE_OVERFLOW && s.pending_drops == 1u,
              "overflow stats")) return 1;
    memset(big, 'T', sizeof(big));
    big[sizeof(big) - 1u] = '\0';
    if (check(!tcp_queue_enqueue(&q, &s, big, strlen(big), 1), "oversize rejection")) return 1;
    if (check(s.drop_reason == TCP_DROP_FRAME_TOO_LARGE && s.pending_drops == 2u,
              "oversize stats")) return 1;
    return 0;
}

int main(int argc, char **argv)
{
    if (argc != 2) {
        printf("usage: tcp_logic_harness CASE\n");
        return 2;
    }
    if (strcmp(argv[1], "queue_reset") == 0) return test_queue_reset();
    if (strcmp(argv[1], "queue_lifecycle") == 0) return test_queue_lifecycle();
    if (strcmp(argv[1], "partial_write") == 0) return test_partial_write_offset();
    if (strcmp(argv[1], "write_zero_retry") == 0) return test_write_zero_retry_bounded();
    if (strcmp(argv[1], "socket_closed") == 0) return test_write_zero_peer_disconnect();
    if (strcmp(argv[1], "retry_reset") == 0) return test_retry_resets_after_progress();
    if (strcmp(argv[1], "reconnect") == 0) return test_queue_reconnect_no_stale();
    if (strcmp(argv[1], "prepare_session") == 0) return test_prepare_session_preserves_queue();
    if (strcmp(argv[1], "drop_data_frames") == 0) return test_drop_data_frames_keeps_logs();
    if (strcmp(argv[1], "auth_reply_session") == 0) return test_auth_reply_session_scoped();
    if (strcmp(argv[1], "compaction_sequence") == 0) return test_compaction_sequence_head_zero();
    if (strcmp(argv[1], "compaction_wrap") == 0) return test_compaction_sequence_wrap();
    if (strcmp(argv[1], "compaction_metadata") == 0) return test_compaction_repeated_metadata();
    if (strcmp(argv[1], "compaction_empty") == 0) return test_compaction_empty();
    if (strcmp(argv[1], "compaction_all_logs") == 0) return test_compaction_all_logs();
    if (strcmp(argv[1], "compaction_all_telemetry") == 0) return test_compaction_all_telemetry();
    if (strcmp(argv[1], "compaction_full") == 0) return test_compaction_full_queue();
    if (strcmp(argv[1], "disconnect_log") == 0) return test_disconnect_log_after_reset();
    if (strcmp(argv[1], "queue_bounds") == 0) return test_queue_overflow_and_bounds();
    printf("FAIL unknown case %s\n", argv[1]);
    return 2;
}
