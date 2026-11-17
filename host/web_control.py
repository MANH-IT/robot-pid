"""Web điều khiển robot qua ESP8266 bridge.

Chạy: python3 web_control.py [--host 172.20.10.10] [--port 8080]
Hoặc đặt biến môi trường ROBOT_ESP_HOST / ROBOT_ESP_PORT.

Mặc định chỉ nghe trên 127.0.0.1. Muốn dùng từ điện thoại trong LAN:
    ROBOT_WEB_TOKEN=<chuỗi bí mật> python3 web_control.py --bind 0.0.0.0
Mở http://<IP_máy_tính>:8000/?token=<chuỗi bí mật> một lần; token được đổi
thành cookie HttpOnly và bị xóa khỏi URL.

Trang chính có telemetry realtime qua SSE tại /events: RPM 4 bánh, trạng thái
link, độ trễ telemetry và mini chart RPM thực/setpoint.
"""

import argparse
import hmac
import json
import os
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, quote, unquote, urlparse

from robot_host.protocol import parse_telemetry

# IP/port của ESP8266 (có thể override bằng --host/--port hoặc biến môi trường)
ESP_HOST = os.environ.get("ROBOT_ESP_HOST", "172.20.10.10")
ESP_PORT = int(os.environ.get("ROBOT_ESP_PORT", "8080"))

# Token: nếu đặt ROBOT_WEB_TOKEN, mọi yêu cầu đều phải có token (header
# X-Robot-Token, query ?token= hoặc cookie robot_token). Không đặt = chỉ nên
# nghe trên loopback.
WEB_TOKEN = os.environ.get("ROBOT_WEB_TOKEN", "").strip()

MAX_BODY_BYTES = 256
MAX_COMMAND_LEN = 96
COOKIE_NAME = "robot_token"
MAX_SSE_CLIENTS = 8

# Giới hạn số client SSE đồng thời.
_SSE_LOCK = threading.Lock()
_SSE_CLIENTS = 0

SECURITY_HEADERS = {
    "X-Content-Type-Options": "nosniff",
    "X-Frame-Options": "DENY",
    "Referrer-Policy": "no-referrer",
    "Cache-Control": "no-store",
    "Content-Security-Policy": (
        "default-src 'self'; style-src 'unsafe-inline'; "
        "script-src 'unsafe-inline'; img-src 'self' data:; "
        "base-uri 'none'; form-action 'self'; frame-ancestors 'none'"
    ),
}


def validate_command(cmd):
    """Chỉ chấp nhận các lệnh đúng định dạng trong docs/uart_protocol.md.

    Trả False cho chuỗi rỗng, quá dài, có ký tự xuống dòng, sai số trường,
    chỉ số bánh ngoài 1..4, hoặc giá trị NaN/inf."""
    if not cmd or len(cmd) > MAX_COMMAND_LEN:
        return False
    if any(ch in cmd for ch in "\r\n"):
        return False
    if cmd in ("STOP", "PING"):
        return True
    parts = cmd.split(",")
    kind = parts[0]
    try:
        if kind == "V" and len(parts) == 4:
            return all(abs(float(value)) <= 5.0 for value in parts[1:])
        if kind == "R" and len(parts) == 5:
            return all(abs(float(value)) <= 2000.0 for value in parts[1:])
        if kind == "P" and len(parts) == 5:
            index = int(parts[1])
            return 1 <= index <= 4 and all(
                abs(float(value)) <= 1000.0 for value in parts[2:]
            )
        if kind == "D" and len(parts) == 3:
            index = int(parts[1])
            value = float(parts[2])
            return 1 <= index <= 4 and 0.0 <= value <= 1.0
        if kind == "M" and len(parts) == 3:
            index = int(parts[1])
            value = float(parts[2])
            return 1 <= index <= 4 and 0.0 <= value <= 1.0
    except (TypeError, ValueError):
        return False
    return False


def token_matches(candidate):
    """So sánh token theo thời gian hằng số; không đặt token = cho phép."""
    if not WEB_TOKEN:
        return True
    return hmac.compare_digest(str(candidate or ""), WEB_TOKEN)


def origin_matches(origin, host):
    """Kiểm tra Origin của request POST cùng host với Host header."""
    if not origin:
        return True
    if origin == "null":
        return False
    try:
        parsed = urlparse(origin)
    except ValueError:
        return False
    return bool(parsed.netloc) and parsed.netloc.lower() == str(host or "").lower()


class RateLimiter(object):
    """Token bucket đơn giản theo khoá (IP), thread-safe."""

    def __init__(self, rate=25.0, burst=50, clock=time.monotonic):
        self.rate = float(rate)
        self.burst = float(burst)
        self._clock = clock
        self._lock = threading.Lock()
        self._buckets = {}

    def allow(self, key):
        now = self._clock()
        with self._lock:
            tokens, last = self._buckets.get(key, (self.burst, now))
            tokens = min(self.burst, tokens + max(now - last, 0.0) * self.rate)
            if tokens < 1.0:
                self._buckets[key] = (tokens, now)
                return False
            self._buckets[key] = (tokens - 1.0, now)
            if len(self._buckets) > 4096:
                self._buckets = {
                    k: v for k, v in self._buckets.items() if now - v[1] < 300.0
                }
            return True


_RATE_LIMITER = RateLimiter()

HTML_PAGE = r"""<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0, viewport-fit=cover">
<meta name="theme-color" content="#0d1117">
<title>Điều khiển Robot Mecanum</title>
<style>
    :root {
        color-scheme: dark;
        --bg: #0d1117; --panel: #161b22; --border: #30363d;
        --text: #e6edf3; --muted: #9da7b3; --accent: #2f81f7;
        --danger: #da3633; --ok: #3fb950; --radius: 14px;
    }
    * { box-sizing: border-box; }
    html, body { margin: 0; min-height: 100%; }
    body {
        font-family: system-ui, -apple-system, "Segoe UI", Roboto, Arial, sans-serif;
        background: radial-gradient(circle at 50% 0%, #1b2430 0%, var(--bg) 60%);
        color: var(--text); display: flex; flex-direction: column; align-items: center;
        gap: 14px; padding: 16px 16px calc(116px + env(safe-area-inset-bottom));
    }
    header {
        width: 100%; max-width: 520px; display: flex; justify-content: space-between;
        align-items: center; gap: 12px;
    }
    h1 { font-size: 18px; margin: 0; letter-spacing: .4px; }
    .badge {
        font-size: 12px; color: var(--muted); border: 1px solid var(--border);
        border-radius: 999px; padding: 4px 10px; white-space: nowrap;
    }
    .panel {
        width: 100%; max-width: 520px; background: var(--panel);
        border: 1px solid var(--border); border-radius: var(--radius); padding: 12px 14px;
    }
    .speed-head {
        display: flex; justify-content: space-between; font-size: 13px;
        color: var(--muted); margin-bottom: 6px;
    }
    input[type=range] { width: 100%; accent-color: var(--accent); height: 28px; }
    .pad {
        display: grid; grid-template-columns: repeat(3, minmax(64px, 1fr));
        gap: 10px; width: 100%; max-width: 520px;
    }
    .turn { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; width: 100%; max-width: 520px; }
    .pad button, .turn button {
        border-radius: var(--radius); border: 1px solid var(--border);
        background: var(--panel); color: var(--text); font-size: 16px; font-weight: 600;
        display: flex; flex-direction: column; align-items: center; justify-content: center;
        gap: 2px; cursor: pointer; touch-action: none; user-select: none;
        -webkit-user-select: none; transition: transform .05s ease, background .1s ease;
    }
    .pad button { aspect-ratio: 1 / 1; }
    .turn button { padding: 16px; }
    .pad button:active, .turn button:active { transform: scale(.97); background: #1f6feb; }
    button:focus-visible { outline: 3px solid var(--accent); outline-offset: 2px; }
    .pad .spacer { visibility: hidden; }
    .pad .stop { background: var(--danger); border-color: #f85149; font-size: 15px; }
    .pad .stop:active { background: #b62324; }
    .status {
        width: 100%; max-width: 520px; min-height: 20px; font-size: 12px;
        color: var(--muted); text-align: center;
    }
    .status.error { color: #ff7b72; }
    .status.ok { color: var(--ok); }
    .telem { display: flex; flex-direction: column; gap: 10px; }
    .telem-head {
        display: flex; align-items: center; gap: 8px;
        font-size: 12px; color: var(--muted);
    }
    .link-dot {
        width: 8px; height: 8px; border-radius: 50%;
        background: #8b949e; flex: none;
    }
    .link-dot.ok { background: var(--ok); }
    .link-dot.stale { background: #d29922; }
    .link-dot.error { background: var(--danger); }
    .age { margin-left: auto; font-variant-numeric: tabular-nums; }
    .rpm-grid {
        display: grid; grid-template-columns: repeat(4, minmax(0, 1fr)); gap: 8px;
    }
    .rpm {
        min-width: 0; padding: 8px 4px; text-align: center;
        background: #0d1117; border: 1px solid var(--border); border-radius: 10px;
    }
    .rpm span, .rpm small { display: block; font-size: 10px; color: var(--muted); }
    .rpm strong {
        display: block; font-size: 17px; font-variant-numeric: tabular-nums;
        overflow: hidden; text-overflow: ellipsis;
    }
    #miniChart { display: block; width: 100%; height: 76px; }
    .telem-foot {
        display: flex; gap: 12px; font-size: 11px; color: var(--muted);
    }
    .telem-foot span:last-child { margin-left: auto; }
    .note { max-width: 520px; font-size: 12px; color: var(--muted); text-align: center; line-height: 1.5; }
    .dock {
        position: fixed; left: 0; right: 0; bottom: 0;
        padding: 12px 16px calc(12px + env(safe-area-inset-bottom));
        background: linear-gradient(to top, rgba(13,17,23,.98), rgba(13,17,23,.86));
        border-top: 1px solid var(--border); display: flex; justify-content: center;
    }
    .dock button {
        width: 100%; max-width: 520px; padding: 18px; border-radius: var(--radius);
        border: 1px solid #f85149; background: var(--danger); color: #fff;
        font-size: 18px; font-weight: 800; letter-spacing: 1px; cursor: pointer;
    }
    @media (prefers-reduced-motion: reduce) { * { transition: none !important; } }
</style>
</head>
<body>
<header>
    <h1>Mecanum</h1>
    <span class="badge">Nhấn giữ để di chuyển</span>
</header>

<div class="panel">
    <div class="speed-head">
        <label for="speed">Tốc độ</label>
        <span id="speedValue">0.50 m/s</span>
    </div>
    <input id="speed" type="range" min="0.1" max="1.0" step="0.05" value="0.5"
           aria-label="Tốc độ tịnh tiến (m/s)">
</div>

<div class="panel telem">
    <div class="telem-head">
        <span class="link-dot" id="linkDot" aria-hidden="true"></span>
        <span id="linkText">Chưa có telemetry</span>
        <span class="age" id="ageText">-- ms</span>
    </div>
    <div class="rpm-grid" aria-label="RPM bốn bánh">
        <div class="rpm"><span>FL</span><strong id="rpm0">--</strong><small>RPM</small></div>
        <div class="rpm"><span>FR</span><strong id="rpm1">--</strong><small>RPM</small></div>
        <div class="rpm"><span>RL</span><strong id="rpm2">--</strong><small>RPM</small></div>
        <div class="rpm"><span>RR</span><strong id="rpm3">--</strong><small>RPM</small></div>
    </div>
    <canvas id="miniChart" aria-label="Biểu đồ RPM gần đây"></canvas>
    <div class="telem-foot">
        <span>RPM TB</span>
        <span>setpoint TB</span>
        <span id="endpointText">--</span>
    </div>
</div>

<div class="pad" role="group" aria-label="Di chuyển">
    <button class="spacer" tabindex="-1" aria-hidden="true"></button>
    <button data-dir="fwd" aria-label="Tiến">▲<span>Tiến</span></button>
    <button class="spacer" tabindex="-1" aria-hidden="true"></button>
    <button data-dir="left" aria-label="Đi ngang sang trái">◀<span>Trái</span></button>
    <button class="stop" id="stopPad" aria-label="Dừng">STOP</button>
    <button data-dir="right" aria-label="Đi ngang sang phải">▶<span>Phải</span></button>
    <button class="spacer" tabindex="-1" aria-hidden="true"></button>
    <button data-dir="back" aria-label="Lùi">▼<span>Lùi</span></button>
    <button class="spacer" tabindex="-1" aria-hidden="true"></button>
</div>

<div class="turn" role="group" aria-label="Xoay">
    <button data-dir="ccw" aria-label="Xoay trái">↺ Xoay trái</button>
    <button data-dir="cw" aria-label="Xoay phải">↻ Xoay phải</button>
</div>

<p class="status" id="status" role="status" aria-live="polite">Sẵn sàng</p>
<p class="note">Robot tự dừng sau 500 ms nếu mất lệnh. Giữ nút để chạy liên tục.</p>

<div class="dock">
    <button id="estop" aria-label="Dừng khẩn cấp">DỪNG KHẨN CẤP</button>
</div>

<script>
    var statusEl = document.getElementById('status');
    var speedEl = document.getElementById('speed');
    var speedValueEl = document.getElementById('speedValue');
    var activeDir = null;
    var repeatTimer = null;
    var inflight = false;
    var speed = parseFloat(speedEl.value);
    var wakeLock = null;
    var linkDotEl = document.getElementById('linkDot');
    var linkTextEl = document.getElementById('linkText');
    var ageTextEl = document.getElementById('ageText');
    var endpointTextEl = document.getElementById('endpointText');
    var chartEl = document.getElementById('miniChart');
    var chartCtx = chartEl.getContext('2d');
    var rpmEls = [
        document.getElementById('rpm0'),
        document.getElementById('rpm1'),
        document.getElementById('rpm2'),
        document.getElementById('rpm3')
    ];
    var chartWidth = 1;
    var chartHeight = 76;
    var history = [];

    function setStatus(text, kind) {
        statusEl.textContent = text;
        statusEl.className = 'status' + (kind ? ' ' + kind : '');
    }

    function setLink(text, kind) {
        linkTextEl.textContent = text;
        linkDotEl.className = 'link-dot' + (kind ? ' ' + kind : '');
    }

    function average(values) {
        var total = 0;
        for (var i = 0; i < values.length; i++) total += values[i];
        return values.length ? total / values.length : 0;
    }

    function drawMiniChart() {
        chartCtx.clearRect(0, 0, chartWidth, chartHeight);
        chartCtx.font = '12px system-ui, sans-serif';
        chartCtx.textAlign = 'center';
        if (history.length < 2) {
            chartCtx.fillStyle = '#9da7b3';
            chartCtx.fillText('Chưa có telemetry', chartWidth / 2, chartHeight / 2 + 4);
            return;
        }

        var maxAbs = 10;
        for (var i = 0; i < history.length; i++) {
            maxAbs = Math.max(
                maxAbs,
                Math.abs(history[i].actual),
                Math.abs(history[i].setpoint)
            );
        }
        maxAbs *= 1.15;

        function x(index) {
            return 3 + (chartWidth - 6) * index / (history.length - 1);
        }
        function y(value) {
            return chartHeight - 5 - (chartHeight - 10) * (value + maxAbs) / (2 * maxAbs);
        }
        function plot(key, color, dash) {
            chartCtx.beginPath();
            chartCtx.setLineDash(dash);
            chartCtx.strokeStyle = color;
            chartCtx.lineWidth = 2;
            for (var i = 0; i < history.length; i++) {
                if (i === 0) chartCtx.moveTo(x(i), y(history[i][key]));
                else chartCtx.lineTo(x(i), y(history[i][key]));
            }
            chartCtx.stroke();
        }

        chartCtx.beginPath();
        chartCtx.setLineDash([2, 3]);
        chartCtx.strokeStyle = '#30363d';
        chartCtx.lineWidth = 1;
        chartCtx.moveTo(0, y(0));
        chartCtx.lineTo(chartWidth, y(0));
        chartCtx.stroke();

        plot('setpoint', '#9da7b3', [5, 4]);
        plot('actual', '#2f81f7', []);
        chartCtx.setLineDash([]);
    }

    function resizeChart() {
        var dpr = Math.min(window.devicePixelRatio || 1, 2);
        chartWidth = Math.max(1, chartEl.clientWidth);
        chartEl.width = Math.round(chartWidth * dpr);
        chartEl.height = Math.round(chartHeight * dpr);
        chartCtx.setTransform(dpr, 0, 0, dpr, 0, 0);
        drawMiniChart();
    }

    function updateTelemetry(snapshot) {
        var telemetry = snapshot.telemetry;
        var age = snapshot.age_ms;
        ageTextEl.textContent = age === null || age === undefined ? '-- ms' : age + ' ms';
        endpointTextEl.textContent = snapshot.endpoint || '--';
        linkDotEl.title = snapshot.error || '';

        if (telemetry && telemetry.rpm_actual && telemetry.rpm_actual.length === 4) {
            for (var i = 0; i < rpmEls.length; i++) {
                rpmEls[i].textContent = telemetry.rpm_actual[i].toFixed(1);
            }
            history.push({
                actual: average(telemetry.rpm_actual),
                setpoint: average(telemetry.rpm_setpoint || telemetry.rpm_actual)
            });
            if (history.length > 160) history.shift();
            drawMiniChart();
        } else {
            for (var j = 0; j < rpmEls.length; j++) rpmEls[j].textContent = '--';
        }

        if (!snapshot.connected) {
            setLink('Mất kết nối ESP', 'error');
        } else if (age === null || age === undefined) {
            setLink('Đã kết nối · chờ telemetry', 'stale');
        } else if (age > 1000) {
            setLink('Telemetry cũ', 'stale');
        } else {
            setLink('Đã kết nối', 'ok');
        }
    }

    function connectTelemetry() {
        if (!window.EventSource) {
            setLink('Trình duyệt không hỗ trợ SSE', 'error');
            return;
        }
        var source = new EventSource('/events');
        source.onopen = function () {
            setLink('Đang nhận telemetry', 'stale');
        };
        source.onmessage = function (event) {
            try {
                updateTelemetry(JSON.parse(event.data));
            } catch (error) {
                setLink('Dữ liệu telemetry lỗi', 'error');
            }
        };
        source.onerror = function () {
            setLink('Mất telemetry · đang thử lại', 'error');
        };
    }

    function commandFor(dir, value) {
        var v = value.toFixed(2);
        if (dir === 'fwd') return 'V,' + v + ',0,0';
        if (dir === 'back') return 'V,-' + v + ',0,0';
        if (dir === 'left') return 'V,0,' + v + ',0';
        if (dir === 'right') return 'V,0,-' + v + ',0';
        if (dir === 'ccw') return 'V,0,0,' + v;
        if (dir === 'cw') return 'V,0,0,-' + v;
        return 'STOP';
    }

    function sendCommand(cmd) {
        if (inflight) return;
        inflight = true;
        var controller = new AbortController();
        var timeoutId = setTimeout(function () { controller.abort(); }, 1500);
        fetch('/cmd', {
            method: 'POST',
            credentials: 'same-origin',
            headers: { 'Content-Type': 'application/x-www-form-urlencoded' },
            body: 'c=' + encodeURIComponent(cmd),
            signal: controller.signal
        }).then(function (response) {
            if (!response.ok) {
                return response.text().then(function (text) {
                    throw new Error(response.status + ' ' + text);
                });
            }
            setStatus('OK · ' + cmd, 'ok');
        }).catch(function (error) {
            setStatus('Lỗi: ' + error.message, 'error');
        }).then(function () {
            clearTimeout(timeoutId);
            inflight = false;
        });
    }

    function tick() {
        if (activeDir) sendCommand(commandFor(activeDir, speed));
    }

    function startDirection(dir) {
        stopRepeat();
        activeDir = dir;
        tick();
        repeatTimer = setInterval(tick, 100);
        setStatus('Đang di chuyển', 'ok');
    }

    function stopRepeat() {
        if (repeatTimer !== null) {
            clearInterval(repeatTimer);
            repeatTimer = null;
        }
        activeDir = null;
    }

    function stopAll() {
        stopRepeat();
        sendCommand('STOP');
        setStatus('Đã dừng', 'ok');
    }

    function holdButton(button, dir) {
        button.addEventListener('pointerdown', function (event) {
            event.preventDefault();
            if (button.setPointerCapture) {
                try { button.setPointerCapture(event.pointerId); } catch (e) {}
            }
            startDirection(dir);
        });
        ['pointerup', 'pointercancel', 'pointerleave', 'lostpointercapture'].forEach(function (name) {
            button.addEventListener(name, function (event) {
                event.preventDefault();
                stopAll();
            });
        });
    }

    document.querySelectorAll('[data-dir]').forEach(function (button) {
        holdButton(button, button.dataset.dir);
    });
    document.getElementById('stopPad').addEventListener('click', stopAll);
    document.getElementById('estop').addEventListener('click', stopAll);

    speedEl.addEventListener('input', function () {
        speed = parseFloat(speedEl.value);
        speedValueEl.textContent = speed.toFixed(2) + ' m/s';
    });

    async function requestWakeLock() {
        try {
            if ('wakeLock' in navigator && wakeLock === null) {
                wakeLock = await navigator.wakeLock.request('screen');
                wakeLock.addEventListener('release', function () { wakeLock = null; });
            }
        } catch (error) {
            // Trình duyệt không hỗ trợ hoặc bị từ chối: không sao.
        }
    }
    document.addEventListener('pointerdown', requestWakeLock, { once: true });

    window.addEventListener('blur', stopAll);
    document.addEventListener('visibilitychange', function () {
        if (document.hidden) stopAll();
    });
    window.addEventListener('resize', resizeChart);
    resizeChart();
    connectTelemetry();
</script>
</body>
</html>
"""


def _response_headers(extra=None):
    headers = dict(SECURITY_HEADERS)
    if extra:
        headers.update(extra)
    return headers


class RobotBridge(object):
    """Kết nối TCP tới ESP, gửi lệnh và đọc telemetry trên cùng socket.

    - `send()` thread-safe, dùng lại socket.
    - Reader thread tự nối lại và cập nhật snapshot mới nhất cho SSE.
    """

    def __init__(self, host, port, connect_timeout=1.0, retry_delay=0.75):
        self._host = str(host)
        self._port = int(port)
        self._connect_timeout = float(connect_timeout)
        self._retry_delay = float(retry_delay)
        self._socket = None
        self._socket_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._thread = None
        self._stop_event = threading.Event()
        self._telemetry = None
        self._telemetry_monotonic = 0.0
        self._connected = False
        self._error = ""
        self._seq = 0
        self._received = 0
        self._buffer = bytearray()

    def set_endpoint(self, host, port):
        host = str(host)
        port = int(port)
        with self._socket_lock:
            changed = host != self._host or port != self._port
            self._host = host
            self._port = port
            sock = self._socket
            if changed:
                self._socket = None
        if changed and sock is not None:
            self._close_socket(sock)
        if changed:
            self._set_link(False, "Đã đổi địa chỉ ESP")

    def start(self):
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._thread = threading.Thread(
            target=self._reader_loop, name="robot-web-bridge", daemon=True
        )
        self._thread.start()

    def stop(self):
        self._stop_event.set()
        with self._socket_lock:
            sock = self._socket
            self._socket = None
        if sock is not None:
            self._close_socket(sock)
        self._set_link(False, "Đã dừng")
        thread = self._thread
        if thread is not None:
            thread.join(timeout=1.5)
            self._thread = None

    def send(self, cmd):
        """Gửi 1 dòng lệnh tới ESP; trả về (ok, error)."""
        sock = self._ensure_socket()
        if sock is None:
            return False, self._error
        with self._socket_lock:
            if self._socket is not sock:
                sock = None
        if sock is None:
            return False, "Mất kết nối ESP"
        try:
            sock.sendall((cmd + "\n").encode("ascii"))
            return True, ""
        except OSError as exc:
            self._drop_socket(sock, str(exc))
            return False, str(exc)

    def snapshot(self):
        with self._state_lock:
            telemetry = self._telemetry
            age_ms = None
            if telemetry is not None:
                age_ms = int(max(0.0, time.monotonic() - self._telemetry_monotonic) * 1000.0)
            return {
                "seq": self._seq,
                "connected": self._connected,
                "error": self._error,
                "endpoint": "%s:%d" % (self._host, self._port),
                "age_ms": age_ms,
                "received": self._received,
                "telemetry": None
                if telemetry is None
                else {
                    "t_ms": telemetry.t_ms,
                    "rpm_actual": list(telemetry.rpm_actual),
                    "rpm_setpoint": list(telemetry.rpm_setpoint),
                },
            }

    def _set_link(self, connected, error=""):
        with self._state_lock:
            changed = (
                self._connected != bool(connected)
                or self._error != str(error)
            )
            self._connected = bool(connected)
            self._error = str(error)
            if changed:
                self._seq += 1

    def _update_telemetry(self, telemetry):
        with self._state_lock:
            self._telemetry = telemetry
            self._telemetry_monotonic = time.monotonic()
            self._seq += 1
            self._received += 1

    def _connect(self):
        sock = socket.create_connection(
            (self._host, self._port), timeout=self._connect_timeout
        )
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
        sock.settimeout(0.25)
        return sock

    def _ensure_socket(self):
        with self._socket_lock:
            if self._socket is not None:
                return self._socket
            if self._stop_event.is_set():
                return None
            try:
                self._socket = self._connect()
            except OSError as exc:
                self._set_link(False, str(exc))
                return None
            self._set_link(True, "")
            return self._socket

    def _drop_socket(self, sock, error):
        with self._socket_lock:
            if self._socket is not sock:
                return False
            self._socket = None
            self._close_socket(sock)
        self._set_link(False, error)
        return True

    @staticmethod
    def _close_socket(sock):
        try:
            sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        try:
            sock.close()
        except OSError:
            pass

    def _reader_loop(self):
        while not self._stop_event.is_set():
            sock = self._ensure_socket()
            if sock is None:
                self._stop_event.wait(self._retry_delay)
                continue
            try:
                chunk = sock.recv(4096)
            except socket.timeout:
                continue
            except OSError as exc:
                self._drop_socket(sock, str(exc))
                self._stop_event.wait(self._retry_delay)
                continue
            if not chunk:
                self._drop_socket(sock, "ESP8266 đóng kết nối")
                self._stop_event.wait(self._retry_delay)
                continue
            self._consume(chunk)

    def _consume(self, chunk):
        self._buffer.extend(chunk)
        while b"\n" in self._buffer:
            raw, _, rest = self._buffer.partition(b"\n")
            self._buffer = bytearray(rest)
            self._handle_line(raw)
        if len(self._buffer) > 8192:
            self._buffer.clear()

    def _handle_line(self, raw):
        line = raw.decode("ascii", "ignore").strip()
        if not line:
            return
        telemetry = parse_telemetry(line)
        if telemetry is not None:
            self._update_telemetry(telemetry)
        elif line == "PONG":
            self._set_link(True, "")


_BRIDGE = RobotBridge(ESP_HOST, ESP_PORT)


def robot_send(cmd):
    """Gửi 1 dòng lệnh tới ESP qua cầu nối dùng lại."""
    return _BRIDGE.send(cmd)


class RobotWebHandler(BaseHTTPRequestHandler):
    server_version = "RobotWeb/1.0"
    timeout = 10  # tránh treo thread khi client mở kết nối rồi im lặng

    def _respond(self, code, body=b"", content_type="text/plain; charset=utf-8", extra=None):
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        for name, value in _response_headers(extra).items():
            self.send_header(name, value)
        self.end_headers()
        if body and self.command != "HEAD":
            self.wfile.write(body)

    def _stream_events(self):
        global _SSE_CLIENTS
        with _SSE_LOCK:
            if _SSE_CLIENTS >= MAX_SSE_CLIENTS:
                self._respond(503, b"Too Many SSE Clients", extra={"Retry-After": "2"})
                return
            _SSE_CLIENTS += 1
        try:
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream; charset=utf-8")
            self.send_header("Connection", "close")
            self.send_header("X-Accel-Buffering", "no")
            for name, value in _response_headers().items():
                self.send_header(name, value)
            self.end_headers()
            self.wfile.write(b"retry: 1000\n\n")
            self.wfile.flush()

            last_sent = 0.0
            while True:
                now = time.monotonic()
                if now - last_sent >= 0.1:
                    snapshot = _BRIDGE.snapshot()
                    payload = json.dumps(snapshot, separators=(",", ":")).encode("utf-8")
                    self.wfile.write(b"data: " + payload + b"\n\n")
                    self.wfile.flush()
                    last_sent = now
                time.sleep(0.05)
        except (BrokenPipeError, ConnectionResetError, OSError, ValueError):
            pass
        finally:
            with _SSE_LOCK:
                _SSE_CLIENTS -= 1

    def _cookie_token(self):
        raw = self.headers.get("Cookie", "")
        for part in raw.split(";"):
            name, _, value = part.strip().partition("=")
            if name == COOKIE_NAME:
                return unquote(value)
        return ""

    def _token_candidate(self, parsed):
        header = self.headers.get("X-Robot-Token", "")
        if header:
            return header
        params = parse_qs(parsed.query)
        if "token" in params:
            return params["token"][0]
        return self._cookie_token()

    def _authorized(self, parsed):
        return token_matches(self._token_candidate(parsed))

    def do_GET(self):
        parsed = urlparse(self.path)
        if parsed.path == "/":
            if not self._authorized(parsed):
                self._respond(401, b"Unauthorized: them ?token=<ROBOT_WEB_TOKEN>")
                return
            # Token trên URL chỉ dùng một lần: đổi thành cookie HttpOnly rồi
            # chuyển hướng để token không nằm trong history/Referer.
            params = parse_qs(parsed.query)
            if WEB_TOKEN and "token" in params:
                cookie = "%s=%s; HttpOnly; SameSite=Strict; Path=/" % (
                    COOKIE_NAME,
                    quote(WEB_TOKEN, safe=""),
                )
                self._respond(303, b"", extra={"Location": "/", "Set-Cookie": cookie})
                return
            self._respond(200, HTML_PAGE.encode("utf-8"), "text/html; charset=utf-8")
            return

        if parsed.path == "/events":
            if not self._authorized(parsed):
                self._respond(401, b"Unauthorized")
                return
            if not origin_matches(self.headers.get("Origin"), self.headers.get("Host")):
                self._respond(403, b"Forbidden origin")
                return
            self._stream_events()
            return

        if parsed.path == "/cmd":
            self._respond(405, b"Method Not Allowed: use POST", extra={"Allow": "POST"})
            return

        self._respond(404, b"Not found")

    def do_POST(self):
        parsed = urlparse(self.path)
        if parsed.path != "/cmd":
            self._respond(404, b"Not found")
            return
        if not self._authorized(parsed):
            self._respond(401, b"Unauthorized")
            return
        if not origin_matches(self.headers.get("Origin"), self.headers.get("Host")):
            self._respond(403, b"Forbidden origin")
            return
        content_type = self.headers.get("Content-Type", "")
        if not content_type.startswith("application/x-www-form-urlencoded"):
            self._respond(415, b"Unsupported Media Type")
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
        except ValueError:
            length = 0
        if length <= 0 or length > MAX_BODY_BYTES:
            self._respond(400, b"Invalid body length")
            return

        client = self.client_address[0]
        if not _RATE_LIMITER.allow(client):
            self._respond(429, b"Too Many Requests", extra={"Retry-After": "1"})
            return

        raw = self.rfile.read(length).decode("utf-8", "replace")
        params = parse_qs(raw)
        cmd = params.get("c", [""])[0].strip()
        if not validate_command(cmd):
            self._respond(400, b"Invalid command")
            return

        ok, error = robot_send(cmd)
        if ok:
            self._respond(200, b"OK")
        else:
            self._respond(502, error.encode("utf-8", "replace"))

    def log_message(self, format, *args):
        pass  # Tắt log HTTP để gọn terminal


def parse_args():
    parser = argparse.ArgumentParser(description="Web server điều khiển robot qua ESP8266")
    parser.add_argument("--host", default=ESP_HOST, help="IP của ESP8266 (mặc định %s)" % ESP_HOST)
    parser.add_argument("--port", type=int, default=ESP_PORT, help="TCP port của ESP8266 (mặc định %d)" % ESP_PORT)
    parser.add_argument("--listen", type=int, default=8000, help="port HTTP của web server (mặc định 8000)")
    parser.add_argument(
        "--bind",
        default="127.0.0.1",
        help="địa chỉ HTTP lắng nghe (mặc định 127.0.0.1; dùng 0.0.0.0 cho điện thoại)",
    )
    parser.add_argument(
        "--insecure",
        action="store_true",
        help="cho phép bind ra LAN mà không đặt ROBOT_WEB_TOKEN (không khuyến nghị)",
    )
    return parser.parse_args()


def main():
    global ESP_HOST, ESP_PORT
    args = parse_args()
    ESP_HOST = args.host
    ESP_PORT = args.port
    bind = args.bind

    if bind not in ("127.0.0.1", "localhost", "::1") and not WEB_TOKEN and not args.insecure:
        raise SystemExit(
            "Từ chối bind ra LAN khi chưa đặt ROBOT_WEB_TOKEN.\n"
            "Đặt token: export ROBOT_WEB_TOKEN=<chuỗi bí mật>\n"
            "Hoặc dùng --insecure nếu bạn thật sự chấp nhận rủi ro."
        )

    print("Web server: http://%s:%d" % (bind, args.listen))
    print("ESP8266   : %s:%d" % (ESP_HOST, ESP_PORT))
    if not WEB_TOKEN:
        print("Cảnh báo: chưa đặt ROBOT_WEB_TOKEN → bất kỳ ai truy cập được đều điều khiển robot.")
    if bind not in ("127.0.0.1", "localhost", "::1"):
        print("LAN       : mở http://<IP_máy_tính>:%d/?token=<ROBOT_WEB_TOKEN>" % args.listen)

    _BRIDGE.set_endpoint(ESP_HOST, ESP_PORT)
    _BRIDGE.start()
    server = ThreadingHTTPServer((bind, args.listen), RobotWebHandler)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        robot_send("STOP")
        _BRIDGE.stop()
        server.server_close()


if __name__ == "__main__":
    main()
