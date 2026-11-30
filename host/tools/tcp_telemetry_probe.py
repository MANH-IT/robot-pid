import argparse
import os
import socket
import sys
import time

HOST_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if HOST_DIR not in sys.path:
    sys.path.insert(0, HOST_DIR)

from robot_host.protocol import parse_telemetry

DEFAULT_HOST = "172.20.10.10"
DEFAULT_PORT = 8080
DEFAULT_DURATION = 60.0
CONNECT_TIMEOUT = 1.0
AUTH_TIMEOUT = 1.0
RECV_TIMEOUT = 1.0
RECV_SIZE = 4096
MAX_BUFFER = 4096


def _port(value):
    try:
        number = int(value)
    except (TypeError, ValueError):
        raise argparse.ArgumentTypeError("port must be an integer")
    if number < 1 or number > 65535:
        raise argparse.ArgumentTypeError("port must be in [1, 65535]")
    return number


def _duration(value):
    try:
        number = float(value)
    except (TypeError, ValueError):
        raise argparse.ArgumentTypeError("duration must be a number")
    if number <= 0.0:
        raise argparse.ArgumentTypeError("duration must be greater than zero")
    return number


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description="Connect to ESP8266, authenticate, and receive telemetry only"
    )
    parser.add_argument("--host", default=DEFAULT_HOST, help="ESP8266 IP address")
    parser.add_argument("--port", type=_port, default=DEFAULT_PORT, help="TCP port")
    parser.add_argument(
        "--duration", type=_duration, default=DEFAULT_DURATION, help="run time in seconds"
    )
    return parser.parse_args(argv)


def _default_socket_factory(address, timeout):
    return socket.create_connection(address, timeout=timeout)


def _format_summary(result):
    gaps = result["gaps"]
    first = "n/a" if result["first_frame_at"] is None else "%.3f" % result["first_frame_at"]
    last = "n/a" if result["last_frame_at"] is None else "%.3f" % result["last_frame_at"]
    if gaps:
        gap_text = "min=%.3f avg=%.3f max=%.3f" % (
            min(gaps),
            sum(gaps) / len(gaps),
            max(gaps),
        )
    else:
        gap_text = "min=n/a avg=n/a max=n/a"
    return (
        "[PROBE] done frames=%d first=%ss last=%ss gaps=%s timeouts=%d "
        "ignored_lines=%d errors=%s interrupted=%s elapsed=%.3fs"
        % (
            result["frames"],
            first,
            last,
            gap_text,
            result["timeouts"],
            result["ignored_lines"],
            ",".join(result["errors"]) or "-",
            "yes" if result["interrupted"] else "no",
            result["elapsed"],
        )
    )


def _wait_for_auth(sock, deadline, clock, result, output):
    buffer = b""
    while clock() < deadline:
        remaining = deadline - clock()
        sock.settimeout(max(0.0, min(RECV_TIMEOUT, remaining)))
        try:
            chunk = sock.recv(RECV_SIZE)
        except socket.timeout:
            result["timeouts"] += 1
            continue
        except OSError:
            result["errors"].append("recv_error_during_auth")
            output("[PROBE] receive error during AUTH")
            return False
        if not chunk:
            result["errors"].append("eof_during_auth")
            output("[PROBE] EOF during AUTH")
            return False
        buffer += chunk
        while b"\n" in buffer:
            raw, buffer = buffer.split(b"\n", 1)
            line = raw.decode("ascii", "ignore").strip()
            if line == "AUTH,OK":
                output("[PROBE] AUTH OK")
                return True
            if line == "AUTH,ERR":
                result["errors"].append("auth_rejected")
                output("[PROBE] AUTH rejected")
                return False
        buffer = buffer[-MAX_BUFFER:]
    result["errors"].append("auth_timeout")
    output("[PROBE] AUTH timeout")
    return False


def _receive_telemetry(sock, deadline, start, clock, result):
    buffer = b""
    while clock() < deadline:
        remaining = deadline - clock()
        sock.settimeout(max(0.0, min(RECV_TIMEOUT, remaining)))
        try:
            chunk = sock.recv(RECV_SIZE)
        except socket.timeout:
            result["timeouts"] += 1
            continue
        except OSError:
            result["errors"].append("recv_error")
            return
        if not chunk:
            result["errors"].append("eof")
            return
        buffer += chunk
        while b"\n" in buffer:
            raw, buffer = buffer.split(b"\n", 1)
            telemetry = parse_telemetry(raw.decode("ascii", "ignore"))
            if telemetry is None:
                result["ignored_lines"] += 1
                continue
            now = clock() - start
            result["frames"] += 1
            if result["first_frame_at"] is None:
                result["first_frame_at"] = now
            else:
                result["gaps"].append(now - result["last_frame_at"])
            result["last_frame_at"] = now
        buffer = buffer[-MAX_BUFFER:]


def run_probe(host, port, token, duration, socket_factory=None, clock=None, output=None):
    clock = clock or time.monotonic
    output = output or print
    socket_factory = socket_factory or _default_socket_factory
    start = clock()
    result = {
        "auth_ok": False,
        "frames": 0,
        "first_frame_at": None,
        "last_frame_at": None,
        "gaps": [],
        "timeouts": 0,
        "ignored_lines": 0,
        "errors": [],
        "interrupted": False,
        "elapsed": 0.0,
    }

    if not token or "\r" in token or "\n" in token:
        result["errors"].append("invalid_token")
        output("[PROBE] ROBOT_CONTROL_TOKEN missing or invalid")
        result["elapsed"] = clock() - start
        output(_format_summary(result))
        return result

    deadline = start + float(duration)
    sock = None
    try:
        try:
            sock = socket_factory((str(host), int(port)), CONNECT_TIMEOUT)
        except OSError:
            result["errors"].append("connect_failed")
            output("[PROBE] connect failed")
        if sock is not None:
            sock.settimeout(CONNECT_TIMEOUT)
            try:
                sock.sendall(("AUTH," + str(token) + "\n").encode("ascii"))
            except OSError:
                result["errors"].append("send_failed")
                output("[PROBE] AUTH send failed")
            else:
                auth_deadline = min(deadline, clock() + AUTH_TIMEOUT)
                if _wait_for_auth(sock, auth_deadline, clock, result, output):
                    result["auth_ok"] = True
                    _receive_telemetry(sock, deadline, start, clock, result)
    except KeyboardInterrupt:
        result["interrupted"] = True
        output("[PROBE] interrupted")
    finally:
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except Exception:
                pass
            try:
                sock.close()
            except Exception:
                pass
        result["elapsed"] = clock() - start
        output(_format_summary(result))
    return result


def main(argv=None, output=None):
    args = parse_args(argv)
    token = os.environ.get("ROBOT_CONTROL_TOKEN", "")
    result = run_probe(args.host, args.port, token, args.duration, output=output)
    if "invalid_token" in result["errors"]:
        return 2
    if result["auth_ok"] and not result["errors"]:
        return 0
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
