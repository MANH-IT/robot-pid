import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
HARNESS = ROOT / "host" / "tests" / "firmware_harness"
OLD_PROTOCOL_REF = "418e80f"
INCLUDES = [
    "-I" + str(HARNESS),
    "-I" + str(ROOT / "firmware" / "src"),
    "-I" + str(ROOT / "firmware" / "include"),
]
FLAGS = ["-std=c99", "-Wall", "-Wextra", "-Werror"]
CXX_FLAGS = ["-std=c++17", "-Wall", "-Wextra", "-Werror"]


def _build_and_run(tmp_path, name, sources):
    binary = tmp_path / name
    command = ["gcc"] + FLAGS + INCLUDES + [str(source) for source in sources]
    command += ["-lm", "-o", str(binary)]
    compiled = subprocess.run(command, cwd=ROOT, capture_output=True, text=True)
    assert compiled.returncode == 0, compiled.stderr
    result = subprocess.run([str(binary)], cwd=ROOT, capture_output=True, text=True)
    assert result.returncode == 0, result.stdout + result.stderr
    assert name.upper().replace("_", "_") + "_OK" in result.stdout, result.stdout


def _build_cpp(tmp_path, name, sources, flags=None):
    binary = tmp_path / name
    command = ["g++"] + CXX_FLAGS + INCLUDES + list(flags or []) + [str(source) for source in sources]
    command += ["-o", str(binary)]
    compiled = subprocess.run(command, cwd=ROOT, capture_output=True, text=True)
    assert compiled.returncode == 0, compiled.stderr + compiled.stdout
    return binary


def test_control_logic_harness(tmp_path):
    _build_and_run(
        tmp_path,
        "control_harness",
        [
            HARNESS / "hal_stub.c",
            ROOT / "firmware" / "src" / "control.c",
            HARNESS / "control_main.c",
        ],
    )


def test_protocol_logic_harness(tmp_path):
    _build_and_run(
        tmp_path,
        "protocol_harness",
        [
            HARNESS / "hal_stub.c",
            ROOT / "firmware" / "src" / "protocol.c",
            HARNESS / "protocol_main.c",
        ],
    )


def test_old_firmware_ignores_frst_and_f_events(tmp_path):
    old_source = tmp_path / "old_protocol.c"
    shown = subprocess.run(
        ["git", "show", OLD_PROTOCOL_REF + ":firmware/src/protocol.c"],
        cwd=ROOT,
        capture_output=True,
        text=True,
    )
    assert shown.returncode == 0, shown.stderr
    old_source.write_text(shown.stdout, encoding="utf-8")
    _build_and_run(
        tmp_path,
        "old_protocol_harness",
        [
            HARNESS / "hal_stub.c",
            old_source,
            HARNESS / "protocol_old_main.c",
        ],
    )


def test_encoder_logic_harness(tmp_path):
    _build_and_run(
        tmp_path,
        "encoder_harness",
        [
            HARNESS / "hal_stub.c",
            ROOT / "firmware" / "src" / "encoder.c",
            HARNESS / "encoder_main.c",
        ],
    )


def test_motor_logic_harness(tmp_path):
    _build_and_run(
        tmp_path,
        "motor_harness",
        [
            HARNESS / "hal_stub.c",
            ROOT / "firmware" / "src" / "motor.c",
            HARNESS / "motor_main.c",
        ],
    )


def test_pid_logic_harness(tmp_path):
    _build_and_run(
        tmp_path,
        "pid_harness",
        [
            ROOT / "firmware" / "src" / "pid.c",
            HARNESS / "pid_main.c",
        ],
    )


def test_tcp_bridge_logic_harness(tmp_path):
    binary = _build_cpp(
        tmp_path,
        "tcp_logic_harness",
        [HARNESS / "tcp_logic_main.cpp"],
        ["-DTCP_LOGIC_TEST"],
    )
    cases = [
        "queue_reset",
        "queue_lifecycle",
        "partial_write",
        "write_zero_retry",
        "socket_closed",
        "retry_reset",
        "reconnect",
        "prepare_session",
        "drop_data_frames",
        "auth_reply_session",
        "compaction_sequence",
        "compaction_wrap",
        "compaction_metadata",
        "compaction_empty",
        "compaction_all_logs",
        "compaction_all_telemetry",
        "compaction_full",
        "disconnect_log",
        "queue_bounds",
    ]
    for case in cases:
        result = subprocess.run([str(binary), case], cwd=ROOT, capture_output=True, text=True)
        assert result.returncode == 0, "%s\n%s\n%s" % (case, result.stdout, result.stderr)
        assert "FAIL" not in result.stdout + result.stderr, "%s\n%s\n%s" % (
            case,
            result.stdout,
            result.stderr,
        )
