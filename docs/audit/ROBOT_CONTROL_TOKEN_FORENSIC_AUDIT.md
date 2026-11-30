# ROBOT_CONTROL_TOKEN Forensic Audit

- Date: 2026-11-25T14:26:46+07:00
- Scope: `D:\Robot-PID` (workspace `/mnt/d/Robot-PID`)
- Mode: **READ-ONLY DISCOVERY**. No source/config/firmware/env/git remediation performed.

## 1. Executive Summary

- **FOUND: YES** (token-like value present in local ESP8266 build artifact; value redacted).
- **SOURCE:** `esp8266/.pio/build/nodemcuv2/firmware.bin` (and same string present in `firmware.elf`), both under gitignored `esp8266/.pio/`.
- **STATUS:** Possibly valid / Unknown. The artifact contains a string with allowed token format adjacent to ESP8266 AUTH strings, but it has **not** been validated against the currently flashed ESP8266 device or any Host environment.
- **MATCHES_HOST:** UNKNOWN (no Host env/config file contains the token; `ROBOT_CONTROL_TOKEN` env is empty in inspected Windows User/Machine/Process scopes).
- **MATCHES_ESP8266:** UNKNOWN for running device; **YES for local build artifact** (`firmware.bin`/`firmware.elf` contains embedded token-related AUTH logic and a candidate token string).

Root cause of reported error `ValueError: Thiếu ROBOT_CONTROL_TOKEN hợp lệ cho ESP8266` is **Host-side missing/invalid token input**: `TcpLink._connect()` rejects empty/newline token before sending `AUTH,<token>`. It does **not** prove the ESP8266 has no token; it proves the Host process did not receive a valid token.

## 2. Repository Structure

Relevant areas inspected:

| Area | Purpose | Token relevance |
|---|---|---|
| `host/` | Python host, GUI/monitor, TCP/serial links | Reads token from CLI/env, sends TCP AUTH |
| `esp8266/` | ESP8266 PlatformIO bridge firmware | Build-time token define, TCP AUTH validation, TCP->UART whitelist |
| `firmware/` | STM32 control firmware | No ROBOT_CONTROL_TOKEN/auth logic found |
| `docs/` | Project docs | Documents token env var and build/inject procedure |
| `.vscode/` | VS Code config | Not present |
| `.gitignore` | Ignore rules | Ignores `esp8266/.pio/`, `esp8266/src/secrets.h` |

Key files:

- `host/main.py` - CLI `--tcp-token`, default env `ROBOT_CONTROL_TOKEN`.
- `host/robot_host/config.py` - `tcp_token` default from `os.environ.get("ROBOT_CONTROL_TOKEN", "")`.
- `host/robot_host/tcp_link.py` - validates token, sends `AUTH,<token>\n`, waits for `AUTH,OK`.
- `esp8266/check_control_token.py` - pre-build validation of `ROBOT_CONTROL_TOKEN`.
- `esp8266/platformio.ini` - injects `-DROBOT_CONTROL_TOKEN=\"${sysenv.ROBOT_CONTROL_TOKEN}\"`.
- `esp8266/src/main.cpp` - compile-time token fallback, `tcp_auth_line_ok`, TCP command whitelist.
- `esp8266/src/secrets.h` - WiFi credentials only; gitignored; no token define.
- `esp8266/src/secrets.example.h` - WiFi placeholders only.

## 3. Token Configuration Trace

### 3.1 Host Python

- `host/main.py:44-47` defines `--tcp-token` default `None`, help "mặc định lấy env ROBOT_CONTROL_TOKEN". **VERIFIED_FROM_SOURCE**
- `host/main.py:148` passes `tcp_token=args.tcp_token` into `RobotConfig`. **VERIFIED_FROM_SOURCE**
- `host/robot_host/config.py:56-57`: `token = os.environ.get("ROBOT_CONTROL_TOKEN", "") if tcp_token is None else tcp_token`; `self.tcp_token = "" if token is None else str(token)`. **VERIFIED_FROM_SOURCE**
- `host/robot_host/tcp_link.py:240-242`: rejects when token empty or contains CR/LF with `ValueError("Thiếu ROBOT_CONTROL_TOKEN hợp lệ cho ESP8266")`. This matches reported symptom. **VERIFIED_FROM_SOURCE**
- `host/tools/tcp_telemetry_probe.py:221` reads `os.environ.get("ROBOT_CONTROL_TOKEN","")`; logs missing/invalid but does not print token. **VERIFIED_FROM_SOURCE**

### 3.2 ESP8266

- `esp8266/check_control_token.py:8-15` requires env `ROBOT_CONTROL_TOKEN`, length 1-122, chars `[A-Za-z0-9._~-]`; exits build on failure. **VERIFIED_FROM_SOURCE**
- `esp8266/platformio.ini:11-18,33` injects build flag `-DROBOT_CONTROL_TOKEN=\"${sysenv.ROBOT_CONTROL_TOKEN}\"` for normal and debug_usb envs; comment states token not stored in repo. **VERIFIED_FROM_SOURCE**
- `esp8266/src/main.cpp:229-231` fallback `#ifndef ROBOT_CONTROL_TOKEN` -> `#define ROBOT_CONTROL_TOKEN ""`. **VERIFIED_FROM_SOURCE**
- `esp8266/src/main.cpp:585-599` `tcp_auth_line_ok` compares `AUTH,<token>` exact length/content against compiled-in `ROBOT_CONTROL_TOKEN`; empty token means reject. **VERIFIED_FROM_SOURCE**
- `esp8266/src/main.cpp:601-619` whitelist allows only control prefixes after auth (`V, R, STOP, FRST, PING, P, D, M,` and lowercase variants). **VERIFIED_FROM_SOURCE**
- `esp8266/src/main.cpp:630-686` TCP consume: before auth, expects AUTH line; on success sends `AUTH,OK`; on fail sends `AUTH,ERR`, flushes, drops client. After auth, forwards allowed commands to STM32 UART. **VERIFIED_FROM_SOURCE**

### 3.3 STM32

- No `ROBOT_CONTROL_TOKEN`/AUTH token handling found in `firmware/`. STM32 receives UART commands after ESP bridge; token is ESP8266-host boundary only. **VERIFIED_FROM_SOURCE** (grep/code inspection)

## 4. Host Python Authentication Flow

1. User runs `python main.py --tcp 172.20.10.10:8080` (or GUI/discover). `main.py` builds `RobotConfig` with `tcp_token=args.tcp_token`. **VERIFIED_FROM_SOURCE**
2. `RobotConfig` resolves token: CLI arg if provided, else `ROBOT_CONTROL_TOKEN` env, else empty string. **VERIFIED_FROM_SOURCE**
3. `TcpLink._connect()` checks token is present and has no `\r`/`\n`; otherwise raises `ValueError("Thiếu ROBOT_CONTROL_TOKEN hợp lệ cho ESP8266")`. **VERIFIED_FROM_SOURCE**
4. On valid token, TcpLink opens TCP socket to ESP, sends `AUTH,<token>\n`, waits up to 1s for line `AUTH,OK`; `AUTH,ERR` => `PermissionError`; timeout/close => error. **VERIFIED_FROM_SOURCE**
5. Reader thread only accepts telemetry lines and protocol responses after connection established; writer sends control commands periodically. **VERIFIED_FROM_SOURCE**

## 5. ESP8266 Authentication Flow

1. ESP accepts TCP client on port 8080, resets session/auth state. **VERIFIED_FROM_SOURCE**
2. It reads line-oriented TCP input (`\n`, ignores `\r`). **VERIFIED_FROM_SOURCE**
3. Before `tcp_authenticated`, it checks line with `tcp_auth_line_ok`: must be exactly `AUTH,` + compiled `ROBOT_CONTROL_TOKEN`, and compiled token must not be empty. **VERIFIED_FROM_SOURCE**
4. Success: sets authenticated, logs `[TCP] Client authenticated`, queues `AUTH,OK`. **VERIFIED_FROM_SOURCE**
5. Failure: increments reject counter, queues `AUTH,ERR`, flushes, drops client. **VERIFIED_FROM_SOURCE**
6. After auth: only whitelisted command lines are forwarded to STM32 UART; others counted/rejected. **VERIFIED_FROM_SOURCE**
7. UART->TCP forwarding only allows telemetry/event lines beginning `T`, `V`, `F`, or `PONG` and only when authenticated. **VERIFIED_FROM_SOURCE**

### Protocol shape

- Request: `AUTH,<token>\n` (ASCII line, token chars `[A-Za-z0-9._~-]`, 1-122 chars by build script). **VERIFIED_FROM_SOURCE/CONFIG**
- Success response: `AUTH,OK\n`. **VERIFIED_FROM_SOURCE**
- Failure response: `AUTH,ERR\n` then disconnect. **VERIFIED_FROM_SOURCE**

## 6. Git History Investigation

- `git status --short` shows working-tree modifications/untracked files; no remediation performed. **VERIFIED_FROM_ENVIRONMENT**
- `git log --all -S 'ROBOT_CONTROL_TOKEN'` found no commits adding literal token assignments; hits are env/placeholder/code references. **VERIFIED_FROM_GIT**
- `git log --all --full-history` for `esp8266/src/secrets.h` returned no history; file exists locally and is gitignored. **VERIFIED_FROM_GIT/CONFIG**
- No deleted `.env`/token/secret files found by name-pattern history search. **VERIFIED_FROM_GIT**
- No `.vscode/launch.json` or tasks present. **VERIFIED_FROM_ENVIRONMENT**
- No `.env*`, `*.bat`, `*.ps1`, `*.cmd` token config files found in repo. **VERIFIED_FROM_ENVIRONMENT**

## 7. Windows Environment Investigation

- Inspected Windows env vars via `powershell.exe` for `ROBOT_CONTROL_TOKEN`, `AUTH_TOKEN`, `CONTROL_TOKEN`, `ESP8266_TOKEN` in User/Machine/Process scopes: all **EMPTY**. **VERIFIED_FROM_ENVIRONMENT**
- WSL process env had no matching token vars. **VERIFIED_FROM_ENVIRONMENT**
- User-profile script scan found common shell/config locations but no project token config evidence; no token value read/reported. **VERIFIED_FROM_ENVIRONMENT** (limited by permissions/noise; not exhaustive of all user files)

## 8. Evidence Matrix

| Evidence | Source | Finding | Classification | Notes |
|---|---|---|---|---|
| Host token resolution | `host/robot_host/config.py:56-57` | CLI arg or `ROBOT_CONTROL_TOKEN` env | VERIFIED_FROM_SOURCE | Empty string when missing |
| Host TCP auth guard | `host/robot_host/tcp_link.py:240-285` | Rejects missing/newline token; sends `AUTH,<token>\n`; expects `AUTH,OK` | VERIFIED_FROM_SOURCE | Matches reported error text |
| CLI arg | `host/main.py:44-47,148` | `--tcp-token` available | VERIFIED_FROM_SOURCE | Not used in reported command |
| ESP build guard | `esp8266/check_control_token.py` | Build requires token env, 1-122 allowed chars | VERIFIED_FROM_SOURCE | Prevents empty build-time token |
| ESP build inject | `esp8266/platformio.ini` | `-DROBOT_CONTROL_TOKEN=\"${sysenv.ROBOT_CONTROL_TOKEN}\"` | VERIFIED_FROM_CONFIG | Token not stored in repo |
| ESP auth compare | `esp8266/src/main.cpp:585-686` | Compares exact `AUTH,<compiled token>` | VERIFIED_FROM_SOURCE | Empty compiled token rejected |
| ESP command whitelist | `esp8266/src/main.cpp:601-619` | Only V/R/STOP/FRST/PING/P/D/M after auth | VERIFIED_FROM_SOURCE | Limits post-auth UART commands |
| Git history | git log/search | No literal token value committed found | VERIFIED_FROM_GIT | Name/placeholder refs exist |
| Windows env | PowerShell env query | Target token vars empty in User/Machine/Process | VERIFIED_FROM_ENVIRONMENT | Current machine state only |
| `secrets.h` | `esp8266/src/secrets.h` | WiFi creds only, no token | VERIFIED_FROM_CONFIG | Gitignored |
| Local ESP build artifact | `esp8266/.pio/build/nodemcuv2/firmware.bin`, `.elf` | Contains AUTH strings and a token-format candidate string | VERIFIED_FROM_CONFIG | Gitignored; redacted; not validated against device |
| Build artifact freshness | file timestamps | bin 2026-11-22 10:14:58 +0700, elf 10:14:56 +0700 | VERIFIED_FROM_ENVIRONMENT | May predate current source changes |
| STM32 involvement | `firmware/` grep | No token/auth logic | VERIFIED_FROM_SOURCE | STM32 unaffected by token recovery |

## 9. Root Cause

**Immediate runtime cause (confirmed):** Host process has no valid `ROBOT_CONTROL_TOKEN` / `--tcp-token`, so `TcpLink` raises before TCP AUTH handshake. **VERIFIED_FROM_SOURCE + VERIFIED_FROM_ENVIRONMENT**

**Why token missing is plausible:** project policy keeps token out of repo and injects at ESP build time from environment; Windows env vars currently empty. **VERIFIED_FROM_SOURCE/CONFIG/ENVIRONMENT**

**Not established:** that the flashed ESP8266 lacks token, or that old token is unrecoverable from outside this repo/device. **UNKNOWN**

## 10. Recovery Options

### Phương án A — Recover token cũ (READ-ONLY assessment; no action taken)

Feasibility: **POSSIBLY FEASIBLE, UNVERIFIED**.

Evidence supporting possibility:
- Local gitignored ESP8266 build artifact `esp8266/.pio/build/nodemcuv2/firmware.bin` contains a token-format string adjacent to AUTH logic. **VERIFIED_FROM_CONFIG** (value redacted)
- Artifact timestamp is 2026-11-22, before recent working-tree changes; it may correspond to firmware previously built on this machine. **VERIFIED_FROM_ENVIRONMENT**

Blockers / cautions:
- Cannot confirm artifact matches currently flashed ESP8266 without approved device read/verification procedure. **UNKNOWN**
- Cannot confirm artifact token matches Host expectation except by format and artifact context. **UNKNOWN**
- Extracting/using the value requires explicit user approval because it is sensitive; this audit does not expose it.

If you approve a controlled recovery step, safest read-only next step is: verify whether the local build artifact was the image flashed to the ESP8266 (build metadata, upload logs outside repo, or device-side verification by approved method). Do **not** rebuild/flash.

### Phương án B — Rotate token (NOT EXECUTED; requires approval)

Only if A cannot be validated. Rotation affects Host config and ESP8266 firmware build/flash; **STM32 firmware and UART2 STM32↔ESP8266 protocol should be unaffected** because AUTH is only Host↔ESP8266 TCP boundary. **INFERRED from source boundaries**

Required components to update on rotation:

1. **ESP8266 firmware build env** - supply new `ROBOT_CONTROL_TOKEN` at build time. **VERIFIED_FROM_CONFIG**
2. **ESP8266 device** - flash newly built firmware containing new token. Requires approval.
3. **Host runtime** - provide same token via `--tcp-token` or `ROBOT_CONTROL_TOKEN` env var. **VERIFIED_FROM_SOURCE**
4. Any external scripts/tools using old token (none found in repo). **VERIFIED_FROM_ENVIRONMENT**

Planned rotation procedure (for approval only):

1. Generate token offline meeting `[A-Za-z0-9._~-]{1,122}`. Do not commit or print in logs.
2. Set env for build: `ROBOT_CONTROL_TOKEN=<new>` and run `pio run -d esp8266` (build only).
3. Flash only after approval: `pio run -d esp8266 -t upload` (or debug_usb env if explicitly needed, then restore normal env).
4. Configure host: `$env:ROBOT_CONTROL_TOKEN=<new>` or `python main.py --tcp <ip>:8080 --tcp-token <new>`.
5. Verify: TCP connect gets `AUTH,OK`, telemetry `T/...` flows; use passive probe only with approval and careful secret handling.
6. Confirm STM32 UART path unaffected by checking normal telemetry/control after auth.

## 11. Security Risks

- **Secret exposure risk:** token may exist in local untracked build artifacts (`esp8266/.pio/build/...`). These are gitignored but present on disk. **VERIFIED_FROM_CONFIG/ENVIRONMENT**
- **Accidental leak risk:** shell history, CI logs, or terminal transcripts can capture token if passed inline. **INFERRED**
- **Rotation blast radius:** Host and ESP8266 must match; mismatch causes `AUTH,ERR` or host-side missing-token error. STM32/PID logic unaffected. **VERIFIED_FROM_SOURCE**
- **Stale artifact risk:** old firmware.bin may mislead recovery if device has different firmware. **INFERRED**

## 12. Recommended Next Actions

1. **Approve controlled token recovery from local build artifact** only if you want to attempt reuse without flashing. I can extract metadata-safe confirmation and, with explicit approval, provide the token through a secure channel you specify (not printed in chat/logs/files).
2. **If recovery not approved/validated, approve rotation plan** (build+flash ESP8266, set host env/arg).
3. **Do not flash** until you confirm whether currently running ESP8266 already accepts an unknown token; prefer validating against device first.
4. After recovery/rotation, store token in an approved secret manager or user env var outside repo; keep `.gitignore` protections for `esp8266/.pio/` and `esp8266/src/secrets.h`.
5. Consider adding an operator runbook noting token is build-time injected and where to set it on Windows.

## Audit Constraints Observed

- No token values printed.
- No source/config/git/env modifications.
- No build/flash commands executed.
- No files deleted.
- Report written only to `docs/audit/ROBOT_CONTROL_TOKEN_FORENSIC_AUDIT.md`.
