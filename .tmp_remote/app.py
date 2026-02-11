import os
import json
import time
import socket
import random
import math
import asyncio
import threading
from collections import deque
from typing import Optional, Deque, Dict, Any, List
from pathlib import Path
from fastapi import FastAPI, Depends, HTTPException, Request
from fastapi.responses import HTMLResponse, JSONResponse
from fastapi.security import HTTPBasic, HTTPBasicCredentials
from fastapi.templating import Jinja2Templates
from pydantic import BaseModel, Field
from datetime import datetime, timedelta
app = FastAPI(title="SURE Control", version="0.3.0")
import os, socket, re
from fastapi import HTTPException

# =========================
# HISTORY (SSD, 1 dzień = 1 plik, limit 100GB)
# =========================

HISTORY_DIR = Path(os.environ.get("SURE_HISTORY_DIR", "/var/lib/sure-ctrl/history"))
HISTORY_MAX_BYTES = int(float(os.environ.get("SURE_HISTORY_MAX_GB", "100")) * 1024**3)
HISTORY_CLEANUP_EVERY_S = int(os.environ.get("SURE_HISTORY_CLEANUP_EVERY_S", "60"))
# Jeśli masz wiele klientów odpyujących /api/status, możesz ustawić throttle (sekundy).
HISTORY_WRITE_MIN_INTERVAL_S = float(os.environ.get("SURE_HISTORY_WRITE_MIN_INTERVAL_S", "0.0"))

# Temperatury do logowania (historia): zawsze wystawiamy wszystkie klucze,
# nawet jeśli czujnik jeszcze nie jest podłączony (wartość = null).
ALL_TEMP_KEYS = [
    # piec (główna)
    "temp_c",
    # tunele / spaliny / bufor (opcjonalnie)
    "tunel_tyl_c",
    "tunel_srodek_c",
    "tunel_przod_c",
    "spaliny_c",
    "bufor_c",
    "p_bufor_c",
    # DS18 (8 kanałów): mapowanie D2..D7
    "cwu_c",
    "p_cwu_c",
    "p_cyrkulacja_c",
    "p_dom_c",
    "p_warsztat_c",
    "p_psiarnia_c",
]


_disk_history_lock = threading.Lock()
_last_disk_write_ts = 0.0
_last_cleanup_ts = 0.0


def _ensure_history_dir() -> None:
    HISTORY_DIR.mkdir(parents=True, exist_ok=True)


def _history_file_for_ts(ts_s: float) -> Path:
    # lokalny czas RPi
    dt = datetime.fromtimestamp(ts_s)
    return HISTORY_DIR / f"{dt:%Y-%m-%d}.jsonl"


def _append_jsonl(path: Path, obj: dict) -> None:
    line = json.dumps(obj, ensure_ascii=False, separators=(",", ":"))
    with path.open("a", encoding="utf-8") as f:
        f.write(line + "\n")


def cleanup_history_dir() -> None:
    """Kasuje najstarsze pliki dzienne, jeśli suma przekroczy limit."""
    _ensure_history_dir()
    files = sorted(
        [p for p in HISTORY_DIR.glob("????-??-??.jsonl") if p.is_file()],
        key=lambda p: p.name,  # YYYY-MM-DD -> rośnie = nowsze
    )

    total = 0
    sizes = []
    for p in files:
        try:
            sz = p.stat().st_size
        except Exception:
            continue
        sizes.append((p, sz))
        total += sz

    if total <= HISTORY_MAX_BYTES:
        return

    for p, sz in sizes:
        try:
            p.unlink()
            total -= sz
        except Exception:
            pass
        if total <= HISTORY_MAX_BYTES:
            break


def _maybe_cleanup(now_ts: float) -> None:
    global _last_cleanup_ts
    if (now_ts - _last_cleanup_ts) < float(HISTORY_CLEANUP_EVERY_S):
        return
    _last_cleanup_ts = now_ts
    cleanup_history_dir()


def history_maybe_append(status: dict) -> None:
    """
    Zapisuje próbkę do pliku dziennego (JSONL) na SSD.
    - 1 dzień = 1 plik: YYYY-MM-DD.jsonl
    - zapisuje tylko: temp_c oraz wszystkie klucze kończące się na *_c
    - ts w pliku jest w sekundach (float), spójnie z istniejącym API (/api/status, /api/history)
    """
    global _last_disk_write_ts

    if not isinstance(status, dict):
        return

    ts = status.get("ts")
    try:
        ts = float(ts) if ts is not None else time.time()
    except Exception:
        ts = time.time()

    if HISTORY_WRITE_MIN_INTERVAL_S > 0 and (ts - _last_disk_write_ts) < HISTORY_WRITE_MIN_INTERVAL_S:
        return

    sample = {"ts": ts}
    # zawsze zapisujemy komplet temperatur (nawet jeśli brak czujnika -> null)
    for k in ALL_TEMP_KEYS:
        v = status.get(k, None)
        if v is None:
            sample[k] = None
            continue
        try:
            sample[k] = round(float(v), 2)
        except Exception:
            sample[k] = None

    # dodatkowo: jeśli STM doda inne klucze *_c, też je zapisujemy (bez wymuszania obecności)
    for k, v in status.items():
        if not isinstance(k, str):
            continue
        if (k == "temp_c" or k.endswith("_c")) and k not in sample:
            if v is None:
                sample[k] = None
            else:
                try:
                    sample[k] = round(float(v), 2)
                except Exception:
                    sample[k] = None
    if len(sample) <= 1:
        return

    _ensure_history_dir()
    with _disk_history_lock:
        _append_jsonl(_history_file_for_ts(ts), sample)

    _last_disk_write_ts = ts
    _maybe_cleanup(ts)


def load_history_range(start_ts: float, end_ts: float) -> List[Dict[str, Any]]:
    """Czyta próbki z plików dziennych i filtruje po ts (sekundy)."""
    _ensure_history_dir()
    try:
        start_ts = float(start_ts)
        end_ts = float(end_ts)
    except Exception:
        return []
    if end_ts <= start_ts:
        return []

    start_day = datetime.fromtimestamp(start_ts).date()
    end_day = datetime.fromtimestamp(end_ts).date()
    days = (end_day - start_day).days

    pts: List[Dict[str, Any]] = []
    for i in range(days + 1):
        day = start_day + timedelta(days=i)
        fp = HISTORY_DIR / f"{day:%Y-%m-%d}.jsonl"
        if not fp.exists():
            continue

        try:
            with fp.open("r", encoding="utf-8") as f:
                for line in f:
                    line = line.strip()
                    if not line:
                        continue
                    try:
                        obj = json.loads(line)
                    except Exception:
                        continue
                    ts = obj.get("ts")
                    try:
                        ts = float(ts)
                    except Exception:
                        continue
                    if ts < start_ts or ts > end_ts:
                        continue
                    pts.append(obj)
        except Exception:
            continue

    pts.sort(key=lambda o: float(o.get("ts", 0.0)))
    return pts


def downsample_points(pts: List[Dict[str, Any]], max_points: int) -> (List[Dict[str, Any]], int):
    """
    Downsample prostym stride (zgodny z tym, co dotychczas robił endpoint /api/history).
    Zwraca: (punkty_po, stride)
    """
    total = len(pts)
    if max_points < 10:
        max_points = 10
    if total <= max_points:
        return pts, 1

    stride = int(math.ceil(total / max_points))
    out = pts[::stride]
    if out and out[-1] is not pts[-1]:
        out.append(pts[-1])
    return out, stride


STM_HOST = os.getenv("STM_HOST", "192.168.50.2")
STM_PORT = int(os.getenv("STM_PORT", "5000"))
STM_TIMEOUT = float(os.getenv("STM_TIMEOUT", "1.0"))

def _sure_stm_netcmd_raw(cmd: str, timeout: float = STM_TIMEOUT) -> str:
    """
    Send a single netcmd line to STM32 (TCP/5000) and return raw response (can be multi-line).
    Retries are important when STM Ethernet is rebooting (temporary EHOSTUNREACH/ETIMEDOUT).
    """
    import time
    import errno

    if not cmd.endswith("\n"):
        cmd += "\n"

    last_err = None

    # ~4s łącznego retry (20 * 0.2s)
    for _ in range(20):
        try:
            with socket.create_connection((STM_HOST, STM_PORT), timeout=timeout) as s:
                s.settimeout(timeout)
                s.sendall(cmd.encode("ascii", errors="strict"))
                try:
                    s.shutdown(socket.SHUT_WR)
                except OSError:
                    pass

                data = b""
                while True:
                    try:
                        chunk = s.recv(4096)
                    except socket.timeout:
                        break
                    if not chunk:
                        break
                    data += chunk

            return data.decode("utf-8", errors="replace")

        except OSError as e:
            last_err = e
            # typowe podczas resetu STM / link-down / ARP fail
            if e.errno in (errno.EHOSTUNREACH, errno.ETIMEDOUT, errno.ECONNREFUSED, errno.ECONNRESET, errno.ENETUNREACH):
                time.sleep(0.2)
                continue
            raise HTTPException(status_code=502, detail=f"STM netcmd failed: {e}")

        except Exception as e:
            last_err = e
            time.sleep(0.2)
            continue

    raise HTTPException(status_code=502, detail=f"STM netcmd failed (retries exhausted): {last_err}")


# /* PATCH_STM_NETCMD_LOCK_V2 */
# Serialize STM TCP command exchanges; RL is fire-and-forget (STM may not reply).

try:
    _SURE_STM_NETCMD_LOCK
except NameError:
    _SURE_STM_NETCMD_LOCK = threading.Lock()


def _sure__stm_host_port():
    import os
    host = (globals().get('STM_HOST') or globals().get('STM_ADDR') or globals().get('STM_IP')
            or os.getenv('STM_HOST') or os.getenv('STM_ADDR') or os.getenv('STM_IP')
            or os.getenv('SURE_STM_HOST') or '192.168.50.2')
    port = (globals().get('STM_PORT') or os.getenv('STM_PORT') or os.getenv('SURE_STM_PORT') or 5000)
    try:
        port = int(port)
    except Exception:
        port = 5000
    return host, port


def _sure__ensure_crlf(cmd: str) -> str:
    cmd = cmd.replace('\r', '')
    if cmd.endswith('\n'):
        cmd = cmd[:-1]
    if not cmd.endswith('\n'):
        cmd = cmd + '\n'
    cmd = cmd.replace('\n', '\r\n')
    return cmd


def _sure__stm_send_only(cmd: str, timeout: float = 1.0) -> None:
    import socket
    host, port = _sure__stm_host_port()
    payload = _sure__ensure_crlf(cmd).encode('ascii', errors='ignore')
    with _SURE_STM_NETCMD_LOCK:
        s = socket.create_connection((host, port), timeout=timeout)
        try:
            s.sendall(payload)
        finally:
            try:
                s.shutdown(socket.SHUT_RDWR)
            except Exception:
                pass
            try:
                s.close()
            except Exception:
                pass


def stm_netcmd(cmd, timeout_s=None, **kwargs):
    # PATCH_STM_NETCMD_TIMEOUT_CRLF_V1
    """Send one text command to STM netcmd port and return raw text reply.

    - Always terminates command with CRLF (\r\n).
    - Uses a *total* timeout (env SURE_STM_TIMEOUT_S, default 3.5s).
    - Uses short per-recv timeout + "drain" window so it doesn't hang after reply.
    - Serializes access via global 'stm_netcmd_lock' if present.
    """
    import os, socket, time
    # Accept common aliases without breaking callers
    if timeout_s is None:
        timeout_s = kwargs.pop('timeout', None) or kwargs.pop('timeout_sec', None) or kwargs.pop('timeout_seconds', None)
    if timeout_s is None:
        try:
            timeout_s = float(os.getenv('SURE_STM_TIMEOUT_S', '3.5'))
        except Exception:
            timeout_s = 3.5
    try:
        timeout_s = float(timeout_s)
    except Exception:
        timeout_s = 3.5
    if timeout_s < 0.5:
        timeout_s = 0.5

    host = globals().get('STM_HOST') or globals().get('STM_IP') or os.getenv('STM_HOST') or os.getenv('STM_IP') or '192.168.50.2'
    port = globals().get('STM_PORT') or os.getenv('STM_PORT') or 5000
    try:
        port = int(port)
    except Exception:
        port = 5000

    lock = globals().get('stm_netcmd_lock')
    # Fallback: no lock defined yet
    if lock is None:
        try:
            import threading
            lock = threading.Lock()
            globals()['stm_netcmd_lock'] = lock
        except Exception:
            lock = None

    def _do():
        line = str(cmd).strip('\r\n') + '\r\n'
        data_chunks = []
        deadline = time.monotonic() + timeout_s
        # Connect (may block up to timeout_s)
        s = socket.create_connection((host, port), timeout=timeout_s)
        try:
            # recv timeout small; overall enforced by deadline
            s.settimeout(0.25)
            s.sendall(line.encode('utf-8', errors='replace'))
            got_any = False
            last_rx = time.monotonic()
            while True:
                now = time.monotonic()
                if now >= deadline:
                    break
                try:
                    chunk = s.recv(4096)
                    if not chunk:
                        break
                    data_chunks.append(chunk)
                    got_any = True
                    last_rx = time.monotonic()
                except socket.timeout:
                    # If we already got something and the line is idle briefly, stop.
                    if got_any and (time.monotonic() - last_rx) > 0.15:
                        break
                    continue
        finally:
            try:
                s.close()
            except Exception:
                pass
        raw = b''.join(data_chunks)
        try:
            return raw.decode('utf-8', errors='replace')
        except Exception:
            return ''

    if lock is None:
        return _do()
    # Serialize access to STM netcmd (single-connection server)
    with lock:
        return _do()

def _parse_ok_or_raise(resp: str) -> str:
    s = (resp or "").strip()
    if s.startswith("OK"):
        return s
    if s.startswith("ERR") or s == "":
        raise HTTPException(status_code=502, detail=f"STM returned: {s or '<empty>'}")
    return s

# --- NOWE ENDPOINTY ---
# WAŻNE: jeśli masz BasicAuth na istniejących endpointach,
# skopiuj ten sam Depends(...) do poniższych funkcji.

@app.post("/api/rl/{addr}/{ch}/{state}")
def api_rl(addr: int, ch: int, state: str):
    # PATCH_RL_SENDONLY_V2: send-only RL (do not wait for STM reply)
    from fastapi import HTTPException
    import socket
    import threading

    cmd = f"RL {addr} {ch} {state}\r\n"
    host = (globals().get('STM_HOST') or globals().get('STM_IP') or globals().get('STM_ADDR') or '192.168.50.2')
    port = int(globals().get('STM_PORT') or globals().get('STM_TCP_PORT') or 5000)

    lock = globals().get('_SURE_RL_LOCK')
    if lock is None:
        lock = threading.Lock()
        globals()['_SURE_RL_LOCK'] = lock

    with lock:
        try:
            s = socket.create_connection((host, port), timeout=1.5)
            try:
                s.sendall(cmd.encode('utf-8', 'ignore'))
            finally:
                try:
                    s.shutdown(socket.SHUT_RDWR)
                except Exception:
                    pass
                s.close()
            return {'ok': True, 'sent': True, 'cmd': cmd.strip(), 'host': host, 'port': port}
        except Exception as e:
            raise HTTPException(status_code=502, detail=f"STM netcmd send failed: {type(e).__name__}: {e}")
@app.post("/api/bind/{target}/{addr}/{ch}")
def api_bind(target: str, addr: int, ch: int):
    t = target.strip().upper()
    if t not in ("TEMP", "R1", "R2"):
        raise HTTPException(status_code=400, detail="target must be TEMP/R1/R2")

    resp = stm_netcmd(f"BIND {t} {addr} {ch}")
    ok = _parse_ok_or_raise(resp)
    return {"ok": True, "stm": ok}

# --- API_MAP_DERIVED_V1 (auto-patched) ---
@app.get("/api/map")
def api_map():
    """Return channel-to-name mapping.

    NOTE: This endpoint is intentionally *not* querying STM.
    STM netcmd is single-connection; slow /api/map polling can starve /api/status.

    Override: create JSON file pointed by env SURE_MAP_FILE (default /opt/sure-ctrl/map_override.json)
    with structure {"D1":"SPALINY", ...}. Keys overwrite defaults.
    """
    import json
    import os
    import time

    # Default, project-specific mapping (can be overridden)
    mapping = {
        "D1": "SPALINY",
        "D2": "TUNEL_PRZOD",
        "D3": "TUNEL_SRODEK",
        "D4": "CWU",
        "D5": "P_CWU",
        "D6": "P_CYRKULACJA",
        "D7": "P_DOM",
        "D8": "P_WARSZTAT",
        "D9": "P_PSIARNIA",
        "D10": "BUFOR",
        "D11": "PODAJNIK_T",
        "D12": "ZEW_T",
        # relays and inputs are kept as-is by default
        **{f"R{i}": f"R{i}" for i in range(1, 17)},
        **{f"DI{i}": f"DI{i}" for i in range(1, 17)},
    }

    override_path = os.environ.get("SURE_MAP_FILE", "/opt/sure-ctrl/map_override.json")
    try:
        if override_path and os.path.isfile(override_path):
            with open(override_path, "r", encoding="utf-8") as f:
                ov = json.load(f)
            if isinstance(ov, dict):
                # string keys only
                for k, v in ov.items():
                    if isinstance(k, str) and isinstance(v, str):
                        mapping[k] = v
    except Exception:
        # Keep defaults on any error
        pass

    return {
        "ok": True,
        "source": "static",
        "map": mapping,
        "ts": time.time(),
    }

@app.get("/api/ds18/{addr}")
def api_ds18(addr: int):
    resp = stm_netcmd(f"DS18 {addr}")
    s = (resp or "").strip()

    ch = {}
    for m in re.finditer(r"CH(\d+)=(-?\d+(?:\.\d)?)", s):
        ch[int(m.group(1))] = float(m.group(2))
    for m in re.finditer(r"CH(\d+)=NA", s):
        ch.setdefault(int(m.group(1)), None)

    return {"addr": addr, "raw": s, "channels": ch}



# --- Boiler control (STM: MODE / START / STOP) ---
# Goal: UI button must start/stop the cycle reliably even if STM briefly drops TCP.

def _boiler_phase_code(s: Optional[Dict[str, Any]]) -> int:
    """Map (MODE, STATE) -> UI phase code.

    0=OFF, 1=Ignition, 2=Heatup, 3=Running, 4=Stopping
    """
    if not s:
        return 0
    mode = str(s.get("mode") or "").upper()
    state = str(s.get("state") or "").upper()

    if mode == "OFF" or state == "OFF":
        return 0

    # Common state names used in the STM firmware
    if state in ("IGN_PURGE", "IGNITION", "IGN", "STARTING"):
        return 1
    if state in ("HEATUP", "HEATING", "RAMP", "RAMPUP"):
        return 2
    if state in ("RUN", "WORK", "ON", "ACTIVE"):
        return 3
    if state in ("STOPPING", "COOL", "COOLDOWN", "BURNOUT", "POST_PURGE", "SHUTDOWN"):
        return 4

    # Fallbacks
    if mode in ("AUTO", "MANUAL"):
        # Unknown non-OFF state -> show as active
        return 2
    return 0


def _is_boiler_running(s: Any) -> bool:
    """Return True if the boiler appears to be in an active (non-OFF) state.

    This helper is used by the UI toggle endpoint. It must accept either:
      - a plain dict returned by _boiler_read_status(), or
      - a Pydantic Status model returned by _get_last_status().

    We treat the boiler as "running" when STATE != OFF.
    """

    def _to_dict(x: Any) -> Dict[str, Any]:
        if x is None:
            return {}
        if isinstance(x, dict):
            return x
        # Pydantic v2
        if hasattr(x, 'model_dump'):
            try:
                return x.model_dump()  # type: ignore[attr-defined]
            except Exception:
                return {}
        # Pydantic v1
        if hasattr(x, 'dict'):
            try:
                return x.dict()  # type: ignore[attr-defined]
            except Exception:
                return {}
        return {}

    d = _to_dict(s)
    state = str(d.get('state') or d.get('STATE') or '').upper()
    return state not in ('', 'OFF')


def _boiler_read_status() -> Optional[Dict[str, Any]]:
    try:
        raw = stm_netcmd("GETS")
        return _parse_status(raw or "")
    except Exception:
        return None


def _boiler_wait(predicate, timeout_s: float = 4.0, interval_s: float = 0.2) -> bool:
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        st = _boiler_read_status()
        if st and predicate(st):
            return True
        time.sleep(interval_s)
    return False


def _boiler_start_sequence() -> Dict[str, Any]:
    # Best-effort, retry a few times.
    last_err = None
    for attempt in range(1, 4):
        try:
            stm_netcmd("SET MODE AUTO")
            time.sleep(0.15)
            stm_netcmd("SET START")

            # Confirm the state transitions away from OFF.
            ok = _boiler_wait(lambda st: str(st.get("state") or "").upper() != "OFF", timeout_s=3.0)
            return {"ok": bool(ok), "attempt": attempt, "status": _boiler_read_status()}
        except Exception as e:
            last_err = str(e)
            time.sleep(0.25)

    return {"ok": False, "attempt": 3, "error": last_err, "status": _boiler_read_status()}


def _boiler_stop_sequence() -> Dict[str, Any]:
    last_err = None
    for attempt in range(1, 4):
        try:
            stm_netcmd("SET STOP")

            # Confirm OFF
            ok = _boiler_wait(lambda st: str(st.get("state") or "").upper() == "OFF", timeout_s=3.5)
            # Make sure mode is OFF as well (harmless if already OFF)
            try:
                stm_netcmd("SET MODE OFF")
            except Exception:
                pass

            return {"ok": bool(ok), "attempt": attempt, "status": _boiler_read_status()}
        except Exception as e:
            last_err = str(e)
            time.sleep(0.25)

    return {"ok": False, "attempt": 3, "error": last_err, "status": _boiler_read_status()}


@app.post("/api/boiler/start")
def api_boiler_start():
    return _boiler_start_sequence()


@app.post("/api/boiler/stop")
def api_boiler_stop():
    return _boiler_stop_sequence()


@app.post("/api/boiler/toggle")
def api_boiler_toggle():
    # Prefer a fresh read from STM; fall back to cached /api/status model
    st_dict = _boiler_read_status()
    if not st_dict:
        st_model = _get_last_status()
        if st_model is not None:
            try:
                st_dict = st_model.model_dump()  # Pydantic v2
            except Exception:
                try:
                    st_dict = st_model.dict()  # Pydantic v1
                except Exception:
                    st_dict = {}
        else:
            st_dict = {}
    if _is_boiler_running(st_dict):
        res = _boiler_stop_sequence()
        res["action"] = "stop"
        return res
    else:
        res = _boiler_start_sequence()
        res["action"] = "start"
        return res

templates = Jinja2Templates(directory="/opt/sure-ctrl/templates")
security = HTTPBasic()

UI_USER = os.getenv("SURE_UI_USER", "admin")
UI_PASS = os.getenv("SURE_UI_PASS", "admin")

STM_HOST = os.getenv("STM_HOST", "192.168.50.2")
STM_PORT = int(os.getenv("STM_PORT", "5000"))

# Sampler settings
SAMPLE_PERIOD_S = float(os.getenv("SURE_SAMPLE_PERIOD_S", "2.0"))  # co 2s
HISTORY_HOURS = int(os.getenv("SURE_HISTORY_HOURS", "24"))         # 24h
MAX_HISTORY_POINTS = int((HISTORY_HOURS * 3600) / SAMPLE_PERIOD_S) # ~43200 dla 2s

_history_lock = threading.Lock()
_history: Deque[Dict[str, Any]] = deque(maxlen=MAX_HISTORY_POINTS)
_last_status_lock = threading.Lock()
_last_status: Optional[Dict[str, Any]] = None

# ---------- Basic Auth (UI) ----------
def ui_auth(credentials: HTTPBasicCredentials = Depends(security)) -> str:
    ok_user = credentials.username == UI_USER
    ok_pass = credentials.password == UI_PASS
    if not (ok_user and ok_pass):
        raise HTTPException(
            status_code=401,
            detail="Unauthorized",
            headers={"WWW-Authenticate": "Basic"},
        )
    return credentials.username

# ---------- Models ----------
class Status(BaseModel):
    ok: bool
    source: str = Field(..., description="stm|mock|cache")
    temp_c: Optional[float] = None
    r1: int = 0
    r2: int = 0
    # --- stan pracy pieca (z STM: MODE/STATE/ALARM/FAN) ---
    mode: Optional[str] = None
    mode_v: Optional[int] = None
    state: Optional[str] = None
    state_v: Optional[int] = None
    alarm: Optional[str] = None
    alarm_v: Optional[int] = None
    fan: Optional[int] = Field(None, description="Dmuchawa [%] (0..100)")
    sp_target_c: Optional[float] = None
    sp_max_c: Optional[float] = None
    work_state: Optional[int] = Field(None, description="0=OFF,1=IGN,2=HEAT,3=HOLD,4=BURNOUT")
    # --- dodatkowe temperatury (opcjonalne) ---
    tunel_tyl_c: Optional[float] = None
    tunel_srodek_c: Optional[float] = None
    tunel_przod_c: Optional[float] = None
    spaliny_c: Optional[float] = None
    bufor_c: Optional[float] = None
    p_bufor_c: Optional[float] = None
    cwu_c: Optional[float] = None
    p_cwu_c: Optional[float] = None
    p_cyrkulacja_c: Optional[float] = None
    p_dom_c: Optional[float] = None
    p_warsztat_c: Optional[float] = None
    p_psiarnia_c: Optional[float] = None

    received_raw: Optional[str] = None
    ts: float

class Setpoints(BaseModel):
    temp_target_c: float = Field(60.0, ge=20.0, le=90.0, description="Temperatura zadana [°C]")
    temp_feeder_alarm_c: float = Field(85.0, ge=30.0, le=120.0, description="Temp. alarmowa podajnika [°C]")
    temp_boiler_max_c: float = Field(90.0, ge=20.0, le=110.0, description="Temp. max pieca [°C]")
    
    # Afterburner
    afterburner_enabled: bool = False
    afterburner_feed_on_s: float = 5.0
    afterburner_feed_off_s: float = 40.0
    afterburner_tc_delta_c: float = 10.0
    afterburner_min_off_s: int = 20

SETPOINTS = Setpoints()
SETPOINTS_UPDATED_AT = time.time()


# --- __SURE_SETPOINTS_AUDIT__ BEGIN ---
# Audit zmian nastaw (target/max) do pliku JSONL, żeby było widać kiedy i jak zmieniane.
# Plik: /opt/sure-ctrl/data/setpoints_audit.jsonl (możesz nadpisać env: SETPOINTS_AUDIT_PATH)
SETPOINTS_AUDIT_PATH = os.getenv("SETPOINTS_AUDIT_PATH", "/opt/sure-ctrl/data/setpoints_audit.jsonl")

def _audit_setpoints_write(event: dict) -> None:
    try:
        import json, os, datetime
        path = SETPOINTS_AUDIT_PATH
        os.makedirs(os.path.dirname(path), exist_ok=True)
        # dopnij ISO czas dla czytelności
        if "ts" in event and "iso" not in event:
            event["iso"] = datetime.datetime.fromtimestamp(float(event["ts"]), tz=datetime.timezone.utc).isoformat()
        with open(path, "a", encoding="utf-8") as f:
            f.write(json.dumps(event, ensure_ascii=False) + "\n")
    except Exception:
        # audit nie może wywalić API
        pass

def _pick_target_max(d: dict) -> dict:
    if not isinstance(d, dict):
        return {}
    return {
        "temp_target_c": d.get("temp_target_c"),
        "temp_boiler_max_c": d.get("temp_boiler_max_c"),
    }

@app.middleware("http")
async def _sure_setpoints_audit_mw(request, call_next):
    try:
        path = getattr(getattr(request, "url", None), "path", "") or ""
        method = (getattr(request, "method", "") or "").upper()

        watch = path.startswith("/api/setpoints") and method in ("POST", "PUT", "PATCH")
        old_all = None
        if watch:
            try:
                old_all = SETPOINTS.model_dump()
            except Exception:
                old_all = None

        t0 = time.time()
        try:
            resp = await call_next(request)
        except Exception as e:
            if watch:
                _audit_setpoints_write({
                    "ts": time.time(),
                    "event": "setpoints_error",
                    "path": path,
                    "method": method,
                    "client": getattr(getattr(request, "client", None), "host", None),
                    "error": str(e),
                })
            raise

        if not watch:
            return resp

        try:
            new_all = SETPOINTS.model_dump()
        except Exception:
            new_all = None

        old_pick = _pick_target_max(old_all or {})
        new_pick = _pick_target_max(new_all or {})

        if old_pick != new_pick:
            _audit_setpoints_write({
                "ts": time.time(),
                "event": "setpoints_changed",
                "path": path,
                "method": method,
                "status": getattr(resp, "status_code", None),
                "client": getattr(getattr(request, "client", None), "host", None),
                "old": old_pick,
                "new": new_pick,
                "dt_ms": int((time.time() - t0) * 1000),
            })

        return resp
    except Exception:
        # middleware nie może zatrzymać aplikacji
        return await call_next(request)
# --- __SURE_SETPOINTS_AUDIT__ END ---


# ---------- STM comms ----------
def _read_stm_cmd(cmd: bytes, timeout_s: float = 0.6) -> str:
    """Send a single command to STM over TCP and return the raw text reply."""
    with socket.create_connection((STM_HOST, STM_PORT), timeout=timeout_s) as s:
        s.settimeout(timeout_s)
        s.sendall(cmd)
        chunks: list[bytes] = []
        while True:
            try:
                data = s.recv(4096)
                if not data:
                    break
                chunks.append(data)
            except socket.timeout:
                break
    return b"".join(chunks).decode("utf-8", errors="replace").strip()


def _read_stm_status(timeout_s: float = 0.6) -> str:
    """Prefer full GET (includes sensors); fallback to GETS."""
    raw = _read_stm_cmd(b"GET\r\n", timeout_s=max(timeout_s, 2.2))
    if raw:
        return raw
    return _read_stm_cmd(b"GETS\r\n", timeout_s=timeout_s)

def _parse_status(raw):
    try:
        raw = (raw or "").strip()
    except Exception:
        raw = ""

    temp = None
    tempv = None
    r1 = None
    r2 = None

    # pola "kotła" zwracane przez STM (GET/GETS)
    mode_s = None
    state_s = None
    alarm_s = None
    modev = None
    statev = None
    alarmv = None
    fan = None
    sp_target = None
    sp_max = None
    d = {}

    spaliny = None
    tunel_przod = None
    tunel_srodek = None
    tunel_tyl = None

    for line in (raw or "").splitlines():
        line = line.strip()
        if not line or "=" not in line:
            continue

        k, v = line.split("=", 1)
        k = k.strip().upper()
        v = v.strip()

        if v.upper() in ("NA", "ERR", "N/A", "-"):
            continue

        try:
            if k == "TEMP":
                temp = float(v.replace(",", "."))
            elif k == "TEMPV":
                tempv = int(v)
            elif k == "MODE":
                mode_s = v
            elif k == "MODEV":
                modev = int(v)
            elif k == "STATE":
                state_s = v
            elif k == "STATEV":
                statev = int(v)
            elif k == "ALARM":
                alarm_s = v
            elif k == "ALARMV":
                alarmv = int(v)
            elif k == "FAN":
                fan = int(v)
            elif k == "SP_TARGET":
                sp_target = float(v.replace(",", "."))
            elif k == "SP_MAX":
                sp_max = float(v.replace(",", "."))
            elif k == "R1":
                r1 = int(v)
            elif k == "R2":
                r2 = int(v)
            elif k == "SPALINY":
                spaliny = float(v.replace(",", "."))
            elif k == "TUNEL_PRZOD":
                tunel_przod = float(v.replace(",", "."))
            elif k == "TUNEL_SRODEK":
                tunel_srodek = float(v.replace(",", "."))
            elif k == "TUNEL_TYL":
                tunel_tyl = float(v.replace(",", "."))
            elif k.startswith("D") and k[1:].isdigit():
                d[int(k[1:])] = float(v.replace(",", "."))
        except Exception:
            pass

    # TEMPV=0 -> brak wiarygodnej temp. pieca (nie robimy fallback z D1)
    if tempv is not None and tempv == 0:
        temp = None

    if r1 is None or r2 is None:
        return None

    # Fallback mapowania DS18B20: gdy STM nie wysyła nazw (TUNEL_*/SPALINY), a jedynie D1..Dx.
    # U Ciebie w praktyce D4 odpowiadało CWU (często pokrywa się z "CWU=") i jest mapowane niżej.
    # D1..D3 ustawiamy na tunel (tył/środek/przód), żeby UI miał stabilne dane.
    if tunel_tyl is None and 1 in d:
        tunel_tyl = d[1]
    if tunel_srodek is None and 2 in d:
        tunel_srodek = d[2]
    if tunel_przod is None and 3 in d:
        tunel_przod = d[3]

    out = {
        "temp_c": temp,
        "r1": int(r1),
        "r2": int(r2),
    }

    # --- dane pieca (status pracy) ---
    if mode_s is not None:
        out["mode"] = mode_s
    if modev is not None:
        out["mode_v"] = int(modev)
    if state_s is not None:
        out["state"] = state_s
    if statev is not None:
        out["state_v"] = int(statev)
    if alarm_s is not None:
        out["alarm"] = alarm_s
    if alarmv is not None:
        out["alarm_v"] = int(alarmv)
    if fan is not None:
        out["fan"] = int(fan)
    if sp_target is not None:
        out["sp_target_c"] = sp_target
    if sp_max is not None:
        out["sp_max_c"] = sp_max

    # "work_state" w formacie przyjaznym UI:
    # 0=OFF, 1=IGNITION, 2=HEAT, 3=HOLD, 4=BURNOUT
    def _ws_from(mode_s: Optional[str], state_s: Optional[str], statev: Optional[int]) -> Optional[int]:
        try:
            if state_s:
                s = state_s.strip().upper()
                if s == "OFF":
                    return 0
                if s in ("IGN_PURGE", "IGNITION"):
                    return 1
                if s in ("HEAT", "HEATING"):
                    return 2
                if s in ("HOLD", "MAINTAIN", "KEEP"):
                    return 3
                if "BURN" in s or "STOP" in s:
                    return 4
            if statev is not None:
                # fallback: wg znanych wartości z STM (OFF=0, IGN_PURGE=1, IGNITION=2, ...)
                if statev == 0:
                    return 0
                if statev in (1, 2):
                    return 1
                if statev == 3:
                    return 2
                if statev == 4:
                    return 3
                if statev >= 5:
                    return 4
        except Exception:
            pass
        return None

    ws = _ws_from(mode_s, state_s, statev)
    if ws is not None:
        out["work_state"] = ws

    if spaliny is not None:
        out["spaliny_c"] = spaliny
    if tunel_przod is not None:
        out["tunel_przod_c"] = tunel_przod
    if tunel_srodek is not None:
        out["tunel_srodek_c"] = tunel_srodek
    if tunel_tyl is not None:
        out["tunel_tyl_c"] = tunel_tyl

    # mapowanie DS (D4..)
    if 4 in d:  out["cwu_c"] = d[4]
    if 5 in d:  out["p_cwu_c"] = d[5]
    if 6 in d:  out["p_cyrkulacja_c"] = d[6]
    if 7 in d:  out["p_dom_c"] = d[7]
    if 8 in d:  out["p_warsztat_c"] = d[8]
    if 9 in d:  out["p_psiarnia_c"] = d[9]
    if 10 in d: out["bufor_c"] = d[10]
    if 11 in d: out["p_bufor_c"] = d[11]

    return out


def _mock_status(ok: bool = True) -> Status:
    """Fallback status used only when there is no cached sample yet.

    IMPORTANT: do NOT generate random temperatures here (to avoid misleading readings when STM is offline).
    We return temp_c=None and keep all extra temps as None.
    """
    extras = {k: None for k in ALL_TEMP_KEYS if k != "temp_c"}
    return Status(
        ok=ok,
        source="mock",
        temp_c=None,
        r1=0,
        r2=0,
        mode="OFF",
        mode_v=0,
        state="OFF",
        state_v=0,
        alarm="NONE",
        alarm_v=0,
        fan=0,
        sp_target_c=float(SETPOINTS.temp_target_c),
        sp_max_c=float(SETPOINTS.temp_boiler_max_c),
        sp_cwu=float(getattr(SETPOINTS, "temp_cwu_target_c")) if hasattr(SETPOINTS, "temp_cwu_target_c") else None,
        ab_en=int(bool(getattr(SETPOINTS, "afterburner_enabled", False))),
        ab_diff_c=float(getattr(SETPOINTS, "afterburner_tc_delta_c", 10.0)),
        ab_min_s=int(getattr(SETPOINTS, "afterburner_min_off_s", 20)),
        ab_on_s=float(getattr(SETPOINTS, "afterburner_feed_on_s", 5.0)),
        ab_act=0,
        received_raw=None,
        ts=time.time(),
        **extras,
    )

def _set_last_status(s: Status):
    global _last_status
    with _last_status_lock:
        _last_status = s.model_dump()

def _get_last_status() -> Optional[Status]:
    with _last_status_lock:
        if _last_status is None:
            return None
        return Status(**_last_status)

def _append_history(s: Status):
    point = {
        "ts": s.ts,
        "temp_c": (float(s.temp_c) if s.temp_c is not None else None),
        "ok": bool(s.ok),
        "source": s.source,
        "r1": int(s.r1),
        "r2": int(s.r2),
        "sp_target_c": float(SETPOINTS.temp_target_c),
        "sp_max_c": float(SETPOINTS.temp_boiler_max_c),
    }
    # dopnij wszystkie dodatkowe temperatury do punktu historii (mogą być None)
    for k in ALL_TEMP_KEYS:
        if k == "temp_c":
            continue
        v = getattr(s, k, None)
        point[k] = float(v) if (v is not None) else None

    with _history_lock:
        _history.append(point)
    # zapis na SSD (1 dzień = 1 plik)
    history_maybe_append(point)

async def _apply_stm_bindings():
    # ustaw tu swoje stałe mapowanie po każdym restarcie STM
    binds = [
        ("TEMP", 150, 5),
        ("R1",   199, 1),
        ("R2",   200, 3),
    ]

    # kilka prób, bo STM może wstać chwilę po serwisie
    for attempt in range(1, 11):
        try:
            import asyncio
            for t, addr, ch in binds:
                # stm_netcmd jest sync -> przerzucamy do wątku, żeby nie blokować event loop
                await asyncio.to_thread(stm_netcmd, f"BIND {t} {addr} {ch}")
            print("[bind] STM bindings applied")
            return
        except Exception as e:
            print(f"[bind] attempt {attempt} failed: {e}")
            await asyncio.sleep(1.0)

async def _stm_bindings_guard():
    import asyncio

    desired = [
        ("TEMP", 150, 5),
        ("R1",   199, 1),
        ("R2",   200, 3),
    ]

    while True:
        try:
            m = await asyncio.to_thread(stm_netcmd, "MAP")

            ok = ("TEMP=DS18(150,CH5)" in m) and ("R1=RL(199,CH1)" in m) and ("R2=RL(200,CH3)" in m)
            if not ok:
                for t, addr, ch in desired:
                    await asyncio.to_thread(stm_netcmd, f"BIND {t} {addr} {ch}")
                print("[bind] guard: bindings reapplied")
        except Exception:
            # STM może się resetować / chwilowo nie odpowiadać
            pass

        await asyncio.sleep(2.0)


async def _apply_stm_bindings():
    # ustaw tu swoje stałe mapowanie po każdym restarcie STM
    binds = [
        ("TEMP", 150, 5),
        ("R1",   199, 1),
        ("R2",   200, 3),
    ]

    # kilka prób, bo STM może wstać chwilę po serwisie
    for attempt in range(1, 11):
        try:
            import asyncio
            for t, addr, ch in binds:
                # stm_netcmd jest sync -> przerzucamy do wątku, żeby nie blokować event loop
                await asyncio.to_thread(stm_netcmd, f"BIND {t} {addr} {ch}")
            print("[bind] STM bindings applied")
            return
        except Exception as e:
            print(f"[bind] attempt {attempt} failed: {e}")
            await asyncio.sleep(1.0)


async def _sampler_loop():
    # Stałe próbkowanie co SAMPLE_PERIOD_S i budowanie historii 24h
    while True:
        ts = time.time()
        try:
            raw = await asyncio.to_thread(_read_stm_cmd, b"GET\r\n", 2.2) or await asyncio.to_thread(_read_stm_cmd, b"GETS\r\n", 0.6)
            parsed = _parse_status(raw)
            if parsed is None:
                # format niepasujący -> oznacz jako niepoprawne, ale daj temp z mock
                m = _mock_status(ok=False)
                m.source = "stm"
                m.received_raw = raw[:2000]
                m.ts = ts
                _set_last_status(m)
                _append_history(m)
            else:
                last = _get_last_status()
                prev = (last.model_dump() if last is not None else None)
                _v1_hold_last_sensor_values(parsed, prev, ts)

                temp = float(parsed.get("temp_c"))
                r1 = int(parsed.get("r1"))
                r2 = int(parsed.get("r2"))
                extras = {k: parsed.get(k) for k in ALL_TEMP_KEYS if k != "temp_c"}
                s = Status(
      ok=True, source="stm",
      temp_c=temp, r1=r1, r2=r2,
      mode=parsed.get("mode"), mode_v=parsed.get("mode_v"),
      state=parsed.get("state"), state_v=parsed.get("state_v"),
      alarm=parsed.get("alarm"), alarm_v=parsed.get("alarm_v"),
      fan=parsed.get("fan"),
      sp_target_c=parsed.get("sp_target_c"), sp_max_c=parsed.get("sp_max_c"), sp_cwu=parsed.get("sp_cwu"),
      received_raw=raw[:2000], ts=ts,
      **extras
    )
                _set_last_status(s)
                _append_history(s)
        except Exception:
            # brak łączności -> zachowaj ciągłość (ostatnia wartość jeśli jest, inaczej mock)
            last = _get_last_status()
            if last is not None:
                last.ok = False
                last.source = "cache"
                last.received_raw = None
                last.ts = ts
                _set_last_status(last)
                _append_history(last)
            else:
                m = _mock_status(ok=False)
                m.ts = ts
                _set_last_status(m)
                _append_history(m)

        await asyncio.sleep(SAMPLE_PERIOD_S)

@app.on_event("startup")
async def _startup():
    asyncio.create_task(_sampler_loop())
    # asyncio.create_task(_apply_stm_bindings())
    # asyncio.create_task(_stm_bindings_guard())

# ---------- API ----------
def _uncached_api_status():
    # szybka odpowiedź: ostatnia próbka z samplera
    last = _get_last_status()
    if last is not None:
        return last

    # jeśli jeszcze nic nie ma (bardzo krótko po starcie) -> spróbuj odczytu
    try:
        raw = _read_stm_cmd(b"GET\r\n", timeout_s=2.2) or _read_stm_cmd(b"GETS\r\n", timeout_s=0.6)
        parsed = _parse_status(raw)
        if parsed is None:
            m = _mock_status(ok=False)
            m.source = "stm"
            m.received_raw = raw[:2000]
            _append_history(m)
            return m
        last = _get_last_status()
        prev = (last.model_dump() if last is not None else None)
        _v1_hold_last_sensor_values(parsed, prev, time.time())

        temp = float(parsed.get("temp_c"))
        r1 = int(parsed.get("r1"))
        r2 = int(parsed.get("r2"))
        extras = {k: parsed.get(k) for k in ALL_TEMP_KEYS if k != "temp_c"}
        s = Status(
          ok=True, source="stm",
          temp_c=temp, r1=r1, r2=r2,
          mode=parsed.get("mode"), mode_v=parsed.get("mode_v"),
          state=parsed.get("state"), state_v=parsed.get("state_v"),
          alarm=parsed.get("alarm"), alarm_v=parsed.get("alarm_v"),
          fan=parsed.get("fan"),
          sp_target_c=parsed.get("sp_target_c"), sp_max_c=parsed.get("sp_max_c"), sp_cwu=parsed.get("sp_cwu"),
          received_raw=raw[:2000], ts=time.time(),
          **extras
        )
        _set_last_status(s)
        _append_history(s)
        return s
    except Exception:
        m = _mock_status(ok=False)
        _set_last_status(m)
        _append_history(m)
        return m


# PATCH_STATUS_CACHE_V1: cache last-good status + throttle STM polling
import time as __time_v1, threading as __threading_v1
__STATUS_LOCK_V1 = __threading_v1.Lock()
__STATUS_CACHE_V1 = {"last": None, "last_good": None, "t": 0.0, "good_t": 0.0}
__STATUS_MIN_INTERVAL_S_V1 = 0.8

def __as_dict_v1(x):
    if isinstance(x, dict):
        return x
    for m in ("model_dump","dict"):
        if hasattr(x, m):
            try:
                return getattr(x, m)()
            except Exception:
                pass
    try:
        return dict(x)
    except Exception:
        return {"ok": False, "source": "gateway", "error": "as_dict_failed"}
# --- STATUS POLLER PATCH ---
# PATCH_STATUS_POLLER_V1
# Zmniejsza liczbę połączeń TCP do STM (poller 1Hz) i nie zwraca "error" gdy ok==True (UI nie pokazuje BŁĄD).
import threading as _v1_threading
import time as _v1_time
import socket as _v1_socket

_STATUS_LOCK_V1 = _v1_threading.Lock()
_STATUS_CACHE_V1 = {"data": None, "ts": 0.0, "err": None}
_STATUS_POLLER_STARTED_V1 = False

def _v1_base_status():
    # stały zestaw pól (UI się nie wywala na brakujących kluczach)
    return {
        "ok": False,
        "source": "mock",
        "temp_c": None,
        "r1": 0, "r2": 0,
        "mode": "OFF", "mode_v": 0,
        "state": "OFF", "state_v": 0,
        "alarm": "NONE", "alarm_v": 0,
        "fan": 0,
        "sp_target_c": 60.0,
        "sp_max_c": 90.0,
        "work_state": None,

        "tunel_tyl_c": None,
        "tunel_srodek_c": None,
        "tunel_przod_c": None,
        "spaliny_c": None,
        "bufor_c": None,
        "p_bufor_c": None,

        "cwu_c": None,
        "p_cwu_c": None,
        "p_cyrkulacja_c": None,
        "p_dom_c": None,
        "p_warsztat_c": None,
        "p_psiarnia_c": None,

        # Modbus TH (PODAJNIK / ZEW)
        "PODAJNIK_T": None,
        "PODAJNIK_H": None,
        "PODAJNIK_RC": 0,
        "ZEW_T": None,
        "ZEW_H": None,
        "ZEW_RC": 0,
        "podajnik_t": None,
        "podajnik_h": None,
        "podajnik_rc": 0,
        "zew_t": None,
        "zew_h": None,
        "zew_rc": 0,
        "modbus_ts": None,
        "modbus_err": None,

        "received_raw": None,
        "stale": None,
        "stale_age_s": None,
        "ts": None,
        # "error" zostawiamy tylko dla ok==False; dla ok==True używamy "warn"
    }

def _v1_to_float(v):
    if v is None: return None
    v = str(v).strip()
    if not v or v.upper() == "NA": return None
    try: return float(v)
    except Exception: return None

def _v1_to_int(v):
    if v is None: return None
    v = str(v).strip()
    if not v or v.upper() == "NA": return None
    try: return int(float(v))
    except Exception: return None

_V1_SENSOR_HOLD_KEYS = ("spaliny_c", "tunel_przod_c", "tunel_srodek_c")
_V1_SENSOR_HOLD_MAX_AGE_S = 45.0
_V1_SENSOR_MAX_STEP_C = 6.0

def _v1_is_finite_number(v) -> bool:
    try:
        return math.isfinite(float(v))
    except Exception:
        return False

def _v1_hold_last_sensor_values(curr: dict, prev: dict, now_ts: float):
    if not isinstance(curr, dict) or not isinstance(prev, dict):
        return

    try:
        prev_ts = float(prev.get("ts") or 0.0)
    except Exception:
        prev_ts = 0.0

    if prev_ts > 0.0 and (now_ts - prev_ts) > _V1_SENSOR_HOLD_MAX_AGE_S:
        return

    for k in _V1_SENSOR_HOLD_KEYS:
        pv = prev.get(k)
        cv = curr.get(k)

        if _v1_is_finite_number(cv):
            if _v1_is_finite_number(pv):
                if abs(float(cv) - float(pv)) > _V1_SENSOR_MAX_STEP_C:
                    curr[k] = float(pv)
            continue

        if _v1_is_finite_number(pv):
            curr[k] = float(pv)

def _v1_parse_raw(raw: str):
    kv = {}
    for ln in (raw or "").splitlines():
        ln = ln.strip("\r")
        if "=" in ln:
            k, val = ln.split("=", 1)
            kv[k.strip()] = val.strip()

    o = _v1_base_status()
    o["ok"] = True
    o["source"] = "stm"

    o["temp_c"] = _v1_to_float(kv.get("TEMP"))
    o["mode"] = kv.get("MODE") or "OFF"
    o["mode_v"] = _v1_to_int(kv.get("MODEV")) or 0
    o["state"] = kv.get("STATE") or "OFF"
    o["state_v"] = _v1_to_int(kv.get("STATEV")) or 0
    o["alarm"] = kv.get("ALARM") or "NONE"
    o["alarm_v"] = _v1_to_int(kv.get("ALARMV")) or 0
    o["fan"] = _v1_to_int(kv.get("FAN")) or 0

    sp_t = kv.get("SP_TARGET")
    sp_m = kv.get("SP_MAX")
    if sp_t is not None: o["sp_target_c"] = _v1_to_float(sp_t)
    if sp_m is not None: o["sp_max_c"] = _v1_to_float(sp_m)

    # czujniki (wg Twoich obecnych JSON)
    o["tunel_tyl_c"] = _v1_to_float(kv.get("D1"))
    o["tunel_przod_c"] = _v1_to_float(kv.get("TUNEL_PRZOD") or kv.get("D2"))
    o["tunel_srodek_c"] = _v1_to_float(kv.get("TUNEL_SRODEK") or kv.get("D3"))
    o["spaliny_c"] = _v1_to_float(kv.get("SPALINY") or kv.get("D1"))
    o["bufor_c"] = _v1_to_float(kv.get("D4"))
    o["cwu_c"] = _v1_to_float(kv.get("D5"))
    o["p_cyrkulacja_c"] = _v1_to_float(kv.get("D6"))
    o["p_dom_c"] = _v1_to_float(kv.get("D7"))
    o["p_warsztat_c"] = _v1_to_float(kv.get("D8"))
    o["p_psiarnia_c"] = _v1_to_float(kv.get("D9"))
    o["p_bufor_c"] = _v1_to_float(kv.get("D10"))

    # przekaźniki
    o["r1"] = _v1_to_int(kv.get("R1")) or 0
    o["r2"] = _v1_to_int(kv.get("R2")) or 0

    # pompa CWU (liczbowo)
    pcwu = kv.get("PCWU")
    if pcwu is not None:
        o["p_cwu_c"] = float(_v1_to_int(pcwu) or 0)

    o["received_raw"] = raw
    return o

def _v1_fetch_raw(host: str, port: int, timeout_s: float = 10.0) -> str:
    # Socket-only (bez nc). STM odpowiada czasem po 4–5s, więc dajemy większy timeout.
    host = (str(host).strip() or "192.168.50.2")
    try:
        port = int(port)
    except Exception:
        port = 5000

    raw = b""
    with _v1_socket.create_connection((host, port), timeout=float(timeout_s)) as s:
        s.settimeout(float(timeout_s))
        s.sendall(b"GET\r\n")
        try:
            s.shutdown(_v1_socket.SHUT_WR)
        except Exception:
            pass

        end = _v1_time.time() + float(timeout_s)
        while _v1_time.time() < end:
            try:
                s.settimeout(max(0.05, end - _v1_time.time()))
                ch = s.recv(2048)
                if not ch:
                    break
                raw += ch
            except Exception:
                break

    out = raw.decode("utf-8", errors="ignore")
    if not out.strip():
        raise RuntimeError("empty response")
    return out


# =========================
# MODBUS_TH_V1: Modbus RTU (USB-RS485) TH sensors via mbpoll
# - addr 140/141 (default), reg0=RH*10, reg1=T*10
# - Merges into /api/status when STM reports NA or missing keys.
# Env:
#   SURE_MODBUS_ENABLE=1|0
#   SURE_MODBUS_DEV=/dev/ttyACM0
#   SURE_MODBUS_BAUD=9600
#   SURE_MODBUS_TIMEOUT_S=1.8
#   SURE_MODBUS_POLL_S=5.0
#   SURE_MODBUS_RETRIES=2
#   SURE_MODBUS_INTER_DELAY_S=0.15
#   SURE_MODBUS_POD_ADDR=140
#   SURE_MODBUS_ZEW_ADDR=141
# =========================
import subprocess

MODBUS_DEV = os.environ.get("SURE_MODBUS_DEV", "/dev/ttyACM0")
MODBUS_BAUD = int(os.environ.get("SURE_MODBUS_BAUD", "9600"))
MODBUS_TIMEOUT_S = float(os.environ.get("SURE_MODBUS_TIMEOUT_S", "1.8"))
MODBUS_POLL_S = float(os.environ.get("SURE_MODBUS_POLL_S", "5.0"))
MODBUS_RETRIES = int(os.environ.get("SURE_MODBUS_RETRIES", "2"))
MODBUS_INTER_DELAY_S = float(os.environ.get("SURE_MODBUS_INTER_DELAY_S", "0.15"))
MODBUS_ENABLE = os.environ.get("SURE_MODBUS_ENABLE", "1") != "0"
MODBUS_ADDR_PODAJNIK = int(os.environ.get("SURE_MODBUS_POD_ADDR", "140"))
MODBUS_ADDR_ZEW = int(os.environ.get("SURE_MODBUS_ZEW_ADDR", "141"))

_MODBUS_LOCK = threading.Lock()
_MODBUS_LAST = {
    "ts": 0.0,
    "busy": False,
    "err": None,
    "pod_t": None, "pod_h": None, "pod_rc": 0,
    "zew_t": None, "zew_h": None, "zew_rc": 0,
}

def _mbpoll_last_lines(s: str, n: int = 6) -> str:
    s = (s or "").strip()
    if not s:
        return ""
    lines = [ln.strip() for ln in s.splitlines() if ln.strip()]
    return " | ".join(lines[-n:])

def _mbpoll_read_th(addr: int):
    cmd = [
        "mbpoll", "-m", "rtu",
        "-a", str(addr),
        "-b", str(MODBUS_BAUD),
        "-d", "8", "-s", "1", "-P", "none",
        "-t", "4", "-0", "-r", "0", "-c", "2", "-1",
        MODBUS_DEV,
    ]
    cp = subprocess.run(cmd, capture_output=True, text=True, timeout=max(0.5, MODBUS_TIMEOUT_S))
    out = (cp.stdout or "") + "\n" + (cp.stderr or "")
    if cp.returncode != 0:
        raise RuntimeError(f"rc={cp.returncode} {_mbpoll_last_lines(out)}".strip())
    m0 = re.search(r"^\[0\]:\s*([0-9]+)\s*$", out, flags=re.M)
    m1 = re.search(r"^\[1\]:\s*([0-9]+)\s*$", out, flags=re.M)
    if not (m0 and m1):
        raise RuntimeError(f"parse {_mbpoll_last_lines(out)}".strip())
    rh10 = int(m0.group(1))
    t10 = int(m1.group(1))
    return (t10 / 10.0, rh10 / 10.0)

def _modbus_update_cache():
    if not MODBUS_ENABLE:
        return
    now = time.time()

    with _MODBUS_LOCK:
        ts = float(_MODBUS_LAST.get("ts", 0.0))
        if _MODBUS_LAST.get("busy"):
            return
        if (now - ts) < max(0.5, MODBUS_POLL_S):
            return
        _MODBUS_LAST["busy"] = True

    def _read_with_retry(addr: int, tag: str):
        last_exc = None
        for i in range(max(1, MODBUS_RETRIES)):
            try:
                return _mbpoll_read_th(addr), None
            except Exception as e:
                last_exc = e
                time.sleep(0.08 + 0.05 * i)
        return None, f"{tag}:{last_exc}"

    err_parts = []
    pod, e1 = _read_with_retry(MODBUS_ADDR_PODAJNIK, "pod")
    if e1:
        err_parts.append(e1)

    if MODBUS_INTER_DELAY_S > 0:
        time.sleep(MODBUS_INTER_DELAY_S)

    zew, e2 = _read_with_retry(MODBUS_ADDR_ZEW, "zew")
    if e2:
        err_parts.append(e2)

    with _MODBUS_LOCK:
        _MODBUS_LAST["ts"] = float(now)
        _MODBUS_LAST["err"] = "; ".join(err_parts) if err_parts else None

        if pod is not None:
            _MODBUS_LAST["pod_t"] = float(pod[0])
            _MODBUS_LAST["pod_h"] = float(pod[1])
            _MODBUS_LAST["pod_rc"] = int(_MODBUS_LAST.get("pod_rc", 0)) + 1

        if zew is not None:
            _MODBUS_LAST["zew_t"] = float(zew[0])
            _MODBUS_LAST["zew_h"] = float(zew[1])
            _MODBUS_LAST["zew_rc"] = int(_MODBUS_LAST.get("zew_rc", 0)) + 1

        _MODBUS_LAST["busy"] = False

def _is_na(v) -> bool:
    return v is None or (isinstance(v, str) and v.strip().upper() == "NA")

def _modbus_merge_into(data: dict):
    if not isinstance(data, dict):
        return

    _modbus_update_cache()
    with _MODBUS_LOCK:
        mb = dict(_MODBUS_LAST)

    data["modbus_ts"] = mb.get("ts")
    if mb.get("err"):
        data["modbus_err"] = mb.get("err")
    else:
        data.pop("modbus_err", None)

    if mb.get("pod_t") is not None and _is_na(data.get("PODAJNIK_T")):
        data["PODAJNIK_T"] = mb["pod_t"]
    if mb.get("pod_h") is not None and _is_na(data.get("PODAJNIK_H")):
        data["PODAJNIK_H"] = mb["pod_h"]
    data["PODAJNIK_RC"] = int(mb.get("pod_rc", 0))

    if mb.get("zew_t") is not None and _is_na(data.get("ZEW_T")):
        data["ZEW_T"] = mb["zew_t"]
    if mb.get("zew_h") is not None and _is_na(data.get("ZEW_H")):
        data["ZEW_H"] = mb["zew_h"]
    data["ZEW_RC"] = int(mb.get("zew_rc", 0))

    data["podajnik_t"] = data.get("PODAJNIK_T")
    data["podajnik_h"] = data.get("PODAJNIK_H")
    data["podajnik_rc"] = data.get("PODAJNIK_RC")
    data["zew_t"] = data.get("ZEW_T")
    data["zew_h"] = data.get("ZEW_H")
    data["zew_rc"] = data.get("ZEW_RC")

def _v1_status_poller():
    while True:
        host = globals().get("STM_HOST", "192.168.50.2")
        port = int(globals().get("STM_PORT", 5000))
        lk = globals().get("lock", None)
        # ignore asyncio locks in poller thread
        try:
            if lk and getattr(lk.__class__, "__module__", "").startswith("asyncio"):
                lk = None
        except Exception:
            pass

        got = True
        if lk:
            try:
                got = lk.acquire(timeout=0.12)
            except TypeError:
                lk.acquire()
                got = True

        try:
            if not got:
                raise RuntimeError("busy")
            raw = _v1_fetch_raw(host, port, timeout_s=8.0)
            data = _v1_parse_raw(raw)
            try:
                _modbus_merge_into(data)
            except Exception:
                pass
            now_ts = _v1_time.time()
            with _STATUS_LOCK_V1:
                prev = _STATUS_CACHE_V1.get("data")
            _v1_hold_last_sensor_values(data, prev, now_ts)
            with _STATUS_LOCK_V1:
                _STATUS_CACHE_V1["data"] = data
                _STATUS_CACHE_V1["ts"] = now_ts
                _STATUS_CACHE_V1["err"] = None
        except Exception as e:
            with _STATUS_LOCK_V1:
                _STATUS_CACHE_V1["err"] = str(e)
        finally:
            if lk and got:
                try: lk.release()
                except Exception: pass

        _v1_time.sleep(2.0)

def _v1_ensure_poller():
    global _STATUS_POLLER_STARTED_V1
    if not _STATUS_POLLER_STARTED_V1:
        t = _v1_threading.Thread(target=_v1_status_poller, daemon=True)
        t.start()
        _STATUS_POLLER_STARTED_V1 = True

@app.get("/api/status")
def api_status():
    """PATCH_STATUS_POLLER_V1"""
    _v1_ensure_poller()

    now = _v1_time.time()
    with _STATUS_LOCK_V1:
        data = _STATUS_CACHE_V1["data"]
        ts = _STATUS_CACHE_V1["ts"]
        err = _STATUS_CACHE_V1["err"]

    if not data:
        o = _v1_base_status()
        o["ok"] = False
        o["source"] = "mock"
        o["error"] = f"no data yet; last_err={err or 'none'}"
        o["ts"] = now
        return o

    out = _v1_base_status()
    out.update(dict(data))
    age = max(0.0, now - (ts or now))
    stale = (age > 12.0) or (err is not None)

    out["ok"] = True
    out["stale"] = bool(stale)
    out["stale_age_s"] = float(age)
    out["ts"] = now

    # UWAGA: nie zwracamy 'error' przy ok==True (UI ma czerwony stan)
    out.pop("error", None)
    if stale and err:
        out["warn"] = f"exc:{err}"
    else:
        out.pop("warn", None)

    out["source"] = "stm" if not stale else "cache"

    # Ensure Modbus TH fields are present in API output even if cache was built without them.
    try:
        _modbus_merge_into(out)
    except Exception as _e:
        out["modbus_err"] = f"api_merge:{_e}"

    return out








@app.get("/api/history")
def api_history(hours: float = 24.0, max_points: int = 5000):
    """
    Historia do wykresu (z SSD, pliki dzienne JSONL).

    Parametry:
    - hours: ile godzin wstecz (np. 24, 168 dla 7 dni)
    - max_points: limit punktów (UI i tak prosi o limit; robimy downsample stride)
    """
    try:
        hours_f = float(hours)
    except Exception:
        hours_f = 24.0
    if hours_f <= 0:
        hours_f = 0.01
    # bezpieczny limit (60 dni) — w razie błędnych parametrów
    hours_f = min(hours_f, 24.0 * 60.0)

    now = time.time()
    start_ts = now - hours_f * 3600.0

    # 1) preferujemy dysk (SSD)
    pts = load_history_range(start_ts, now)

    # 2) fallback: jeśli dysk jeszcze pusty (np. świeży start), bierz RAM
    if not pts:
        with _history_lock:
            pts = [p for p in _history if float(p.get("ts", 0.0)) >= start_ts]

    total = len(pts)
    pts_ds, stride = downsample_points(pts, int(max_points))

    # zostawiamy w punktach tylko temperatury: temp_c i *_c (plus ts)
    out_points = []
    for p in pts_ds:
        try:
            ts = float(p.get("ts", 0.0))
        except Exception:
            continue
        o = {"ts": ts}
        for k, v in p.items():
            if k == "ts":
                continue
            if k == "temp_c" or (isinstance(k, str) and k.endswith("_c")):
                if v is None:
                    o[k] = None
                else:
                    try:
                        o[k] = float(v)
                    except Exception:
                        o[k] = None
        # temp_c jest nadal główną serią wykresu
        # uzupełnij brakujące temperatury (stare wpisy historii mogą nie mieć tych pól)
        for k in ALL_TEMP_KEYS:
            if k not in o:
                o[k] = None

        if "temp_c" in o:
            out_points.append(o)

    return {
        "source": "disk" if total else "ram",
        "hours": hours_f,
        "start_ts": start_ts,
        "end_ts": now,
        "sample_period_s": SAMPLE_PERIOD_S,
        "returned_points": len(out_points),
        "stride": stride,
        "points": out_points,
    }


@app.get("/api/setpoints")
def get_setpoints():
    return {"setpoints": SETPOINTS.model_dump(), "updated_at": SETPOINTS_UPDATED_AT}

@app.post("/api/setpoints")
def set_setpoints(sp: Setpoints):
    global SETPOINTS, SETPOINTS_UPDATED_AT
    SETPOINTS = sp
    SETPOINTS_UPDATED_AT = time.time()
    return {"ok": True, "setpoints": SETPOINTS.model_dump(), "updated_at": SETPOINTS_UPDATED_AT}

@app.post("/api/setpoints/apply")
def apply_setpoints():
    return {"ok": True, "sent_to_stm": False, "message": "Zastosowano lokalnie (mock).", "ts": time.time()}

# ---------- UI ----------
@app.get("/ui", response_class=HTMLResponse)
def ui_home(request: Request, _user: str = Depends(ui_auth)):
    return templates.TemplateResponse("index.html", {"request": request})

@app.get("/", response_class=JSONResponse)
def root():
    return {"ok": True, "service": "sure-ctrl", "ui": "/ui", "status": "/api/status", "history": "/api/history"}
