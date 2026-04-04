import os
import json
import time
import socket
import random
import math
import asyncio
import threading
import urllib.request
import urllib.error
import urllib.parse
import tempfile
import zipfile
import base64
import hashlib
import hmac
import secrets
import html
from collections import deque
from typing import Optional, Deque, Dict, Any, List, Tuple, Mapping, Set
from pathlib import Path
from fastapi import FastAPI, Depends, HTTPException, Request
from fastapi.responses import HTMLResponse, JSONResponse, FileResponse, RedirectResponse
from fastapi.security import HTTPBasic, HTTPBasicCredentials
from fastapi.templating import Jinja2Templates
from pydantic import BaseModel, Field
from datetime import datetime, timedelta
from starlette.background import BackgroundTask
app = FastAPI(title="SURE Control", version="0.3.0")
import os, socket, re
from fastapi import HTTPException


def _ui_auth_dep(request: Request) -> str:
    return ui_auth(request)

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
    "co_dom_c",
    "z_warsztat_c",
    # DS18 (8 kanałów): mapowanie publikowane jako D4..D10
    "cwu_c",
    "zcwu_c",
    "p_cwu_c",
    "p_cyrkulacja_c",
    "p_dom_c",
    "p_psiarnia_c",
    "zew_temp_c",
    "fuel_temp_c",
]

ALL_HUMIDITY_KEYS = [
    "zew_rh_pct",
    "fuel_rh_pct",
]

SENSOR_HEALTH_ENABLE_ZEW = os.environ.get("SURE_SENSOR_HEALTH_ZEW_ENABLE", "0") == "1"
SENSOR_HEALTH_ENABLE_FUEL = os.environ.get("SURE_SENSOR_HEALTH_FUEL_ENABLE", "0") == "1"

SENSOR_HEALTH_SPECS = [
    {"id": "boiler", "label": "Piec", "keys": ("temp_c",)},
    {"id": "spaliny", "label": "Spaliny", "keys": ("spaliny_c",)},
    {"id": "tunel_przod", "label": "Tunel przod", "keys": ("tunel_przod_c",)},
    {"id": "tunel_srodek", "label": "Tunel srodek", "keys": ("tunel_srodek_c",)},
    {"id": "co_dom", "label": "CO dom", "keys": ("co_dom_c",)},
    {"id": "z_warsztat", "label": "Z warsztat", "keys": ("z_warsztat_c",)},
    {"id": "cwu", "label": "CWU", "keys": ("cwu_c",)},
    {"id": "zcwu", "label": "Z CWU", "keys": ("zcwu_c",)},
    {"id": "p_dom", "label": "P dom", "keys": ("p_dom_c",)},
    {"id": "p_psiarnia", "label": "P psiarnia", "keys": ("p_psiarnia_c",)},
]
if SENSOR_HEALTH_ENABLE_ZEW:
    SENSOR_HEALTH_SPECS.append({"id": "zew", "label": "Zewnatrz", "keys": ("zew_temp_c", "zew_rh_pct")})
if SENSOR_HEALTH_ENABLE_FUEL:
    SENSOR_HEALTH_SPECS.append({"id": "fuel", "label": "Paliwo", "keys": ("fuel_temp_c", "fuel_rh_pct")})

PODAJNIK_EVENTS_PATH = Path(os.environ.get("PODAJNIK_EVENTS_PATH", "/opt/sure-ctrl/data/podajnik_events.jsonl"))
PUMP_EVENTS_PATH = Path(os.environ.get("PUMP_EVENTS_PATH", "/opt/sure-ctrl/data/pump_events.jsonl"))
RELAY_EVENTS_PATH = Path(os.environ.get("RELAY_EVENTS_PATH", "/opt/sure-ctrl/data/relay_events.jsonl"))
STM_RESET_EVENTS_PATH = Path(os.environ.get("STM_RESET_EVENTS_PATH", "/opt/sure-ctrl/data/stm_reset_events.jsonl"))
SETPOINTS_AUDIT_FILE = Path(os.environ.get("SETPOINTS_AUDIT_PATH", "/opt/sure-ctrl/data/setpoints_audit.jsonl"))
CONTROL_AUDIT_PATH = Path(os.environ.get("CONTROL_AUDIT_PATH", "/opt/sure-ctrl/data/boiler_control_audit.jsonl"))
STATUS_TRANSITIONS_PATH = Path(os.environ.get("STATUS_TRANSITIONS_PATH", "/opt/sure-ctrl/data/status_transition_events.jsonl"))
STM_EVENTS_PATH = Path(os.environ.get("STM_EVENTS_PATH", "/opt/sure-ctrl/data/stm_events.jsonl"))
SENSOR_HEALTH_RESET_PATH = Path(os.environ.get("SENSOR_HEALTH_RESET_PATH", "/opt/sure-ctrl/data/sensor_health_reset.json"))
JSLOG_PATH = Path(os.environ.get("JSLOG_PATH", "/opt/sure-ctrl/data/jslog.jsonl"))


_disk_history_lock = threading.Lock()
_sensor_health_reset_lock = threading.Lock()
_last_disk_write_ts = 0.0
_last_cleanup_ts = 0.0


def _ensure_history_dir() -> None:
    HISTORY_DIR.mkdir(parents=True, exist_ok=True)


def _history_file_for_ts(ts_s: float) -> Path:
    # lokalny czas RPi
    dt = datetime.fromtimestamp(ts_s)
    return HISTORY_DIR / f"{dt:%Y-%m-%d}.jsonl"


def _append_jsonl(path: Path, obj: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    line = json.dumps(obj, ensure_ascii=False, separators=(",", ":"))
    with path.open("a", encoding="utf-8") as f:
        f.write(line + "\n")


def _sensor_health_get_reset_info() -> Dict[str, Any]:
    path = SENSOR_HEALTH_RESET_PATH
    try:
        raw = json.loads(path.read_text(encoding="utf-8"))
    except Exception:
        return {"ts": 0.0, "user": ""}

    try:
        ts = float(raw.get("ts") or 0.0)
    except Exception:
        ts = 0.0
    if not math.isfinite(ts) or ts <= 0:
        ts = 0.0
    user = str(raw.get("user") or "").strip()
    return {"ts": ts, "user": user}


def _sensor_health_set_reset_info(ts: float, user: str) -> Dict[str, Any]:
    try:
        clean_ts = float(ts)
    except Exception:
        clean_ts = time.time()
    if not math.isfinite(clean_ts) or clean_ts <= 0:
        clean_ts = time.time()
    clean_user = str(user or "").strip()
    payload = {"ts": clean_ts, "user": clean_user}
    path = SENSOR_HEALTH_RESET_PATH
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp_path = None

    with _sensor_health_reset_lock:
        fd, tmp_path = tempfile.mkstemp(prefix="sensor_health_reset_", suffix=".json", dir=str(path.parent))
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as f:
                json.dump(payload, f, ensure_ascii=False, separators=(",", ":"))
            os.replace(tmp_path, path)
            tmp_path = None
        finally:
            if tmp_path:
                try:
                    os.unlink(tmp_path)
                except Exception:
                    pass
    return payload


def _sensor_alias_value(data: Mapping[str, Any], *keys: str) -> Optional[float]:
    for key in keys:
        if not key:
            continue
        val = data.get(key)
        if val is None:
            continue
        if isinstance(val, str) and val.strip().upper() in ("", "NA", "N/A", "ERR", "-"):
            continue
        try:
            return float(val)
        except Exception:
            continue
    return None


def _apply_environment_sensor_aliases(data: dict) -> dict:
    if not isinstance(data, dict):
        return data

    zew_t = _sensor_alias_value(data, "zew_temp_c", "ZEW_T", "zew_t")
    zew_h = _sensor_alias_value(data, "zew_rh_pct", "ZEW_H", "zew_h")
    fuel_t = _sensor_alias_value(data, "fuel_temp_c", "PODAJNIK_T", "podajnik_t")
    fuel_h = _sensor_alias_value(data, "fuel_rh_pct", "PODAJNIK_H", "podajnik_h")

    data["zew_temp_c"] = zew_t
    data["zew_rh_pct"] = zew_h
    data["fuel_temp_c"] = fuel_t
    data["fuel_rh_pct"] = fuel_h
    return data


def _apply_raw_sensor_rcs(data: dict) -> dict:
    if not isinstance(data, dict):
        return data
    raw = str(data.get("received_raw") or "")
    if not raw:
        return data
    for key, out_key in (
        ("PODAJNIK_RC", "PODAJNIK_RC"),
        ("ZEW_RC", "ZEW_RC"),
    ):
        m = re.search(rf"(?m)^{re.escape(key)}=(-?\d+)\s*$", raw)
        if not m:
            continue
        try:
            val = int(m.group(1))
        except Exception:
            continue
        data[out_key] = val
        if out_key == "PODAJNIK_RC":
            data["podajnik_rc"] = val
        elif out_key == "ZEW_RC":
            data["zew_rc"] = val
    return data


def _apply_live_th_visibility(data: dict) -> dict:
    if not isinstance(data, dict):
        return data

    raw = str(data.get("received_raw") or "")

    def _raw_int(key: str):
        if not raw:
            return None
        m = re.search(rf"(?m)^{re.escape(key)}=(-?\d+)\s*$", raw)
        if not m:
            return None
        try:
            return int(m.group(1))
        except Exception:
            return None

    def _invalidate(slot_valid_key: str, slot_down_key: str, slot_rec_key: str, rc_key: str, value_keys):
        rc = data.get(rc_key)
        try:
            rc = int(rc) if rc is not None else None
        except Exception:
            rc = None
        if rc is None:
            rc = _raw_int(rc_key)

        valid = _raw_int(slot_valid_key)
        if valid is None:
            try:
                valid = int(data.get(slot_valid_key))
            except Exception:
                valid = None

        down = _raw_int(slot_down_key)
        if down is None:
            try:
                down = int(data.get(slot_down_key))
            except Exception:
                down = None

        rec = _raw_int(slot_rec_key)
        if rec is None:
            try:
                rec = int(data.get(slot_rec_key))
            except Exception:
                rec = None

        # Disabled TH slots on STM report all quality flags as 0 and should
        # not surface as active sensor errors in the API/UI.
        if valid == 0 and down == 0 and rec == 0:
            data[rc_key] = None
            if rc_key == "PODAJNIK_RC":
                data["podajnik_rc"] = None
            elif rc_key == "ZEW_RC":
                data["zew_rc"] = None
            for key in value_keys:
                data[key] = None
            return

        if (rc is not None and rc != 0) or (valid is not None and valid == 0):
            for key in value_keys:
                data[key] = None

    _invalidate(
        "Q_TH_1_V",
        "Q_TH_1_DN",
        "Q_TH_1_REC",
        "PODAJNIK_RC",
        ("PODAJNIK_T", "PODAJNIK_H", "podajnik_t", "podajnik_h", "fuel_temp_c", "fuel_rh_pct"),
    )
    _invalidate(
        "Q_TH_2_V",
        "Q_TH_2_DN",
        "Q_TH_2_REC",
        "ZEW_RC",
        ("ZEW_T", "ZEW_H", "zew_t", "zew_h", "zew_temp_c", "zew_rh_pct"),
    )
    return data


_BOILER_MODE_NAMES = {
    0: "OFF",
    1: "AUTO",
    2: "MANUAL",
}

_BOILER_STATE_NAMES = {
    0: "OFF",
    1: "IGN_PURGE",
    2: "IGNITION",
    3: "RETRY_PURGE",
    4: "WARMUP",
    5: "HOLD",
    6: "BURNOUT",
    7: "ALARM",
}

_BOILER_ALARM_NAMES = {
    0: "NONE",
    1: "TEMP_INVALID",
    2: "OVERHEAT",
    3: "IGNITION_FAIL",
    4: "OUTPUT_MISMATCH",
    5: "HW_FAILSAFE",
    6: "TEMP_DEGRADED_LONG",
}

_BOILER_TRANSITION_REASON_NAMES = {
    0: "none",
    1: "boot_init",
    2: "mode_switch",
    3: "user_start",
    4: "user_stop",
    5: "purge_done",
    6: "flame_detected",
    7: "ign_retry",
    8: "ign_fail",
    9: "retry_purge_done",
    10: "target_reached",
    11: "hyst_low_reheat",
    12: "burnout_done",
    13: "temp_degraded_long",
    14: "temp_invalid",
    15: "overheat",
    16: "autostart_resume",
    17: "alarm_reset",
    18: "start_interlock",
    19: "output_mismatch",
    20: "hw_failsafe",
    21: "overheat_clear",
}

_CRITICAL_AUDIT_PATHS = {
    "/api/control/boiler",
    "/api/boiler/start",
    "/api/boiler/stop",
    "/api/boiler/alarm_reset",
    "/api/boiler/manual_on",
    "/api/boiler/manual_off",
    "/api/boiler/manual_exit",
    "/api/pumps/intent",
    "/api/control/pumps/intent",
    "/api/setpoints",
    "/api/setpoints/apply",
    "/api/config",
}


def _json_safe_clone(obj: Any) -> Any:
    try:
        return json.loads(json.dumps(obj, ensure_ascii=False, default=str))
    except Exception:
        return obj


def _status_snapshot_for_audit(snap: Any) -> Optional[Dict[str, Any]]:
    if snap is None:
        return None
    if hasattr(snap, "model_dump"):
        try:
            snap = snap.model_dump()
        except Exception:
            snap = None
    if not isinstance(snap, dict):
        return None
    return _json_safe_clone(snap)


def _decode_basic_auth_user(request: Request) -> Optional[str]:
    try:
        auth = str(request.headers.get("authorization") or "")
        if not auth.lower().startswith("basic "):
            return None
        raw = base64.b64decode(auth.split(" ", 1)[1]).decode("utf-8", errors="ignore")
        return raw.split(":", 1)[0] if ":" in raw else raw
    except Exception:
        return None


def _should_audit_request(path: str, method: str) -> bool:
    p = str(path or "")
    m = str(method or "").upper()
    if m not in ("POST", "PUT", "PATCH", "DELETE"):
        return False
    if p in _CRITICAL_AUDIT_PATHS:
        return True
    return p.startswith("/api/rl/") or p.startswith("/api/vfd/hz/")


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
    for k in ("fan", "vfd_freq_hz"):
        v = status.get(k, None)
        if v is None:
            sample[k] = None
            continue
        try:
            sample[k] = int(v) if k == "fan" else round(float(v), 2)
        except Exception:
            sample[k] = None
    for k in ALL_HUMIDITY_KEYS:
        v = status.get(k, None)
        if v is None:
            sample[k] = None
            continue
        try:
            sample[k] = round(float(v), 2)
        except Exception:
            sample[k] = None
    for k in ("flame_sensor_valid", "flame_sensor", "flame_sensor_raw", "flame_sensor_ao", "flame_sensor_uptime_s", "flame_sensor_rc"):
        v = status.get(k, None)
        if v is None:
            sample[k] = None
            continue
        try:
            sample[k] = int(v)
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


def load_history_range_merged(start_ts: float, end_ts: float) -> List[Dict[str, Any]]:
    """
    Łączy historię z dysku i świeże punkty z RAM.
    To jest ważne dla wykresów live: jeśli plik dzienny jest opóźniony albo
    serwis był restartowany, nie chcemy urywać wykresu na starym końcu danych.
    """
    disk_pts = load_history_range(start_ts, end_ts)
    with _history_lock:
        mem_pts = [
            dict(p)
            for p in _history
            if start_ts <= float(p.get("ts", 0.0)) <= end_ts
        ]

    merged: Dict[float, Dict[str, Any]] = {}
    for src in (disk_pts, mem_pts):
        for p in src:
            try:
                ts = float(p.get("ts", 0.0))
            except Exception:
                continue
            # RAM ma pierwszeństwo nad dyskiem dla tego samego timestampu.
            merged[ts] = dict(p)

    return [merged[k] for k in sorted(merged.keys())]


_HIST_ZERO_REPAIR_CFG = {
    "temp_c": {"suspect_c": 0.1, "recover_c": 5.0, "neighbor_diff_c": 12.0},
    "spaliny_c": {"suspect_c": 10.0, "recover_c": 20.0, "neighbor_diff_c": 60.0},
    "tunel_tyl_c": {"suspect_c": 5.0, "recover_c": 5.0, "neighbor_diff_c": 15.0},
    "tunel_srodek_c": {"suspect_c": 5.0, "recover_c": 5.0, "neighbor_diff_c": 15.0},
    "tunel_przod_c": {"suspect_c": 5.0, "recover_c": 5.0, "neighbor_diff_c": 15.0},
    "cwu_c": {"suspect_c": 2.0, "recover_c": 5.0, "neighbor_diff_c": 12.0},
    "zcwu_c": {"suspect_c": 2.0, "recover_c": 5.0, "neighbor_diff_c": 12.0},
    "co_dom_c": {"suspect_c": 2.0, "recover_c": 5.0, "neighbor_diff_c": 12.0},
    "z_warsztat_c": {"suspect_c": 2.0, "recover_c": 5.0, "neighbor_diff_c": 12.0},
    "bufor_c": {"suspect_c": 2.0, "recover_c": 5.0, "neighbor_diff_c": 12.0},
}
_HIST_ZERO_REPAIR_MAX_RUN = 1200
_HIST_ZERO_REPAIR_MAX_GAP_S = 180.0
_HIST_ZERO_REPAIR_NEIGHBOR_WINDOW = 120
_HIST_ZERO_REPAIR_MAX_RUN_DURATION_S = 1800.0


def _repair_history_zero_glitches(pts: List[Dict[str, Any]]) -> List[Dict[str, Any]]:
    return pts


def _repair_history_zero_glitches_multi(pts: List[Dict[str, Any]], passes: int = 4) -> List[Dict[str, Any]]:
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

# Compatibility aliases used by older patches (status poller / stm_netcmd wrappers).
if globals().get('stm_netcmd_lock') is None:
    globals()['stm_netcmd_lock'] = _SURE_STM_NETCMD_LOCK
if globals().get('lock') is None:
    globals()['lock'] = _SURE_STM_NETCMD_LOCK

try:
    _STM_WRITE_SUSPEND_UNTIL
except NameError:
    _STM_WRITE_SUSPEND_UNTIL = 0.0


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


def _stm_is_read_cmd(cmd: str) -> bool:
    head = str(cmd or "").strip().upper()
    return (
        head.startswith("GET")
        or head.startswith("DS18SCAN")
        or head.startswith("DS18 ")
    )


def _stm_mark_write_window(duration_s: float = 1.8) -> None:
    global _STM_WRITE_SUSPEND_UNTIL
    try:
        until = time.time() + max(0.4, float(duration_s))
    except Exception:
        until = time.time() + 1.8
    if until > float(_STM_WRITE_SUSPEND_UNTIL):
        _STM_WRITE_SUSPEND_UNTIL = until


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
        got_any = False
        s = socket.create_connection((host, port), timeout=timeout_s)
        try:
            s.settimeout(0.25)
            s.sendall(line.encode('utf-8', errors='replace'))
            try:
                s.shutdown(socket.SHUT_WR)
            except Exception:
                pass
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
                except socket.timeout:
                    # Wait for the first byte up to the full deadline, but once
                    # the reply starts draining, stop on the first quiet window.
                    if got_any:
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
        if not _stm_is_read_cmd(cmd):
            _stm_mark_write_window()
        return _do()
    # Serialize access to STM netcmd (single-connection server)
    with lock:
        if not _stm_is_read_cmd(cmd):
            _stm_mark_write_window()
    return _do()

_TH_DIRECT_ADDR = int(os.environ.get("SURE_TH_DIRECT_ADDR", "0") or 0)
_TH_DIRECT_MIN_INTERVAL_S = float(os.environ.get("SURE_TH_DIRECT_MIN_INTERVAL_S", "120") or 120.0)
_TH_DIRECT_HOLD_S = float(os.environ.get("SURE_TH_DIRECT_HOLD_S", "600") or 600.0)
_TH_DIRECT_CACHE = {"ts": 0.0, "hum10": None, "temp10": None, "fmt": None}
_TH_DIRECT_LAST_ATTEMPT_S = 0.0


def _u16_bswap_py(v: int) -> int:
    v = int(v) & 0xFFFF
    return ((v & 0xFF) << 8) | ((v >> 8) & 0xFF)


def _th_direct_decode(raw0: int, raw1: int):
    cands = (
        (int(raw0) & 0xFFFF, int(raw1)),
        (_u16_bswap_py(raw0), _u16_bswap_py(raw1)),
        (int(raw1) & 0xFFFF, int(raw0)),
        (_u16_bswap_py(raw1), _u16_bswap_py(raw0)),
    )
    valid = []
    prev_h = _TH_DIRECT_CACHE.get("hum10")
    prev_t = _TH_DIRECT_CACHE.get("temp10")
    for idx, (hum10, temp10_raw) in enumerate(cands):
        temp10 = int(temp10_raw)
        if temp10 >= 0x8000:
            temp10 -= 0x10000
        if 0 <= hum10 <= 1000 and -500 <= temp10 <= 1500:
            score = idx
            if _v1_is_finite_number(prev_h) and _v1_is_finite_number(prev_t):
                score = abs(int(hum10) - int(prev_h)) + abs(int(temp10) - int(prev_t))
            valid.append((score, idx, int(hum10), int(temp10)))
    if not valid:
        return None
    valid.sort(key=lambda item: (item[0], item[1]))
    _, idx, hum10, temp10 = valid[0]
    return {"fmt": idx, "hum10": hum10, "temp10": temp10}


def _apply_th_direct_cache(out: dict, now_ts: float) -> bool:
    ts = float(_TH_DIRECT_CACHE.get("ts") or 0.0)
    hum10 = _TH_DIRECT_CACHE.get("hum10")
    temp10 = _TH_DIRECT_CACHE.get("temp10")
    if ts <= 0.0 or (now_ts - ts) > _TH_DIRECT_HOLD_S:
        return False
    if not (_v1_is_finite_number(hum10) and _v1_is_finite_number(temp10)):
        return False
    hum10 = int(hum10)
    temp10 = int(temp10)
    out["zew_temp_c"] = round(temp10 / 10.0, 1)
    out["zew_rh_pct"] = round(hum10 / 10.0, 1)
    out["ZEW_T"] = out["zew_temp_c"]
    out["ZEW_H"] = out["zew_rh_pct"]
    out["ZEW_RC"] = 0
    return True


def _rescue_th141_values(out: dict, now_ts: float) -> None:
    global _TH_DIRECT_LAST_ATTEMPT_S
    if not isinstance(out, dict):
        return
    if _TH_DIRECT_ADDR <= 0:
        return
    have_temp = _v1_is_finite_number(out.get("zew_temp_c")) or _v1_is_finite_number(out.get("ZEW_T"))
    have_hum = _v1_is_finite_number(out.get("zew_rh_pct")) or _v1_is_finite_number(out.get("ZEW_H"))
    if have_temp and have_hum:
        temp10 = int(round(float(out.get("zew_temp_c", out.get("ZEW_T"))) * 10.0))
        hum10 = int(round(float(out.get("zew_rh_pct", out.get("ZEW_H"))) * 10.0))
        _TH_DIRECT_CACHE.update({"ts": float(now_ts), "hum10": hum10, "temp10": temp10})
        return

    if _apply_th_direct_cache(out, now_ts):
        return

    if (float(now_ts) - float(_TH_DIRECT_LAST_ATTEMPT_S)) < _TH_DIRECT_MIN_INTERVAL_S:
        return
    _TH_DIRECT_LAST_ATTEMPT_S = float(now_ts)

    decoded = None
    for attempt in range(3):
        try:
            raw = stm_netcmd(f"MBBUF {_TH_DIRECT_ADDR} 3 0 2", timeout_s=4.0)
        except Exception:
            raw = ""
        kv = {}
        for line in str(raw or "").splitlines():
            if "=" not in line:
                continue
            k, v = line.split("=", 1)
            kv[k.strip()] = v.strip()
        rc = _cfg_num_int(kv.get("MBBUF_RC"), None)
        raw0 = _cfg_num_int(kv.get("MBBUF_R0"), None)
        raw1 = _cfg_num_int(kv.get("MBBUF_R1"), None)
        if rc == 0 and raw0 is not None and raw1 is not None:
            decoded = _th_direct_decode(raw0, raw1)
            if decoded:
                break
        if attempt < 2:
            time.sleep(0.8)
    if not decoded:
        _apply_th_direct_cache(out, now_ts)
        return

    _TH_DIRECT_CACHE.update({
        "ts": float(now_ts),
        "hum10": int(decoded["hum10"]),
        "temp10": int(decoded["temp10"]),
        "fmt": int(decoded["fmt"]),
    })
    out["zew_temp_c"] = round(int(decoded["temp10"]) / 10.0, 1)
    out["zew_rh_pct"] = round(int(decoded["hum10"]) / 10.0, 1)
    out["ZEW_T"] = out["zew_temp_c"]
    out["ZEW_H"] = out["zew_rh_pct"]
    out["ZEW_RC"] = 0

def _parse_ok_or_raise(resp: str) -> str:
    s = (resp or "").strip()
    if s.startswith("OK"):
        return s
    if s.startswith("ERR") or s == "":
        raise HTTPException(status_code=502, detail=f"STM returned: {s or '<empty>'}")
    return s

def _relay_state_from_text(raw: str, ch: int) -> Optional[int]:
    try:
        ch_i = int(ch)
    except Exception:
        return None
    if not raw:
        return None
    m = re.search(rf"(?m)^R{ch_i}\s*=\s*([01])\s*$", str(raw))
    if not m:
        return None
    try:
        return int(m.group(1))
    except Exception:
        return None

def _verify_relay_state(ch: int, expected: int, timeout_s: float = 0.7) -> Tuple[bool, Optional[int]]:
    deadline = time.time() + max(0.5, float(timeout_s))
    last_seen: Optional[int] = None
    while time.time() < deadline:
        try:
            raw = stm_netcmd("GETS", timeout_s=1.6) or ""
            got = _relay_state_from_text(raw, ch)
            if got in (0, 1):
                last_seen = int(got)
                if last_seen == int(expected):
                    return True, last_seen
        except Exception:
            pass
        time.sleep(0.08)
    return False, last_seen

# --- NOWE ENDPOINTY ---
# WAŻNE: jeśli masz BasicAuth na istniejących endpointach,
# skopiuj ten sam Depends(...) do poniższych funkcji.

def _send_rl_now(addr: int, ch: int, state: str) -> Dict[str, Any]:
    # Send relay command in STM-compatible format through shared STM lock.
    # This avoids poller/read collisions that caused temporary ERR states.

    try:
        addr_i = int(addr)
        ch_i = int(ch)
    except Exception:
        raise HTTPException(status_code=400, detail="addr/ch must be integers")

    st = str(state or "").strip().upper()
    if st in ("1", "ON", "TRUE"):
        relay_v = 1
    elif st in ("0", "OFF", "FALSE"):
        relay_v = 0
    else:
        raise HTTPException(status_code=400, detail="state must be ON/OFF/1/0")

    if ch_i < 1 or ch_i > 16:
        raise HTTPException(status_code=400, detail="ch must be in range 1..16")

    # STM netcmd parser supports: "SET Rn 0/1" and "Rn=0/1".
    # Keep /api/rl path shape for compatibility; addr is ignored by STM command parser.
    cmd = f"SET R{ch_i} {relay_v}"
    last_err: Optional[str] = None
    last_seen: Optional[int] = None

    max_attempts = 8 if relay_v == 1 else 5
    for attempt in range(1, max_attempts + 1):
        sent_via = "netcmd"
        try:
            raw_cmd = stm_netcmd(cmd, timeout_s=1.2) or ""
        except Exception as e_cmd:
            # Legacy fallback: some firmwares close quickly on SET.
            sent_via = "send_only"
            try:
                _sure__stm_send_only(cmd, timeout=1.0)
                raw_cmd = ""
            except Exception as e_send:
                last_err = f"{type(e_cmd).__name__}: {e_cmd}; fallback={type(e_send).__name__}: {e_send}"
                time.sleep(0.06 + (attempt * 0.05))
                continue

        got_inline = _relay_state_from_text(raw_cmd, ch_i)
        if got_inline in (0, 1):
            last_seen = int(got_inline)
            if last_seen == relay_v:
                host, port = _sure__stm_host_port()
                return {
                    "ok": True,
                    "applied": True,
                    "sent": True,
                    "sent_via": sent_via,
                    "cmd": cmd,
                    "host": host,
                    "port": int(port),
                    "addr_ignored": addr_i,
                    "attempt": attempt,
                    "actual": last_seen,
                    "verified": "inline",
                }

        base_verify = 0.35 if relay_v == 1 else 0.28
        ok, got = _verify_relay_state(ch_i, relay_v, timeout_s=base_verify + (attempt * 0.12))
        if got in (0, 1):
            last_seen = int(got)
        if ok:
            host, port = _sure__stm_host_port()
            return {
                "ok": True,
                "applied": True,
                "sent": True,
                "sent_via": sent_via,
                "cmd": cmd,
                "host": host,
                "port": int(port),
                "addr_ignored": addr_i,
                "attempt": attempt,
                "actual": int(relay_v),
                "verified": "gets",
            }

        last_err = f"relay_not_confirmed expected={relay_v} got={('NA' if got is None else got)}"
        time.sleep(0.05 + (attempt * 0.04))

    detail = f"STM relay write not confirmed: R{ch_i}={relay_v}, last_seen={('NA' if last_seen is None else last_seen)}"
    if last_err:
        detail = f"{detail}; {last_err}"
    raise HTTPException(status_code=409, detail=detail)

@app.post("/api/rl/{addr}/{ch}/{state}", dependencies=[Depends(_ui_auth_dep)])
def api_rl(addr: int, ch: int, state: str, manual: int = 0):
    st_norm = str(state or "").strip().upper()
    wants_on = st_norm in ("1", "ON", "TRUE")
    try:
        force_manual = int(manual) == 1
    except Exception:
        force_manual = False
    if force_manual:
        try:
            _boiler_manual_on_sequence()
        except Exception:
            # Continue anyway: relay command may still be valid in current mode.
            pass
    elif wants_on:
        snap: Dict[str, Any] = {}
        try:
            with _STATUS_LOCK_V1:
                snap = dict(_STATUS_CACHE_V1.get("data") or {})
        except Exception:
            snap = {}
        mode_now = str(snap.get("mode") or "").strip().upper()
        state_now = str(snap.get("state") or "").strip().upper()
        try:
            ch_i = int(ch)
        except Exception:
            ch_i = -1
        if (mode_now == "OFF") and (ch_i in _OFF_MODE_FORCE_RELAYS):
            raise HTTPException(status_code=409, detail=f"relay_on_blocked_in_off_mode:R{ch_i}")
    out = _send_rl_now(addr, ch, state)
    if force_manual:
        out["mode_forced"] = "MANUAL"
    return out

def _iter_jsonl_filtered(path: Path, start_ts: float, end_ts: float):
    if not path.exists() or not path.is_file():
        return
    try:
        with path.open("r", encoding="utf-8") as f:
            for line in f:
                if not line:
                    continue
                try:
                    item = json.loads(line)
                    ts = float(item.get("ts", 0.0))
                except Exception:
                    continue
                if ts < start_ts or ts > end_ts:
                    continue
                yield line
    except Exception:
        return

def _iter_jsonl_items(path: Path):
    if not path.exists() or not path.is_file():
        return
    try:
        with path.open("r", encoding="utf-8", errors="replace") as f:
            for line in f:
                if not line:
                    continue
                try:
                    item = json.loads(line)
                except Exception:
                    continue
                if isinstance(item, dict):
                    yield item
    except Exception:
        return

def _iter_jsonl_items_filtered(path: Path, start_ts: float, end_ts: float):
    for item in _iter_jsonl_items(path) or ():
        ts = _cfg_num_float(item.get("ts"), None)
        if ts is None:
            continue
        if ts < start_ts or ts > end_ts:
            continue
        yield item

def _history_files_for_range(start_ts: float, end_ts: float) -> List[Path]:
    _ensure_history_dir()
    start_day = datetime.utcfromtimestamp(start_ts).date()
    end_day = datetime.utcfromtimestamp(end_ts).date()
    cur = start_day
    out: List[Path] = []
    while cur <= end_day:
        fp = HISTORY_DIR / f"{cur:%Y-%m-%d}.jsonl"
        if fp.exists() and fp.is_file():
            out.append(fp)
        cur += timedelta(days=1)
    return out

def _write_jsonl_filtered_to_zip(zf: zipfile.ZipFile, arcname: str, paths: List[Path], start_ts: float, end_ts: float) -> int:
    count = 0
    with zf.open(arcname, "w") as out:
        for path in paths:
            for line in _iter_jsonl_filtered(path, start_ts, end_ts) or ():
                out.write(line.encode("utf-8"))
                count += 1
    return count

def _build_export_zip(days: int) -> Tuple[str, str]:
    days_i = max(1, min(int(days), 30))
    now = time.time()
    start_ts = now - (days_i * 86400.0)
    end_ts = now

    fd, tmp_path = tempfile.mkstemp(prefix=f"sure_export_{days_i}d_", suffix=".zip")
    os.close(fd)

    hist_paths = _history_files_for_range(start_ts, end_ts)
    pod_paths = [PODAJNIK_EVENTS_PATH]
    sp_paths = [SETPOINTS_AUDIT_FILE]

    meta = {
        "generated_ts": now,
        "generated_iso_utc": datetime.utcfromtimestamp(now).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "range_days": days_i,
        "start_ts": start_ts,
        "end_ts": end_ts,
        "start_iso_utc": datetime.utcfromtimestamp(start_ts).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "end_iso_utc": datetime.utcfromtimestamp(end_ts).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "notes": {
            "history": "Próbki temperatur z historii dyskowej.",
            "podajnik_events": "Załączenia/wyłączenia podajnika wraz ze stanem i nastawami z chwili zdarzenia.",
            "setpoints_audit": "Pełny audit zmian nastaw zapisywany przez backend: temperatury, czasy podawania, afterburner, Speed CWU, pompy, profile i zraszacze."
        },
        "counts": {},
    }

    with zipfile.ZipFile(tmp_path, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6) as zf:
        meta["counts"]["history_points"] = _write_jsonl_filtered_to_zip(
            zf, f"history_{days_i}d.jsonl", hist_paths, start_ts, end_ts
        )
        meta["counts"]["podajnik_events"] = _write_jsonl_filtered_to_zip(
            zf, f"podajnik_events_{days_i}d.jsonl", pod_paths, start_ts, end_ts
        )
        meta["counts"]["setpoints_audit"] = _write_jsonl_filtered_to_zip(
            zf, f"setpoints_audit_{days_i}d.jsonl", sp_paths, start_ts, end_ts
        )
        zf.writestr("manifest.json", json.dumps(meta, ensure_ascii=False, indent=2))

    filename = f"sure_export_{days_i}d_{datetime.utcfromtimestamp(now).strftime('%Y%m%d_%H%M%S')}.zip"
    return tmp_path, filename

@app.post("/api/vfd/hz/{hz}", dependencies=[Depends(_ui_auth_dep)])
def api_vfd_hz(hz: float):
    try:
        hz_val = float(hz)
    except Exception:
        raise HTTPException(status_code=400, detail="invalid hz")

    max_hz = float(os.environ.get("SURE_VFD_FREQ_MAX_HZ", "80.0"))
    if max_hz <= 0.0:
        max_hz = 80.0
    if hz_val < 0.0:
        hz_val = 0.0
    if hz_val > max_hz:
        hz_val = max_hz

    # Manual mode is required for direct fan command path.
    try:
        _boiler_manual_on_sequence()
    except Exception:
        pass

    vfd_timeout_s = float(os.environ.get("SURE_VFD_CMD_TIMEOUT_S", "6.0"))
    if vfd_timeout_s < 2.0:
        vfd_timeout_s = 2.0

    cmd_primary = f"SET SPEED_CWU_FAN_HZ {hz_val:.1f}"
    cmd_legacy = f"SET FANHZ {hz_val:.1f}"
    auto_en = str(os.environ.get("SURE_VFD_AUTO_EN", "1")).strip().lower() not in ("0", "false", "off", "no")
    en_target = 1 if hz_val > 0.05 else 0
    mirror_speed_cfg = str(os.environ.get("SURE_VFD_MIRROR_SPEED_CFG", "0")).strip().lower() in ("1", "true", "on", "yes")

    def _env_u16(name: str, default: int) -> int:
        try:
            v = int(str(os.environ.get(name, str(default))).strip(), 10)
        except Exception:
            v = int(default)
        if v < 0:
            v = 0
        if v > 65535:
            v = 65535
        return int(v)

    rs485_enable = str(os.environ.get("SURE_VFD_RS485_ENABLE", "1")).strip().lower() not in ("0", "false", "off", "no")
    rs485_addr = _env_u16("SURE_VFD_RS485_ADDR", 8)
    rs485_run_reg = _env_u16("SURE_VFD_RS485_RUN_REG", 40103)
    rs485_freq_reg = _env_u16("SURE_VFD_RS485_FREQ_REG", 40102)
    rs485_run_on = _env_u16("SURE_VFD_RS485_RUN_ON_VAL", 1)
    rs485_run_off = _env_u16("SURE_VFD_RS485_RUN_OFF_VAL", 0)
    try:
        rs485_scale_per_hz = float(os.environ.get("SURE_VFD_RS485_SCALE_PER_HZ", "10.0"))
    except Exception:
        rs485_scale_per_hz = 10.0
    if rs485_scale_per_hz <= 0.0:
        rs485_scale_per_hz = 10.0
    rs485_scale10 = int(round(rs485_scale_per_hz * 10.0))
    if rs485_scale10 < 1:
        rs485_scale10 = 1
    if rs485_scale10 > 10000:
        rs485_scale10 = 10000
    hz10 = int(round(hz_val * 10.0))
    if hz10 < 0:
        hz10 = 0
    if hz10 > 1000:
        hz10 = 1000

    text = ""
    last_err: Optional[str] = None
    warn_parts: List[str] = []
    used_cmds: List[str] = []
    rs485_cmd = ""
    rs485_ack = ""
    rs485_ok = False

    suswe_40k_profile = {
        "name": "suswe_40k",
        "addr": 8,
        "run_reg": 40103,
        "freq_reg": 40102,
        "run_on": 1,
        "run_off": 0,
        "scale10": 100,
    }
    legacy_suswe_profile = (
        int(rs485_addr) == 8
        and int(rs485_run_reg) == 8192
        and int(rs485_freq_reg) == 8193
        and int(rs485_run_on) == 1
        and int(rs485_run_off) == 0
    )
    configured_suswe_40k_profile = (
        int(rs485_addr) == 8
        and int(rs485_run_reg) == 40103
        and int(rs485_freq_reg) == 40102
        and int(rs485_run_on) == 1
        and int(rs485_run_off) == 0
    )

    if rs485_enable:
        if rs485_addr < 1 or rs485_addr > 247:
            warn_parts.append(f"vfd_rs485_invalid_addr:{rs485_addr}")
        else:
            if configured_suswe_40k_profile and rs485_scale10 != suswe_40k_profile["scale10"]:
                warn_parts.append(
                    f"vfd_rs485_scale_normalized:suswe_40k:{rs485_scale10}->{suswe_40k_profile['scale10']}"
                )
                rs485_scale10 = int(suswe_40k_profile["scale10"])
            configured_profile = {
                "name": "configured",
                "addr": int(rs485_addr),
                "run_reg": int(rs485_run_reg),
                "freq_reg": int(rs485_freq_reg),
                "run_on": int(rs485_run_on),
                "run_off": int(rs485_run_off),
                "scale10": int(rs485_scale10),
            }
            if legacy_suswe_profile:
                rs485_profiles = [suswe_40k_profile]
                warn_parts.append("vfd_rs485_legacy_profile_replaced:suswe_40k")
            else:
                rs485_profiles = [configured_profile]
                if configured_profile != suswe_40k_profile:
                    rs485_profiles.append(suswe_40k_profile)

            for profile in rs485_profiles:
                rs485_cmd = (
                    f"SET VFD_RS485 {profile['addr']} {profile['run_reg']} {profile['freq_reg']} "
                    f"{profile['run_on']} {profile['run_off']} {hz10} {profile['scale10']}"
                )
                used_cmds.append(rs485_cmd)
                try:
                    rs485_ack = (stm_netcmd(rs485_cmd, timeout_s=vfd_timeout_s) or "").strip()
                    if rs485_ack.startswith("OK"):
                        rs485_ok = True
                        if profile["name"] != "configured":
                            warn_parts.append(f"vfd_rs485_profile:{profile['name']}")
                        break
                    elif rs485_ack.startswith("ERR"):
                        warn_parts.append(f"vfd_rs485_err:{profile['name']}:{rs485_ack}")
                    elif rs485_ack:
                        warn_parts.append(f"vfd_rs485_no_ack:{profile['name']}")
                    else:
                        warn_parts.append(f"vfd_rs485_empty:{profile['name']}")
                except Exception as e_rs:
                    warn_parts.append(f"vfd_rs485_failed:{profile['name']}:{e_rs}")

    # Legacy mirror path: keep SPEED_CWU_* in sync only when requested, or when RS485 path failed.
    if mirror_speed_cfg or (rs485_enable and not rs485_ok):
        if auto_en:
            try:
                used_cmds.append(f"SET SPEED_CWU_EN {en_target}")
                stm_netcmd(f"SET SPEED_CWU_EN {en_target}", timeout_s=vfd_timeout_s)
            except Exception as e_en:
                warn_parts.append(f"speed_cwu_en_set_failed:{e_en}")

        try:
            used_cmds.append(cmd_primary)
            text = (stm_netcmd(cmd_primary, timeout_s=vfd_timeout_s) or "").strip()
        except Exception as e1:
            last_err = str(e1)
            try:
                used_cmds.append(cmd_legacy)
                text = (stm_netcmd(cmd_legacy, timeout_s=vfd_timeout_s) or "").strip()
                last_err = None
            except Exception as e2:
                last_err = str(e2)
                text = ""

    try:
        time.sleep(0.12)
        text = (stm_netcmd("GETS", timeout_s=4.0) or "").strip()
    except Exception as e_gets:
        if not text:
            text = ""
        warn_parts.append(f"vfd_gets_failed:{e_gets}")

    applied = False
    vfd_freq_seen: Optional[float] = None
    vfd_run_seen: Optional[int] = None
    vfd_rc_seen: Optional[int] = None
    m_vfd_freq = re.search(r"(?m)^VFD_FREQ=(-?\d+(?:[.,]\d+)?)\s*$", text or "")
    if m_vfd_freq:
        try:
            vfd_freq_seen = float(str(m_vfd_freq.group(1)).replace(",", "."))
        except Exception:
            vfd_freq_seen = None
    m_vfd_run = re.search(r"(?m)^VFD_RUN=(\d+)\s*$", text or "")
    if m_vfd_run:
        try:
            vfd_run_seen = 1 if int(m_vfd_run.group(1)) else 0
        except Exception:
            vfd_run_seen = None
    m_vfd_rc = re.search(r"(?m)^VFD_RC=(-?\d+)\s*$", text or "")
    if m_vfd_rc:
        try:
            vfd_rc_seen = int(m_vfd_rc.group(1))
        except Exception:
            vfd_rc_seen = None

    if vfd_freq_seen is not None or vfd_run_seen is not None or vfd_rc_seen is not None:
        if hz_val <= 0.05:
            run_ok = (vfd_run_seen is None) or (vfd_run_seen == 0)
            freq_ok = (vfd_freq_seen is None) or (abs(float(vfd_freq_seen)) <= 0.2)
            applied = run_ok and freq_ok
        else:
            run_ok = (vfd_run_seen is None) or (vfd_run_seen == 1)
            freq_ok = (vfd_freq_seen is not None and abs(float(vfd_freq_seen) - hz_val) <= 0.8)
            applied = run_ok and freq_ok
        if vfd_rc_seen is not None:
            applied = applied and (vfd_rc_seen == 0)

    m_hz = re.search(r"(?m)^SPEED_CWU_FAN_HZ=(-?\d+(?:[.,]\d+)?)\s*$", text or "")
    if not applied and m_hz:
        try:
            hz_seen = float(str(m_hz.group(1)).replace(",", "."))
            if abs(hz_seen - hz_val) <= 0.2:
                applied = True
        except Exception:
            pass

    if auto_en:
        m_en = re.search(r"(?m)^SPEED_CWU_EN=(\d+)\s*$", text or "")
        if m_en and (mirror_speed_cfg or (rs485_enable and not rs485_ok)):
            en_seen = 1 if int(m_en.group(1)) else 0
            applied = applied and (en_seen == en_target)

    m_fan = re.search(r"(?m)^FAN=(\d+)\s*$", text or "")
    fan_val = int(m_fan.group(1)) if m_fan else None
    if (not applied) and (fan_val is not None):
        if hz_val <= 0.05:
            applied = applied or (fan_val == 0)
        else:
            applied = applied or (fan_val > 0)

    ok_flag = (last_err is None)
    if rs485_enable and (not rs485_ok) and (not mirror_speed_cfg):
        ok_flag = False

    out = {
        "ok": bool(ok_flag),
        "cmd": "; ".join(used_cmds)[:900],
        "direct_relay": False,
        "direct_rs485": bool(rs485_enable),
        "rs485_ok": bool(rs485_ok),
        "hz": round(hz_val, 1),
        "speed_cwu_en": int(en_target if auto_en else -1),
        "applied": bool(applied),
        "vfd_run": (None if vfd_run_seen is None else int(vfd_run_seen)),
        "vfd_freq_hz": (None if vfd_freq_seen is None else float(round(vfd_freq_seen, 2))),
        "vfd_rc": (None if vfd_rc_seen is None else int(vfd_rc_seen)),
        "stm": text[:2000],
    }
    if rs485_ack:
        out["rs485_ack"] = rs485_ack[:260]
    if rs485_cmd:
        out["rs485_cmd"] = rs485_cmd
    if last_err is not None:
        warn_parts.append(f"vfd_cmd_failed:{last_err}")
    if rs485_enable and not rs485_ok:
        warn_parts.append("vfd_rs485_not_confirmed")
    if not applied:
        warn_parts.append("STM status does not expose direct VFD feedback")
    if warn_parts:
        out["warn"] = "; ".join(str(w) for w in warn_parts if str(w).strip())[:600]
    return out

@app.post("/api/bind/{target}/{addr}/{ch}", dependencies=[Depends(_ui_auth_dep)])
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
        "D4": "Z_WARSZTAT",
        "D5": "ZCWU",
        "D6": "CWU",
        "D7": "P_DOM",
        "D8": "CO_DOM",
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

@app.post("/api/jslog")
def api_jslog(payload: Dict[str, Any], request: Request):
    data = payload if isinstance(payload, dict) else {}
    item = {
        "ts": time.time(),
        "type": str(data.get("type") or "client").strip()[:32],
        "msg": str(data.get("msg") or "").strip()[:4000],
        "src": str(data.get("src") or "").strip()[:512],
        "line": _cfg_num_int(data.get("line"), 0) or 0,
        "col": _cfg_num_int(data.get("col"), 0) or 0,
        "ua": "",
    }
    try:
        item["ua"] = str((data.get("ua") or request.headers.get("user-agent") or ""))[:512]
    except Exception:
        item["ua"] = ""
    try:
        _append_jsonl(JSLOG_PATH, item)
    except Exception:
        pass
    return {"ok": True, "ts": item["ts"]}


@app.get("/api/ds18/{addr}", dependencies=[Depends(_ui_auth_dep)])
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
        raw = _read_stm_status(2.2)
        return _parse_status(raw or "")
    except Exception:
        return None


def _boiler_status_should_resume(st: Optional[Dict[str, Any]]) -> bool:
    if not isinstance(st, dict):
        return False
    mode_now = str(st.get("mode") or st.get("MODE") or "").strip().upper()
    state_now = str(st.get("state") or st.get("STATE") or "").strip().upper()
    alarm_now = str(st.get("alarm") or st.get("ALARM") or "").strip().upper()
    return (mode_now == "AUTO") and (state_now not in ("", "OFF")) and (alarm_now in ("", "NONE", "OK"))


def _manual_resume_snapshot_store(st: Optional[Dict[str, Any]]) -> None:
    snap = {
        "resume": _boiler_status_should_resume(st),
        "mode": str((st or {}).get("mode") or (st or {}).get("MODE") or "OFF"),
        "state": str((st or {}).get("state") or (st or {}).get("STATE") or "OFF"),
        "ts": time.time(),
    }
    with _manual_resume_lock:
        _manual_resume_snapshot.update(snap)


def _manual_resume_snapshot_take() -> Dict[str, Any]:
    with _manual_resume_lock:
        return dict(_manual_resume_snapshot)


def _status_cache_store_snapshot(snap: Optional[Dict[str, Any]], origin: str = "boiler_cmd") -> None:
    if not isinstance(snap, dict) or not snap:
        return
    now_ts = time.time()
    data = dict(snap)
    data["ok"] = True
    data["source"] = "stm"
    try:
        _pump_diag_tick(data, now_ts, origin=origin)
    except Exception:
        pass
    try:
        with _STATUS_LOCK_V1:
            _STATUS_CACHE_V1["data"] = data
            _STATUS_CACHE_V1["ts"] = now_ts
            _STATUS_CACHE_V1["err"] = None
    except Exception:
        pass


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

    def _needs_latched_alarm_reset(st: Optional[Dict[str, Any]]) -> bool:
        if not st:
            return False
        alarm_raw = str((st.get("alarm") or st.get("ALARM") or "")).strip().upper()
        try:
            alarm_v = int(st.get("alarm_v") if st.get("alarm_v") is not None else st.get("ALARMV", 0))
        except Exception:
            alarm_v = 0
        try:
            alarm_latched = int(
                st.get("alarm_latched")
                if st.get("alarm_latched") is not None
                else st.get("ALARML", 0)
            )
        except Exception:
            alarm_latched = 0
        return (alarm_raw in ("", "NONE", "OK")) and (alarm_v == 0) and (alarm_latched != 0)

    for attempt in range(1, 4):
        try:
            st0 = _boiler_read_status()
            if _needs_latched_alarm_reset(st0):
                _boiler_alarm_reset_sequence()
                time.sleep(0.15)
            stm_netcmd("SET MODE AUTO")
            time.sleep(0.15)
            stm_netcmd("SET START")

            # Confirm the state transitions away from OFF.
            ok = _boiler_wait(lambda st: str(st.get("state") or "").upper() != "OFF", timeout_s=3.0)
            st1 = _boiler_read_status()
            if (not ok) and _needs_latched_alarm_reset(st1):
                _boiler_alarm_reset_sequence()
                time.sleep(0.15)
                stm_netcmd("SET MODE AUTO")
                time.sleep(0.15)
                stm_netcmd("SET START")
                ok = _boiler_wait(lambda st: str(st.get("state") or "").upper() != "OFF", timeout_s=3.0)
                st1 = _boiler_read_status()
            return {"ok": bool(ok), "attempt": attempt, "status": st1}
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

def _boiler_alarm_reset_sequence() -> Dict[str, Any]:
    last_err = None

    def _alarm_cleared(st: Optional[Dict[str, Any]]) -> bool:
        if not st:
            return False
        alarm_raw = str((st.get("alarm") or st.get("ALARM") or "")).strip().upper()
        try:
            alarm_v = int(st.get("alarm_v") if st.get("alarm_v") is not None else st.get("ALARMV", 0))
        except Exception:
            alarm_v = 0
        try:
            alarm_latched = int(
                st.get("alarm_latched")
                if st.get("alarm_latched") is not None
                else st.get("ALARML", 0)
            )
        except Exception:
            alarm_latched = 0
        return (alarm_raw in ("", "NONE", "OK")) and (alarm_v == 0) and (alarm_latched == 0)

    for attempt in range(1, 4):
        try:
            stm_netcmd("SET ALARM RESET")
            ok = _boiler_wait(_alarm_cleared, timeout_s=2.5, interval_s=0.2)
            return {"ok": bool(ok), "attempt": attempt, "status": _boiler_read_status()}
        except Exception as e:
            last_err = str(e)
            time.sleep(0.25)

    return {"ok": False, "attempt": 3, "error": last_err, "status": _boiler_read_status()}

def _boiler_mode_sequence(mode: str, timeout_s: float = 3.0) -> Dict[str, Any]:
    target = str(mode or "").strip().upper()
    if target not in ("OFF", "AUTO", "MANUAL"):
        return {"ok": False, "attempt": 0, "error": f"invalid_mode:{target}", "status": _boiler_read_status()}

    last_err = None
    for attempt in range(1, 4):
        try:
            stm_netcmd(f"SET MODE {target}")
            ok = _boiler_wait(
                lambda st: str(st.get("mode") or st.get("MODE") or "").strip().upper() == target,
                timeout_s=timeout_s,
            )
            return {"ok": bool(ok), "attempt": attempt, "status": _boiler_read_status()}
        except Exception as e:
            last_err = str(e)
            time.sleep(0.22)
    return {"ok": False, "attempt": 3, "error": last_err, "status": _boiler_read_status()}

def _boiler_manual_on_sequence() -> Dict[str, Any]:
    try:
        st0 = _boiler_read_status()
        mode0 = str((st0 or {}).get("mode") or (st0 or {}).get("MODE") or "").strip().upper()
        if mode0 != "MANUAL":
            _manual_resume_snapshot_store(st0)
    except Exception:
        pass
    out = _boiler_mode_sequence("MANUAL", timeout_s=3.2)
    try:
        _status_cache_store_snapshot((out or {}).get("status"), origin="manual_on")
    except Exception:
        pass
    return out

def _boiler_manual_exit_sequence() -> Dict[str, Any]:
    resume_snapshot = _manual_resume_snapshot_take()
    out = _boiler_mode_sequence("AUTO", timeout_s=3.2)
    try:
        st = out.get("status") if isinstance(out, dict) else None
        mode_now = str((st or {}).get("mode") or (st or {}).get("MODE") or "").strip().upper()
        state_now = str((st or {}).get("state") or (st or {}).get("STATE") or "").strip().upper()
        if mode_now == "AUTO" and state_now == "OFF":
            resumed = _boiler_wait(
                lambda cur: str(cur.get("mode") or cur.get("MODE") or "").strip().upper() == "AUTO"
                and str(cur.get("state") or cur.get("STATE") or "").strip().upper() != "OFF",
                timeout_s=4.2,
                interval_s=0.25,
            )
            st2 = _boiler_read_status()
            if isinstance(out, dict):
                out["resume_waited"] = True
                out["resume_ok"] = bool(resumed)
                out["status"] = st2
            st = st2
            mode_now = str((st or {}).get("mode") or (st or {}).get("MODE") or "").strip().upper()
            state_now = str((st or {}).get("state") or (st or {}).get("STATE") or "").strip().upper()
        if bool(resume_snapshot.get("resume")) and mode_now == "AUTO" and state_now == "OFF":
            restarted = _boiler_start_sequence()
            st3 = restarted.get("status") if isinstance(restarted, dict) else None
            if isinstance(out, dict):
                out["manual_resume_forced"] = True
                out["manual_resume_snapshot"] = resume_snapshot
                out["manual_resume_restart_ok"] = bool((restarted or {}).get("ok"))
                out["status"] = st3 or _boiler_read_status()
    except Exception:
        pass
    try:
        _status_cache_store_snapshot((out or {}).get("status"), origin="manual_exit")
    except Exception:
        pass
    return out


@app.post("/api/boiler/start", dependencies=[Depends(_ui_auth_dep)])
def api_boiler_start():
    return _boiler_start_sequence()


@app.post("/api/boiler/stop", dependencies=[Depends(_ui_auth_dep)])
def api_boiler_stop():
    return _boiler_stop_sequence()


@app.post("/api/boiler/alarm_reset", dependencies=[Depends(_ui_auth_dep)])
def api_boiler_alarm_reset():
    out = _boiler_alarm_reset_sequence()
    out["action"] = "alarm_reset"
    out["ts"] = time.time()
    return out


@app.post("/api/boiler/toggle", dependencies=[Depends(_ui_auth_dep)])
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
security = HTTPBasic(auto_error=False)

UI_USER = os.getenv("SURE_UI_USER", "admin")
UI_PASS = os.getenv("SURE_UI_PASS", "admin")
UI_SESSION_COOKIE = os.getenv("SURE_UI_SESSION_COOKIE", "sure_ui_session").strip() or "sure_ui_session"
UI_SESSION_MAX_AGE_S = max(0, int(os.getenv("SURE_UI_SESSION_MAX_AGE_S", "2592000") or "2592000"))
UI_SESSION_SECRET = os.getenv("SURE_UI_SESSION_SECRET", "").strip()
UI_SESSION_SECRET_PATH = Path(
    os.getenv("SURE_UI_SESSION_SECRET_PATH", "/opt/sure-ctrl/data/ui_session_secret.txt")
).expanduser()
UI_SESSION_COOKIE_SECURE = os.getenv("SURE_UI_SESSION_COOKIE_SECURE", "auto").strip().lower() or "auto"
_UI_SESSION_SECRET_CACHE: Optional[bytes] = None

STM_HOST = os.getenv("STM_HOST", "192.168.50.2")
STM_PORT = int(os.getenv("STM_PORT", "5000"))

# ---------- WhatsApp Providers ----------
WA_PROVIDER = os.getenv("WA_PROVIDER", "callmebot").strip().lower() or "callmebot"
WA_TIMEOUT_S = float(os.getenv("WA_TIMEOUT_S", "8.0"))

# CallMeBot defaults
WA_CALLMEBOT_TO = os.getenv("WA_CALLMEBOT_TO", "").strip()
WA_CALLMEBOT_APIKEY = os.getenv("WA_CALLMEBOT_APIKEY", "").strip()
WA_CALLMEBOT_API_BASE = os.getenv("WA_CALLMEBOT_API_BASE", "https://api.callmebot.com/whatsapp.php").strip()

# Meta defaults (optional)
WA_META_ENABLED = os.getenv("WA_META_ENABLED", "0").strip().lower() in ("1", "true", "yes", "on")
WA_META_ACCESS_TOKEN = os.getenv("WA_META_ACCESS_TOKEN", "").strip()
WA_META_PHONE_NUMBER_ID = os.getenv("WA_META_PHONE_NUMBER_ID", "").strip()
WA_META_TO = os.getenv("WA_META_TO", "").strip()
WA_META_API_VERSION = os.getenv("WA_META_API_VERSION", "v21.0").strip() or "v21.0"

# Sampler settings
SAMPLE_PERIOD_S = float(os.getenv("SURE_SAMPLE_PERIOD_S", "2.0"))  # co 2s
HISTORY_HOURS = int(os.getenv("SURE_HISTORY_HOURS", "24"))         # 24h
MAX_HISTORY_POINTS = int((HISTORY_HOURS * 3600) / SAMPLE_PERIOD_S) # ~43200 dla 2s

_history_lock = threading.Lock()
_history: Deque[Dict[str, Any]] = deque(maxlen=MAX_HISTORY_POINTS)
_last_status_lock = threading.Lock()
_last_status: Optional[Dict[str, Any]] = None
_manual_resume_lock = threading.Lock()
_manual_resume_snapshot: Dict[str, Any] = {
    "resume": False,
    "mode": "OFF",
    "state": "OFF",
    "ts": 0.0,
}

# ---------- Basic Auth / Cookie Session (UI) ----------
def _ui_session_secret_bytes() -> bytes:
    global _UI_SESSION_SECRET_CACHE
    if _UI_SESSION_SECRET_CACHE is not None:
        return _UI_SESSION_SECRET_CACHE

    secret = str(UI_SESSION_SECRET or "").strip()
    if not secret:
        try:
            secret = str(UI_SESSION_SECRET_PATH.read_text(encoding="utf-8")).strip()
        except Exception:
            secret = ""
        if not secret:
            secret = secrets.token_urlsafe(48)
            try:
                UI_SESSION_SECRET_PATH.parent.mkdir(parents=True, exist_ok=True)
                tmp = UI_SESSION_SECRET_PATH.with_suffix(UI_SESSION_SECRET_PATH.suffix + ".tmp")
                tmp.write_text(secret, encoding="utf-8")
                os.replace(tmp, UI_SESSION_SECRET_PATH)
            except Exception:
                pass
    if not secret:
        secret = secrets.token_urlsafe(48)
    _UI_SESSION_SECRET_CACHE = secret.encode("utf-8", errors="ignore")
    return _UI_SESSION_SECRET_CACHE


def _ui_cookie_secure_for_request(request: Optional[Request]) -> bool:
    mode = str(UI_SESSION_COOKIE_SECURE or "auto").strip().lower()
    if mode in ("1", "true", "yes", "on", "always", "secure"):
        return True
    if mode in ("0", "false", "no", "off", "insecure"):
        return False
    try:
        if request is not None and _ui_is_loopback_request(request):
            return False
    except Exception:
        pass
    try:
        proto = str(request.headers.get("x-forwarded-proto") or "").split(",", 1)[0].strip().lower()
    except Exception:
        proto = ""
    if proto == "https":
        return True
    try:
        if str(request.url.scheme or "").strip().lower() == "https":
            return True
    except Exception:
        pass
    return True


def _ui_session_make_value(user: str) -> str:
    exp = int(time.time()) + int(UI_SESSION_MAX_AGE_S or 0)
    payload = f"{user}|{exp}"
    sig = hmac.new(_ui_session_secret_bytes(), payload.encode("utf-8"), hashlib.sha256).hexdigest()
    raw = f"{payload}|{sig}".encode("utf-8")
    return base64.urlsafe_b64encode(raw).decode("ascii")


def _ui_session_parse_value(raw_cookie: Optional[str]) -> Optional[str]:
    try:
        raw_cookie = str(raw_cookie or "").strip()
        if not raw_cookie:
            return None
        raw = base64.urlsafe_b64decode(raw_cookie.encode("ascii")).decode("utf-8", errors="ignore")
        user, exp_s, sig = raw.split("|", 2)
        payload = f"{user}|{exp_s}"
        expected = hmac.new(_ui_session_secret_bytes(), payload.encode("utf-8"), hashlib.sha256).hexdigest()
        if not hmac.compare_digest(sig, expected):
            return None
        if int(exp_s) < int(time.time()):
            return None
        if user != UI_USER:
            return None
        return user
    except Exception:
        return None


def _ui_session_attach(request: Optional[Request], response, user: str) -> None:
    if UI_SESSION_MAX_AGE_S <= 0:
        return
    response.set_cookie(
        key=UI_SESSION_COOKIE,
        value=_ui_session_make_value(user),
        max_age=int(UI_SESSION_MAX_AGE_S),
        expires=int(UI_SESSION_MAX_AGE_S),
        path="/",
        httponly=True,
        samesite="lax",
        secure=_ui_cookie_secure_for_request(request),
    )


def _ui_auth_maybe_attach_cookie(request: Request, response, user: str) -> None:
    try:
        if bool(getattr(request.state, "ui_auth_issue_cookie", False)):
            _ui_session_attach(request, response, user)
    except Exception:
        pass


def _ui_auth_from_request(request: Request) -> Tuple[Optional[str], Optional[str]]:
    cookie_user = _ui_session_parse_value(request.cookies.get(UI_SESSION_COOKIE))
    if cookie_user:
        request.state.ui_auth_user = cookie_user
        request.state.ui_auth_source = "cookie"
        request.state.ui_auth_issue_cookie = False
        return cookie_user, "cookie"

    username = ""
    password = ""
    try:
        auth = str(request.headers.get("authorization") or "")
        if auth.lower().startswith("basic "):
            raw = base64.b64decode(auth.split(" ", 1)[1]).decode("utf-8", errors="ignore")
            if ":" in raw:
                username, password = raw.split(":", 1)
            else:
                username = raw
                password = ""
    except Exception:
        username = ""
        password = ""
    ok_user = username == UI_USER
    ok_pass = password == UI_PASS
    if ok_user and ok_pass:
        request.state.ui_auth_user = username
        request.state.ui_auth_source = "basic"
        request.state.ui_auth_issue_cookie = True
        return username, "basic"

    return None, None


def ui_auth(request: Request) -> str:
    user, _source = _ui_auth_from_request(request)
    if user:
        return user

    raise HTTPException(
        status_code=401,
        detail="Unauthorized",
        headers={"WWW-Authenticate": "Basic"},
    )


def _ui_sanitize_next(next_path: Optional[str]) -> str:
    raw = str(next_path or "").strip()
    if not raw:
        return "/ui"
    if raw.startswith("http://") or raw.startswith("https://"):
        return "/ui"
    if not raw.startswith("/") or raw.startswith("//"):
        return "/ui"
    return raw


def _ui_build_login_redirect(current_path: str) -> RedirectResponse:
    target = _ui_sanitize_next(current_path)
    quoted = urllib.parse.quote(target, safe="")
    return RedirectResponse(url=f"/login?next={quoted}", status_code=303)


def _ui_is_loopback_request(request: Request) -> bool:
    try:
        host = str(getattr(getattr(request, "client", None), "host", "") or "").strip().lower()
    except Exception:
        host = ""
    return host in ("127.0.0.1", "::1", "localhost")


def _ui_is_local_kiosk_route(request: Request) -> bool:
    try:
        path = str(request.url.path or "").strip().lower()
    except Exception:
        path = ""
    return path in ("/ui", "/ui/monitor", "/ui/control")


def _ui_login_page_html(next_path: str, error_text: str = "") -> str:
    next_esc = html.escape(_ui_sanitize_next(next_path), quote=True)
    err = html.escape(error_text or "", quote=False)
    err_block = (
        f'<div style="margin:0 0 16px;padding:12px 14px;border:1px solid rgba(239,68,68,.35);'
        f'border-radius:12px;background:rgba(127,29,29,.18);color:#fecaca;font-size:14px;">{err}</div>'
        if err
        else ""
    )
    return f"""<!DOCTYPE html>
<html lang="pl">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1">
  <title>SURE Control — Logowanie</title>
  <style>
    :root {{
      --bg0:#070b14; --bg1:#0b1220; --text:#e5e7eb; --muted:#9ca3af; --line:rgba(255,255,255,.08);
      --accent:#60a5fa; --accent2:#a78bfa;
    }}
    *{{box-sizing:border-box}}
    html,body{{height:100%}}
    body{{
      margin:0; color:var(--text); font-family:ui-sans-serif,system-ui,-apple-system,Segoe UI,Roboto,Helvetica,Arial;
      background:
        radial-gradient(1200px 700px at 18% 6%, rgba(96,165,250,.18), transparent 62%),
        radial-gradient(900px 600px at 92% 10%, rgba(167,139,250,.14), transparent 60%),
        linear-gradient(180deg, var(--bg0), var(--bg1));
      display:flex; align-items:center; justify-content:center; padding:18px;
    }}
    .card{{
      width:min(420px,100%); padding:22px; border-radius:18px; border:1px solid var(--line);
      background:linear-gradient(180deg, rgba(255,255,255,.06), rgba(255,255,255,.03));
      box-shadow:0 18px 48px rgba(0,0,0,.42);
    }}
    .brand{{display:flex;align-items:center;gap:12px;margin-bottom:18px}}
    .logo{{width:42px;height:42px;border-radius:14px;background:linear-gradient(135deg, rgba(96,165,250,.95), rgba(167,139,250,.8));}}
    h1{{margin:0;font-size:20px;line-height:1.2}}
    p{{margin:4px 0 0;color:var(--muted);font-size:13px}}
    form{{display:grid;gap:12px}}
    label{{display:grid;gap:6px;font-size:13px;color:#cbd5e1}}
    input{{
      width:100%; min-width:0; border-radius:12px; border:1px solid rgba(255,255,255,.12);
      background:rgba(0,0,0,.22); color:var(--text); padding:12px 14px; font-size:15px;
    }}
    button{{
      border:1px solid rgba(96,165,250,.35); background:rgba(96,165,250,.14); color:var(--text);
      padding:11px 14px; border-radius:12px; cursor:pointer; font-size:14px; font-weight:700;
    }}
    button:hover{{border-color:rgba(96,165,250,.52)}}
    .hint{{margin-top:12px;color:var(--muted);font-size:12px}}
  </style>
</head>
<body>
  <section class="card">
    <div class="brand">
      <div class="logo"></div>
      <div>
        <h1>SURE Control</h1>
        <p>Logowanie do panelu operatora.</p>
      </div>
    </div>
    {err_block}
    <form method="post" action="/login" autocomplete="on">
      <input type="hidden" name="next" value="{next_esc}">
      <label>Użytkownik
        <input name="username" type="text" autocomplete="username" autocapitalize="none" spellcheck="false" required autofocus>
      </label>
      <label>Hasło
        <input name="password" type="password" autocomplete="current-password" required>
      </label>
      <button type="submit">Zaloguj</button>
    </form>
    <div class="hint">Po zalogowaniu sesja zostaje zapisana w przeglądarce.</div>
  </section>
</body>
</html>"""


def _ui_page_auth_or_redirect(request: Request) -> Tuple[Optional[str], Optional[str], Optional[RedirectResponse]]:
    if _ui_is_local_kiosk_route(request) and _ui_is_loopback_request(request):
        request.state.ui_auth_user = "kiosk-local"
        request.state.ui_auth_source = "kiosk-local"
        request.state.ui_auth_issue_cookie = True
        return "kiosk-local", "kiosk-local", None
    user, source = _ui_auth_from_request(request)
    if user:
        return user, source, None
    current_path = request.url.path or "/ui"
    if request.url.query:
        current_path += "?" + request.url.query
    return None, None, _ui_build_login_redirect(current_path)

# ---------- Models ----------
class Status(BaseModel):
    ok: bool
    source: str = Field(..., description="stm|mock|cache")
    temp_c: Optional[float] = None
    r1: int = 0
    r2: int = 0
    up_ms: Optional[int] = None
    ts_ms: Optional[int] = None
    rstf: Optional[str] = None
    rstn: Optional[str] = None
    # --- stan pracy pieca (z STM: MODE/STATE/ALARM/FAN) ---
    mode: Optional[str] = None
    mode_v: Optional[int] = None
    state: Optional[str] = None
    state_v: Optional[int] = None
    alarm: Optional[str] = None
    alarm_v: Optional[int] = None
    alarm_latched: Optional[int] = None
    start_ok: Optional[int] = None
    start_block_reason: Optional[str] = None
    fan: Optional[int] = Field(None, description="Dmuchawa [%] (0..100)")
    vfd_freq_hz: Optional[float] = Field(None, description="Czestotliwosc falownika [Hz]")
    sp_target_c: Optional[float] = None
    sp_max_c: Optional[float] = None
    ab_en: Optional[int] = None
    ab_diff_c: Optional[float] = None
    ab_hold_diff_c: Optional[float] = None
    ab_min_s: Optional[int] = None
    ab_on_s: Optional[float] = None
    work_state: Optional[int] = Field(None, description="0=OFF,1=IGN,2=WARMUP,3=HOLD,4=BURNOUT,5=ALARM")
    # --- dodatkowe temperatury (opcjonalne) ---
    tunel_tyl_c: Optional[float] = None
    tunel_srodek_c: Optional[float] = None
    tunel_przod_c: Optional[float] = None
    spaliny_c: Optional[float] = None
    bufor_c: Optional[float] = None
    p_bufor_c: Optional[float] = None
    co_dom_c: Optional[float] = None
    z_warsztat_c: Optional[float] = None
    cwu_c: Optional[float] = None
    zcwu_c: Optional[float] = None
    p_cwu_c: Optional[float] = None
    p_cyrkulacja_c: Optional[float] = None
    p_dom_c: Optional[float] = None
    p_warsztat_c: Optional[float] = None
    p_psiarnia_c: Optional[float] = None
    zew_temp_c: Optional[float] = None
    fuel_temp_c: Optional[float] = None
    zew_rh_pct: Optional[float] = None
    fuel_rh_pct: Optional[float] = None
    flame_sensor_valid: Optional[int] = None
    flame_sensor: Optional[int] = None
    flame_sensor_raw: Optional[int] = None
    flame_sensor_ao: Optional[int] = None
    flame_sensor_uptime_s: Optional[int] = None
    flame_sensor_rc: Optional[int] = None

    received_raw: Optional[str] = None
    ts: float

class Setpoints(BaseModel):
    temp_target_c: float = Field(60.0, ge=20.0, le=90.0, description="Temperatura zadana [°C]")
    temp_feeder_alarm_c: float = Field(85.0, ge=30.0, le=120.0, description="Temp. alarmowa podajnika [°C]")
    temp_boiler_max_c: float = Field(90.0, ge=20.0, le=110.0, description="Temp. max pieca [°C]")
    feeder_shift_s: int = Field(60, ge=60, le=300, description="Czas przesypu [s]")
    flame_forces_feeder_shift: bool = False
    
    # Afterburner
    afterburner_enabled: bool = False
    afterburner_feed_on_s: float = 5.0
    afterburner_feed_off_s: float = 40.0
    afterburner_tc_delta_c: float = 10.0
    afterburner_hold_tc_delta_c: float = 0.0
    afterburner_min_off_s: int = 20
    pump_intent_cwu: int = Field(1, ge=0, le=1)
    pump_intent_cyr: int = Field(1, ge=0, le=1)
    pump_intent_dom_co: int = Field(0, ge=0, le=1)
    pump_intent_dom_podl: int = Field(0, ge=0, le=1)
    pump_intent_warsztat_co: int = Field(0, ge=0, le=1)
    pump_intent_warsztat_htr: int = Field(0, ge=0, le=1)
    pump_intent_warsztat_htr2: int = Field(0, ge=0, le=1)
    pump_intent_zraszacz_tunelu: int = Field(0, ge=0, le=1)
    pump_intent_psiarnia_co: int = Field(0, ge=0, le=1)
    pump_intent_psiarnia_podl: int = Field(0, ge=0, le=1)

class WhatsAppNotifyIn(BaseModel):
    title: str = Field("Alarm")
    msg: str = Field("")
    level: str = Field("info")
    ts: Optional[float] = None
    to: Optional[str] = None
    provider: Optional[str] = None
    apikey: Optional[str] = None
    # Optional runtime overrides; when omitted, backend env vars are used.
    token: Optional[str] = None
    phone_number_id: Optional[str] = None

SETPOINTS = Setpoints()
SETPOINTS_UPDATED_AT = time.time()
_SETPOINTS_REFRESH_LOCK = threading.Lock()
_SETPOINTS_REFRESH_LAST_TS = 0.0
_SETPOINTS_REFRESH_MIN_GAP_S = max(
    1.5, float(os.environ.get("SURE_SETPOINTS_REFRESH_MIN_GAP_S", "2.5"))
)

PUMP_INTENT_DEFAULTS: Dict[str, int] = {
    "cwu": 1,
    "cyr": 1,
    "dom_co": 0,
    "dom_podl": 0,
    "warsztat_co": 0,
    "warsztat_htr": 0,
    "warsztat_htr2": 0,
    "zraszacz_tunelu": 0,
    "psiarnia_co": 0,
    "psiarnia_podl": 0,
}

# Mapping key -> relay channel used by pump cards in UI.
PUMP_KEY_TO_RL_CH: Dict[str, int] = {
    "cwu": 2,
    "cyr": 3,
    "dom_co": 4,
    "dom_podl": 5,
    "warsztat_co": 6,
    "warsztat_htr": 10,
    "warsztat_htr2": 12,
    "zraszacz_tunelu": 8,
    "psiarnia_co": 7,
    "psiarnia_podl": 9,
}
PUMP_RL_ADDR = int(os.getenv("SURE_PUMP_RL_ADDR", "1"))
BACKEND_ONLY_PUMP_KEYS = {"warsztat_htr2"}
PUMP_KEY_BY_RL_CH: Dict[int, str] = {int(ch): key for key, ch in PUMP_KEY_TO_RL_CH.items()}

def _coerce_intent01(v: Any) -> int:
    if isinstance(v, bool):
        return 1 if v else 0
    if isinstance(v, (int, float)):
        return 1 if float(v) != 0.0 else 0
    if isinstance(v, str):
        t = v.strip().lower()
        if t in ("1", "true", "on", "yes", "y"):
            return 1
        if t in ("0", "false", "off", "no", "n", ""):
            return 0
    raise ValueError(f"invalid intent value: {v!r}")

def _get_pump_intents() -> Dict[str, int]:
    out: Dict[str, int] = {}
    for key, default_v in PUMP_INTENT_DEFAULTS.items():
        attr = f"pump_intent_{key}"
        try:
            out[key] = _coerce_intent01(getattr(SETPOINTS, attr, default_v))
        except Exception:
            out[key] = int(default_v)
    return out

def _inject_pump_intents(dst: Dict[str, Any]) -> None:
    if not isinstance(dst, dict):
        return
    intents = _get_pump_intents()
    for key, val in intents.items():
        field = f"pump_intent_{key}"
        if key in BACKEND_ONLY_PUMP_KEYS:
            intent = int(val)
            dst[field] = intent
            actual = _cfg_num_int(dst.get(f"pump_actual_{key}"), 0)
            desired, reason = _backend_only_desired_and_reason(intent, dst)
            if intent == 1 and actual == 0 and desired == 1:
                reason = "blocked_or_waiting"
            if intent == 0 and actual == 1:
                reason = "relay_on_with_intent_off"
            if intent == 1 and actual == 1 and desired == 0:
                reason = "relay_on_with_intent_off"
            dst[f"pump_reason_{key}"] = reason
            continue
        if field not in dst or dst.get(field) is None:
            dst[field] = int(val)

def _backend_only_desired_and_reason(intent: int, snap: Optional[Dict[str, Any]]) -> Tuple[int, str]:
    d = snap if isinstance(snap, dict) else {}
    i = 1 if int(intent) else 0
    t_piec = _cfg_num_float(d.get("temp_c"), None)
    sp_max = _cfg_num_float(d.get("sp_max_c"), None)
    unlock = _cfg_num_float(SETPOINTS_EXTRAS.get("pump_unlock_temp_c"), None)
    mode_now = str(d.get("mode") or "").strip().upper()
    state_now = str(d.get("state") or "").strip().upper()
    alarm_now = str(d.get("alarm") or "NONE").strip().upper()

    if (t_piec is not None) and (sp_max is not None) and (t_piec >= sp_max):
        return 1, "overheat_forced"
    if i == 0:
        return 0, "intent_off_applied"
    if mode_now == "MANUAL":
        return 1, "intent_on_applied"
    if (t_piec is not None) and (unlock is not None) and (unlock > 0.0) and (t_piec < unlock):
        return 0, "blocked_unlock_temp"
    if alarm_now not in ("", "NONE", "OVERHEAT"):
        return 0, "blocked_alarm"
    return 1, "intent_on_applied"


SETPOINTS_EXTRAS: Dict[str, Any] = {
    "feed_on_work_s": 8.0,
    "feed_on_hold_s": 3.0,
    "feed_off_work_s": 25.0,
    "feed_off_hold_s": 60.0,
    "fan_enabled": 1,
    "fan_auto_max_hz": 80.0,
    "fan_delta_hi_c": 10.0,
    "fan_delta_mid_c": 4.0,
    "fan_delta_lo_c": 1.0,
    "fan_purge_pct": 40,
    "fan_ign_pct": 55,
    "fan_hi_pct": 95,
    "fan_mid_pct": 70,
    "fan_lo_pct": 55,
    "fan_hold_pct": 30,
    "fan_burnout_pct": 60,
    "burnout_spaliny_temp_c": 50.0,
    "speed_cwu_enabled": 0,
    "speed_cwu_fan_hz": 55.0,
    "speed_cwu_ab_force": 1,
    "speed_cwu_disable_on_target": 1,
    "speed_cwu_auto_off_temp_lt_cwu": 1,
    "pump_unlock_temp_c": 35.0,
    "cwu_priority_enabled": 1,
    "cwu_priority_temp_c": 60.0,
    "tunel_sprinkler_temp_c": 0.0,
    "tunel_sprinkler_on_s": 0,
    "feeder_shift_s": 60,
    "flame_forces_feeder_shift": 0,
    "profile_active": "KOMFORT",
    "profile_source": "manual",
    "schedule_enabled": 0,
    "schedule_next_ts": 0,
    "schedule_next_profile": "KOMFORT",
    "schedule_slots": [
        {"time": "06:00", "profile": "KOMFORT"},
        {"time": "16:00", "profile": "MOC"},
        {"time": "22:00", "profile": "EKO"},
    ],
    "cfg_rev": 0,
}

STM_PUMP_KEYS: Tuple[str, ...] = (
    "cwu",
    "cyr",
    "dom_co",
    "dom_podl",
    "warsztat_co",
    "warsztat_htr",
    "zraszacz_tunelu",
    "psiarnia_co",
    "psiarnia_podl",
)

STM_PUMP_KEY_TO_TOKEN: Dict[str, str] = {
    "cwu": "CWU",
    "cyr": "CYR",
    "dom_co": "DOM_CO",
    "dom_podl": "DOM_PODL",
    "warsztat_co": "WARSZTAT_CO",
    "warsztat_htr": "WARSZTAT_HTR",
    "zraszacz_tunelu": "ZRASZACZ_TUNELU",
    "psiarnia_co": "PSIARNIA_CO",
    "psiarnia_podl": "PSIARNIA_PODL",
}

_STM_PROFILE_NORM = {
    "EKO": "EKO",
    "ECO": "EKO",
    "KOMFORT": "KOMFORT",
    "MOC": "MOC",
}

STM_MUTABLE_KEYS = {
    "temp_target_c",
    "temp_boiler_max_c",
    "afterburner_enabled",
    "afterburner_tc_delta_c",
    "afterburner_hold_tc_delta_c",
    "afterburner_min_off_s",
    "afterburner_feed_on_s",
    "feed_on_work_s",
    "feed_on_hold_s",
    "feed_off_work_s",
    "feed_off_hold_s",
    "fan_enabled",
    "fan_auto_max_hz",
    "fan_delta_hi_c",
    "fan_delta_mid_c",
    "fan_delta_lo_c",
    "fan_purge_pct",
    "fan_ign_pct",
    "fan_hi_pct",
    "fan_mid_pct",
    "fan_lo_pct",
    "fan_hold_pct",
    "fan_burnout_pct",
    "burnout_spaliny_temp_c",
    "speed_cwu_enabled",
    "speed_cwu_fan_hz",
    "speed_cwu_ab_force",
    "speed_cwu_disable_on_target",
    "speed_cwu_auto_off_temp_lt_cwu",
    "pump_unlock_temp_c",
    "cwu_priority_enabled",
    "cwu_priority_temp_c",
    "tunel_sprinkler_temp_c",
    "tunel_sprinkler_on_s",
    "feeder_shift_s",
    "flame_forces_feeder_shift",
    "profile_active",
    "schedule_enabled",
    "schedule_slots",
    *[f"pump_intent_{k}" for k in STM_PUMP_KEYS],
}

# Fields kept by backend/UI only.
LOCAL_ONLY_SETPOINT_KEYS = {
    "afterburner_feed_off_s",
}

def _cfg_parse_kv(raw: str) -> Dict[str, str]:
    kv: Dict[str, str] = {}
    for ln in (raw or "").splitlines():
        ln = (ln or "").strip()
        if not ln or "=" not in ln:
            continue
        k, v = ln.split("=", 1)
        kk = str(k or "").strip().upper()
        if not kk:
            continue
        kv[kk] = str(v or "").strip()
    return kv


def _cfg_num_float(v: Any, default: Optional[float] = None) -> Optional[float]:
    try:
        txt = str(v).strip().replace(",", ".")
        if not txt or txt.upper() == "NA":
            return default
        return float(txt)
    except Exception:
        return default


def _cfg_num_int(v: Any, default: Optional[int] = None) -> Optional[int]:
    try:
        if isinstance(v, bool):
            return 1 if v else 0
        if isinstance(v, (int, float)):
            return int(float(v))
        txt = str(v).strip()
        if not txt or txt.upper() == "NA":
            return default
        t = txt.lower()
        if t in ("true", "on", "yes", "y"):
            return 1
        if t in ("false", "off", "no", "n"):
            return 0
        return int(float(txt))
    except Exception:
        return default

_AUTO_SAVE_CFG_ON_SETPOINTS = int(_cfg_num_int(os.environ.get("SURE_AUTO_SAVE_CFG_ON_SETPOINTS", "1"), 1) or 0)
_AUTO_SAVE_CFG_MIN_GAP_S = max(0.0, float(_cfg_num_float(os.environ.get("SURE_AUTO_SAVE_CFG_MIN_GAP_S", "3"), 3.0) or 3.0))
_auto_save_cfg_last_ts = 0.0


def _cfg_norm_profile(v: Any, default: str = "KOMFORT") -> str:
    s = str(v or "").strip().upper()
    return _STM_PROFILE_NORM.get(s, default)


def _cfg_values_equal(a: Any, b: Any) -> bool:
    if isinstance(a, (int, float, str, bool)) and isinstance(b, (int, float, str, bool)):
        af = _cfg_num_float(a, None)
        bf = _cfg_num_float(b, None)
        if af is not None and bf is not None:
            return abs(float(af) - float(bf)) < 1e-6
    return a == b


_STM_CAP_CACHE: Dict[str, Any] = {"ts": 0.0, "caps": {}}


def _stm_detect_capabilities(force: bool = False) -> Dict[str, bool]:
    now = time.time()
    try:
        if (not force) and (now - float(_STM_CAP_CACHE.get("ts", 0.0)) < 15.0):
            caps = _STM_CAP_CACHE.get("caps")
            if isinstance(caps, dict) and caps:
                return caps  # type: ignore[return-value]
    except Exception:
        pass

    try:
        with _STATUS_LOCK_V1:
            snap = dict(_STATUS_CACHE_V1.get("data") or {})
    except Exception:
        snap = {}
    if snap:
        raw_cached = str(snap.get("received_raw") or "")
        pi_supported = any((snap.get(f"pump_intent_{k}") in (0, 1)) for k in STM_PUMP_KEYS)
        if not pi_supported:
            pi_supported = any((f"PI_{STM_PUMP_KEY_TO_TOKEN.get(k, k.upper())}=" in raw_cached) for k in STM_PUMP_KEYS)
        cfg_supported = bool(
            (snap.get("cfg_rev") is not None)
            or snap.get("profile_active")
            or ("CFG_REV=" in raw_cached)
            or ("PROF_ACTIVE=" in raw_cached)
            or ("SPEED_CWU_EN=" in raw_cached)
        )
        schedule_supported = bool(
            snap.get("schedule_slots")
            or ("SCH1_TIME=" in raw_cached)
            or ("SCH2_TIME=" in raw_cached)
            or ("SCH3_TIME=" in raw_cached)
        )
        if pi_supported or cfg_supported or schedule_supported:
            caps = {
                "pi_fields": bool(pi_supported),
                "cfg_fields": bool(cfg_supported),
                "schedule_fields": bool(schedule_supported),
            }
            _STM_CAP_CACHE["ts"] = now
            _STM_CAP_CACHE["caps"] = caps
            return caps

    raw = stm_netcmd("GETS")
    kv = _cfg_parse_kv(raw)

    pi_supported = any((f"PI_{STM_PUMP_KEY_TO_TOKEN.get(k, k.upper())}" in kv) for k in STM_PUMP_KEYS)
    caps = {
        "pi_fields": bool(pi_supported),
        "cfg_fields": bool(("CFG_REV" in kv) or ("PROF_ACTIVE" in kv) or ("SPEED_CWU_EN" in kv)),
        "schedule_fields": bool(any((f"SCH{i}_TIME" in kv) or (f"SCH{i}_PROF" in kv) for i in range(1, 4))),
    }
    _STM_CAP_CACHE["ts"] = now
    _STM_CAP_CACHE["caps"] = caps
    return caps


def _send_pump_intent_with_retries(key: str, intent: int, retries: int = 2) -> str:
    def _pi_from_raw(raw_text: str) -> Optional[int]:
        token_local = STM_PUMP_KEY_TO_TOKEN.get(str(key), str(key).upper())
        m = re.search(rf"(?m)^PI_{re.escape(token_local)}\s*=\s*([01])\s*$", str(raw_text or ""))
        if not m:
            return None
        try:
            return int(m.group(1))
        except Exception:
            return None

    def _verify_pi(expected: int, timeout_s: float = 1.2) -> Tuple[bool, Optional[int]]:
        deadline = time.time() + max(0.5, float(timeout_s))
        last_seen: Optional[int] = None
        while time.time() < deadline:
            try:
                raw = str(stm_netcmd("GETS", timeout_s=1.6) or "")
            except Exception:
                raw = ""
            seen = _pi_from_raw(raw)
            if seen in (0, 1):
                last_seen = int(seen)
                if last_seen == int(expected):
                    return True, last_seen
            time.sleep(0.08)
        return False, last_seen

    token = STM_PUMP_KEY_TO_TOKEN.get(str(key), str(key).upper())
    cmd = f"SET PUMP_INTENT {token} {1 if int(intent) else 0}"
    last_err = ""
    for attempt in range(max(0, int(retries)) + 1):
        try:
            rsp = str(stm_netcmd(cmd, timeout_s=3.2) or "").strip()
            if rsp.startswith("OK"):
                ok, seen = _verify_pi(int(intent), timeout_s=1.0 + (attempt * 0.25))
                if ok:
                    return rsp
                last_err = f"pump_intent_verify_mismatch:{'' if seen is None else seen}"
            else:
                last_err = rsp or "empty_ack"
        except Exception as e:
            last_err = str(getattr(e, "detail", None) or e or "pump_intent_send_failed")
        if attempt < int(retries):
            time.sleep(0.14 + (attempt * 0.12))
    return ""


def _refresh_status_cache_now(timeout_s: float = 2.5, origin: str = "manual_write") -> Dict[str, Any]:
    raw = str(stm_netcmd("GETS", timeout_s=float(timeout_s)) or "")
    fresh = _v1_parse_raw(raw)
    try:
        _modbus_merge_into(fresh)
    except Exception:
        pass
    _apply_environment_sensor_aliases(fresh)
    _apply_raw_sensor_rcs(fresh)
    _apply_live_th_visibility(fresh)
    fresh_now = _v1_time.time()
    with _STATUS_LOCK_V1:
        prev = _STATUS_CACHE_V1.get("data")
    if _v1_reboot_detected(fresh, prev):
        _v1_clear_runtime_holds()
        prev = None
    _v1_hold_last_control_values(fresh, prev)
    _v1_hold_last_relay_values(fresh, prev)
    _v1_hold_last_pump_values(fresh, prev, fresh_now)
    _v1_hold_last_sensor_values(fresh, prev, fresh_now)
    _pump_diag_tick(fresh, fresh_now, origin=origin)
    with _STATUS_LOCK_V1:
        fresh["ok"] = True
        fresh["source"] = "stm"
        _STATUS_CACHE_V1["data"] = fresh
        _STATUS_CACHE_V1["ts"] = fresh_now
        _STATUS_CACHE_V1["err"] = None
        return dict(fresh)


def _setpoints_payload_now() -> Dict[str, Any]:
    payload = SETPOINTS.model_dump()
    for k, v in dict(SETPOINTS_EXTRAS).items():
        if k not in payload:
            payload[k] = v
    if "pump_unlock_temp_c" in payload and "pump_release_delta_c" not in payload:
        payload["pump_release_delta_c"] = payload.get("pump_unlock_temp_c")
    elif "pump_release_delta_c" in payload and "pump_unlock_temp_c" not in payload:
        payload["pump_unlock_temp_c"] = payload.get("pump_release_delta_c")
    _inject_pump_intents(payload)
    return payload


def _setpoints_rt_kv_from_status_cache() -> Dict[str, str]:
    snap: Dict[str, Any] = {}
    try:
        lock = globals().get("_STATUS_LOCK_V1")
        if lock is not None:
            with lock:
                snap = dict((_STATUS_CACHE_V1 or {}).get("data") or {})
        else:
            snap = dict((_STATUS_CACHE_V1 or {}).get("data") or {})
    except Exception:
        snap = {}
    if not snap:
        return {}

    kv: Dict[str, str] = {}
    v = _cfg_num_float(snap.get("sp_target_c"), None)
    if v is not None:
        kv["SP_TARGET"] = f"{float(v):.1f}"
    v = _cfg_num_float(snap.get("sp_max_c"), None)
    if v is not None:
        kv["SP_MAX"] = f"{float(v):.1f}"
    v = _cfg_num_int(snap.get("ab_en"), None)
    if v is not None:
        kv["ABEN"] = "1" if int(v) else "0"
    v = _cfg_num_float(snap.get("ab_diff_c"), None)
    if v is not None:
        kv["ABDIFF10"] = str(int(round(float(v) * 10.0)))
    v = _cfg_num_float(snap.get("ab_hold_diff_c"), None)
    if v is not None:
        kv["ABHOLDDIFF10"] = str(int(round(float(v) * 10.0)))
    v = _cfg_num_int(snap.get("ab_min_s"), None)
    if v is not None:
        kv["ABMIN_MS"] = str(int(max(0, int(v)) * 1000))
    v = _cfg_num_float(snap.get("ab_on_s"), None)
    if v is not None:
        kv["ABON_MS"] = str(int(max(0.0, float(v)) * 1000.0))
    v = _cfg_num_int(snap.get("flame_shift_en"), None)
    if v is not None:
        kv["FLAME_SHIFT_EN"] = "1" if int(v) else "0"
    return kv


def _refresh_setpoints_from_stm(force: bool = False) -> Dict[str, Any]:
    global SETPOINTS, SETPOINTS_UPDATED_AT, SETPOINTS_EXTRAS, _SETPOINTS_REFRESH_LAST_TS

    now_ts = time.time()
    if (not force) and _SETPOINTS_REFRESH_LAST_TS > 0.0:
        if (now_ts - _SETPOINTS_REFRESH_LAST_TS) < float(_SETPOINTS_REFRESH_MIN_GAP_S):
            return _setpoints_payload_now()

    initial_refresh = _SETPOINTS_REFRESH_LAST_TS <= 0.0
    lock_timeout = 1.4 if initial_refresh else 0.2
    if not _SETPOINTS_REFRESH_LOCK.acquire(timeout=lock_timeout):
        return _setpoints_payload_now()

    try:
        now_ts = time.time()
        if (not force) and _SETPOINTS_REFRESH_LAST_TS > 0.0:
            if (now_ts - _SETPOINTS_REFRESH_LAST_TS) < float(_SETPOINTS_REFRESH_MIN_GAP_S):
                return _setpoints_payload_now()

        prev_payload = _setpoints_payload_now()

        try:
            _stm_mark_write_window(1.8)
        except Exception:
            pass
        try:
            raw = stm_netcmd("GETCFG", timeout_s=2.2)
        except Exception:
            raw = stm_netcmd("GETS", timeout_s=2.0)
        kv = _cfg_parse_kv(raw)
        # Some STM builds expose runtime/tuning fields only in GETS (not GETCFG).
        # First use the already-fresh status cache to avoid a second round-trip.
        rt_need = ("SP_TARGET", "SP_MAX", "ABEN", "ABDIFF10", "ABHOLDDIFF10", "ABMIN_MS", "ABON_MS", "FLAME_SHIFT_EN")
        kv_rt_cache = _setpoints_rt_kv_from_status_cache()
        for kk in rt_need:
            if (kk not in kv) and (kk in kv_rt_cache):
                kv[kk] = kv_rt_cache[kk]
        if any(k not in kv for k in rt_need):
            try:
                _stm_mark_write_window(1.1)
            except Exception:
                pass
            try:
                kv_rt = _cfg_parse_kv(stm_netcmd("GETS", timeout_s=1.6))
                for kk in rt_need:
                    if (kk not in kv) and (kk in kv_rt):
                        kv[kk] = kv_rt[kk]
            except Exception:
                pass

        core = SETPOINTS.model_dump()
        extras = dict(SETPOINTS_EXTRAS)

        v = _cfg_num_float(kv.get("SP_TARGET"), None)
        if v is not None:
            core["temp_target_c"] = float(v)
        v = _cfg_num_float(kv.get("SP_MAX"), None)
        if v is not None:
            core["temp_boiler_max_c"] = float(v)
        v = _cfg_num_int(kv.get("ABEN"), None)
        if v is not None:
            core["afterburner_enabled"] = bool(v)
        v = _cfg_num_int(kv.get("ABDIFF10"), None)
        if v is not None:
            core["afterburner_tc_delta_c"] = float(v) / 10.0
        v = _cfg_num_int(kv.get("ABHOLDDIFF10"), None)
        if v is not None:
            core["afterburner_hold_tc_delta_c"] = float(v) / 10.0
        v = _cfg_num_int(kv.get("ABMIN_MS"), None)
        if v is not None:
            core["afterburner_min_off_s"] = int(max(0, round(float(v) / 1000.0)))
        v = _cfg_num_int(kv.get("ABON_MS"), None)
        if v is not None:
            core["afterburner_feed_on_s"] = float(v) / 1000.0
        v = _cfg_num_int(kv.get("FLAME_SHIFT_EN"), None)
        if v is not None:
            core["flame_forces_feeder_shift"] = bool(v)
        v = _cfg_num_float(kv.get("FEED_ON_WORK_S"), None)
        if v is not None:
            extras["feed_on_work_s"] = float(v)
        v = _cfg_num_float(kv.get("FEED_OFF_WORK_S"), None)
        if v is not None:
            extras["feed_off_work_s"] = float(v)
        v = _cfg_num_float(kv.get("FEED_ON_HOLD_S"), None)
        if v is not None:
            extras["feed_on_hold_s"] = float(v)
        v = _cfg_num_float(kv.get("FEED_OFF_HOLD_S"), None)
        if v is not None:
            extras["feed_off_hold_s"] = float(v)
        v = _cfg_num_int(kv.get("FAN_EN"), None)
        if v is not None:
            extras["fan_enabled"] = int(1 if v else 0)
        v = _cfg_num_float(kv.get("FAN_MAX_HZ"), None)
        if v is not None:
            extras["fan_auto_max_hz"] = float(v)
        v = _cfg_num_float(kv.get("FAN_DELTA_HI"), None)
        if v is not None:
            extras["fan_delta_hi_c"] = float(v)
        v = _cfg_num_float(kv.get("FAN_DELTA_MID"), None)
        if v is not None:
            extras["fan_delta_mid_c"] = float(v)
        v = _cfg_num_float(kv.get("FAN_DELTA_LO"), None)
        if v is not None:
            extras["fan_delta_lo_c"] = float(v)
        v = _cfg_num_int(kv.get("FAN_PURGE_PCT"), None)
        if v is not None:
            extras["fan_purge_pct"] = int(max(0, min(100, v)))
        v = _cfg_num_int(kv.get("FAN_IGN_PCT"), None)
        if v is not None:
            extras["fan_ign_pct"] = int(max(0, min(100, v)))
        v = _cfg_num_int(kv.get("FAN_HI_PCT"), None)
        if v is not None:
            extras["fan_hi_pct"] = int(max(0, min(100, v)))
        v = _cfg_num_int(kv.get("FAN_MID_PCT"), None)
        if v is not None:
            extras["fan_mid_pct"] = int(max(0, min(100, v)))
        v = _cfg_num_int(kv.get("FAN_LO_PCT"), None)
        if v is not None:
            extras["fan_lo_pct"] = int(max(0, min(100, v)))
        v = _cfg_num_int(kv.get("FAN_HOLD_PCT"), None)
        if v is not None:
            extras["fan_hold_pct"] = int(max(0, min(100, v)))
        v = _cfg_num_int(kv.get("FAN_BURNOUT_PCT"), None)
        if v is not None:
            extras["fan_burnout_pct"] = int(max(0, min(100, v)))
        v = _cfg_num_float(kv.get("BURNOUT_SPALINY"), None)
        if v is not None:
            extras["burnout_spaliny_temp_c"] = float(v)

        v = _cfg_num_int(kv.get("SPEED_CWU_EN"), None)
        if v is not None:
            extras["speed_cwu_enabled"] = int(1 if v else 0)
        v = _cfg_num_float(kv.get("SPEED_CWU_FAN_HZ"), None)
        if v is not None:
            extras["speed_cwu_fan_hz"] = float(v)
        v = _cfg_num_int(kv.get("SPEED_CWU_AB_FORCE"), None)
        if v is not None:
            extras["speed_cwu_ab_force"] = int(1 if v else 0)
        v = _cfg_num_int(kv.get("SPEED_CWU_AUTO_OFF_LT_CWU"), None)
        if v is not None:
            vv = int(1 if v else 0)
            extras["speed_cwu_disable_on_target"] = vv
            extras["speed_cwu_auto_off_temp_lt_cwu"] = vv
        v = _cfg_num_float(kv.get("PUMP_UNLOCK_T"), None)
        if v is not None:
            extras["pump_unlock_temp_c"] = float(v)
        v = _cfg_num_int(kv.get("CWU_PRIO_EN"), None)
        if v is not None:
            extras["cwu_priority_enabled"] = int(1 if v else 0)
        v = _cfg_num_float(kv.get("CWU_PRIO_TEMP"), None)
        if v is not None:
            extras["cwu_priority_temp_c"] = float(v)
        v = _cfg_num_float(kv.get("TSPR_TEMP"), None)
        if v is not None:
            extras["tunel_sprinkler_temp_c"] = float(v)
        v = _cfg_num_int(kv.get("TSPR_ON_S"), None)
        if v is not None:
            extras["tunel_sprinkler_on_s"] = int(max(0, v))
        v = _cfg_num_int(kv.get("FEED_SHIFT_S"), None)
        if v is not None:
            core["feeder_shift_s"] = int(max(60, min(300, v)))

        extras["profile_active"] = _cfg_norm_profile(kv.get("PROF_ACTIVE"), extras.get("profile_active", "KOMFORT"))
        extras["profile_source"] = str(kv.get("PROF_SOURCE", extras.get("profile_source", "manual"))).strip().lower() or "manual"
        v = _cfg_num_int(kv.get("SCH_EN"), None)
        if v is not None:
            extras["schedule_enabled"] = int(1 if v else 0)
        v = _cfg_num_int(kv.get("SCH_NEXT_TS"), None)
        if v is not None:
            extras["schedule_next_ts"] = int(v)
        extras["schedule_next_profile"] = _cfg_norm_profile(
            kv.get("SCH_NEXT_PROF"), extras.get("schedule_next_profile", extras.get("profile_active", "KOMFORT"))
        )

        has_slot_keys = any(
            (f"SCH{idx}_TIME" in kv) or (f"SCH{idx}_PROF" in kv)
            for idx in range(1, 4)
        )
        if has_slot_keys:
            slots = []
            prev_slots = extras.get("schedule_slots") if isinstance(extras.get("schedule_slots"), list) else []
            for idx in range(1, 4):
                prev = prev_slots[idx - 1] if (idx - 1) < len(prev_slots) and isinstance(prev_slots[idx - 1], dict) else {}
                t = str(kv.get(f"SCH{idx}_TIME", prev.get("time", "00:00"))).strip()
                p = _cfg_norm_profile(kv.get(f"SCH{idx}_PROF"), _cfg_norm_profile(prev.get("profile"), "KOMFORT"))
                if not t:
                    t = "00:00"
                slots.append({"time": t, "profile": p})
            extras["schedule_slots"] = slots

        v = _cfg_num_int(kv.get("CFG_REV"), None)
        if v is not None:
            extras["cfg_rev"] = int(v)

        for key in STM_PUMP_KEYS:
            token = STM_PUMP_KEY_TO_TOKEN.get(key, key.upper())
            pi = _cfg_num_int(kv.get(f"PI_{token}"), None)
            if pi is not None:
                core[f"pump_intent_{key}"] = int(1 if pi else 0)

        try:
            SETPOINTS = Setpoints(**core)
        except Exception as e:
            raise HTTPException(status_code=502, detail=f"Invalid STM config payload: {e}")
        SETPOINTS_EXTRAS = extras
        out = _setpoints_payload_now()
        if out != prev_payload:
            SETPOINTS_UPDATED_AT = time.time()
        _SETPOINTS_REFRESH_LAST_TS = time.time()
        return out
    finally:
        _SETPOINTS_REFRESH_LOCK.release()


def _cfg_send(cmd: str, allow_fail: bool = False):
    try:
        resp = stm_netcmd(cmd)
        txt = str(resp or "").strip()
        if txt.startswith("OK") or txt.startswith("ERR") or txt == "":
            _parse_ok_or_raise(txt)
        return resp
    except HTTPException:
        if allow_fail:
            return ""
        raise
    except Exception as e:
        if allow_fail:
            return ""
        raise HTTPException(status_code=502, detail=f"STM config command failed: {cmd}: {e}")

def _auto_save_cfg_after_setpoints(changed_keys: Optional[List[str]] = None) -> None:
    global _auto_save_cfg_last_ts
    if _AUTO_SAVE_CFG_ON_SETPOINTS == 0:
        return
    if changed_keys:
        touched = False
        for k in changed_keys:
            if k in STM_MUTABLE_KEYS:
                touched = True
                break
        if not touched:
            return
    now = time.time()
    if (now - float(_auto_save_cfg_last_ts)) < float(_AUTO_SAVE_CFG_MIN_GAP_S):
        return
    _cfg_send("SAVE", allow_fail=True)
    _auto_save_cfg_last_ts = now


def _validate_fan_settings_payload(payload: Dict[str, Any]) -> None:
    merged = _setpoints_payload_now()
    if isinstance(payload, dict):
        merged.update(payload)

    fan_delta_hi = _cfg_num_float(merged.get("fan_delta_hi_c"), None)
    fan_delta_mid = _cfg_num_float(merged.get("fan_delta_mid_c"), None)
    fan_delta_lo = _cfg_num_float(merged.get("fan_delta_lo_c"), None)
    if fan_delta_hi is not None and fan_delta_mid is not None and fan_delta_lo is not None:
        if not (fan_delta_hi >= fan_delta_mid >= fan_delta_lo):
            raise HTTPException(
                status_code=422,
                detail="Nieprawidlowe delty wentylatora: Delta HI musi byc >= Delta MID >= Delta LO.",
            )


def _apply_setpoints_to_stm(payload: Dict[str, Any]):
    cmds: List[str] = []

    t = _cfg_num_float(payload.get("temp_target_c"), None)
    if t is not None:
        cmds.append(f"SET SP_TARGET {float(t):.1f}")
    t = _cfg_num_float(payload.get("temp_boiler_max_c"), None)
    if t is not None:
        cmds.append(f"SET SP_MAX {float(t):.1f}")

    t = _cfg_num_int(payload.get("afterburner_enabled"), None)
    if t is not None:
        cmds.append(f"SET ABEN {1 if t else 0}")
    t = _cfg_num_float(payload.get("afterburner_tc_delta_c"), None)
    if t is not None:
        cmds.append(f"SET ABDIFF10 {int(round(float(t) * 10.0))}")
    t = _cfg_num_float(payload.get("afterburner_hold_tc_delta_c"), None)
    if t is not None:
        cmds.append(f"SET ABHOLDDIFF10 {int(round(float(t) * 10.0))}")
    t = _cfg_num_int(payload.get("afterburner_min_off_s"), None)
    if t is not None:
        cmds.append(f"SET ABMIN_MS {int(max(0, int(t)) * 1000)}")
    t = _cfg_num_float(payload.get("afterburner_feed_on_s"), None)
    if t is not None:
        cmds.append(f"SET ABON_MS {int(max(0, round(float(t) * 1000.0)))}")
    t = _cfg_num_float(payload.get("feed_on_work_s"), None)
    if t is not None:
        cmds.append(f"SET FEED_ON_WORK_S {float(t):.1f}")
    t = _cfg_num_float(payload.get("feed_off_work_s"), None)
    if t is not None:
        cmds.append(f"SET FEED_OFF_WORK_S {float(t):.1f}")
    t = _cfg_num_float(payload.get("feed_on_hold_s"), None)
    if t is not None:
        cmds.append(f"SET FEED_ON_HOLD_S {float(t):.1f}")
    t = _cfg_num_float(payload.get("feed_off_hold_s"), None)
    if t is not None:
        cmds.append(f"SET FEED_OFF_HOLD_S {float(t):.1f}")
    t = _cfg_num_int(payload.get("fan_enabled"), None)
    if t is not None:
        cmds.append(f"SET FAN_EN {1 if t else 0}")
    t = _cfg_num_float(payload.get("fan_auto_max_hz"), None)
    if t is not None:
        cmds.append(f"SET FAN_MAX_HZ {float(t):.1f}")
    fan_delta_hi = _cfg_num_float(payload.get("fan_delta_hi_c"), None)
    fan_delta_mid = _cfg_num_float(payload.get("fan_delta_mid_c"), None)
    fan_delta_lo = _cfg_num_float(payload.get("fan_delta_lo_c"), None)
    if fan_delta_hi is not None or fan_delta_mid is not None or fan_delta_lo is not None:
        fan_delta_hi_eff = float(fan_delta_hi if fan_delta_hi is not None else SETPOINTS_EXTRAS.get("fan_delta_hi_c", 10.0))
        fan_delta_mid_eff = float(fan_delta_mid if fan_delta_mid is not None else SETPOINTS_EXTRAS.get("fan_delta_mid_c", 4.0))
        fan_delta_lo_eff = float(fan_delta_lo if fan_delta_lo is not None else SETPOINTS_EXTRAS.get("fan_delta_lo_c", 1.0))
        cmds.append(
            "SET FAN_DELTAS "
            f"{fan_delta_hi_eff:.1f} "
            f"{fan_delta_mid_eff:.1f} "
            f"{fan_delta_lo_eff:.1f}"
        )
    t = _cfg_num_int(payload.get("fan_purge_pct"), None)
    if t is not None:
        cmds.append(f"SET FAN_PURGE_PCT {int(max(0, min(100, t)))}")
    t = _cfg_num_int(payload.get("fan_ign_pct"), None)
    if t is not None:
        cmds.append(f"SET FAN_IGN_PCT {int(max(0, min(100, t)))}")
    t = _cfg_num_int(payload.get("fan_hi_pct"), None)
    if t is not None:
        cmds.append(f"SET FAN_HI_PCT {int(max(0, min(100, t)))}")
    t = _cfg_num_int(payload.get("fan_mid_pct"), None)
    if t is not None:
        cmds.append(f"SET FAN_MID_PCT {int(max(0, min(100, t)))}")
    t = _cfg_num_int(payload.get("fan_lo_pct"), None)
    if t is not None:
        cmds.append(f"SET FAN_LO_PCT {int(max(0, min(100, t)))}")
    t = _cfg_num_int(payload.get("fan_hold_pct"), None)
    if t is not None:
        cmds.append(f"SET FAN_HOLD_PCT {int(max(0, min(100, t)))}")
    t = _cfg_num_int(payload.get("fan_burnout_pct"), None)
    if t is not None:
        cmds.append(f"SET FAN_BURNOUT_PCT {int(max(0, min(100, t)))}")
    t = _cfg_num_float(payload.get("burnout_spaliny_temp_c"), None)
    if t is not None:
        cmds.append(f"SET BURNOUT_SPALINY {float(t):.1f}")

    t = _cfg_num_int(payload.get("speed_cwu_enabled"), None)
    if t is not None:
        cmds.append(f"SET SPEED_CWU_EN {1 if t else 0}")
    t = _cfg_num_float(payload.get("speed_cwu_fan_hz"), None)
    if t is not None:
        cmds.append(f"SET SPEED_CWU_FAN_HZ {float(t):.1f}")
    t = _cfg_num_int(payload.get("speed_cwu_ab_force"), None)
    if t is not None:
        cmds.append(f"SET SPEED_CWU_AB_FORCE {1 if t else 0}")
    t = _cfg_num_int(payload.get("speed_cwu_disable_on_target"), None)
    if t is None:
        t = _cfg_num_int(payload.get("speed_cwu_auto_off_temp_lt_cwu"), None)
    if t is not None:
        cmds.append(f"SET SPEED_CWU_AUTO_OFF_LT_CWU {1 if t else 0}")
    t = _cfg_num_float(payload.get("pump_unlock_temp_c"), None)
    if t is None:
        t = _cfg_num_float(payload.get("pump_release_delta_c"), None)
    if t is not None:
        cmds.append(f"SET PUMP_UNLOCK_T {float(t):.1f}")
    t = _cfg_num_int(payload.get("cwu_priority_enabled"), None)
    if t is not None:
        cmds.append(f"SET CWU_PRIO_EN {1 if t else 0}")
    t = _cfg_num_float(payload.get("cwu_priority_temp_c"), None)
    if t is not None:
        cmds.append(f"SET CWU_PRIO_TEMP {float(t):.1f}")
    t = _cfg_num_float(payload.get("tunel_sprinkler_temp_c"), None)
    if t is not None:
        cmds.append(f"SET TSPR_TEMP {float(t):.1f}")
    t = _cfg_num_int(payload.get("tunel_sprinkler_on_s"), None)
    if t is not None:
        cmds.append(f"SET TSPR_ON_S {int(max(0, t))}")
    t = _cfg_num_int(payload.get("feeder_shift_s"), None)
    if t is not None:
        cmds.append(f"SET FEED_SHIFT_S {int(max(60, min(300, t)))}")
    t = _cfg_num_int(payload.get("flame_forces_feeder_shift"), None)
    if t is not None:
        cmds.append(f"SET FLAME_SHIFT_EN {1 if t else 0}")

    prof = payload.get("profile_active")
    if prof is not None:
        cmds.append(f"SET PROFILE {_cfg_norm_profile(prof)}")

    sch_en = _cfg_num_int(payload.get("schedule_enabled"), None)
    if sch_en is not None:
        cmds.append(f"SET SCH_EN {1 if sch_en else 0}")

    slots = payload.get("schedule_slots")
    if isinstance(slots, list):
        for idx, slot in enumerate(slots[:3], start=1):
            if not isinstance(slot, dict):
                continue
            hhmm = str(slot.get("time") or "").strip()
            prof = _cfg_norm_profile(slot.get("profile"), "KOMFORT")
            if hhmm:
                cmds.append(f"SET SCH_SLOT {idx} {hhmm} {prof}")

    for key in STM_PUMP_KEYS:
        raw = payload.get(f"pump_intent_{key}", None)
        if raw is None:
            continue
        try:
            intent = _coerce_intent01(raw)
        except Exception:
            continue
        cmds.append(f"SET PUMP_INTENT {STM_PUMP_KEY_TO_TOKEN.get(key, key)} {intent}")

    seen = set()
    for cmd in cmds:
        if cmd in seen:
            continue
        seen.add(cmd)
        allow_fail = (
            cmd.startswith("SET SPEED_CWU_")
            or cmd.startswith("SET PUMP_UNLOCK_T ")
            or cmd.startswith("SET PROFILE ")
            or cmd.startswith("SET SCH_")
            or cmd.startswith("SET PUMP_INTENT ")
        )
        _cfg_send(cmd, allow_fail=allow_fail)


# --- __SURE_SETPOINTS_AUDIT__ BEGIN ---
# Audit zmian nastaw do pliku JSONL, żeby było widać kiedy i jak zmieniane.
# Plik: /opt/sure-ctrl/data/setpoints_audit.jsonl (możesz nadpisać env: SETPOINTS_AUDIT_PATH)
SETPOINTS_AUDIT_PATH = os.getenv("SETPOINTS_AUDIT_PATH", "/opt/sure-ctrl/data/setpoints_audit.jsonl")
SETPOINTS_AUDIT_BOOL_KEYS = {
    "afterburner_enabled",
    "flame_forces_feeder_shift",
    "fan_enabled",
    "speed_cwu_enabled",
    "speed_cwu_ab_force",
    "speed_cwu_disable_on_target",
    "speed_cwu_auto_off_temp_lt_cwu",
    "cwu_priority_enabled",
    "schedule_enabled",
    "pump_intent_cwu",
    "pump_intent_cyr",
    "pump_intent_dom_co",
    "pump_intent_dom_podl",
    "pump_intent_warsztat_co",
    "pump_intent_warsztat_htr",
    "pump_intent_warsztat_htr2",
    "pump_intent_psiarnia_co",
    "pump_intent_psiarnia_podl",
}
SETPOINTS_AUDIT_INT_KEYS = {
    "afterburner_min_off_s",
    "tunel_sprinkler_on_s",
    "feeder_shift_s",
    "fan_purge_pct",
    "fan_ign_pct",
    "fan_hi_pct",
    "fan_mid_pct",
    "fan_lo_pct",
    "fan_hold_pct",
    "fan_burnout_pct",
}
SETPOINTS_AUDIT_FLOAT_KEYS = {
    "temp_target_c",
    "temp_feeder_alarm_c",
    "temp_boiler_max_c",
    "afterburner_feed_on_s",
    "afterburner_feed_off_s",
    "afterburner_tc_delta_c",
    "afterburner_hold_tc_delta_c",
    "feed_on_work_s",
    "feed_on_hold_s",
    "feed_off_work_s",
    "feed_off_hold_s",
    "fan_auto_max_hz",
    "fan_delta_hi_c",
    "fan_delta_mid_c",
    "fan_delta_lo_c",
    "burnout_spaliny_temp_c",
    "speed_cwu_fan_hz",
    "pump_unlock_temp_c",
    "cwu_priority_temp_c",
    "tunel_sprinkler_temp_c",
}
SETPOINTS_AUDIT_STRING_KEYS = {
    "profile_active",
}
SETPOINTS_AUDIT_KEYS = (
    "temp_target_c",
    "temp_feeder_alarm_c",
    "temp_boiler_max_c",
    "afterburner_enabled",
    "flame_forces_feeder_shift",
    "afterburner_feed_on_s",
    "afterburner_feed_off_s",
    "afterburner_tc_delta_c",
    "afterburner_hold_tc_delta_c",
    "afterburner_min_off_s",
    "feed_on_work_s",
    "feed_on_hold_s",
    "feed_off_work_s",
    "feed_off_hold_s",
    "fan_enabled",
    "fan_auto_max_hz",
    "fan_delta_hi_c",
    "fan_delta_mid_c",
    "fan_delta_lo_c",
    "fan_purge_pct",
    "fan_ign_pct",
    "fan_hi_pct",
    "fan_mid_pct",
    "fan_lo_pct",
    "fan_hold_pct",
    "fan_burnout_pct",
    "burnout_spaliny_temp_c",
    "speed_cwu_enabled",
    "speed_cwu_fan_hz",
    "speed_cwu_ab_force",
    "speed_cwu_disable_on_target",
    "speed_cwu_auto_off_temp_lt_cwu",
    "pump_unlock_temp_c",
    "cwu_priority_enabled",
    "cwu_priority_temp_c",
    "tunel_sprinkler_temp_c",
    "tunel_sprinkler_on_s",
    "feeder_shift_s",
    "profile_active",
    "schedule_enabled",
    "schedule_slots",
    "pump_intent_cwu",
    "pump_intent_cyr",
    "pump_intent_dom_co",
    "pump_intent_dom_podl",
    "pump_intent_warsztat_co",
    "pump_intent_warsztat_htr",
    "pump_intent_warsztat_htr2",
    "pump_intent_psiarnia_co",
    "pump_intent_psiarnia_podl",
)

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

def _audit_normalize_schedule_slots(v: Any) -> List[Dict[str, str]]:
    out: List[Dict[str, str]] = []
    if not isinstance(v, list):
        return out
    for item in v:
        if not isinstance(item, dict):
            continue
        tm = str(item.get("time") or "").strip()
        profile = str(item.get("profile") or "").strip().upper()
        if not tm and not profile:
            continue
        out.append({"time": tm, "profile": profile})
    return out

def _audit_setpoints_snapshot(d: dict) -> dict:
    if not isinstance(d, dict):
        return {}
    out: Dict[str, Any] = {}
    for key in SETPOINTS_AUDIT_KEYS:
        if key == "schedule_slots":
            out[key] = _audit_normalize_schedule_slots(d.get(key))
            continue
        if key in SETPOINTS_AUDIT_BOOL_KEYS:
            out[key] = int(_cfg_num_int(d.get(key), 0) or 0)
            continue
        if key in SETPOINTS_AUDIT_INT_KEYS:
            val_i = _cfg_num_int(d.get(key), None)
            out[key] = None if val_i is None else int(val_i)
            continue
        if key in SETPOINTS_AUDIT_FLOAT_KEYS:
            val_f = _cfg_num_float(d.get(key), None)
            out[key] = None if val_f is None else float(val_f)
            continue
        if key in SETPOINTS_AUDIT_STRING_KEYS:
            val_s = d.get(key)
            out[key] = None if val_s is None else str(val_s)
            continue
        out[key] = d.get(key)
    return out

def _audit_build_changes(old_snap: dict, new_snap: dict) -> Dict[str, Dict[str, Any]]:
    changes: Dict[str, Dict[str, Any]] = {}
    for key in SETPOINTS_AUDIT_KEYS:
        old_v = (old_snap or {}).get(key)
        new_v = (new_snap or {}).get(key)
        if old_v == new_v:
            continue
        changes[key] = {"old": old_v, "new": new_v}
    return changes

def _audit_normalize_entry(item: dict) -> dict:
    entry = dict(item or {})
    changes = entry.get("changes")
    if not isinstance(changes, dict):
        changes = _audit_build_changes(
            _audit_setpoints_snapshot(entry.get("old") or {}),
            _audit_setpoints_snapshot(entry.get("new") or {}),
        )
    ordered_changes: Dict[str, Dict[str, Any]] = {}
    for key in SETPOINTS_AUDIT_KEYS:
        if key in changes:
            ordered_changes[key] = changes[key]
    entry["changes"] = ordered_changes
    entry["changed_keys"] = list(ordered_changes.keys())
    entry["changed_count"] = len(ordered_changes)
    return entry

_SETPOINTS_AUDIT_STATE_LOCK = threading.Lock()
_SETPOINTS_AUDIT_LAST_SNAPSHOT: Optional[Dict[str, Any]] = None

def _audit_setpoints_track_transition(
    new_payload: Dict[str, Any],
    *,
    old_payload: Optional[Dict[str, Any]] = None,
    event: str = "setpoints_changed",
    path: str = "",
    method: Optional[str] = None,
    client: Optional[str] = None,
    status: Optional[int] = None,
    dt_ms: Optional[int] = None,
    source: Optional[str] = None,
) -> Optional[dict]:
    global _SETPOINTS_AUDIT_LAST_SNAPSHOT
    new_snap = _audit_setpoints_snapshot(new_payload or {})
    if not new_snap:
        return None
    explicit_old = _audit_setpoints_snapshot(old_payload or {}) if old_payload is not None else None
    with _SETPOINTS_AUDIT_STATE_LOCK:
        if explicit_old is None:
            if _SETPOINTS_AUDIT_LAST_SNAPSHOT is None:
                _SETPOINTS_AUDIT_LAST_SNAPSHOT = dict(new_snap)
                return None
            old_snap = dict(_SETPOINTS_AUDIT_LAST_SNAPSHOT)
        else:
            old_snap = dict(explicit_old)
        changes = _audit_build_changes(old_snap, new_snap)
        _SETPOINTS_AUDIT_LAST_SNAPSHOT = dict(new_snap)
    if not changes:
        return None
    rec = {
        "ts": time.time(),
        "event": str(event or "setpoints_changed"),
        "path": str(path or ""),
        "changed_keys": list(changes.keys()),
        "changed_count": len(changes),
        "changes": changes,
        "old": old_snap,
        "new": new_snap,
    }
    if method:
        rec["method"] = str(method)
    if client:
        rec["client"] = str(client)
    if status is not None:
        rec["status"] = int(status)
    if dt_ms is not None:
        rec["dt_ms"] = int(dt_ms)
    if source:
        rec["source"] = str(source)
    _audit_setpoints_write(rec)
    return rec

def _audit_runtime_setpoints_payload_from_status(snap: Optional[Dict[str, Any]]) -> Dict[str, Any]:
    if not isinstance(snap, dict):
        return {}
    payload = _setpoints_payload_now()
    changed = False
    v_f = _cfg_num_float(snap.get("sp_target_c"), None)
    if v_f is not None:
        payload["temp_target_c"] = float(v_f)
        changed = True
    v_f = _cfg_num_float(snap.get("sp_max_c"), None)
    if v_f is not None:
        payload["temp_boiler_max_c"] = float(v_f)
        changed = True
    v_i = _cfg_num_int(snap.get("ab_en"), None)
    if v_i is not None:
        payload["afterburner_enabled"] = int(1 if v_i else 0)
        changed = True
    v_f = _cfg_num_float(snap.get("ab_diff_c"), None)
    if v_f is not None:
        payload["afterburner_tc_delta_c"] = float(v_f)
        changed = True
    v_f = _cfg_num_float(snap.get("ab_hold_diff_c"), None)
    if v_f is not None:
        payload["afterburner_hold_tc_delta_c"] = float(v_f)
        changed = True
    v_i = _cfg_num_int(snap.get("ab_min_s"), None)
    if v_i is not None:
        payload["afterburner_min_off_s"] = int(max(0, int(v_i)))
        changed = True
    v_f = _cfg_num_float(snap.get("ab_on_s"), None)
    if v_f is not None:
        payload["afterburner_feed_on_s"] = float(v_f)
        changed = True
    v_i = _cfg_num_int(snap.get("flame_shift_en"), None)
    if v_i is not None:
        payload["flame_forces_feeder_shift"] = int(1 if v_i else 0)
        changed = True
    prof = _cfg_norm_profile(snap.get("profile_active"), "")
    if prof:
        payload["profile_active"] = prof
        changed = True
    v_i = _cfg_num_int(snap.get("schedule_enabled"), None)
    if v_i is not None:
        payload["schedule_enabled"] = int(1 if v_i else 0)
        changed = True
    return payload if changed else {}

def _audit_target_source_text(item: Dict[str, Any]) -> str:
    path = str((item or {}).get("path") or "").strip()
    event = str((item or {}).get("event") or "").strip().lower()
    if path == "/api/control/profile":
        return "API: profil"
    if path == "/api/control/schedule":
        return "API: harmonogram"
    if path == "/api/setpoints":
        return "API: nastawy"
    if path == "/api/config":
        return "API: config"
    if path.upper() == "STM" or event.endswith("_stm") or str((item or {}).get("source") or "").strip().lower() == "stm_poll":
        return "STM"
    if path:
        return path
    return event or "-"

@app.middleware("http")
async def _sure_setpoints_audit_mw(request, call_next):
    path = getattr(getattr(request, "url", None), "path", "") or ""
    method = (getattr(request, "method", "") or "").upper()

    watch = path in ("/api/setpoints", "/api/config", "/api/control/profile", "/api/control/schedule") and method in ("POST", "PUT", "PATCH")
    old_all = None
    if watch:
        try:
            old_all = _setpoints_payload_now()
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
        new_all = _setpoints_payload_now()
    except Exception:
        new_all = None

    try:
        old_pick = _audit_setpoints_snapshot(old_all or {})
        new_pick = _audit_setpoints_snapshot(new_all or {})
        if old_pick != new_pick:
            _audit_setpoints_track_transition(
                new_pick,
                old_payload=old_pick,
                event="setpoints_changed",
                path=path,
                method=method,
                status=getattr(resp, "status_code", None),
                client=getattr(getattr(request, "client", None), "host", None),
                dt_ms=int((time.time() - t0) * 1000),
                source="api_request",
            )
    except Exception:
        # audit nie może zatrzymać zwrotu poprawnej odpowiedzi do klienta
        return resp

    return resp
# --- __SURE_SETPOINTS_AUDIT__ END ---


@app.middleware("http")
async def _sure_control_audit_mw(request: Request, call_next):
    path = getattr(getattr(request, "url", None), "path", "") or ""
    method = (getattr(request, "method", "") or "").upper()
    if not _should_audit_request(path, method):
        return await call_next(request)

    client_ip = getattr(getattr(request, "client", None), "host", None)
    body_bytes = b""
    body_text = ""
    body_json = None
    before = None
    t0 = time.time()
    try:
        body_bytes = await request.body()
        body_text = body_bytes.decode("utf-8", errors="replace")
        try:
            body_json = json.loads(body_text) if body_text else None
        except Exception:
            body_json = None
    except Exception:
        body_text = ""
        body_json = None

    try:
        before = _status_snapshot_for_audit(_boiler_read_status())
    except Exception as e:
        before = {"audit_error": f"before_status:{e}"}

    def _audit_user() -> str:
        try:
            user = str(getattr(getattr(request, "state", None), "ui_auth_user", "") or "").strip()
            if user:
                return user
        except Exception:
            pass
        try:
            return str(_decode_basic_auth_user(request) or "").strip()
        except Exception:
            return ""

    try:
        response = await call_next(request)
    except Exception as e:
        after = None
        try:
            after = _status_snapshot_for_audit(_boiler_read_status())
        except Exception as e2:
            after = {"audit_error": f"after_status:{e2}"}
        _append_jsonl(CONTROL_AUDIT_PATH, {
            "ts": time.time(),
            "iso_utc": datetime.utcfromtimestamp(time.time()).isoformat(timespec="milliseconds") + "Z",
            "event": "control_request_error",
            "method": method,
            "path": path,
            "query": str(getattr(getattr(request, "url", None), "query", "") or ""),
            "client_ip": client_ip,
            "auth_user": _audit_user(),
            "body_text": body_text,
            "body_json": body_json,
            "duration_ms": int((time.time() - t0) * 1000),
            "before": before,
            "after": after,
            "error": str(e),
        })
        raise

    after = None
    try:
        after = _status_snapshot_for_audit(_boiler_read_status())
    except Exception as e:
        after = {"audit_error": f"after_status:{e}"}

    _append_jsonl(CONTROL_AUDIT_PATH, {
        "ts": time.time(),
        "iso_utc": datetime.utcfromtimestamp(time.time()).isoformat(timespec="milliseconds") + "Z",
        "event": "control_request",
        "method": method,
        "path": path,
        "query": str(getattr(getattr(request, "url", None), "query", "") or ""),
        "client_ip": client_ip,
        "auth_user": _audit_user(),
        "status_code": getattr(response, "status_code", None),
        "body_text": body_text,
        "body_json": body_json,
        "duration_ms": int((time.time() - t0) * 1000),
        "before": before,
        "after": after,
    })
    return response


# ---------- WhatsApp ----------
def _wa_norm_phone(v: str) -> str:
    s = re.sub(r"\D+", "", str(v or ""))
    return s


def _wa_parse_recipients(v: str) -> List[str]:
    raw = str(v or "")
    if not raw.strip():
        return []
    parts = re.split(r"[,;\n]+", raw)
    out: List[str] = []
    seen = set()
    for part in parts:
        n = _wa_norm_phone(part)
        if not n or n in seen:
            continue
        seen.add(n)
        out.append(n)
    return out


def _wa_callmebot_send_text(
    *,
    to: str,
    title: str,
    msg: str,
    level: str,
    apikey: str,
    ts: Optional[float] = None,
) -> Dict[str, Any]:
    to_norm = _wa_norm_phone(to)
    if not to_norm:
        raise HTTPException(status_code=400, detail="Missing recipient phone number (to).")
    apikey = str(apikey or "").strip()
    if not apikey:
        raise HTTPException(status_code=400, detail="Missing CallMeBot apikey.")

    lvl = str(level or "info").strip().lower()
    if lvl not in ("critical", "warning", "info"):
        lvl = "info"
    lvl_txt = "KRYTYCZNY" if lvl == "critical" else ("OSTRZEŻENIE" if lvl == "warning" else "INFO")
    ts_f = float(ts) if ts is not None else time.time()
    ts_txt = datetime.fromtimestamp(ts_f).strftime("%Y-%m-%d %H:%M:%S")
    text = f"[SURE {lvl_txt}] {str(title or 'Alarm')}\n{str(msg or '-')}\n{ts_txt}"

    qs = urllib.parse.urlencode({
        "phone": to_norm,
        "text": text,
        "apikey": apikey
    })
    url = f"{WA_CALLMEBOT_API_BASE}?{qs}"

    try:
        with urllib.request.urlopen(url, timeout=WA_TIMEOUT_S) as resp:
            raw = resp.read().decode("utf-8", errors="replace")
            code = int(getattr(resp, "status", 200) or 200)
    except urllib.error.HTTPError as e:
        try:
            err_raw = e.read().decode("utf-8", errors="replace")
        except Exception:
            err_raw = str(e)
        raise HTTPException(status_code=502, detail=f"CallMeBot HTTP {getattr(e, 'code', 'ERR')}: {err_raw[:350]}")
    except Exception as e:
        raise HTTPException(status_code=502, detail=f"CallMeBot request failed: {type(e).__name__}: {e}")

    if code >= 400:
        raise HTTPException(status_code=502, detail=f"CallMeBot HTTP {code}: {raw[:350]}")

    raw_trim = str(raw or "").strip()
    ok_flag = not raw_trim.upper().startswith("ERROR")
    return {
        "ok": ok_flag,
        "provider": "callmebot",
        "to": to_norm,
        "response": raw[:500]
    }


def _wa_meta_send_text(
    *,
    to: str,
    title: str,
    msg: str,
    level: str,
    token: str,
    phone_number_id: str,
    ts: Optional[float] = None,
) -> Dict[str, Any]:
    to_norm = _wa_norm_phone(to)
    if not to_norm:
        raise HTTPException(status_code=400, detail="Missing recipient phone number (to).")

    token = (token or "").strip()
    phone_number_id = (phone_number_id or "").strip()
    if not token:
        raise HTTPException(status_code=400, detail="Missing WA_META_ACCESS_TOKEN.")
    if not phone_number_id:
        raise HTTPException(status_code=400, detail="Missing WA_META_PHONE_NUMBER_ID.")

    lvl = str(level or "info").strip().lower()
    if lvl not in ("critical", "warning", "info"):
        lvl = "info"
    lvl_txt = "KRYTYCZNY" if lvl == "critical" else ("OSTRZEŻENIE" if lvl == "warning" else "INFO")
    ts_f = float(ts) if ts is not None else time.time()
    ts_txt = datetime.fromtimestamp(ts_f).strftime("%Y-%m-%d %H:%M:%S")
    text = f"[SURE {lvl_txt}] {str(title or 'Alarm')}\n{str(msg or '-')}\n{ts_txt}"

    url = f"https://graph.facebook.com/{WA_META_API_VERSION}/{phone_number_id}/messages"
    payload = {
        "messaging_product": "whatsapp",
        "to": to_norm,
        "type": "text",
        "text": {
            "preview_url": False,
            "body": text
        }
    }

    body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
    req = urllib.request.Request(url=url, data=body, method="POST")
    req.add_header("Authorization", f"Bearer {token}")
    req.add_header("Content-Type", "application/json")

    try:
        with urllib.request.urlopen(req, timeout=WA_TIMEOUT_S) as resp:
            raw = resp.read().decode("utf-8", errors="replace")
            code = int(getattr(resp, "status", 200) or 200)
    except urllib.error.HTTPError as e:
        try:
            err_raw = e.read().decode("utf-8", errors="replace")
        except Exception:
            err_raw = str(e)
        raise HTTPException(status_code=502, detail=f"Meta WhatsApp HTTP {getattr(e, 'code', 'ERR')}: {err_raw[:350]}")
    except Exception as e:
        raise HTTPException(status_code=502, detail=f"Meta WhatsApp request failed: {type(e).__name__}: {e}")

    if code >= 400:
        raise HTTPException(status_code=502, detail=f"Meta WhatsApp HTTP {code}: {raw[:350]}")

    try:
        parsed = json.loads(raw) if raw else {}
    except Exception:
        parsed = {"raw": raw}

    return {
        "ok": True,
        "provider": "meta_whatsapp_cloud",
        "to": to_norm,
        "response": parsed
    }


# ---------- STM comms ----------
def _read_stm_cmd(cmd: bytes, timeout_s: float = 0.6) -> str:
    """Send a single command to STM over TCP and return the raw text reply."""
    lock = globals().get('stm_netcmd_lock') or globals().get('_SURE_STM_NETCMD_LOCK')
    if lock is None:
        import threading
        lock = threading.Lock()
        globals()['stm_netcmd_lock'] = lock

    expect_full_status = bytes(cmd).strip().upper() == b"GET"

    def _status_complete(txt: str) -> bool:
        raw = str(txt or "")
        return (
            ("TEMP=" in raw)
            and ("MODE=" in raw)
            and (re.search(r"(?m)^R16\s*=", raw) is not None)
            and (re.search(r"(?m)^DI16\s*=", raw) is not None)
        )

    with lock:
        with socket.create_connection((STM_HOST, STM_PORT), timeout=timeout_s) as s:
            step_timeout = 0.30 if expect_full_status else timeout_s
            s.settimeout(step_timeout)
            s.sendall(cmd)
            try:
                s.shutdown(socket.SHUT_WR)
            except Exception:
                pass
            chunks: list[bytes] = []
            deadline = time.time() + max(float(timeout_s), 2.2 if expect_full_status else float(timeout_s))
            got_any = False
            while time.time() < deadline:
                try:
                    data = s.recv(4096)
                    if not data:
                        break
                    chunks.append(data)
                    got_any = True
                except socket.timeout:
                    if not got_any:
                        continue
                    if not expect_full_status:
                        break
                    probe = b"".join(chunks).decode("utf-8", errors="replace")
                    if _status_complete(probe):
                        break
                    continue
        return b"".join(chunks).decode("utf-8", errors="replace").strip()


def _read_stm_status(timeout_s: float = 0.6) -> str:
    """Read full raw STM status. No GETS fallback: partial status must be treated as an error."""
    raw = _read_stm_cmd(b"GET\r\n", timeout_s=max(timeout_s, 2.2))
    txt = str(raw or "")
    if (
        ("TEMP=" not in txt)
        or ("MODE=" not in txt)
        or (re.search(r"(?m)^R16\s*=", txt) is None)
        or (re.search(r"(?m)^DI16\s*=", txt) is None)
    ):
        raise RuntimeError("incomplete stm status")
    return raw

def _sanitize_cwu_temp(v: Optional[float]) -> Optional[float]:
    """Reject impossible DS18 values but keep valid readings untouched."""
    if v is None:
        return None
    try:
        x = float(v)
    except Exception:
        return None
    if not math.isfinite(x):
        return None
    if x < -55.0 or x > 125.0:
        return None
    return x

def _sanitize_received_raw_for_ui(raw: str) -> str:
    """Pass-through: keep raw STM channels unchanged for diagnostics/UI."""
    try:
        txt = str(raw or "")
    except Exception:
        txt = ""
    return txt


def _v1_status_raw_complete(raw: str) -> bool:
    txt = _sanitize_received_raw_for_ui(raw)
    return (
        ("TEMP=" in txt)
        and ("MODE=" in txt)
        and (re.search(r"(?m)^R16\s*=", txt) is not None)
        and (re.search(r"(?m)^DI16\s*=", txt) is not None)
    )

def _parse_status(raw):
    try:
        raw = (raw or "").strip()
    except Exception:
        raw = ""
    raw = _sanitize_received_raw_for_ui(raw)

    if (
        ("TEMP=" not in raw)
        or ("MODE=" not in raw)
        or (re.search(r"(?m)^R16\s*=", raw) is None)
        or (re.search(r"(?m)^DI16\s*=", raw) is None)
    ):
        return None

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
    alarml = None
    start_ok = None
    start_block_reason = None
    fan = None
    sp_target = None
    sp_max = None
    up_ms = None
    ts_ms = None
    rstf = None
    rstn = None
    st_last_ms = None
    st_last_from = None
    st_last_to = None
    st_last_reason = None
    st_last_reason_v = None
    d = {}

    spaliny = None
    tunel_przod = None
    tunel_srodek = None
    tunel_tyl = None
    cwu = None
    zcwu = None
    podajnik_t = None
    podajnik_h = None
    podajnik_rc = None
    zew_t = None
    zew_h = None
    zew_rc = None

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
            elif k == "ALARML":
                alarml = int(v)
            elif k == "START_OK":
                start_ok = int(v)
            elif k == "START_BLOCK_REASON":
                start_block_reason = v
            elif k == "FAN":
                fan = int(v)
            elif k == "SP_TARGET":
                sp_target = float(v.replace(",", "."))
            elif k == "SP_MAX":
                sp_max = float(v.replace(",", "."))
            elif k == "UP_MS":
                up_ms = int(v)
            elif k == "TS_MS":
                ts_ms = int(v)
            elif k == "RSTF":
                rstf = v
            elif k == "RSTN":
                rstn = v
            elif k == "ST_LAST_MS":
                st_last_ms = int(v)
            elif k == "ST_LAST_FROM":
                st_last_from = int(v)
            elif k == "ST_LAST_TO":
                st_last_to = int(v)
            elif k == "ST_LAST_REASON":
                st_last_reason = v
            elif k == "ST_LAST_REASONV":
                st_last_reason_v = int(v)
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
            elif k == "CWU":
                cwu = float(v.replace(",", "."))
            elif k == "ZCWU":
                zcwu = float(v.replace(",", "."))
            elif k == "PODAJNIK_T":
                podajnik_t = float(v.replace(",", "."))
            elif k == "PODAJNIK_H":
                podajnik_h = float(v.replace(",", "."))
            elif k == "PODAJNIK_RC":
                podajnik_rc = int(v)
            elif k == "ZEW_T":
                zew_t = float(v.replace(",", "."))
            elif k == "ZEW_H":
                zew_h = float(v.replace(",", "."))
            elif k == "ZEW_RC":
                zew_rc = int(v)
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
    # D1..D3 ustawiamy na tunel (tył/środek/przód), żeby UI miał stabilne dane.
    # D4 traktujemy jako CO_DOM (drugi czujnik DS18B20).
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
        "up_ms": int(up_ms) if up_ms is not None else None,
        "ts_ms": int(ts_ms) if ts_ms is not None else None,
        "rstf": rstf,
        "rstn": rstn,
        "st_last_ms": int(st_last_ms) if st_last_ms is not None else None,
        "st_last_from": int(st_last_from) if st_last_from is not None else None,
        "st_last_to": int(st_last_to) if st_last_to is not None else None,
        "st_last_reason": st_last_reason,
        "st_last_reason_v": int(st_last_reason_v) if st_last_reason_v is not None else None,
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
    if alarml is not None:
        out["alarm_latched"] = int(alarml)
    if start_ok is not None:
        out["start_ok"] = int(start_ok)
    if start_block_reason is not None:
        out["start_block_reason"] = start_block_reason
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
                if s in ("IGN_PURGE", "IGNITION", "RETRY_PURGE", "STARTUP", "IGNITE"):
                    return 1
                if s in ("WARMUP", "HEAT", "HEATING"):
                    return 2
                if s in ("HOLD", "MAINTAIN", "KEEP"):
                    return 3
                if "ALARM" in s or "ERROR" in s:
                    return 5
                if "BURN" in s or "STOP" in s or "SHUTDOWN" in s:
                    return 4
            if statev is not None:
                # fallback: wg znanych wartości z STM (OFF=0, IGN_PURGE=1, IGNITION=2, ...)
                if statev == 0:
                    return 0
                if statev in (1, 2, 3):
                    return 1
                if statev == 4:
                    return 2
                if statev == 5:
                    return 3
                if statev == 6:
                    return 4
                if statev >= 7:
                    return 5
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
    _cwu_named = _sanitize_cwu_temp(cwu)
    _cwu_d6 = _sanitize_cwu_temp(d.get(6)) if 6 in d else None
    _zcwu_named = _sanitize_cwu_temp(zcwu)
    _zcwu_d5 = _sanitize_cwu_temp(d.get(5)) if 5 in d else None
    if _cwu_named is not None:
        out["cwu_c"] = _cwu_named
    elif _cwu_d6 is not None:
        out["cwu_c"] = _cwu_d6
    if _zcwu_named is not None:
        out["zcwu_c"] = _zcwu_named
    elif _zcwu_d5 is not None:
        out["zcwu_c"] = _zcwu_d5

    if 8 in d:
        out["co_dom_c"] = d[8]
    else:
        out["co_dom_c"] = None
    if 4 in d:
        out["z_warsztat_c"] = d[4]
    else:
        out["z_warsztat_c"] = None
    out["p_cwu_c"] = None
    out["p_cyrkulacja_c"] = None
    if 7 in d:  out["p_dom_c"] = d[7]
    out["p_warsztat_c"] = None
    if 9 in d:  out["p_psiarnia_c"] = d[9]
    if 10 in d: out["bufor_c"] = d[10]
    out["p_bufor_c"] = None
    out["PODAJNIK_T"] = podajnik_t if podajnik_t is not None else d.get(11)
    out["PODAJNIK_H"] = podajnik_h
    out["PODAJNIK_RC"] = int(podajnik_rc) if podajnik_rc is not None else None
    out["podajnik_t"] = out["PODAJNIK_T"]
    out["podajnik_h"] = out["PODAJNIK_H"]
    out["podajnik_rc"] = out["PODAJNIK_RC"]
    out["ZEW_T"] = zew_t
    out["ZEW_H"] = zew_h
    out["ZEW_RC"] = int(zew_rc) if zew_rc is not None else None
    out["zew_t"] = out["ZEW_T"]
    out["zew_h"] = out["ZEW_H"]
    out["zew_rc"] = out["ZEW_RC"]

    out["received_raw"] = raw[:2000]
    _apply_environment_sensor_aliases(out)
    _apply_live_th_visibility(out)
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
        alarm_latched=0,
        start_ok=1,
        start_block_reason="none",
        fan=0,
        sp_target_c=float(SETPOINTS.temp_target_c),
        sp_max_c=float(SETPOINTS.temp_boiler_max_c),
        sp_cwu=float(getattr(SETPOINTS, "temp_cwu_target_c")) if hasattr(SETPOINTS, "temp_cwu_target_c") else None,
        ab_en=int(bool(getattr(SETPOINTS, "afterburner_enabled", False))),
        ab_diff_c=float(getattr(SETPOINTS, "afterburner_tc_delta_c", 10.0)),
        ab_hold_diff_c=float(getattr(SETPOINTS, "afterburner_hold_tc_delta_c", 0.0)),
        ab_min_s=int(getattr(SETPOINTS, "afterburner_min_off_s", 20)),
        ab_on_s=float(getattr(SETPOINTS, "afterburner_feed_on_s", 5.0)),
        flame_shift_en=int(bool(getattr(SETPOINTS, "flame_forces_feeder_shift", False))),
        ab_act=0,
        received_raw=None,
        ts=time.time(),
        **extras,
    )

def _set_last_status(s: Status):
    global _last_status
    with _last_status_lock:
        _last_status = s.model_dump()
    _podajnik_event_maybe_append(s)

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
        "fan": (int(s.fan) if s.fan is not None else None),
        "vfd_freq_hz": (float(s.vfd_freq_hz) if s.vfd_freq_hz is not None else None),
    }
    # dopnij wszystkie dodatkowe temperatury do punktu historii (mogą być None)
    for k in ALL_TEMP_KEYS:
        if k == "temp_c":
            continue
        v = getattr(s, k, None)
        point[k] = float(v) if (v is not None) else None
    for k in ALL_HUMIDITY_KEYS:
        v = getattr(s, k, None)
        point[k] = float(v) if (v is not None) else None
    for k in ("flame_sensor_valid", "flame_sensor", "flame_sensor_raw", "flame_sensor_ao", "flame_sensor_uptime_s", "flame_sensor_rc"):
        v = getattr(s, k, None)
        point[k] = int(v) if (v is not None) else None

    with _history_lock:
        _history.append(point)
    # zapis na SSD (1 dzień = 1 plik)
    history_maybe_append(point)

_live_history_lock = threading.Lock()
_live_history_last_ts = 0.0
_live_history_min_interval_s = max(
    1.5, float(os.environ.get("SURE_LIVE_HISTORY_MIN_INTERVAL_S", "2.0"))
)

def _append_history_mapping(status: Mapping[str, Any]):
    global _live_history_last_ts
    if not isinstance(status, Mapping):
        return
    if not bool(status.get("ok", False)):
        return
    if str(status.get("source") or "") != "stm":
        return
    raw_status = str(status.get("received_raw") or "")
    if raw_status.strip() and (not _v1_status_raw_complete(raw_status)):
        return

    ts_raw = status.get("ts")
    try:
        ts = float(ts_raw) if ts_raw is not None else time.time()
    except Exception:
        ts = time.time()

    with _live_history_lock:
        if _live_history_min_interval_s > 0 and (ts - _live_history_last_ts) < _live_history_min_interval_s:
            return
        _live_history_last_ts = ts

    point = {
        "ts": ts,
        "temp_c": None,
        "ok": True,
        "source": "stm",
        "r1": int(status.get("r1") or 0),
        "r2": int(status.get("r2") or 0),
        "sp_target_c": status.get("sp_target_c"),
        "sp_max_c": status.get("sp_max_c"),
        "fan": status.get("fan"),
        "vfd_freq_hz": status.get("vfd_freq_hz"),
    }
    for k in ALL_TEMP_KEYS:
        v = status.get(k)
        if v is None:
            point[k] = None
        else:
            try:
                point[k] = float(v)
            except Exception:
                point[k] = None
    for k in ALL_HUMIDITY_KEYS:
        v = status.get(k)
        if v is None:
            point[k] = None
        else:
            try:
                point[k] = float(v)
            except Exception:
                point[k] = None
    for k in ("flame_sensor_valid", "flame_sensor", "flame_sensor_raw", "flame_sensor_ao", "flame_sensor_uptime_s", "flame_sensor_rc"):
        v = status.get(k)
        if v is None:
            point[k] = None
        else:
            try:
                point[k] = int(v)
            except Exception:
                point[k] = None

    with _history_lock:
        _history.append(point)
    history_maybe_append(point)

PODAJNIK_RELAY_CH = int(os.environ.get("SURE_PODAJNIK_RL_CH", "1"))
PODAJNIK_BOOTSTRAP_ON = int(os.environ.get("SURE_PODAJNIK_BOOTSTRAP_ON", "1")) != 0
PODAJNIK_STM_EVENTS_ENABLE = int(os.environ.get("SURE_PODAJNIK_STM_EVENTS_ENABLE", "1")) != 0
PODAJNIK_GETEV_FETCH_LIMIT = max(32, int(os.environ.get("SURE_PODAJNIK_GETEV_FETCH_LIMIT", "256")))
_PODAJNIK_EVENT_LOCK = threading.Lock()
_PODAJNIK_EVENT_STATE = {"initialized": False, "actual": None, "seq": 0}
_PODAJNIK_STM_SEEN_LOCK = threading.Lock()
_PODAJNIK_STM_SEEN_IDS: Deque[str] = deque(maxlen=256)
_PODAJNIK_STM_SEEN_SET = set()
_STM_EVENT_SEEN_LOCK = threading.Lock()
_STM_EVENT_SEEN_IDS: Deque[str] = deque(maxlen=1024)
_STM_EVENT_SEEN_SET = set()
_STM_RESET_SEEN_LOCK = threading.Lock()
_STM_RESET_SEEN_IDS: Deque[str] = deque(maxlen=128)
_STM_RESET_SEEN_SET = set()
_PODAJNIK_STATE_NAMES = {
    0: "OFF",
    1: "IGN_PURGE",
    2: "IGNITION",
    3: "RETRY_PURGE",
    4: "WARMUP",
    5: "HOLD",
    6: "BURNOUT",
    7: "ALARM",
}


def _podajnik_raw_kv(raw: str) -> Dict[str, str]:
    out: Dict[str, str] = {}
    if not raw:
        return out
    for ln in str(raw).splitlines():
        if "=" not in ln:
            continue
        k, v = ln.split("=", 1)
        kk = str(k).strip()
        if not kk:
            continue
        out[kk] = str(v).strip()
    return out


def _podajnik_state_name_from_v(v: Any, fallback: str = "") -> str:
    vv = _cfg_num_int(v, None)
    if vv is None:
        return str(fallback or "")
    return str(_PODAJNIK_STATE_NAMES.get(int(vv), fallback or f"STATE_{int(vv)}"))


def _podajnik_seen(ev_id: str) -> bool:
    if not ev_id:
        return True
    with _PODAJNIK_STM_SEEN_LOCK:
        if ev_id in _PODAJNIK_STM_SEEN_SET:
            return True
        if len(_PODAJNIK_STM_SEEN_IDS) == _PODAJNIK_STM_SEEN_IDS.maxlen:
            old = _PODAJNIK_STM_SEEN_IDS.popleft()
            _PODAJNIK_STM_SEEN_SET.discard(old)
        _PODAJNIK_STM_SEEN_IDS.append(ev_id)
        _PODAJNIK_STM_SEEN_SET.add(ev_id)
    return False


def _stm_reset_seen(ev_id: str) -> bool:
    if not ev_id:
        return True
    with _STM_RESET_SEEN_LOCK:
        if ev_id in _STM_RESET_SEEN_SET:
            return True
        if len(_STM_RESET_SEEN_IDS) == _STM_RESET_SEEN_IDS.maxlen:
            old = _STM_RESET_SEEN_IDS.popleft()
            _STM_RESET_SEEN_SET.discard(old)
        _STM_RESET_SEEN_IDS.append(ev_id)
        _STM_RESET_SEEN_SET.add(ev_id)
    return False


def _stm_event_seen(ev_id: str) -> bool:
    if not ev_id:
        return True
    with _STM_EVENT_SEEN_LOCK:
        if ev_id in _STM_EVENT_SEEN_SET:
            return True
        if len(_STM_EVENT_SEEN_IDS) == _STM_EVENT_SEEN_IDS.maxlen:
            old = _STM_EVENT_SEEN_IDS.popleft()
            _STM_EVENT_SEEN_SET.discard(old)
        _STM_EVENT_SEEN_IDS.append(ev_id)
        _STM_EVENT_SEEN_SET.add(ev_id)
    return False


def _decode_reset_flags(flags: Any) -> str:
    try:
        v = int(flags)
    except Exception:
        return "NONE"
    names: List[str] = []
    mapping = [
        (0, "BOR"),
        (1, "PIN"),
        (2, "POR"),
        (3, "SFT"),
        (4, "IWDG1"),
        (5, "WWDG1"),
        (6, "LPWR1"),
        (7, "LPWR2"),
        (8, "IWDG2"),
        (9, "WWDG2"),
    ]
    for bit, name in mapping:
        if v & (1 << bit):
            names.append(name)
    return ",".join(names) if names else "NONE"


def _stm_mode_name(v: Any) -> Optional[str]:
    vv = _cfg_num_int(v, None)
    if vv is None:
        return None
    return _BOILER_MODE_NAMES.get(int(vv), f"MODE_{int(vv)}")


def _stm_state_name(v: Any) -> Optional[str]:
    vv = _cfg_num_int(v, None)
    if vv is None:
        return None
    return _BOILER_STATE_NAMES.get(int(vv), f"STATE_{int(vv)}")


def _stm_alarm_name(v: Any) -> Optional[str]:
    vv = _cfg_num_int(v, None)
    if vv is None:
        return None
    return _BOILER_ALARM_NAMES.get(int(vv), f"ALARM_{int(vv)}")


def _stm_reason_name(v: Any) -> Optional[str]:
    vv = _cfg_num_int(v, None)
    if vv is None:
        return None
    return _BOILER_TRANSITION_REASON_NAMES.get(int(vv), f"reason_{int(vv)}")


def _podajnik_parse_stm_events(raw: str) -> List[Dict[str, Any]]:
    out: List[Dict[str, Any]] = []
    for ln in str(raw or "").splitlines():
        line = str(ln or "").strip()
        if not line.startswith("EV") or "=" not in line:
            continue
        key, val = line.split("=", 1)
        if not re.fullmatch(r"EV\d+", key.strip()):
            continue
        parts = [p.strip() for p in str(val).split(",")]
        if len(parts) < 4:
            continue
        ts_ms = _cfg_num_int(parts[0], None)
        name = str(parts[1] or "").strip().lower()
        v1 = _cfg_num_int(parts[2], None)
        v2 = _cfg_num_int(parts[3], None)
        if ts_ms is None or not name:
            continue
        out.append({
            "ts_ms": int(ts_ms),
            "name": name,
            "v1": v1,
            "v2": v2,
        })
    return out


def _podajnik_actual_from_status(s: Status) -> Optional[int]:
    raw = str(getattr(s, "received_raw", "") or "")
    actual = _relay_state_from_text(raw, PODAJNIK_RELAY_CH)
    if actual in (0, 1):
        return int(actual)
    try:
        return 1 if int(getattr(s, "r1", None)) else 0
    except Exception:
        return None


def _podajnik_cfg_rev_from_status(s: Status) -> Optional[int]:
    raw = str(getattr(s, "received_raw", "") or "")
    if not raw:
        return None
    m = re.search(r"(?m)^CFG_REV\\s*=\\s*([0-9]+)\\s*$", raw)
    if not m:
        return None
    try:
        return int(m.group(1))
    except Exception:
        return None


def _podajnik_build_event(s: Status, event_name: str, actual: int, seq: int, bootstrap: bool = False) -> dict:
    ts = _cfg_num_float(getattr(s, "ts", None), None)
    if ts is None:
        ts = time.time()
    return {
        "seq": int(seq),
        "ts": float(ts),
        "iso_utc": datetime.utcfromtimestamp(float(ts)).isoformat(timespec="milliseconds") + "Z",
        "event": str(event_name or "").strip().lower(),
        "edge": "on" if int(actual) else "off",
        "actual": int(1 if actual else 0),
        "relay_ch": int(PODAJNIK_RELAY_CH),
        "bootstrap": int(1 if bootstrap else 0),
        "source": str(getattr(s, "source", "") or "stm"),
        "mode": str(getattr(s, "mode", "") or ""),
        "state": str(getattr(s, "state", "") or ""),
        "alarm": str(getattr(s, "alarm", "") or ""),
        "temp_c": _cfg_num_float(getattr(s, "temp_c", None), None),
        "sp_target_c": _cfg_num_float(getattr(s, "sp_target_c", None), None),
        "sp_max_c": _cfg_num_float(getattr(s, "sp_max_c", None), None),
        "fan": _cfg_num_int(getattr(s, "fan", None), None),
        "cfg_rev": _podajnik_cfg_rev_from_status(s),
        "setpoints": _audit_setpoints_snapshot(_setpoints_payload_now()),
    }


def _podajnik_event_maybe_append(s: Status) -> None:
    if PODAJNIK_STM_EVENTS_ENABLE:
        return
    if not isinstance(s, Status):
        return
    try:
        if not bool(getattr(s, "ok", False)):
            return
    except Exception:
        return

    actual = _podajnik_actual_from_status(s)
    if actual not in (0, 1):
        return

    emit_event: Optional[str] = None
    emit_bootstrap = False
    emit_seq = 0

    with _PODAJNIK_EVENT_LOCK:
        initialized = bool(_PODAJNIK_EVENT_STATE.get("initialized"))
        last_actual = _PODAJNIK_EVENT_STATE.get("actual")

        if not initialized:
            _PODAJNIK_EVENT_STATE["initialized"] = True
            _PODAJNIK_EVENT_STATE["actual"] = int(actual)
            if int(actual) == 1 and PODAJNIK_BOOTSTRAP_ON:
                _PODAJNIK_EVENT_STATE["seq"] = int(_PODAJNIK_EVENT_STATE.get("seq", 0)) + 1
                emit_seq = int(_PODAJNIK_EVENT_STATE["seq"])
                emit_event = "podajnik_on"
                emit_bootstrap = True
        elif int(actual) != int(last_actual):
            _PODAJNIK_EVENT_STATE["actual"] = int(actual)
            _PODAJNIK_EVENT_STATE["seq"] = int(_PODAJNIK_EVENT_STATE.get("seq", 0)) + 1
            emit_seq = int(_PODAJNIK_EVENT_STATE["seq"])
            emit_event = "podajnik_on" if int(actual) == 1 else "podajnik_off"

    if not emit_event:
        return

    try:
        _append_jsonl(PODAJNIK_EVENTS_PATH, _podajnik_build_event(s, emit_event, int(actual), emit_seq, bootstrap=emit_bootstrap))
    except Exception:
        pass


def _stm_append_reset_events(raw_events: str, snap: Optional[Dict[str, Any]], sample_ts: float) -> None:
    snap_d = snap if isinstance(snap, dict) else {}
    status_raw = str(snap_d.get("received_raw", "") or "")
    raw_kv = _podajnik_raw_kv(status_raw)
    status_ts_ms = _cfg_num_int(raw_kv.get("TS_MS"), None)
    status_seq = _cfg_num_int(raw_kv.get("SEQ"), None)

    for ev in _podajnik_parse_stm_events(raw_events):
        name = str(ev.get("name") or "").strip().lower()
        if name != "reset_cause":
            continue
        ev_ts_ms = _cfg_num_int(ev.get("ts_ms"), None)
        flags = _cfg_num_int(ev.get("v1"), 0) or 0
        boot_count = _cfg_num_int(ev.get("v2"), None)
        if ev_ts_ms is None:
            continue
        ev_id = f"{ev_ts_ms}:{flags}:{boot_count}"
        if _stm_reset_seen(ev_id):
            continue
        if status_ts_ms is not None and ev_ts_ms <= status_ts_ms:
            ts = float(sample_ts) - ((float(status_ts_ms) - float(ev_ts_ms)) / 1000.0)
        else:
            ts = float(sample_ts)
        payload = {
            "ts": float(ts),
            "iso_utc": datetime.utcfromtimestamp(float(ts)).isoformat(timespec="milliseconds") + "Z",
            "event": "reset_cause",
            "source": "stm_event",
            "stm_ts_ms": int(ev_ts_ms),
            "raw_seq": status_seq,
            "raw_ts_ms": status_ts_ms,
            "reset_flags": int(flags),
            "reset_names": _decode_reset_flags(flags),
            "boot_count": boot_count,
            "mode": str(snap_d.get("mode") or ""),
            "state": str(snap_d.get("state") or ""),
            "alarm": str(snap_d.get("alarm") or ""),
        }
        try:
            _append_jsonl(STM_RESET_EVENTS_PATH, payload)
        except Exception:
            pass


_STATUS_TRANSITION_KEYS = (
    "mode",
    "mode_v",
    "state",
    "state_v",
    "alarm",
    "alarm_v",
    "alarm_latched",
    "start_ok",
    "start_block_reason",
    "st_last_ms",
    "st_last_from",
    "st_last_to",
    "st_last_reason",
    "st_last_reason_v",
    "rstf",
    "rstn",
)


def _status_transition_changed_keys(prev: Optional[Dict[str, Any]], curr: Optional[Dict[str, Any]]) -> List[str]:
    before = prev if isinstance(prev, dict) else {}
    after = curr if isinstance(curr, dict) else {}
    keys = set(_STATUS_TRANSITION_KEYS)
    keys.update(k for k in before.keys() if str(k).startswith("pump_actual_"))
    keys.update(k for k in after.keys() if str(k).startswith("pump_actual_"))
    keys.update(k for k in before.keys() if re.fullmatch(r"r(?:[1-9]|1[0-6])", str(k)))
    keys.update(k for k in after.keys() if re.fullmatch(r"r(?:[1-9]|1[0-6])", str(k)))
    changed: List[str] = []
    for key in sorted(keys):
        if before.get(key) != after.get(key):
            changed.append(str(key))
    return changed


def _append_status_transition(prev: Optional[Dict[str, Any]], curr: Optional[Dict[str, Any]], sample_ts: float, origin: str) -> None:
    changed = _status_transition_changed_keys(prev, curr)
    if not changed:
        return
    _append_jsonl(STATUS_TRANSITIONS_PATH, {
        "ts": float(sample_ts),
        "iso_utc": datetime.utcfromtimestamp(float(sample_ts)).isoformat(timespec="milliseconds") + "Z",
        "event": "status_transition",
        "origin": str(origin or "poller"),
        "changed_keys": changed,
        "before": _status_snapshot_for_audit(prev),
        "after": _status_snapshot_for_audit(curr),
    })


def _append_reboot_transition(prev: Optional[Dict[str, Any]], curr: Optional[Dict[str, Any]], sample_ts: float, origin: str) -> None:
    _append_jsonl(STATUS_TRANSITIONS_PATH, {
        "ts": float(sample_ts),
        "iso_utc": datetime.utcfromtimestamp(float(sample_ts)).isoformat(timespec="milliseconds") + "Z",
        "event": "reboot_detected",
        "origin": str(origin or "poller"),
        "before": _status_snapshot_for_audit(prev),
        "after": _status_snapshot_for_audit(curr),
    })


def _stm_append_all_events(raw_events: str, snap: Optional[Dict[str, Any]], sample_ts: float) -> None:
    snap_d = snap if isinstance(snap, dict) else {}
    status_raw = str(snap_d.get("received_raw", "") or "")
    raw_kv = _podajnik_raw_kv(status_raw)
    status_ts_ms = _cfg_num_int(raw_kv.get("TS_MS"), None)
    status_seq = _cfg_num_int(raw_kv.get("SEQ"), None)
    for ev in _podajnik_parse_stm_events(raw_events):
        ev_ts_ms = _cfg_num_int(ev.get("ts_ms"), None)
        name = str(ev.get("name") or "").strip().lower()
        v1 = _cfg_num_int(ev.get("v1"), None)
        v2 = _cfg_num_int(ev.get("v2"), None)
        if ev_ts_ms is None or not name:
            continue
        ev_id = f"{ev_ts_ms}:{name}:{v1}:{v2}"
        if _stm_event_seen(ev_id):
            continue
        if status_ts_ms is not None and ev_ts_ms <= status_ts_ms:
            ts = float(sample_ts) - ((float(status_ts_ms) - float(ev_ts_ms)) / 1000.0)
        else:
            ts = float(sample_ts)
        payload = {
            "ts": float(ts),
            "iso_utc": datetime.utcfromtimestamp(float(ts)).isoformat(timespec="milliseconds") + "Z",
            "event": name,
            "source": "stm_event",
            "stm_ts_ms": int(ev_ts_ms),
            "raw_seq": status_seq,
            "raw_ts_ms": status_ts_ms,
            "v1": v1,
            "v2": v2,
            "mode": str(snap_d.get("mode") or ""),
            "state": str(snap_d.get("state") or ""),
            "alarm": str(snap_d.get("alarm") or ""),
            "temp_c": _cfg_num_float(snap_d.get("temp_c"), None),
            "start_block_reason": snap_d.get("start_block_reason"),
            "st_last_reason": snap_d.get("st_last_reason"),
        }
        if name == "mode_change":
            payload["from_mode_v"] = v1
            payload["from_mode"] = _stm_mode_name(v1)
            payload["to_mode_v"] = v2
            payload["to_mode"] = _stm_mode_name(v2)
        elif name == "state_transition":
            payload["from_state_v"] = v1
            payload["from_state"] = _stm_state_name(v1)
            payload["to_state_v"] = v2
            payload["to_state"] = _stm_state_name(v2)
        elif name == "state_reason":
            payload["state_v"] = v1
            payload["state_name"] = _stm_state_name(v1)
            payload["reason_v"] = v2
            payload["reason_name"] = _stm_reason_name(v2)
        elif name in ("alarm_set", "alarm_reset"):
            payload["alarm_v1"] = v1
            payload["alarm_name"] = _stm_alarm_name(v1)
            payload["reason_v"] = v2
            payload["reason_name"] = _stm_reason_name(v2)
        elif name == "relay_change":
            payload["relay"] = v1
            payload["actual"] = v2
        elif name in ("feeder_on", "feeder_off"):
            payload["state_v"] = v1
            payload["state_name"] = _stm_state_name(v1)
            payload["temp10"] = v2
        _append_jsonl(STM_EVENTS_PATH, payload)


def _podajnik_append_from_stm_events(raw_events: str, snap: Optional[Dict[str, Any]], sample_ts: float) -> None:
    if not PODAJNIK_STM_EVENTS_ENABLE:
        return
    snap_d = snap if isinstance(snap, dict) else {}
    status_raw = str(snap_d.get("received_raw", "") or "")
    raw_kv = _podajnik_raw_kv(status_raw)
    status_ts_ms = _cfg_num_int(raw_kv.get("TS_MS"), None)
    status_seq = _cfg_num_int(raw_kv.get("SEQ"), None)
    cfg_rev = _cfg_num_int(snap_d.get("cfg_rev"), _cfg_num_int(raw_kv.get("CFG_REV"), None))
    proto = _cfg_num_int(snap_d.get("proto"), None)
    cycle = {
        "feed_on_work_s": _cfg_num_float(raw_kv.get("FEED_ON_WORK_S"), None),
        "feed_off_work_s": _cfg_num_float(raw_kv.get("FEED_OFF_WORK_S"), None),
        "feed_on_hold_s": _cfg_num_float(raw_kv.get("FEED_ON_HOLD_S"), None),
        "feed_off_hold_s": _cfg_num_float(raw_kv.get("FEED_OFF_HOLD_S"), None),
    }
    setpoints = _audit_setpoints_snapshot(_setpoints_payload_now())

    for ev in _podajnik_parse_stm_events(raw_events):
        name = str(ev.get("name") or "").strip().lower()
        if name not in ("feeder_on", "feeder_off"):
            continue
        ev_id = f"{ev.get('ts_ms')}:{name}:{ev.get('v1')}:{ev.get('v2')}"
        if _podajnik_seen(ev_id):
            continue

        ev_ts_ms = _cfg_num_int(ev.get("ts_ms"), None)
        if ev_ts_ms is None:
            continue
        if status_ts_ms is not None and ev_ts_ms <= status_ts_ms:
            ts = float(sample_ts) - ((float(status_ts_ms) - float(ev_ts_ms)) / 1000.0)
        else:
            ts = float(sample_ts)

        temp10 = _cfg_num_int(ev.get("v2"), None)
        temp_c = None if temp10 is None or temp10 <= -30000 else (float(temp10) / 10.0)
        state_v = _cfg_num_int(ev.get("v1"), None)
        state_name = _podajnik_state_name_from_v(state_v, str(snap_d.get("state") or ""))
        actual = 1 if name == "feeder_on" else 0

        payload = {
            "seq": int(len(_PODAJNIK_STM_SEEN_IDS)),
            "ts": float(ts),
            "iso_utc": datetime.utcfromtimestamp(float(ts)).isoformat(timespec="milliseconds") + "Z",
            "event": "podajnik_on" if actual == 1 else "podajnik_off",
            "edge": "on" if actual == 1 else "off",
            "actual": int(actual),
            "relay_ch": int(PODAJNIK_RELAY_CH),
            "bootstrap": 0,
            "source": "stm_event",
            "mode": str(snap_d.get("mode") or ""),
            "state": state_name,
            "state_v": state_v,
            "alarm": str(snap_d.get("alarm") or ""),
            "temp_c": temp_c if temp_c is not None else _cfg_num_float(snap_d.get("temp_c"), None),
            "sp_target_c": _cfg_num_float(snap_d.get("sp_target_c"), None),
            "sp_max_c": _cfg_num_float(snap_d.get("sp_max_c"), None),
            "fan": _cfg_num_int(snap_d.get("fan"), None),
            "cfg_rev": cfg_rev,
            "proto": proto,
            "raw_seq": status_seq,
            "raw_ts_ms": status_ts_ms,
            "stm_ts_ms": ev_ts_ms,
            "cycle_runtime": cycle,
            "setpoints": setpoints,
        }
        try:
            _append_jsonl(PODAJNIK_EVENTS_PATH, payload)
        except Exception:
            pass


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
            raw = await asyncio.to_thread(_read_stm_status, 2.2)
            parsed = _parse_status(raw)
            if parsed is None:
                # format niepasujący -> oznacz jako niepoprawne, ale daj temp z mock
                m = _mock_status(ok=False)
                m.source = "stm_error"
                m.received_raw = raw[:2000]
                m.ts = ts
                _set_last_status(m)
                _append_history(m)
            else:
                last = _get_last_status()
                prev = (last.model_dump() if last is not None else None)
                if _v1_reboot_detected(parsed, prev):
                    _v1_clear_runtime_holds()
                    prev = None
                _v1_hold_last_sensor_values(parsed, prev, ts)

                temp = float(parsed.get("temp_c"))
                r1 = int(parsed.get("r1"))
                r2 = int(parsed.get("r2"))
                extras = {k: parsed.get(k) for k in ALL_TEMP_KEYS if k != "temp_c"}
                extras.update({k: parsed.get(k) for k in ALL_HUMIDITY_KEYS})
                s = Status(
      ok=True, source="stm",
      temp_c=temp, r1=r1, r2=r2,
      up_ms=parsed.get("up_ms"), ts_ms=parsed.get("ts_ms"),
      rstf=parsed.get("rstf"), rstn=parsed.get("rstn"),
      mode=parsed.get("mode"), mode_v=parsed.get("mode_v"),
      state=parsed.get("state"), state_v=parsed.get("state_v"),
      alarm=parsed.get("alarm"), alarm_v=parsed.get("alarm_v"),
      fan=parsed.get("fan"), vfd_freq_hz=parsed.get("vfd_freq_hz"),
      sp_target_c=parsed.get("sp_target_c"), sp_max_c=parsed.get("sp_max_c"), sp_cwu=parsed.get("sp_cwu"),
      ab_en=parsed.get("ab_en"), ab_diff_c=parsed.get("ab_diff_c"), ab_hold_diff_c=parsed.get("ab_hold_diff_c"),
      ab_min_s=parsed.get("ab_min_s"), ab_on_s=parsed.get("ab_on_s"),
      received_raw=raw[:2000], ts=ts,
      **extras
    )
                _set_last_status(s)
                _append_history(s)
        except Exception:
            m = _mock_status(ok=False)
            m.source = "stm_error"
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
        raw = _read_stm_status(2.2)
        parsed = _parse_status(raw)
        if parsed is None:
            m = _mock_status(ok=False)
            m.source = "stm_error"
            m.received_raw = raw[:2000]
            _append_history(m)
            return m
        last = _get_last_status()
        prev = (last.model_dump() if last is not None else None)
        if _v1_reboot_detected(parsed, prev):
            _v1_clear_runtime_holds()
            prev = None
        _v1_hold_last_sensor_values(parsed, prev, time.time())

        temp = float(parsed.get("temp_c"))
        r1 = int(parsed.get("r1"))
        r2 = int(parsed.get("r2"))
        extras = {k: parsed.get(k) for k in ALL_TEMP_KEYS if k != "temp_c"}
        extras.update({k: parsed.get(k) for k in ALL_HUMIDITY_KEYS})
        s = Status(
          ok=True, source="stm",
          temp_c=temp, r1=r1, r2=r2,
          up_ms=parsed.get("up_ms"), ts_ms=parsed.get("ts_ms"),
          rstf=parsed.get("rstf"), rstn=parsed.get("rstn"),
          mode=parsed.get("mode"), mode_v=parsed.get("mode_v"),
          state=parsed.get("state"), state_v=parsed.get("state_v"),
          alarm=parsed.get("alarm"), alarm_v=parsed.get("alarm_v"),
          fan=parsed.get("fan"), vfd_freq_hz=parsed.get("vfd_freq_hz"),
          sp_target_c=parsed.get("sp_target_c"), sp_max_c=parsed.get("sp_max_c"), sp_cwu=parsed.get("sp_cwu"),
          ab_en=parsed.get("ab_en"), ab_diff_c=parsed.get("ab_diff_c"), ab_hold_diff_c=parsed.get("ab_hold_diff_c"),
          ab_min_s=parsed.get("ab_min_s"), ab_on_s=parsed.get("ab_on_s"),
          received_raw=raw[:2000], ts=time.time(),
          **extras
        )
        _set_last_status(s)
        _append_history(s)
        return s
    except Exception:
        m = _mock_status(ok=False)
        m.source = "stm_error"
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
_STATUS_POLLER_THREAD_V1 = None
_STATUS_POLLER_HEARTBEAT_V1 = 0.0
_STATUS_POLLER_STALL_S = max(
    15.0, float(os.environ.get("SURE_STATUS_POLLER_STALL_S", "15.0"))
)
_BACKEND_ONLY_GUARD_STARTED_V1 = False
_BACKEND_ONLY_GUARD_LAST_CMD = {}
_BACKEND_ONLY_GUARD_INTERVAL_S = max(
    0.35, float(os.environ.get("SURE_BACKEND_ONLY_GUARD_INTERVAL_S", "0.35"))
)
_BACKEND_ONLY_GUARD_MIN_RETRY_S = max(
    0.20, float(os.environ.get("SURE_BACKEND_ONLY_GUARD_MIN_RETRY_S", "0.25"))
)

def _parse_relay_spec_list(spec: Optional[str]) -> List[int]:
    s = str(spec or "").strip().lower()
    if s in ("", "all", "1-16", "1..16", "*"):
        return list(range(1, 17))
    out = set()
    for part in s.replace(";", ",").split(","):
        p = part.strip()
        if not p:
            continue
        if "-" in p:
            a_s, b_s = p.split("-", 1)
            try:
                a = int(a_s.strip())
                b = int(b_s.strip())
            except Exception:
                continue
            if a > b:
                a, b = b, a
            a = max(1, a)
            b = min(16, b)
            for ch in range(a, b + 1):
                out.add(int(ch))
            continue
        try:
            ch = int(p)
        except Exception:
            continue
        if 1 <= ch <= 16:
            out.add(int(ch))
    if not out:
        return list(range(1, 17))
    return sorted(out)

_OFF_MODE_FORCE_RELAYS: Tuple[int, ...] = tuple(
    _parse_relay_spec_list(os.environ.get("SURE_OFF_MODE_FORCE_RELAYS", "all"))
)
_OFF_MODE_GUARD_LAST_CMD: Dict[int, Tuple[int, float]] = {}
_OFF_MODE_GUARD_MAX_WRITES_PER_TICK = max(
    1, int(os.environ.get("SURE_OFF_MODE_GUARD_MAX_WRITES", "4"))
)

PUMP_AUDIT_MAX_ITEMS = max(200, int(os.environ.get("SURE_PUMP_AUDIT_MAX_ITEMS", "1200")))
PUMP_AUDIT_MAX_LIMIT = max(20, int(os.environ.get("SURE_PUMP_AUDIT_MAX_LIMIT", "1200")))
_PUMP_AUDIT_LOCK = _v1_threading.Lock()
_PUMP_AUDIT: Deque[Dict[str, Any]] = deque(maxlen=PUMP_AUDIT_MAX_ITEMS)

PUMP_DIAG_PRE_S = max(10.0, float(os.environ.get("SURE_PUMP_DIAG_PRE_S", "30")))
PUMP_DIAG_POST_S = max(4.0, float(os.environ.get("SURE_PUMP_DIAG_POST_S", "12")))
PUMP_DIAG_MAX_EVENTS = max(10, int(os.environ.get("SURE_PUMP_DIAG_MAX_EVENTS", "80")))
PUMP_UI_DIAG_MAX_EVENTS = max(20, int(os.environ.get("SURE_PUMP_UI_DIAG_MAX_EVENTS", "400")))
_PUMP_DIAG_RING_MAX = max(120, int((PUMP_DIAG_PRE_S + PUMP_DIAG_POST_S) * 8.0))
_PUMP_DIAG_LOCK = _v1_threading.Lock()
_PUMP_DIAG_RING: Deque[Dict[str, Any]] = deque(maxlen=_PUMP_DIAG_RING_MAX)
_PUMP_DIAG_EVENTS: Deque[Dict[str, Any]] = deque(maxlen=PUMP_DIAG_MAX_EVENTS)
_PUMP_DIAG_PENDING: Dict[str, Dict[str, Any]] = {}
_PUMP_DIAG_LAST_SAMPLE: Optional[Dict[str, Any]] = None
_PUMP_UI_DIAG_EVENTS: Deque[Dict[str, Any]] = deque(maxlen=PUMP_UI_DIAG_MAX_EVENTS)
_RELAY_DIAG_LAST_SAMPLE: Optional[Dict[str, Any]] = None

PUMP_ANALYSIS_LABELS: Dict[str, str] = {
    "cwu": "CWU",
    "cyr": "Cyrkulacja",
    "dom_co": "Dom CO",
    "dom_podl": "Dom pod�og�wka",
    "warsztat_co": "Warsztat CO",
    "warsztat_htr": "Warsztat nagrzewnica 1",
    "warsztat_htr2": "Warsztat nagrzewnica 2",
    "zraszacz_tunelu": "Zraszacz tunelu",
    "psiarnia_co": "Psiarnia CO",
    "psiarnia_podl": "Psiarnia pod�og�wka",
}
_PUMP_UI_DIAG_SEQ = 0
_PUMP_DIAG_COUNTERS: Dict[str, int] = {
    "samples": 0,
    "trigger_total": 0,
    "trigger_drop_on_to_wait": 0,
    "trigger_ui_on_to_wait": 0,
    "trigger_ui_actual_missing_intent_on": 0,
    "trigger_actual_relay_mismatch": 0,
}

def _v1_base_status():
    # stały zestaw pól (UI się nie wywala na brakujących kluczach)
    return {
        "ok": False,
        "source": "mock",
        "temp_c": None,
        "r1": 0, "r2": 0,
        "up_ms": None,
        "ts_ms": None,
        "rstf": None,
        "rstn": None,
        "st_last_ms": None,
        "st_last_from": None,
        "st_last_to": None,
        "st_last_reason": None,
        "st_last_reason_v": None,
        "mode": "OFF", "mode_v": 0,
        "state": "OFF", "state_v": 0,
        "alarm": "NONE", "alarm_v": 0,
        "alarm_latched": 0,
        "start_ok": 1,
        "start_block_reason": "none",
        "fan": 0,
        "flame_sensor_valid": 0,
        "flame_sensor": None,
        "flame_sensor_raw": None,
        "flame_sensor_ao": None,
        "flame_sensor_uptime_s": None,
        "flame_sensor_rc": None,
        "sp_target_c": 60.0,
        "sp_max_c": 90.0,
        "ab_en": 0,
        "ab_diff_c": 10.0,
        "ab_hold_diff_c": 0.0,
        "ab_min_s": 20,
        "ab_on_s": 5.0,
        "work_state": None,

        "tunel_tyl_c": None,
        "tunel_srodek_c": None,
        "tunel_przod_c": None,
        "spaliny_c": None,
        "bufor_c": None,
        "p_bufor_c": None,
        "co_dom_c": None,
        "z_warsztat_c": None,
        "zew_temp_c": None,
        "fuel_temp_c": None,
        "zew_rh_pct": None,
        "fuel_rh_pct": None,

        "cwu_c": None,
        "zcwu_c": None,
        "p_cwu_c": None,
        "p_cyrkulacja_c": None,
        "p_dom_c": None,
        "p_warsztat_c": None,
        "p_psiarnia_c": None,
        "pump_intent_cwu": 1,
        "pump_intent_cyr": 1,
        "pump_intent_dom_co": 0,
        "pump_intent_dom_podl": 0,
        "pump_intent_warsztat_co": 0,
        "pump_intent_warsztat_htr": 0,
        "pump_intent_warsztat_htr2": 0,
        "pump_intent_zraszacz_tunelu": 0,
        "pump_intent_psiarnia_co": 0,
        "pump_intent_psiarnia_podl": 0,
        "pump_actual_cwu": 0,
        "pump_actual_cyr": 0,
        "pump_actual_dom_co": 0,
        "pump_actual_dom_podl": 0,
        "pump_actual_warsztat_co": 0,
        "pump_actual_warsztat_htr": 0,
        "pump_actual_warsztat_htr2": 0,
        "pump_actual_zraszacz_tunelu": 0,
        "pump_actual_psiarnia_co": 0,
        "pump_actual_psiarnia_podl": 0,
        "pump_reason_cwu": "unknown",
        "pump_reason_cyr": "unknown",
        "pump_reason_dom_co": "unknown",
        "pump_reason_dom_podl": "unknown",
        "pump_reason_warsztat_co": "unknown",
        "pump_reason_warsztat_htr": "unknown",
        "pump_reason_warsztat_htr2": "unknown",
        "pump_reason_zraszacz_tunelu": "unknown",
        "pump_reason_psiarnia_co": "unknown",
        "pump_reason_psiarnia_podl": "unknown",
        "cwu_prio_active": 0,
        "profile_active": "KOMFORT",
        "profile_source": "manual",
        "schedule_enabled": 0,
        "schedule_next_ts": 0,
        "schedule_next_profile": "KOMFORT",
        "speed_cwu_enabled": 0,
        "speed_cwu_fan_hz": 55.0,
        "speed_cwu_ab_force": 1,
        "speed_cwu_disable_on_target": 1,
        "speed_cwu_auto_off_lt_cwu": 1,
        "vfd_run": 0,
        "vfd_freq_hz": 0.0,
        "vfd_rc": None,
        "cfg_rev": 0,
        "proto": 2,
        "q_p50_ms": 0,
        "q_p95_ms": 0,
        "q_lost_15m": 0,

        # Modbus TH (PODAJNIK / ZEW)
        "PODAJNIK_T": None,
        "PODAJNIK_H": None,
        "PODAJNIK_RC": None,
        "ZEW_T": None,
        "ZEW_H": None,
        "ZEW_RC": None,
        "FLAME_MB_V": 0,
        "FLAME_MB": None,
        "FLAME_MB_RAW": None,
        "FLAME_MB_AO": None,
        "FLAME_MB_UP": None,
        "FLAME_MB_RC": None,
        "podajnik_t": None,
        "podajnik_h": None,
        "podajnik_rc": None,
        "zew_t": None,
        "zew_h": None,
        "zew_rc": None,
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

_V1_SENSOR_HOLD_KEYS = ("temp_c", "spaliny_c", "tunel_przod_c", "tunel_srodek_c")
_V1_THERMOCOUPLE_RAW_KEYS = ("spaliny_c", "tunel_przod_c", "tunel_srodek_c")
_V1_SENSOR_HOLD_MAX_AGE_S = 45.0
_V1_SENSOR_MAX_STEP_C = 6.0
_V1_SENSOR_MAX_STEP_BY_KEY = {
    "temp_c": 6.0,
    "spaliny_c": 45.0,
    "tunel_przod_c": 12.0,
    "tunel_srodek_c": 12.0,
}
_V1_TUNEL_FILTER_KEYS = ("tunel_przod_c", "tunel_srodek_c")
_V1_LAST_VALID_SENSOR_VALUES: Dict[str, tuple] = {}
_V1_SENSOR_HOLD_PLAN = {
    "temp_c": {"age_s": 45.0, "min": -30.0, "max": 120.0},
    "spaliny_c": {"age_s": 45.0, "min": -50.0, "max": 500.0},
    "tunel_przod_c": {"age_s": 45.0, "min": -50.0, "max": 300.0},
    "tunel_srodek_c": {"age_s": 45.0, "min": -50.0, "max": 300.0},
}
_V1_TUNEL_SLEW_C_PER_S = float(os.environ.get("SURE_TUNEL_SLEW_C_PER_S", "0.8"))
_V1_TUNEL_BASE_STEP_C = float(os.environ.get("SURE_TUNEL_BASE_STEP_C", "0.30"))
_V1_TUNEL_EMA_TAU_S = float(os.environ.get("SURE_TUNEL_EMA_TAU_S", "7.0"))
_V1_TUNEL_HARD_GLITCH_C = float(os.environ.get("SURE_TUNEL_HARD_GLITCH_C", "30.0"))
_V1_SENSOR_MISSING_HOLD_S_DEFAULT = float(os.environ.get("SURE_SENSOR_MISSING_HOLD_S", "7.0"))
_V1_SENSOR_MISSING_HOLD_S_BY_KEY = {
    "temp_c": float(os.environ.get("SURE_SENSOR_MISSING_HOLD_TEMP_S", "10.0")),
    "spaliny_c": float(os.environ.get("SURE_SENSOR_MISSING_HOLD_SPALINY_S", "12.0")),
    "tunel_przod_c": float(os.environ.get("SURE_SENSOR_MISSING_HOLD_TUNEL_S", "20.0")),
    "tunel_srodek_c": float(os.environ.get("SURE_SENSOR_MISSING_HOLD_TUNEL_S", "20.0")),
}
_V1_SENSOR_MISSING_SINCE: Dict[str, float] = {}
_V1_SENSOR_LOW_GLITCH_C = 0.5
_V1_SENSOR_RECOVER_C = 3.0
_V1_REBOOT_ROLLBACK_MARGIN_MS = int(float(os.environ.get("SURE_REBOOT_ROLLBACK_MARGIN_MS", "5000")))
_V1_REBOOT_FRESH_UPTIME_MS = int(float(os.environ.get("SURE_REBOOT_FRESH_UPTIME_MS", "180000")))
_V1_CONTROL_HOLD_KEYS = (
    "mode",
    "mode_v",
    "state",
    "state_v",
    "alarm",
    "alarm_v",
    "alarm_latched",
    "start_ok",
    "start_block_reason",
    "fan",
    "sp_target_c",
    "sp_max_c",
)
_V1_PUMP_REASON_FALLBACK = "unknown"
_V1_PUMP_GLITCH_HOLD_S = 4.0
_V1_PUMP_OFF_GLITCH_SINCE: Dict[str, float] = {}

def _v1_is_finite_number(v) -> bool:
    try:
        return math.isfinite(float(v))
    except Exception:
        return False

def _v1_hold_last_control_values(curr: dict, prev: dict) -> None:
    if not isinstance(curr, dict) or not isinstance(prev, dict):
        return
    for k in _V1_CONTROL_HOLD_KEYS:
        cv = curr.get(k)
        if cv in (None, ""):
            pv = prev.get(k)
            if pv not in (None, ""):
                curr[k] = pv

def _v1_hold_last_relay_values(curr: dict, prev: dict) -> None:
    if not isinstance(curr, dict) or not isinstance(prev, dict):
        return
    for ch in range(1, 17):
        fk = f"r{ch}"
        cv = _v1_to_int(curr.get(fk))
        pv = _v1_to_int(prev.get(fk))
        if cv not in (0, 1) and pv in (0, 1):
            curr[fk] = int(pv)

def _v1_hold_last_pump_values(curr: dict, prev: dict, now_ts: float) -> None:
    if not isinstance(curr, dict) or not isinstance(prev, dict):
        return
    for key in PUMP_INTENT_DEFAULTS.keys():
        fi = f"pump_intent_{key}"
        fa = f"pump_actual_{key}"
        fr = f"pump_reason_{key}"

        ci = _v1_to_int(curr.get(fi))
        ca = _v1_to_int(curr.get(fa))
        pi = _v1_to_int(prev.get(fi))
        pa = _v1_to_int(prev.get(fa))

        if ci not in (0, 1) and pi in (0, 1):
            curr[fi] = int(pi)
        if ca not in (0, 1) and pa in (0, 1):
            curr[fa] = int(pa)

        cr = str(curr.get(fr) or "").strip().lower()
        pr = str(prev.get(fr) or "").strip().lower()
        if cr in ("", _V1_PUMP_REASON_FALLBACK):
            if pr and pr != _V1_PUMP_REASON_FALLBACK:
                curr[fr] = pr

        # Anti-flap: hold single short OFF glitches when intent stays ON and there is no concrete block reason.
        ci = _v1_to_int(curr.get(fi))
        ca = _v1_to_int(curr.get(fa))
        cr = str(curr.get(fr) or "").strip().lower()
        concrete_block = cr in (
            "blocked_unlock_temp",
            "blocked_cwu_temp_lt_cwu",
            "blocked_zcwu_lt_cwu",
            "blocked_boiler_off",
            "blocked_manual_mode",
            "blocked_alarm",
            "blocked_sensor_invalid",
            "cwu_priority",
            "intent_off_applied",
        )
        generic_or_unknown = cr in ("", "unknown", "no_data", "blocked_or_waiting")

        if ci == 1 and ca == 0 and pi == 1 and pa == 1 and (generic_or_unknown and not concrete_block):
            since = _V1_PUMP_OFF_GLITCH_SINCE.get(key)
            if since is None:
                _V1_PUMP_OFF_GLITCH_SINCE[key] = float(now_ts)
                curr[fa] = 1
                curr[fr] = "intent_on_applied"
            else:
                if float(now_ts) - float(since) < _V1_PUMP_GLITCH_HOLD_S:
                    curr[fa] = 1
                    curr[fr] = "intent_on_applied"
                else:
                    _V1_PUMP_OFF_GLITCH_SINCE.pop(key, None)
        else:
            _V1_PUMP_OFF_GLITCH_SINCE.pop(key, None)

def _v1_reboot_detected(curr: dict, prev: dict) -> bool:
    if not isinstance(curr, dict) or not isinstance(prev, dict):
        return False

    margin_ms = max(1000, int(_V1_REBOOT_ROLLBACK_MARGIN_MS))
    fresh_ms = max(10000, int(_V1_REBOOT_FRESH_UPTIME_MS))

    curr_up = _cfg_num_int(curr.get("up_ms"), None)
    prev_up = _cfg_num_int(prev.get("up_ms"), None)
    curr_ts_ms = _cfg_num_int(curr.get("ts_ms"), None)
    prev_ts_ms = _cfg_num_int(prev.get("ts_ms"), None)
    curr_rstf = str(curr.get("rstf") or "").strip().upper()
    prev_rstf = str(prev.get("rstf") or "").strip().upper()
    curr_rstn = str(curr.get("rstn") or "").strip().upper()
    prev_rstn = str(prev.get("rstn") or "").strip().upper()

    if (
        curr_up is not None and prev_up is not None and
        prev_up > (margin_ms * 2) and curr_up >= 0 and
        curr_up + margin_ms < prev_up
    ):
        return True

    if (
        curr_ts_ms is not None and prev_ts_ms is not None and
        prev_ts_ms > (margin_ms * 2) and curr_ts_ms >= 0 and
        curr_ts_ms + margin_ms < prev_ts_ms
    ):
        return True

    if (
        curr_up is not None and curr_up <= fresh_ms and
        prev_up is not None and prev_up > curr_up + margin_ms and
        (curr_rstf != prev_rstf or curr_rstn != prev_rstn)
    ):
        return True

    return False

def _v1_clear_runtime_holds() -> None:
    global _PUMP_DIAG_LAST_SAMPLE
    _V1_SENSOR_MISSING_SINCE.clear()
    _V1_PUMP_OFF_GLITCH_SINCE.clear()
    _OFF_MODE_GUARD_LAST_CMD.clear()
    _BACKEND_ONLY_GUARD_LAST_CMD.clear()
    _V1_LAST_VALID_SENSOR_VALUES.clear()
    _PUMP_DIAG_LAST_SAMPLE = None

def _v1_hold_last_sensor_values(curr: dict, prev: dict, now_ts: float):
    if not isinstance(curr, dict):
        return
    for key, plan in _V1_SENSOR_HOLD_PLAN.items():
        age_s = float(plan.get("age_s", 0.0) or 0.0)
        min_v = plan.get("min")
        max_v = plan.get("max")
        try:
            curr_num = float(curr.get(key))
            if (
                math.isfinite(curr_num)
                and (min_v is None or curr_num >= float(min_v))
                and (max_v is None or curr_num <= float(max_v))
            ):
                _V1_LAST_VALID_SENSOR_VALUES[key] = (float(now_ts), curr_num)
                _V1_SENSOR_MISSING_SINCE.pop(key, None)
                continue
        except Exception:
            pass

        last = _V1_LAST_VALID_SENSOR_VALUES.get(key)
        if not last:
            continue
        last_ts, last_val = last
        if (float(now_ts) - float(last_ts)) <= age_s:
            _V1_SENSOR_MISSING_SINCE.setdefault(key, float(now_ts))
            curr[key] = float(last_val)

def _v1_parse_raw(raw: str):
    raw = _sanitize_received_raw_for_ui(raw)
    if not _v1_status_raw_complete(raw):
        raise RuntimeError("incomplete stm status")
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
    o["up_ms"] = _v1_to_int(kv.get("UP_MS"))
    o["ts_ms"] = _v1_to_int(kv.get("TS_MS"))
    o["rstf"] = kv.get("RSTF")
    o["rstn"] = kv.get("RSTN")
    o["st_last_ms"] = _v1_to_int(kv.get("ST_LAST_MS"))
    o["st_last_from"] = _v1_to_int(kv.get("ST_LAST_FROM"))
    o["st_last_to"] = _v1_to_int(kv.get("ST_LAST_TO"))
    o["st_last_reason"] = kv.get("ST_LAST_REASON")
    o["st_last_reason_v"] = _v1_to_int(kv.get("ST_LAST_REASONV"))
    o["mode"] = kv.get("MODE")
    o["mode_v"] = _v1_to_int(kv.get("MODEV"))
    o["state"] = kv.get("STATE")
    o["state_v"] = _v1_to_int(kv.get("STATEV"))
    o["alarm"] = kv.get("ALARM")
    o["alarm_v"] = _v1_to_int(kv.get("ALARMV"))
    o["alarm_latched"] = _v1_to_int(kv.get("ALARML"))
    o["start_ok"] = _v1_to_int(kv.get("START_OK"))
    o["start_block_reason"] = kv.get("START_BLOCK_REASON")
    o["fan"] = _v1_to_int(kv.get("FAN"))
    o["fan_inhibit_ms"] = _v1_to_int(kv.get("FAN_INHIBIT_MS"))
    o["FLAME_MB_V"] = _v1_to_int(kv.get("FLAME_MB_V"))
    o["FLAME_MB"] = _v1_to_int(kv.get("FLAME_MB"))
    o["FLAME_MB_RAW"] = _v1_to_int(kv.get("FLAME_MB_RAW"))
    o["FLAME_MB_AO"] = _v1_to_int(kv.get("FLAME_MB_AO"))
    o["FLAME_MB_UP"] = _v1_to_int(kv.get("FLAME_MB_UP"))
    o["FLAME_MB_RC"] = _cfg_num_int(kv.get("FLAME_MB_RC"), None)
    o["flame_sensor_valid"] = 1 if o["FLAME_MB_V"] == 1 else 0
    o["flame_sensor"] = o["FLAME_MB"]
    o["flame_sensor_raw"] = o["FLAME_MB_RAW"]
    o["flame_sensor_ao"] = o["FLAME_MB_AO"]
    o["flame_sensor_uptime_s"] = o["FLAME_MB_UP"]
    o["flame_sensor_rc"] = o["FLAME_MB_RC"]

    ab_en = kv.get("ABEN")
    ab_diff = kv.get("ABDIFF10")
    ab_hold_diff = kv.get("ABHOLDDIFF10")
    ab_min = kv.get("ABMIN_MS")
    ab_on = kv.get("ABON_MS")
    flame_shift_en = kv.get("FLAME_SHIFT_EN")
    if ab_en is not None:
        o["ab_en"] = _v1_to_int(ab_en)
    if ab_diff is not None:
        _ab_diff = _cfg_num_float(ab_diff, None)
        if _ab_diff is not None:
            o["ab_diff_c"] = float(_ab_diff) / 10.0
    if ab_hold_diff is not None:
        _ab_hold_diff = _cfg_num_float(ab_hold_diff, None)
        if _ab_hold_diff is not None:
            o["ab_hold_diff_c"] = float(_ab_hold_diff) / 10.0
    if ab_min is not None:
        _ab_min_ms = _cfg_num_float(ab_min, None)
        if _ab_min_ms is not None:
            o["ab_min_s"] = int(max(0, round(float(_ab_min_ms) / 1000.0)))
    if ab_on is not None:
        _ab_on_ms = _cfg_num_float(ab_on, None)
        if _ab_on_ms is not None:
            o["ab_on_s"] = float(_ab_on_ms) / 1000.0
    if flame_shift_en is not None:
        o["flame_shift_en"] = _v1_to_int(flame_shift_en)

    sp_t = kv.get("SP_TARGET")
    sp_m = kv.get("SP_MAX")
    if sp_t is not None: o["sp_target_c"] = _v1_to_float(sp_t)
    if sp_m is not None: o["sp_max_c"] = _v1_to_float(sp_m)
    try:
        _state_s = str(o.get("state") or "").strip().upper()
        _state_v = _v1_to_int(kv.get("STATEV"))
        _ws = None
        if _state_s == "OFF":
            _ws = 0
        elif _state_s in ("IGN_PURGE", "IGNITION", "RETRY_PURGE", "STARTUP", "IGNITE"):
            _ws = 1
        elif _state_s in ("WARMUP", "HEAT", "HEATING"):
            _ws = 2
        elif _state_s in ("HOLD", "MAINTAIN", "KEEP"):
            _ws = 3
        elif "ALARM" in _state_s or "ERROR" in _state_s:
            _ws = 5
        elif "BURN" in _state_s or "STOP" in _state_s or "SHUTDOWN" in _state_s:
            _ws = 4
        elif _state_v == 0:
            _ws = 0
        elif _state_v in (1, 2, 3):
            _ws = 1
        elif _state_v == 4:
            _ws = 2
        elif _state_v == 5:
            _ws = 3
        elif _state_v == 6:
            _ws = 4
        elif _state_v is not None and _state_v >= 7:
            _ws = 5
        if _ws is not None:
            o["work_state"] = int(_ws)
    except Exception:
        pass

    v = _v1_to_int(kv.get("PROTO"))
    if v is not None: o["proto"] = int(v)
    v = _v1_to_int(kv.get("CFG_REV"))
    if v is not None: o["cfg_rev"] = int(v)
    v = _v1_to_int(kv.get("Q_P50_MS"))
    if v is not None: o["q_p50_ms"] = int(v)
    v = _v1_to_int(kv.get("Q_P95_MS"))
    if v is not None: o["q_p95_ms"] = int(v)
    v = _v1_to_int(kv.get("Q_LOST_15M"))
    if v is not None: o["q_lost_15m"] = int(v)

    o["profile_active"] = _cfg_norm_profile(kv.get("PROF_ACTIVE"), o.get("profile_active", "KOMFORT"))
    o["profile_source"] = str(kv.get("PROF_SOURCE") or o.get("profile_source") or "manual").strip().lower() or "manual"
    v = _v1_to_int(kv.get("SCH_EN"))
    if v is not None: o["schedule_enabled"] = int(1 if v else 0)
    v = _v1_to_int(kv.get("SCH_NEXT_TS"))
    if v is not None: o["schedule_next_ts"] = int(v)
    o["schedule_next_profile"] = _cfg_norm_profile(
        kv.get("SCH_NEXT_PROF"), o.get("schedule_next_profile", o.get("profile_active", "KOMFORT"))
    )

    v = _v1_to_int(kv.get("SPEED_CWU_EN"))
    if v is not None: o["speed_cwu_enabled"] = int(1 if v else 0)
    v = _v1_to_float(kv.get("SPEED_CWU_FAN_HZ"))
    if v is not None: o["speed_cwu_fan_hz"] = float(v)
    v = _v1_to_int(kv.get("SPEED_CWU_AB_FORCE"))
    if v is not None: o["speed_cwu_ab_force"] = int(1 if v else 0)
    v = _v1_to_int(kv.get("SPEED_CWU_AUTO_OFF_LT_CWU"))
    if v is not None:
        vv = int(1 if v else 0)
        o["speed_cwu_auto_off_lt_cwu"] = vv
        o["speed_cwu_disable_on_target"] = vv

    v = _v1_to_int(kv.get("VFD_RUN"))
    if v is not None:
        o["vfd_run"] = int(1 if v else 0)
    v = _v1_to_float(kv.get("VFD_FREQ"))
    if v is not None:
        o["vfd_freq_hz"] = float(v)
    v = _v1_to_int(kv.get("VFD_RC"))
    if v is not None:
        o["vfd_rc"] = int(v)

    for key, token in STM_PUMP_KEY_TO_TOKEN.items():
        pi_key = f"PI_{token}"
        pa_key = f"PA_{token}"
        pr_key = f"PR_{token}"

        pi = _v1_to_int(kv.get(pi_key))
        if pi is not None:
            o[f"pump_intent_{key}"] = int(1 if pi else 0)
        else:
            o[f"pump_intent_{key}"] = None

        pa = _v1_to_int(kv.get(pa_key))
        if pa is not None:
            o[f"pump_actual_{key}"] = int(1 if pa else 0)
        else:
            o[f"pump_actual_{key}"] = None

        pr = kv.get(pr_key)
        if pr is not None and str(pr).strip():
            o[f"pump_reason_{key}"] = str(pr).strip()
        else:
            o[f"pump_reason_{key}"] = _V1_PUMP_REASON_FALLBACK

    relays: Dict[int, int] = {}
    for ch in range(1, 17):
        rv = _v1_to_int(kv.get(f"R{ch}"))
        if rv in (0, 1):
            relays[ch] = int(rv)
    for key, ch in PUMP_KEY_TO_RL_CH.items():
        rv = relays.get(int(ch))
        if rv in (0, 1):
            o[f"pump_actual_{key}"] = int(rv)

    for key in PUMP_INTENT_DEFAULTS.keys():
        reason_f = f"pump_reason_{key}"
        if str(o.get(reason_f) or "").strip().lower() not in ("", "unknown"):
            continue
        i = _v1_to_int(o.get(f"pump_intent_{key}"))
        a = _v1_to_int(o.get(f"pump_actual_{key}"))
        mode_now = str(o.get("mode") or "").strip().upper()
        state_now = str(o.get("state") or "").strip().upper()
        if i not in (0, 1) or a not in (0, 1):
            continue
        if i == 0 and a == 0:
            o[reason_f] = "intent_off_applied"
        elif (_v1_to_float(o.get("temp_c")) is not None) and (_v1_to_float(o.get("sp_max_c")) is not None) and (_v1_to_float(o.get("temp_c")) >= _v1_to_float(o.get("sp_max_c"))) and a == 1:
            o[reason_f] = "overheat_forced"
        elif i == 1 and a == 1:
            o[reason_f] = "intent_on_applied"
        elif i == 1 and a == 0:
            if mode_now == "OFF" or (state_now == "OFF" and mode_now != "MANUAL"):
                o[reason_f] = "blocked_boiler_off"
            elif state_now == "ALARM" and str(o.get("alarm") or "").strip().upper() != "OVERHEAT":
                o[reason_f] = "blocked_alarm"
            else:
                o[reason_f] = "blocked_or_waiting"
        elif i == 0 and a == 1:
            o[reason_f] = "relay_on_with_intent_off"

    o["cwu_prio_active"] = _v1_to_int(kv.get("CWUP"))

    # czujniki (wg Twoich obecnych JSON)
    o["tunel_tyl_c"] = _v1_to_float(kv.get("D1"))
    o["tunel_przod_c"] = _v1_to_float(kv.get("TUNEL_PRZOD") or kv.get("D2"))
    o["tunel_srodek_c"] = _v1_to_float(kv.get("TUNEL_SRODEK") or kv.get("D3"))
    o["spaliny_c"] = _v1_to_float(kv.get("SPALINY") or kv.get("D1"))
    _cwu_named = _sanitize_cwu_temp(_v1_to_float(kv.get("CWU")))
    _cwu_d6 = _sanitize_cwu_temp(_v1_to_float(kv.get("D6")))
    _zcwu_named = _sanitize_cwu_temp(_v1_to_float(kv.get("ZCWU")))
    _zcwu_d5 = _sanitize_cwu_temp(_v1_to_float(kv.get("D5")))
    o["co_dom_c"] = _v1_to_float(kv.get("D8"))
    o["z_warsztat_c"] = _v1_to_float(kv.get("D4"))
    o["cwu_c"] = _cwu_named if _cwu_named is not None else _cwu_d6
    o["zcwu_c"] = _zcwu_named if _zcwu_named is not None else _zcwu_d5
    o["p_cwu_c"] = None
    o["p_cyrkulacja_c"] = None
    o["p_dom_c"] = _v1_to_float(kv.get("D7"))
    o["p_warsztat_c"] = None
    o["p_psiarnia_c"] = _v1_to_float(kv.get("D9"))
    o["bufor_c"] = _v1_to_float(kv.get("D10"))
    o["p_bufor_c"] = None
    o["PODAJNIK_T"] = _v1_to_float(kv.get("PODAJNIK_T") or kv.get("D11"))
    o["PODAJNIK_H"] = _v1_to_float(kv.get("PODAJNIK_H"))
    o["PODAJNIK_RC"] = _cfg_num_int(kv.get("PODAJNIK_RC"), None)
    o["podajnik_t"] = o["PODAJNIK_T"]
    o["podajnik_h"] = o["PODAJNIK_H"]
    o["podajnik_rc"] = o["PODAJNIK_RC"]
    o["ZEW_T"] = _v1_to_float(kv.get("ZEW_T"))
    o["ZEW_H"] = _v1_to_float(kv.get("ZEW_H"))
    o["ZEW_RC"] = _cfg_num_int(kv.get("ZEW_RC"), None)
    o["zew_t"] = o["ZEW_T"]
    o["zew_h"] = o["ZEW_H"]
    o["zew_rc"] = o["ZEW_RC"]

    # przekaźniki
    for _ch in range(1, 17):
        _rv = _v1_to_int(kv.get(f"R{_ch}"))
        if _rv in (0, 1):
            o[f"r{_ch}"] = int(_rv)

    o["received_raw"] = raw
    _apply_environment_sensor_aliases(o)
    _apply_live_th_visibility(o)
    return o

def _v1_fetch_raw(host: str, port: int, timeout_s: float = 10.0, cmd: str = "GET\r\n") -> str:
    # Socket-only (bez nc). Read with short per-recv timeout + drain window.
    # For status commands, keep reading until we have a complete STM snapshot.
    host = (str(host).strip() or "192.168.50.2")
    try:
        port = int(port)
    except Exception:
        port = 5000

    try:
        timeout_s = float(timeout_s)
    except Exception:
        timeout_s = 6.5
    timeout_s = max(1.2, timeout_s)
    recv_step_s = min(0.35, max(0.12, timeout_s / 14.0))
    raw = b""
    lock = globals().get('stm_netcmd_lock') or globals().get('_SURE_STM_NETCMD_LOCK')
    if lock is None:
        import threading
        lock = threading.Lock()
        globals()['stm_netcmd_lock'] = lock

    with lock:
        with _v1_socket.create_connection((host, port), timeout=timeout_s) as s:
            line = str(cmd or "GET\r\n")
            if not line.endswith("\n"):
                line += "\r\n"
            expect_full_status = line.strip().upper().startswith("GET")
            s.settimeout(recv_step_s)
            s.sendall(line.encode("utf-8", errors="replace"))
            try:
                s.shutdown(_v1_socket.SHUT_WR)
            except Exception:
                pass

            end = _v1_time.time() + timeout_s
            got_any = False
            while _v1_time.time() < end:
                try:
                    ch = s.recv(2048)
                    if not ch:
                        break
                    raw += ch
                    got_any = True
                except _v1_socket.timeout:
                    if got_any and (not expect_full_status):
                        break
                    if got_any:
                        probe = raw.decode("utf-8", errors="ignore")
                        if _v1_status_raw_complete(probe):
                            break
                    continue
                except Exception:
                    break

    out = raw.decode("utf-8", errors="ignore")
    if not out.strip():
        raise RuntimeError("empty response")
    if expect_full_status and (not _v1_status_raw_complete(out)):
        raise RuntimeError("incomplete stm status")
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
MODBUS_ENABLE = os.environ.get("SURE_MODBUS_ENABLE", "0") != "0"
MODBUS_ADDR_PODAJNIK = int(os.environ.get("SURE_MODBUS_POD_ADDR", "0"))
MODBUS_ADDR_ZEW = int(os.environ.get("SURE_MODBUS_ZEW_ADDR", "0"))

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

    data["podajnik_t"] = data.get("PODAJNIK_T")
    data["podajnik_h"] = data.get("PODAJNIK_H")
    data["podajnik_rc"] = data.get("PODAJNIK_RC")
    data["zew_t"] = data.get("ZEW_T")
    data["zew_h"] = data.get("ZEW_H")
    data["zew_rc"] = data.get("ZEW_RC")
    _apply_environment_sensor_aliases(data)

def _off_mode_guard_tick(snap: Optional[Dict[str, Any]], max_writes: Optional[int] = None) -> int:
    d = snap if isinstance(snap, dict) else {}
    mode_now = str(d.get("mode") or "").strip().upper()
    if mode_now != "OFF":
        _OFF_MODE_GUARD_LAST_CMD.clear()
        return 0

    try:
        limit = int(max_writes) if max_writes is not None else int(_OFF_MODE_GUARD_MAX_WRITES_PER_TICK)
    except Exception:
        limit = int(_OFF_MODE_GUARD_MAX_WRITES_PER_TICK)
    if limit < 1:
        limit = 1

    raw = str(d.get("received_raw") or "")
    writes_done = 0
    now = time.time()

    for ch in _OFF_MODE_FORCE_RELAYS:
        if writes_done >= limit:
            break
        ch_i = int(ch)
        if ch_i in PUMP_KEY_BY_RL_CH:
            continue
        actual = _relay_state_from_text(raw, ch_i)
        if actual not in (0, 1):
            pump_key = PUMP_KEY_BY_RL_CH.get(ch_i)
            if pump_key:
                actual = _cfg_num_int(d.get(f"pump_actual_{pump_key}"), None)
        if actual == 0:
            continue

        stamp = _OFF_MODE_GUARD_LAST_CMD.get(ch_i)
        if stamp and stamp[0] == 0 and (now - float(stamp[1])) < 1.2:
            continue
        try:
            _send_rl_now(PUMP_RL_ADDR, ch_i, "OFF")
            _OFF_MODE_GUARD_LAST_CMD[ch_i] = (0, now)
            writes_done += 1
        except Exception:
            pass

    return writes_done

def _off_mode_force_now(max_writes: Optional[int] = None) -> int:
    snap: Dict[str, Any] = {}
    try:
        snap = _refresh_status_cache_now(timeout_s=2.4, origin="api_pumps_intent")
    except Exception:
        try:
            with _STATUS_LOCK_V1:
                snap = dict(_STATUS_CACHE_V1.get("data") or {})
        except Exception:
            snap = {}
    if not str(snap.get("received_raw") or "").strip():
        try:
            raw = stm_netcmd("GETS", timeout_s=1.8) or ""
            if raw:
                snap = dict(snap)
                snap["received_raw"] = raw
        except Exception:
            pass
    return _off_mode_guard_tick(snap, max_writes=max_writes)

def _backend_only_guard_tick():
    try:
        with _STATUS_LOCK_V1:
            snap = dict(_STATUS_CACHE_V1.get("data") or {})
    except Exception:
        snap = {}
    if not snap:
        return

    mode_now = str(snap.get("mode") or "").strip().upper()
    state_now = str(snap.get("state") or "").strip().upper()
    if mode_now != "OFF":
        _OFF_MODE_GUARD_LAST_CMD.clear()
    if mode_now == "OFF":
        _off_mode_guard_tick(snap)
        return

    intents = _get_pump_intents()
    now = time.time()
    manual_mode = (mode_now == "MANUAL")
    for key in BACKEND_ONLY_PUMP_KEYS:
        intent = int(intents.get(key, 0))
        desired, _ = _backend_only_desired_and_reason(intent, snap)
        actual = _cfg_num_int(snap.get(f"pump_actual_{key}"), 0)
        if actual == desired:
            continue

        ch = PUMP_KEY_TO_RL_CH.get(key)
        if not ch:
            continue
        stamp = _BACKEND_ONLY_GUARD_LAST_CMD.get(key)
        if stamp and stamp[0] == desired and (now - float(stamp[1])) < float(_BACKEND_ONLY_GUARD_MIN_RETRY_S):
            continue
        # Guard thread uses confirmed write path to keep backend-only channels stable.
        err = _set_relay_target_with_retries(int(ch), int(desired), manual_mode=False)
        if err is None:
            _BACKEND_ONLY_GUARD_LAST_CMD[key] = (desired, now)

def _backend_only_guard_loop():
    while True:
        try:
            _backend_only_guard_tick()
        except Exception:
            pass
        _v1_time.sleep(float(_BACKEND_ONLY_GUARD_INTERVAL_S))

def _pump_diag_build_sample(snap: Dict[str, Any], sample_ts: float, origin: str = "poller") -> Dict[str, Any]:
    d = snap if isinstance(snap, dict) else {}
    sample: Dict[str, Any] = {
        "ts": float(sample_ts),
        "origin": str(origin or "unknown"),
        "mode": str(d.get("mode") or "").strip().upper(),
        "state": str(d.get("state") or "").strip().upper(),
        "alarm": str(d.get("alarm") or "").strip().upper(),
        "temp_c": _cfg_num_float(d.get("temp_c"), None),
        "warn": str(d.get("warn") or "").strip(),
        "stale": bool(d.get("stale")),
        "pumps": {},
    }
    for key in PUMP_INTENT_DEFAULTS.keys():
        i = _v1_to_int(d.get(f"pump_intent_{key}"))
        a = _v1_to_int(d.get(f"pump_actual_{key}"))
        reason = str(d.get(f"pump_reason_{key}") or "").strip().lower() or "unknown"
        ch = _cfg_num_int(PUMP_KEY_TO_RL_CH.get(key), None)
        rv = _v1_to_int(d.get(f"r{ch}")) if ch in range(1, 17) else None
        ui_actual = a if a in (0, 1) else (rv if rv in (0, 1) else None)
        sample["pumps"][key] = {
            "intent": i,
            "actual": a,
            "ui_actual": ui_actual,
            "reason": reason,
            "relay_ch": ch,
            "relay_state": rv,
        }
    return sample

def _pump_diag_detect_triggers(prev_sample: Optional[Dict[str, Any]], curr_sample: Dict[str, Any]) -> List[Dict[str, Any]]:
    prev_pumps = (prev_sample or {}).get("pumps") if isinstance(prev_sample, dict) else {}
    curr_pumps = curr_sample.get("pumps") if isinstance(curr_sample, dict) else {}
    if not isinstance(prev_pumps, dict):
        prev_pumps = {}
    if not isinstance(curr_pumps, dict):
        curr_pumps = {}
    out: List[Dict[str, Any]] = []

    for key in PUMP_INTENT_DEFAULTS.keys():
        p0 = prev_pumps.get(key) if isinstance(prev_pumps.get(key), dict) else {}
        p1 = curr_pumps.get(key) if isinstance(curr_pumps.get(key), dict) else {}
        i0 = _v1_to_int(p0.get("intent"))
        a0 = _v1_to_int(p0.get("actual"))
        ua0 = _v1_to_int(p0.get("ui_actual"))
        i1 = _v1_to_int(p1.get("intent"))
        a1 = _v1_to_int(p1.get("actual"))
        ua1 = _v1_to_int(p1.get("ui_actual"))
        r1 = str(p1.get("reason") or "").strip().lower() or "unknown"
        rv0 = _v1_to_int(p0.get("relay_state"))
        rv1 = _v1_to_int(p1.get("relay_state"))

        if i0 == 1 and a0 == 1 and i1 == 1 and a1 == 0:
            out.append({
                "type": "drop_on_to_wait",
                "pump": key,
                "reason": r1,
                "prev_actual": a0,
                "curr_actual": a1,
                "intent": i1,
                "relay_state": rv1,
            })

        if i0 == 1 and ua0 == 1 and i1 == 1 and ua1 != 1:
            out.append({
                "type": "ui_on_to_wait",
                "pump": key,
                "reason": r1,
                "prev_ui_actual": ua0,
                "curr_ui_actual": ua1,
                "intent": i1,
                "actual": a1,
                "relay_state": rv1,
            })

        if i1 == 1 and ua0 in (0, 1) and ua1 is None:
            out.append({
                "type": "ui_actual_missing_intent_on",
                "pump": key,
                "reason": r1,
                "prev_ui_actual": ua0,
                "curr_ui_actual": ua1,
                "intent": i1,
                "actual": a1,
                "relay_state": rv1,
            })

        prev_mm = (a0 in (0, 1)) and (rv0 in (0, 1)) and (a0 != rv0)
        curr_mm = (a1 in (0, 1)) and (rv1 in (0, 1)) and (a1 != rv1)
        if curr_mm and (not prev_mm):
            out.append({
                "type": "actual_relay_mismatch",
                "pump": key,
                "reason": r1,
                "intent": i1,
                "actual": a1,
                "relay_state": rv1,
            })

    return out

def _pump_diag_tick(snap: Dict[str, Any], sample_ts: float, origin: str = "poller") -> None:
    global _PUMP_DIAG_LAST_SAMPLE
    sample = _pump_diag_build_sample(snap, sample_ts, origin=origin)
    prev_sample = _PUMP_DIAG_LAST_SAMPLE if isinstance(_PUMP_DIAG_LAST_SAMPLE, dict) else None
    if prev_sample:
        prev_pumps = prev_sample.get("pumps") if isinstance(prev_sample.get("pumps"), dict) else {}
        curr_pumps = sample.get("pumps") if isinstance(sample.get("pumps"), dict) else {}
        for key in PUMP_INTENT_DEFAULTS.keys():
            p0 = prev_pumps.get(key) if isinstance(prev_pumps.get(key), dict) else {}
            p1 = curr_pumps.get(key) if isinstance(curr_pumps.get(key), dict) else {}
            a0 = _v1_to_int(p0.get("actual"))
            a1 = _v1_to_int(p1.get("actual"))
            if a0 in (0, 1) and a1 in (0, 1) and a0 != a1:
                _pump_event_append(
                    key,
                    _v1_to_int(p1.get("intent")) or 0,
                    int(a1),
                    str(p1.get("reason") or "unknown"),
                    snap,
                    source=origin,
                )
    with _PUMP_DIAG_LOCK:
        _PUMP_DIAG_COUNTERS["samples"] = int(_PUMP_DIAG_COUNTERS.get("samples", 0)) + 1
        _PUMP_DIAG_RING.append(sample)

        # extend pending captures and finalize when post window elapsed
        done_ids: List[str] = []
        for ev_id, pending in list(_PUMP_DIAG_PENDING.items()):
            try:
                pending["samples"].append(sample)
            except Exception:
                pending["samples"] = [sample]
            if float(sample_ts) >= float(pending.get("end_ts", 0.0)):
                done_ids.append(ev_id)
        for ev_id in done_ids:
            pending = _PUMP_DIAG_PENDING.pop(ev_id, None)
            if not pending:
                continue
            event = dict(pending.get("event") or {})
            samples = list(pending.get("samples") or [])
            event["sample_count"] = len(samples)
            event["end_ts"] = float(sample_ts)
            event["samples"] = samples
            _PUMP_DIAG_EVENTS.append(event)

        triggers = _pump_diag_detect_triggers(prev_sample, sample)
        if triggers:
            _PUMP_DIAG_COUNTERS["trigger_total"] = int(_PUMP_DIAG_COUNTERS.get("trigger_total", 0)) + len(triggers)
            for t in triggers:
                typ = str(t.get("type") or "").strip().lower()
                fld = f"trigger_{typ}"
                _PUMP_DIAG_COUNTERS[fld] = int(_PUMP_DIAG_COUNTERS.get(fld, 0)) + 1

            pre_from = float(sample_ts) - float(PUMP_DIAG_PRE_S)
            pre_samples = [x for x in _PUMP_DIAG_RING if float(x.get("ts", 0.0)) >= pre_from]
            ev_id = f"{int(sample_ts * 1000)}_{random.randint(1000, 9999)}"
            event = {
                "id": ev_id,
                "ts": float(sample_ts),
                "mode": sample.get("mode"),
                "state": sample.get("state"),
                "alarm": sample.get("alarm"),
                "temp_c": sample.get("temp_c"),
                "trigger_count": len(triggers),
                "triggers": triggers,
                "pre_window_s": float(PUMP_DIAG_PRE_S),
                "post_window_s": float(PUMP_DIAG_POST_S),
            }
            _PUMP_DIAG_PENDING[ev_id] = {
                "event": event,
                "samples": list(pre_samples),
                "end_ts": float(sample_ts) + float(PUMP_DIAG_POST_S),
            }

            # prevent unlimited pending growth in pathological cases
            if len(_PUMP_DIAG_PENDING) > 12:
                oldest = sorted(_PUMP_DIAG_PENDING.items(), key=lambda kv: float(kv[1].get("end_ts", 0.0)))[:4]
                for ev_id_old, _ in oldest:
                    pending_old = _PUMP_DIAG_PENDING.pop(ev_id_old, None)
                    if not pending_old:
                        continue
                    event_old = dict(pending_old.get("event") or {})
                    samples_old = list(pending_old.get("samples") or [])
                    event_old["sample_count"] = len(samples_old)
                    event_old["end_ts"] = float(sample_ts)
                    event_old["samples"] = samples_old
                    _PUMP_DIAG_EVENTS.append(event_old)

        _PUMP_DIAG_LAST_SAMPLE = sample

def _relay_event_append(ch: int, actual: int, snap: Optional[Dict[str, Any]], source: str = "poller") -> None:
    d = snap if isinstance(snap, dict) else {}
    ev = {
        "event": "relay_on" if int(actual) == 1 else "relay_off",
        "relay": int(ch),
        "actual": int(1 if actual else 0),
        "mode": str(d.get("mode") or "").strip().upper(),
        "state": str(d.get("state") or "").strip().upper(),
        "alarm": str(d.get("alarm") or "").strip().upper(),
        "temp_c": _cfg_num_float(d.get("temp_c"), None),
        "ts": time.time(),
        "source": str(source or "poller"),
    }
    try:
        _append_jsonl(RELAY_EVENTS_PATH, ev)
    except Exception:
        pass

def _relay_diag_tick(snap: Dict[str, Any], sample_ts: float, origin: str = "poller") -> None:
    global _RELAY_DIAG_LAST_SAMPLE
    curr = {}
    d = snap if isinstance(snap, dict) else {}
    for ch in range(1, 17):
        curr[ch] = _v1_to_int(d.get(f"r{ch}"))
    prev = _RELAY_DIAG_LAST_SAMPLE if isinstance(_RELAY_DIAG_LAST_SAMPLE, dict) else None
    if isinstance(prev, dict):
        for ch in range(1, 17):
            a0 = _v1_to_int(prev.get(ch))
            a1 = _v1_to_int(curr.get(ch))
            if a0 in (0, 1) and a1 in (0, 1) and a0 != a1:
                _relay_event_append(ch, a1, d, source=origin)
    _RELAY_DIAG_LAST_SAMPLE = curr

def _v1_status_poller():
    while True:
        global _STATUS_POLLER_HEARTBEAT_V1
        loop_t0 = _v1_time.monotonic()
        _STATUS_POLLER_HEARTBEAT_V1 = _v1_time.time()
        try:
            suspend_left = float(globals().get("_STM_WRITE_SUSPEND_UNTIL", 0.0)) - _v1_time.time()
        except Exception:
            suspend_left = 0.0
        if suspend_left > 0.0:
            _v1_time.sleep(min(0.25, max(0.05, suspend_left)))
            continue
        host = globals().get("STM_HOST", "192.168.50.2")
        port = int(globals().get("STM_PORT", 5000))

        try:
            raw_events = ""
            raw_feeder_events = ""
            raw = _v1_fetch_raw(host, port, timeout_s=6.5)
            data = _v1_parse_raw(raw)
            if PODAJNIK_STM_EVENTS_ENABLE:
                try:
                    try:
                        suspend_left = float(globals().get("_STM_WRITE_SUSPEND_UNTIL", 0.0)) - _v1_time.time()
                    except Exception:
                        suspend_left = 0.0
                    if suspend_left <= 0.0:
                        raw_events = _v1_fetch_raw(host, port, timeout_s=1.6, cmd=f"GETEV {int(PODAJNIK_GETEV_FETCH_LIMIT)}\r\n")
                        raw_feeder_events = _v1_fetch_raw(host, port, timeout_s=1.6, cmd=f"GETEVF {int(PODAJNIK_GETEV_FETCH_LIMIT)}\r\n")
                except Exception:
                    raw_events = ""
                    raw_feeder_events = ""
            try:
                _modbus_merge_into(data)
            except Exception:
                pass
            _apply_raw_sensor_rcs(data)
            _apply_live_th_visibility(data)
            now_ts = _v1_time.time()
            with _STATUS_LOCK_V1:
                prev = _STATUS_CACHE_V1.get("data")
            rebooted = _v1_reboot_detected(data, prev)
            if rebooted:
                _append_reboot_transition(prev, data, now_ts, "poller")
                _v1_clear_runtime_holds()
                prev = None
            _v1_hold_last_control_values(data, prev)
            _v1_hold_last_relay_values(data, prev)
            _v1_hold_last_pump_values(data, prev, now_ts)
            _v1_hold_last_sensor_values(data, prev, now_ts)
            if raw_events:
                _stm_append_all_events(raw_events, data, now_ts)
                _stm_append_reset_events(raw_events, data, now_ts)
            if raw_feeder_events:
                _podajnik_append_from_stm_events(raw_feeder_events, data, now_ts)
            elif raw_events:
                _podajnik_append_from_stm_events(raw_events, data, now_ts)
            _pump_diag_tick(data, now_ts, origin="poller")
            _relay_diag_tick(data, now_ts, origin="poller")
            _append_status_transition(prev, data, now_ts, "poller")
            try:
                runtime_audit_payload = _audit_runtime_setpoints_payload_from_status(data)
                if runtime_audit_payload:
                    _audit_setpoints_track_transition(
                        runtime_audit_payload,
                        event="setpoints_changed_stm",
                        path="STM",
                        method="POLL",
                        source="stm_poll",
                    )
            except Exception:
                pass
            with _STATUS_LOCK_V1:
                data["ok"] = True
                data["source"] = "stm"
                _STATUS_CACHE_V1["data"] = data
                _STATUS_CACHE_V1["ts"] = now_ts
                _STATUS_CACHE_V1["err"] = None
            _STATUS_POLLER_HEARTBEAT_V1 = now_ts
        except Exception as e:
            err_now = _v1_time.time()
            raw_events = ""
            raw_feeder_events = ""
            if PODAJNIK_STM_EVENTS_ENABLE:
                try:
                    try:
                        suspend_left = float(globals().get("_STM_WRITE_SUSPEND_UNTIL", 0.0)) - _v1_time.time()
                    except Exception:
                        suspend_left = 0.0
                    if suspend_left <= 0.0:
                        raw_events = _v1_fetch_raw(host, port, timeout_s=1.6, cmd=f"GETEV {int(PODAJNIK_GETEV_FETCH_LIMIT)}\r\n")
                        raw_feeder_events = _v1_fetch_raw(host, port, timeout_s=1.6, cmd=f"GETEVF {int(PODAJNIK_GETEV_FETCH_LIMIT)}\r\n")
                except Exception:
                    raw_events = ""
                    raw_feeder_events = ""
            data = _v1_base_status()
            data["ok"] = False
            data["source"] = "stm_error"
            data["error"] = str(e)
            data["ts"] = err_now
            with _STATUS_LOCK_V1:
                prev = _STATUS_CACHE_V1.get("data")
            if raw_events:
                snap = prev if isinstance(prev, dict) else _v1_base_status()
                try:
                    _stm_append_all_events(raw_events, snap, err_now)
                    _stm_append_reset_events(raw_events, snap, err_now)
                    if raw_feeder_events:
                        _podajnik_append_from_stm_events(raw_feeder_events, snap, err_now)
                    else:
                        _podajnik_append_from_stm_events(raw_events, snap, err_now)
                except Exception:
                    pass
            _append_status_transition(prev, data, err_now, "poller_error")
            with _STATUS_LOCK_V1:
                _STATUS_CACHE_V1["data"] = data
                _STATUS_CACHE_V1["ts"] = err_now
                _STATUS_CACHE_V1["err"] = str(e)
            _STATUS_POLLER_HEARTBEAT_V1 = err_now
        elapsed = _v1_time.monotonic() - loop_t0
        sleep_s = 0.18 if elapsed >= 2.0 else max(0.18, 2.0 - elapsed)
        _v1_time.sleep(sleep_s)

def _v1_ensure_poller():
    global _STATUS_POLLER_STARTED_V1, _STATUS_POLLER_THREAD_V1, _STATUS_POLLER_HEARTBEAT_V1, _BACKEND_ONLY_GUARD_STARTED_V1
    now_ts = _v1_time.time()
    poller_alive = bool(_STATUS_POLLER_THREAD_V1 and _STATUS_POLLER_THREAD_V1.is_alive())
    poller_stalled = bool(
        poller_alive and
        _STATUS_POLLER_HEARTBEAT_V1 > 0.0 and
        (now_ts - float(_STATUS_POLLER_HEARTBEAT_V1)) > float(_STATUS_POLLER_STALL_S)
    )
    if (not _STATUS_POLLER_STARTED_V1) or (not poller_alive) or poller_stalled:
        t = _v1_threading.Thread(target=_v1_status_poller, daemon=True, name="sure-status-poller-v1")
        t.start()
        _STATUS_POLLER_THREAD_V1 = t
        _STATUS_POLLER_STARTED_V1 = True
        _STATUS_POLLER_HEARTBEAT_V1 = now_ts
    if not _BACKEND_ONLY_GUARD_STARTED_V1:
        t2 = _v1_threading.Thread(target=_backend_only_guard_loop, daemon=True)
        t2.start()
        _BACKEND_ONLY_GUARD_STARTED_V1 = True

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
        o["source"] = "stm_error"
        o["error"] = f"no data yet; last_err={err or 'none'}"
        o["ts"] = now
        _inject_pump_intents(o)
        return o

    out = _v1_base_status()
    out.update(dict(data))
    age = max(0.0, now - (ts or now))
    stale = (age > 12.0) or (err is not None)

    if stale:
        host = globals().get("STM_HOST", "192.168.50.2")
        port = int(globals().get("STM_PORT", 5000))
        try:
            raw = _v1_fetch_raw(host, port, timeout_s=2.5)
            fresh = _v1_parse_raw(raw)
            try:
                _modbus_merge_into(fresh)
            except Exception:
                pass
            fresh_now = _v1_time.time()
            with _STATUS_LOCK_V1:
                prev = _STATUS_CACHE_V1.get("data")
            if _v1_reboot_detected(fresh, prev):
                _v1_clear_runtime_holds()
                prev = None
            _v1_hold_last_control_values(fresh, prev)
            _v1_hold_last_relay_values(fresh, prev)
            _v1_hold_last_pump_values(fresh, prev, fresh_now)
            _v1_hold_last_sensor_values(fresh, prev, fresh_now)
            _pump_diag_tick(fresh, fresh_now, origin="api_status_refresh")
            with _STATUS_LOCK_V1:
                fresh["ok"] = True
                fresh["source"] = "stm"
                _STATUS_CACHE_V1["data"] = fresh
                _STATUS_CACHE_V1["ts"] = fresh_now
                _STATUS_CACHE_V1["err"] = None
                data = dict(fresh)
                ts = fresh_now
                err = None
            out = _v1_base_status()
            out.update(dict(data))
            age = max(0.0, now - (ts or now))
            stale = False
        except Exception:
            pass

    src = str(out.get("source") or "")
    if stale or err is not None:
        out["ok"] = False
        if src == "stm" or not src:
            out["source"] = "stm_error"
    else:
        out["ok"] = (src == "stm")
    out["stale"] = bool(stale)
    out["stale_age_s"] = float(age)
    out["ts"] = now

    # UWAGA: nie zwracamy 'error' przy ok==True (UI ma czerwony stan)
    out.pop("error", None)
    if stale and err:
        out["warn"] = f"exc:{err}"
    else:
        out.pop("warn", None)

    if not out.get("source"):
        out["source"] = "stm" if not stale else "stm_error"

    # Ensure Modbus TH fields are present in API output even if cache was built without them.
    try:
        _modbus_merge_into(out)
    except Exception as _e:
        out["modbus_err"] = f"api_merge:{_e}"
    _apply_environment_sensor_aliases(out)
    _apply_raw_sensor_rcs(out)
    _apply_live_th_visibility(out)

    try:
        _append_history_mapping(out)
    except Exception:
        pass

    _inject_pump_intents(out)
    try:
        _pump_diag_tick(out, now, origin="api_status")
    except Exception:
        pass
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
    pts = _repair_history_zero_glitches_multi(load_history_range_merged(start_ts, now))

    # 2) fallback: jeśli dysk jeszcze pusty (np. świeży start), bierz RAM
    if not pts:
        pts = []

    total = len(pts)
    pts_ds, stride = downsample_points(pts, int(max_points))
    pts_ds = _repair_history_zero_glitches_multi(pts_ds)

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
            if k == "temp_c" or (isinstance(k, str) and (k.endswith("_c") or k.endswith("_rh_pct"))):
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
        for k in ALL_HUMIDITY_KEYS:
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


@app.get("/api/sensors/health")
def api_sensors_health(
    request: Request,
    hours: float = 24.0,
    max_issues: int = 240,
    _user: str = Depends(ui_auth),
):
    try:
        hours_f = float(hours)
    except Exception:
        hours_f = 24.0
    if hours_f <= 0:
        hours_f = 0.25
    hours_f = min(hours_f, 24.0 * 14.0)

    max_issues_i = max(10, min(int(max_issues), 2000))
    end_ts = time.time()
    start_ts = end_ts - hours_f * 3600.0
    reset_info = _sensor_health_get_reset_info()
    reset_ts = float(reset_info.get("ts") or 0.0)
    effective_start_ts = start_ts
    if reset_ts > effective_start_ts and reset_ts < end_ts:
        effective_start_ts = reset_ts

    points = _sensor_health_normalize_points(load_history_range_merged(effective_start_ts, end_ts))
    snap = _sensor_health_live_point(_analysis_live_status_snapshot())
    if snap is not None:
        snap_ts = float(snap.get("ts") or end_ts)
        if snap_ts >= effective_start_ts and (not points or snap_ts > float(points[-1].get("ts") or 0.0)):
            points.append(snap)
            points = _sensor_health_normalize_points(points)

    analyzed = _sensor_health_analyze(points, effective_start_ts, end_ts, max_issues_i)
    payload = {
        "ok": True,
        "hours": hours_f,
        "start_ts": start_ts,
        "effective_start_ts": effective_start_ts,
        "end_ts": end_ts,
        "points": len(points),
        "reset_ts": reset_ts if reset_ts > 0 else None,
        "reset_user": str(reset_info.get("user") or "") or None,
        "sensors": analyzed["sensors"],
        "issues": analyzed["issues"],
    }
    resp = JSONResponse(payload)
    _ui_auth_maybe_attach_cookie(request, resp, _user)
    return resp


@app.post("/api/sensors/health/reset")
def api_sensors_health_reset(
    request: Request,
    _user: str = Depends(ui_auth),
):
    payload = _sensor_health_set_reset_info(time.time(), _user)
    resp = JSONResponse({
        "ok": True,
        "reset_ts": float(payload.get("ts") or 0.0),
        "reset_user": str(payload.get("user") or ""),
    })
    _ui_auth_maybe_attach_cookie(request, resp, _user)
    return resp

def _load_audit_entries(start_ts: float, end_ts: float, limit: int) -> List[dict]:
    max_items = max(1, min(int(limit), 1000))
    items: Deque[dict] = deque(maxlen=max_items)
    path = Path(SETPOINTS_AUDIT_PATH)
    for item in _iter_jsonl_items_filtered(path, start_ts, end_ts) or ():
        items.append(_audit_normalize_entry(item))
    out = list(items)
    out.reverse()
    return out


_ANALYSIS_TIMELINE_CACHE_TTL_S = 6.0
_ANALYSIS_TIMELINE_CACHE_MAX_ITEMS = 12
_ANALYSIS_TIMELINE_CACHE_LOCK = threading.Lock()
_ANALYSIS_TIMELINE_CACHE: Dict[Tuple[Any, ...], Tuple[float, Dict[str, Any]]] = {}
_ANALYSIS_SETPOINT_INDEX_CACHE_LOCK = threading.Lock()
_ANALYSIS_SETPOINT_INDEX_CACHE: Dict[str, Any] = {
    "path": "",
    "mtime_ns": 0,
    "size": 0,
    "items": [],
}

def _analysis_timeline_cache_key(
    hours_f: float,
    start_ts: Optional[float],
    end_ts: Optional[float],
    max_points: int,
    max_events: int,
    max_audit: int,
    max_target_events: int,
    max_status_events: int,
    include_raw_events: int,
) -> Tuple[Any, ...]:
    def _norm_ts(v: Optional[float]) -> Optional[float]:
        if v is None:
            return None
        try:
            return round(float(v), 3)
        except Exception:
            return None

    return (
        round(float(hours_f), 3),
        _norm_ts(start_ts),
        _norm_ts(end_ts),
        int(max_points),
        int(max_events),
        int(max_audit),
        int(max_target_events),
        int(max_status_events),
        1 if int(include_raw_events) == 1 else 0,
    )

def _analysis_timeline_cache_get(key: Tuple[Any, ...]) -> Optional[Dict[str, Any]]:
    now = time.time()
    with _ANALYSIS_TIMELINE_CACHE_LOCK:
        entry = _ANALYSIS_TIMELINE_CACHE.get(key)
        if not entry:
            return None
        ts_cached, payload = entry
        if (now - float(ts_cached)) > float(_ANALYSIS_TIMELINE_CACHE_TTL_S):
            _ANALYSIS_TIMELINE_CACHE.pop(key, None)
            return None
        return payload

def _analysis_timeline_cache_put(key: Tuple[Any, ...], payload: Dict[str, Any]) -> None:
    now = time.time()
    with _ANALYSIS_TIMELINE_CACHE_LOCK:
        _ANALYSIS_TIMELINE_CACHE[key] = (now, payload)
        if len(_ANALYSIS_TIMELINE_CACHE) > int(_ANALYSIS_TIMELINE_CACHE_MAX_ITEMS):
            oldest = sorted(
                _ANALYSIS_TIMELINE_CACHE.items(),
                key=lambda item: float(item[1][0]),
            )[: max(1, len(_ANALYSIS_TIMELINE_CACHE) - int(_ANALYSIS_TIMELINE_CACHE_MAX_ITEMS))]
            for old_key, _ in oldest:
                _ANALYSIS_TIMELINE_CACHE.pop(old_key, None)

_ANALYSIS_STATUS_CONTROL_WINDOW_S = 12.0
_ANALYSIS_STATUS_CONTROL_LOOKBACK_S = 20.0
_ANALYSIS_STATUS_MODE_LABELS = {
    "OFF": "Wyłączony",
    "AUTO": "Auto",
    "MANUAL": "Ręczny",
}
_ANALYSIS_STATUS_STATE_LABELS = {
    "OFF": "Wyłączony",
    "IGN_PURGE": "Przedmuch rozpalania",
    "IGNITION": "Rozpalanie",
    "RETRY_PURGE": "Przedmuch ponowny",
    "WARMUP": "Dogrzewanie",
    "HOLD": "Podtrzymanie",
    "BURNOUT": "Wygaszanie",
    "ALARM": "Alarm",
}


def _analysis_status_mode(snap: Any) -> str:
    if not isinstance(snap, dict):
        return ""
    return str(snap.get("mode") or snap.get("MODE") or "").strip().upper()


def _analysis_status_state(snap: Any) -> str:
    if not isinstance(snap, dict):
        return ""
    return str(snap.get("state") or snap.get("STATE") or "").strip().upper()


def _analysis_status_alarm(snap: Any) -> str:
    if not isinstance(snap, dict):
        return ""
    return str(snap.get("alarm") or snap.get("ALARM") or "").strip().upper()


def _analysis_status_mode_label(v: Any) -> str:
    raw = str(v or "").strip().upper()
    if not raw:
        return "-"
    return _ANALYSIS_STATUS_MODE_LABELS.get(raw, raw)


def _analysis_status_state_label(v: Any) -> str:
    raw = str(v or "").strip().upper()
    if not raw:
        return "-"
    return _ANALYSIS_STATUS_STATE_LABELS.get(raw, raw)


def _analysis_status_alarm_label(v: Any) -> str:
    raw = str(v or "").strip().upper()
    if raw in ("", "NONE", "OK"):
        return "Brak"
    return raw


def _analysis_status_is_alarm_clear(v: Any) -> bool:
    return str(v or "").strip().upper() in ("", "NONE", "OK")


def _analysis_control_action(entry: Any) -> Optional[Dict[str, Any]]:
    if not isinstance(entry, dict):
        return None
    path = str(entry.get("path") or "").strip()
    body = entry.get("body_json") if isinstance(entry.get("body_json"), dict) else {}
    if path == "/api/boiler/start":
        return {"code": "start", "label": "Włączenie pieca", "path": path}
    if path == "/api/boiler/stop":
        return {"code": "stop", "label": "Wyłączenie pieca", "path": path}
    if path == "/api/boiler/alarm_reset":
        return {"code": "alarm_reset", "label": "Kasowanie alarmu", "path": path}
    if path == "/api/boiler/manual_on":
        return {"code": "manual_on", "label": "Tryb ręczny", "path": path}
    if path in ("/api/boiler/manual_off", "/api/boiler/manual_exit"):
        return {"code": "manual_exit", "label": "Powrót do auto", "path": path}
    if path != "/api/control/boiler":
        return None
    action = str(body.get("action") or "").strip().lower()
    if action == "start":
        return {"code": "start", "label": "Włączenie pieca", "path": path}
    if action == "stop":
        return {"code": "stop", "label": "Wyłączenie pieca", "path": path}
    if action in ("alarm_reset", "alarm-clear", "alarm_clear"):
        return {"code": "alarm_reset", "label": "Kasowanie alarmu", "path": path}
    if action == "mode":
        mode = str(body.get("mode") or "").strip().upper()
        if mode == "MANUAL":
            return {"code": "manual_on", "label": "Tryb ręczny", "path": path}
        if mode == "AUTO":
            return {"code": "mode_auto", "label": "Tryb auto", "path": path}
        if mode == "OFF":
            return {"code": "mode_off", "label": "Tryb wyłączony", "path": path}
    return None


def _analysis_load_control_requests(start_ts: float, end_ts: float, limit: int) -> List[dict]:
    max_items = max(1, min(int(limit), 4000))
    items: Deque[dict] = deque(maxlen=max_items)
    load_start = max(0.0, float(start_ts) - float(_ANALYSIS_STATUS_CONTROL_LOOKBACK_S))
    for raw in _iter_jsonl_items_filtered(CONTROL_AUDIT_PATH, load_start, end_ts) or ():
        if not isinstance(raw, dict):
            continue
        if str(raw.get("event") or "").strip().lower() != "control_request":
            continue
        action = _analysis_control_action(raw)
        if not action:
            continue
        ts = _cfg_num_float(raw.get("ts"), None)
        if ts is None:
            continue
        status_code = _cfg_num_int(raw.get("status_code"), None)
        if status_code is not None and status_code >= 400:
            continue
        user = str(raw.get("auth_user") or "").strip()
        items.append({
            "ts": float(ts),
            "actor": user or "Operator",
            "auth_user": user,
            "client_ip": str(raw.get("client_ip") or "").strip(),
            "status_code": status_code,
            "path": action.get("path"),
            "action_code": action.get("code"),
            "action_label": action.get("label"),
            "before": raw.get("before") if isinstance(raw.get("before"), dict) else {},
            "after": raw.get("after") if isinstance(raw.get("after"), dict) else {},
        })
    return list(items)


def _analysis_transition_summary(before: Any, after: Any) -> Optional[Dict[str, Any]]:
    before_d = before if isinstance(before, dict) else {}
    after_d = after if isinstance(after, dict) else {}

    b_mode = _analysis_status_mode(before_d)
    a_mode = _analysis_status_mode(after_d)
    b_state = _analysis_status_state(before_d)
    a_state = _analysis_status_state(after_d)
    b_alarm = _analysis_status_alarm(before_d)
    a_alarm = _analysis_status_alarm(after_d)

    mode_changed = b_mode != a_mode
    state_changed = b_state != a_state
    alarm_changed = b_alarm != a_alarm

    if not (mode_changed or state_changed or alarm_changed):
        return None

    kind = "status_change"
    title = "Zmiana statusu"
    if state_changed and b_state == "OFF" and a_state not in ("", "OFF"):
        kind = "start"
        title = "Piec włączony"
    elif state_changed and a_state == "OFF" and b_state not in ("", "OFF"):
        kind = "stop"
        title = "Piec wyłączony"
    elif alarm_changed and (not _analysis_status_is_alarm_clear(b_alarm)) and _analysis_status_is_alarm_clear(a_alarm):
        kind = "alarm_reset"
        title = "Alarm skasowany"
    elif alarm_changed and not _analysis_status_is_alarm_clear(a_alarm):
        kind = "alarm_change"
        title = f"Alarm: {_analysis_status_alarm_label(a_alarm)}"
    elif mode_changed:
        kind = "mode_change"
        title = f"Tryb: {_analysis_status_mode_label(b_mode)} -> {_analysis_status_mode_label(a_mode)}"
    elif state_changed:
        kind = "state_change"
        title = f"Stan: {_analysis_status_state_label(b_state)} -> {_analysis_status_state_label(a_state)}"

    detail_parts: List[str] = []
    if mode_changed:
        detail_parts.append(f"tryb {_analysis_status_mode_label(b_mode)} -> {_analysis_status_mode_label(a_mode)}")
    if state_changed:
        detail_parts.append(f"stan {_analysis_status_state_label(b_state)} -> {_analysis_status_state_label(a_state)}")
    if alarm_changed:
        detail_parts.append(f"alarm {_analysis_status_alarm_label(b_alarm)} -> {_analysis_status_alarm_label(a_alarm)}")

    reason = str(after_d.get("st_last_reason") or after_d.get("ST_LAST_REASON") or "").strip().lower()
    if reason:
        detail_parts.append(f"powód {reason}")
    block = str(after_d.get("start_block_reason") or after_d.get("START_BLOCK_REASON") or "").strip().lower()
    if block:
        detail_parts.append(f"blokada {block}")

    return {
        "kind": kind,
        "title": title,
        "detail": " / ".join(detail_parts) if detail_parts else "-",
        "before_mode": b_mode or None,
        "after_mode": a_mode or None,
        "before_state": b_state or None,
        "after_state": a_state or None,
        "before_alarm": b_alarm or None,
        "after_alarm": a_alarm or None,
    }


def _analysis_control_matches_transition(ctrl: Dict[str, Any], before: Any, after: Any) -> bool:
    code = str(ctrl.get("action_code") or "").strip().lower()
    if not code:
        return False
    b_mode = _analysis_status_mode(before)
    a_mode = _analysis_status_mode(after)
    b_state = _analysis_status_state(before)
    a_state = _analysis_status_state(after)
    b_alarm = _analysis_status_alarm(before)
    a_alarm = _analysis_status_alarm(after)

    if code == "start":
        return ((b_state == "OFF") and (a_state not in ("", "OFF"))) or ((b_mode == "OFF") and (a_mode in ("AUTO", "MANUAL")))
    if code in ("stop", "mode_off"):
        return ((a_state == "OFF") and (b_state not in ("", "OFF"))) or ((a_mode == "OFF") and (b_mode != "OFF"))
    if code == "manual_on":
        return (a_mode == "MANUAL") and (b_mode != "MANUAL")
    if code in ("manual_exit", "mode_auto"):
        return (a_mode == "AUTO") and (b_mode != "AUTO")
    if code == "alarm_reset":
        return (not _analysis_status_is_alarm_clear(b_alarm)) and _analysis_status_is_alarm_clear(a_alarm)
    return False


def _load_status_events(start_ts: float, end_ts: float, limit: int) -> List[dict]:
    max_items = max(1, min(int(limit), 1000))
    items: Deque[dict] = deque(maxlen=max_items)
    control_items = _analysis_load_control_requests(start_ts, end_ts, max_items * 4)
    matched_ctrl: Set[int] = set()

    for raw in _iter_jsonl_items_filtered(STATUS_TRANSITIONS_PATH, start_ts, end_ts) or ():
        if not isinstance(raw, dict):
            continue
        if str(raw.get("event") or "").strip().lower() != "status_transition":
            continue
        ts = _cfg_num_float(raw.get("ts"), None)
        if ts is None:
            continue
        before = raw.get("before") if isinstance(raw.get("before"), dict) else {}
        after = raw.get("after") if isinstance(raw.get("after"), dict) else {}
        summary = _analysis_transition_summary(before, after)
        if not summary:
            continue

        actor = "Sterownik"
        actor_source = "automatic"
        request_label = None
        request_path = None

        for idx, ctrl in enumerate(control_items):
            if idx in matched_ctrl:
                continue
            ctrl_ts = _cfg_num_float(ctrl.get("ts"), None)
            if ctrl_ts is None or ctrl_ts > ts:
                continue
            if (float(ts) - float(ctrl_ts)) > float(_ANALYSIS_STATUS_CONTROL_WINDOW_S):
                continue
            if not _analysis_control_matches_transition(ctrl, before, after):
                continue
            matched_ctrl.add(idx)
            actor = str(ctrl.get("actor") or "").strip() or "Operator"
            actor_source = "control_request"
            request_label = str(ctrl.get("action_label") or "").strip() or None
            request_path = str(ctrl.get("path") or "").strip() or None
            break

        items.append({
            "ts": float(ts),
            "title": str(summary.get("title") or "Zmiana statusu"),
            "detail": str(summary.get("detail") or "-"),
            "kind": str(summary.get("kind") or "status_change"),
            "actor": actor,
            "actor_source": actor_source,
            "origin": str(raw.get("origin") or "").strip() or "poller",
            "request_label": request_label,
            "request_path": request_path,
            "changed_keys": list(raw.get("changed_keys") or []),
            "before_mode": summary.get("before_mode"),
            "after_mode": summary.get("after_mode"),
            "before_state": summary.get("before_state"),
            "after_state": summary.get("after_state"),
            "before_alarm": summary.get("before_alarm"),
            "after_alarm": summary.get("after_alarm"),
        })

    out = list(items)
    out.reverse()
    return out


def _load_target_events(start_ts: float, end_ts: float, limit: int) -> List[dict]:
    max_items = max(1, min(int(limit), 1000))
    items: Deque[dict] = deque(maxlen=max_items)
    path = Path(SETPOINTS_AUDIT_PATH)
    for raw in _iter_jsonl_items_filtered(path, start_ts, end_ts) or ():
        item = _audit_normalize_entry(raw if isinstance(raw, dict) else {})
        ch = (item.get("changes") or {}).get("temp_target_c")
        if not isinstance(ch, dict):
            continue
        items.append({
            "ts": _cfg_num_float(item.get("ts"), None),
            "old_c": _cfg_num_float(ch.get("old"), None),
            "new_c": _cfg_num_float(ch.get("new"), None),
            "source_text": _audit_target_source_text(item),
            "path": str(item.get("path") or ""),
            "event": str(item.get("event") or ""),
            "method": str(item.get("method") or ""),
            "changed_keys": list(item.get("changed_keys") or []),
            "profile_old": _cfg_norm_profile(((item.get("changes") or {}).get("profile_active") or {}).get("old"), ""),
            "profile_new": _cfg_norm_profile(((item.get("changes") or {}).get("profile_active") or {}).get("new"), ""),
            "schedule_enabled_old": _cfg_num_int(((item.get("changes") or {}).get("schedule_enabled") or {}).get("old"), None),
            "schedule_enabled_new": _cfg_num_int(((item.get("changes") or {}).get("schedule_enabled") or {}).get("new"), None),
        })
    out = list(items)
    out.reverse()
    return out


def _sensor_health_value_ok(v: Any) -> bool:
    if v is None:
        return False
    try:
        return math.isfinite(float(v))
    except Exception:
        return False


def _sensor_health_point_state(point: Mapping[str, Any], spec: Mapping[str, Any]) -> str:
    keys = tuple(spec.get("keys") or ())
    if not keys:
        return "good"
    good_count = sum(1 for key in keys if _sensor_health_value_ok(point.get(key)))
    if good_count >= len(keys):
        return "good"
    if good_count <= 0:
        return "missing"
    return "partial"


def _sensor_health_live_point(snap: Optional[Dict[str, Any]]) -> Optional[Dict[str, Any]]:
    if not isinstance(snap, dict):
        return None
    try:
        ts = float(snap.get("ts") or time.time())
    except Exception:
        ts = time.time()
    point: Dict[str, Any] = {"ts": ts}
    for key in ALL_TEMP_KEYS:
        point[key] = snap.get(key)
    for key in ALL_HUMIDITY_KEYS:
        point[key] = snap.get(key)
    return point


def _sensor_health_normalize_points(points: List[Dict[str, Any]]) -> List[Dict[str, Any]]:
    ordered: List[Dict[str, Any]] = []
    by_ts: Dict[float, Dict[str, Any]] = {}
    for raw in points or []:
        if not isinstance(raw, dict):
            continue
        try:
            ts = float(raw.get("ts"))
        except Exception:
            continue
        sample: Dict[str, Any] = {"ts": ts}
        for key in ALL_TEMP_KEYS:
            sample[key] = raw.get(key)
        for key in ALL_HUMIDITY_KEYS:
            sample[key] = raw.get(key)
        by_ts[ts] = sample
    for ts in sorted(by_ts.keys()):
        ordered.append(by_ts[ts])
    return ordered


def _sensor_health_analyze(points: List[Dict[str, Any]],
                           start_ts: float,
                           end_ts: float,
                           max_issues: int) -> Dict[str, Any]:
    issues: List[Dict[str, Any]] = []
    summaries: List[Dict[str, Any]] = []

    for spec in SENSOR_HEALTH_SPECS:
        sensor_id = str(spec.get("id") or "").strip()
        label = str(spec.get("label") or sensor_id)
        keys = list(spec.get("keys") or ())
        total_samples = 0
        good_samples = 0
        bad_samples = 0
        issue_count = 0
        total_bad_duration_s = 0.0
        max_bad_duration_s = 0.0
        last_good_ts: Optional[float] = None
        last_bad_ts: Optional[float] = None
        last_issue: Optional[Dict[str, Any]] = None
        active_issue: Optional[Dict[str, Any]] = None

        for point in points:
            ts = float(point.get("ts") or 0.0)
            state = _sensor_health_point_state(point, spec)
            if state == "good":
                total_samples += 1
                good_samples += 1
                last_good_ts = ts
                if active_issue is not None:
                    active_issue["end_ts"] = ts
                    active_issue["duration_s"] = max(0.0, float(ts - active_issue["start_ts"]))
                    active_issue["open"] = False
                    issues.append(active_issue)
                    issue_count += 1
                    total_bad_duration_s += float(active_issue["duration_s"])
                    max_bad_duration_s = max(max_bad_duration_s, float(active_issue["duration_s"]))
                    last_issue = dict(active_issue)
                    active_issue = None
                continue

            total_samples += 1
            bad_samples += 1
            last_bad_ts = ts
            if active_issue is None:
                active_issue = {
                    "sensor_id": sensor_id,
                    "sensor_label": label,
                    "kind": state,
                    "start_ts": ts,
                    "end_ts": end_ts,
                    "duration_s": 0.0,
                    "open": True,
                    "samples_bad": 1,
                    "keys": keys,
                }
            elif str(active_issue.get("kind")) != state:
                active_issue["end_ts"] = ts
                active_issue["duration_s"] = max(0.0, float(ts - active_issue["start_ts"]))
                active_issue["open"] = False
                issues.append(active_issue)
                issue_count += 1
                total_bad_duration_s += float(active_issue["duration_s"])
                max_bad_duration_s = max(max_bad_duration_s, float(active_issue["duration_s"]))
                last_issue = dict(active_issue)
                active_issue = {
                    "sensor_id": sensor_id,
                    "sensor_label": label,
                    "kind": state,
                    "start_ts": ts,
                    "end_ts": end_ts,
                    "duration_s": 0.0,
                    "open": True,
                    "samples_bad": 1,
                    "keys": keys,
                }
            else:
                active_issue["samples_bad"] = int(active_issue.get("samples_bad") or 0) + 1

        if active_issue is not None:
            active_issue["end_ts"] = end_ts
            active_issue["duration_s"] = max(0.0, float(end_ts - active_issue["start_ts"]))
            active_issue["open"] = True
            issues.append(active_issue)
            issue_count += 1
            total_bad_duration_s += float(active_issue["duration_s"])
            max_bad_duration_s = max(max_bad_duration_s, float(active_issue["duration_s"]))
            last_issue = dict(active_issue)

        good_pct = (100.0 * good_samples / total_samples) if total_samples > 0 else None
        bad_pct = (100.0 * bad_samples / total_samples) if total_samples > 0 else None
        summaries.append({
            "id": sensor_id,
            "label": label,
            "keys": keys,
            "samples_total": total_samples,
            "good_samples": good_samples,
            "bad_samples": bad_samples,
            "good_pct": round(good_pct, 1) if good_pct is not None else None,
            "bad_pct": round(bad_pct, 1) if bad_pct is not None else None,
            "issue_count": issue_count,
            "current_bad": bool(active_issue is not None),
            "last_good_ts": last_good_ts,
            "last_bad_ts": last_bad_ts,
            "max_bad_duration_s": round(max_bad_duration_s, 1),
            "total_bad_duration_s": round(total_bad_duration_s, 1),
            "last_issue_start_ts": last_issue.get("start_ts") if isinstance(last_issue, dict) else None,
            "last_issue_end_ts": last_issue.get("end_ts") if isinstance(last_issue, dict) else None,
            "last_issue_duration_s": last_issue.get("duration_s") if isinstance(last_issue, dict) else None,
            "last_issue_kind": last_issue.get("kind") if isinstance(last_issue, dict) else None,
        })

    issues.sort(key=lambda item: (float(item.get("start_ts") or 0.0), float(item.get("end_ts") or 0.0)), reverse=True)
    if max_issues > 0:
        issues = issues[:max_issues]
    summaries.sort(key=lambda item: (
        0 if item.get("current_bad") else 1,
        -(float(item.get("last_bad_ts") or 0.0)),
        -(float(item.get("bad_pct") or 0.0)),
        str(item.get("label") or "")
    ))
    return {
        "sensors": summaries,
        "issues": issues,
    }

def _load_podajnik_events(start_ts: float, end_ts: float, limit: int) -> List[dict]:
    max_items = max(1, min(int(limit), 5000))
    items: Deque[dict] = deque(maxlen=max_items)
    path = Path(PODAJNIK_EVENTS_PATH)
    for item in _iter_jsonl_items_filtered(path, start_ts, end_ts) or ():
        items.append(item)
    out = list(items)

    def _analysis_setpoint_snapshots_all() -> List[Tuple[float, Dict[str, Any]]]:
        path_i = Path(SETPOINTS_AUDIT_PATH)
        cache_key = {"path": str(path_i), "mtime_ns": 0, "size": 0}
        try:
            st = path_i.stat()
            cache_key["mtime_ns"] = int(getattr(st, "st_mtime_ns", int(st.st_mtime * 1_000_000_000)))
            cache_key["size"] = int(st.st_size)
        except Exception:
            return []

        with _ANALYSIS_SETPOINT_INDEX_CACHE_LOCK:
            if (
                _ANALYSIS_SETPOINT_INDEX_CACHE.get("path") == cache_key["path"] and
                int(_ANALYSIS_SETPOINT_INDEX_CACHE.get("mtime_ns") or 0) == cache_key["mtime_ns"] and
                int(_ANALYSIS_SETPOINT_INDEX_CACHE.get("size") or 0) == cache_key["size"]
            ):
                cached = _ANALYSIS_SETPOINT_INDEX_CACHE.get("items") or []
                return list(cached)

        snaps: List[Tuple[float, Dict[str, Any]]] = []
        for raw in _iter_jsonl_items(path_i) or ():
            ts_i = _cfg_num_float(raw.get("ts"), None)
            if ts_i is None:
                continue
            snap = _audit_setpoints_snapshot(raw.get("new") or {})
            if not snap:
                continue
            snaps.append((float(ts_i), snap))
        snaps.sort(key=lambda item: item[0])

        with _ANALYSIS_SETPOINT_INDEX_CACHE_LOCK:
            _ANALYSIS_SETPOINT_INDEX_CACHE.update({
                "path": cache_key["path"],
                "mtime_ns": cache_key["mtime_ns"],
                "size": cache_key["size"],
                "items": list(snaps),
            })
        return snaps

    def _rebuild_setpoints_index(end_ts_i: float) -> List[Tuple[float, Dict[str, Any]]]:
        snaps = [
            (float(ts_i), dict(snap))
            for ts_i, snap in (_analysis_setpoint_snapshots_all() or [])
            if float(ts_i) <= float(end_ts_i)
        ]
        current_snap = _audit_setpoints_snapshot(_setpoints_payload_now())
        if current_snap:
            if snaps:
                last_ts_i, last_snap = snaps[-1]
                if last_snap != current_snap:
                    snaps.append((float(end_ts_i), current_snap))
            else:
                snaps.append((float(end_ts_i), current_snap))
        return snaps

    def _rebuild_setpoints_for_ts(ts_i: float, indexed: List[Tuple[float, Dict[str, Any]]]) -> Dict[str, Any]:
        chosen: Dict[str, Any] = {}
        for snap_ts, snap in indexed:
            if float(snap_ts) <= float(ts_i):
                chosen = snap
            else:
                break
        return dict(chosen)

    def _rebuild_cycle_runtime_from_setpoints(snap: Dict[str, Any]) -> Dict[str, Any]:
        return {
            "feed_on_work_s": _cfg_num_float(snap.get("feed_on_work_s"), None),
            "feed_off_work_s": _cfg_num_float(snap.get("feed_off_work_s"), None),
            "feed_on_hold_s": _cfg_num_float(snap.get("feed_on_hold_s"), None),
            "feed_off_hold_s": _cfg_num_float(snap.get("feed_off_hold_s"), None),
        }

    def _live_exact_rebuild(start_after_ts: float, end_ts_i: float) -> List[Dict[str, Any]]:
        # Fetch recent GETEV directly from STM for the newest tail, so durations
        # can use stm_ts_ms instead of wall-clock relay sampling.
        if float(end_ts_i) < (time.time() - 1800.0):
            return []
        try:
            host = globals().get("STM_HOST", "192.168.50.2")
            port = int(globals().get("STM_PORT", 5000))
            raw_status = _v1_fetch_raw(host, port, timeout_s=2.5)
            snap = _v1_parse_raw(raw_status)
            raw_events = _v1_fetch_raw(host, port, timeout_s=1.6, cmd=f"GETEVF {int(PODAJNIK_GETEV_FETCH_LIMIT)}\r\n")
        except Exception:
            return []

        raw_kv = _podajnik_raw_kv(str(raw_status or ""))
        status_ts_ms = _cfg_num_int(raw_kv.get("TS_MS"), None)
        status_seq = _cfg_num_int(raw_kv.get("SEQ"), None)
        sample_ts = time.time()
        cycle = {
            "feed_on_work_s": _cfg_num_float(raw_kv.get("FEED_ON_WORK_S"), None),
            "feed_off_work_s": _cfg_num_float(raw_kv.get("FEED_OFF_WORK_S"), None),
            "feed_on_hold_s": _cfg_num_float(raw_kv.get("FEED_ON_HOLD_S"), None),
            "feed_off_hold_s": _cfg_num_float(raw_kv.get("FEED_OFF_HOLD_S"), None),
        }
        setpoints = _audit_setpoints_snapshot(_setpoints_payload_now())
        out_live: List[Dict[str, Any]] = []

        for ev in _podajnik_parse_stm_events(raw_events):
            name = str(ev.get("name") or "").strip().lower()
            if name not in ("feeder_on", "feeder_off"):
                continue
            ev_ts_ms = _cfg_num_int(ev.get("ts_ms"), None)
            if ev_ts_ms is None:
                continue
            if status_ts_ms is not None and ev_ts_ms <= status_ts_ms:
                ts = float(sample_ts) - ((float(status_ts_ms) - float(ev_ts_ms)) / 1000.0)
            else:
                ts = float(sample_ts)
            if ts < float(start_after_ts) or ts > float(end_ts_i):
                continue
            temp10 = _cfg_num_int(ev.get("v2"), None)
            temp_c = None if temp10 is None or temp10 <= -30000 else (float(temp10) / 10.0)
            state_v = _cfg_num_int(ev.get("v1"), None)
            state_name = _podajnik_state_name_from_v(state_v, str((snap or {}).get("state") or ""))
            actual = 1 if name == "feeder_on" else 0
            out_live.append({
                "seq": None,
                "ts": float(ts),
                "iso_utc": datetime.utcfromtimestamp(float(ts)).isoformat(timespec="milliseconds") + "Z",
                "event": "podajnik_on" if actual == 1 else "podajnik_off",
                "edge": "on" if actual == 1 else "off",
                "actual": int(actual),
                "relay_ch": int(PODAJNIK_RELAY_CH),
                "bootstrap": 0,
                "source": "stm_event",
                "mode": str((snap or {}).get("mode") or ""),
                "state": state_name,
                "state_v": state_v,
                "alarm": str((snap or {}).get("alarm") or ""),
                "temp_c": temp_c if temp_c is not None else _cfg_num_float((snap or {}).get("temp_c"), None),
                "sp_target_c": _cfg_num_float((snap or {}).get("sp_target_c"), None),
                "sp_max_c": _cfg_num_float((snap or {}).get("sp_max_c"), None),
                "fan": _cfg_num_int((snap or {}).get("fan"), None),
                "cfg_rev": _cfg_num_int((snap or {}).get("cfg_rev"), _cfg_num_int(raw_kv.get("CFG_REV"), None)),
                "proto": _cfg_num_int((snap or {}).get("proto"), None),
                "raw_seq": status_seq,
                "raw_ts_ms": status_ts_ms,
                "stm_ts_ms": ev_ts_ms,
                "cycle_runtime": cycle,
                "setpoints": setpoints,
            })

        out_live.sort(key=lambda item: float(_cfg_num_float(item.get("ts"), 0.0) or 0.0))
        dedup: Dict[str, Dict[str, Any]] = {}
        for item in out_live:
            key = f"{item.get('stm_ts_ms')}:{item.get('event')}:{item.get('state_v')}"
            dedup[key] = item
        return list(dedup.values())

    # Fallback: if podajnik_events got stale, rebuild missing tail from relay R1
    # transitions recorded by the poller. First prefer exact STM feeder events
    # (with stm_ts_ms), and only then use relay transitions as an approximation.
    last_ts = None
    if out:
        last_ts = _cfg_num_float(out[-1].get("ts"), None)
    rebuild_start_ts = start_ts if last_ts is None else min(end_ts, max(start_ts, float(last_ts) + 0.001))
    if rebuild_start_ts < end_ts:
        setpoint_snaps = _rebuild_setpoints_index(end_ts)
        stm_path = Path(STM_EVENTS_PATH)
        for item in _iter_jsonl_items_filtered(stm_path, rebuild_start_ts, end_ts) or ():
            name = str(item.get("event") or "").strip().lower()
            if name not in ("feeder_on", "feeder_off"):
                continue
            ts = _cfg_num_float(item.get("ts"), None)
            if ts is None:
                continue
            actual = 1 if name == "feeder_on" else 0
            snap = _rebuild_setpoints_for_ts(float(ts), setpoint_snaps)
            temp10 = _cfg_num_int(item.get("temp10"), None)
            temp_c = None if temp10 is None or temp10 <= -30000 else (float(temp10) / 10.0)
            out.append({
                "seq": None,
                "ts": float(ts),
                "iso_utc": item.get("iso_utc") or (datetime.utcfromtimestamp(float(ts)).isoformat(timespec="milliseconds") + "Z"),
                "event": "podajnik_on" if actual == 1 else "podajnik_off",
                "edge": "on" if actual == 1 else "off",
                "actual": int(actual),
                "relay_ch": int(PODAJNIK_RELAY_CH),
                "bootstrap": 0,
                "source": "stm_event",
                "mode": str(item.get("mode") or ""),
                "state": str(item.get("state_name") or item.get("state") or ""),
                "state_v": _cfg_num_int(item.get("state_v"), None),
                "alarm": str(item.get("alarm") or ""),
                "temp_c": temp_c if temp_c is not None else _cfg_num_float(item.get("temp_c"), None),
                "sp_target_c": _cfg_num_float(snap.get("temp_target_c"), None),
                "sp_max_c": _cfg_num_float(snap.get("temp_boiler_max_c"), None),
                "fan": None,
                "cfg_rev": None,
                "proto": None,
                "raw_seq": _cfg_num_int(item.get("raw_seq"), None),
                "raw_ts_ms": _cfg_num_int(item.get("raw_ts_ms"), None),
                "stm_ts_ms": _cfg_num_int(item.get("stm_ts_ms"), None),
                "cycle_runtime": _rebuild_cycle_runtime_from_setpoints(snap),
                "setpoints": snap,
            })

    out.sort(key=lambda x: float(_cfg_num_float(x.get("ts"), 0.0) or 0.0))

    last_ts = None
    if out:
        last_ts = _cfg_num_float(out[-1].get("ts"), None)
    rebuild_start_ts = start_ts if last_ts is None else min(end_ts, max(start_ts, float(last_ts) + 0.001))
    if rebuild_start_ts < end_ts:
        out.extend(_live_exact_rebuild(rebuild_start_ts, end_ts))

    out.sort(key=lambda x: float(_cfg_num_float(x.get("ts"), 0.0) or 0.0))

    last_ts = None
    if out:
        last_ts = _cfg_num_float(out[-1].get("ts"), None)
    rebuild_start_ts = start_ts if last_ts is None else min(end_ts, max(start_ts, float(last_ts) + 0.001))
    if rebuild_start_ts < end_ts:
        relay_path = Path(RELAY_EVENTS_PATH)
        for item in _iter_jsonl_items_filtered(relay_path, rebuild_start_ts, end_ts) or ():
            if _cfg_num_int(item.get("relay"), None) != int(PODAJNIK_RELAY_CH):
                continue
            name = str(item.get("event") or "").strip().lower()
            if name not in ("relay_on", "relay_off"):
                continue
            ts = _cfg_num_float(item.get("ts"), None)
            if ts is None:
                continue
            actual = 1 if name == "relay_on" else 0
            snap = _rebuild_setpoints_for_ts(float(ts), setpoint_snaps)
            out.append({
                "seq": None,
                "ts": float(ts),
                "iso_utc": item.get("iso_utc") or (datetime.utcfromtimestamp(float(ts)).isoformat(timespec="milliseconds") + "Z"),
                "event": "podajnik_on" if actual == 1 else "podajnik_off",
                "edge": "on" if actual == 1 else "off",
                "actual": int(actual),
                "relay_ch": int(PODAJNIK_RELAY_CH),
                "bootstrap": 0,
                "source": "relay_rebuild",
                "mode": str(item.get("mode") or ""),
                "state": str(item.get("state") or ""),
                "alarm": str(item.get("alarm") or ""),
                "temp_c": _cfg_num_float(item.get("temp_c"), None),
                "cycle_runtime": _rebuild_cycle_runtime_from_setpoints(snap),
                "setpoints": snap,
            })

    out.sort(key=lambda x: float(_cfg_num_float(x.get("ts"), 0.0) or 0.0))
    return out[-max_items:]

def _load_pump_events(start_ts: float, end_ts: float, limit: int) -> List[dict]:
    max_items = max(1, min(int(limit), 8000))
    items: Deque[dict] = deque(maxlen=max_items)
    path = Path(PUMP_EVENTS_PATH)
    carry_in: Dict[str, dict] = {}
    for item in _iter_jsonl_items(path) or ():
        ts = _cfg_num_float(item.get("ts"), None)
        if ts is None:
            continue
        name = str(item.get("event") or "").strip().lower()
        if name not in ("pump_on", "pump_off"):
            continue
        pump = str(item.get("pump") or "").strip().lower()
        if not pump:
            continue
        if float(ts) < float(start_ts):
            carry_in[pump] = item
            continue
        if float(ts) > float(end_ts):
            continue
        items.append(item)
    out = list(carry_in.values()) + list(items)
    out.sort(key=lambda x: float(_cfg_num_float(x.get("ts"), 0.0) or 0.0))
    return out[-max_items:]

def _podajnik_exact_duration_s(start_ev: dict, end_ev: dict) -> Optional[float]:
    if not isinstance(start_ev, dict) or not isinstance(end_ev, dict):
        return None
    if str(start_ev.get("source") or "") != "stm_event":
        return None
    if str(end_ev.get("source") or "") != "stm_event":
        return None

    start_ms = _cfg_num_int(start_ev.get("stm_ts_ms"), None)
    end_ms = _cfg_num_int(end_ev.get("stm_ts_ms"), None)
    if start_ms is None or end_ms is None:
        return None
    if end_ms < start_ms:
        return None

    delta_ms = int(end_ms) - int(start_ms)
    if delta_ms < 0 or delta_ms > 600000:
        return None
    return round(float(delta_ms) / 1000.0, 3)

def _podajnik_exact_gap_s(prev_off_ev: dict, start_ev: dict) -> Optional[float]:
    if not isinstance(prev_off_ev, dict) or not isinstance(start_ev, dict):
        return None
    if str(prev_off_ev.get("source") or "") != "stm_event":
        return None
    if str(start_ev.get("source") or "") != "stm_event":
        return None

    prev_off_ms = _cfg_num_int(prev_off_ev.get("stm_ts_ms"), None)
    start_ms = _cfg_num_int(start_ev.get("stm_ts_ms"), None)
    if prev_off_ms is None or start_ms is None:
        return None
    if start_ms < prev_off_ms:
        return None

    delta_ms = int(start_ms) - int(prev_off_ms)
    if delta_ms < 0 or delta_ms > 86400000:
        return None
    return round(float(delta_ms) / 1000.0, 3)

def _podajnik_interval_cycle_cfg(start_ev: dict) -> Dict[str, Any]:
    ev = start_ev if isinstance(start_ev, dict) else {}
    runtime = ev.get("cycle_runtime") if isinstance(ev.get("cycle_runtime"), dict) else {}
    setpoints = ev.get("setpoints") if isinstance(ev.get("setpoints"), dict) else {}
    state = str(ev.get("state") or "").strip().upper()

    normal_on_s: Optional[float] = None
    normal_off_s: Optional[float] = None
    if state == "WARMUP":
        normal_on_s = _cfg_num_float(runtime.get("feed_on_work_s"), _cfg_num_float(setpoints.get("feed_on_work_s"), None))
        normal_off_s = _cfg_num_float(runtime.get("feed_off_work_s"), _cfg_num_float(setpoints.get("feed_off_work_s"), None))
    elif state == "HOLD":
        normal_on_s = _cfg_num_float(runtime.get("feed_on_hold_s"), _cfg_num_float(setpoints.get("feed_on_hold_s"), None))
        normal_off_s = _cfg_num_float(runtime.get("feed_off_hold_s"), _cfg_num_float(setpoints.get("feed_off_hold_s"), None))

    return {
        "state": state,
        "normal_on_s": normal_on_s,
        "normal_off_s": normal_off_s,
        "afterburner_enabled": bool(_cfg_num_int(setpoints.get("afterburner_enabled"), 0) or 0),
        "afterburner_on_s": _cfg_num_float(setpoints.get("afterburner_feed_on_s"), None),
        "afterburner_hold_tc_delta_c": _cfg_num_float(setpoints.get("afterburner_hold_tc_delta_c"), None),
        "afterburner_min_off_s": _cfg_num_float(setpoints.get("afterburner_min_off_s"), None),
    }

def _podajnik_classify_interval(start_ev: dict, interval: dict) -> Dict[str, Any]:
    cfg = _podajnik_interval_cycle_cfg(start_ev)
    state = str(cfg.get("state") or "").strip().upper()
    duration_s = _cfg_num_float((interval or {}).get("duration_s"), None)
    pause_s = _cfg_num_float((interval or {}).get("pause_from_prev_cycle_off_s"), None)
    if pause_s is None:
        pause_s = _cfg_num_float((interval or {}).get("pause_from_prev_off_s"), None)
    normal_on_s = _cfg_num_float(cfg.get("normal_on_s"), None)
    normal_off_s = _cfg_num_float(cfg.get("normal_off_s"), None)
    ab_on_s = _cfg_num_float(cfg.get("afterburner_on_s"), None)
    ab_hold_delta_c = _cfg_num_float(cfg.get("afterburner_hold_tc_delta_c"), None)
    ab_min_off_s = _cfg_num_float(cfg.get("afterburner_min_off_s"), None)
    ab_enabled = bool(cfg.get("afterburner_enabled"))

    kind = "other"
    label = "Inny"
    tol_s = 1.25

    if state in ("IGN_PURGE", "IGNITION", "RETRY_PURGE"):
        kind = "ignition"
        label = "Rozpalanie"
    elif state in ("WARMUP", "HOLD"):
        kind = "normal_cycle"
        label = "Zwykly cykl"
        ab_allowed = ab_enabled and (
            state == "WARMUP" or (state == "HOLD" and ab_hold_delta_c is not None and float(ab_hold_delta_c) > 0.0)
        )
        if ab_allowed:
            normal_like_duration = False
            if duration_s is not None and normal_on_s is not None:
                normal_tol_s = max(tol_s, float(normal_on_s) * 0.2)
                normal_like_duration = abs(float(duration_s) - float(normal_on_s)) <= normal_tol_s

            early_start = False
            if pause_s is not None and normal_off_s is not None:
                normal_off_v = float(normal_off_s)
                trigger_pause_s = max(0.0, normal_off_v - max(4.0, tol_s))
                if ab_min_off_s is not None and 0.0 <= float(ab_min_off_s) < normal_off_v:
                    trigger_pause_s = min(
                        trigger_pause_s,
                        (normal_off_v + float(ab_min_off_s)) / 2.0
                    )
                early_start = float(pause_s) <= trigger_pause_s

            ab_like_duration = False
            if duration_s is not None and ab_on_s is not None:
                ab_tol_s = max(tol_s, float(ab_on_s) * 0.2)
                ab_like_duration = abs(float(duration_s) - float(ab_on_s)) <= ab_tol_s
                if normal_like_duration:
                    ab_like_duration = False

            if ab_like_duration or (early_start and not normal_like_duration):
                kind = "afterburner"
                label = "Afterburner"
                if duration_s is not None and ab_on_s is not None and float(duration_s) > (float(ab_on_s) + tol_s):
                    kind = "afterburner_cycle"
                    label = "Afterburner + cykl"
    elif state == "BURNOUT":
        kind = "burnout"
        label = "Wygaszanie"
    elif state == "ALARM":
        kind = "alarm"
        label = "Alarm"
    elif state == "OFF":
        kind = "off"
        label = "Wylaczony"

    return {
        "cycle_kind": kind,
        "cycle_label": label,
        "expected_on_s": normal_on_s,
        "expected_off_s": normal_off_s,
        "afterburner_on_s": ab_on_s,
        "afterburner_enabled": 1 if ab_enabled else 0,
    }

def _podajnik_snap_to_expected(measured_s: Any, expected_s: Any, abs_tol_s: float) -> Optional[float]:
    measured = _cfg_num_float(measured_s, None)
    expected = _cfg_num_float(expected_s, None)
    if measured is None or expected is None:
        return None
    if expected < 0.0:
        return None
    if abs(float(measured) - float(expected)) > float(abs_tol_s):
        return None
    return round(float(expected), 3)

def _podajnik_normalize_interval_timing(interval: dict) -> dict:
    if not isinstance(interval, dict):
        return interval

    duration_s = _cfg_num_float(interval.get("duration_s"), None)
    duration_source = str(interval.get("duration_source") or "")
    cycle_kind = str(interval.get("cycle_kind") or "").strip().lower()

    if duration_s is not None and duration_source == "wall_ts":
        expected_on_s = None
        if cycle_kind == "normal_cycle":
            expected_on_s = interval.get("expected_on_s")
        elif cycle_kind == "afterburner":
            expected_on_s = interval.get("afterburner_on_s")

        snapped_duration_s = _podajnik_snap_to_expected(duration_s, expected_on_s, 1.35)
        if snapped_duration_s is not None:
            interval["duration_wall_s"] = round(float(duration_s), 3)
            interval["duration_s"] = snapped_duration_s
            interval["duration_source"] = "cfg_runtime_snap"

    cycle_pause_s = _cfg_num_float(interval.get("pause_from_prev_cycle_off_s"), None)
    cycle_pause_source = str(interval.get("cycle_pause_source") or "")
    expected_off_s = interval.get("expected_off_s")
    if cycle_pause_s is not None and cycle_pause_source == "wall_ts":
        snapped_cycle_pause_s = _podajnik_snap_to_expected(cycle_pause_s, expected_off_s, 3.0)
        if snapped_cycle_pause_s is not None:
            interval["pause_from_prev_cycle_off_wall_s"] = round(float(cycle_pause_s), 3)
            interval["pause_from_prev_cycle_off_s"] = snapped_cycle_pause_s
            interval["cycle_pause_source"] = "cfg_runtime_snap"

    pause_s = _cfg_num_float(interval.get("pause_from_prev_off_s"), None)
    pause_source = str(interval.get("pause_source") or "")
    if pause_s is not None and pause_source == "wall_ts":
        snapped_pause_s = _podajnik_snap_to_expected(pause_s, expected_off_s, 3.0)
        if snapped_pause_s is not None:
            interval["pause_from_prev_off_wall_s"] = round(float(pause_s), 3)
            interval["pause_from_prev_off_s"] = snapped_pause_s
            interval["pause_source"] = "cfg_runtime_snap"

    return interval

def _build_podajnik_intervals(events: List[dict], end_ts: float) -> List[dict]:
    out: List[dict] = []
    active: Optional[dict] = None
    last_off_event: Optional[dict] = None
    last_off_ts: Optional[float] = None
    last_non_ab_off_event: Optional[dict] = None
    last_non_ab_off_ts: Optional[float] = None
    for ev in events or []:
        if not isinstance(ev, dict):
            continue
        ts = _cfg_num_float(ev.get("ts"), None)
        if ts is None:
            continue
        name = str(ev.get("event") or "").strip().lower()
        if name == "podajnik_on":
            gap_s = None
            gap_source = None
            cycle_gap_s = None
            cycle_gap_source = None
            exact_gap_s = _podajnik_exact_gap_s(last_off_event, ev)
            if exact_gap_s is not None:
                gap_s = float(exact_gap_s)
                gap_source = "stm_ts_ms"
            elif last_off_ts is not None and float(ts) >= float(last_off_ts):
                gap_s = round(float(ts) - float(last_off_ts), 3)
                gap_source = "wall_ts"
            exact_cycle_gap_s = _podajnik_exact_gap_s(last_non_ab_off_event, ev)
            if exact_cycle_gap_s is not None:
                cycle_gap_s = float(exact_cycle_gap_s)
                cycle_gap_source = "stm_ts_ms"
            elif last_non_ab_off_ts is not None and float(ts) >= float(last_non_ab_off_ts):
                cycle_gap_s = round(float(ts) - float(last_non_ab_off_ts), 3)
                cycle_gap_source = "wall_ts"
            active = {
                "start_event": ev,
                "start_ts": float(ts),
                "end_ts": None,
                "duration_s": None,
                "pause_from_prev_off_s": gap_s,
                "pause_source": gap_source,
                "pause_from_prev_cycle_off_s": cycle_gap_s,
                "cycle_pause_source": cycle_gap_source,
                "mode": ev.get("mode"),
                "state": ev.get("state"),
                "alarm": ev.get("alarm"),
                "temp_on_c": _cfg_num_float(ev.get("temp_c"), None),
                "temp_off_c": None,
                "sp_target_c": _cfg_num_float(ev.get("sp_target_c"), None),
                "sp_max_c": _cfg_num_float(ev.get("sp_max_c"), None),
                "cfg_rev": _cfg_num_int(ev.get("cfg_rev"), None),
                "setpoints": ev.get("setpoints") if isinstance(ev.get("setpoints"), dict) else {},
            }
            continue
        if name == "podajnik_off" and active:
            start_ts_i = _cfg_num_float(active.get("start_ts"), None)
            if start_ts_i is None:
                active = None
                continue
            end_ts_i = float(ts)
            if end_ts_i < start_ts_i:
                active = None
                continue
            exact_duration_s = _podajnik_exact_duration_s(active.get("start_event"), ev)
            if exact_duration_s is not None:
                active["end_ts"] = start_ts_i + float(exact_duration_s)
                active["duration_s"] = float(exact_duration_s)
                active["duration_source"] = "stm_ts_ms"
            else:
                active["end_ts"] = end_ts_i
                active["duration_s"] = round(end_ts_i - start_ts_i, 3)
                active["duration_source"] = "wall_ts"
            active["temp_off_c"] = _cfg_num_float(ev.get("temp_c"), None)
            active.update(_podajnik_classify_interval(active.get("start_event"), active))
            _podajnik_normalize_interval_timing(active)
            active.pop("start_event", None)
            out.append(dict(active))
            if str(active.get("cycle_kind") or "") != "afterburner":
                last_non_ab_off_event = ev
                last_non_ab_off_ts = _cfg_num_float(active.get("end_ts"), end_ts_i)
            last_off_event = ev
            last_off_ts = _cfg_num_float(active.get("end_ts"), end_ts_i)
            active = None
    if active:
        start_ts_i = _cfg_num_float(active.get("start_ts"), None)
        if start_ts_i is not None and end_ts >= start_ts_i:
            active["end_ts"] = float(end_ts)
            active["duration_s"] = round(float(end_ts) - float(start_ts_i), 3)
            active["duration_source"] = "open_interval"
            active.update(_podajnik_classify_interval(active.get("start_event"), active))
            _podajnik_normalize_interval_timing(active)
            active.pop("start_event", None)
            out.append(dict(active))
    return out

def _build_pump_intervals(events: List[dict], start_ts: float, end_ts: float) -> List[dict]:
    out: List[dict] = []
    active_by_pump: Dict[str, Dict[str, Any]] = {}
    last_off_by_pump: Dict[str, float] = {}
    for ev in events or []:
        if not isinstance(ev, dict):
            continue
        ts = _cfg_num_float(ev.get("ts"), None)
        if ts is None:
            continue
        pump = str(ev.get("pump") or "").strip().lower()
        if not pump:
            continue
        name = str(ev.get("event") or "").strip().lower()
        if name == "pump_on":
            gap_s = None
            prev_off_ts = _cfg_num_float(last_off_by_pump.get(pump), None)
            if prev_off_ts is not None and float(ts) >= float(prev_off_ts):
                gap_s = round(float(ts) - float(prev_off_ts), 3)
            active_by_pump[pump] = {
                "pump": pump,
                "pump_label": str(ev.get("pump_label") or PUMP_ANALYSIS_LABELS.get(pump, pump)),
                "start_ts": float(ts),
                "end_ts": None,
                "duration_s": None,
                "pause_from_prev_off_s": gap_s,
                "intent_on": _cfg_num_int(ev.get("intent"), None),
                "actual_on": _cfg_num_int(ev.get("actual"), None),
                "reason_on": str(ev.get("reason") or "").strip().lower() or "unknown",
                "reason_off": None,
                "mode": ev.get("mode"),
                "state": ev.get("state"),
                "alarm": ev.get("alarm"),
                "temp_on_c": _cfg_num_float(ev.get("temp_c"), None),
                "temp_off_c": None,
                "relay_ch": _cfg_num_int(ev.get("relay_ch"), None),
                "source": ev.get("source"),
            }
            continue
        if name == "pump_off":
            active = active_by_pump.get(pump)
            if not active:
                active = {
                    "pump": pump,
                    "pump_label": str(ev.get("pump_label") or PUMP_ANALYSIS_LABELS.get(pump, pump)),
                    "start_ts": float(start_ts),
                    "start_ts_effective": float(start_ts),
                    "end_ts": None,
                    "duration_s": None,
                    "pause_from_prev_off_s": None,
                    "intent_on": 1,
                    "actual_on": 1,
                    "reason_on": "before_range",
                    "reason_off": None,
                    "mode": ev.get("mode"),
                    "state": ev.get("state"),
                    "alarm": ev.get("alarm"),
                    "temp_on_c": None,
                    "temp_off_c": None,
                    "relay_ch": _cfg_num_int(ev.get("relay_ch"), None),
                    "source": ev.get("source"),
                    "is_open": False,
                    "starts_before_range": True,
                    "duration_clipped": True,
                }
            else:
                active["starts_before_range"] = False
                active["duration_clipped"] = False
            start_ts_i = _cfg_num_float(active.get("start_ts"), None)
            if start_ts_i is None or float(ts) < float(start_ts_i):
                active_by_pump.pop(pump, None)
                last_off_by_pump[pump] = float(ts)
                continue
            active["end_ts"] = float(ts)
            active["end_ts_effective"] = float(ts)
            active["duration_s"] = round(float(ts) - float(start_ts_i), 3)
            active["is_open"] = False
            active["reason_off"] = str(ev.get("reason") or "").strip().lower() or "unknown"
            active["temp_off_c"] = _cfg_num_float(ev.get("temp_c"), None)
            active["actual_off"] = _cfg_num_int(ev.get("actual"), None)
            out.append(dict(active))
            active_by_pump.pop(pump, None)
            last_off_by_pump[pump] = float(ts)
    for pump, active in list(active_by_pump.items()):
        start_ts_i = _cfg_num_float(active.get("start_ts"), None)
        if start_ts_i is None or end_ts < start_ts_i:
            continue
        active.setdefault("starts_before_range", False)
        active.setdefault("duration_clipped", False)
        active["end_ts"] = None
        active["end_ts_effective"] = float(end_ts)
        active["duration_s"] = round(float(end_ts) - float(start_ts_i), 3)
        active["reason_off"] = None
        active["is_open"] = True
        out.append(dict(active))
    out.sort(key=lambda x: (_cfg_num_float(x.get("start_ts"), 0.0) or 0.0, str(x.get("pump") or "")))
    return out

def _load_flame_events(start_ts: float, end_ts: float, limit: int) -> List[dict]:
    max_items = max(1, min(int(limit), 8000))
    items: Deque[dict] = deque(maxlen=max_items)
    path = Path(STM_EVENTS_PATH)
    carry: Optional[dict] = None
    for item in _iter_jsonl_items(path) or ():
        name = str(item.get("event") or "").strip().lower()
        if name not in ("flame_sensor_on", "flame_sensor_off"):
            continue
        ts = _cfg_num_float(item.get("ts"), None)
        if ts is None:
            continue
        if float(ts) < float(start_ts):
            carry = item
            continue
        if float(ts) > float(end_ts):
            continue
        items.append(item)
    out: List[dict] = []
    if isinstance(carry, dict):
        out.append(carry)
    out.extend(list(items))
    out.sort(key=lambda x: float(_cfg_num_float(x.get("ts"), 0.0) or 0.0))
    return out[-max_items:]

def _build_flame_intervals(events: List[dict], start_ts: float, end_ts: float) -> List[dict]:
    out: List[dict] = []
    active: Optional[Dict[str, Any]] = None
    last_off_ts: Optional[float] = None
    for ev in events or []:
        if not isinstance(ev, dict):
            continue
        ts = _cfg_num_float(ev.get("ts"), None)
        if ts is None:
            continue
        name = str(ev.get("event") or "").strip().lower()
        if name == "flame_sensor_on":
            gap_s = None
            if last_off_ts is not None and float(ts) >= float(last_off_ts):
                gap_s = round(float(ts) - float(last_off_ts), 3)
            if active is None:
                starts_before = float(ts) < float(start_ts)
                active = {
                    "start_ts": float(ts),
                    "start_ts_effective": float(start_ts if starts_before else ts),
                    "end_ts": None,
                    "end_ts_effective": None,
                    "duration_s": None,
                    "pause_from_prev_off_s": gap_s,
                    "source": ev.get("source"),
                    "mode": ev.get("mode"),
                    "state": ev.get("state"),
                    "alarm": ev.get("alarm"),
                    "temp_c": _cfg_num_float(ev.get("temp_c"), None),
                    "starts_before_range": starts_before,
                    "duration_clipped": bool(starts_before),
                    "is_open": True,
                }
            continue
        if name != "flame_sensor_off":
            continue
        if active is None:
            last_off_ts = float(ts)
            continue
        start_eff = _cfg_num_float(active.get("start_ts_effective"), None)
        if start_eff is None:
            start_eff = float(start_ts)
        end_eff = min(float(ts), float(end_ts))
        if end_eff < float(start_eff):
            active = None
            last_off_ts = float(ts)
            continue
        active["end_ts"] = float(ts)
        active["end_ts_effective"] = float(end_eff)
        active["duration_s"] = round(float(end_eff) - float(start_eff), 3)
        active["duration_clipped"] = bool(active.get("duration_clipped")) or (float(ts) > float(end_ts))
        active["is_open"] = False
        out.append(dict(active))
        active = None
        last_off_ts = float(ts)
    if active is not None:
        start_eff = _cfg_num_float(active.get("start_ts_effective"), None)
        if start_eff is None:
            start_eff = float(start_ts)
        if float(end_ts) >= float(start_eff):
            active["end_ts"] = None
            active["end_ts_effective"] = float(end_ts)
            active["duration_s"] = round(float(end_ts) - float(start_eff), 3)
            active["is_open"] = True
            out.append(dict(active))
    out.sort(key=lambda x: float(_cfg_num_float(x.get("start_ts_effective"), 0.0) or 0.0))
    return out


def _build_flame_intervals_from_history(start_ts: float, end_ts: float) -> List[dict]:
    try:
        sample_s = float(SAMPLE_PERIOD_S or 2.0)
    except Exception:
        sample_s = 2.0
    history_start = max(0.0, float(start_ts) - max(10.0, sample_s * 3.0))
    pts = _repair_history_zero_glitches_multi(load_history_range_merged(history_start, end_ts))
    if not pts:
        return []
    out: List[dict] = []
    active: Optional[Dict[str, Any]] = None
    last_off_ts: Optional[float] = None
    for p in pts:
        if not isinstance(p, dict):
            continue
        ts = _cfg_num_float(p.get("ts"), None)
        if ts is None:
            continue
        try:
            flame_valid = int(p.get("flame_sensor_valid")) if p.get("flame_sensor_valid") is not None else 0
        except Exception:
            flame_valid = 0
        try:
            flame_state = int(p.get("flame_sensor")) if p.get("flame_sensor") is not None else None
        except Exception:
            flame_state = None
        flame_on = flame_valid == 1 and flame_state == 1
        flame_off = flame_valid == 1 and flame_state == 0
        if flame_on:
            gap_s = None
            if last_off_ts is not None and float(ts) >= float(last_off_ts):
                gap_s = round(float(ts) - float(last_off_ts), 3)
            if active is None:
                starts_before = float(ts) < float(start_ts)
                active = {
                    "start_ts": float(ts),
                    "start_ts_effective": float(start_ts if starts_before else ts),
                    "end_ts": None,
                    "end_ts_effective": None,
                    "duration_s": None,
                    "pause_from_prev_off_s": gap_s,
                    "source": "history_rebuild",
                    "mode": None,
                    "state": None,
                    "alarm": None,
                    "temp_c": _cfg_num_float(p.get("temp_c"), None),
                    "starts_before_range": starts_before,
                    "duration_clipped": bool(starts_before),
                    "is_open": True,
                    "approximate": True,
                    "sample_period_s": sample_s,
                }
            continue
        if not flame_off and active is None:
            continue
        if active is None:
            last_off_ts = float(ts)
            continue
        start_eff = _cfg_num_float(active.get("start_ts_effective"), None)
        if start_eff is None:
            start_eff = float(start_ts)
        end_eff = min(float(ts), float(end_ts))
        if end_eff < float(start_eff):
            active = None
            last_off_ts = float(ts)
            continue
        active["end_ts"] = float(ts)
        active["end_ts_effective"] = float(end_eff)
        active["duration_s"] = round(float(end_eff) - float(start_eff), 3)
        active["duration_clipped"] = bool(active.get("duration_clipped")) or (float(ts) > float(end_ts))
        active["is_open"] = False
        out.append(dict(active))
        active = None
        last_off_ts = float(ts)
    if active is not None:
        start_eff = _cfg_num_float(active.get("start_ts_effective"), None)
        if start_eff is None:
            start_eff = float(start_ts)
        if float(end_ts) >= float(start_eff):
            active["end_ts"] = None
            active["end_ts_effective"] = float(end_ts)
            active["duration_s"] = round(float(end_ts) - float(start_eff), 3)
            active["duration_clipped"] = True
            active["is_open"] = True
            out.append(dict(active))
    out.sort(key=lambda x: float(_cfg_num_float(x.get("start_ts_effective"), 0.0) or 0.0))
    return out

def _reconcile_pump_intervals_with_live_status(
    intervals: List[dict],
    start_ts: float,
    end_ts: float,
    snap: Optional[Dict[str, Any]],
) -> List[dict]:
    out: List[dict] = list(intervals or [])
    d = snap if isinstance(snap, dict) else {}
    if not d:
        return out

    open_pumps: Set[str] = set()
    for it in out:
        if not isinstance(it, dict):
            continue
        pump = str(it.get("pump") or "").strip().lower()
        if not pump:
            continue
        if bool(it.get("is_open")) or _cfg_num_float(it.get("end_ts"), None) is None:
            open_pumps.add(pump)

    temp_c = _cfg_num_float(d.get("temp_c"), None)
    mode = d.get("mode")
    state = d.get("state")
    alarm = d.get("alarm")

    for pump in PUMP_INTENT_DEFAULTS.keys():
        if pump in open_pumps:
            continue
        actual = _cfg_num_int(d.get(f"pump_actual_{pump}"), None)
        if actual != 1:
            continue
        intent = _cfg_num_int(d.get(f"pump_intent_{pump}"), None)
        reason_on = str(d.get(f"pump_reason_{pump}") or "").strip().lower() or "current_status"
        if str(alarm or "").strip().upper() == "OVERHEAT" and reason_on in (
            "current_status",
            "unknown",
            "relay_on_with_intent_off",
            "live_status",
            "intent_on_applied",
        ):
            reason_on = "overheat_forced"
        out.append({
            "pump": pump,
            "pump_label": str(PUMP_ANALYSIS_LABELS.get(pump, pump)),
            # Live status confirms pump is ON, but without a recorded pump_on event
            # we must not invent a false earlier start inside the analyzed range.
            "start_ts": float(end_ts),
            "start_ts_effective": float(end_ts),
            "end_ts": None,
            "end_ts_effective": float(end_ts),
            "duration_s": 0.0,
            "pause_from_prev_off_s": None,
            "intent_on": intent,
            "actual_on": actual,
            "reason_on": reason_on,
            "reason_off": None,
            "mode": mode,
            "state": state,
            "alarm": alarm,
            "temp_on_c": temp_c,
            "temp_off_c": None,
            "relay_ch": _cfg_num_int(PUMP_KEY_TO_RL_CH.get(pump), None),
            "source": "live_status_missing_on_event",
            "start_unknown": True,
            "starts_before_range": False,
            "duration_clipped": False,
            "is_open": True,
        })

    out.sort(key=lambda x: (_cfg_num_float(x.get("start_ts"), 0.0) or 0.0, str(x.get("pump") or "")))
    return out


def _analysis_live_status_snapshot() -> Dict[str, Any]:
    now_ts = time.time()
    snap: Dict[str, Any] = {}
    cache_ts = 0.0
    cache_err = None
    try:
        with _STATUS_LOCK_V1:
            snap = dict(_STATUS_CACHE_V1.get("data") or {})
            cache_ts = float(_STATUS_CACHE_V1.get("ts") or 0.0)
            cache_err = _STATUS_CACHE_V1.get("err")
    except Exception:
        snap = {}
        cache_ts = 0.0
        cache_err = "cache_error"
    if snap and (cache_err is None) and ((now_ts - cache_ts) <= 3.0):
        return snap
    host = globals().get("STM_HOST", "192.168.50.2")
    port = int(globals().get("STM_PORT", 5000))
    try:
        raw = _v1_fetch_raw(host, port, timeout_s=2.5)
        fresh = _v1_parse_raw(raw)
        try:
            _modbus_merge_into(fresh)
        except Exception:
            pass
        fresh["ok"] = True
        fresh["source"] = "stm"
        return fresh
    except Exception:
        return snap


def _analysis_live_pumps(snap: Optional[Dict[str, Any]]) -> Dict[str, Any]:
    d = snap if isinstance(snap, dict) else {}
    items: List[dict] = []
    active_count = 0
    alarm_now = str(d.get("alarm") or "").strip().upper()
    for pump in PUMP_INTENT_DEFAULTS.keys():
        intent = _cfg_num_int(d.get(f"pump_intent_{pump}"), 0)
        actual = _cfg_num_int(d.get(f"pump_actual_{pump}"), 0)
        reason = str(d.get(f"pump_reason_{pump}") or "").strip().lower() or "unknown"
        if actual == 1 and alarm_now == "OVERHEAT" and reason in (
            "unknown",
            "relay_on_with_intent_off",
            "current_status",
            "live_status",
            "intent_on_applied",
        ):
            reason = "overheat_forced"
        if actual == 1:
            active_count += 1
        items.append({
            "pump": pump,
            "pump_label": str(PUMP_ANALYSIS_LABELS.get(pump, pump)),
            "intent": intent,
            "actual": actual,
            "reason": reason,
            "relay_ch": _cfg_num_int(PUMP_KEY_TO_RL_CH.get(pump), None),
        })
    return {
        "active_count": active_count,
        "items": items,
    }

def _analysis_points(
    hours_f: float,
    max_points: int,
    start_ts: Optional[float] = None,
    end_ts: Optional[float] = None,
) -> Dict[str, Any]:
    now = time.time()
    start_ts_f = _cfg_num_float(start_ts, None)
    end_ts_f = _cfg_num_float(end_ts, None)
    if start_ts_f is not None and end_ts_f is not None and end_ts_f > start_ts_f:
        start_ts = float(start_ts_f)
        end_ts = float(end_ts_f)
    else:
        end_ts = now
        start_ts = now - (hours_f * 3600.0)
    pts = _repair_history_zero_glitches_multi(load_history_range_merged(start_ts, end_ts))
    if not pts:
        pts = []
    total = len(pts)
    pts_ds, stride = downsample_points(pts, int(max_points))
    pts_ds = _repair_history_zero_glitches_multi(pts_ds)
    out_points: List[dict] = []
    for p in pts_ds:
        try:
            ts = float(p.get("ts", 0.0))
        except Exception:
            continue
        o = {"ts": ts}
        for k, v in p.items():
            if k == "ts":
                continue
            if k == "temp_c" or (isinstance(k, str) and (k.endswith("_c") or k.endswith("_rh_pct") or k in ("sp_target_c", "sp_max_c"))):
                if v is None:
                    continue
                try:
                    vv = float(v)
                except Exception:
                    continue
                o[k] = vv
            elif k == "fan":
                if v is None:
                    continue
                try:
                    o[k] = int(v)
                except Exception:
                    continue
            elif k == "vfd_freq_hz":
                if v is None:
                    continue
                try:
                    o[k] = float(v)
                except Exception:
                    continue
        try:
            flame_state = int(p.get("flame_sensor")) if p.get("flame_sensor") is not None else 0
        except Exception:
            flame_state = 0
        o["flame_sensor_pct"] = 100.0 if flame_state == 1 else 0.0
        if "temp_c" in o:
            out_points.append(o)
    return {
        "start_ts": start_ts,
        "end_ts": end_ts,
        "source": "disk" if total else "ram",
        "returned_points": len(out_points),
        "stride": stride,
        "sample_period_s": SAMPLE_PERIOD_S,
        "points": out_points,
    }

def _analysis_compact_podajnik_interval(interval: Any) -> Dict[str, Any]:
    src = interval if isinstance(interval, dict) else {}
    out: Dict[str, Any] = {}
    for key in (
        "start_ts",
        "end_ts",
        "duration_s",
        "pause_from_prev_off_s",
        "temp_on_c",
        "temp_off_c",
        "mode",
        "state",
        "cycle_kind",
        "cycle_label",
        "is_open",
        "starts_before_range",
        "duration_clipped",
    ):
        if key in src:
            out[key] = src.get(key)
    return out

def _analysis_compact_pump_interval(interval: Any) -> Dict[str, Any]:
    src = interval if isinstance(interval, dict) else {}
    out: Dict[str, Any] = {}
    for key in (
        "pump",
        "pump_label",
        "start_ts",
        "end_ts",
        "end_ts_effective",
        "duration_s",
        "pause_from_prev_off_s",
        "reason_on",
        "reason_off",
        "relay_ch",
        "is_open",
        "starts_before_range",
        "duration_clipped",
        "start_unknown",
    ):
        if key in src:
            out[key] = src.get(key)
    return out

def _analysis_compact_flame_interval(interval: Any) -> Dict[str, Any]:
    src = interval if isinstance(interval, dict) else {}
    out: Dict[str, Any] = {}
    for key in (
        "start_ts",
        "start_ts_effective",
        "end_ts",
        "end_ts_effective",
        "duration_s",
        "pause_from_prev_off_s",
        "source",
        "mode",
        "state",
        "alarm",
        "temp_c",
        "is_open",
        "starts_before_range",
        "duration_clipped",
        "approximate",
        "sample_period_s",
    ):
        if key in src:
            out[key] = src.get(key)
    return out

@app.get("/api/export/audit")
def api_export_audit(request: Request, days: int = 7, limit: int = 250, _user: str = Depends(ui_auth)):
    try:
        days_i = int(days)
    except Exception:
        days_i = 7
    if days_i not in (1, 7, 30):
        raise HTTPException(status_code=400, detail="Allowed ranges: 1, 7, 30 days.")

    try:
        limit_i = int(limit)
    except Exception:
        limit_i = 250
    limit_i = max(1, min(limit_i, 1000))

    now = time.time()
    start_ts = now - (days_i * 86400.0)
    items = _load_audit_entries(start_ts, now, limit_i)

    key_counts: Dict[str, int] = {}
    for item in items:
        for key in item.get("changed_keys") or []:
            key_counts[key] = int(key_counts.get(key, 0)) + 1
    top_keys = [
        {"key": key, "count": count}
        for key, count in sorted(key_counts.items(), key=lambda kv: (-kv[1], kv[0]))[:12]
    ]

    payload = {
        "ok": True,
        "days": days_i,
        "limit": limit_i,
        "start_ts": start_ts,
        "end_ts": now,
        "count": len(items),
        "summary": {
            "entry_count": len(items),
            "distinct_keys": len(key_counts),
            "top_keys": top_keys,
        },
        "items": items,
    }
    resp = JSONResponse(payload)
    _ui_auth_maybe_attach_cookie(request, resp, _user)
    return resp

@app.get("/api/analysis/timeline")
def api_analysis_timeline(
    request: Request,
    hours: float = 24.0,
    start_ts: Optional[float] = None,
    end_ts: Optional[float] = None,
    max_points: int = 3200,
    max_events: int = 1600,
    max_audit: int = 220,
    max_target_events: int = 240,
    max_status_events: int = 240,
    include_raw_events: int = 0,
    _user: str = Depends(ui_auth),
):
    try:
        hours_f = float(hours)
    except Exception:
        hours_f = 24.0
    if hours_f <= 0:
        hours_f = 0.25
    hours_f = min(hours_f, 24.0 * 30.0)

    max_points_i = max(200, min(int(max_points), 12000))
    max_events_i = max(0, min(int(max_events), 5000))
    max_audit_i = max(0, min(int(max_audit), 1000))
    max_target_events_i = max(0, min(int(max_target_events), 1000))
    max_status_events_i = max(0, min(int(max_status_events), 1000))
    want_raw_events = int(include_raw_events) == 1
    cache_key = _analysis_timeline_cache_key(
        hours_f,
        _cfg_num_float(start_ts, None),
        _cfg_num_float(end_ts, None),
        max_points_i,
        max_events_i,
        max_audit_i,
        max_target_events_i,
        max_status_events_i,
        1 if want_raw_events else 0,
    )
    cached_payload = _analysis_timeline_cache_get(cache_key)
    if cached_payload is not None:
        resp = JSONResponse(cached_payload)
        _ui_auth_maybe_attach_cookie(request, resp, _user)
        return resp

    hist = _analysis_points(hours_f, max_points_i, start_ts=start_ts, end_ts=end_ts)
    start_ts_f = float(hist.get("start_ts") or (time.time() - hours_f * 3600.0))
    end_ts_f = float(hist.get("end_ts") or time.time())
    snap = _analysis_live_status_snapshot()
    pod_events: List[dict] = []
    pod_intervals: List[dict] = []
    pump_events: List[dict] = []
    pump_intervals: List[dict] = []
    flame_events: List[dict] = []
    flame_intervals: List[dict] = []
    flame_interval_source = "none"
    audit_items: List[dict] = []
    target_events: List[dict] = []
    status_events: List[dict] = []

    if max_events_i > 0:
        pod_events = _load_podajnik_events(start_ts_f, end_ts_f, max_events_i)
        pod_intervals = _build_podajnik_intervals(pod_events, end_ts_f)
        pump_events = _load_pump_events(start_ts_f, end_ts_f, max_events_i)
        pump_intervals = _build_pump_intervals(pump_events, start_ts_f, end_ts_f)
        flame_events = _load_flame_events(start_ts_f, end_ts_f, max_events_i)
        flame_intervals = _build_flame_intervals(flame_events, start_ts_f, end_ts_f)
        flame_interval_source = "events"
        if not flame_intervals:
            flame_intervals = _build_flame_intervals_from_history(start_ts_f, end_ts_f)
            flame_interval_source = "history_rebuild" if flame_intervals else "none"
        pump_intervals = _reconcile_pump_intervals_with_live_status(pump_intervals, start_ts_f, end_ts_f, snap)

    if max_audit_i > 0:
        audit_items = _load_audit_entries(start_ts_f, end_ts_f, max_audit_i)
    if max_target_events_i > 0:
        target_events = _load_target_events(start_ts_f, end_ts_f, max_target_events_i)
    if max_status_events_i > 0:
        status_events = _load_status_events(start_ts_f, end_ts_f, max_status_events_i)
    pod_intervals_compact = [_analysis_compact_podajnik_interval(it) for it in (pod_intervals or [])]
    pump_intervals_compact = [_analysis_compact_pump_interval(it) for it in (pump_intervals or [])]
    flame_intervals_compact = [_analysis_compact_flame_interval(it) for it in (flame_intervals or [])]

    payload = {
        "ok": True,
        "hours": hours_f,
        "start_ts": start_ts_f,
        "end_ts": end_ts_f,
        "history": hist,
        "podajnik": {
            "event_count": len(pod_events),
            "interval_count": len(pod_intervals_compact),
            "events": pod_events if want_raw_events else [],
            "intervals": pod_intervals_compact,
        },
        "pompy": {
            "event_count": len(pump_events),
            "interval_count": len(pump_intervals_compact),
            "events": pump_events if want_raw_events else [],
            "intervals": pump_intervals_compact,
            "live": _analysis_live_pumps(snap),
        },
        "flame": {
            "event_count": len(flame_events),
            "interval_count": len(flame_intervals_compact),
            "source_mode": flame_interval_source,
            "events": flame_events if want_raw_events else [],
            "intervals": flame_intervals_compact,
        },
        "audit": {
            "count": len(audit_items),
            "items": audit_items,
        },
        "target_events": {
            "count": len(target_events),
            "items": target_events,
        },
        "status_events": {
            "count": len(status_events),
            "items": status_events,
        },
    }
    _analysis_timeline_cache_put(cache_key, payload)
    resp = JSONResponse(payload)
    _ui_auth_maybe_attach_cookie(request, resp, _user)
    return resp

@app.get("/api/export/data")
def api_export_data(request: Request, days: int = 1, _user: str = Depends(ui_auth)):
    try:
        days_i = int(days)
    except Exception:
        days_i = 1
    if days_i not in (1, 7, 30):
        raise HTTPException(status_code=400, detail="Allowed ranges: 1, 7, 30 days.")

    tmp_path, filename = _build_export_zip(days_i)
    resp = FileResponse(
        tmp_path,
        media_type="application/zip",
        filename=filename,
        background=BackgroundTask(lambda p=tmp_path: os.path.exists(p) and os.unlink(p)),
    )
    _ui_auth_maybe_attach_cookie(request, resp, _user)
    return resp


@app.get("/api/setpoints")
def get_setpoints():
    try:
        payload = _refresh_setpoints_from_stm()
    except Exception:
        payload = _setpoints_payload_now()
    return {"setpoints": payload, "updated_at": SETPOINTS_UPDATED_AT}

@app.post("/api/setpoints", dependencies=[Depends(ui_auth)])
def set_setpoints(payload: Dict[str, Any]):
    global SETPOINTS, SETPOINTS_UPDATED_AT, SETPOINTS_EXTRAS

    if not isinstance(payload, dict):
        raise HTTPException(status_code=400, detail="Expected JSON object.")

    current = _setpoints_payload_now()
    merged = dict(current)
    merged.update(payload)
    if "pump_unlock_temp_c" in payload:
        merged["pump_unlock_temp_c"] = payload.get("pump_unlock_temp_c")
        merged["pump_release_delta_c"] = payload.get("pump_unlock_temp_c")
    elif "pump_release_delta_c" in payload:
        merged["pump_unlock_temp_c"] = payload.get("pump_release_delta_c")
        merged["pump_release_delta_c"] = payload.get("pump_release_delta_c")

    # Preserve local-only fields before STM refresh, otherwise they bounce back.
    local_core_changed = False
    local_extras_changed = False
    local_core = SETPOINTS.model_dump()
    local_extras = dict(SETPOINTS_EXTRAS)
    for k in LOCAL_ONLY_SETPOINT_KEYS:
        if k not in merged:
            continue
        v_num = _cfg_num_float(merged.get(k), None)
        if v_num is None:
            raise HTTPException(status_code=400, detail=f"Invalid numeric value for '{k}'.")
        if k in local_core:
            if not _cfg_values_equal(v_num, local_core.get(k)):
                local_core[k] = float(v_num)
                local_core_changed = True
        else:
            if not _cfg_values_equal(v_num, local_extras.get(k)):
                local_extras[k] = float(v_num)
                local_extras_changed = True
    if local_core_changed:
        try:
            SETPOINTS = Setpoints(**local_core)
        except Exception as e:
            raise HTTPException(status_code=400, detail=f"Invalid setpoints payload: {e}")
    if local_extras_changed:
        SETPOINTS_EXTRAS = local_extras
    if local_core_changed or local_extras_changed:
        SETPOINTS_UPDATED_AT = time.time()

    delta: Dict[str, Any] = {}
    for k in STM_MUTABLE_KEYS:
        if k not in merged:
            continue
        if not _cfg_values_equal(merged.get(k), current.get(k)):
            delta[k] = merged.get(k)
    if delta:
        _validate_fan_settings_payload(delta)
        _apply_setpoints_to_stm(delta)
        _auto_save_cfg_after_setpoints(list(delta.keys()))

    try:
        out = _refresh_setpoints_from_stm(force=True)
        try:
            caps = _stm_detect_capabilities(force=False)
        except Exception:
            caps = {}
        if not bool(caps.get("cfg_fields")):
            core = SETPOINTS.model_dump()
            extras = dict(SETPOINTS_EXTRAS)
            fallback_keys = (
                "speed_cwu_enabled",
                "speed_cwu_fan_hz",
                "speed_cwu_ab_force",
                "speed_cwu_disable_on_target",
                "speed_cwu_auto_off_temp_lt_cwu",
                "pump_unlock_temp_c",
                "cwu_priority_enabled",
                "cwu_priority_temp_c",
                "burnout_spaliny_temp_c",
                "tunel_sprinkler_temp_c",
                "tunel_sprinkler_on_s",
                "feeder_shift_s",
                "flame_forces_feeder_shift",
                "profile_active",
                "profile_source",
                "schedule_enabled",
                "schedule_next_ts",
                "schedule_next_profile",
                "schedule_slots",
            )
            for k in fallback_keys:
                if k in merged:
                    if k in core:
                        core[k] = merged[k]
                    else:
                        extras[k] = merged[k]
                    out[k] = merged[k]
            SETPOINTS_EXTRAS = extras
            try:
                SETPOINTS = Setpoints(**core)
            except Exception:
                pass
            SETPOINTS_UPDATED_AT = time.time()
            out = _setpoints_payload_now()
        if not bool(caps.get("pi_fields")):
            core = SETPOINTS.model_dump()
            for k in PUMP_INTENT_DEFAULTS.keys():
                fld = f"pump_intent_{k}"
                if fld in merged:
                    core[fld] = int(_coerce_intent01(merged[fld]))
            SETPOINTS = Setpoints(**core)
            SETPOINTS_UPDATED_AT = time.time()
            out = _setpoints_payload_now()
    except Exception:
        core = SETPOINTS.model_dump()
        extras = dict(SETPOINTS_EXTRAS)
        for k in list(core.keys()):
            if k in merged:
                core[k] = merged[k]
        for k, v in merged.items():
            if k not in core:
                extras[k] = v
        try:
            SETPOINTS = Setpoints(**core)
        except Exception as e:
            raise HTTPException(status_code=400, detail=f"Invalid setpoints payload: {e}")
        SETPOINTS_EXTRAS = extras
        SETPOINTS_UPDATED_AT = time.time()
        out = _setpoints_payload_now()

    return {"ok": True, "setpoints": out, "updated_at": SETPOINTS_UPDATED_AT}

@app.post("/api/setpoints/apply", dependencies=[Depends(ui_auth)])
def apply_setpoints():
    _cfg_send("SAVE")
    try:
        payload = _refresh_setpoints_from_stm()
    except Exception:
        payload = _setpoints_payload_now()
    return {
        "ok": True,
        "sent_to_stm": True,
        "message": "Zapisano konfiguracje w STM.",
        "ts": time.time(),
        "setpoints": payload,
    }

def _pump_desired_and_reason_live(key: str, intent: int, snap: Optional[Dict[str, Any]]) -> Tuple[int, str]:
    try:
        i = 1 if int(intent) else 0
    except Exception:
        i = 0
    if i == 0:
        return 0, "intent_off_applied"

    snap = snap if isinstance(snap, dict) else {}
    mode_now = str(snap.get("mode") or "").strip().upper()
    state_now = str((snap.get("work_state") or snap.get("state") or "")).strip().upper()
    t_piec = _v1_to_float(snap.get("temp_c"))
    sp_max = _v1_to_float(snap.get("sp_max_c"))
    if (t_piec is not None) and (sp_max is not None) and (t_piec >= sp_max):
        return 1, "overheat_forced"
    if mode_now == "MANUAL":
        return i, ("intent_on_applied" if i else "intent_off_applied")
    if mode_now == "OFF" or state_now == "OFF":
        return 0, "blocked_boiler_off"
    if state_now in ("ALARM", "ERR", "ERROR") and str(snap.get("alarm") or "").strip().upper() != "OVERHEAT":
        return 0, "blocked_alarm"
    t_cwu = _v1_to_float(snap.get("cwu_c"))
    unlock = _v1_to_float(
        snap.get("pump_unlock_temp_c")
        if snap.get("pump_unlock_temp_c") is not None else snap.get("pump_release_delta_c")
    )
    actual = _v1_to_int(snap.get(f"pump_actual_{key}"))
    if key == "cwu" and (t_cwu is not None):
        if (t_piec is not None) and (t_piec < t_cwu):
            return 0, "blocked_cwu_temp_lt_cwu"
    if key not in ("cwu", "cyr") and (t_piec is not None) and (unlock is not None) and (unlock > 0):
        release = max(0.0, float(unlock) - 2.0)
        if actual == 1:
            if t_piec < release:
                return 0, "blocked_unlock_temp"
        elif t_piec < unlock:
            return 0, "blocked_unlock_temp"

    return 1, "intent_on_applied"

def _pump_reason_live(key: str, intent: int, actual_on: int, snap: Optional[Dict[str, Any]]) -> str:
    try:
        i = 1 if int(intent) else 0
    except Exception:
        i = 0
    try:
        a = 1 if int(actual_on) else 0
    except Exception:
        a = 0

    if i == 0 and a == 0:
        return "intent_off_applied"
    snap = snap if isinstance(snap, dict) else {}
    cwu_prio_active = _v1_to_int(snap.get("cwu_prio_active"))
    t_piec = _v1_to_float(snap.get("temp_c"))
    sp_max = _v1_to_float(snap.get("sp_max_c"))
    if (a == 1) and (t_piec is not None) and (sp_max is not None) and (t_piec >= sp_max):
        return "overheat_forced"
    if key == "cwu" and a == 1 and cwu_prio_active == 1:
        return "cwu_priority"
    if i == 0 and a == 1:
        return "relay_on_with_intent_off"
    if i == 1 and a == 1:
        return "intent_on_applied"

    desired, blocked_reason = _pump_desired_and_reason_live(key, i, snap)
    if desired == 0:
        return blocked_reason

    return "blocked_or_waiting"

def _pump_audit_append(pump_key: str, intent: int, actual: int, reason: str, source: str = "api") -> None:
    event = {
        "event": "pump_state",
        "pump": str(pump_key or ""),
        "intent": int(1 if intent else 0),
        "actual": int(1 if actual else 0),
        "reason": str(reason or "unknown").strip().lower() or "unknown",
        "source": str(source or "api"),
        "ts": time.time(),
    }
    with _PUMP_AUDIT_LOCK:
        _PUMP_AUDIT.append(event)

def _pump_event_append(
    pump_key: str,
    intent: int,
    actual: int,
    reason: str,
    snap: Optional[Dict[str, Any]],
    source: str = "poller",
) -> None:
    key = str(pump_key or "").strip().lower()
    if not key:
        return
    d = snap if isinstance(snap, dict) else {}
    ev = {
        "event": "pump_on" if int(actual) == 1 else "pump_off",
        "pump": key,
        "pump_label": PUMP_ANALYSIS_LABELS.get(key, key),
        "intent": int(1 if intent else 0),
        "actual": int(1 if actual else 0),
        "reason": str(reason or "unknown").strip().lower() or "unknown",
        "mode": str(d.get("mode") or "").strip().upper(),
        "state": str(d.get("state") or "").strip().upper(),
        "alarm": str(d.get("alarm") or "").strip().upper(),
        "temp_c": _cfg_num_float(d.get("temp_c"), None),
        "relay_ch": _cfg_num_int(PUMP_KEY_TO_RL_CH.get(key), None),
        "relay_state": _cfg_num_int(d.get(f"r{_cfg_num_int(PUMP_KEY_TO_RL_CH.get(key), -1)}"), None) if _cfg_num_int(PUMP_KEY_TO_RL_CH.get(key), None) in range(1, 17) else None,
        "ts": time.time(),
        "source": str(source or "poller"),
    }
    try:
        _append_jsonl(PUMP_EVENTS_PATH, ev)
    except Exception:
        pass

def _set_relay_target_with_retries(ch: int, desired: int, manual_mode: bool = False) -> Optional[str]:
    ch_i = int(ch)
    desired_i = 1 if int(desired) else 0
    state = "ON" if desired_i == 1 else "OFF"

    if manual_mode:
        cmd = f"SET R{ch_i} {desired_i}"
        try:
            _sure__stm_send_only(cmd, timeout=1.0)
            return None
        except Exception as e:
            return str(getattr(e, "detail", None) or e)

    last_err: Optional[str] = None
    for _attempt in range(2):
        try:
            _send_rl_now(PUMP_RL_ADDR, ch_i, state)
            return None
        except HTTPException as e:
            last_err = str(getattr(e, "detail", None) or e)
        except Exception as e:
            last_err = str(e)
        time.sleep(0.12 + (0.08 * _attempt))
    return last_err

@app.post("/api/pumps/intent", dependencies=[Depends(ui_auth)])
def api_pumps_intent(payload: Dict[str, Any]):
    global SETPOINTS, SETPOINTS_UPDATED_AT, SETPOINTS_EXTRAS

    if not isinstance(payload, dict) or not payload:
        raise HTTPException(status_code=400, detail="Expected JSON object with pump keys.")

    try:
        caps = _stm_detect_capabilities(force=False)
    except Exception:
        caps = {}
    legacy_no_pi = not bool(caps.get("pi_fields"))

    updated: Dict[str, int] = {}
    relay_errors: Dict[str, str] = {}
    invalid_keys: List[str] = []
    snap_for_relay: Dict[str, Any] = {}
    try:
        with _STATUS_LOCK_V1:
            snap_for_relay = dict(_STATUS_CACHE_V1.get("data") or {})
    except Exception:
        snap_for_relay = {}
    manual_mode = str(snap_for_relay.get("mode") or "").strip().upper() == "MANUAL"

    for key_raw, value_raw in payload.items():
        key = str(key_raw or "").strip()
        if key not in PUMP_INTENT_DEFAULTS:
            invalid_keys.append(key)
            continue
        try:
            intent = _coerce_intent01(value_raw)
        except Exception:
            raise HTTPException(status_code=400, detail=f"Invalid value for '{key}'. Use true/false or 0/1.")
        if key in BACKEND_ONLY_PUMP_KEYS:
            desired, _ = _backend_only_desired_and_reason(intent, snap_for_relay)
            ch = PUMP_KEY_TO_RL_CH.get(key)
            if ch:
                last_err = _set_relay_target_with_retries(int(ch), int(desired), manual_mode=manual_mode)
                if last_err:
                    relay_errors[key] = last_err
        else:
            rsp = _send_pump_intent_with_retries(key, intent, retries=2)
            if not str(rsp or "").strip():
                if legacy_no_pi:
                    ch = PUMP_KEY_TO_RL_CH.get(key)
                    if ch:
                        desired, _ = _pump_desired_and_reason_live(key, intent, snap_for_relay)
                        last_err = _set_relay_target_with_retries(int(ch), int(desired), manual_mode=manual_mode)
                        if last_err:
                            relay_errors[key] = last_err
                else:
                    relay_errors[key] = "pump_intent_not_acknowledged"
        updated[key] = intent

    if not updated:
        detail = "No valid pump keys in payload."
        if invalid_keys:
            detail = f"{detail} Allowed: {', '.join(sorted(PUMP_INTENT_DEFAULTS.keys()))}"
        raise HTTPException(status_code=400, detail=detail)

    core = SETPOINTS.model_dump()
    for key, intent in updated.items():
        core[f"pump_intent_{key}"] = int(intent)
    SETPOINTS = Setpoints(**core)
    SETPOINTS_UPDATED_AT = time.time()

    sp_payload = _setpoints_payload_now()
    if legacy_no_pi:
        core = SETPOINTS.model_dump()
        for key, intent in updated.items():
            core[f"pump_intent_{key}"] = int(intent)
            sp_payload[f"pump_intent_{key}"] = int(intent)
        SETPOINTS = Setpoints(**core)
        SETPOINTS_UPDATED_AT = time.time()
        sp_payload = _setpoints_payload_now()

    intents: Dict[str, int] = {}
    for key in PUMP_INTENT_DEFAULTS.keys():
        intents[key] = int(_cfg_num_int(sp_payload.get(f"pump_intent_{key}"), PUMP_INTENT_DEFAULTS.get(key, 0)) or 0)

    snap: Dict[str, Any] = {}
    try:
        with _STATUS_LOCK_V1:
            snap = dict(_STATUS_CACHE_V1.get("data") or {})
    except Exception:
        snap = {}
    for key, intent in updated.items():
        actual = _cfg_num_int(snap.get(f"pump_actual_{key}"), None)
        reason = str(snap.get(f"pump_reason_{key}") or "").strip().lower()
        if key in BACKEND_ONLY_PUMP_KEYS:
            desired, desired_reason = _backend_only_desired_and_reason(intent, snap)
            if actual not in (0, 1):
                actual = int(desired)
            if not reason:
                reason = desired_reason
        if actual not in (0, 1):
            actual = int(1 if intent else 0)
        if not reason:
            reason = _pump_reason_live(key, int(intent), int(actual), snap)
        _pump_audit_append(key, int(intent), int(actual), reason, source="api_pumps_intent")

    return {
        "ok": True,
        "updated": updated,
        "intents": intents,
        "updated_at": SETPOINTS_UPDATED_AT,
        "relay_errors": relay_errors,
    }

@app.get("/api/pumps/audit")
def api_pumps_audit(limit: int = 240):
    try:
        lim = int(limit)
    except Exception:
        lim = 240
    lim = max(1, min(PUMP_AUDIT_MAX_LIMIT, lim))
    with _PUMP_AUDIT_LOCK:
        total = len(_PUMP_AUDIT)
        items = list(_PUMP_AUDIT)[-lim:]
    return {
        "ok": True,
        "items": items,
        "count": len(items),
        "total": total,
        "ts": time.time(),
    }

@app.get("/api/diag/pumps/blackbox")
def api_diag_pumps_blackbox(limit: int = 8, include_samples: int = 1, include_pending: int = 1):
    try:
        lim = int(limit)
    except Exception:
        lim = 8
    lim = max(1, min(PUMP_DIAG_MAX_EVENTS, lim))
    with_samples = bool(int(include_samples))
    with_pending = bool(int(include_pending))

    def _clone_obj(v: Any) -> Any:
        try:
            return json.loads(json.dumps(v, ensure_ascii=False))
        except Exception:
            return v

    with _PUMP_DIAG_LOCK:
        events_all = list(_PUMP_DIAG_EVENTS)
        events = events_all[-lim:]
        out_events = []
        for ev in events:
            x = _clone_obj(ev)
            if not with_samples and isinstance(x, dict):
                x.pop("samples", None)
            out_events.append(x)

        out_pending = []
        if with_pending:
            for ev_id, pending in _PUMP_DIAG_PENDING.items():
                e = _clone_obj(pending.get("event") or {})
                samples = list(pending.get("samples") or [])
                e["pending"] = True
                e["sample_count"] = len(samples)
                e["pending_until_ts"] = float(pending.get("end_ts", 0.0))
                if with_samples:
                    e["samples"] = _clone_obj(samples)
                out_pending.append(e)
            out_pending.sort(key=lambda x: float(x.get("ts", 0.0)))

        counters = dict(_PUMP_DIAG_COUNTERS)
        ring_len = len(_PUMP_DIAG_RING)

    return {
        "ok": True,
        "events": out_events,
        "pending": out_pending,
        "count": len(out_events),
        "pending_count": len(out_pending),
        "total": len(events_all),
        "ring_size": ring_len,
        "pre_window_s": float(PUMP_DIAG_PRE_S),
        "post_window_s": float(PUMP_DIAG_POST_S),
        "counters": counters,
        "ts": time.time(),
    }

@app.post("/api/diag/pumps/ui-blink", dependencies=[Depends(ui_auth)])
def api_diag_pumps_ui_blink(payload: Dict[str, Any]):
    global _PUMP_UI_DIAG_SEQ
    p = payload if isinstance(payload, dict) else {}
    pump = str(p.get("pump") or "").strip().lower()
    if not pump:
        raise HTTPException(status_code=400, detail="missing pump")
    now = time.time()
    with _PUMP_DIAG_LOCK:
        _PUMP_UI_DIAG_SEQ = int(_PUMP_UI_DIAG_SEQ) + 1
        item = {
            "id": int(_PUMP_UI_DIAG_SEQ),
            "ts": float(now),
            "pump": pump,
            "from": str(p.get("from") or "").strip(),
            "to": str(p.get("to") or "").strip(),
            "intent": _v1_to_int(p.get("intent")),
            "actual": _v1_to_int(p.get("actual")),
            "reason": str(p.get("reason") or "").strip().lower() or "unknown",
            "state": str(p.get("state") or "").strip().upper(),
            "mode": str(p.get("mode") or "").strip().upper(),
            "source": str(p.get("source") or "").strip().lower(),
            "stale": bool(p.get("stale")),
            "status_ts": _cfg_num_float(p.get("status_ts"), None),
            "extra": p.get("extra"),
        }
        _PUMP_UI_DIAG_EVENTS.append(item)
    return {"ok": True, "id": item["id"], "ts": float(now)}

@app.get("/api/diag/pumps/ui-blink", dependencies=[Depends(ui_auth)])
def api_diag_pumps_ui_blink_get(limit: int = 40):
    try:
        lim = int(limit)
    except Exception:
        lim = 40
    lim = max(1, min(PUMP_UI_DIAG_MAX_EVENTS, lim))
    with _PUMP_DIAG_LOCK:
        items = list(_PUMP_UI_DIAG_EVENTS)[-lim:]
        total = len(_PUMP_UI_DIAG_EVENTS)
    return {
        "ok": True,
        "items": items,
        "count": len(items),
        "total": total,
        "ts": time.time(),
    }

@app.post("/api/diag/pumps/ui-blink/clear", dependencies=[Depends(ui_auth)])
def api_diag_pumps_ui_blink_clear():
    global _PUMP_UI_DIAG_SEQ
    with _PUMP_DIAG_LOCK:
        _PUMP_UI_DIAG_EVENTS.clear()
        _PUMP_UI_DIAG_SEQ = 0
    return {"ok": True, "cleared": True, "ts": time.time()}

@app.post("/api/diag/pumps/blackbox/clear", dependencies=[Depends(ui_auth)])
def api_diag_pumps_blackbox_clear():
    global _PUMP_DIAG_LAST_SAMPLE, _PUMP_UI_DIAG_SEQ
    with _PUMP_DIAG_LOCK:
        _PUMP_DIAG_RING.clear()
        _PUMP_DIAG_EVENTS.clear()
        _PUMP_DIAG_PENDING.clear()
        _PUMP_DIAG_LAST_SAMPLE = None
        _PUMP_UI_DIAG_EVENTS.clear()
        _PUMP_UI_DIAG_SEQ = 0
        for k in list(_PUMP_DIAG_COUNTERS.keys()):
            _PUMP_DIAG_COUNTERS[k] = 0
    return {"ok": True, "cleared": True, "ts": time.time()}


@app.get("/api/config")
def api_config_get():
    payload = _refresh_setpoints_from_stm()
    return {"ok": True, "config": payload, "updated_at": SETPOINTS_UPDATED_AT}


@app.put("/api/config", dependencies=[Depends(ui_auth)])
def api_config_put(payload: Dict[str, Any]):
    out = set_setpoints(payload)
    return {"ok": True, "config": out.get("setpoints", {}), "updated_at": out.get("updated_at", time.time())}

@app.post("/api/boiler/manual_on", dependencies=[Depends(ui_auth)])
def api_boiler_manual_on():
    out = _boiler_manual_on_sequence()
    out["mode"] = "MANUAL"
    out["ts"] = time.time()
    return out

@app.post("/api/boiler/manual_off", dependencies=[Depends(ui_auth)])
def api_boiler_manual_off():
    out = _boiler_manual_exit_sequence()
    out["mode"] = "AUTO"
    out["manual_exit"] = True
    out["legacy_route"] = True
    out["ts"] = time.time()
    return out

@app.post("/api/boiler/manual_exit", dependencies=[Depends(ui_auth)])
def api_boiler_manual_exit():
    out = _boiler_manual_exit_sequence()
    out["mode"] = "AUTO"
    out["manual_exit"] = True
    out["ts"] = time.time()
    return out


@app.post("/api/control/boiler", dependencies=[Depends(ui_auth)])
def api_control_boiler(payload: Dict[str, Any]):
    if not isinstance(payload, dict):
        raise HTTPException(status_code=400, detail="Expected JSON object.")
    action = str(payload.get("action") or "").strip().lower()
    if action == "start":
        _cfg_send("SET START")
    elif action == "stop":
        _cfg_send("SET STOP")
    elif action in ("alarm_reset", "alarm-clear", "alarm_clear"):
        _cfg_send("SET ALARM RESET")
    elif action == "mode":
        mode = str(payload.get("mode") or "").strip().upper()
        if mode not in ("OFF", "AUTO", "MANUAL"):
            raise HTTPException(status_code=400, detail="Invalid mode. Use OFF/AUTO/MANUAL.")
        if mode == "MANUAL":
            out = _boiler_manual_on_sequence()
            out["action"] = action
            out["mode"] = mode
            out["ts"] = time.time()
            return out
        if mode == "OFF":
            out = _boiler_mode_sequence("OFF", timeout_s=3.2)
            out["off_forced_writes"] = int(_off_mode_force_now(max_writes=max(len(_OFF_MODE_FORCE_RELAYS), 6)))
            out["action"] = action
            out["mode"] = mode
            out["ts"] = time.time()
            return out
        st0 = _boiler_read_status() or {}
        prev_mode = str(st0.get("mode") or st0.get("MODE") or "").strip().upper()
        if prev_mode == "MANUAL":
            out = _boiler_manual_exit_sequence()
        else:
            out = _boiler_mode_sequence("AUTO", timeout_s=2.8)
        out["action"] = action
        out["mode"] = mode
        out["ts"] = time.time()
        return out
    else:
        raise HTTPException(status_code=400, detail="Unsupported action. Use start/stop/alarm_reset/mode.")
    return {"ok": True, "action": action, "ts": time.time()}


@app.post("/api/control/pumps/intent", dependencies=[Depends(ui_auth)])
def api_control_pumps_intent(payload: Dict[str, Any]):
    return api_pumps_intent(payload)


@app.post("/api/control/profile", dependencies=[Depends(ui_auth)])
def api_control_profile(payload: Dict[str, Any]):
    if not isinstance(payload, dict):
        raise HTTPException(status_code=400, detail="Expected JSON object.")
    prof = _cfg_norm_profile(payload.get("profile"), "")
    if prof not in ("EKO", "KOMFORT", "MOC"):
        raise HTTPException(status_code=400, detail="Invalid profile. Use EKO/KOMFORT/MOC.")
    _cfg_send(f"SET PROFILE {prof}")
    cfg = _refresh_setpoints_from_stm()
    return {"ok": True, "profile": cfg.get("profile_active"), "updated_at": SETPOINTS_UPDATED_AT}


@app.post("/api/control/schedule", dependencies=[Depends(ui_auth)])
def api_control_schedule(payload: Dict[str, Any]):
    if not isinstance(payload, dict):
        raise HTTPException(status_code=400, detail="Expected JSON object.")
    en = _cfg_num_int(payload.get("enabled"), None)
    if en is not None:
        _cfg_send(f"SET SCH_EN {1 if en else 0}")
    slots = payload.get("slots")
    if isinstance(slots, list):
        for idx, slot in enumerate(slots[:3], start=1):
            if not isinstance(slot, dict):
                continue
            hhmm = str(slot.get("time") or "").strip()
            prof = _cfg_norm_profile(slot.get("profile"), "KOMFORT")
            if hhmm:
                _cfg_send(f"SET SCH_SLOT {idx} {hhmm} {prof}")
    cfg = _refresh_setpoints_from_stm()
    return {"ok": True, "schedule_enabled": cfg.get("schedule_enabled"), "schedule_slots": cfg.get("schedule_slots"), "updated_at": SETPOINTS_UPDATED_AT}


@app.get("/api/events", dependencies=[Depends(ui_auth)])
def api_events(limit: int = 200):
    lim = max(1, min(1000, int(limit or 200)))
    raw = _cfg_send(f"GETEV {lim}")
    lines = [ln.strip() for ln in str(raw or "").splitlines() if str(ln or "").strip()]
    return {"ok": True, "limit": lim, "events": _podajnik_parse_stm_events(raw), "raw": lines, "ts": time.time()}


@app.post("/api/notify/whatsapp", dependencies=[Depends(ui_auth)])
def api_notify_whatsapp(payload: WhatsAppNotifyIn):
    provider = str(payload.provider or WA_PROVIDER or "callmebot").strip().lower()
    if provider not in ("callmebot", "meta"):
        raise HTTPException(status_code=400, detail="provider must be callmebot or meta")

    title = str(payload.title or "Alarm")
    msg = str(payload.msg or "")
    level = str(payload.level or "info")
    ts = payload.ts

    if provider == "callmebot":
        to = str(payload.to or WA_CALLMEBOT_TO or "").strip()
        recipients = _wa_parse_recipients(to)
        if not recipients:
            raise HTTPException(status_code=400, detail="Missing recipient phone number (to).")
        apikey = str(payload.apikey or WA_CALLMEBOT_APIKEY or "").strip()
        results = []
        for to_one in recipients:
            try:
                item = _wa_callmebot_send_text(
                    to=to_one,
                    title=title,
                    msg=msg,
                    level=level,
                    apikey=apikey,
                    ts=ts
                )
            except HTTPException as e:
                item = {
                    "ok": False,
                    "provider": "callmebot",
                    "to": to_one,
                    "error": str(e.detail)
                }
            results.append(item)

        ok_cnt = sum(1 for it in results if bool(it.get("ok")))
        return {
            "ok": ok_cnt == len(results),
            "provider": "callmebot",
            "sent": len(results),
            "success": ok_cnt,
            "results": results
        }

    token = str(payload.token or WA_META_ACCESS_TOKEN or "").strip()
    phone_number_id = str(payload.phone_number_id or WA_META_PHONE_NUMBER_ID or "").strip()
    to = str(payload.to or WA_META_TO or "").strip()
    recipients = _wa_parse_recipients(to)
    if not recipients:
        raise HTTPException(status_code=400, detail="Missing recipient phone number (to).")
    if not WA_META_ENABLED and (not token or not phone_number_id):
        raise HTTPException(
            status_code=400,
            detail="WhatsApp Meta endpoint disabled. Set WA_META_ENABLED=1 or provide token + phone_number_id in payload."
        )
    results = []
    for to_one in recipients:
        try:
            item = _wa_meta_send_text(
                to=to_one,
                title=title,
                msg=msg,
                level=level,
                token=token,
                phone_number_id=phone_number_id,
                ts=ts
            )
        except HTTPException as e:
            item = {
                "ok": False,
                "provider": "meta_whatsapp_cloud",
                "to": to_one,
                "error": str(e.detail)
            }
        results.append(item)

    ok_cnt = sum(1 for it in results if bool(it.get("ok")))
    return {
        "ok": ok_cnt == len(results),
        "provider": "meta_whatsapp_cloud",
        "sent": len(results),
        "success": ok_cnt,
        "results": results
    }

# ---------- UI ----------
@app.get("/login", response_class=HTMLResponse)
def ui_login_page(request: Request, next: str = "/ui"):
    next_path = _ui_sanitize_next(next)
    user, _source = _ui_auth_from_request(request)
    if user:
        return RedirectResponse(url=next_path, status_code=303)
    resp = HTMLResponse(_ui_login_page_html(next_path), status_code=200)
    resp.headers["Cache-Control"] = "no-store, no-cache, must-revalidate, max-age=0"
    resp.headers["Pragma"] = "no-cache"
    resp.headers["Expires"] = "0"
    return resp


@app.post("/login", response_class=HTMLResponse)
async def ui_login_submit(request: Request):
    raw = (await request.body()).decode("utf-8", errors="ignore")
    form = urllib.parse.parse_qs(raw, keep_blank_values=True)
    username = str((form.get("username") or [""])[0] or "")
    password = str((form.get("password") or [""])[0] or "")
    next_path = _ui_sanitize_next((form.get("next") or ["/ui"])[0])
    if username == UI_USER and password == UI_PASS:
        resp = RedirectResponse(url=next_path, status_code=303)
        _ui_session_attach(request, resp, username)
        return resp
    resp = HTMLResponse(
        _ui_login_page_html(next_path, "Nieprawidłowy użytkownik lub hasło."),
        status_code=401,
    )
    resp.headers["Cache-Control"] = "no-store, no-cache, must-revalidate, max-age=0"
    resp.headers["Pragma"] = "no-cache"
    resp.headers["Expires"] = "0"
    return resp


@app.get("/logout")
def ui_logout(next: str = "/login"):
    next_path = _ui_sanitize_next(next)
    if next_path == "/logout":
        next_path = "/login"
    quoted = urllib.parse.quote(next_path, safe="")
    resp = RedirectResponse(url=f"/login?next={quoted}", status_code=303)
    resp.delete_cookie(UI_SESSION_COOKIE, path="/")
    return resp


def _ui_index_response(request: Request):
    user, _source, redirect = _ui_page_auth_or_redirect(request)
    if redirect is not None:
        return redirect
    path = str(getattr(request.url, "path", "") or "")
    forced_view = ""
    if path == "/ui/monitor":
        forced_view = "monitor"
    elif path == "/ui/control":
        forced_view = "control"
    resp = templates.TemplateResponse(
        "index.html",
        {"request": request, "forced_view": forced_view},
    )
    resp.headers["Cache-Control"] = "no-store, no-cache, must-revalidate, max-age=0"
    resp.headers["Pragma"] = "no-cache"
    resp.headers["Expires"] = "0"
    _ui_auth_maybe_attach_cookie(request, resp, str(user or ""))
    return resp


@app.get("/ui", response_class=HTMLResponse)
def ui_home(request: Request):
    return _ui_index_response(request)


@app.get("/ui/monitor", response_class=HTMLResponse)
def ui_monitor(request: Request):
    return _ui_index_response(request)


@app.get("/ui/control", response_class=HTMLResponse)
def ui_control(request: Request):
    return _ui_index_response(request)

@app.get("/ui/export", response_class=HTMLResponse)
def ui_export(request: Request):
    user, _source, redirect = _ui_page_auth_or_redirect(request)
    if redirect is not None:
        return redirect
    resp = templates.TemplateResponse("export.html", {"request": request})
    resp.headers["Cache-Control"] = "no-store, no-cache, must-revalidate, max-age=0"
    resp.headers["Pragma"] = "no-cache"
    resp.headers["Expires"] = "0"
    _ui_auth_maybe_attach_cookie(request, resp, str(user or ""))
    return resp

@app.get("/ui/analysis", response_class=HTMLResponse)
def ui_analysis(request: Request):
    user, _source, redirect = _ui_page_auth_or_redirect(request)
    if redirect is not None:
        return redirect
    resp = templates.TemplateResponse("analysis.html", {"request": request})
    resp.headers["Cache-Control"] = "no-store, no-cache, must-revalidate, max-age=0"
    resp.headers["Pragma"] = "no-cache"
    resp.headers["Expires"] = "0"
    _ui_auth_maybe_attach_cookie(request, resp, str(user or ""))
    return resp

@app.get("/", response_class=JSONResponse)
def root():
    return {
        "ok": True,
        "service": "sure-ctrl",
        "ui": "/ui",
        "export_ui": "/ui/export",
        "analysis_ui": "/ui/analysis",
        "status": "/api/status",
        "history": "/api/history",
    }




