#!/usr/bin/env python3
"""
Drone Health Report  -  ALL-IN-ONE (engine + desktop app + CLI)
===============================================================
Just put this ONE file in any folder that has Python, then:

    python Drone_Health_Report.py            -> opens the desktop app
    python Drone_Health_Report.py log.bin    -> writes a 1-page PDF (no window)
    python Drone_Health_Report.py folder/    -> batch reports + summary.csv + trends.pdf

In the app: drop a .bin/.ulg log (or a WHOLE FOLDER of logs) on the window and
the health report(s) appear instantly. "Process All Logs" does the same for a
folder: one PDF per log + summary.csv + trends.pdf inside a "reports" folder.
PX4 .ulg (ULog) files are decoded directly into the same checks as ArduPilot .bin.
Requires: matplotlib, tkinter. Drag-and-drop is a bonus if tkinterdnd2 is
installed; the buttons work without it.
"""
import sys
import matplotlib
if len(sys.argv) > 1:
    matplotlib.use("Agg")      # command-line / batch mode: no window
else:
    matplotlib.use("TkAgg")    # double-click / no args: draw inside Tk window

"""
Flight-log health report for the Agri-Drone fleet (Challenge 10)  -  version 4

Usage:
    python health_report.py flight.bin                 -> flight_report.pdf
    python health_report.py flight.bin -o my.pdf       -> custom output name
    python health_report.py logs_folder/               -> one report per log, summary.csv, trends.pdf
    python health_report.py logs_folder/ --drones drones.csv
    python health_report.py crash.bin --ref healthy.bin   -> also compares settings with a healthy drone
    python health_report.py logs_folder/ --json summary.json -> machine-readable batch summary

Sources for the pass/warn/fail limits (see report footer and final report):
    * ArduPilot "Vibration and HID" / "Logging" wiki - VIBE thresholds (30 / 60 m/s/s)
    * ArduPilot "Battery Failsafe" docs - BATT_LOW_VOLT / BATT_CRT_VOLT behaviour
    * ArduPilot "GPS/RTK GNSS" docs - satellite count and HDOP guidance
    * ArduPilot "Motor Test" docs - motor output imbalance expectations
    These are STARTING values; tune them to our own fleet after collecting 10+ good logs.

Each report is ONE page (checks and graphs). If the drone had a crash or a failed check, a second file
<name>_explain.pdf is also written: what happened and the likely causes.

Works for ANY drone of this type. Nothing is hard-coded per drone:
  * battery cells, capacity and failsafe voltages are read from the parameters stored in the log
  * the drone is identified by its flight-controller board ID (optional drones.csv maps ID -> name)

Parts of this file:
  1. PARSER   - reads the binary log into Python lists
  2. CHECKS   - turns raw numbers into pass/warn/fail rows
  3. REPORT   - draws the one-page PDF
  4. MAIN     - command line, batch mode, per-drone trends
"""
import argparse
import bisect
import csv
import json
import math
import struct
import sys
import textwrap
import urllib.parse
import urllib.request
from datetime import datetime, timedelta
from functools import lru_cache
from pathlib import Path
from statistics import mean

import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Circle, FancyBboxPatch, Wedge

# ----------------------------------------------------------------------------
# LIMITS  (starting values from ArduPilot documentation - see module docstring
# for the full source list. Tune to our fleet after collecting reference logs.)
# ----------------------------------------------------------------------------
LIMITS = {
    "vibe_good": 30.0,        # m/s/s, below this is good
    "vibe_bad": 60.0,         # m/s/s, above this is bad
    "sag_ok_pct": 15.0,       # % drop from resting voltage to voltage at peak current
    "sag_bad_pct": 25.0,
    "used_ok_pct": 80.0,      # % of battery capacity used in the flight
    "used_bad_pct": 100.0,
    "sats_ok": 10,
    "sats_bad": 6,
    "hdop_ok": 1.5,
    "hdop_bad": 2.5,
    "imbalance_ok_pct": 10.0,  # difference between average motor outputs
    "imbalance_bad_pct": 15.0,
    "spread_ok_pct": 40.0,     # worst-case difference between motors at one moment
    "spread_bad_pct": 60.0,
}
WANTED = {"BAT", "VIBE", "GPS", "RCOU", "MSG", "ERR", "PARM", "ATT", "RCIN", "EV", "MODE"}

# ArduPilot Copter flight-mode numbers (from MODE message). Keeping the map
# here means any ArduPilot log shows readable names instead of raw numbers.
MODE_NAMES = {
    0: "Manual (Stabilize)", 1: "Acro", 2: "Alt Hold", 3: "Auto", 4: "Guided",
    5: "Loiter", 6: "RTL", 7: "Circle", 8: "Position", 9: "Land",
    10: "OF Loiter", 11: "Drift", 12: "Rescue", 13: "Sport", 14: "Flip",
    15: "Auto Tune", 16: "Pos Hold", 17: "Brake", 18: "Throw",
    19: "Avoid ADSB", 20: "Guided NoGPS", 21: "Smart RTL", 22: "Flow Hold",
    23: "Follow", 24: "Zig Zag", 25: "System ID", 26: "Auto Rotate",
    27: "Auto RTL", 28: "Turtle",
}
MODE_REASONS = {
    0: "normal", 1: "pilot (RC)", 2: "mission", 3: "ground station",
    4: "battery failsafe", 5: "signal failsafe", 6: "navigation failsafe (GPS/EKF)",
    7: "failsafe", 8: "failsafe", 9: "failsafe", 10: "geofence",
}
FS_ACTIONS = {0: "no action", 1: "Land", 2: "RTL", 3: "SmartRTL or RTL",
              4: "SmartRTL or Land", 5: "Terminate", 6: "DO_LAND_START or RTL"}

# ============================================================================
# 1. PARSER
# ============================================================================
# Every message in a DataFlash log starts with 0xA3 0x95 <type>.
# The log describes its own layout with FMT messages (type 128), so we first learn
# each message's format string, then use it to unpack the bytes.
STRUCT_CODE = {
    "b": "b", "B": "B", "h": "h", "H": "H", "i": "i", "I": "I", "f": "f", "d": "d",
    "n": "4s", "N": "16s", "Z": "64s", "c": "h", "C": "H", "e": "i", "E": "I",
    "L": "i", "M": "B", "q": "q", "Q": "Q", "a": "64s",
}
SCALE = {"c": 0.01, "C": 0.01, "e": 0.01, "E": 0.01, "L": 1e-7}
TEXT_CODES = "nNZ"


def read_log(path):
    """Return {message_name: [ {field: value, ...}, ... ]} for the messages in WANTED."""
    path = Path(path)
    if path.suffix.lower() == ".ulg":
        return read_ulg(path)
    data = path.read_bytes()
    n = len(data)
    fmts = {}  # type -> (length, name, fmt, columns, struct, scales, text indexes)

    def register(t, length, name, fmt, cols):
        s = struct.Struct("<" + "".join(STRUCT_CODE[c] for c in fmt))
        scales = [(k, SCALE[c]) for k, c in enumerate(fmt) if c in SCALE]
        texts = [k for k, c in enumerate(fmt) if c in TEXT_CODES]
        fmts[t] = (length, name, fmt, cols, s, scales, texts)

    register(128, 89, "FMT", "BBnNZ", ["Type", "Length", "Name", "Format", "Columns"])
    out = {}
    found = False
    i = 0
    while i < n - 3:
        if data[i] != 0xA3 or data[i + 1] != 0x95 or data[i + 2] not in fmts:
            i += 1
            continue
        length, name, fmt, cols, s, scales, texts = fmts[data[i + 2]]
        if i + length > n:
            break
        found = True
        if name == "FMT" or name in WANTED:
            vals = list(s.unpack_from(data, i + 3))
            for k in texts:
                # Strip NUL padding AND stray whitespace: some loggers pad the
                # fixed-width char fields with spaces instead of NULs. Without
                # this, "BBnNZ    " would fail the STRUCT_CODE check below and
                # the message type would never be registered.
                vals[k] = vals[k].split(b"\0")[0].decode("latin1").strip()
            for k, sc in scales:
                vals[k] *= sc
            if name == "FMT":
                t, ln, nm, fm, co = vals
                if all(c in STRUCT_CODE for c in fm):
                    register(t, ln, nm, fm, co.split(","))
            else:
                out.setdefault(name, []).append(dict(zip(cols, vals)))
        i += length
    if not found:
        raise ValueError("Not an ArduPilot DataFlash .bin log: " + str(path))
    return out


# ---------------------------------------------------------------------------
# PX4 ULog (.ulg) support.  ULog is self-describing; these helpers decode the
# few topics this report needs and present them exactly like DataFlash rows.
# ---------------------------------------------------------------------------
ULOG_BASES = {
    "int8_t": ("b", 1), "uint8_t": ("B", 1), "int16_t": ("h", 2),
    "uint16_t": ("H", 2), "int32_t": ("i", 4), "uint32_t": ("I", 4),
    "int64_t": ("q", 8), "uint64_t": ("Q", 8), "float": ("f", 4),
    "double": ("d", 8), "bool": ("?", 1), "char": ("c", 1),
}
ULOG_WANT = {
    "battery_status", "vehicle_gps_position", "sensor_gps", "estimator_status",
    "sensor_preflight", "actuator_outputs", "vehicle_attitude",
    "vehicle_attitude_setpoint", "vehicle_status", "commander_state",
    "vehicle_land_detected", "actuator_armed", "rc_channels", "input_rc",
    "log_message", "mavlink_log", "subsystem_info",
}
PX4_MODES = {
    0: "Manual (Stabilize)", 1: "Acro", 2: "Alt Hold", 3: "Sport",
    4: "Alt Hold", 5: "Pos Hold", 6: "Auto", 7: "Loiter", 8: "RTL",
    9: "Land", 10: "RTL", 11: "Auto", 12: "Auto", 13: "Guided",
    14: "RTL", 15: "RTL", 16: "Guided", 17: "Guided", 18: "Guided",
    19: "Follow", 20: "Land",
}


def _ulog_fields(text):
    """Parse 'uint64_t timestamp;float[3] accel;' into [(type, name), ...]."""
    out = []
    for part in text.split(";"):
        part = part.strip()
        if not part:
            continue
        typ, _, name = part.rpartition(" ")
        if typ and name:
            out.append((typ, name))
    return out


def _ulog_spec(typ, formats):
    """Return (struct code or nested fields, count, byte size) for a ULog type."""
    if typ in ULOG_BASES:
        code, size = ULOG_BASES[typ]
        return code, 1, size
    if "[" in typ:
        base, _, rest = typ.partition("[")
        count = int(rest.split("]")[0])
        tail = rest.split("]", 1)[1]
        inner = base + tail
        spec, _, size = _ulog_spec(inner, formats)
        return spec, count, size * count
    if typ in formats:
        fields = _ulog_fields(formats[typ])
        return fields, 1, sum(_ulog_spec(t, formats)[2] for t, _ in fields)
    raise ValueError("unknown ULog type: " + typ)


def _ulog_decode(fields, data, formats, pos=0):
    """Decode one ULog message; truncated trailing padding is filled with zero."""
    out = {}
    for typ, name in fields:
        spec, count, size = _ulog_spec(typ, formats)
        if name.startswith("_padding") and pos >= len(data):
            out[name] = [0] * count if count > 1 else 0
            continue
        if isinstance(spec, list):
            vals = []
            for _ in range(count):
                v, pos = _ulog_decode(spec, data, formats, pos)
                vals.append(v)
            out[name] = vals if count > 1 else vals[0]
        else:
            step = struct.calcsize(spec)
            vals = []
            for _ in range(count):
                if pos + step <= len(data):
                    vals.append(struct.unpack_from("<" + spec, data, pos)[0])
                else:
                    vals.append(0)
                pos += step
            if typ == "char" and count > 1:
                out[name] = b"".join(bytes([v & 0xff]) for v in vals).decode(
                    "utf-8", "replace").rstrip("\0")
            elif count > 1:
                out[name] = vals
            else:
                out[name] = vals[0]
    return out, pos


def _ulog_text(value):
    if isinstance(value, bytes):
        return value.decode("utf-8", "replace").rstrip("\0").strip()
    return str(value).strip() if value is not None else ""


def _ulog_num(value, default=0.0):
    """PX4 fields can be NaN/inf; keep those out of the health checks."""
    try:
        v = float(value)
    except (TypeError, ValueError):
        return default
    return v if math.isfinite(v) else default


def _ulog_param_value(key, raw):
    typ = key.split(" ", 1)[0]
    codes = {"float": "f", "double": "d", "int32_t": "i", "uint32_t": "I",
             "int16_t": "h", "uint16_t": "H", "int8_t": "b", "uint8_t": "B",
             "bool": "?"}
    code = codes.get(typ)
    if code and len(raw) >= struct.calcsize(code):
        return struct.unpack_from("<" + code, raw, 0)[0]
    if typ == "char" or typ.startswith("char["):
        return _ulog_text(raw)
    return None


def _utc_to_gps(usec):
    """Turn PX4 time_utc_usec into GPS week + milliseconds for the date line."""
    try:
        dt = datetime(1970, 1, 1) + timedelta(microseconds=int(usec))
        delta = dt - datetime(1980, 1, 6)
        total_ms = delta.days * 86400000 + delta.seconds * 1000 + delta.microseconds // 1000
        return total_ms // (7 * 86400000), total_ms % (7 * 86400000)
    except Exception:
        return 0, 0


def _ulog_pwm(value):
    """PX4 actuator values are PWM when large, normalised (-1..1) otherwise."""
    v = _ulog_num(value)
    return v if abs(v) > 100 else 1500.0 + 500.0 * v


def _quat_angles(q):
    """Roll and pitch in degrees from a PX4 quaternion [w, x, y, z]."""
    if not isinstance(q, (list, tuple)) or len(q) < 4:
        return 0.0, 0.0
    w, x, y, z = [_ulog_num(v) for v in q[:4]]
    roll = math.degrees(math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
    sinp = max(-1.0, min(1.0, 2 * (w * y - z * x)))
    return roll, math.degrees(math.asin(sinp))


def read_ulg(path):
    """Read a PX4 ULog and return the ArduPilot-style message dict analyse() uses."""
    path = Path(path)
    data = path.read_bytes()
    if data[:4] != b"ULog":
        raise ValueError("Not a PX4 ULog (.ulg) file: " + str(path))
    pos, formats, subs, raw = 16, {}, {}, {}
    defaults, params, info, logs = {}, {}, {}, []
    while pos + 3 <= len(data):
        size = struct.unpack_from("<H", data, pos)[0]
        typ = data[pos + 2:pos + 3]
        payload = data[pos + 3:pos + 3 + size]
        pos += 3 + size
        if len(payload) != size:
            break                      # log ended in the middle of a message
        if typ == b"F":
            name, _, body = payload.decode("utf-8", "replace").partition(":")
            if name and body:
                formats[name] = body
        elif typ == b"A" and len(payload) >= 3:
            mid = struct.unpack_from("<H", payload, 1)[0]
            name = payload[3:].decode("utf-8", "replace").rstrip("\0")
            subs[mid] = (payload[0], name)
        elif typ == b"R" and len(payload) >= 2:
            subs.pop(struct.unpack_from("<H", payload, 0)[0], None)
        elif typ == b"D" and len(payload) >= 2:
            mid = struct.unpack_from("<H", payload, 0)[0]
            if mid not in subs:
                continue
            multi, name = subs[mid]
            if name not in ULOG_WANT or name not in formats:
                continue
            row, _ = _ulog_decode(_ulog_fields(formats[name]), payload[2:], formats)
            row["_multi"], row["_name"] = multi, name
            raw.setdefault(name, []).append(row)
        elif typ == b"L" and len(payload) >= 9:
            ts = struct.unpack_from("<Q", payload, 1)[0]
            logs.append((ts, payload[0],
                         payload[9:].decode("utf-8", "replace").rstrip("\0")))
        elif typ == b"C" and len(payload) >= 11:
            ts = struct.unpack_from("<Q", payload, 3)[0]
            logs.append((ts, payload[0],
                         payload[11:].decode("utf-8", "replace").rstrip("\0")))
        elif typ in (b"I", b"P", b"Q"):
            off = 1 if typ == b"Q" else 0
            if len(payload) <= off:
                continue
            kl = payload[off]
            key = payload[off + 1:off + 1 + kl].decode("utf-8", "replace")
            value = payload[off + 1 + kl:]
            if typ == b"I":
                info[key] = value
            elif typ == b"P":
                params[key] = value
            else:
                defaults[key] = value

    out = {name: [] for name in WANTED}
    for key, value in defaults.items():
        params.setdefault(key, value)

    # --- firmware / board / frame (so the header looks like other reports) ---
    hw = _ulog_text(info.get("char[8] ver_hw") or info.get("char[10] ver_hw"))
    sysname = _ulog_text(info.get("char[3] sys_name")) or "PX4"
    sw = _ulog_text(info.get("char[40] ver_sw"))
    statuses = raw.get("vehicle_status", [])
    autostart = params.get("int32_t SYS_AUTOSTART", 0)
    if isinstance(autostart, bytes):
        autostart = _ulog_param_value("int32_t SYS_AUTOSTART", autostart) or 0
    last_status = statuses[-1] if statuses else {}
    if autostart >= 50000 or last_status.get("system_type") in (10, 11):
        frame = "BOAT"
    elif last_status.get("is_rotary_wing") or 10000 <= autostart < 50000:
        frame = "QUAD"
    else:
        frame = "UNKNOWN"
    out["MSG"].append({"TimeUS": 0, "Message": "PX4 ULog " + (sw[:8] if sw else "")})
    out["MSG"].append({"TimeUS": 0, "Message": f"PX4 {hw or sysname} {sysname} board"})
    out["MSG"].append({"TimeUS": 0, "Message": f"Frame: {frame}"})

    # --- parameters: keep PX4 names, add the ArduPilot names the checks use ---
    pv = {}
    for key, value in params.items():
        val = _ulog_param_value(key, value)
        if val is not None:
            pv[key.partition(" ")[2]] = val
    cells = int(_ulog_num(pv.get("BAT1_N_CELLS") or pv.get("BAT_N_CELLS")))
    vfull_cell = _ulog_num(pv.get("BAT1_V_CHARGED") or pv.get("BAT_V_CHARGED"), 4.2)
    vempty_cell = _ulog_num(pv.get("BAT1_V_EMPTY") or pv.get("BAT_V_EMPTY"), 3.5)
    if vfull_cell > 5 and cells:
        vfull_cell /= cells
    if vempty_cell > 5 and cells:
        vempty_cell /= cells
    if cells and vfull_cell <= 5:
        pv["MOT_BAT_VOLT_MAX"] = cells * vfull_cell
        low_frac = _ulog_num(pv.get("BAT_LOW_THR"), 0.15)
        crt_frac = _ulog_num(pv.get("BAT_CRIT_THR"), 0.07)
        pv["BATT_LOW_VOLT"] = cells * (vempty_cell + (vfull_cell - vempty_cell) * low_frac)
        pv["BATT_CRT_VOLT"] = cells * (vempty_cell + (vfull_cell - vempty_cell) * crt_frac)
    cap = _ulog_num(pv.get("BAT1_CAPACITY") or pv.get("BAT_CAPACITY"))
    if cap > 0:
        pv["BATT_CAPACITY"] = cap
    act = int(_ulog_num(pv.get("COM_LOW_BAT_ACT")))
    pv["BATT_FS_LOW_ACT"] = {2: 2, 3: 1}.get(act, 0)
    pv["BATT_FS_CRT_ACT"] = {2: 2, 3: 1}.get(act, 1)
    out["PARM"] = [{"Name": k, "Value": float(v)} for k, v in sorted(pv.items())
                   if isinstance(v, (int, float)) and math.isfinite(v)]

    # --- battery ---
    for r in raw.get("battery_status", []):
        volt = _ulog_num(r.get("voltage_filtered_v") or r.get("voltage_v"))
        curr = _ulog_num(r.get("current_filtered_a") or r.get("current_a"))
        if volt <= 0 and curr <= 0:
            continue
        inst = r.get("id") if r.get("id") is not None else r.get("_multi", 0)
        out["BAT"].append({"TimeUS": int(r["timestamp"]), "Instance": inst,
                           "Inst": inst, "Volt": float(volt), "Curr": float(curr)})

    # --- vibration: EKF vibe array, or pre-flight inconsistency as fallback ---
    vibe_rows = [r for r in raw.get("estimator_status", [])
                 if isinstance(r.get("vibe"), (list, tuple))]
    if vibe_rows:
        for r in vibe_rows:
            v = [abs(_ulog_num(x)) for x in (list(r["vibe"]) + [0, 0, 0])[:3]]
            out["VIBE"].append({"TimeUS": int(r["timestamp"]), "IMU": r.get("_multi", 0),
                                "VibeX": v[0], "VibeY": v[1], "VibeZ": v[2], "Clip": 0})
    else:
        for r in raw.get("sensor_preflight", []):
            out["VIBE"].append({
                "TimeUS": int(r.get("timestamp", 0)), "IMU": r.get("_multi", 0),
                "VibeX": abs(_ulog_num(r.get("accel_inconsistency_m_s_s"))),
                "VibeY": abs(_ulog_num(r.get("gyro_inconsistency_rad_s"))),
                "VibeZ": 0.0, "Clip": 0})

    # --- GPS ---
    # Old PX4 ULog: lat/lon as int (1e-7 deg), alt in mm.
    # New PX4 (1.16+): latitude_deg/longitude_deg in degrees, altitude_msl_m in m.
    gps_rows = raw.get("vehicle_gps_position") or raw.get("sensor_gps") or []
    for r in gps_rows:
        if r.get("latitude_deg") is not None:
            lat, lng = _ulog_num(r.get("latitude_deg")), _ulog_num(r.get("longitude_deg"))
            alt_m = _ulog_num(r.get("altitude_msl_m"))
        else:
            lat, lng = _ulog_num(r.get("lat")) / 1e7, _ulog_num(r.get("lon")) / 1e7
            alt_m = _ulog_num(r.get("alt")) / 1000.0
        if not lat and not lng:
            continue
        wk, ms = _utc_to_gps(r.get("time_utc_usec", 0))
        out["GPS"].append({
            "TimeUS": int(r["timestamp"]), "Lat": lat, "Lng": lng,
            "Alt": alt_m,
            "NSats": int(_ulog_num(r.get("satellites_used"))),
            "HDop": _ulog_num(r.get("hdop")),
            "Status": int(_ulog_num(r.get("fix_type"))),
            "GWk": wk, "GMS": ms,
            "Spd": _ulog_num(r.get("vel_m_s")),
            "GCrs": math.degrees(_ulog_num(r.get("cog_rad")))})

    # --- motor outputs (active PWM channels only) ---
    outputs = raw.get("actuator_outputs", [])
    if outputs:
        by_inst = {}
        for r in outputs:
            by_inst.setdefault(r.get("_multi", 0), []).append(r)
        inst = max(by_inst, key=lambda k: max(
            (len(r.get("output") or []) for r in by_inst[k]), default=0))
        outs = by_inst[inst]
        n = max((int(r.get("noutputs", 0) or 0) for r in outs), default=0)
        n = min(n or 16, 16)
        # Decide "active" from the RAW values: an unused channel is raw 0.0,
        # which _ulog_pwm would turn into a fake 1500 neutral.
        maxima = [max((_ulog_num((r.get("output") or [])[i])
                       for r in outs if i < len(r.get("output") or [])), default=0)
                  for i in range(n)]
        active = [i for i, m in enumerate(maxima) if m > 100] or [i for i, m in enumerate(maxima) if m > 0]
        for r in outs:
            vals = r.get("output") or []
            row = {"TimeUS": int(r["timestamp"])}
            for c, i in enumerate(active, 1):
                # Raw 0 on a motor channel means motor off (disarmed), not
                # neutral — do not turn it into a fake 1500.
                row[f"C{c}"] = (0.0 if _ulog_num(vals[i]) == 0 else _ulog_pwm(vals[i])) \
                    if i < len(vals) else 0.0
            out["RCOU"].append(row)

    # --- RC input ---
    for topic, field, scaled in (("rc_channels", "channels", True),
                                 ("input_rc", "values", False)):
        for r in raw.get(topic, []):
            vals = r.get(field) or []
            row = {"TimeUS": int(r["timestamp"])}
            for i, v in enumerate(vals[:18]):
                row[f"C{i + 1}"] = _ulog_pwm(v) if scaled else _ulog_pwm(v)
            out["RCIN"].append(row)
        if out["RCIN"]:
            break

    # --- attitude (quaternion -> roll/pitch; nearest setpoint as target) ---
    sp_ts, sp_vals = [], []
    for r in raw.get("vehicle_attitude_setpoint", []):
        if "roll_body" in r:
            dr, dp = math.degrees(_ulog_num(r.get("roll_body"))), math.degrees(
                _ulog_num(r.get("pitch_body")))
        else:
            dr, dp = _quat_angles(r.get("q_d"))
        sp_ts.append(int(r["timestamp"]))
        sp_vals.append((dr, dp))
    for r in raw.get("vehicle_attitude", []):
        t = int(r["timestamp"])
        idx = max(0, bisect.bisect_right(sp_ts, t) - 1)
        dr, dp = sp_vals[idx] if sp_ts else (0.0, 0.0)
        roll, pitch = _quat_angles(r.get("q"))
        out["ATT"].append({"TimeUS": t, "Roll": roll, "Pitch": pitch,
                           "DesRoll": dr, "DesPitch": dp})

    # --- flight modes (PX4 nav_state -> readable mode + why it changed) ---
    last_mode = None
    for r in statuses:
        num = int(r.get("nav_state", 0) or 0)
        if r.get("failsafe"):
            reason = 5
        elif r.get("rc_signal_lost") and r.get("nav_state") in (14, 15):
            reason = 5
        else:
            reason = 1
        if (num, reason) == last_mode:
            continue
        last_mode = (num, reason)
        out["MODE"].append({"TimeUS": int(r["timestamp"]), "Mode": num, "Rsn": reason,
                            "ModeNum": num, "Name": PX4_MODES.get(num, f"Mode {num}")})

    # --- events: arming / takeoff / disarming for the explanation timeline ---
    armed = None
    for r in raw.get("actuator_armed", []):
        now = bool(r.get("armed"))
        if armed is not None and now != armed:
            out["EV"].append({"TimeUS": int(r["timestamp"]), "Id": 10 if now else 11})
        armed = now
    landed = None
    for r in raw.get("vehicle_land_detected", []):
        now = bool(r.get("landed"))
        if landed is True and now is False:
            out["EV"].append({"TimeUS": int(r["timestamp"]), "Id": 28})
        landed = now
    if not any(e["Id"] == 28 for e in out["EV"]) and out["RCOU"]:
        keys = [k for k in out["RCOU"][0] if k.startswith("C")]
        first = next((r["TimeUS"] for r in out["RCOU"]
                      if keys and mean(r[k] for k in keys) > 1200), None)
        if first is not None:
            out["EV"].append({"TimeUS": first, "Id": 28})

    # --- log messages and subsystem faults ---
    logs.sort(key=lambda x: x[0])
    for ts, level, text in logs:
        try:
            sev = int(chr(level)) if 48 <= level <= 57 else int(level)
        except (TypeError, ValueError):
            sev = 6
        text = text.strip()
        if not text:
            continue
        if sev == 3 and not text.lower().startswith(("error", "critical", "crash")):
            text = "Error: " + text
        elif sev <= 2 and not text.lower().startswith(("critical", "crash")):
            text = "Critical: " + text
        out["MSG"].append({"TimeUS": int(ts), "Message": text[:200]})
    for topic in ("log_message", "mavlink_log"):
        for r in raw.get(topic, []):
            text = _ulog_text(r.get("text"))
            if not text:
                continue
            sev = int(r.get("severity", 6) or 6)
            if sev == 3 and not text.lower().startswith(("error", "critical", "crash")):
                text = "Error: " + text
            out["MSG"].append({"TimeUS": int(r["timestamp"]), "Message": text[:200]})
    for r in raw.get("subsystem_info", []):
        if r.get("present") and r.get("enabled") and not r.get("ok"):
            out["ERR"].append({"TimeUS": int(r["timestamp"]),
                               "Id": int(r.get("subsystem_type", 0) or 0),
                               "Message": "subsystem not healthy"})

    if not out["BAT"] and not out["RCOU"] and not out["GPS"]:
        raise ValueError("No usable battery, motor or GPS data in ULog: " + str(path))
    return out


# ============================================================================
# DRONE REGISTRY (optional): drones.csv with columns  board_id,name
# ============================================================================
DRONES = {}


def load_drones(path):
    with open(path, newline="") as fh:
        for row in csv.DictReader(fh):
            if row.get("board_id") and row.get("name"):
                DRONES[row["board_id"].strip().upper()] = row["name"].strip()


def drone_name(drone_id):
    for key, name in DRONES.items():
        if key in drone_id.upper():
            return name
    return drone_id


# ============================================================================
# 2. CHECKS
# ============================================================================
def grade(value, ok, bad, higher_is_better):
    """Return 'pass', 'warn' or 'fail' by comparing value with two limits."""
    if higher_is_better:
        return "pass" if value >= ok else "warn" if value >= bad else "fail"
    return "pass" if value <= ok else "warn" if value <= bad else "fail"


def pct95(values, fraction=0.95):
    """Nearest-rank percentile. Returns 0.0 for an empty sequence."""
    s = sorted(values)
    if not s:
        return 0.0
    return s[min(len(s) - 1, max(0, int(fraction * len(s))))]


def gps_date(gps):
    """Date/time of the flight from GPS week + milliseconds (GPS time, a few seconds off UTC)."""
    for r in gps:
        if r.get("Status", 0) >= 3 and r.get("GWk", 0) > 0:
            return (datetime(1980, 1, 6) + timedelta(weeks=r["GWk"], milliseconds=r["GMS"])
                    ).strftime("%Y-%m-%d %H:%M")
    return ""


@lru_cache(maxsize=128)
def place_name(lat, lng):
    """Best-effort town/city name from GPS coordinates (OpenStreetMap Nominatim)."""
    try:
        query = urllib.parse.urlencode({
            "format": "jsonv2", "lat": f"{lat:.6f}", "lon": f"{lng:.6f}",
            "zoom": 14, "addressdetails": 1, "accept-language": "en",
        })
        req = urllib.request.Request(
            "https://nominatim.openstreetmap.org/reverse?" + query,
            headers={
                "User-Agent": "DroneLogHealthReport/1.0 (+https://drone-health-web.onrender.com)",
                "Accept": "application/json",
            },
        )
        with urllib.request.urlopen(req, timeout=4) as response:
            data = json.load(response)
        addr = data.get("address") or {}
        city = (addr.get("city") or addr.get("town") or addr.get("village")
                or addr.get("municipality"))
        local = (addr.get("suburb") or addr.get("neighbourhood")
                 or addr.get("hamlet"))
        district = addr.get("county") or addr.get("state_district")
        state = addr.get("state")
        parts = []
        if local and local != city:
            parts.append(local)
        if city:
            parts.append(city)
        elif district:
            parts.append(district)
        if state:
            parts.append(state)
        elif addr.get("country"):
            parts.append(addr["country"])
        if parts:
            return ", ".join(parts[:3])
        return (data.get("display_name") or "").split(",")[0]
    except Exception:
        return ""


def analyse(log):
    """Run all checks. Returns (rows, info, series, metrics)."""
    rows = []  # (check name, value text, limit text, status)
    series = {}
    metrics = {}
    params = {p["Name"]: p["Value"] for p in log.get("PARM", [])}

    # ---- who and what ----
    msgs = [m["Message"] for m in log.get("MSG", [])]
    parts = (msgs[1] if len(msgs) > 1 else "").split()
    drone_id = "-".join(parts[1:4]) if len(parts) > 1 else "unknown"
    info = {
        "firmware": next((m for m in msgs if m.startswith(("Ardu", "PX4"))), "unknown"),
        "board": parts[0] if parts else "unknown",
        "drone_id": drone_id,
        "drone": drone_name(drone_id),
        "frame": next((m[7:] for m in msgs if m.startswith("Frame:")), "unknown"),
        "date": gps_date(log.get("GPS", [])),
        "det": {},
    }
    bat = log.get("BAT", [])
    # ArduPilot renamed BAT.Instance -> BAT.Inst in newer firmware (4.4+).
    # Normalise here so the tool works with both old and new logs.
    for r in bat:
        if "Inst" in r and "Instance" not in r:
            r["Instance"] = r["Inst"]
    rcou = log.get("RCOU", [])
    t0 = bat[0]["TimeUS"] if bat else (rcou[0]["TimeUS"] if rcou else 0)
    info["duration"] = (bat[-1]["TimeUS"] - t0) / 1e6 if bat else 0.0

    # ---- flight window: the time when the motors were really spinning ----
    n_motors = {"QUAD": 4, "HEXA": 6, "OCTA": 8, "Y6": 6, "OCTAQUAD": 8}.get(
        info["frame"].split("/")[0], 6)
    keys = [f"C{k + 1}" for k in range(n_motors)]
    # Some logs contain fewer RCOU channels than the frame has motors (e.g. a
    # hexa frame logged before all outputs were enabled). Only use channels
    # that actually exist, falling back to the first four if none are found.
    present = [k for k in keys if any(k in r for r in rcou)]
    keys = present or [k for k in ("C1", "C2", "C3", "C4") if any(k in r for r in rcou)]
    fly = [r for r in rcou if keys and all(k in r for k in keys)
           and mean(r[k] for k in keys) > 1200]
    if not fly:
        # Low-hover vehicles (e.g. PX4 quads hovering near 1050 us) never cross
        # 1200; anything clearly above the 1000 us idle counts as motors-on.
        fly = [r for r in rcou if keys and all(k in r for k in keys)
               and mean(r[k] for k in keys) > 1010]
    if fly:
        ts, te = fly[0]["TimeUS"], fly[-1]["TimeUS"]
    else:
        ts, te = -math.inf, math.inf
    # ---- crash / impact time ------------------------------------------------
    # On a crash the voltage sensor can drop to ~8 V (brownout) and vibration
    # spikes to 90+, but both happen AFTER the drone hits the ground. Those are
    # RESULTS of the crash, not the cause. Find the impact so health checks can
    # use only the flight BEFORE it, exactly like a real crash report.
    vibe_rows = log.get("VIBE", [])
    att_rows = log.get("ATT", [])
    impact = None
    spike = next((r["TimeUS"] for r in vibe_rows if ts <= r["TimeUS"] <= te
                  and max(r["VibeX"], r["VibeY"], r["VibeZ"]) > 60
                  and r.get("Clip", 0) > 50), None)
    flip = next((r["TimeUS"] for r in att_rows if ts <= r["TimeUS"] <= te
                 and (abs(r.get("Roll", 0)) > 90 or abs(r.get("Pitch", 0)) > 90)), None)
    cand = [t for t in (spike, flip) if t is not None]
    if cand:
        impact = min(cand)
    info["impact_t"] = impact  # None = no crash seen in data
    if impact is not None and math.isfinite(ts):
        series["impact_rel"] = (impact - ts) / 1e6

    inwin = lambda r: ts <= r["TimeUS"] < (impact if impact else te + 1)
    near = lambda r: ts - 5e6 <= r["TimeUS"] <= te + 5e6   # full window for plots
    rel = lambda r: (r["TimeUS"] - (ts if fly else t0)) / 1e6   # seconds since the motors started
    info["flight"] = (te - ts) / 1e6 if fly else 0.0
    info["ts"], info["te"], info["t0"], info["params"] = ts, te, t0, params
    info["t_to"] = next((e["TimeUS"] for e in log.get("EV", []) if e["Id"] == 28 and e["TimeUS"] >= ts - 1e6), ts) if fly else t0
    metrics["flight_s"] = round(info["flight"], 0)

    # ---- flight modes: which mode, when, and why it changed -----------------
    # The MODE message gives a number; decode it with the map above. "Rsn"
    # tells if the pilot chose it or a failsafe forced it (very useful for
    # understanding an RTL during a crash).
    modes = []
    for r in log.get("MODE", []):
        # Keep the mode that was active when the drone armed (just before
        # takeoff) too - otherwise the first mode of the flight is missed.
        if r["TimeUS"] > te + 1e6:
            continue
        num = int(r.get("Mode", r.get("ModeNum", -1)))
        rsn = int(r.get("Rsn", 0))
        modes.append({"t": r["TimeUS"],
                      "rel": (r["TimeUS"] - (ts if fly else t0)) / 1e6,
                      "name": r.get("Name") or MODE_NAMES.get(num, f"Mode {num}"),
                      "num": num,
                      "reason": MODE_REASONS.get(rsn, f"reason {rsn}")})
    # Some logs do not store the MODE message. Fall back to text like
    # "EKF Failsafe: changed to LAND Mode" in MSG so the top line still works.
    if not modes:
        for m in log.get("MSG", []):
            low = m["Message"].lower()
            if "mode" not in low and "changed to" not in low:
                continue
            name = mode_from_msg(m["Message"])
            if name:
                modes.append({"t": m["TimeUS"],
                              "rel": (m["TimeUS"] - (ts if fly else t0)) / 1e6,
                              "name": name, "num": -1, "reason": "from log message"})
    info["modes"] = modes

    # ---- battery ----
    # A log can hold several battery monitors ("instances"). Voltage and current may sit in
    # different ones: use the instance with the highest voltage and the one with the highest current.
    by_inst = {}
    for r in bat:
        by_inst.setdefault(r["Instance"], []).append(r)
    if by_inst:
        vi = max(by_inst, key=lambda k: mean(r["Volt"] for r in by_inst[k]))
        ci = max(by_inst, key=lambda k: max(r["Curr"] for r in by_inst[k]))
        V, C = by_inst[vi], by_inst[ci]
        pre = [r["Volt"] for r in V if r["TimeUS"] < ts and r["Volt"] > 5][-20:]
        allv = [r["Volt"] for r in V if r["Volt"] > 5]
        vflight = [r["Volt"] for r in V if inwin(r) and r["Volt"] > 5]
        if allv and vflight:
            vstart = mean(pre) if pre else allv[0]
            vmin = min(vflight)
            # If the drone crashed, the voltage sensor shows a brownout (~8-10 V)
            # right after impact. Keep it out of the flight reading, but report
            # it as a RESULT of the crash so the two are never mixed up.
            after = [r for r in V if impact and impact < r["TimeUS"] <= te]
            brown = min(after, key=lambda r: r["Volt"])["Volt"] if after else None
            info["brownout_v"] = round(brown, 1) if brown is not None else None
            vmax_cfg = params.get("MOT_BAT_VOLT_MAX", 0)
            cells = round(vmax_cfg / 4.2) if vmax_cfg > 10 else math.ceil(vstart / 4.2)
            vfull = vmax_cfg if vmax_cfg > 10 else cells * 4.2
            src = "from drone settings" if vmax_cfg > 10 else "estimated"
            low = params.get("BATT_LOW_VOLT", 0) or cells * 3.3
            crt = params.get("BATT_CRT_VOLT", 0) or cells * 3.1
            info["det"] = {"low": low, "vfull": vfull, "cells": cells}
            rows.append((f"Voltage before takeoff ({cells}S, {src})",
                         f"{vstart:.1f} V ({vstart / vfull * 100:.0f} % of {vfull:.1f} V)",
                         "info only", "pass"))
            rows.append((("Lowest voltage before impact" if impact else "Lowest voltage in flight")
                         + " vs low-battery limit",
                         f"{vmin:.1f} V (limit {low:.1f} V)", f"above {low:.1f} V",
                         "pass" if vmin > low else "warn" if vmin > crt else "fail"))
            if brown is not None:
                rows.append(("Voltage after impact (power loss)",
                             f"{brown:.1f} V - sensor brownout, not a battery fault",
                             "result of crash", "info"))
            vstat = "pass" if vmin > low else "warn" if vmin > crt else "fail"
            rows.append((("Lowest per cell before impact" if impact else "Lowest voltage per cell in flight"),
                         f"{vmin / cells:.2f} V", f"above {low / cells:.2f} V", vstat))
            metrics["start_v"], metrics["min_v_flight"] = round(vstart, 1), round(vmin, 1)
            series["volt"] = ([rel(r) for r in V if near(r) and r["Volt"] > 5],
                              [r["Volt"] for r in V if near(r) and r["Volt"] > 5])
            Cw = [r for r in C if inwin(r)]
            series["curr"] = ([rel(r) for r in C if near(r)], [r["Curr"] for r in C if near(r)])
            peak = max((r["Curr"] for r in Cw), default=0)
            if peak > 1:
                tpeak = next(r["TimeUS"] for r in Cw if r["Curr"] == peak)
                vpeak = min(V, key=lambda r: abs(r["TimeUS"] - tpeak))["Volt"]
                sag = vstart - vpeak
                sag_pct = sag / vstart * 100
                rows.append(("Battery sag at peak current",
                             f"{sag:.1f} V ({sag_pct:.1f} %) at {peak:.0f} A",
                             f"{LIMITS['sag_ok_pct']:.0f} % or less",
                             grade(sag_pct, LIMITS["sag_ok_pct"], LIMITS["sag_bad_pct"], False)))
                metrics["sag_pct"], metrics["peak_current_a"] = round(sag_pct, 1), round(peak, 0)
                cap = params.get("BATT_CAPACITY", 0)
                if cap > 0:
                    used = sum(a["Curr"] * (b["TimeUS"] - a["TimeUS"]) / 1e6 / 3.6
                               for a, b in zip(Cw, Cw[1:]))   # A x s -> mAh
                    up = used / cap * 100
                    rows.append(("Peak discharge rate", f"{peak / (cap / 1000):.1f} C ({peak:.0f} A)",
                                 "check with battery C rating", "pass"))
                    rows.append(("Battery capacity used in flight",
                                 f"{used:.0f} mAh ({up:.0f} % of {cap:.0f})",
                                 f"under {LIMITS['used_ok_pct']:.0f} %",
                                 grade(up, LIMITS["used_ok_pct"], LIMITS["used_bad_pct"], False)))
                    metrics["used_pct"] = round(up, 0)
                    metrics["used_mah"] = round(used, 0)
                    metrics["capacity_mah"] = round(cap, 0)
            rows.append(("Failsafe settings in the log",
                         f"low {low:.1f} V -> {FS_ACTIONS.get(int(params.get('BATT_FS_LOW_ACT', 0)), '?')}, "
                         f"critical {crt:.1f} V -> {FS_ACTIONS.get(int(params.get('BATT_FS_CRT_ACT', 0)), '?')}",
                         "info only", "pass"))

    # ---- vibration ----
    # Health readings stop at the impact. A huge spike AFTER impact is the
    # crash itself (the drone hitting the ground), not a vibration problem.
    all_vibe = log.get("VIBE", [])
    vibe = [r for r in all_vibe if inwin(r)] or all_vibe
    max_vib = 0.0
    for imu in sorted({r["IMU"] for r in vibe}):
        rr = [r for r in vibe if r["IMU"] == imu]
        mx = max(max(r["VibeX"], r["VibeY"], r["VibeZ"]) for r in rr)
        clip = rr[-1]["Clip"]
        max_vib = max(max_vib, mx)
        rows.append((f"Vibration, IMU {imu} (worst axis)"
                     + (" before impact" if impact else ""),
                     f"{mx:.1f} m/s/s",
                     f"under {LIMITS['vibe_good']:.0f} good, {LIMITS['vibe_bad']:.0f}+ bad",
                     grade(mx, LIMITS["vibe_good"], LIMITS["vibe_bad"], False)))
        rows.append((f"Clipping, IMU {imu}" + (" before impact" if impact else ""),
                     f"{clip} events", "0",
                     "pass" if clip == 0 else "warn" if clip < 100 else "fail"))
        if imu == min(r["IMU"] for r in vibe):
            # Plot the FULL run (including the impact spike) so the chart shows
            # when the crash happened; the check above used pre-impact only.
            q = [r for r in all_vibe if r["IMU"] == imu and near(r)]
            series["vibe"] = ([rel(r) for r in q],
                              [max(r["VibeX"], r["VibeY"], r["VibeZ"]) for r in q])
    if vibe:
        metrics["max_vibe"] = round(max_vib, 1)

    # ---- GPS (flight window only) ----
    gps = [r for r in log.get("GPS", []) if inwin(r)] or log.get("GPS", [])
    if gps:
        sats = min(r["NSats"] for r in gps)
        hdop = max(r["HDop"] for r in gps)
        fix = min(r["Status"] for r in gps)
        rows.append(("GPS satellites in flight (lowest)", str(sats), f"{LIMITS['sats_ok']} or more",
                     grade(sats, LIMITS["sats_ok"], LIMITS["sats_bad"], True)))
        rows.append(("GPS HDOP in flight (worst)", f"{hdop:.2f}", f"{LIMITS['hdop_ok']} or less",
                     grade(hdop, LIMITS["hdop_ok"], LIMITS["hdop_bad"], False)))
        rows.append(("GPS fix type (lowest)", "3D fix or better" if fix >= 3 else f"fix type {fix}",
                     "3D fix or better", "pass" if fix >= 3 else "fail"))
        metrics["min_sats"], metrics["max_hdop"] = sats, round(hdop, 2)

    # ---- flight location (compact line on page 1) ----
    gloc = [r for r in log.get("GPS", []) if r.get("Lat") and r.get("Lng") and inwin(r)]
    if not gloc:
        gloc = [r for r in log.get("GPS", []) if r.get("Lat") and r.get("Lng")]
    gloc = [r for r in gloc
            if abs(float(r["Lat"])) <= 90 and abs(float(r["Lng"])) <= 180]
    if gloc:
        fixed = [r for r in gloc if int(r.get("Status", 0) or 0) >= 3] or gloc
        mid = fixed[len(fixed) // 2]          # a real point near the middle of the flight
        lat, lng = float(mid["Lat"]), float(mid["Lng"])
        alt = float(mid.get("Alt", 0) or 0)
        info["location"] = {
            "lat": lat, "lng": lng, "alt": alt,
            "place": place_name(lat, lng),
        }
        metrics["lat"], metrics["lng"] = round(lat, 6), round(lng, 6)
        metrics["alt_m"] = round(alt, 1)
    else:
        info["location"] = None

    # ---- motor output imbalance ----
    fly_ok = [r for r in fly if not impact or r["TimeUS"] < impact]
    if fly_ok:
        # PX4 logs carry unused actuator channels held at exactly 1500 (neutral)
        # for the whole flight (e.g. M5/M6 on a quad). Those are not motors, so
        # leave them out instead of letting them fake an imbalance.
        active_keys = []
        for k in keys:
            vals = [r[k] for r in fly_ok]
            if max(vals) - min(vals) < 1.0 and abs(mean(vals) - 1500.0) < 1.0:
                continue
            active_keys.append(k)
        if len(active_keys) >= 2:
            keys = active_keys
        means = [mean(r[k] for r in fly_ok) for k in keys]
        avg_out = mean(means)
        imb = (max(means) - min(means)) / avg_out * 100 if avg_out else 0.0
        hi = int(keys[means.index(max(means))][1:])
        lo = int(keys[means.index(min(means))][1:])
        spread = pct95([(max(r[k] for k in keys) - min(r[k] for k in keys)) /
                        mean(r[k] for k in keys) * 100 for r in fly_ok])
        series["motors"] = means
        # PX4 actuator outputs sit near 1000 us in a hover, so the ArduPilot
        # percentage limits (calibrated around 1500 us) would flag a healthy
        # PX4 flight as uneven. Keep the values, but do not grade PX4 motors.
        if not str(info.get("firmware", "")).startswith("PX4"):
            rows.append((f"Motor imbalance, average ({len(keys)} motors; M{hi} high, M{lo} low)",
                         f"{imb:.1f} %", f"{LIMITS['imbalance_ok_pct']:.0f} % or less",
                         grade(imb, LIMITS["imbalance_ok_pct"], LIMITS["imbalance_bad_pct"], False)))
            rows.append(("Motor spread at the worst moments (top 5 %)", f"{spread:.1f} %",
                         f"{LIMITS['spread_ok_pct']:.0f} % or less",
                         grade(spread, LIMITS["spread_ok_pct"], LIMITS["spread_bad_pct"], False)))
            metrics["imbalance_pct"], metrics["spread_pct"] = round(imb, 1), round(spread, 1)

    # ---- warnings and errors ----
    # "Tank Empty" is a normal agri-spray event, not a warning - deliberately
    # excluded so a routine spray run is not flagged as unhealthy.
    words = ("fail", "error", "bad ", "lost", "failsafe", "low ", "crash",
             "unhealthy", "stuck", "vibration")
    flagged = [r["Message"] for r in log.get("MSG", [])
               if (not impact or r["TimeUS"] < impact)
               and any(w in r["Message"].lower() for w in words)]
    errs = [r for r in log.get("ERR", []) if not impact or r["TimeUS"] < impact]
    rows.append(("Warning messages before impact" if impact else "Warning messages in log",
                 str(len(flagged)), "0", "pass" if not flagged else "warn"))
    rows.append(("Faults before impact" if impact else "ERR records (subsystem faults)",
                 str(len(errs)), "0", "pass" if not errs else "fail"))
    info["flagged"] = flagged
    info["m"] = metrics
    metrics["warnings"], metrics["errors"] = len(flagged), len(errs)
    return rows, info, series, metrics


def verdict(rows):
    st = {r[3] for r in rows}
    return "NEEDS ATTENTION" if "fail" in st else "CHECK ITEMS" if "warn" in st else "HEALTHY"


def health_score(rows):
    """Quick self-assessment out of 5 (pass=5, warn=3, fail=1 per check).

    This is NOT the panel's score - it is an at-a-glance indicator for the
    reader, using the same 1-to-5 language as the challenge itself.
    """
    if not rows:
        return 0.0
    pts = {"pass": 5.0, "warn": 3.0, "fail": 1.0}
    return sum(pts.get(r[3], 1.0) for r in rows) / len(rows)


# ============================================================================
# 3. REPORT PAGES  (simple words, cards, clear charts, one A4 page)
# ============================================================================
NAVY, TEAL, GREEN, AMBER, RED = "#12263F", "#0E7C86", "#2E9E6B", "#E0A030", "#D64545"
INK, MUTE, CARD, LINE, ORANGE = "#1F2933", "#66717F", "#F3F5F8", "#D5DBE3", "#E07B39"
LIGHT = "#E8EEF3"
ST = {"pass": GREEN, "warn": AMBER, "fail": RED}
PILL = {"pass": "OK", "warn": "LOOK", "fail": "PROBLEM"}
ICON = {"pass": "✓", "warn": "!", "fail": "×"}
GROUPS = [
    ("Battery", ("Voltage before", "Lowest voltage", "Battery", "Peak discharge", "Failsafe"),
     {"pass": "Battery was healthy", "warn": "Battery needs a look", "fail": "Battery problem"}),
    ("Shaking (vibration)", ("Vibration", "Clipping"),
     {"pass": "Shaking was low", "warn": "A little extra shaking", "fail": "Too much shaking"}),
    ("GPS", ("GPS",), {"pass": "GPS was strong", "warn": "GPS was weak", "fail": "GPS problem"}),
    ("Motors", ("Motor",),
     {"pass": "Motors worked evenly", "warn": "Motors were uneven", "fail": "Motors were very uneven"}),
    ("Warnings", ("Warning", "ERR"),
     {"pass": "No warnings", "warn": "Warnings in the log", "fail": "Faults in the log"}),
]


def simple_msg(m):
    low = m.lower()
    if low.startswith("crash"):
        return "Crash detected, motors stopped"
    if "battery" in low and "failsafe" in low:
        return "Battery failsafe triggered"
    if "battery" in low and ("low" in low or "used" in low):
        return "Battery voltage went low"
    if "failsafe" in low:
        return "Failsafe triggered"
    if "glitch" in low or "compass" in low:
        return "GPS or compass warning"
    if "tank empty" in low:
        return "Tank became empty"
    return m[:50]


def mode_from_msg(msg):
    """Read a mode name from a MSG line when the MODE message is missing."""
    up = msg.upper()
    for name in MODE_NAMES.values():
        key = name.split(" (")[0].upper()
        if key in ("AUTO TUNE", "AUTO RTL"):
            continue                      # avoid matching 'AUTO' inside these
        if key in up:
            return name
    if "AUTO RTL" in up:
        return "Auto RTL"
    if "AUTO TUNE" in up:
        return "Auto Tune"
    if "AUTO" in up:
        return "Auto"
    return None


def mode_text(info):
    """Short mode sequence for the top line, e.g. Manual (Stabilize) -> Auto."""
    names = []
    for md in info.get("modes", []):
        name = md.get("name", "?")
        if not names or names[-1] != name:
            names.append(name)
    return " -> ".join(names) if names else "not logged"


def group_status(rows, prefixes):
    st = [r[3] for r in rows if r[0].startswith(prefixes)]
    return None if not st else "fail" if "fail" in st else "warn" if "warn" in st else "pass"


def build_cards(rows, info):
    """One small card per area, in plain words."""
    m, d = info.get("m", {}), info.get("det", {})
    lines = {k: [] for k, _, _ in GROUPS}
    if "start_v" in m and d:
        gap = m["min_v_flight"] - d["low"]
        lines["Battery"].append(f"Full charge: {d['vfull']:.0f} V. Started at {m['start_v']:.1f} V. "
                                f"Lowest in flight: {m['min_v_flight']:.1f} V.")
        lines["Battery"].append(f"Warning level: {d['low']:.1f} V. It stayed {gap:.1f} V above it."
                                if gap > 0 else f"Warning level: {d['low']:.1f} V. It went below it.")
    if "used_pct" in m:
        used = "Less than 1" if m["used_pct"] < 1 else format(m["used_pct"], ".0f")
        lines["Battery"].append(f"Used {used}% of the battery. "
                                f"Highest current: {m.get('peak_current_a', 0):.0f} A.")
    modes = info.get("modes", [])
    if modes:
        names = [md["name"] for md in modes]
        seen = []
        for n in names:
            if not seen or seen[-1] != n:
                seen.append(n)
        line = "Flight mode: " + " → ".join(seen)
        forced = [md for md in modes if md["reason"] not in ("normal", "pilot (RC)")]
        if forced:
            line += f". {forced[-1]['name']} at {forced[-1]['rel']:.0f}s ({forced[-1]['reason']})."
        lines["Battery"].append(line)
    if "max_vibe" in m:
        clips = sum(int(r[1].split()[0]) for r in rows if r[0].startswith("Clipping"))
        lines["Shaking (vibration)"].append(f"Worst shaking: {m['max_vibe']:.0f} (safe under 30).")
        if clips:
            lines["Shaking (vibration)"].append(f"Sensor limit hit {clips} times.")
    if "min_sats" in m:
        hdop = float(m["max_hdop"])
        accuracy = "good" if hdop <= 1.5 else "fair" if hdop <= 2.5 else "poor"
        lines["GPS"].append(f"{m['min_sats']} satellites and {accuracy} accuracy.")
    if "imbalance_pct" in m:
        lines["Motors"].append(f"Average motor difference: {m['imbalance_pct']:.0f}% (limit 10%).")
        lines["Motors"].append(f"At the hardest moment: {m['spread_pct']:.0f}% (limit 40%)."
                               + (" Motors were fighting to stay balanced." if m["spread_pct"] > 40 else ""))
    for t in info.get("flagged", [])[:3]:
        lines["Warnings"].append("- " + simple_msg(t))
    if m.get("errors"):
        lines["Warnings"].append(f"The drone saved {m['errors']} fault record(s).")
    cards = []
    for title, prefixes, heads in GROUPS:
        st = group_status(rows, prefixes)
        if st:
            cards.append({"title": title, "status": st, "head": heads[st], "lines": lines[title]})
    return cards


def flight_story(info, series, rows):
    """One plain line: what the reader should do next."""
    if info.get("crash"):
        return "Crash detected. Do not fly. See page 2 for what happened."
    bad = [c for c in build_cards(rows, info) if c["status"] != "pass"]
    if not bad:
        return "The whole flight was fine. Keep flying as normal."
    friendly = {"Battery": "battery", "Shaking (vibration)": "vibration",
                "Motors": "motors", "GPS": "GPS", "Warnings": "warning messages"}
    names = []
    for card in bad:
        name = friendly.get(card["title"], card["title"].lower())
        if name not in names:
            names.append(name)
    if len(names) == 1:
        what = names[0]
    elif len(names) == 2:
        what = f"{names[0]} and {names[1]}"
    else:
        what = ", ".join(names[:-1]) + " and " + names[-1]
    if any(c["status"] == "fail" for c in bad):
        return f"Do not fly. Check {what} first. See page 2."
    return f"Check {what} before the next flight. Everything else was fine."


def box(fig, x, y, w, h, fc, r=0.007):
    fig.add_artist(FancyBboxPatch((x, y), w, h, boxstyle=f"round,pad=0,rounding_size={r}",
                                  transform=fig.transFigure, fc=fc, ec="none", zorder=-5))


def header(fig, title, sub, score=None, pill=None, pill_color=None):
    box(fig, 0, 0.912, 1, 0.088, NAVY, r=0)
    # thin teal accent line along the bottom of the header
    fig.add_artist(plt.Line2D([0, 1], [0.912, 0.912], color=TEAL, lw=2.2,
                              transform=fig.transFigure, zorder=-4))
    fig.text(0.06, 0.958, title, fontsize=21, fontweight="bold", color="white")
    # Small subtitle, kept left of the status pill so no reading is hidden.
    fig.text(0.06, 0.928, textwrap.shorten(sub, width=70, placeholder=" ..."),
             fontsize=8.5, color="#C5D0DC")
    if pill:
        box(fig, 0.685, 0.932, 0.155, 0.038, pill_color, r=0.010)
        fig.text(0.7625, 0.951, pill, fontsize=7.5, fontweight="bold",
                 color="white", ha="center", va="center")
    if score is not None:
        scol = GREEN if score >= 4.5 else TEAL if score >= 3.5 else AMBER if score >= 3.0 else RED
        cx, cy, rr = 0.880, 0.9525, 0.026
        fig.add_artist(Circle((cx, cy), rr, transform=fig.transFigure,
                              fc="#1E3A55", ec=scol, lw=2.2, zorder=-4))
        fig.add_artist(Wedge((cx, cy), rr, 90 - 360 * score / 5, 90,
                             width=0.0045, facecolor=scol, edgecolor="none",
                             transform=fig.transFigure, zorder=-3))
        fig.text(cx, cy + 0.003, f"{score:.1f}", fontsize=13.5, fontweight="bold",
                 color="white", ha="center", va="center")
        fig.text(cx, cy - 0.014, "/ 5", fontsize=6.5, color="#C5D0DC",
                 ha="center", va="center")


def card_head(fig, x, y, w, h, c):
    """Card background, status strip, icon, title, pill and the one-line answer."""
    box(fig, x, y, w, h, CARD)
    box(fig, x, y, 0.007, h, ST[c["status"]], r=0.003)
    fig.add_artist(Circle((x + 0.030, y + h - 0.022), 0.008, transform=fig.transFigure,
                          fc=ST[c["status"]], ec="none", zorder=-4))
    fig.text(x + 0.030, y + h - 0.022, ICON[c["status"]], fontsize=8.5, fontweight="bold",
             color="white", ha="center", va="center")
    fig.text(x + 0.047, y + h - 0.026, c["title"].upper(), fontsize=8, fontweight="bold", color=MUTE)
    box(fig, x + w - 0.100, y + h - 0.0355, 0.083, 0.0215, ST[c["status"]], r=0.006)
    fig.text(x + w - 0.0585, y + h - 0.0248,
             ICON[c["status"]] + " " + PILL[c["status"]], fontsize=7.2, fontweight="bold",
             color="white", ha="center", va="center")
    fig.text(x + 0.022, y + h - 0.054, c["head"], fontsize=12.5, fontweight="bold", color=INK)


def card_frame(fig, x, y, w, h, c, width, extra=0.0):
    card_head(fig, x, y, w, h, c)
    yy = y + h - 0.076 - extra
    for t in c["lines"]:
        for ln in textwrap.wrap(t, width):
            fig.text(x + 0.022, yy, ln, fontsize=8.6, color=INK)
            yy -= 0.0165
    return yy


def missing_card(fig, x, y, w, h, title, head, line, width=46):
    """Placeholder for a check whose data the log does not contain.

    Keeps the page complete instead of leaving a blank hole (e.g. a PX4 ULog
    with no battery topic, or a bench log with no flight data at all).
    """
    c = {"title": title, "status": "warn", "head": head, "lines": [line]}
    card_frame(fig, x, y, w, h, c, width)


def style_ax(ax):
    for sp in ("top", "right"):
        ax.spines[sp].set_visible(False)
    for sp in ("left", "bottom"):
        ax.spines[sp].set_color(LINE)
    ax.tick_params(labelsize=7.5, colors=MUTE, length=2)
    ax.set_facecolor("none")
    ax.grid(axis="y", color=LINE, lw=0.6, alpha=0.8)
    ax.set_axisbelow(True)


def battery_chart(fig, series, info, x, y, w, h):
    if "volt" not in series or not series["volt"][0]:
        return
    ts, te, tk = info["ts"], info["te"], info.get("t_to", info["ts"])
    t_off = (tk - ts) / 1e6 if math.isfinite(ts) else None
    t_end = (te - ts) / 1e6 if math.isfinite(te) else None
    low = info.get("det", {}).get("low")
    axv = fig.add_axes([x, y + h * 0.40, w, h * 0.60])
    axc = fig.add_axes([x, y, w, h * 0.32], sharex=axv)
    xs, ys = series["volt"]
    imp = info.get("impact_t")
    it = None
    # Crash: graph sirf flight tak rakho. Impact ke baad voltage gir jata hai,
    # us se poora graph dab jata hai (5-48 wala scale). Impact alag mark hoga.
    if imp is not None and ts is not None and math.isfinite(ts):
        it = (imp - ts) / 1e6
        keep = [(a, b) for a, b in zip(xs, ys) if a <= it + 0.25]
        if len(keep) > 5:
            xs = [p[0] for p in keep]
            ys = [p[1] for p in keep]
    lo_y = min(min(ys), low or min(ys)) - 2
    hi_y = max(ys) + 2.5
    if hi_y - lo_y < 8:              # keep room for mode labels in short-range logs
        hi_y = lo_y + 8
    if low:
        axv.axhspan(lo_y, low, color=RED, alpha=0.10)
        axv.axhline(low, color=RED, lw=1, ls="--")

    # ---- one shared label grid for EVERY message in this chart --------------
    # Rows are fractions of the axis height (never data volts, so they stay put
    # for any battery size). A label takes the first row where its text box does
    # not touch a label already there - no log can make two messages overlap.
    label_rows = [0.88, 0.73, 0.58, 0.43, 0.28, 0.13]   # 6 rows, clear gap each
    placed = [[] for _ in label_rows]
    if it is not None and xs:
        xspan = max(xs[-1] - xs[0], 1.0) * 1.1
    else:
        xspan = max((xs[-1] - xs[0]) if xs else 0, t_end or 0, 1.0) * 1.1

    def put_label(text, xpos, color, fontsize=6, bold=False, ha="center"):
        half = len(text) * 3.9 * (fontsize / 6.0) / (max(w, 0.1) * 595) * xspan / 2
        if ha == "left":
            lo, hi = xpos, xpos + 2 * half
        elif ha == "right":
            lo, hi = xpos - 2 * half, xpos
        else:
            lo, hi = xpos - half, xpos + half
        for k, yy in enumerate(label_rows):
            if all(hi < a or lo > b for a, b in placed[k]):
                placed[k].append((lo, hi))
                break
        else:
            yy = label_rows[-1]
        axv.text(xpos, yy, text, ha=ha, va="top", fontsize=fontsize,
                 color=color, fontweight="bold" if bold else "normal",
                 transform=axv.get_xaxis_transform())

    # Short labels only - a crash log has many readings, long text makes a mess.
    imp = info.get("impact_t")
    for lbl, tt in (("takeoff", t_off), ("landing", t_end)):
        if tt is not None:
            axv.axvline(tt, color=MUTE, lw=0.8, ls=":")
            # On a crash, landing is the same moment as impact - skip the text
            # so it never sits next to "impact = RESULT" / warn level.
            if not (lbl == "landing" and imp is not None):
                put_label(" " + lbl, tt, MUTE, fontsize=7, ha="left")
    if imp is not None and math.isfinite(ts):
        it = (imp - ts) / 1e6
        x_right = xs[-1] if xs else it
        if x_right > it:
            axv.axvspan(it, x_right, color=RED, alpha=0.06)   # crash RESULT zone
        axv.axvline(it, color=RED, lw=1, ls="--")
        near_end = bool(xs) and it > xs[0] + (xs[-1] - xs[0]) * 0.55
        if near_end:
            put_label("impact = RESULT ", it, RED, fontsize=7, bold=True, ha="right")
        else:
            put_label(" impact = RESULT", it, RED, fontsize=7, bold=True, ha="left")
    if low:
        put_label(f" warn {low:.1f}V", xs[-1], RED, fontsize=7, ha="right")

    # Mode bands: show WHEN each flight mode was active (Loiter / RTL / Land...).
    modes = info.get("modes", [])
    mcolor = {"RTL": RED, "Land": AMBER, "Smart RTL": RED, "Auto": GREEN,
              "Loiter": TEAL, "Stabilize": MUTE, "Manual (Stabilize)": MUTE,
              "Alt Hold": TEAL, "Guided": GREEN}
    # Every mode gets its own band AND its own label - repeated Loiter sessions
    # are kept on purpose (they show re-arming). Short text + the label grid
    # below make sure two labels never touch, however many modes a log has.
    for i, md in enumerate(modes):
        a = max(0.0, md["rel"])          # clamp pre-takeoff modes to the start
        b = modes[i + 1]["rel"] if i + 1 < len(modes) else (t_end if t_end is not None else (xs[-1] if xs else a))
        b = max(0.0, b)
        if xs:
            b = min(b, xs[-1])
            a = min(a, xs[-1])
        if b <= a:
            b = a + 1
        col = mcolor.get(md["name"], MUTE)
        axv.axvspan(a, b, color=col, alpha=0.05)
        label = md["name"].upper()
        if md["rel"] >= 0:
            label += f" {md['rel']:.0f}s"
        put_label(label, (a + b) / 2, col, fontsize=7, bold=True, ha="center")
        if md["reason"] not in ("normal", "pilot (RC)"):
            axv.axvline(a, color=col, lw=0.9, ls="--")
    axv.fill_between(xs, lo_y, ys, color=TEAL, alpha=0.07)
    axv.plot(xs, ys, color=TEAL, lw=1.8)
    axv.set_ylim(lo_y, hi_y)
    axv.set_ylabel("Battery (volts)", fontsize=8, color=MUTE)
    plt.setp(axv.get_xticklabels(), visible=False)
    style_ax(axv)
    if "curr" in series and series["curr"][0]:
        cx, cy = series["curr"]
        if it is not None:
            keep = [(a, b) for a, b in zip(cx, cy) if a <= it + 0.25]
            if len(keep) > 5:
                cx = [p[0] for p in keep]
                cy = [p[1] for p in keep]
        axc.fill_between(cx, cy, color=ORANGE, alpha=0.25)
        axc.plot(cx, cy, color=ORANGE, lw=1.1)
        ip = max(range(len(cy)), key=lambda k: cy[k])
        axc.plot(cx[ip], cy[ip], "o", color=RED, ms=3.5, zorder=5)
        if imp is not None and math.isfinite(ts):
            axc.axvline((imp - ts) / 1e6, color=RED, lw=1, ls="--")
    axc.set_ylabel("Motors (amps)", fontsize=8, color=MUTE)
    axc.set_xlabel("seconds since the motors started", fontsize=8, color=MUTE)
    style_ax(axc)


def charge_strip(fig, c, info):
    """Chhota charge/discharge hisaab headline ke neeche: icon + ek line.

    Icon ka fill = capacity bachi hui (100 - used)%. Rang neutral teal hai
    taaki battery problem wale red pill se confuse na ho — asal verdict
    upar pill aur neeche wale purane chart se hi aata hai.
    """
    m = info.get("m", {})
    if "used_pct" not in m:
        return
    used_pct = float(m["used_pct"])
    if used_pct < 1:
        left_txt = "99%+"
        frac = 0.995
        used_txt = "<1%"
    else:
        left_txt = f"{max(0.0, 100.0 - used_pct):.0f}%"
        frac = max(0.0, min(1.0, (100.0 - used_pct) / 100.0))
        used_txt = f"{used_pct:.0f}%"
    if m.get("used_mah") is not None:
        text = (f"discharge {float(m['used_mah']) / 1000:.1f} Ah ({used_txt})"
                f" · charge left {left_txt}")
    else:
        text = f"discharge {used_txt} · charge left {left_txt}"
    bw, bh = 0.050, 0.0155
    ix = 0.072                      # headline ke neeche, left se shuru
    tw = _text_width_in(text, 8.6, weight="normal") / 8.27
    if ix + bw + 0.010 + tw > 0.920:
        text = f"{used_txt} used · {left_txt} left"
        tw = _text_width_in(text, 8.6, weight="normal") / 8.27
        if ix + bw + 0.010 + tw > 0.920:
            return
    by = 0.792 - bh / 2
    fig.add_artist(FancyBboxPatch((ix, by), bw, bh, boxstyle="round,pad=0,rounding_size=0.002",
                                  transform=fig.transFigure, fc="white", ec="#B9C4CF", lw=1.1, zorder=2))
    fig.add_artist(FancyBboxPatch((ix + bw + 0.0012, by + bh * 0.24), 0.0045, bh * 0.52,
                                  boxstyle="round,pad=0,rounding_size=0.0008",
                                  transform=fig.transFigure, fc="#B9C4CF", ec="none", zorder=2))
    if frac > 0.02:
        ins = 0.0018
        fig.add_artist(FancyBboxPatch((ix + ins, by + ins), max(0.004, (bw - 2 * ins) * frac),
                                      bh - 2 * ins, boxstyle="round,pad=0,rounding_size=0.0012",
                                      transform=fig.transFigure, fc=TEAL, ec="none", zorder=3))
    fig.text(ix + bw + 0.010, 0.7885, text, fontsize=8.6, color=MUTE)


def vibe_card(fig, c, info):
    """Vibration card: one big number and a green / amber / red gauge."""
    x, y, w, h = 0.05, 0.285, 0.44, 0.265
    card_head(fig, x, y, w, h, c)
    m = info.get("m", {})
    if "max_vibe" not in m:
        yy = y + h - 0.076
        for t in c["lines"]:
            for ln in textwrap.wrap(t, 46):
                fig.text(x + 0.022, yy, ln, fontsize=8.6, color=INK)
                yy -= 0.0165
        return
    v = float(m["max_vibe"])
    good, bad = LIMITS["vibe_good"], LIMITS["vibe_bad"]
    col = ST[c["status"]]
    num = f"{v:.0f}"
    fig.text(x + 0.022, y + h - 0.098, num, fontsize=26, fontweight="bold", color=col)
    lx = x + 0.022 + _text_width_in(num, 26) / 8.27 + 0.010
    fig.text(lx, y + h - 0.086, "worst shaking", fontsize=9, color=MUTE)
    fig.text(lx, y + h - 0.104, f"safe under {good:.0f}", fontsize=8.2, color=MUTE)
    gx, gy, gw, gh = x + 0.025, y + 0.075, w - 0.05, 0.030
    box(fig, gx, gy, gw * good / 100.0, gh, GREEN, r=0.006)
    box(fig, gx + gw * good / 100.0, gy, gw * (bad - good) / 100.0, gh, AMBER, r=0.0)
    box(fig, gx + gw * bad / 100.0, gy, gw * (100.0 - bad) / 100.0, gh, RED, r=0.006)
    frac = min(1.0, max(0.0, v / 100.0))
    mx = gx + gw * frac
    fig.add_artist(plt.Line2D([mx, mx], [gy - 0.010, gy + gh + 0.010], color=INK, lw=1.8,
                              transform=fig.transFigure, zorder=3))
    fig.add_artist(Circle((mx, gy + gh + 0.010), 0.0035, transform=fig.transFigure,
                          fc=INK, ec="none", zorder=3))
    for xx, lbl, al in ((0.0, "0", "left"), (good / 100.0, f"{good:.0f}", "center"),
                        (bad / 100.0, f"{bad:.0f}", "center"), (1.0, "100", "right")):
        fig.text(gx + gw * xx, gy - 0.013, lbl, fontsize=7, color=MUTE, ha=al)
    clip_line = next((t for t in c["lines"] if "limit" in t.lower()), None)
    fig.text(x + 0.025, gy - 0.033, clip_line or "No sensor limit hit.",
             fontsize=8, color=MUTE)


def motor_chart(fig, series, x, y, w, h):
    if "motors" not in series:
        return
    ax = fig.add_axes([x, y, w, h])
    m = series["motors"]
    avg = mean(m)
    cols = [GREEN if abs(v - avg) / avg < 0.05 else AMBER for v in m]
    ax.bar([f"M{k + 1}" for k in range(len(m))], m, color=cols, width=0.62)
    ax.axhspan(avg * 0.95, avg * 1.05, color=GREEN, alpha=0.10)
    ax.axhline(avg, color=NAVY, lw=0.9, ls="--")
    ax.set_ylim(1000, 2000)
    for k, v in enumerate(m):
        ax.text(k, v + 20, f"{v:.0f}", ha="center", fontsize=7.5, color=INK)
    ax.set_xlabel("motor number (dashed line = average)", fontsize=8, color=MUTE)
    style_ax(ax)


def mini_bar(fig, x, y, w, label, value, maximum, good, text):
    """Small filled bar for the text-only GPS card."""
    box(fig, x, y, w, 0.009, LIGHT, r=0.0045)
    frac = min(1.0, max(0.0, value / maximum)) if maximum else 0.0
    if frac > 0:
        box(fig, x, y, max(0.008, w * frac), 0.009, GREEN if good else AMBER, r=0.0045)
    fig.text(x, y + 0.0115, f"{label}: {text}", fontsize=7, color=MUTE)


def _text_width_in(text, fontsize, weight="bold"):
    """Rendered text width in inches, so the metadata can be fitted safely."""
    from matplotlib.font_manager import FontProperties
    from matplotlib.textpath import TextPath
    return TextPath((0, 0), text, size=fontsize,
                    prop=FontProperties(weight=weight)).get_extents().width / 72.0


def draw_report(fname, rows, info, series):
    cards = build_cards(rows, info)
    by = {c["title"]: c for c in cards}
    v = verdict(rows)
    vcol = {"HEALTHY": GREEN, "CHECK ITEMS": AMBER, "NEEDS ATTENTION": RED}[v]
    vtxt = {"HEALTHY": "ALL GOOD", "CHECK ITEMS": "CHECK ITEMS", "NEEDS ATTENTION": "NEEDS ATTENTION"}[v]
    score = health_score(rows)
    fig = plt.figure(figsize=(8.27, 11.69))
    sub_parts = [info["drone"], info["date"] or "date unknown", f"flew {info['flight']:.0f} seconds"]
    header(fig, "Drone Health Report", "   |   ".join(sub_parts),
           score=score, pill=vtxt, pill_color=vcol)
    ok = sum(1 for c in cards if c["status"] == "pass")
    bad = [c for c in cards if c["status"] != "pass"]
    box(fig, 0.061, 0.897, 0.009, 0.009, vcol, r=0.0045)
    # Plain-language overall answer: what happened and whether to fly.
    if not bad:
        summary_main = f"All {len(cards)} checks passed - no action needed."
    else:
        n = len(bad)
        verb = "needs" if n == 1 else "need"
        if any(c["status"] == "fail" for c in bad):
            summary_main = f"{n} of {len(cards)} checks {verb} attention - do not fly."
        else:
            summary_main = f"{n} of {len(cards)} checks {verb} a look before flying."
    fig.text(0.079, 0.894, summary_main, fontsize=11.5, fontweight="bold", color=INK)
    meta_parts = []
    if info.get("serial"):
        meta_parts.append(f"S.No. : {info['serial']}")
    if info.get("pilot"):
        meta_parts.append(f"Pilot Name: {info['pilot']}")
    if meta_parts:
        meta = "   |   ".join(meta_parts)
        right_x = 0.939                      # inside the 0.94 page margin
        left_end = 0.079 * 8.27 + _text_width_in(summary_main, 11.5)
        avail = (right_x - 0.012) * 8.27 - left_end
        fontsize = 11.5
        while fontsize > 7.5 and _text_width_in(meta, fontsize) > avail:
            fontsize -= 0.5
        if _text_width_in(meta, fontsize) > avail:
            while len(meta) > 10 and _text_width_in(meta + "...", fontsize) > avail:
                meta = meta[:-1]
            meta = meta.rstrip() + "..."
        fig.text(right_x, 0.894, meta, fontsize=fontsize, fontweight="bold",
                 color=INK, ha="right")
    # Flight story strip: kept well below the summary line so nothing touches.
    story = flight_story(info, series, rows)
    if story:
        box(fig, 0.061, 0.864, 0.878, 0.015, LIGHT, r=0.004)
        box(fig, 0.061, 0.864, 0.004, 0.015, vcol, r=0.002)
        fig.text(0.074, 0.867, textwrap.shorten(story, width=115, placeholder=" ..."),
                 fontsize=8.2, color=INK)

    # Compact flight location: place name, coordinates and GPS altitude.
    loc = info.get("location")
    if loc:
        # Some place names (e.g. in China) contain characters our font cannot
        # print; keep the ASCII part so the line never shows empty boxes.
        place = "".join(ch for ch in (loc["place"] or "") if ord(ch) < 128).strip(" ,-")
        loc_line = (f"Location: {place or 'place name unavailable'}   |   "
                    f"Lat {loc['lat']:.5f}, Lon {loc['lng']:.5f}   |   "
                    f"Alt {loc['alt']:.0f} m")
    else:
        loc_line = "Location: not available (no GPS fix in this log)"
    fig.text(0.061, 0.0905, textwrap.shorten(loc_line, width=128, placeholder=" ..."),
             fontsize=7.4, color=MUTE)

    if "Battery" in by:
        card_frame(fig, 0.05, 0.565, 0.90, 0.295, by["Battery"], 98, extra=0.011)
        charge_strip(fig, by["Battery"], info)
        battery_chart(fig, series, info, 0.12, 0.593, 0.80, 0.121)
    else:
        missing_card(fig, 0.05, 0.565, 0.90, 0.295, "Battery",
                     "No battery data in this log",
                     "This log did not record battery voltage or current, "
                     "so the battery check could not run.", 98)
    if "Shaking (vibration)" in by:
        vibe_card(fig, by["Shaking (vibration)"], info)
    else:
        missing_card(fig, 0.05, 0.285, 0.44, 0.265, "Shaking (vibration)",
                     "No vibration data in this log",
                     "This log has no vibration readings, so the shaking check could not run.")
    if "Motors" in by:
        card_frame(fig, 0.51, 0.285, 0.44, 0.265, by["Motors"], 46)
        motor_chart(fig, series, 0.56, 0.325, 0.37, 0.11)
    else:
        if str(info.get("firmware", "")).startswith("PX4"):
            missing_card(fig, 0.51, 0.285, 0.44, 0.265, "Motors",
                         "Motor check not used for PX4 logs",
                         "PX4 motor outputs use a different scale, so the "
                         "ArduPilot motor limit was not applied.")
        else:
            missing_card(fig, 0.51, 0.285, 0.44, 0.265, "Motors",
                         "No motor data in this log",
                         "This log has no motor outputs recorded, so the motor check could not run.")
    if "GPS" in by:
        card_frame(fig, 0.05, 0.105, 0.44, 0.165, by["GPS"], 46)
        mm = info.get("m", {})
        if "max_hdop" in mm:
            hd = float(mm["max_hdop"])
            acc = "good" if hd <= 1.5 else "fair" if hd <= 2.5 else "poor"
            mini_bar(fig, 0.075, 0.146, 0.36, "GPS accuracy", hd, 3.0, hd <= 1.5,
                     f"{mm['max_hdop']} ({acc})")
        if "min_sats" in mm:
            st_ = int(mm["min_sats"])
            mini_bar(fig, 0.075, 0.116, 0.36, "Satellites", st_, 30, st_ >= 10,
                     f"{st_} (need 10+)")
    else:
        missing_card(fig, 0.05, 0.105, 0.44, 0.165, "GPS",
                     "No GPS data in this log",
                     "This log has no GPS fix, so the GPS check could not run.")
    if "Warnings" in by:
        card_frame(fig, 0.51, 0.105, 0.44, 0.165, by["Warnings"], 46)
    else:
        missing_card(fig, 0.51, 0.105, 0.44, 0.165, "Warnings",
                     "No warning data in this log",
                     "No warning messages were recorded in this log.")
    fig.add_artist(plt.Line2D([0.06, 0.94], [0.080, 0.080], color=LINE, lw=0.9,
                              transform=fig.transFigure, zorder=-4))
    fig.text(0.06, 0.064, "Green = OK. Amber = check. Red = problem. Voltage dips under load are normal.",
             fontsize=8, color=MUTE)
    fig.text(0.06, 0.046, "Limits: ArduPilot Vibration / Battery Failsafe / GPS docs (starting values - tune to our fleet).",
             fontsize=7.5, color=MUTE)
    return fig


# ============================================================================
# 3b. PAGE 2: what happened and why (simple words)
# ============================================================================
CRIT_PREFIX = ("FRAME_", "MOT_", "ATC_", "PSC_", "ACRO_")
CRIT_SKIP = ("MOT_THST_HOVER", "MOT_HOVER_LEARN")   # learned values, change with weight


def critical_diff(params, ref):
    """Settings that decide how motors are driven, compared with a healthy drone."""
    out = []
    for k in sorted(set(params) & set(ref)):
        crit = k.startswith(CRIT_PREFIX) and k not in CRIT_SKIP
        crit = crit or (k.startswith("SERVO") and k.endswith(("_FUNCTION", "_REVERSED"))
                        and k[5:6].isdigit() and int(k[5:].split("_")[0]) <= 8)
        if crit and not math.isclose(params[k], ref[k], rel_tol=1e-5, abs_tol=1e-9):
            out.append((k, ref[k], params[k]))
    return out


def explain(log, info, rows, metrics, ref_params=None):
    """Build the text of page 2 from the log, in simple words."""
    t0 = info["t0"]
    ts = info["ts"] if math.isfinite(info["ts"]) else t0
    te = info["te"] if math.isfinite(info["te"]) else t0
    t_to = info.get("t_to", ts)
    S = lambda t: (t - ts) / 1e6
    msgs = log.get("MSG", [])
    cards = build_cards(rows, info)

    # ---------- timeline: (seconds, text, kind) ----------
    tl = []
    if info["flight"] > 0:
        tl.append((0.0, "Motors start spinning", "info"))
    if t_to > ts:
        tl.append((S(t_to), "Takeoff", "info"))
    for e in log.get("EV", []):
        if e["Id"] in (10, 15) and S(e["TimeUS"]) > -30:
            tl.append((S(e["TimeUS"]), "Drone armed", "info"))
        elif e["Id"] == 11 and S(e["TimeUS"]) > -30:
            tl.append((S(e["TimeUS"]), "Motors off", "info"))
    # Show when the flight mode changed - especially RTL and who/what caused it.
    for md in info.get("modes", []):
        rsn = md.get("reason", "normal")
        if rsn in ("normal", "pilot (RC)"):
            txt = f"Mode: {md['name']}"
        else:
            txt = f"Mode: {md['name']} ({rsn})"
        tl.append((max(0.0, S(md["t"])), txt, "warn" if rsn != "normal" else "info"))
    words = ("fail", "error", "lost", "failsafe", "empty", "crash", "glitch", "compass", "tank", "thrust")
    for m in msgs:
        low = m["Message"].lower()
        if S(m["TimeUS"]) >= -1 and any(w in low for w in words):
            kind = "bad" if low.startswith("crash") else "warn" if ("glitch" in low or "compass" in low) else "info"
            tl.append((S(m["TimeUS"]), simple_msg(m["Message"]), kind))

    impact = info.get("impact_t")
    crash_t = next((m["TimeUS"] for m in msgs if m["Message"].startswith("Crash")), None)
    if crash_t is None and impact is not None:
        crash_t = impact   # attitude flip / impact spike proves a crash
    thrust_loss = any("thrust loss" in m["Message"].lower() for m in msgs)
    warn_t = next((m["TimeUS"] for m in msgs if "glitch" in m["Message"].lower()
                   or "compass" in m["Message"].lower()), None)
    crash = crash_t is not None

    # ---------- when did control start to go wrong? ----------
    att = [r for r in log.get("ATT", []) if t_to - 0.5e6 <= r["TimeUS"] <= te + 1e6]
    div = next((r for r in att if max(abs(r["Roll"] - r["DesRoll"]), abs(r["Pitch"] - r["DesPitch"])) > 20), None)
    ev, causes, notcause, checks = [], [], [], []
    hi = lo = "?"
    if div:
        td = div["TimeUS"]
        after = (td - t_to) / 1e6
        tl.append((S(td), "Control lost: drone tilts the wrong way", "bad"))
        win = [r for r in att if td <= r["TimeUS"] <= td + 1.0e6]
        worst = max(win, key=lambda r: max(abs(r["Roll"] - r["DesRoll"]), abs(r["Pitch"] - r["DesPitch"])))
        pitch_axis = abs(worst["Pitch"] - worst["DesPitch"]) >= abs(worst["Roll"] - worst["DesRoll"])
        axis, des, act = (("pitch", worst["DesPitch"], worst["Pitch"]) if pitch_axis
                          else ("roll", worst["DesRoll"], worst["Roll"]))
        opposite = abs(des) > 3 and des * act < 0
        rcin = log.get("RCIN") or [{"TimeUS": td, "C1": 1500, "C2": 1500}]
        rc = min(rcin, key=lambda r: abs(r["TimeUS"] - td))
        centred = abs(rc.get("C1", 1500) - 1500) < 100 and abs(rc.get("C2", 1500) - 1500) < 100
        ev.append(f"The drone tilted away from its target just {after:.1f} s after takeoff.")
        ev.append(f"It was told to {axis} {des:+.0f} degrees but went {act:+.0f} degrees"
                  + (", the opposite way." if opposite else "."))
        if centred:
            ev.append("The pilot's sticks were centred, so the pilot did not cause the tilt.")
        n_m = {"QUAD": 4, "HEXA": 6, "OCTA": 8, "Y6": 6, "OCTAQUAD": 8}.get(info["frame"].split("/")[0], 6)
        keys = [f"C{k + 1}" for k in range(n_m)]
        keys = [k for k in keys if any(k in r for r in log.get("RCOU", []))]
        mw = [r for r in log.get("RCOU", []) if td <= r["TimeUS"] <= td + 0.7e6]
        if mw and keys:
            avg = {}
            for k in keys:
                vals = [r[k] for r in mw if k in r]
                if vals:
                    avg[k] = mean(vals)
            if avg:
                hi, lo = max(avg, key=avg.get)[1:], min(avg, key=avg.get)[1:]
                a_end = min(att, key=lambda r: abs(r["TimeUS"] - (td + 0.7e6)))
                e_end = max(abs(a_end["Roll"] - a_end["DesRoll"]), abs(a_end["Pitch"] - a_end["DesPitch"]))
                e_start = max(abs(div["Roll"] - div["DesRoll"]), abs(div["Pitch"] - div["DesPitch"]))
                if e_end > e_start:
                    ev.append(f"Motor {hi} ran flat out and motor {lo} ran at minimum, but the tilt only grew.")
        flip = max([r for r in att if td <= r["TimeUS"] <= td + 3e6], key=lambda r: abs(r["Roll"]))
        if abs(flip["Roll"]) > 90:
            ev.append("The drone ended up upside down.")
        if warn_t:
            ev.append("The GPS/compass warning came after the tilt, so it is a result, not the cause."
                      if warn_t > td else "The GPS/compass warning came BEFORE the tilt: check the compass and wiring.")
        vb = [r for r in log.get("VIBE", []) if r["IMU"] == 0]
        if vb:
            vm = max(vb, key=lambda r: max(r["VibeX"], r["VibeY"], r["VibeZ"]))
            if impact and vm["TimeUS"] >= impact:
                notcause.append(f"Shaking ({max(vm['VibeX'], vm['VibeY'], vm['VibeZ']):.0f}) came at impact - "
                                "the drone hitting the ground, not a problem before the flight.")
            elif vm["TimeUS"] > td:
                notcause.append("Shaking: the peak came after the tilt started.")
        brown = info.get("brownout_v")
        if brown is not None:
            notcause.append(f"Voltage dropped to {brown:.1f} V only AFTER impact - "
                            "a sensor brownout from power loss, not a battery that failed in flight.")
        if crash and after < 3 and centred:
            if opposite:
                causes.append(("Wrong motor wiring or wrong propeller direction",
                               ["Common after a motor, ESC or propeller was changed. "
                                "The drone tilted the opposite way to what it was told."]))
            causes.append(("One motor, ESC or propeller is weak",
                           [f"Check motor {lo} and motor {hi} first."
                            + (" The log also has a thrust-loss message." if thrust_loss else "")]))
            causes.append(("Loose arm or badly fixed tank", ["Less likely, the tank was empty."]))
        elif crash:
            causes.append(("Control was lost in flight", ["The log does not show a clear cause. Inspect the drone."]))
    elif crash:
        causes.append(("A crash was detected", ["The log has no clear starting point. Inspect the drone."]))

    # ---------- what was fine / what to do ----------
    fine = [c for c in cards if c["status"] == "pass"]
    if crash:
        names = [c["title"] for c in fine if c["title"] in ("Battery", "GPS")]
        if names:
            notcause.insert(0, " and ".join(names) + " were fine.")
        checks = ["Motor test in Mission Planner, props OFF: each motor on the right arm, right spin.",
                  "Check the propeller direction (CW / CCW) on every arm.",
                  f"Inspect motor {lo} and motor {hi}: wires, ESC, bearing." if div else
                  "Inspect every motor and ESC: wires, bearings.",
                  "Check arms, bolts, tank fixing, and what was changed before this flight."]
    else:
        notcause = [f"{c['head']}." for c in fine]
        checks = [f"{c['head']}: " + " ".join(l.lstrip("- ").rstrip(".") + "." for l in c["lines"][:2])
                  for c in cards if c["status"] != "pass"]
    if ref_params is not None:
        d = critical_diff(info["params"], ref_params)
        if d:
            checks.append("Settings that differ from the healthy drone: " + "; ".join(f"{k} {a:g} to {b:g}" for k, a, b in d[:5]))
        elif crash:
            notcause.append("Settings match the healthy drone, so look at the hardware.")

    tl = sorted(set(tl))
    if crash_t is not None:
        tl = [x for x in tl if x[0] <= S(crash_t) + 1.0]
    n_look = sum(1 for c in cards if c["status"] != "pass")
    if crash and div:
        summary = f"The drone lost control {(div['TimeUS'] - t_to) / 1e6:.1f} seconds after takeoff and crashed."
        sub = "Its safety check then stopped the motors."
    elif crash:
        summary, sub = "The drone crashed.", "Its safety check stopped the motors."
    else:
        summary = f"The flight went fine and lasted {info['flight']:.0f} seconds."
        sub = f"{n_look} thing{'s' if n_look != 1 else ''} to look at." if n_look else "Nothing to worry about."
    return {"crash": crash, "summary": summary, "sub": sub, "timeline": tl, "evidence": ev,
            "causes": causes, "notcause": notcause, "checks": checks}


def draw_explain(fname, info, ex):
    fig = plt.figure(figsize=(8.27, 11.69))
    v = info.get("verdict", "NEEDS ATTENTION" if ex["crash"] else "HEALTHY")
    pill = "CRASH" if ex["crash"] else {"HEALTHY": "FLIGHT OK", "CHECK ITEMS": "CHECK ITEMS",
                                       "NEEDS ATTENTION": "NEEDS ATTENTION"}.get(v, "FLIGHT OK")
    pill_col = RED if (ex["crash"] or v == "NEEDS ATTENTION") else AMBER if v == "CHECK ITEMS" else GREEN
    header(fig, "What happened?", f"{info['drone']}   |   {info['date'] or 'date unknown'}   |   {fname}",
           pill=pill, pill_color=pill_col)
    fig.text(0.06, 0.880, ex["summary"], fontsize=13, fontweight="bold", color=pill_col)
    fig.text(0.06, 0.861, ex["sub"], fontsize=9.5, color=MUTE)

    W, LH = 96, 0.0155
    blocks = [("Timeline  (seconds - mode changes show why)", "timeline", ex["timeline"])]
    if ex["evidence"]:
        blocks.append(("What the log shows", "bullets", ex["evidence"]))
    if ex["causes"]:
        blocks.append(("Most likely reason", "causes", ex["causes"]))
    if ex["notcause"]:
        blocks.append(("Result, not the cause" if ex["crash"] else "Looked fine",
                       "bullets", ex["notcause"]))
    if ex["checks"]:
        blocks.append(("Physical checks" if ex["crash"] else "Look at", "bullets", ex["checks"]))

    def height(kind, items):
        if kind == "timeline":
            return len(items) * 0.0178
        if kind == "bullets":
            return sum(len(textwrap.wrap(t, W)) for t in items) * LH + 0.004 * len(items)
        return sum(len(textwrap.wrap(t, W - 4)) * 0.0185 + sum(len(textwrap.wrap(d, W - 6)) for d in ds) * LH + 0.006
                   for t, ds in items)

    y = 0.835
    dotc = {"info": MUTE, "warn": AMBER, "bad": RED}
    for title, kind, items in blocks:
        h = height(kind, items) + 0.044
        if y - h < 0.032:
            break
        box(fig, 0.05, y - h, 0.90, h, CARD)
        fig.text(0.07, y - 0.024, title.upper(), fontsize=8, fontweight="bold", color=MUTE)
        yy = y - 0.046
        if kind == "timeline":
            for s, text, k in items:
                fig.text(0.07, yy, f"{s:5.1f} s", fontsize=8.6, color=MUTE)
                fig.add_artist(Circle((0.135, yy + 0.0045), 0.0045, transform=fig.transFigure, fc=dotc[k], ec="none", zorder=-4))
                fig.text(0.15, yy, text, fontsize=9, color=INK, fontweight="bold" if k != "info" else "normal")
                yy -= 0.0178
        elif kind == "bullets":
            for t in items:
                for n, ln in enumerate(textwrap.wrap(t, W)):
                    fig.text(0.07, yy, ("-  " if n == 0 else "    ") + ln, fontsize=8.8, color=INK)
                    yy -= LH
                yy -= 0.004
        else:
            for n, (t, ds) in enumerate(items, 1):
                for j, ln in enumerate(textwrap.wrap(t, W - 4)):
                    fig.text(0.07, yy, (f"{n}.  " if j == 0 else "     ") + ln, fontsize=9.2, fontweight="bold", color=INK)
                    yy -= 0.0185
                for d in ds:
                    for ln in textwrap.wrap(d, W - 6):
                        fig.text(0.095, yy, ln, fontsize=8.6, color=MUTE)
                        yy -= LH
                yy -= 0.006
        y -= h + 0.009
    fig.text(0.06, 0.022, "The log shows what happened. Only a physical check of the drone can confirm why.",
             fontsize=8, color=MUTE)
    return fig



# ============================================================================
# 4. MAIN
# ============================================================================
def process(log_path, out_path, ref_params=None, pilot="", serial=""):
    log = read_log(log_path)
    rows, info, series, metrics = analyse(log)
    if pilot:
        info["pilot"] = pilot
    if serial:
        info["serial"] = serial
    if not info["date"]:  # no GPS time: use the file's modified time
        info["date"] = datetime.fromtimestamp(Path(log_path).stat().st_mtime).strftime("%Y-%m-%d %H:%M")
    ex = explain(log, info, rows, metrics, ref_params)
    info["crash"] = ex["crash"]
    v = verdict(rows)
    info["verdict"] = v
    # Explanation page is made only for a crash - never for a normal flight.
    explain_file = Path(out_path).with_name(Path(out_path).stem.removesuffix("_report") + "_explain.pdf")
    info["explain_file"] = explain_file.name if ex["crash"] else None
    page1 = draw_report(Path(log_path).name, rows, info, series)
    with PdfPages(out_path) as pdf:
        pdf.savefig(page1)
    if ex["crash"]:
        page2 = draw_explain(Path(log_path).name, info, ex)
        with PdfPages(explain_file) as pdf:
            pdf.savefig(page2)
    plt.close("all")
    metrics["drone"], metrics["date"], metrics["crash"] = info["drone"], info["date"], int(ex["crash"])
    return verdict(rows), metrics


def write_trends(path, summary):
    """One page per drone that has 2 or more logs: key numbers over time."""
    by_drone = {}
    for s in summary:
        by_drone.setdefault(s["drone"], []).append(s)
    pages = {d: sorted(v, key=lambda s: s["date"]) for d, v in by_drone.items() if len(v) >= 2}
    if not pages:
        return False
    plots = [("max_vibe", "Max vibration (m/s/s)"), ("sag_pct", "Battery sag (%)"),
             ("imbalance_pct", "Motor imbalance (%)"), ("min_v_flight", "Lowest voltage in flight (V)")]
    with PdfPages(path) as pdf:
        for drone, logs in pages.items():
            fig, axes = plt.subplots(2, 2, figsize=(8.27, 6))
            fig.suptitle(f"Trend: {drone}  ({len(logs)} logs)", fontweight="bold")
            labels = [s["date"][:10] or s["file"] for s in logs]
            for ax, (key, title) in zip(axes.flat, plots):
                ys = [s.get(key) for s in logs]
                xs = [k for k, y in enumerate(ys) if y is not None]
                ax.plot(xs, [ys[k] for k in xs], marker="o", color="#0b63ce")
                ax.set_title(title, fontsize=9)
                ax.set_xticks(range(len(labels)))
                ax.set_xticklabels(labels, rotation=45, ha="right", fontsize=7)
                ax.grid(alpha=0.25)
            fig.tight_layout(rect=[0, 0, 1, 0.95])
            pdf.savefig(fig)
            plt.close(fig)
    return True


def main():
    ap = argparse.ArgumentParser(description="One-page flight-log health report")
    ap.add_argument("path", help="a .bin/.ulg log file, or a folder of logs")
    ap.add_argument("-o", "--output", help="output PDF (single file mode)")
    ap.add_argument("--drones", help="drones.csv with board_id,name (default: next to this script)")
    ap.add_argument("--ref", help="a log of a HEALTHY drone of the same type, to compare settings")
    ap.add_argument("--json", metavar="FILE", help="also write the batch summary as JSON")
    ap.add_argument("--pilot", default="", help="pilot name to print on the report")
    ap.add_argument("--serial", default="", help="drone serial number to print on the report")
    a = ap.parse_args()
    reg = Path(a.drones) if a.drones else Path(__file__).with_name("drones.csv")
    if reg.exists():
        load_drones(reg)
    ref_params = None
    if a.ref:
        ref_params = {x["Name"]: x["Value"] for x in read_log(a.ref).get("PARM", [])}
    meta = {"pilot": (a.pilot or "").strip(), "serial": (a.serial or "").strip()}
    p = Path(a.path)
    if p.is_dir():
        out_dir = p / "reports"
        out_dir.mkdir(exist_ok=True)
        summary = []
        # Some logs are exported with an uppercase extension; include both.
        logs = sorted({*p.glob("*.bin"), *p.glob("*.BIN"),
                       *p.glob("*.ulg"), *p.glob("*.ULG")})
        for f in logs:
            try:
                v, m = process(f, out_dir / (f.stem + "_report.pdf"), ref_params, meta["pilot"], meta["serial"])
                summary.append({"file": f.name, "verdict": v, **m})
                print(f"{f.name}: {m['drone']}: {v}")
            except Exception as e:  # keep going if one log is broken
                print(f"{f.name}: skipped ({e})")
        if summary:
            summary.sort(key=lambda s: (s["drone"], s["date"]))
            first = ["drone", "date", "file", "verdict"]
            cols = first + sorted({k for s in summary for k in s} - set(first))
            with open(out_dir / "summary.csv", "w", newline="") as fh:
                w = csv.DictWriter(fh, fieldnames=cols)
                w.writeheader()
                w.writerows(summary)
            print("Wrote", out_dir / "summary.csv")
            if a.json:
                with open(a.json, "w", encoding="utf-8") as fh:
                    json.dump(summary, fh, indent=2, sort_keys=True)
                print("Wrote", a.json)
            if write_trends(out_dir / "trends.pdf", summary):
                print("Wrote", out_dir / "trends.pdf")
            n_ok = sum(1 for s in summary if s["verdict"] == "HEALTHY")
            n_crash = sum(1 for s in summary if s.get("crash"))
            print(f"Batch summary: {len(summary)} logs | healthy {n_ok} | "
                  f"check/attention {len(summary) - n_ok} | crash {n_crash}")
    else:
        out = Path(a.output) if a.output else p.with_name(p.stem + "_report.pdf")
        v, m = process(p, out, ref_params, meta["pilot"], meta["serial"])
        print(f"{p.name}: {m['drone']}: {v}  ->  {out}")


# CLI runs BEFORE the desktop UI imports. Headless servers (Render, etc.) do
# not ship tkinter, and the command line never needs it.
if __name__ == "__main__" and len(sys.argv) > 1:
    sys.exit(main())

# ---- desktop UI imports ---------------------------------------------------
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
from matplotlib.markers import MarkerStyle
from matplotlib.path import Path as MplPath
from matplotlib.patches import FancyArrowPatch
from matplotlib.transforms import Affine2D
import matplotlib.patheffects as pe

# Small quadcopter icon: 4 rotor discs, arms, body and a nose that shows heading.
def _circle_subpath(cx, cy, r, n=12):
    vs = [(cx + r * math.cos(2 * math.pi * k / n),
           cy + r * math.sin(2 * math.pi * k / n)) for k in range(n)]
    vs.append(vs[0])                     # CLOSEPOLY needs its own vertex slot
    cs = [MplPath.MOVETO] + [MplPath.LINETO] * (n - 1) + [MplPath.CLOSEPOLY]
    return vs, cs


def _build_drone_icon():
    vs, cs = [], []

    def add(sub_vs, sub_cs):
        vs.extend(sub_vs)
        cs.extend(sub_cs)

    def poly(points):
        add(points, [MplPath.MOVETO] + [MplPath.LINETO] * (len(points) - 2)
            + [MplPath.CLOSEPOLY])

    # Nose (forward direction) and centre body.
    poly([(0, 1.16), (-0.19, 0.76), (0.19, 0.76)])
    poly([(0, 0.52), (0.32, 0.08), (0, -0.36), (-0.32, 0.08)])
    # Four arms + four rotor discs.
    for sx in (-1, 1):
        for sy in (-1, 1):
            dx, dy = sx * 0.7071, sy * 0.7071       # diagonal arm direction
            px, py = -dy * 0.075, dx * 0.075        # arm half-width
            poly([(dx * 0.10 + px, dy * 0.10 + py),
                  (dx * 0.62 + px, dy * 0.62 + py),
                  (dx * 0.62 - px, dy * 0.62 - py),
                  (dx * 0.10 - px, dy * 0.10 - py)])
            add(*_circle_subpath(sx * 0.72, sy * 0.72, 0.19))
    return MplPath(vs, cs)


DRONE_ICON = _build_drone_icon()


def drone_marker(heading):
    """Rotated drone marker. 0 deg = north (up); positive headings turn clockwise."""
    return MarkerStyle(DRONE_ICON, transform=Affine2D().rotate_deg(-heading))


try:
    from tkinterdnd2 import DND_FILES, TkinterDnD
    DND = True
except Exception:
    DND = False

NAVY, TEAL, GREEN, AMBER, RED = "#12263F", "#0E7C86", "#2E9E6B", "#E0A030", "#D64545"
PAGE_IN = (8.27, 11.69)   # A4 portrait - never let the tab stretch it wide


def drop_path(data):
    """Turn the dragged text '{C:\\path\\file.bin}' into a clean path."""
    s = str(data).strip()
    if s.startswith("{") and s.endswith("}"):
        s = s[1:-1]
    return s.split("} {")[0] if "} {" in s else s


class App:
    def __init__(self, root):
        self.root = root
        self.root.title("Drone Health Report")
        self.root.geometry("950x980")
        self.root.minsize(780, 700)
        self.root.configure(bg="#EEF2F6")

        self.fig1 = self.fig2 = None
        self.current_path = None
        self.ctx = None          # log context, kept until Save PDF builds page 2
        self.verdict = ""
        self.score = 0.0
        self.map_fig = None      # 3rd tab: flight replay
        self.map_pts = []
        self.map_modes = []
        self.map_idx = 0
        self.map_timer = None
        self.map_playing = False
        self.map_setting = False
        self.map_speed = tk.StringVar(value="1x")
        self.map_acc = 0.0       # fractional step accumulator for slow motion
        self.map_follow = tk.BooleanVar(value=True)
        self.map_loop = tk.BooleanVar(value=True)
        self.map_trail = None
        self.map_is3d = False
        self.map_info = None
        self.map_fields = {}
        self.map_sat_cache = None
        self.map_heading = None
        self.map_head_tip = None
        self.map_nav_arrow = None
        self.map_nav_txt = None
        self.map_drop = None
        self.map_alt_txt = None
        self.map_ground = 0.0
        self.map_limits = None
        self.map_limits0 = None
        self.map_full = False
        self.map_float = None
        self.map_span = (0.001, 0.001)

        self._build_ui()
        if DND:
            self.root.drop_target_register(DND_FILES)
            self.root.dnd_bind("<<Drop>>", self.on_drop)

    # ---------- UI ----------
    def _build_ui(self):
        top = tk.Frame(self.root, bg=NAVY, height=74)
        top.pack(fill="x")
        top.pack_propagate(False)

        tk.Label(top, text="  Drone Health Report",
                 font=("Segoe UI", 17, "bold"), fg="white", bg=NAVY).pack(side="left", pady=14)
        tk.Label(top, text="drop a .bin/.ulg log (or a folder of logs) below  |  reports appear instantly",
                 font=("Segoe UI", 9), fg="#AFC2D6", bg=NAVY).pack(side="left", pady=14)

        bar = tk.Frame(self.root, bg="#F8FAFC", height=46)
        bar.pack(fill="x")
        bar.pack_propagate(False)
        style = ttk.Style()
        style.configure("TButton", font=("Segoe UI", 9, "bold"), padding=5)

        ttk.Button(bar, text="Open Log", command=self.open_log).pack(side="left", padx=10, pady=8)
        ttk.Button(bar, text="Process All Logs", command=self.process_folder).pack(side="left", padx=4, pady=8)
        ttk.Button(bar, text="Save PDF", command=self.save_pdf).pack(side="left", padx=4, pady=8)
        ttk.Button(bar, text="Clear", command=self.clear).pack(side="left", padx=4, pady=8)

        self.status = tk.Label(bar, text="No log loaded", font=("Segoe UI", 9),
                               fg="#66717F", bg="#F8FAFC")
        self.status.pack(side="right", padx=12)

        self.drop_hint = tk.Label(
            self.root,
            text="Drop a flight log (.bin or .ulg) here\n...or drop a whole folder of logs\n...or click 'Process All Logs'",
            font=("Segoe UI", 15), fg="#8A97A6", bg="#EEF2F6", justify="center")
        self.drop_hint.pack(expand=True, fill="both")

        self.book = ttk.Notebook(self.root)
        self.tab1 = tk.Frame(self.book, bg="white")
        self.tab2 = tk.Frame(self.book, bg="white")
        self.tab3 = tk.Frame(self.book, bg="white")
        self.book.add(self.tab1, text="Health Report")
        self.book.add(self.tab2, text="Explanation")
        self.book.add(self.tab3, text="Flight Map")

        # Replay shortcuts only on the Flight Map tab, never inside text fields.
        self.root.bind("<Key>", self._map_key)

        self.footer = tk.Label(self.root, text="", font=("Segoe UI", 8),
                               fg="#66717F", bg="#EEF2F6", anchor="w",
                               wraplength=910, justify="left")
        self.footer.pack(fill="x", padx=12, pady=4)

    # ---------- events ----------
    def on_drop(self, event):
        p = Path(drop_path(event.data))
        if p.is_dir():
            self.process_folder(p)
        else:
            self.load(p)

    def open_log(self):
        p = filedialog.askopenfilename(
            title="Choose a flight log",
            filetypes=[("Flight logs", "*.bin *.BIN *.ulg *.ULG"),
                       ("ArduPilot logs", "*.bin *.BIN"),
                       ("PX4 ULog files", "*.ulg *.ULG"),
                       ("All files", "*.*")])
        if p:
            self.load(p)

    def process_folder(self, folder=None):
        """Batch mode: every .bin/.ulg in a folder -> its own PDF + summary + trends."""
        folder = Path(folder) if folder else Path(
            filedialog.askdirectory(title="Choose the folder containing flight logs") or "")
        if not folder.is_dir():
            return
        logs = sorted({*folder.glob("*.bin"), *folder.glob("*.BIN"),
                       *folder.glob("*.ulg"), *folder.glob("*.ULG")})
        if not logs:
            messagebox.showinfo("No logs found", f"No .bin/.ulg flight logs found in:\n{folder}")
            return

        self.clear()                      # hide any single-log view first
        out_dir = folder / "reports"
        out_dir.mkdir(exist_ok=True)
        summary, errors = [], []
        for i, f in enumerate(logs, 1):
            self.status.config(text=f"Processing {i}/{len(logs)}: {f.name} ...", fg=TEAL)
            self.root.update_idletasks()
            try:
                v, m = process(f, out_dir / (f.stem + "_report.pdf"))
                summary.append({"file": f.name, "verdict": v, **m})
            except Exception as e:
                errors.append(f"{f.name}: {e}")

        if summary:
            summary.sort(key=lambda s: (s.get("drone", ""), s.get("date", "")))
            first = ["drone", "date", "file", "verdict"]
            cols = first + sorted({k for s in summary for k in s} - set(first))
            with open(out_dir / "summary.csv", "w", newline="", encoding="utf-8") as fh:
                w = csv.DictWriter(fh, fieldnames=cols)
                w.writeheader()
                w.writerows(summary)
            write_trends(out_dir / "trends.pdf", summary)

        ok = sum(1 for s in summary if s["verdict"] == "HEALTHY")
        crashes = sum(1 for s in summary if s.get("crash"))
        self.status.config(text=f"Done: {len(summary)}/{len(logs)} reports ready",
                           fg=GREEN if not errors else AMBER)
        msg = (f"{len(summary)} report(s) generated in:\n{out_dir}\n\n"
               f"Healthy: {ok}   |   Check/attention: {len(summary) - ok}\n"
               f"Crash pages: {crashes} (explanation saved for each crash)")
        if errors:
            msg += f"\n\nSkipped {len(errors)} file(s):\n" + "\n".join(errors)
        messagebox.showinfo("Batch complete", msg)
        try:
            import os
            os.startfile(str(out_dir))    # open the reports folder for the user
        except Exception:
            pass

    def clear(self):
        self._map_stop()
        plt.close("all")
        self.fig1 = self.fig2 = self.map_fig = None
        self.map_pts = []
        self.ctx = None
        self.current_path = None
        for tab in (self.tab1, self.tab2, self.tab3):
            for w in tab.winfo_children():
                w.destroy()
        self.book.pack_forget()
        self.drop_hint.pack(expand=True, fill="both")
        self.status.config(text="No log loaded", fg="#66717F")
        self.footer.config(text="")

    # ---------- core ----------
    def load(self, path):
        p = Path(path)
        if not p.is_file() or p.suffix.lower() not in (".bin", ".log", ".ulg"):
            messagebox.showwarning("Unsupported file", "Please drop an ArduPilot .bin or PX4 .ulg flight log.")
            return
        self.status.config(text="Reading " + p.name + " ...", fg=TEAL)
        self.root.update_idletasks()
        try:
            plt.close("all")
            log = read_log(p)
            rows, info, series, metrics = analyse(log)
            if not info["date"]:
                info["date"] = datetime.fromtimestamp(p.stat().st_mtime).strftime("%Y-%m-%d %H:%M")
            ex = explain(log, info, rows, metrics)
            info["crash"] = ex["crash"]
            self.verdict = verdict(rows)
            info["verdict"] = self.verdict
            self.score = health_score(rows)
            stem = p.stem.removesuffix("_report")
            explain_file = p.with_name(stem + "_explain.pdf")
            info["explain_file"] = explain_file.name

            self.fig1 = draw_report(p.name, rows, info, series)
            self.fig2 = None          # page 2 is built only when Save PDF is clicked
            self.ctx = {"name": p.name, "info": info, "ex": ex}

            self._show(self.fig1, self.tab1)
            for w in self.tab2.winfo_children():
                w.destroy()
            note = ("Explanation page is created when you click Save PDF."
                    if info.get("crash") else
                    "No crash in this log - no explanation page is created.")
            tk.Label(self.tab2, text=note, font=("Segoe UI", 10), fg="#66717F",
                     bg="white", wraplength=700, justify="center").pack(expand=True)
            self.book.tab(1, state="normal")
            self._build_map(log, info)      # 3rd tab: takeoff -> landing replay
            self.book.tab(2, state="normal")

            self.drop_hint.pack_forget()
            self.book.pack(fill="both", expand=True, padx=10, pady=6)

            col = {"HEALTHY": GREEN, "CHECK ITEMS": AMBER, "NEEDS ATTENTION": RED}[self.verdict]
            self.status.config(text=f"{p.name}  |  {self.verdict}  |  {self.score:.1f}/5", fg=col)
            self.footer.config(
                text=f"{info['drone']}   |   {info['date']}   |   flew {info['flight']:.0f} s   |   "
                     f"mode: {mode_text(info)}   |   vibration {metrics.get('max_vibe', '-')}   |   "
                     f"sag {metrics.get('sag_pct', '-')}%   |   GPS {metrics.get('min_sats', '-')} sats   |   "
                     f"motor imbalance {metrics.get('imbalance_pct', '-')}%")
            self.current_path = p
        except Exception as e:
            self.status.config(text="Error", fg=RED)
            messagebox.showerror("Could not read log",
                                 f"{type(e).__name__}: {e}\n\nUse an ArduPilot .bin or PX4 .ulg log.")

    # ---------- 3rd tab: flight map / replay ----------
    def _map_stop(self):
        self.map_playing = False
        if self.map_timer is not None:
            try:
                self.root.after_cancel(self.map_timer)
            except Exception:
                pass
            self.map_timer = None

    def _build_map(self, log, info):
        """Left-side live reading + map canvas with 2D / 3D / Satellite views."""
        self._map_stop()
        for w in self.tab3.winfo_children():
            w.destroy()
        g = [r for r in log.get("GPS", []) if r.get("Lat") and r.get("Lng")]
        if len(g) < 2:
            tk.Label(self.tab3, text="No GPS track in this log - map replay unavailable.",
                     font=("Segoe UI", 11), fg="#66717F", bg="white").pack(expand=True)
            self.map_pts = []
            return
        ts = info["ts"] if math.isfinite(info["ts"]) else g[0]["TimeUS"]
        self.map_pts = [{"t": (r["TimeUS"] - ts) / 1e6, "lat": r["Lat"], "lng": r["Lng"],
                         "alt": r.get("Alt", 0), "spd": r.get("Spd", 0),
                         "hdg": r.get("GCrs", 0), "sats": r.get("NSats", 0),
                         "hdop": r.get("HDop", 0)} for r in g]
        self.map_modes = info.get("modes", [])
        self.map_info = info
        self.map_sat_cache = None
        self.map_idx = 0
        self.map_view = tk.StringVar(value="2D")
        pts = self.map_pts

        main = tk.Frame(self.tab3, bg="white")
        main.pack(fill="both", expand=True)

        # ---- neat reading panel on the LEFT corner ----
        left = tk.Frame(main, bg="#F4F7FA", width=210)
        left.pack(side="left", fill="y", padx=(8, 4), pady=8)
        left.pack_propagate(False)
        self.map_left = left
        tk.Label(left, text="LIVE READING", font=("Segoe UI", 9, "bold"),
                 fg=NAVY, bg="#F4F7FA").pack(anchor="w", padx=12, pady=(12, 10))
        self.map_fields = {}
        for key, label in (("time", "Time"), ("alt", "Altitude"), ("spd", "Speed"),
                           ("mode", "Mode"), ("hdg", "Heading"), ("lat", "Latitude"),
                           ("lng", "Longitude"), ("sats", "Satellites"), ("hdop", "HDOP")):
            tk.Label(left, text=label.upper(), font=("Segoe UI", 8),
                     fg=MUTE, bg="#F4F7FA").pack(anchor="w", padx=12)
            val = tk.Label(left, text="-", font=("Segoe UI", 10, "bold"), fg=INK,
                           bg="#F4F7FA", anchor="w", wraplength=186, justify="left")
            val.pack(anchor="w", padx=12, pady=(0, 7))
            self.map_fields[key] = val
        tk.Label(left, text="TEAL  manual Loiter\nGREEN  mission / Auto\n"
                            "RED  RTL   AMBER  Land\nX  impact",
                 font=("Segoe UI", 8), fg=MUTE, bg="#F4F7FA",
                 justify="left").pack(anchor="w", padx=12, pady=(14, 8))

        tk.Label(left, text="SPACE  play / pause\nLEFT / RIGHT  one frame\nR  restart",
                 font=("Segoe UI", 8), fg=NAVY, bg="#F4F7FA",
                 justify="left").pack(anchor="w", padx=12, pady=(0, 10))

        # ---- map + controls ----
        right = tk.Frame(main, bg="white")
        right.pack(side="left", fill="both", expand=True)
        self.map_holder = tk.Frame(right, bg="white")
        self.map_holder.pack(fill="both", expand=True)
        self.map_float = tk.Label(self.map_holder, text="", font=("Segoe UI", 9),
                                  fg="#12263F", bg="#FFFFFF", bd=1, relief="solid",
                                  justify="left", anchor="nw", padx=8, pady=6)
        self.map_float.place_forget()

        ctrl = tk.Frame(right, bg="white")
        ctrl.pack(fill="x", padx=8, pady=(6, 2))
        tk.Label(ctrl, text="View", font=("Segoe UI", 9),
                 fg=MUTE, bg="white").pack(side="left")
        box = ttk.Combobox(ctrl, textvariable=self.map_view, state="readonly", width=9,
                           values=("2D", "3D", "Satellite"))
        box.pack(side="left", padx=(4, 8))
        box.bind("<<ComboboxSelected>>", lambda e: self._map_redraw())
        self.map_full_btn = ttk.Button(ctrl, text="Full screen",
                                       command=self._map_toggle_full, width=11)
        self.map_full_btn.pack(side="left", padx=(0, 8))
        self.map_btn = ttk.Button(ctrl, text="Play", command=self._map_toggle, width=6)
        self.map_btn.pack(side="left")
        self.map_speed_lbl = tk.Label(ctrl, text="Speed", font=("Segoe UI", 9),
                                      fg=MUTE, bg="white")
        self.map_speed_lbl.pack(side="left", padx=(10, 2))
        sp = ttk.Combobox(ctrl, textvariable=self.map_speed, state="readonly",
                          width=5, values=("0.25x", "0.5x", "1x", "2x", "4x"))
        sp.pack(side="left")
        sp.bind("<<ComboboxSelected>>", lambda e: self._map_speed_hint())
        self._map_speed_hint()
        self.map_slide = ttk.Scale(ctrl, from_=0, to=max(0, len(pts) - 1),
                                   orient="horizontal", length=190,
                                   command=self._map_slide)
        self.map_slide.pack(side="left", padx=10)
        self.map_lbl = tk.Label(ctrl, text="", font=("Segoe UI", 9),
                                fg=MUTE, bg="white", width=15, anchor="w")
        self.map_lbl.pack(side="left")

        ctrl2 = tk.Frame(right, bg="white")
        ctrl2.pack(fill="x", padx=8, pady=(0, 6))
        ttk.Button(ctrl2, text="Zoom -", command=lambda: self._map_zoom(1.25),
                   width=7).pack(side="left", padx=(0, 3))
        ttk.Button(ctrl2, text="Zoom +", command=lambda: self._map_zoom(0.8),
                   width=7).pack(side="left", padx=3)
        ttk.Button(ctrl2, text="Fit", command=self._map_fit, width=5).pack(side="left")
        ttk.Checkbutton(ctrl2, text="Follow", variable=self.map_follow,
                        command=self._map_follow_toggle).pack(side="left", padx=(8, 0))
        ttk.Checkbutton(ctrl2, text="Loop", variable=self.map_loop).pack(
            side="left", padx=(6, 0))
        self.map_note = tk.Label(ctrl2, text="", font=("Segoe UI", 8),
                                 fg=MUTE, bg="white", anchor="w")
        self.map_note.pack(side="left", fill="x", padx=10)
        self._map_draw()

    def _map_tiles(self, lats, lngs):
        """Fetch a satellite mosaic (Esri World Imagery). Returns (image, extent) or None."""
        try:
            import io
            import urllib.request
            from PIL import Image
            la0, la1 = min(lats), max(lats)
            lo0, lo1 = min(lngs), max(lngs)
            dla = max((la1 - la0) * 0.4, 0.0005)
            dlo = max((lo1 - lo0) * 0.4, 0.0005)
            la0 -= dla; la1 += dla; lo0 -= dlo; lo1 += dlo
            def merc_y(la):
                r = math.radians(la)
                return (1 - math.asinh(math.tan(r)) / math.pi) / 2
            for z in range(18, 9, -1):
                n = 2 ** z
                x0, x1 = (lo0 + 180) / 360 * n, (lo1 + 180) / 360 * n
                y0, y1 = merc_y(la1) * n, merc_y(la0) * n
                if max(x1 - x0, y1 - y0) <= 4.0:
                    break
            tx0, tx1 = int(math.floor(x0)), int(math.floor(x1))
            ty0, ty1 = int(math.floor(y0)), int(math.floor(y1))
            mosaic = Image.new("RGB", ((tx1 - tx0 + 1) * 256, (ty1 - ty0 + 1) * 256), "white")
            hdr = {"User-Agent": "DroneHealthReport/1.0"}
            for tx in range(tx0, tx1 + 1):
                for ty in range(ty0, ty1 + 1):
                    url = ("https://server.arcgisonline.com/ArcGIS/rest/services/"
                           f"World_Imagery/MapServer/tile/{z}/{ty}/{tx}")
                    req = urllib.request.Request(url, headers=hdr)
                    with urllib.request.urlopen(req, timeout=8) as resp:
                        tile = Image.open(io.BytesIO(resp.read())).convert("RGB")
                    mosaic.paste(tile, ((tx - tx0) * 256, (ty - ty0) * 256))
            crop = mosaic.crop((int((x0 - tx0) * 256), int((y0 - ty0) * 256),
                                int((x1 - tx0) * 256), int((y1 - ty0) * 256)))
            return crop, (lo0, lo1, la0, la1)
        except Exception:
            return None, None

    def _map_draw(self):
        """(Re)build the figure for the selected 2D / 3D / Satellite view."""
        if not self.map_pts:
            return
        for w in list(self.map_holder.winfo_children()):
            if w is not self.map_float:      # keep the floating reading box
                w.destroy()
        if self.map_fig is not None:
            plt.close(self.map_fig)
        pts = self.map_pts
        lats = [p["lat"] for p in pts]
        lngs = [p["lng"] for p in pts]
        alts = [p["alt"] for p in pts]
        times = [p["t"] for p in pts]
        view = self.map_view.get()
        self.map_is3d = (view == "3D")
        self.map_heading = None
        self.map_head_tip = None
        self.map_nav_arrow = None
        self.map_nav_txt = None
        self.map_trail = None
        self.map_limits = None
        self.map_note.config(text="")
        self.map_fig = plt.figure(figsize=(8.4, 5.0), dpi=96)
        self.map_holder.update_idletasks()
        aw = max(420, self.map_holder.winfo_width())
        ah = max(260, self.map_holder.winfo_height())
        self.map_fig.set_size_inches(aw / 96, ah / 96, forward=True)
        title = (f"Flight path  -  {self.map_info['drone']}  |  "
                 f"{self.map_info['date']}  ({view})")
        self.map_span = (max(max(lngs) - min(lngs), 0.0005),
                         max(max(lats) - min(lats), 0.0005))

        palette = {"RTL": RED, "Land": AMBER, "Smart RTL": RED, "Auto": GREEN,
                   "Loiter": TEAL, "Stabilize": MUTE, "Manual (Stabilize)": MUTE,
                   "Alt Hold": TEAL, "Guided": GREEN}
        def segcol(md):
            return GREEN if md.get("reason") == "mission" else palette.get(md["name"], TEAL)

        # Continuous, gap-free ranges: borrow one neighbour point at each mode edge.
        ranges = []
        for i, md in enumerate(self.map_modes):
            a = max(0.0, md["rel"])
            b = (self.map_modes[i + 1]["rel"] if i + 1 < len(self.map_modes)
                 else pts[-1]["t"])
            sel = [k for k, t in enumerate(times) if a <= t < b]
            if sel:
                if sel[0] > 0:
                    sel.insert(0, sel[0] - 1)
                if sel[-1] < len(pts) - 1:
                    sel.append(sel[-1] + 1)
                ranges.append((sel, segcol(md)))
        if not ranges:
            ranges = [(list(range(len(pts))), TEAL)]

        if self.map_is3d:
            ax = self.map_fig.add_subplot(111, projection="3d")
            self.map_fig.subplots_adjust(left=0.05, right=0.96, top=0.90, bottom=0.05)
            ground = 0.0 if min(alts) >= 0 else min(alts) - 5.0
            self.map_ground = ground
            # Shaded floor = GROUND. Without this the eye cannot tell air from soil.
            try:
                import numpy as np
                gx, gy = np.meshgrid([min(lngs), max(lngs)], [min(lats), max(lats)])
                gz = np.full_like(gx, ground, dtype=float)
                ax.plot_surface(gx, gy, gz, color="#DCE8DF", alpha=0.40,
                                linewidth=0, shade=False, zorder=0)
            except Exception:
                pass
            ax.text(min(lngs), max(lats), ground, "GROUND",
                    color="#3F6B52", fontsize=8, fontweight="bold")
            ax.plot(lngs, lats, [ground] * len(pts), color="#3F6B52",
                    lw=1.2, alpha=0.55, zorder=1)
            step = max(1, len(pts) // 55)
            for k in range(0, len(pts), step):
                ax.plot([lngs[k], lngs[k]], [lats[k], lats[k]],
                        [ground, alts[k]], color="#3F6B52", lw=0.6, alpha=0.30, zorder=1)
            ax.plot(lngs, lats, alts, color="#C9D4DF", lw=3.2,
                    alpha=0.75, zorder=2)
            for sel, col in ranges:
                ax.plot([lngs[k] for k in sel], [lats[k] for k in sel],
                        [alts[k] for k in sel], color=col, lw=2.4, zorder=3)
            ax.scatter([lngs[0]], [lats[0]], [alts[0]], color=GREEN, s=70,
                       edgecolors="white", linewidths=1.2, zorder=5)
            ax.scatter([lngs[-1]], [lats[-1]], [alts[-1]], color=RED, s=70,
                       edgecolors="white", linewidths=1.2, zorder=5)
            self.map_trail = ax.plot([], [], [], color="#FF6B35", lw=3.6,
                                     zorder=6)[0]
            self.map_marker = ax.plot([], [], [], marker=drone_marker(0), ms=16,
                                      mfc="#FFD166", mec="#12263F", mew=1.2,
                                      zorder=7)[0]
            self.map_heading = ax.plot([], [], [], color="#FFD166", lw=2.2,
                                       zorder=6)[0]
            self.map_head_tip = ax.plot([], [], [], marker="^", ms=10,
                                        mfc="#FF6B35", mec="white", mew=1.0,
                                        zorder=8)[0]
            self.map_drop = ax.plot([], [], [], color="#FFD166", lw=2.0,
                                    ls="--", zorder=7)[0]
            self.map_alt_txt = ax.text2D(
                0.02, 0.93, "", transform=ax.transAxes, fontsize=9, color="#12263F",
                bbox=dict(fc="white", ec=LINE, alpha=0.92, boxstyle="round,pad=0.35"))
            ax.set_title(title, fontsize=10, color=NAVY, fontweight="bold", pad=10)
            ax.set_xlabel("longitude", fontsize=8, color=MUTE, labelpad=6)
            ax.set_ylabel("latitude", fontsize=8, color=MUTE, labelpad=6)
            ax.set_zlabel("altitude (m)", fontsize=8, color=MUTE, labelpad=4)
            ax.set_zlim(ground, max(alts) + 5)
            ax.tick_params(labelsize=7, colors=MUTE)
            try:
                ax.view_init(elev=24, azim=-58)
                ax.set_box_aspect((1, 1, 0.55))
            except Exception:
                pass
            self.map_note.config(
                text="3D: orange trail = recent path   |   shaded floor = GROUND"
                     "   |   yellow dashed line = above ground   |   orange tip = heading")
        else:
            ax = self.map_fig.add_subplot(111)
            if view == "Satellite":
                self.map_fig.subplots_adjust(left=0.0, right=1.0, top=0.95, bottom=0.0)
            else:
                self.map_fig.subplots_adjust(left=0.10, right=0.97, top=0.90, bottom=0.14)
            if view == "Satellite":
                img, extent = self.map_sat_cache if self.map_sat_cache else (None, None)
                if img is None:
                    img, extent = self._map_tiles(lats, lngs)   # first fetch only
                    if img is not None:
                        self.map_sat_cache = (img, extent)
                if img is not None:
                    ax.imshow(img, extent=extent, origin="upper", aspect="auto", zorder=0)
                else:
                    self.map_note.config(
                        text="Satellite tiles unavailable (offline) - showing 2D view.")
            if view != "Satellite":
                ax.plot(lngs, lats, color="#C9D4DF", lw=4, zorder=1)
            for sel, col in ranges:
                xs = [lngs[k] for k in sel]
                ys = [lats[k] for k in sel]
                if view == "Satellite":
                    ax.plot(xs, ys, color="white", lw=5.0, alpha=0.85,
                            solid_capstyle="round", zorder=2)
                ax.plot(xs, ys, color=col, lw=2.6,
                        solid_capstyle="round", zorder=3)
            ax.plot(lngs[0], lats[0], "o", color=GREEN, ms=10,
                    mec="white", mew=1.4, zorder=5)
            ax.plot(lngs[-1], lats[-1], "s", color=RED, ms=9,
                    mec="white", mew=1.4, zorder=5)
            self.map_trail = ax.plot(
                [], [], color="#FF6B35", lw=4.0, zorder=6,
                solid_capstyle="round",
                path_effects=[pe.withStroke(linewidth=6, foreground="white")])[0]
            self.map_marker = ax.plot(
                [], [], marker=drone_marker(0), ms=19,
                mfc="#FFD166", mec="#12263F", mew=1.5, zorder=7,
                path_effects=[pe.withStroke(linewidth=4, foreground="white")])[0]
            ax.set_title(title, fontsize=10, color=NAVY, fontweight="bold")
            ax.set_xlabel("longitude", fontsize=8, color=MUTE)
            ax.set_ylabel("latitude", fontsize=8, color=MUTE)
            # Small compass: makes the arrow's direction unambiguous.
            ax.annotate("", xy=(0.965, 0.86), xytext=(0.965, 0.76),
                        xycoords=ax.transAxes,
                        arrowprops=dict(arrowstyle="-|>", color=NAVY, lw=1.6))
            ax.text(0.965, 0.885, "N", transform=ax.transAxes, ha="center",
                    va="bottom", fontsize=8, fontweight="bold", color=NAVY)
            if view != "Satellite":
                ax.grid(True, color=LINE, lw=0.6, alpha=0.9)
                ax.set_axisbelow(True)
                self.map_note.config(
                    text="2D: orange trail = recent path   |   yellow drone = live position"
                         "   |   orange arrow = heading   |   green dot = takeoff")
            try:
                ax.ticklabel_format(style="plain", useOffset=False)
            except Exception:
                pass
            ax.set_aspect(1.0 / max(0.2, math.cos(math.radians(sum(lats) / len(lats)))))
            # Freeze the data limits BEFORE adding the moving arrow; otherwise
            # its (0,0) placeholder would stretch the map to include zero.
            if view == "Satellite" and img is not None:
                x0, x1 = ax.get_xlim()
                y0, y1 = ax.get_ylim()
            else:
                mx = max((max(lngs) - min(lngs)) * 0.08, 0.0005)
                my = max((max(lats) - min(lats)) * 0.08, 0.0005)
                x0, x1 = min(lngs) - mx, max(lngs) + mx
                y0, y1 = min(lats) - my, max(lats) + my
                ax.set_xlim(x0, x1)
                ax.set_ylim(y0, y1)
            ax.autoscale(False)
            self.map_nav_arrow = FancyArrowPatch(
                (0, 0), (0, 0), arrowstyle="-|>", mutation_scale=16,
                color="#FF6B35", lw=2.2, zorder=8)
            ax.add_patch(self.map_nav_arrow)
            self.map_nav_txt = ax.text(
                0, 0, "", fontsize=8, fontweight="bold", color="#B34700",
                bbox=dict(fc="white", ec="none", alpha=0.85,
                          boxstyle="round,pad=0.2"), zorder=9)
            if view == "Satellite" and not self.map_note.cget("text"):
                self.map_note.config(
                    text="Satellite: orange trail = recent path   |   white casing = GPS track"
                         "   |   orange arrow = heading")
            self.map_limits = (ax.get_xlim()[0], ax.get_xlim()[1],
                               ax.get_ylim()[0], ax.get_ylim()[1])
            self.map_limits0 = self.map_limits

        imp = self.map_info.get("impact_t")
        if imp is not None and math.isfinite(self.map_info["ts"]):
            it = (imp - self.map_info["ts"]) / 1e6
            near = min(range(len(pts)), key=lambda k: abs(pts[k]["t"] - it))
            if self.map_is3d:
                ax.scatter([lngs[near]], [lats[near]], [alts[near]],
                           marker="X", color=RED, s=90, zorder=8)
            else:
                ax.plot(lngs[near], lats[near], "X", color=RED, ms=11,
                        mec="white", mew=1.2, zorder=8)

        self.map_canvas = FigureCanvasTkAgg(self.map_fig, master=self.map_holder)
        self.map_canvas.draw()
        self.map_canvas.get_tk_widget().pack(fill="both", expand=True)
        self.map_canvas.get_tk_widget().bind("<MouseWheel>", self._map_wheel)
        self._map_update(self.map_idx, from_slider=True)

    def _map_redraw(self):
        self._map_stop()
        self.map_btn.config(text="Play")
        self._map_draw()

    def _map_zoom(self, factor):
        """Zoom the 2D / satellite canvas around its current centre."""
        if self.map_is3d or not self.map_limits or self.map_canvas is None:
            return
        ax = self.map_fig.axes[0]
        x0, x1, y0, y1 = self.map_limits
        if self.map_follow.get() and self.map_pts:
            # Zoom around the live drone, not the middle of the whole track.
            cx = self.map_pts[self.map_idx]["lng"]
            cy = self.map_pts[self.map_idx]["lat"]
        else:
            cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        sx, sy = (x1 - x0) * factor, (y1 - y0) * factor
        ax.set_xlim(cx - sx / 2, cx + sx / 2)
        ax.set_ylim(cy - sy / 2, cy + sy / 2)
        self.map_limits = (cx - sx / 2, cx + sx / 2,
                           cy - sy / 2, cy + sy / 2)
        self.map_canvas.draw_idle()

    def _map_fit(self):
        if not self.map_limits0 or self.map_canvas is None:
            return
        ax = self.map_fig.axes[0]
        ax.set_xlim(self.map_limits0[0], self.map_limits0[1])
        ax.set_ylim(self.map_limits0[2], self.map_limits0[3])
        self.map_limits = self.map_limits0
        self.map_canvas.draw_idle()

    def _map_wheel(self, event):
        if self.map_is3d:
            return
        self._map_zoom(0.88 if event.delta > 0 else 1.14)
        return "break"

    def _map_follow_drone(self, p):
        """Pan a zoomed 2D view so the live drone never leaves the frame."""
        if (not self.map_follow.get() or self.map_is3d
                or not self.map_limits or not self.map_limits0):
            return
        x0, x1, y0, y1 = self.map_limits
        if (x1 - x0) >= (self.map_limits0[1] - self.map_limits0[0]) * 0.95:
            return                      # full-track view - nothing to follow
        ax = self.map_fig.axes[0]
        mx, my = (x1 - x0) * 0.22, (y1 - y0) * 0.22
        px, py = p["lng"], p["lat"]
        dx = dy = 0.0
        if px < x0 + mx:
            dx = px - (x0 + mx)
        elif px > x1 - mx:
            dx = px - (x1 - mx)
        if py < y0 + my:
            dy = py - (y0 + my)
        elif py > y1 - my:
            dy = py - (y1 - my)
        if dx or dy:
            ax.set_xlim(x0 + dx, x1 + dx)
            ax.set_ylim(y0 + dy, y1 + dy)
            self.map_limits = (x0 + dx, x1 + dx, y0 + dy, y1 + dy)

    def _map_follow_toggle(self):
        if self.map_follow.get() and self.map_pts:
            self._map_update(self.map_idx, from_slider=True)

    def _map_key(self, event):
        """Space = play/pause, arrows = one frame, R = restart (Flight Map only)."""
        if not self.map_pts or self.book.index(self.book.select()) != 2:
            return
        if isinstance(event.widget, (tk.Entry, ttk.Entry, ttk.Combobox,
                                     tk.Button, ttk.Button, ttk.Checkbutton)):
            return   # let text fields and buttons keep their own key behaviour
        key = (event.keysym or "").lower()
        if key == "space":
            self._map_toggle()
            return "break"
        if key in ("left", "right"):
            self._map_stop()
            self.map_btn.config(text="Play")
            self._map_update(self.map_idx + (-1 if key == "left" else 1),
                             from_slider=True)
            return "break"
        if key == "r":
            self._map_stop()
            self.map_btn.config(text="Play")
            self._map_update(0, from_slider=True)
            return "break"

    def _map_toggle_full(self):
        """Hide the side panel so the satellite / map fills the whole tab."""
        self.map_full = not self.map_full
        if self.map_full:
            self.map_left.pack_forget()
            self.map_float.place(relx=0.02, rely=0.02)
            self.map_float.lift()
            self.map_full_btn.config(text="Exit full")
        else:
            self.map_left.pack(side="left", fill="y", padx=(8, 4), pady=8)
            self.map_float.place_forget()
            self.map_full_btn.config(text="Full screen")
        self._map_redraw()

    def _map_mode_at(self, t):
        name = "Loiter"
        for md in self.map_modes:
            if md["rel"] <= t:
                name = md["name"]
                if md.get("reason") not in ("normal", "pilot (RC)"):
                    name += " (" + md["reason"] + ")"
            else:
                break
        return name

    def _map_update(self, i, from_slider=False):
        if not self.map_pts:
            return
        i = max(0, min(len(self.map_pts) - 1, int(float(i))))
        self.map_idx = i
        p = self.map_pts[i]
        # Bright trail of the last ~40 points shows where the drone just came from.
        if getattr(self, "map_trail", None) is not None:
            a = max(0, i - 39)
            recent = self.map_pts[a:i + 1]
            if getattr(self, "map_is3d", False):
                self.map_trail.set_data([q["lng"] for q in recent],
                                        [q["lat"] for q in recent])
                self.map_trail.set_3d_properties([q["alt"] for q in recent])
            else:
                self._map_follow_drone(p)   # before arrow scale is read from map_limits
                self.map_trail.set_data([q["lng"] for q in recent],
                                        [q["lat"] for q in recent])
        if getattr(self, "map_is3d", False):
            self.map_marker.set_data([p["lng"]], [p["lat"]])
            self.map_marker.set_3d_properties([p["alt"]])
            self.map_marker.set_marker(drone_marker(p["hdg"]))
            if getattr(self, "map_heading", None) is not None:
                hd = math.radians(p["hdg"] or 0)
                sx, sy = self.map_span
                dx = math.sin(hd) * sx * 0.045
                dy = math.cos(hd) * sy * 0.045
                self.map_heading.set_data([p["lng"], p["lng"] + dx],
                                          [p["lat"], p["lat"] + dy])
                self.map_heading.set_3d_properties([p["alt"], p["alt"]])
            if getattr(self, "map_head_tip", None) is not None:
                self.map_head_tip.set_data([p["lng"] + dx], [p["lat"] + dy])
                self.map_head_tip.set_3d_properties([p["alt"]])
            if getattr(self, "map_drop", None) is not None:
                self.map_drop.set_data([p["lng"], p["lng"]], [p["lat"], p["lat"]])
                self.map_drop.set_3d_properties([self.map_ground, p["alt"]])
            if getattr(self, "map_alt_txt", None) is not None:
                self.map_alt_txt.set_text(
                    f"ABOVE GROUND  {p['alt'] - self.map_ground:.1f} m\n"
                    f"GPS ALTITUDE  {p['alt']:.1f} m   |   HEADING  {p['hdg']:.0f} deg")
        else:
            self.map_marker.set_data([p["lng"]], [p["lat"]])
            self.map_marker.set_marker(drone_marker(p["hdg"]))
            hd = math.radians(p["hdg"] or 0)
            if self.map_limits:
                x0, x1, y0, y1 = self.map_limits
                sx, sy = (x1 - x0) * 0.07, (y1 - y0) * 0.07
            else:
                sx, sy = (s * 0.07 for s in self.map_span)
            dx, dy = math.sin(hd) * sx, math.cos(hd) * sy
            if getattr(self, "map_nav_arrow", None) is not None:
                self.map_nav_arrow.set_positions(
                    (p["lng"] + dx * 0.16, p["lat"] + dy * 0.16),
                    (p["lng"] + dx, p["lat"] + dy))
                self.map_nav_txt.set_position(
                    (p["lng"] + dx * 1.28, p["lat"] + dy * 1.28))
                self.map_nav_txt.set_text(f"{p['hdg']:.0f}°")
        vals = {"time": f"{p['t']:.0f} s", "alt": f"{p['alt']:.1f} m",
                "spd": f"{p['spd']:.1f} m/s", "mode": self._map_mode_at(p["t"]),
                "hdg": f"{p['hdg']:.0f} deg", "lat": f"{p['lat']:.6f}",
                "lng": f"{p['lng']:.6f}", "sats": str(int(p["sats"])),
                "hdop": f"{p['hdop']:.2f}"}
        for k, v in vals.items():
            self.map_fields[k].config(text=v)
        if self.map_float is not None and self.map_full:
            self.map_float.config(
                text=(f"TIME  {vals['time']}\nALT   {vals['alt']}\n"
                      f"SPD   {vals['spd']}\nMODE  {vals['mode']}"))
            self.map_float.lift()
        self.map_lbl.config(text=f"{i + 1}/{len(self.map_pts)} {p['t']:.0f}s")
        if not from_slider:
            self.map_setting = True          # ignore the scale's own callback
            try:
                self.map_slide.set(i)
            except Exception:
                pass
            finally:
                self.map_setting = False
        self.map_canvas.draw_idle()

    def _map_slide(self, value):
        if self.map_setting:
            return
        self._map_stop()
        self.map_btn.config(text="Play")
        self._map_update(value, from_slider=True)

    def _map_speed_hint(self):
        """Show roughly how long a full replay takes at the chosen speed."""
        if not hasattr(self, "map_speed_lbl"):
            return
        try:
            rate = float(self.map_speed.get().rstrip("x"))
        except ValueError:
            rate = 1.0
        secs = 48.0 / rate
        txt = f"~{secs:.0f}s" if secs < 90 else f"~{secs / 60:.1f}min"
        self.map_speed_lbl.config(text=f"Speed {txt}")

    def _map_toggle(self):
        if self.map_playing:
            self._map_stop()
            self.map_btn.config(text="Play")
            return
        if len(self.map_pts) < 2:
            return
        self.map_playing = True
        self.map_acc = 0.0
        self.map_btn.config(text="Pause")
        self._map_tick()

    def _map_tick(self):
        if not self.map_playing:
            return
        # 1x = ~50 s for a full replay; speed scales the step size.
        try:
            rate = float(self.map_speed.get().rstrip("x"))
        except ValueError:
            rate = 1.0
        base = max(1.0, len(self.map_pts) / 600.0)
        self.map_acc += base * rate
        step = int(self.map_acc)
        if step < 1:
            self.map_timer = self.root.after(80, self._map_tick)
            return
        self.map_acc -= step
        nxt = self.map_idx + step
        if nxt >= len(self.map_pts) - 1:
            self._map_update(len(self.map_pts) - 1)
            if self.map_loop.get():
                self.map_acc = 0.0
                self.map_btn.config(text="Pause")
                self._map_update(0)
                self.map_timer = self.root.after(80, self._map_tick)
            else:
                self._map_stop()
                self.map_btn.config(text="Play")
            return
        self._map_update(nxt)
        self.map_timer = self.root.after(80, self._map_tick)

    def _show(self, fig, tab):
        for w in tab.winfo_children():
            w.destroy()
        # Full A4 page at fixed 96 dpi - exactly the same layout as the PDF.
        # A scrollbar shows the rest; the tab never squashes or stretches it.
        fig.set_size_inches(*PAGE_IN)
        fig.set_dpi(96)

        holder = tk.Frame(tab, bg="white")
        holder.pack(fill="both", expand=True)
        sb = ttk.Scrollbar(holder, orient="vertical")
        sb.pack(side="right", fill="y")
        view = tk.Canvas(holder, bg="white", highlightthickness=0,
                         yscrollcommand=sb.set)
        view.pack(side="left", fill="both", expand=True)
        sb.config(command=view.yview)

        inner = tk.Frame(view, bg="white")
        page = view.create_window((0, 0), window=inner, anchor="nw")
        canvas = FigureCanvasTkAgg(fig, master=inner)
        canvas.draw()
        tkw = canvas.get_tk_widget()
        tkw.pack()
        inner.update_idletasks()
        view.configure(scrollregion=view.bbox("all"))

        def center_page(event=None):
            view.coords(page, max(0, (view.winfo_width() - inner.winfo_width()) // 2), 0)

        def scroll(e):
            view.yview_scroll(-1 if e.delta > 0 else 1, "units")

        view.bind("<Configure>", center_page)
        view.bind("<MouseWheel>", scroll)
        tkw.bind("<MouseWheel>", scroll)
        center_page()

        toolbar = NavigationToolbar2Tk(canvas, tab, pack_toolbar=False)
        toolbar.update()
        toolbar.pack(fill="x")

    def save_pdf(self):
        if self.current_path is None or self.fig1 is None:
            messagebox.showinfo("Nothing to save", "Open a log first.")
            return
        out = filedialog.asksaveasfilename(
            title="Save report as PDF", defaultextension=".pdf",
            initialfile=self.current_path.stem + "_report.pdf",
            filetypes=[("PDF files", "*.pdf")])
        if not out:
            return
        # Build the explanation page HERE, and only for a real crash.
        if self.ctx and self.ctx["info"].get("crash") and self.fig2 is None:
            self.fig2 = draw_explain(self.ctx["name"], self.ctx["info"], self.ctx["ex"])
            self._show(self.fig2, self.tab2)
        figs = [f for f in (self.fig1, self.fig2) if f is not None]
        sizes = [tuple(f.get_size_inches()) for f in figs]
        try:
            from matplotlib.backends.backend_pdf import PdfPages
            for f in figs:
                f.set_size_inches(*PAGE_IN)   # saved PDF always A4 portrait
            with PdfPages(out) as pdf:
                for f in figs:
                    pdf.savefig(f)
            messagebox.showinfo("Saved", f"Report saved ({len(figs)} page(s)):\n" + out)
        except Exception as e:
            messagebox.showerror("Save failed", str(e))
        finally:
            for f, size in zip(figs, sizes):
                f.set_size_inches(size)
                f.canvas.draw_idle()



# ---- entry point ----------------------------------------------------------
def _run_gui():
    root = TkinterDnD.Tk() if DND else tk.Tk()
    App(root)
    root.mainloop()


if __name__ == "__main__":
    _run_gui()                 # GUI: no arguments (CLI exited above)
