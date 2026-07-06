#!/usr/bin/env python3
"""Measure BMI088 static yaw drift from serial diagnostic lines."""

from __future__ import annotations

import argparse
import json
import math
import re
import statistics
import time
from typing import Any

import serial


_RE_IMU_LINE = re.compile(r"^imu:\s+")
_RE_IMU_FIELD = re.compile(r"(\w+)=([^\s]+)")


def split_csv_keep_parens(text: str) -> list[str]:
    parts: list[str] = []
    start = 0
    depth = 0
    for i, ch in enumerate(text):
        if ch == "(":
            depth += 1
        elif ch == ")" and depth > 0:
            depth -= 1
        elif ch == "," and depth == 0:
            parts.append(text[start:i].strip())
            start = i + 1
    parts.append(text[start:].strip())
    return parts


def parse_scalar(text: str) -> Any:
    value = text.strip()
    if re.fullmatch(r"[-+]?0x[0-9a-fA-F]+", value):
        return int(value, 16)
    if re.fullmatch(r"[-+]?\d+", value):
        return int(value)
    if re.fullmatch(r"[-+]?(?:\d+\.\d*|\d*\.\d+)(?:[eE][-+]?\d+)?", value):
        return float(value)
    return value


def parse_value(text: str) -> Any:
    value = text.strip()
    if value.startswith("(") and value.endswith(")"):
        return tuple(parse_scalar(part) for part in split_csv_keep_parens(value[1:-1]))
    return parse_scalar(value)


def parse_bmi088_line(line: str) -> dict[str, Any] | None:
    if not line.startswith("bmi088,"):
        return None
    parts = split_csv_keep_parens(line)
    if len(parts) < 2:
        return None
    fields: dict[str, Any] = {"kind": parts[1]}
    index = 2
    if index < len(parts) and "=" not in parts[index]:
        fields["seq"] = parse_scalar(parts[index])
        index += 1
    for part in parts[index:]:
        if "=" in part:
            key, value = part.split("=", 1)
            fields[key.strip()] = parse_value(value)
    return fields


def parse_imu_line(line: str) -> dict[str, Any] | None:
    if not _RE_IMU_LINE.match(line):
        return None
    fields: dict[str, Any] = {"kind": "imu_text"}
    for key, value in _RE_IMU_FIELD.findall(line):
        fields[key] = parse_value(value)
    return fields


def fnum(value: Any) -> float | None:
    if isinstance(value, (int, float)) and math.isfinite(float(value)):
        return float(value)
    return None


def tuple_fnum(value: Any, index: int) -> float | None:
    if isinstance(value, tuple) and len(value) > index:
        return fnum(value[index])
    return None


def first_present(fields: dict[str, Any], *keys: str) -> Any:
    for key in keys:
        if key in fields:
            return fields[key]
    return None


def slope(xs: list[float], ys: list[float]) -> float | None:
    if len(xs) < 2 or len(xs) != len(ys):
        return None
    x_mean = statistics.fmean(xs)
    y_mean = statistics.fmean(ys)
    denom = sum((x - x_mean) ** 2 for x in xs)
    if denom <= 1e-12:
        return None
    return sum((x - x_mean) * (y - y_mean) for x, y in zip(xs, ys)) / denom


def summarize(samples: list[dict[str, Any]], start_host: float, end_host: float) -> dict[str, Any]:
    ready_samples = [row for row in samples if row.get("ready") == 1]
    stable_samples = [row for row in ready_samples if row.get("stable") == 1 and row.get("bias_ok") == 1]
    focus = stable_samples if len(stable_samples) >= 2 else ready_samples
    yaws = [value for row in focus if (value := fnum(row.get("yaw_deg"))) is not None]
    ups = [
        value / 1000.0
        for row in focus
        if fnum(row.get("yaw_deg")) is not None
        if (value := fnum(row.get("uptime_ms"))) is not None
    ]
    gz = [value for row in samples if (value := fnum(row.get("gyro_z"))) is not None]
    bias_z = [value for row in samples if (value := fnum(row.get("gyro_bias_z"))) is not None]
    bias_track_ms = [int(row["bias_track_ms"]) for row in samples if "bias_track_ms" in row]
    bias_z_track_ms = [int(row["bias_z_track_ms"]) for row in samples if "bias_z_track_ms" in row]
    dt_ms = [value for row in samples if (value := fnum(row.get("dt_ms"))) is not None]

    yaw_drift = None
    board_duration = None
    drift_rate_endpoints = None
    drift_rate_fit = None
    if len(yaws) >= 2 and len(ups) >= 2:
        yaw_drift = yaws[-1] - yaws[0]
        board_duration = ups[-1] - ups[0]
        if board_duration > 0.0:
            drift_rate_endpoints = yaw_drift / board_duration
        drift_rate_fit = slope(ups, yaws)

    return {
        "host_duration_s": end_host - start_host,
        "sample_count": len(samples),
        "ready_sample_count": len(ready_samples),
        "stable_bias_sample_count": len(stable_samples),
        "focus": "stable_bias" if len(stable_samples) >= 2 else "ready",
        "board_duration_s": board_duration,
        "first_yaw_deg": yaws[0] if yaws else None,
        "last_yaw_deg": yaws[-1] if yaws else None,
        "yaw_drift_deg": yaw_drift,
        "drift_rate_endpoint_dps": drift_rate_endpoints,
        "drift_rate_fit_dps": drift_rate_fit,
        "gyro_z_mean_dps": statistics.fmean(gz) if gz else None,
        "gyro_z_max_abs_dps": max((abs(v) for v in gz), default=None),
        "gyro_bias_z_first_dps": bias_z[0] if bias_z else None,
        "gyro_bias_z_last_dps": bias_z[-1] if bias_z else None,
        "gyro_bias_z_delta_dps": (bias_z[-1] - bias_z[0]) if len(bias_z) >= 2 else None,
        "bias_track_ms_last": bias_track_ms[-1] if bias_track_ms else None,
        "bias_z_track_ms_last": bias_z_track_ms[-1] if bias_z_track_ms else None,
        "dt_ms_mean": statistics.fmean(dt_ms) if dt_ms else None,
        "dt_ms_max": max(dt_ms, default=None),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--duration", type=float, default=25.0)
    parser.add_argument("--period-ms", type=int, default=200,
                        help="Send imu,<period-ms> after connecting unless --no-command is set")
    parser.add_argument("--no-command", action="store_true",
                        help="Only listen; do not enable/disable imu serial output")
    parser.add_argument("--leave-on", action="store_true",
                        help="Keep imu serial output enabled when exiting")
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()

    samples: list[dict[str, Any]] = []
    state: dict[str, Any] = {}
    start_host = time.monotonic()
    deadline = start_host + args.duration

    with serial.Serial(args.port, args.baud, timeout=0.1) as ser:
        ser.reset_input_buffer()
        if not args.no_command:
            ser.write(f"imu,{args.period_ms}\r\n".encode("ascii"))
            ser.flush()
            time.sleep(0.2)
        while time.monotonic() < deadline:
            raw = ser.readline()
            if not raw:
                continue
            line = raw.decode("ascii", errors="replace").strip()
            fields = parse_bmi088_line(line)
            if fields is None:
                fields = parse_imu_line(line)
            if fields is None:
                continue
            kind = fields.get("kind")
            if kind in {"imu", "dyn"}:
                yaw = fnum(fields.get("yaw_deg"))
                if yaw is not None:
                    uptime_ms = fields.get("uptime_ms")
                    if uptime_ms is None:
                        uptime_ms = fields.get("t_ms")
                    state.update({
                        "host_s": time.monotonic() - start_host,
                        "seq": fields.get("seq"),
                        "ready": fields.get("ready"),
                        "stable": fields.get("stable"),
                        "bias_ok": fields.get("bias_ok"),
                        "bias_n": fields.get("bias_n"),
                        "yaw_deg": yaw,
                        "uptime_ms": uptime_ms,
                        "dt_ms": fields.get("dt_ms"),
                        "error": fields.get("error"),
                        "stage": fields.get("stage"),
                        "result": fields.get("result"),
                    })
                    gz = fnum(fields.get("gyro_z_dps"))
                    if gz is not None:
                        state["gyro_z"] = gz
                    bz = fnum(fields.get("bias_z_dps"))
                    if bz is not None:
                        state["gyro_bias_z"] = bz
                    samples.append(dict(state))
            elif kind == "imu_text":
                yaw = fnum(fields.get("yaw"))
                if yaw is not None:
                    uptime_ms = first_present(fields, "up", "uptime_ms", "t_ms")
                    state.update({
                        "host_s": time.monotonic() - start_host,
                        "ready": first_present(fields, "rdy", "ready"),
                        "stable": first_present(fields, "stb", "stable"),
                        "bias_ok": first_present(fields, "biasok", "bias_ok", "bias"),
                        "yaw_deg": yaw,
                        "uptime_ms": uptime_ms,
                        "dt_ms": first_present(fields, "sms", "dt_ms"),
                    })
                    gz = fnum(fields.get("gz"))
                    if gz is None:
                        gz = tuple_fnum(fields.get("gyro"), 2)
                    if gz is not None:
                        state["gyro_z"] = gz
                    bz = fnum(first_present(fields, "bz", "gz_bias"))
                    if bz is None:
                        bz = tuple_fnum(fields.get("bias"), 2)
                    if bz is not None:
                        state["gyro_bias_z"] = bz
                    samples.append(dict(state))
            elif kind == "sample":
                gz = tuple_fnum(fields.get("gyro_dps"), 2)
                if gz is not None:
                    state["gyro_z"] = gz
            elif kind == "bias":
                bz = tuple_fnum(fields.get("gyro_bias_dps"), 2)
                if bz is not None:
                    state["gyro_bias_z"] = bz
                track_ms = fields.get("bias_track_ms")
                if isinstance(track_ms, int):
                    state["bias_track_ms"] = track_ms
                z_track_ms = fields.get("bias_z_track_ms")
                if isinstance(z_track_ms, int):
                    state["bias_z_track_ms"] = z_track_ms
        if not args.no_command and not args.leave_on:
            ser.write(b"imu\r\n")
            ser.flush()

    result = summarize(samples, start_host, time.monotonic())
    if args.json:
        print(json.dumps(result, indent=2, sort_keys=True))
    else:
        for key, value in result.items():
            print(f"{key}: {value}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
