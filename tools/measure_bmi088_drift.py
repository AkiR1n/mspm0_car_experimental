#!/usr/bin/env python3
"""Measure BMI088 static yaw drift from serial diagnostic lines."""

from __future__ import annotations

import argparse
import json
import math
import re
import statistics
import sys
import time
from pathlib import Path
from typing import Any

import serial


COMMAND_BYTE_DELAY_S = 0.02


_RE_IMU_LINE = re.compile(r"^imu:\s+")
_RE_IMU_FIELD = re.compile(r"(\w+)=([^\s]+)")


def send_command(ser: serial.Serial, command: str) -> None:
    """Pace UART commands because the board RX path can drop burst bytes."""
    for byte in f"{command}\r".encode("ascii"):
        ser.write(bytes((byte,)))
        ser.flush()
        time.sleep(COMMAND_BYTE_DELAY_S)


def enable_imucal(ser: serial.Serial, period_ms: int, timeout_s: float) -> None:
    """Retry the paced command until an actual imucal frame confirms it."""
    deadline = time.monotonic() + timeout_s
    next_command_at = 0.0

    while time.monotonic() < deadline:
        now = time.monotonic()
        if now >= next_command_at:
            send_command(ser, f"imucal,{period_ms}")
            next_command_at = time.monotonic() + 1.0
        raw = ser.readline()
        if raw.decode("ascii", errors="replace").strip().startswith("imucal,"):
            return
    raise RuntimeError(f"no imucal frame received within {timeout_s:.1f} seconds")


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


def parse_imucal_line(line: str) -> dict[str, Any] | None:
    if not line.startswith("imucal,"):
        return None
    fields: dict[str, Any] = {"kind": "imucal"}
    for part in line.split(",")[1:]:
        if "=" in part:
            key, value = part.split("=", 1)
            fields[key] = parse_scalar(value)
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
    stationary_samples = [row for row in stable_samples if row.get("yaw_stationary", 1) == 1]
    focus = stationary_samples if len(stationary_samples) >= 2 else (
        stable_samples if len(stable_samples) >= 2 else ready_samples
    )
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
    nominal_yaws = [value for row in focus if (value := fnum(row.get("yaw_nominal_deg"))) is not None]
    temperatures = [value for row in focus if (value := fnum(row.get("temperature_c"))) is not None]
    dt_us = [value for row in focus if (value := fnum(row.get("dt_us"))) is not None]
    age_us = [value for row in focus if (value := fnum(row.get("age_us"))) is not None]

    def yaw_metrics(field: str) -> dict[str, float | None]:
        pairs = [
            (float(row["uptime_ms"]) / 1000.0, float(row[field]))
            for row in focus
            if fnum(row.get("uptime_ms")) is not None
            if fnum(row.get(field)) is not None
        ]
        if len(pairs) < 2:
            return {"first": None, "last": None, "drift": None, "fit_dps": None}
        times = [pair[0] for pair in pairs]
        values = [pair[1] for pair in pairs]
        return {
            "first": values[0],
            "last": values[-1],
            "drift": values[-1] - values[0],
            "fit_dps": slope(times, values),
        }

    fusion_raw = yaw_metrics("fusion_raw_yaw_deg")
    gyro_integral = yaw_metrics("gyro_integral_yaw_deg")
    heading_offsets = [value for row in focus
                       if (value := fnum(row.get("heading_offset_deg"))) is not None]
    gyro_scales = [value for row in focus
                   if (value := fnum(row.get("gyro_scale_z"))) is not None]
    bias_retries = [int(row["bias_retry_count"]) for row in focus
                    if isinstance(row.get("bias_retry_count"), int)]
    stationary_reject_flags = [int(row["stationary_reject_flags"])
                               for row in samples
                               if isinstance(row.get("stationary_reject_flags"), int)]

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
        "stationary_sample_count": len(stationary_samples),
        "focus": ("stationary" if len(stationary_samples) >= 2 else
                  ("stable_bias" if len(stable_samples) >= 2 else "ready")),
        "board_duration_s": board_duration,
        "first_yaw_deg": yaws[0] if yaws else None,
        "last_yaw_deg": yaws[-1] if yaws else None,
        "yaw_drift_deg": yaw_drift,
        "nominal_yaw_drift_deg": ((nominal_yaws[-1] - nominal_yaws[0])
                                  if len(nominal_yaws) >= 2 else None),
        "fusion_raw_yaw_drift_deg": fusion_raw["drift"],
        "fusion_raw_drift_rate_fit_dps": fusion_raw["fit_dps"],
        "gyro_integral_yaw_drift_deg": gyro_integral["drift"],
        "gyro_integral_drift_rate_fit_dps": gyro_integral["fit_dps"],
        "heading_offset_delta_deg": ((heading_offsets[-1] - heading_offsets[0])
                                     if len(heading_offsets) >= 2 else None),
        "gyro_scale_z_first": gyro_scales[0] if gyro_scales else None,
        "gyro_scale_z_last": gyro_scales[-1] if gyro_scales else None,
        "bias_retry_count_last": bias_retries[-1] if bias_retries else None,
        "stationary_reject_flags_seen": sorted(set(stationary_reject_flags)),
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
        "dt_us_mean": statistics.fmean(dt_us) if dt_us else None,
        "dt_us_min": min(dt_us, default=None),
        "dt_us_max": max(dt_us, default=None),
        "age_us_mean": statistics.fmean(age_us) if age_us else None,
        "age_us_max": max(age_us, default=None),
        "temperature_first_c": temperatures[0] if temperatures else None,
        "temperature_last_c": temperatures[-1] if temperatures else None,
        "counter_delta": ({key: int(focus[-1][key] - focus[0][key])
                           for key in ("lost", "timeout", "read_error", "overrun")
                           if key in focus[0] and key in focus[-1]}
                          if len(focus) >= 2 else {}),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--duration", type=float, default=25.0)
    parser.add_argument("--period-ms", type=int, default=200,
                        help="Send imucal,<period-ms> after connecting unless --no-command is set")
    parser.add_argument("--settle-after-command", type=float, default=2.0,
                        help="Seconds to wait after enabling imucal before timed capture")
    parser.add_argument("--startup-timeout", type=float, default=5.0,
                        help="Seconds to retry imucal until the first valid frame")
    parser.add_argument("--no-command", action="store_true",
                        help="Only listen; do not enable/disable imu serial output")
    parser.add_argument("--leave-on", action="store_true",
                        help="Keep imu serial output enabled when exiting")
    parser.add_argument("--json", action="store_true")
    parser.add_argument("--output",
                        help="Optional raw serial log path with host monotonic timestamps")
    args = parser.parse_args()

    samples: list[dict[str, Any]] = []
    state: dict[str, Any] = {}
    start_host = time.monotonic()
    deadline = start_host + args.duration
    output = Path(args.output).open("w", encoding="utf-8") if args.output else None

    try:
        with serial.Serial(args.port, args.baud, timeout=0.1) as ser:
            ser.reset_input_buffer()
            if not args.no_command:
                enable_imucal(ser, args.period_ms, max(0.1, args.startup_timeout))
                time.sleep(max(0.0, args.settle_after_command))
                ser.reset_input_buffer()
            start_host = time.monotonic()
            deadline = start_host + args.duration
            while time.monotonic() < deadline:
                raw = ser.readline()
                if not raw:
                    continue
                host_s = time.monotonic() - start_host
                line = raw.decode("ascii", errors="replace").strip()
                if output is not None:
                    output.write(f"{host_s:.6f}\t{line}\n")
                    output.flush()
                fields = parse_bmi088_line(line)
                if fields is None:
                    fields = parse_imucal_line(line)
                if fields is None:
                    fields = parse_imu_line(line)
                if fields is None:
                    continue
                kind = fields.get("kind")
                if kind == "imucal":
                    yaw = fnum(fields.get("y"))
                    if yaw is not None:
                        state.update({
                            "host_s": host_s,
                            "seq": fields.get("s"),
                            "ready": fields.get("r"),
                            "stable": fields.get("st"),
                            "bias_ok": fields.get("bo"),
                            "yaw_stationary": fields.get("ys"),
                            "stationary_reject_flags": fields.get("sr"),
                            "yaw_deg": yaw,
                            "fusion_raw_yaw_deg": fields.get("yf"),
                            "gyro_integral_yaw_deg": fields.get("yi"),
                            "yaw_nominal_deg": fields.get("yn"),
                            "heading_offset_deg": fields.get("ho"),
                            "uptime_ms": (float(fields["t"]) / 1000.0) if "t" in fields else None,
                            "dt_us": fields.get("dt"),
                            "age_us": fields.get("a"),
                            "gyro_z": fields.get("g"),
                            "gyro_bias_z": fields.get("b"),
                            "gyro_scale_z": fields.get("sc"),
                            "bias_retry_count": fields.get("br"),
                            "gyro_bias_stddev_x": fields.get("sx"),
                            "gyro_bias_stddev_y": fields.get("sy"),
                            "gyro_bias_stddev_z": fields.get("sz"),
                            "temperature_c": fields.get("tc"),
                            "lost": fields.get("l"),
                            "timeout": fields.get("to"),
                            "read_error": fields.get("e"),
                            "overrun": fields.get("o"),
                        })
                        samples.append(dict(state))
                elif kind in {"imu", "dyn"}:
                    yaw = fnum(fields.get("yaw_deg"))
                    if yaw is not None:
                        uptime_ms = fields.get("uptime_ms")
                        if uptime_ms is None:
                            uptime_ms = fields.get("t_ms")
                        state.update({
                            "host_s": host_s,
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
                            "host_s": host_s,
                            "ready": first_present(fields, "rdy", "ready"),
                            "stable": first_present(fields, "stb", "stable"),
                            "bias_ok": first_present(fields, "biasok", "bias_ok", "bias"),
                            "yaw_stationary": fields.get("ys"),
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
                send_command(ser, "imucal,off")
    finally:
        if output is not None:
            output.close()

    result = summarize(samples, start_host, time.monotonic())
    if args.json:
        print(json.dumps(result, indent=2, sort_keys=True))
    else:
        for key, value in result.items():
            print(f"{key}: {value}")
    if not samples:
        print("error: no parseable IMU samples received", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
