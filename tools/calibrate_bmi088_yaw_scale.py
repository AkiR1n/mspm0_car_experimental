#!/usr/bin/env python3
"""Estimate BMI088 yaw scale from a known manual rotation."""

import argparse
import math
import time

import serial

from imu_monitor import parse_imu_line

DEFAULT_SENS = 65.536


def wrap_deg(angle: float) -> float:
    while angle > 180.0:
        angle -= 360.0
    while angle < -180.0:
        angle += 360.0
    return angle


def read_latest_yaw(ser: serial.Serial, timeout_s: float, field: str) -> float:
    deadline = time.monotonic() + timeout_s
    latest = None
    buf = b""

    while time.monotonic() < deadline:
        chunk = ser.read(4096)
        if chunk:
            buf += chunk
            while b"\n" in buf:
                line_bytes, buf = buf.split(b"\n", 1)
                fields = parse_imu_line(line_bytes.decode("ascii", errors="replace").strip())
                if fields and field in fields:
                    latest = float(fields[field])
        elif latest is not None:
            return latest
        else:
            time.sleep(0.01)

    if latest is None:
        raise RuntimeError(f"no imu {field} data received")
    return latest


def read_yaw_samples(ser: serial.Serial, duration_s: float, field: str) -> list[tuple[float, float]]:
    deadline = time.monotonic() + duration_s
    samples: list[tuple[float, float]] = []
    buf = b""

    while time.monotonic() < deadline:
        chunk = ser.read(4096)
        if chunk:
            buf += chunk
            while b"\n" in buf:
                line_bytes, buf = buf.split(b"\n", 1)
                fields = parse_imu_line(line_bytes.decode("ascii", errors="replace").strip())
                if fields and field in fields:
                    samples.append((time.monotonic(), float(fields[field])))
        else:
            time.sleep(0.005)
    return samples


def unwrap_delta(samples: list[tuple[float, float]]) -> float:
    if len(samples) < 2:
        raise RuntimeError("not enough yaw samples")

    total = 0.0
    last = samples[0][1]
    for _, yaw in samples[1:]:
        total += wrap_deg(yaw - last)
        last = yaw
    return total


def main() -> None:
    parser = argparse.ArgumentParser(description="Estimate BMI088 gyro sensitivity from yaw response")
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--angle", type=float, required=True,
                        help="Known signed rotation angle in degrees, e.g. 90 or -180")
    parser.add_argument("--current-sens", type=float, default=DEFAULT_SENS,
                        help="Current gyro sensitivity value. Ignored when --field=yawn")
    parser.add_argument("--field", default="yawn", choices=("yawn", "yaw"),
                        help="Serial yaw field to calibrate from. yawn is nominal and ignores firmware override")
    parser.add_argument("--settle", type=float, default=1.0,
                        help="Seconds to average/settle before and after the move")
    parser.add_argument("--duration", type=float, default=0.0,
                        help="If >0, continuously sample for this many seconds while you rotate")
    args = parser.parse_args()

    with serial.Serial(args.port, args.baud, timeout=0) as ser:
        print(f"Connected to {args.port} @ {args.baud}")
        print(f"Using imu field '{args.field}'")
        print("Keep the board still. Capturing start yaw...")
        time.sleep(args.settle)
        start = read_latest_yaw(ser, 2.0, args.field)
        print(f"start_yaw={start:.3f} deg")
        if args.duration > 0.0:
            input(f"Press Enter, then rotate exactly {args.angle:.3f} deg within {args.duration:.1f}s...")
            samples = [(time.monotonic(), start)]
            samples.extend(read_yaw_samples(ser, args.duration, args.field))
            time.sleep(args.settle)
            end = read_latest_yaw(ser, 2.0, args.field)
            samples.append((time.monotonic(), end))
            measured = unwrap_delta(samples)
        else:
            input(f"Rotate exactly {args.angle:.3f} deg, stop, then press Enter...")
            time.sleep(args.settle)
            end = read_latest_yaw(ser, 2.0, args.field)
            measured = wrap_deg(end - start)

    if math.isclose(measured, 0.0, abs_tol=1e-3):
        raise RuntimeError("measured yaw delta is too small")

    ratio = args.angle / measured
    current_sens = DEFAULT_SENS if args.field == "yawn" else args.current_sens
    recommended_sens = current_sens / ratio

    print(f"end_yaw={end:.3f} deg")
    print(f"measured_delta={measured:.3f} deg")
    print(f"target_delta={args.angle:.3f} deg")
    print(f"scale_ratio=target/measured={ratio:.6f}")
    print(f"base_sens={current_sens:.3f} LSB/dps")
    print(f"recommended BMI088_DEBUG_GYRO_SENS_OVERRIDE={recommended_sens:.3f}")


if __name__ == "__main__":
    main()
