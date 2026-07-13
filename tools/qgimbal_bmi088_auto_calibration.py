#!/usr/bin/env python3
"""Automatic BMI088 yaw calibration using QGimbal encoder feedback.

The BMI088 firmware provides ``imucal`` text frames on one serial port. The
QGimbal USB CDC shell provides commands and ``status`` feedback on another
serial port. The gimbal rotates at a controlled speed, its motor encoder
supplies the reference angle, and the program calculates the BMI088
sensitivity from the measured yaw delta.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import queue
import statistics
import threading
import time
from collections import deque
from dataclasses import asdict, dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Any

import serial


NOMINAL_SENS_LSB_PER_DPS = 65.536
DEFAULT_CURRENT_SENS = 66.31487
DEFAULT_IMU_PORT = "/dev/ttyUSB0"
DEFAULT_GIMBAL_PORT = "/dev/ttyACM1"
DEFAULT_BAUD = 115200
DEFAULT_SPEED_RPM = 10.0
DEFAULT_TURNS = 4.0
IMU_PERIOD_MS = 100
GIMBAL_POLL_S = 0.10
GUI_POLL_MS = 30
IMU_COMMAND_BYTE_DELAY_S = 0.02
IMU_TIMEOUT_S = 1.0
GIMBAL_TIMEOUT_S = 0.8
BASELINE_S = 1.0
SETTLE_S = 1.5
GIMBAL_STILL_RPM = 0.35
GIMBAL_MOTION_MIN_RPM = 1.0
GIMBAL_MOTION_START_TIMEOUT_S = 3.0
GIMBAL_STALL_TIMEOUT_S = 3.0
GIMBAL_MAX_CURRENT_A = 1.60
GIMBAL_MIN_VOLTAGE_V = 8.0
IMU_STILL_DPS = 0.5
IMU_SATURATION_DPS = 475.0
MIN_REFERENCE_DEG = 300.0
STOP_LEAD_DEG = 12.0
SLOWDOWN_LEAD_DEG = 90.0
DEFAULT_APPROACH_SPEED_RPM = 4.0
DEFAULT_REFERENCE_SIGN = -1
REFERENCE_TOLERANCE_DEG = 40.0
MAX_RUN_S = 120.0
MAX_CALIBRATION_SPEED_RPM = 30.0
MAX_CALIBRATION_TURNS = 10.0

@dataclass
class GimbalFeedback:
    received_at: float
    can_id: str
    status: str
    control_mode: str
    motor_current_a: float
    motor_speed_rpm: float
    motor_angle_rad: float
    voltage_v: float

    @property
    def enabled(self) -> bool:
        return self.status.lower() == "enabled"


def parse_qgimbal_status(fields: dict[str, str],
                         received_at: float | None = None) -> GimbalFeedback | None:
    required = {"CAN ID", "Status", "CtrlMode", "Current", "Speed", "Angle", "Voltage"}
    if not required.issubset(fields):
        return None

    def number(name: str) -> float:
        return float(fields[name].split()[0])

    try:
        return GimbalFeedback(
            received_at=time.monotonic() if received_at is None else received_at,
            can_id=fields["CAN ID"],
            status=fields["Status"],
            control_mode=fields["CtrlMode"],
            motor_current_a=number("Current"),
            motor_speed_rpm=number("Speed"),
            motor_angle_rad=number("Angle"),
            voltage_v=number("Voltage"),
        )
    except ValueError:
        return None


def parse_scalar(value: str) -> int | float | str:
    try:
        return int(value, 0)
    except ValueError:
        try:
            return float(value)
        except ValueError:
            return value


def parse_imucal_line(line: str, received_at: float | None = None) -> dict[str, Any] | None:
    if not line.startswith("imucal,"):
        return None
    fields: dict[str, Any] = {}
    for part in line.split(",")[1:]:
        if "=" not in part:
            return None
        key, value = part.split("=", 1)
        fields[key] = parse_scalar(value)
    required = {"s", "t", "dt", "a", "y", "yn", "g", "gn", "b", "bn",
                "tc", "r", "st", "bo", "l", "to", "e", "o"}
    if not required.issubset(fields):
        return None
    fields["host_time"] = time.monotonic() if received_at is None else received_at
    return fields


def unwrap_delta_rad(previous_wrapped: float, current_wrapped: float) -> float:
    delta = current_wrapped - previous_wrapped
    while delta > math.pi:
        delta -= 2.0 * math.pi
    while delta < -math.pi:
        delta += 2.0 * math.pi
    return delta


class ImuWorker:
    def __init__(self, port: str, baud: int, events: queue.Queue[tuple[str, Any]]) -> None:
        self.port = port
        self.baud = baud
        self.events = events
        self.stop_event = threading.Event()
        self.thread: threading.Thread | None = None

    def start(self) -> None:
        self.thread = threading.Thread(target=self._run, name="bmi088-serial", daemon=True)
        self.thread.start()

    def stop(self) -> None:
        self.stop_event.set()
        if self.thread is not None:
            self.thread.join(timeout=1.5)

    def _send_command(self, ser: serial.Serial, command: str) -> None:
        for byte in f"{command}\r".encode("ascii"):
            if self.stop_event.is_set():
                return
            ser.write(bytes((byte,)))
            ser.flush()
            time.sleep(IMU_COMMAND_BYTE_DELAY_S)

    def _run(self) -> None:
        ser: serial.Serial | None = None
        buffer = b""
        last_sample = 0.0
        last_command = 0.0
        try:
            ser = serial.Serial(self.port, self.baud, timeout=0.03)
            ser.reset_input_buffer()
            self.events.put(("imu_status", f"BMI088 已连接 {self.port}"))
            while not self.stop_event.is_set():
                now = time.monotonic()
                if ((last_sample == 0.0 or now - last_sample > IMU_TIMEOUT_S) and
                        now - last_command > 1.5):
                    self._send_command(ser, f"imucal,{IMU_PERIOD_MS}")
                    last_command = time.monotonic()
                chunk = ser.read(512)
                if not chunk:
                    continue
                buffer += chunk
                while b"\n" in buffer:
                    raw, buffer = buffer.split(b"\n", 1)
                    received_at = time.monotonic()
                    line = raw.decode("ascii", errors="replace").strip()
                    if not line:
                        continue
                    self.events.put(("imu_line", (received_at, line)))
                    sample = parse_imucal_line(line, received_at)
                    if sample is not None:
                        last_sample = received_at
                        self.events.put(("imu", sample))
        except Exception as exc:
            self.events.put(("imu_status", f"BMI088 串口错误: {exc}"))
        finally:
            if ser is not None:
                try:
                    ser.write(b"imucal,off\r")
                    ser.flush()
                    time.sleep(0.05)
                except Exception:
                    pass
                try:
                    ser.close()
                except Exception:
                    pass


class GimbalWorker:
    def __init__(self, port: str, baud: int, events: queue.Queue[tuple[str, Any]]) -> None:
        self.port = port
        self.baud = baud
        self.events = events
        self.commands: queue.Queue[str] = queue.Queue()
        self.emergency_event = threading.Event()
        self.stop_event = threading.Event()
        self.thread: threading.Thread | None = None

    def start(self) -> None:
        self.thread = threading.Thread(target=self._run, name="qgimbal-serial", daemon=True)
        self.thread.start()

    def send(self, command: str) -> None:
        self.commands.put(command)

    def emergency_stop(self) -> None:
        self.emergency_event.set()

    def stop(self) -> None:
        self.emergency_stop()
        time.sleep(0.08)
        self.stop_event.set()
        if self.thread is not None:
            self.thread.join(timeout=1.5)

    def _run(self) -> None:
        ser: serial.Serial | None = None
        status_fields: dict[str, str] | None = None
        next_poll = 0.0

        def write_command(command: str) -> None:
            assert ser is not None
            ser.write(f"{command}\r\n".encode("ascii"))
            ser.flush()
            self.events.put(("gimbal_tx", command))

        try:
            ser = serial.Serial(self.port, self.baud, timeout=0.02)
            ser.reset_input_buffer()
            self.events.put(("gimbal_status", f"QGimbal 已连接 {self.port}"))
            write_command("ctrl speed 0")
            write_command("disable")
            while not self.stop_event.is_set():
                if self.emergency_event.is_set():
                    while True:
                        try:
                            self.commands.get_nowait()
                        except queue.Empty:
                            break
                    write_command("ctrl speed 0")
                    write_command("disable")
                    self.emergency_event.clear()
                while True:
                    try:
                        command = self.commands.get_nowait()
                    except queue.Empty:
                        break
                    write_command(command)

                now = time.monotonic()
                if now >= next_poll:
                    write_command("status")
                    next_poll = now + GIMBAL_POLL_S

                raw = ser.readline()
                if not raw:
                    continue
                line = raw.decode("utf-8", errors="replace").strip()
                self.events.put(("gimbal_line", (time.monotonic(), line)))
                if line == "Motor Status:":
                    status_fields = {}
                elif status_fields is not None and ":" in line:
                    key, value = line.split(":", 1)
                    status_fields[key.strip()] = value.strip()
                    if key.strip() == "Voltage":
                        feedback = parse_qgimbal_status(status_fields, time.monotonic())
                        status_fields = None
                        if feedback is not None:
                            self.events.put(("gimbal", feedback))
        except Exception as exc:
            self.events.put(("gimbal_status", f"QGimbal 串口错误: {exc}"))
            if ser is not None:
                try:
                    ser.write(b"ctrl speed 0\r\ndisable\r\n")
                    ser.flush()
                except Exception:
                    pass
        finally:
            if ser is not None:
                try:
                    ser.write(b"ctrl speed 0\r\ndisable\r\n")
                    ser.flush()
                    time.sleep(0.05)
                except Exception:
                    pass
                try:
                    ser.close()
                except Exception:
                    pass


@dataclass
class CalibrationRun:
    index: int
    direction: int
    target_turns: float
    speed_rpm: float
    status: str = "等待"
    reference_deg: float | None = None
    measured_scaled_deg: float | None = None
    measured_nominal_deg: float | None = None
    recommended_sens: float | None = None
    duration_s: float | None = None
    result: dict[str, Any] | None = None


@dataclass
class ActiveCalibration:
    run_index: int
    started_at: float
    reference_start_rad: float
    reference_last_wrapped_rad: float
    reference_unwrapped_rad: float
    imu_start_samples: list[dict[str, Any]]
    imu_start_counters: dict[str, int]
    imu_samples: list[dict[str, Any]] = field(default_factory=list)
    gimbal_samples: list[dict[str, Any]] = field(default_factory=list)
    stop_sent: bool = False
    slowdown_sent: bool = False
    settle_since: float | None = None
    speed_violation_count: int = 0
    speed_check_received_at: float | None = None
    last_motion_at: float | None = None


def gimbal_speed_fault(active: ActiveCalibration, measured_speed_rpm: float,
                       feedback_received_at: float, requested_speed_rpm: float) -> str | None:
    speed_limit = max(abs(requested_speed_rpm) * 1.5,
                      abs(requested_speed_rpm) + 5.0)
    hard_speed_limit = min(35.0, max(20.0, abs(requested_speed_rpm) * 2.5))
    measured_abs = abs(measured_speed_rpm)

    if measured_abs > hard_speed_limit:
        return f"QGimbal 严重超速 {measured_speed_rpm:+.2f} rpm"
    if active.speed_check_received_at != feedback_received_at:
        active.speed_check_received_at = feedback_received_at
        if measured_abs > speed_limit:
            active.speed_violation_count += 1
        else:
            active.speed_violation_count = 0
    if active.speed_violation_count >= 3:
        return (f"QGimbal 持续速度异常 {measured_speed_rpm:+.2f} rpm "
                f"({active.speed_violation_count} frames)")
    return None


class CalibrationController:
    def __init__(self, current_sens: float) -> None:
        self.current_sens = current_sens

    @staticmethod
    def median(samples: list[dict[str, Any]], key: str) -> float:
        return statistics.median(float(sample[key]) for sample in samples)

    def calculate(self, active: ActiveCalibration, end_samples: list[dict[str, Any]],
                  reference_deg: float, duration_s: float) -> dict[str, Any]:
        start_y = self.median(active.imu_start_samples, "y")
        start_yn = self.median(active.imu_start_samples, "yn")
        end_y = self.median(end_samples, "y")
        end_yn = self.median(end_samples, "yn")
        measured_y = end_y - start_y
        measured_yn = end_yn - start_yn
        if abs(reference_deg) < MIN_REFERENCE_DEG:
            raise ValueError(f"云台参考角度过小 {reference_deg:.2f}°")
        if measured_yn * reference_deg <= 0.0:
            raise ValueError("BMI088 与云台参考方向相反")
        latest = end_samples[-1]
        counter_delta = {key: int(latest[key]) - active.imu_start_counters[key]
                         for key in ("l", "to", "e", "o")}
        if any(counter_delta.values()):
            raise ValueError(f"BMI088 采样错误增长 {counter_delta}")
        nominal_peak = max(abs(float(sample["gn"])) for sample in active.imu_samples)
        if nominal_peak >= IMU_SATURATION_DPS:
            raise ValueError(f"BMI088 接近饱和 {nominal_peak:.1f} dps")
        recommended_nominal = NOMINAL_SENS_LSB_PER_DPS * measured_yn / reference_deg
        recommended_scaled = self.current_sens * measured_y / reference_deg
        return {
            "reference_deg": reference_deg,
            "measured_scaled_deg": measured_y,
            "measured_nominal_deg": measured_yn,
            "scaled_error_deg": measured_y - reference_deg,
            "nominal_error_deg": measured_yn - reference_deg,
            "recommended_sens_from_nominal": recommended_nominal,
            "recommended_sens_from_scaled": recommended_scaled,
            "duration_s": duration_s,
            "temperature_start_c": self.median(active.imu_start_samples, "tc"),
            "temperature_end_c": self.median(end_samples, "tc"),
            "gyro_nominal_peak_dps": nominal_peak,
            "counter_delta": counter_delta,
        }


def fit_scale_and_bias(runs: list[CalibrationRun]) -> dict[str, Any] | None:
    """Robustly fit reference = scale * nominal_integral + bias * duration."""
    rows = [run.result for run in runs if run.result is not None]
    if len(rows) < 2:
        return None
    if not (any(float(row["reference_deg"]) > 0.0 for row in rows) and
            any(float(row["reference_deg"]) < 0.0 for row in rows)):
        return None

    weights = [1.0] * len(rows)

    def solve() -> tuple[float, float]:
        xx = xt = tt = xy = ty = 0.0
        for row, weight in zip(rows, weights):
            x = float(row["measured_nominal_deg"])
            t = float(row["duration_s"])
            y = float(row["reference_deg"])
            xx += weight * x * x
            xt += weight * x * t
            tt += weight * t * t
            xy += weight * x * y
            ty += weight * t * y
        det = xx * tt - xt * xt
        if abs(det) < 1.0e-9:
            raise ValueError("scale/bias fit is singular")
        return ((xy * tt - ty * xt) / det,
                (xx * ty - xt * xy) / det)

    scale = 1.0
    bias_correction_dps = 0.0
    for _ in range(6):
        scale, bias_correction_dps = solve()
        residuals = [
            (scale * float(row["measured_nominal_deg"]) +
             bias_correction_dps * float(row["duration_s"]) -
             float(row["reference_deg"]))
            for row in rows
        ]
        center = statistics.median(residuals)
        mad = statistics.median(abs(value - center) for value in residuals)
        robust_sigma = max(1.4826 * mad, 0.05)
        huber_limit = 1.5 * robust_sigma
        weights[:] = [
            1.0 if abs(value - center) <= huber_limit
            else huber_limit / abs(value - center)
            for value in residuals
        ]

    residuals = [
        (scale * float(row["measured_nominal_deg"]) +
         bias_correction_dps * float(row["duration_s"]) -
         float(row["reference_deg"]))
        for row in rows
    ]
    effective_sens = NOMINAL_SENS_LSB_PER_DPS / scale
    residual_bias_nominal_dps = -bias_correction_dps / scale
    positive_sens = [
        NOMINAL_SENS_LSB_PER_DPS * float(row["measured_nominal_deg"]) /
        float(row["reference_deg"])
        for row in rows if float(row["reference_deg"]) > 0.0
    ]
    negative_sens = [
        NOMINAL_SENS_LSB_PER_DPS * float(row["measured_nominal_deg"]) /
        float(row["reference_deg"])
        for row in rows if float(row["reference_deg"]) < 0.0
    ]
    direction_mismatch = abs(statistics.mean(positive_sens) -
                             statistics.mean(negative_sens)) / effective_sens
    return {
        "model": "reference_deg=scale_z*nominal_integral_deg+bias_correction_dps*duration_s",
        "sample_count": len(rows),
        "scale_z": scale,
        "effective_sens_lsb_per_dps": effective_sens,
        "bias_correction_dps": bias_correction_dps,
        "residual_bias_nominal_dps": residual_bias_nominal_dps,
        "rmse_deg": math.sqrt(statistics.mean(value * value for value in residuals)),
        "max_abs_residual_deg": max(abs(value) for value in residuals),
        "direction_mismatch_ratio": direction_mismatch,
        "weights": weights,
        "residuals_deg": residuals,
    }


class App:
    def __init__(self, root: Any, args: argparse.Namespace) -> None:
        import tkinter as tk
        from tkinter import ttk

        self.root = root
        self.args = args
        self.events: queue.Queue[tuple[str, Any]] = queue.Queue()
        self.imu_worker = ImuWorker(args.imu_port, args.baud, self.events)
        self.gimbal_worker = GimbalWorker(args.gimbal_port, args.baud, self.events)
        self.controller = CalibrationController(args.current_sens)
        self.latest_imu: dict[str, Any] | None = None
        self.latest_gimbal: GimbalFeedback | None = None
        self.imu_history: deque[dict[str, Any]] = deque(maxlen=1000)
        self.gimbal_unwrapped_rad = 0.0
        self.gimbal_last_wrapped_rad: float | None = None
        self.imu_connection_status = "BMI088 连接中"
        self.gimbal_connection_status = "QGimbal 连接中"
        self.active: ActiveCalibration | None = None
        self.state = "WAIT_CONNECTIONS"
        self.auto_start_deadline = time.monotonic() + 15.0
        self.current_run = 0
        if args.speeds:
            self.runs = []
            directions = ((1, -1) if args.directions == "both" else
                          ((1,) if args.directions == "positive" else (-1,)))
            for speed in args.speeds:
                for direction in directions:
                    self.runs.append(CalibrationRun(len(self.runs), direction,
                                                    args.turns, speed))
        else:
            self.runs = [CalibrationRun(i, 1 if i % 2 == 0 else -1,
                                        args.turns, args.speed_rpm)
                         for i in range(args.runs)]
        self.row_vars: list[dict[str, Any]] = []
        self.session_dir = args.output_dir / datetime.now().strftime("%Y%m%d_%H%M%S")
        self.session_dir.mkdir(parents=True, exist_ok=True)
        self.imu_log = (self.session_dir / "imu_raw.log").open("w", encoding="utf-8")
        self.gimbal_text_log = (self.session_dir / "gimbal_raw.log").open(
            "w", encoding="utf-8")
        self.gimbal_log = (self.session_dir / "gimbal_feedback.csv").open("w", newline="", encoding="utf-8")
        self.gimbal_writer = csv.DictWriter(self.gimbal_log, fieldnames=GimbalFeedback.__dataclass_fields__.keys())
        self.gimbal_writer.writeheader()

        root.title("QGimbal + BMI088 自动校准")
        root.geometry("1180x720")
        root.minsize(1020, 650)
        root.protocol("WM_DELETE_WINDOW", self.close)
        style = ttk.Style(root)
        style.configure("Title.TLabel", font=("TkDefaultFont", 15, "bold"))
        style.configure("Prompt.TLabel", font=("TkDefaultFont", 18, "bold"))
        style.configure("Value.TLabel", font=("TkDefaultFont", 13, "bold"))

        main = ttk.Frame(root, padding=12)
        main.pack(fill="both", expand=True)
        main.columnconfigure(0, weight=1)
        main.rowconfigure(3, weight=1)
        header = ttk.Frame(main)
        header.grid(row=0, column=0, sticky="ew")
        header.columnconfigure(1, weight=1)
        ttk.Label(header, text="QGimbal + BMI088 自动校准", style="Title.TLabel").grid(row=0, column=0, sticky="w")
        self.connection_var = tk.StringVar(value="BMI088 连接中 | QGimbal 连接中")
        ttk.Label(header, textvariable=self.connection_var).grid(row=0, column=1, sticky="e")

        self.prompt_var = tk.StringVar(value="请确认云台机械安装和线缆余量")
        ttk.Label(main, textvariable=self.prompt_var, style="Prompt.TLabel", anchor="center",
                  padding=(8, 18)).grid(row=1, column=0, sticky="ew")

        metrics = ttk.Frame(main)
        metrics.grid(row=2, column=0, sticky="ew", pady=(0, 12))
        self.metric_vars = {key: tk.StringVar(value="-") for key in
                            ("imu", "gimbal", "reference", "yaw", "speed", "errors")}
        labels = (("BMI088", "imu"), ("QGimbal", "gimbal"), ("参考角度", "reference"),
                  ("BMI088 Yaw", "yaw"), ("云台速度", "speed"), ("错误 L/T/E/O", "errors"))
        for col, (label, key) in enumerate(labels):
            metrics.columnconfigure(col, weight=1)
            box = ttk.Frame(metrics, padding=6)
            box.grid(row=0, column=col, sticky="nsew")
            ttk.Label(box, text=label).pack(anchor="w")
            ttk.Label(box, textvariable=self.metric_vars[key], style="Value.TLabel").pack(anchor="w")

        table = ttk.Frame(main)
        table.grid(row=3, column=0, sticky="nsew")
        headers = ("轮次", "方向", "参考角度", "scaled", "nominal", "推荐灵敏度", "状态")
        for col, text in enumerate(headers):
            table.columnconfigure(col, weight=1 if col >= 2 else 0)
            ttk.Label(table, text=text, font=("TkDefaultFont", 10, "bold"), padding=6).grid(row=0, column=col, sticky="ew")
        for run in self.runs:
            vars_ = {key: tk.StringVar(value="-") for key in
                     ("reference", "scaled", "nominal", "sens")}
            vars_["status"] = tk.StringVar(value=run.status)
            row = run.index + 1
            ttk.Label(table, text=str(run.index + 1), padding=6).grid(row=row, column=0)
            ttk.Label(table, text="正向" if run.direction > 0 else "反向", padding=6).grid(row=row, column=1)
            for col, key in enumerate(("reference", "scaled", "nominal", "sens", "status"), start=2):
                ttk.Label(table, textvariable=vars_[key], padding=6).grid(row=row, column=col, sticky="w")
            self.row_vars.append(vars_)

        controls = ttk.Frame(main, padding=(0, 12, 0, 0))
        controls.grid(row=4, column=0, sticky="ew")
        controls.columnconfigure(3, weight=1)
        self.enable_button = ttk.Button(controls, text="使能并检查", command=self.enable_and_check)
        self.start_button = ttk.Button(controls, text="开始自动校准", command=self.start_group, state="disabled")
        self.stop_button = ttk.Button(controls, text="紧急停止", command=self.emergency_stop)
        self.enable_button.grid(row=0, column=0, padx=(0, 8))
        self.start_button.grid(row=0, column=1, padx=8)
        self.stop_button.grid(row=0, column=2, padx=8)
        self.summary_var = tk.StringVar(value=f"0 / {len(self.runs)}")
        ttk.Label(controls, textvariable=self.summary_var).grid(row=0, column=3, sticky="e")
        ttk.Label(controls, text=str(self.session_dir)).grid(row=1, column=0, columnspan=4, sticky="e", pady=(8, 0))

        self.imu_worker.start()
        self.gimbal_worker.start()
        root.after(GUI_POLL_MS, self.poll_events)
        root.after(100, self.tick)
        root.after(250, self.refresh_ui)
        if args.auto_start:
            root.after(250, self.auto_start_tick)

    def close(self) -> None:
        self.emergency_stop()
        self.save_session()
        self.imu_worker.stop()
        self.gimbal_worker.stop()
        self.imu_log.close()
        self.gimbal_text_log.close()
        self.gimbal_log.close()
        self.root.destroy()

    def poll_events(self) -> None:
        while True:
            try:
                kind, payload = self.events.get_nowait()
            except queue.Empty:
                break
            if kind == "imu_status" or kind == "gimbal_status":
                if kind == "imu_status":
                    self.imu_connection_status = str(payload)
                else:
                    self.gimbal_connection_status = str(payload)
                self.connection_var.set(
                    f"{self.imu_connection_status} | {self.gimbal_connection_status}")
                if "错误" in str(payload):
                    self.emergency_stop()
            elif kind == "imu_line":
                received_at, line = payload
                self.imu_log.write(f"{received_at:.6f}\t{line}\n")
                self.imu_log.flush()
            elif kind == "gimbal_line":
                received_at, line = payload
                if line:
                    self.gimbal_text_log.write(f"{received_at:.6f}\t{line}\n")
                    self.gimbal_text_log.flush()
            elif kind == "imu":
                self.latest_imu = payload
                self.imu_history.append(payload)
                if self.active is not None:
                    self.active.imu_samples.append(dict(payload))
            elif kind == "gimbal":
                feedback: GimbalFeedback = payload
                self.latest_gimbal = feedback
                self.gimbal_writer.writerow(asdict(feedback))
                self.gimbal_log.flush()
                if self.gimbal_last_wrapped_rad is not None:
                    self.gimbal_unwrapped_rad += unwrap_delta_rad(
                        self.gimbal_last_wrapped_rad, feedback.motor_angle_rad)
                self.gimbal_last_wrapped_rad = feedback.motor_angle_rad
                if self.active is not None:
                    self.active.reference_unwrapped_rad = self.gimbal_unwrapped_rad
                    self.active.reference_last_wrapped_rad = feedback.motor_angle_rad
                    self.active.gimbal_samples.append(asdict(feedback))
        self.root.after(GUI_POLL_MS, self.poll_events)

    def ready(self) -> tuple[bool, str]:
        now = time.monotonic()
        if self.latest_imu is None or now - float(self.latest_imu["host_time"]) > IMU_TIMEOUT_S:
            return False, "等待 BMI088"
        if self.latest_gimbal is None or now - self.latest_gimbal.received_at > GIMBAL_TIMEOUT_S:
            return False, "等待 QGimbal 反馈"
        if not self.latest_gimbal.enabled:
            return False, "等待 QGimbal 使能"
        if self.latest_gimbal.voltage_v < GIMBAL_MIN_VOLTAGE_V:
            return False, f"QGimbal 欠压 {self.latest_gimbal.voltage_v:.2f} V，请接通主电源"
        if not (int(self.latest_imu["r"]) and int(self.latest_imu["st"]) and int(self.latest_imu["bo"])):
            return False, "等待 BMI088 ready/stable/bias"
        if abs(float(self.latest_imu["g"])) > IMU_STILL_DPS:
            return False, "BMI088 未静止"
        if abs(self.latest_gimbal.motor_speed_rpm) > GIMBAL_STILL_RPM:
            return False, "云台未静止"
        return True, "可以开始"

    def enable_and_check(self) -> None:
        if self.latest_gimbal is None:
            self.prompt_var.set("等待 QGimbal 反馈")
            return
        if self.latest_gimbal.voltage_v < GIMBAL_MIN_VOLTAGE_V:
            self.prompt_var.set(
                f"QGimbal 欠压 {self.latest_gimbal.voltage_v:.2f} V，请接通 8-24 V 主电源")
            return
        self.gimbal_worker.send("enable")
        self.state = "CHECKING"
        self.prompt_var.set("已发送使能，检查反馈和静止状态")

    def auto_start_tick(self) -> None:
        if self.state not in {"WAIT_CONNECTIONS", "CHECKING"}:
            return
        if time.monotonic() >= self.auto_start_deadline:
            self.prompt_var.set("自动启动失败: 预检超时")
            self.state = "FAILED"
            self.gimbal_worker.emergency_stop()
            if self.args.exit_when_done:
                self.root.after(1000, self.close)
            return
        if self.latest_imu is None or self.latest_gimbal is None:
            self.root.after(200, self.auto_start_tick)
            return
        if self.state == "WAIT_CONNECTIONS":
            self.enable_and_check()
        elif self.state == "CHECKING":
            ok, reason = self.ready()
            self.prompt_var.set(reason)
            if ok:
                self.start_group()
                return
        self.root.after(200, self.auto_start_tick)

    def start_group(self) -> None:
        ok, reason = self.ready()
        if not ok:
            self.prompt_var.set(reason)
            return
        self.current_run = 0
        self.state = "START_RUN"
        self.start_button.configure(state="disabled")
        self.enable_button.configure(state="disabled")

    def start_run(self) -> None:
        ok, reason = self.ready()
        if not ok:
            self.prompt_var.set(f"下一轮等待：{reason}")
            return
        baseline = [dict(sample) for sample in self.imu_history
                    if float(sample["host_time"]) >= time.monotonic() - BASELINE_S]
        if len(baseline) < 8:
            self.prompt_var.set("等待 BMI088 基线样本")
            return
        run = self.runs[self.current_run]
        self.active = ActiveCalibration(
            run_index=self.current_run,
            started_at=time.monotonic(),
            reference_start_rad=self.gimbal_unwrapped_rad,
            reference_last_wrapped_rad=self.latest_gimbal.motor_angle_rad,
            reference_unwrapped_rad=self.gimbal_unwrapped_rad,
            imu_start_samples=baseline,
            imu_start_counters={key: int(self.latest_imu[key]) for key in ("l", "to", "e", "o")},
            last_motion_at=time.monotonic(),
        )
        run.status = "旋转中"
        self.row_vars[self.current_run]["status"].set(run.status)
        self.gimbal_worker.send(f"ctrl speed {run.direction * abs(run.speed_rpm):.6g}")
        self.state = "ROTATING"

    def raw_reference_delta_deg(self, active: ActiveCalibration) -> float:
        return math.degrees(self.gimbal_unwrapped_rad - active.reference_start_rad)

    def reference_delta_deg(self, active: ActiveCalibration) -> float:
        return self.args.reference_sign * self.raw_reference_delta_deg(active)

    def target_reference_deg(self, run: CalibrationRun) -> float:
        return self.args.reference_sign * run.direction * run.target_turns * 360.0

    def rotating_fault(self, active: ActiveCalibration) -> str | None:
        now = time.monotonic()
        if self.latest_imu is None or now - float(self.latest_imu["host_time"]) > IMU_TIMEOUT_S:
            return "BMI088 数据超时"
        if self.latest_gimbal is None or now - self.latest_gimbal.received_at > GIMBAL_TIMEOUT_S:
            return "QGimbal 反馈超时"
        if not self.latest_gimbal.enabled:
            return "QGimbal 意外失能"
        if self.latest_gimbal.voltage_v < GIMBAL_MIN_VOLTAGE_V:
            return f"QGimbal 欠压 {self.latest_gimbal.voltage_v:.2f} V"
        elapsed = now - active.started_at
        if elapsed >= 1.0 and self.latest_gimbal.control_mode != "SpeedCtrl":
            return f"QGimbal 控制模式异常 {self.latest_gimbal.control_mode}"
        if abs(self.latest_gimbal.motor_current_a) >= GIMBAL_MAX_CURRENT_A:
            return f"QGimbal 电流异常 {self.latest_gimbal.motor_current_a:+.2f} A"
        run = self.runs[self.current_run]
        speed_fault = gimbal_speed_fault(active,
                                         self.latest_gimbal.motor_speed_rpm,
                                         self.latest_gimbal.received_at,
                                         run.speed_rpm)
        if speed_fault is not None:
            return speed_fault
        counter_delta = {key: int(self.latest_imu[key]) - active.imu_start_counters[key]
                         for key in ("l", "to", "e", "o")}
        if any(counter_delta.values()):
            return f"BMI088 采样错误增长 {counter_delta}"
        if abs(float(self.latest_imu["gn"])) >= IMU_SATURATION_DPS:
            return f"BMI088 接近饱和 {float(self.latest_imu['gn']):+.1f} dps"
        raw_reference_deg = self.raw_reference_delta_deg(active)
        reference_deg = self.args.reference_sign * raw_reference_deg
        if (elapsed >= GIMBAL_MOTION_START_TIMEOUT_S and abs(reference_deg) < 3.0 and
                abs(self.latest_gimbal.motor_speed_rpm) < GIMBAL_MOTION_MIN_RPM):
            return "QGimbal 未起转"
        if abs(raw_reference_deg) >= 20.0:
            if raw_reference_deg * run.direction <= 0.0:
                return "QGimbal 编码器方向与速度命令相反"
            measured_yn = float(self.latest_imu["yn"]) - self.controller.median(
                active.imu_start_samples, "yn")
            if abs(measured_yn) >= 10.0 and measured_yn * reference_deg <= 0.0:
                return "BMI088 yaw 与云台参考方向相反"
        if abs(self.latest_gimbal.motor_speed_rpm) >= GIMBAL_MOTION_MIN_RPM:
            active.last_motion_at = now
        elif (abs(reference_deg) >= 3.0 and active.last_motion_at is not None and
              now - active.last_motion_at >= GIMBAL_STALL_TIMEOUT_S):
            return f"QGimbal 持续停转 {now - active.last_motion_at:.1f} s"
        return None

    def stop_motion(self) -> None:
        if self.active is None or self.active.stop_sent:
            return
        self.active.stop_sent = True
        self.gimbal_worker.send("ctrl speed 0")
        self.state = "SETTLING"
        self.prompt_var.set("已发送停止，等待云台和 BMI088 稳定")

    def finalize_run(self) -> None:
        if self.active is None or self.latest_gimbal is None:
            return
        active = self.active
        run = self.runs[self.current_run]
        end_samples = [sample for sample in active.imu_samples
                       if float(sample["host_time"]) >= time.monotonic() - BASELINE_S]
        reference_deg = self.reference_delta_deg(active)
        try:
            if not end_samples:
                raise ValueError("缺少结束静止样本")
            result = self.controller.calculate(
                active, end_samples, reference_deg, time.monotonic() - active.started_at)
            target_deg = self.target_reference_deg(run)
            if abs(reference_deg - target_deg) > REFERENCE_TOLERANCE_DEG:
                raise ValueError(
                    f"云台实际角度 {reference_deg:.1f}° 偏离目标 {target_deg:.1f}°")
            run.reference_deg = reference_deg
            run.measured_scaled_deg = result["measured_scaled_deg"]
            run.measured_nominal_deg = result["measured_nominal_deg"]
            run.recommended_sens = result["recommended_sens_from_nominal"]
            run.duration_s = result["duration_s"]
            run.result = result
            run.status = "完成"
            row = self.row_vars[self.current_run]
            row["reference"].set(f"{reference_deg:+.3f}°")
            row["scaled"].set(f"{result['measured_scaled_deg']:+.3f}°")
            row["nominal"].set(f"{result['measured_nominal_deg']:+.3f}°")
            row["sens"].set(f"{run.recommended_sens:.4f}")
            row["status"].set("完成")
            self.write_run_csv(active, run)
            self.active = None
            self.current_run += 1
            self.save_session()
            if self.current_run >= len(self.runs):
                self.state = "COMPLETE"
                self.gimbal_worker.send("disable")
                self.prompt_var.set("自动校准完成，云台已失能")
                self.root.bell()
                if self.args.exit_when_done:
                    self.root.after(1000, self.close)
            else:
                self.state = "START_RUN"
                self.prompt_var.set("本轮完成，稳定后自动开始下一轮")
        except Exception as exc:
            run.status = f"失败: {exc}"
            self.row_vars[self.current_run]["status"].set(run.status)
            self.state = "FAILED"
            self.active = None
            self.gimbal_worker.emergency_stop()
            self.prompt_var.set(run.status)
            self.enable_button.configure(state="normal")
            self.save_session()
            if self.args.exit_when_done:
                self.root.after(1000, self.close)

    def emergency_stop(self) -> None:
        self.gimbal_worker.emergency_stop()
        if self.state not in {"COMPLETE", "WAIT_CONNECTIONS"}:
            self.state = "STOPPED"
            self.prompt_var.set("已紧急停止并失能云台")
        self.active = None
        self.start_button.configure(state="disabled")
        self.enable_button.configure(state="normal")
        self.save_session()

    def tick(self) -> None:
        now = time.monotonic()
        if self.state == "CHECKING":
            ok, reason = self.ready()
            self.prompt_var.set(reason)
            self.start_button.configure(state="normal" if ok else "disabled")
        elif self.state == "START_RUN":
            self.start_run()
        elif self.state == "ROTATING" and self.active is not None:
            run = self.runs[self.current_run]
            fault = self.rotating_fault(self.active)
            if fault is not None:
                run.status = f"失败: {fault}"
                self.row_vars[self.current_run]["status"].set(run.status)
                self.state = "FAILED"
                self.prompt_var.set(run.status)
                self.gimbal_worker.emergency_stop()
                self.active = None
                self.enable_button.configure(state="normal")
                self.save_session()
                if self.args.exit_when_done:
                    self.root.after(1000, self.close)
                self.root.after(50, self.tick)
                return
            reference_deg = self.reference_delta_deg(self.active)
            target_deg = self.target_reference_deg(run)
            remaining = abs(target_deg) - abs(reference_deg)
            self.prompt_var.set(
                f"第 {self.current_run + 1} 轮：参考 {reference_deg:+.1f}° / {target_deg:+.0f}°")
            if (remaining <= SLOWDOWN_LEAD_DEG and not self.active.slowdown_sent and
                    remaining > STOP_LEAD_DEG):
                approach_rpm = min(abs(run.speed_rpm), self.args.approach_speed_rpm)
                self.gimbal_worker.send(
                    f"ctrl speed {run.direction * approach_rpm:.6g}")
                self.active.slowdown_sent = True
                self.prompt_var.set(
                    f"第 {self.current_run + 1} 轮：减速到 {approach_rpm:.1f} rpm，"
                    f"剩余 {remaining:.1f}°")
            if remaining <= STOP_LEAD_DEG:
                self.stop_motion()
            elif now - self.active.started_at > MAX_RUN_S:
                self.runs[self.current_run].status = "失败: 超时"
                self.emergency_stop()
                if self.args.exit_when_done:
                    self.root.after(1000, self.close)
        elif self.state == "SETTLING" and self.active is not None:
            ok_imu = (self.latest_imu is not None and abs(float(self.latest_imu["g"])) <= IMU_STILL_DPS)
            ok_gimbal = (self.latest_gimbal is not None and
                         abs(self.latest_gimbal.motor_speed_rpm) <= GIMBAL_STILL_RPM)
            if ok_imu and ok_gimbal:
                if self.active.settle_since is None:
                    self.active.settle_since = now
                elif now - self.active.settle_since >= SETTLE_S:
                    self.finalize_run()
            else:
                self.active.settle_since = None
        self.root.after(50, self.tick)

    def refresh_ui(self) -> None:
        if self.latest_imu is not None:
            self.metric_vars["imu"].set(
                f"R{int(self.latest_imu['r'])} S{int(self.latest_imu['st'])} B{int(self.latest_imu['bo'])}")
            self.metric_vars["yaw"].set(f"{float(self.latest_imu['y']):+.2f}°")
            self.metric_vars["errors"].set(
                f"{int(self.latest_imu['l'])}/{int(self.latest_imu['to'])}/"
                f"{int(self.latest_imu['e'])}/{int(self.latest_imu['o'])}")
        if self.latest_gimbal is not None:
            self.metric_vars["gimbal"].set("EN" if self.latest_gimbal.enabled else "DIS")
            self.metric_vars["speed"].set(f"{self.latest_gimbal.motor_speed_rpm:+.2f} rpm")
        if self.active is not None:
            reference_deg = self.reference_delta_deg(self.active)
            self.metric_vars["reference"].set(f"{reference_deg:+.2f}°")
        else:
            self.metric_vars["reference"].set("-")
        valid = [run.recommended_sens for run in self.runs if run.recommended_sens is not None]
        fit = fit_scale_and_bias(self.runs)
        if fit is not None:
            self.summary_var.set(
                f"{len(valid)} / {len(self.runs)}    scale {fit['scale_z']:.7f}  "
                f"sens {fit['effective_sens_lsb_per_dps']:.4f}  "
                f"bias {fit['residual_bias_nominal_dps']:+.5f} dps  "
                f"RMSE {fit['rmse_deg']:.3f}°")
        elif valid:
            self.summary_var.set(
                f"{len(valid)} / {len(self.runs)}    中位数 {statistics.median(valid):.4f}")
        self.root.after(250, self.refresh_ui)

    def write_run_csv(self, active: ActiveCalibration, run: CalibrationRun) -> None:
        imu_path = self.session_dir / f"run_{run.index + 1:02d}_imu.csv"
        keys = ("host_time", "s", "t", "dt", "a", "y", "yf", "yi", "yn", "ho",
                "g", "gn", "b", "bn", "sc", "tc", "r", "st", "bo", "br",
                "sx", "sy", "sz", "l", "to", "e", "o")
        with imu_path.open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=keys)
            writer.writeheader()
            for sample in active.imu_start_samples + active.imu_samples:
                writer.writerow({key: sample.get(key) for key in keys})
        gimbal_path = self.session_dir / f"run_{run.index + 1:02d}_gimbal.csv"
        with gimbal_path.open("w", newline="", encoding="utf-8") as handle:
            fields = GimbalFeedback.__dataclass_fields__.keys()
            writer = csv.DictWriter(handle, fieldnames=fields)
            writer.writeheader()
            writer.writerows(active.gimbal_samples)

    def save_session(self) -> None:
        payload = {
            "started_at": self.session_dir.name,
            "imu_port": self.args.imu_port,
            "gimbal_port": self.args.gimbal_port,
            "speed_rpm": self.args.speed_rpm,
            "approach_speed_rpm": self.args.approach_speed_rpm,
            "control_mode": "speed",
            "turns": self.args.turns,
            "current_sens_lsb_per_dps": self.args.current_sens,
            "reference_sign": self.args.reference_sign,
            "directions": self.args.directions,
            "runs": [asdict(run) for run in self.runs],
            "joint_fit": fit_scale_and_bias(self.runs),
        }
        (self.session_dir / "session.json").write_text(
            json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")


def run_self_test() -> int:
    status = {
        "CAN ID": "000",
        "Status": "enabled",
        "CtrlMode": "SpeedCtrl",
        "Current": "0.02 A",
        "Speed": "9.96 rpm",
        "Angle": "5.72 rad",
        "Voltage": "12.14 V",
    }
    feedback = parse_qgimbal_status(status, 1.0)
    assert feedback is not None and feedback.enabled
    assert math.isclose(feedback.motor_speed_rpm, 9.96)
    assert math.isclose(feedback.motor_angle_rad, 5.72)
    assert math.isclose(unwrap_delta_rad(6.2, 0.1), 0.18318530717958623)
    sample_line = ("imucal,s=1,t=2,dt=2525,a=600,y=1,yn=1,g=0,gn=0,b=0,bn=0,"
                   "tc=25,r=1,st=1,bo=1,l=0,to=0,e=0,o=0")
    sample = parse_imucal_line(sample_line, 1.0)
    assert sample is not None

    start_samples = [dict(sample, y=0.0, yn=0.0, tc=25.0) for _ in range(20)]
    moving_samples = [dict(sample, y=180.0, yn=178.0, gn=60.0),
                      dict(sample, y=360.0, yn=356.0, gn=60.0)]
    end_samples = [dict(sample, y=360.0, yn=356.0, gn=0.0, tc=25.1)
                   for _ in range(20)]
    active = ActiveCalibration(
        run_index=0,
        started_at=0.0,
        reference_start_rad=0.0,
        reference_last_wrapped_rad=0.0,
        reference_unwrapped_rad=2.0 * math.pi,
        imu_start_samples=start_samples,
        imu_start_counters={key: 0 for key in ("l", "to", "e", "o")},
        imu_samples=moving_samples + end_samples,
    )
    result = CalibrationController(66.25).calculate(active, end_samples, 360.0, 6.0)
    assert math.isclose(result["recommended_sens_from_nominal"],
                        NOMINAL_SENS_LSB_PER_DPS * 356.0 / 360.0)
    reverse_start = [dict(sample, y=0.0, yn=0.0) for _ in range(20)]
    reverse_end = [dict(sample, y=-360.0, yn=-356.0, gn=0.0) for _ in range(20)]
    active.imu_start_samples = reverse_start
    active.imu_samples = [dict(sample, y=-180.0, yn=-178.0, gn=-60.0)] + reverse_end
    reverse = CalibrationController(66.25).calculate(active, reverse_end, -360.0, 6.0)
    assert math.isclose(reverse["recommended_sens_from_nominal"],
                        result["recommended_sens_from_nominal"])
    runs = [
        CalibrationRun(0, 1, 1.0, 10.0, result=dict(result, reference_deg=360.0,
                                                    measured_nominal_deg=356.0,
                                                    duration_s=6.0)),
        CalibrationRun(1, -1, 1.0, 10.0, result=dict(reverse, reference_deg=-360.0,
                                                     measured_nominal_deg=-356.0,
                                                     duration_s=6.0)),
    ]
    fit = fit_scale_and_bias(runs)
    assert fit is not None
    assert math.isclose(fit["scale_z"], 360.0 / 356.0, rel_tol=1e-6)
    active.speed_violation_count = 0
    active.speed_check_received_at = None
    assert gimbal_speed_fault(active, -11.42, 1.0, 5.0) is None
    assert gimbal_speed_fault(active, -11.42, 1.0, 5.0) is None
    assert active.speed_violation_count == 1
    assert gimbal_speed_fault(active, -5.0, 2.0, 5.0) is None
    assert active.speed_violation_count == 0
    assert gimbal_speed_fault(active, -11.0, 3.0, 5.0) is None
    assert gimbal_speed_fault(active, -11.0, 4.0, 5.0) is None
    assert gimbal_speed_fault(active, -11.0, 5.0, 5.0) is not None
    assert gimbal_speed_fault(active, -20.1, 6.0, 5.0) is not None
    print("self-test ok")
    return 0


def run_probe(args: argparse.Namespace) -> int:
    events: queue.Queue[tuple[str, Any]] = queue.Queue()
    imu_worker = ImuWorker(args.imu_port, args.baud, events)
    gimbal_worker = GimbalWorker(args.gimbal_port, args.baud, events)
    latest_imu: dict[str, Any] | None = None
    latest_gimbal: GimbalFeedback | None = None
    statuses: list[str] = []
    imu_worker.start()
    gimbal_worker.start()
    deadline = time.monotonic() + args.probe_duration
    try:
        while time.monotonic() < deadline:
            try:
                kind, payload = events.get(timeout=0.2)
            except queue.Empty:
                continue
            if kind in {"imu_status", "gimbal_status"}:
                statuses.append(str(payload))
            elif kind == "imu":
                latest_imu = payload
            elif kind == "gimbal":
                latest_gimbal = payload
    finally:
        imu_worker.stop()
        gimbal_worker.stop()
    for status in statuses:
        print(status)
    print("BMI088:", "OK" if latest_imu is not None else "NO imucal data")
    print("QGimbal:", latest_gimbal if latest_gimbal is not None else "NO status data")
    return 0 if latest_imu is not None and latest_gimbal is not None else 2


def run_fit_sessions(paths: list[Path]) -> int:
    runs: list[CalibrationRun] = []
    loaded_paths: list[str] = []

    for supplied_path in paths:
        path = supplied_path / "session.json" if supplied_path.is_dir() else supplied_path
        payload = json.loads(path.read_text(encoding="utf-8"))
        loaded_paths.append(str(path))
        for row in payload.get("runs", []):
            values = {name: row.get(name) for name in CalibrationRun.__dataclass_fields__}
            run = CalibrationRun(**values)
            if run.result is not None:
                runs.append(run)

    fit = fit_scale_and_bias(runs)
    result = {
        "sessions": loaded_paths,
        "completed_run_count": len(runs),
        "joint_fit": fit,
    }
    print(json.dumps(result, indent=2, ensure_ascii=False))
    return 0 if fit is not None else 2


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--imu-port", default=DEFAULT_IMU_PORT)
    parser.add_argument("--gimbal-port", default=DEFAULT_GIMBAL_PORT)
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD)
    parser.add_argument("--speed-rpm", type=float, default=DEFAULT_SPEED_RPM)
    parser.add_argument("--speeds",
                        help="comma-separated speed profile, e.g. 5,10,20; runs one +/- pair per speed")
    parser.add_argument("--approach-speed-rpm", type=float,
                        default=DEFAULT_APPROACH_SPEED_RPM)
    parser.add_argument("--turns", type=float, default=DEFAULT_TURNS)
    parser.add_argument("--runs", type=int, default=6)
    parser.add_argument("--directions", choices=("both", "positive", "negative"),
                        default="both", help="directions to run for each speed")
    parser.add_argument("--current-sens", type=float, default=DEFAULT_CURRENT_SENS)
    parser.add_argument("--reference-sign", type=int, choices=(-1, 1),
                        default=DEFAULT_REFERENCE_SIGN,
                        help="multiply QGimbal encoder delta by this sign")
    parser.add_argument("--output-dir", type=Path, default=Path("logs/qgimbal_bmi088_cal"))
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--probe", action="store_true",
                        help="check both serial streams without enabling or moving the gimbal")
    parser.add_argument("--probe-duration", type=float, default=5.0)
    parser.add_argument("--fit-session", action="append", type=Path,
                        help="offline-fit an existing session.json or directory; may be repeated")
    parser.add_argument("--auto-start", action="store_true",
                        help="after all preflight gates pass, enable and start without button clicks")
    parser.add_argument("--exit-when-done", action="store_true",
                        help="close the GUI after automatic completion or failure")
    args = parser.parse_args()
    if args.speeds:
        try:
            args.speeds = [float(value) for value in args.speeds.split(",") if value.strip()]
        except ValueError:
            parser.error("speeds must be a comma-separated numeric list")
        if not args.speeds:
            parser.error("speeds must not be empty")
    else:
        args.speeds = []
    if args.self_test:
        return run_self_test()
    if args.fit_session:
        return run_fit_sessions(args.fit_session)
    if args.probe_duration <= 0.0:
        parser.error("probe duration must be positive")
    if args.imu_port == args.gimbal_port:
        parser.error("BMI088 and QGimbal must use different serial ports")
    if (args.speed_rpm <= 0.0 or args.approach_speed_rpm <= 0.0 or
            args.turns <= 0.0 or args.runs <= 0):
        parser.error("speed, turns and runs must be positive")
    if args.approach_speed_rpm > args.speed_rpm:
        parser.error("approach speed must not exceed cruise speed")
    if args.speed_rpm > MAX_CALIBRATION_SPEED_RPM or any(
            speed <= 0.0 or speed > MAX_CALIBRATION_SPEED_RPM for speed in args.speeds):
        parser.error(f"speed must not exceed {MAX_CALIBRATION_SPEED_RPM:g} rpm")
    if args.turns > MAX_CALIBRATION_TURNS:
        parser.error(f"turns must not exceed {MAX_CALIBRATION_TURNS:g}")
    if args.probe:
        return run_probe(args)

    import tkinter as tk

    root = tk.Tk()
    app = App(root, args)
    root.mainloop()
    if args.auto_start and app.state != "COMPLETE":
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
