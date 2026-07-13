#!/usr/bin/env python3
"""Multi-run BMI088 yaw scale calibration GUI for the imucal stream."""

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
DEFAULT_CURRENT_SENS = 66.35
DEFAULT_PORT = "/dev/ttyUSB0"
DEFAULT_BAUD = 115200
DEFAULT_PERIOD_MS = 100
GUI_POLL_MS = 30
COMMAND_BYTE_DELAY_S = 0.02
COMMAND_RETRY_S = 1.5
DATA_TIMEOUT_S = 1.0
START_WINDOW_S = 0.8
END_SETTLE_S = 1.0
END_WINDOW_S = 0.8
STILL_GYRO_LIMIT_DPS = 0.5
MOTION_START_DPS = 3.0
MOTION_CONFIRM_S = 0.15
STOP_CONFIRM_S = 1.5
COUNTDOWN_S = 3.0
BETWEEN_RUNS_S = 3.0
MAX_MOTION_DURATION_S = 120.0
GYRO_NOMINAL_SATURATION_DPS = 475.0


def parse_scalar(value: str) -> int | float | str:
    value = value.strip()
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


def numeric_median(samples: list[dict[str, Any]], key: str) -> float:
    values = [float(sample[key]) for sample in samples if key in sample]
    if not values:
        raise ValueError(f"missing {key} samples")
    return statistics.median(values)


def calculate_result(target_deg: float,
                     start_samples: list[dict[str, Any]],
                     end_samples: list[dict[str, Any]],
                     current_sens: float) -> dict[str, float]:
    if math.isclose(target_deg, 0.0, abs_tol=1e-9):
        raise ValueError("target angle must be non-zero")

    start_y = numeric_median(start_samples, "y")
    start_yn = numeric_median(start_samples, "yn")
    end_y = numeric_median(end_samples, "y")
    end_yn = numeric_median(end_samples, "yn")
    scaled_delta = end_y - start_y
    nominal_delta = end_yn - start_yn

    return {
        "start_yaw_scaled_deg": start_y,
        "end_yaw_scaled_deg": end_y,
        "measured_scaled_deg": scaled_delta,
        "scaled_error_deg": scaled_delta - target_deg,
        "scaled_error_percent": ((scaled_delta - target_deg) / target_deg) * 100.0,
        "start_yaw_nominal_deg": start_yn,
        "end_yaw_nominal_deg": end_yn,
        "measured_nominal_deg": nominal_delta,
        "nominal_error_deg": nominal_delta - target_deg,
        "nominal_error_percent": ((nominal_delta - target_deg) / target_deg) * 100.0,
        "recommended_sens_from_nominal": NOMINAL_SENS_LSB_PER_DPS * nominal_delta / target_deg,
        "recommended_sens_from_scaled": current_sens * scaled_delta / target_deg,
    }


@dataclass
class RunPlan:
    index: int
    target_deg: float
    expected_s: float
    status: str = "待复位"
    boot_id: int | None = None
    started_at: str | None = None
    ended_at: str | None = None
    result: dict[str, Any] | None = None
    raw_file: str | None = None


@dataclass
class ActiveRun:
    plan_index: int
    boot_id: int
    start_samples: list[dict[str, Any]]
    start_sequence: int
    start_timestamp_us: int
    start_counters: dict[str, int]
    samples: list[dict[str, Any]] = field(default_factory=list)
    ending: bool = False
    settle_deadline: float | None = None


class SerialWorker:
    def __init__(self, port: str, baud: int, period_ms: int,
                 events: queue.Queue[tuple[str, Any]]) -> None:
        self.port = port
        self.baud = baud
        self.period_ms = period_ms
        self.events = events
        self.stop_event = threading.Event()
        self.thread: threading.Thread | None = None

    def start(self) -> None:
        self.thread = threading.Thread(target=self._run, name="bmi088-cal-serial", daemon=True)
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
            time.sleep(COMMAND_BYTE_DELAY_S)
        self.events.put(("tx", command))

    def _run(self) -> None:
        ser: serial.Serial | None = None
        buffer = b""
        last_command = 0.0
        last_sample = 0.0
        try:
            ser = serial.Serial(self.port, self.baud, timeout=0.05)
            ser.reset_input_buffer()
            self.events.put(("status", f"已连接 {self.port} @ {self.baud}"))
            while not self.stop_event.is_set():
                now = time.monotonic()
                if ((last_sample == 0.0 or now - last_sample > DATA_TIMEOUT_S) and
                        now - last_command >= COMMAND_RETRY_S):
                    self._send_command(ser, f"imucal,{self.period_ms}")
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
                    self.events.put(("line", (received_at, line)))
                    sample = parse_imucal_line(line, received_at)
                    if sample is not None:
                        last_sample = received_at
                        self.events.put(("sample", sample))
        except Exception as exc:
            self.events.put(("status", f"串口错误: {exc}"))
        finally:
            if ser is not None:
                try:
                    ser.close()
                except Exception:
                    pass
            self.events.put(("closed", None))


class CalibrationApp:
    def __init__(self, root: Any, args: argparse.Namespace) -> None:
        import tkinter as tk
        from tkinter import ttk

        self.root = root
        self.args = args
        self.events: queue.Queue[tuple[str, Any]] = queue.Queue()
        self.worker = SerialWorker(args.port, args.baud, args.period_ms, self.events)
        self.samples: deque[dict[str, Any]] = deque(maxlen=500)
        self.latest: dict[str, Any] | None = None
        self.last_sample_host = 0.0
        self.last_sequence: int | None = None
        self.last_timestamp_us: int | None = None
        self.boot_id = 0
        self.boot_ready_since: float | None = None
        self.consumed_boot_id = -1
        self.active: ActiveRun | None = None
        self.session_started = datetime.now()
        self.session_dir = args.output_dir / self.session_started.strftime("%Y%m%d_%H%M%S")
        self.session_dir.mkdir(parents=True, exist_ok=True)
        self.raw_stream = (self.session_dir / "serial_raw.log").open("w", encoding="utf-8")

        targets = [720.0, 720.0, 720.0, -720.0, -720.0, -720.0]
        self.plans = [RunPlan(i, target, 12.0) for i, target in enumerate(targets)]
        self.row_vars: list[dict[str, Any]] = []

        root.title("BMI088 Yaw 动态标定")
        root.geometry("1180x690")
        root.minsize(1020, 620)
        root.protocol("WM_DELETE_WINDOW", self.close)

        style = ttk.Style(root)
        style.configure("Title.TLabel", font=("TkDefaultFont", 15, "bold"))
        style.configure("Value.TLabel", font=("TkDefaultFont", 14, "bold"))
        style.configure("State.TLabel", font=("TkDefaultFont", 11, "bold"))

        main = ttk.Frame(root, padding=12)
        main.pack(fill="both", expand=True)
        main.columnconfigure(0, weight=1)
        main.rowconfigure(2, weight=1)

        top = ttk.Frame(main)
        top.grid(row=0, column=0, sticky="ew")
        top.columnconfigure(1, weight=1)
        ttk.Label(top, text="BMI088 Yaw 动态标定", style="Title.TLabel").grid(row=0, column=0, sticky="w")
        self.connection_var = tk.StringVar(value="正在连接")
        self.phase_var = tk.StringVar(value="等待串口数据")
        ttk.Label(top, textvariable=self.connection_var).grid(row=0, column=1, sticky="e")
        ttk.Label(top, textvariable=self.phase_var, style="State.TLabel").grid(row=1, column=0, columnspan=2, sticky="w", pady=(5, 0))

        metrics = ttk.Frame(main, padding=(0, 12, 0, 10))
        metrics.grid(row=1, column=0, sticky="ew")
        for col in range(7):
            metrics.columnconfigure(col, weight=1)
        self.metric_vars = {name: tk.StringVar(value="-") for name in
                            ("boot", "ready", "yaw", "delta", "gyro", "temp", "errors")}
        labels = [("启动代次", "boot"), ("IMU", "ready"), ("Yaw", "yaw"),
                  ("本轮变化", "delta"), ("Gyro Z", "gyro"), ("温度", "temp"),
                  ("采样错误", "errors")]
        for col, (label, key) in enumerate(labels):
            box = ttk.Frame(metrics, padding=(8, 4))
            box.grid(row=0, column=col, sticky="nsew")
            ttk.Label(box, text=label).pack(anchor="w")
            ttk.Label(box, textvariable=self.metric_vars[key], style="Value.TLabel").pack(anchor="w")

        table = ttk.Frame(main)
        table.grid(row=2, column=0, sticky="nsew")
        for col, weight in enumerate((0, 0, 0, 0, 1, 1, 1, 0, 0)):
            table.columnconfigure(col, weight=weight)
        headers = ("轮次", "目标角度", "预计秒", "状态", "scaled 实测 / 误差",
                   "nominal 实测 / 误差", "推荐灵敏度", "开始", "结束")
        for col, text in enumerate(headers):
            ttk.Label(table, text=text, font=("TkDefaultFont", 10, "bold"),
                      padding=(5, 7)).grid(row=0, column=col, sticky="ew")

        for plan in self.plans:
            target_var = tk.StringVar(value=f"{plan.target_deg:.0f}")
            duration_var = tk.StringVar(value=f"{plan.expected_s:.0f}")
            status_var = tk.StringVar(value=plan.status)
            scaled_var = tk.StringVar(value="-")
            nominal_var = tk.StringVar(value="-")
            sens_var = tk.StringVar(value="-")
            ttk.Label(table, text=str(plan.index + 1), padding=5).grid(row=plan.index + 1, column=0)
            ttk.Entry(table, textvariable=target_var, width=10).grid(row=plan.index + 1, column=1, padx=3, pady=4)
            ttk.Entry(table, textvariable=duration_var, width=8).grid(row=plan.index + 1, column=2, padx=3, pady=4)
            ttk.Label(table, textvariable=status_var, padding=5).grid(row=plan.index + 1, column=3, sticky="w")
            ttk.Label(table, textvariable=scaled_var, padding=5).grid(row=plan.index + 1, column=4, sticky="w")
            ttk.Label(table, textvariable=nominal_var, padding=5).grid(row=plan.index + 1, column=5, sticky="w")
            ttk.Label(table, textvariable=sens_var, padding=5).grid(row=plan.index + 1, column=6, sticky="w")
            start_button = ttk.Button(table, text="开始", width=8,
                                      command=lambda index=plan.index: self.start_run(index))
            end_button = ttk.Button(table, text="结束", width=8, state="disabled",
                                    command=lambda index=plan.index: self.end_run(index))
            start_button.grid(row=plan.index + 1, column=7, padx=3)
            end_button.grid(row=plan.index + 1, column=8, padx=3)
            self.row_vars.append({"target": target_var, "duration": duration_var,
                                  "status": status_var, "scaled": scaled_var,
                                  "nominal": nominal_var, "sens": sens_var,
                                  "start": start_button, "end": end_button})

        bottom = ttk.Frame(main, padding=(0, 12, 0, 0))
        bottom.grid(row=3, column=0, sticky="ew")
        bottom.columnconfigure(1, weight=1)
        self.summary_var = tk.StringVar(value="有效结果 0 / 6")
        ttk.Label(bottom, textvariable=self.summary_var, style="State.TLabel").grid(row=0, column=0, sticky="w")
        self.output_var = tk.StringVar(value=str(self.session_dir))
        ttk.Label(bottom, textvariable=self.output_var).grid(row=0, column=1, sticky="e")
        ttk.Button(bottom, text="使用当前启动", command=self.accept_current_boot).grid(row=1, column=0, sticky="w", pady=(8, 0))
        ttk.Button(bottom, text="导出汇总", command=self.save_session).grid(row=1, column=1, sticky="e", pady=(8, 0))

        self.worker.start()
        root.after(GUI_POLL_MS, self.poll_events)
        root.after(250, self.refresh_ui)

    def close(self) -> None:
        if self.active is not None:
            self.abort_active("程序关闭")
        self.save_session()
        self.worker.stop()
        self.raw_stream.close()
        self.root.destroy()

    def detect_reset(self, sample: dict[str, Any]) -> None:
        sequence = int(sample["s"])
        timestamp_us = int(sample["t"])
        reset = False
        if self.last_sequence is not None and sequence + 100 < self.last_sequence:
            reset = True
        if self.last_timestamp_us is not None and timestamp_us + 1_000_000 < self.last_timestamp_us:
            reset = True
        if reset:
            self.boot_id += 1
            self.boot_ready_since = None
            if self.active is not None:
                self.abort_active("运行中检测到复位")
            self.phase_var.set(f"检测到复位，等待启动代次 {self.boot_id} 稳定")
        self.last_sequence = sequence
        self.last_timestamp_us = timestamp_us

    def poll_events(self) -> None:
        while True:
            try:
                kind, payload = self.events.get_nowait()
            except queue.Empty:
                break
            if kind == "status":
                self.connection_var.set(str(payload))
            elif kind == "closed":
                self.connection_var.set("串口已断开")
            elif kind == "line":
                received_at, line = payload
                self.raw_stream.write(f"{received_at:.6f}\t{line}\n")
                self.raw_stream.flush()
            elif kind == "sample":
                sample = payload
                self.detect_reset(sample)
                self.latest = sample
                self.last_sample_host = float(sample["host_time"])
                self.samples.append(sample)
                if int(sample["r"]) == 1 and int(sample["st"]) == 1 and int(sample["bo"]) == 1:
                    if self.boot_ready_since is None:
                        self.boot_ready_since = self.last_sample_host
                else:
                    self.boot_ready_since = None
                if self.active is not None:
                    if self.active.boot_id == self.boot_id:
                        self.active.samples.append(dict(sample))
                        if (self.active.ending and self.active.settle_deadline is not None and
                                self.last_sample_host >= self.active.settle_deadline):
                            self.finalize_active()
        self.root.after(GUI_POLL_MS, self.poll_events)

    def recent_samples(self, seconds: float) -> list[dict[str, Any]]:
        if self.latest is None:
            return []
        cutoff = float(self.latest["host_time"]) - seconds
        return [sample for sample in self.samples if float(sample["host_time"]) >= cutoff]

    def boot_is_usable(self) -> tuple[bool, str]:
        if self.latest is None or time.monotonic() - self.last_sample_host > DATA_TIMEOUT_S:
            return False, "无实时数据"
        if self.boot_id <= self.consumed_boot_id:
            return False, "需要新的复位"
        if self.boot_ready_since is None or self.last_sample_host - self.boot_ready_since < START_WINDOW_S:
            return False, "等待 IMU 稳定"
        recent = self.recent_samples(START_WINDOW_S)
        if len(recent) < 4:
            return False, "稳定样本不足"
        if any(abs(float(sample["g"])) > STILL_GYRO_LIMIT_DPS for sample in recent):
            return False, "起点仍在转动"
        return True, "可开始"

    def accept_current_boot(self) -> None:
        if self.latest is None:
            self.phase_var.set("当前没有可用启动")
            return
        self.consumed_boot_id = self.boot_id - 1
        self.phase_var.set(f"已接受启动代次 {self.boot_id}")

    def start_run(self, index: int) -> None:
        if self.active is not None:
            self.phase_var.set("已有活动轮次")
            return
        usable, reason = self.boot_is_usable()
        if not usable:
            self.phase_var.set(reason)
            return
        try:
            target = float(self.row_vars[index]["target"].get())
            expected = float(self.row_vars[index]["duration"].get())
        except ValueError:
            self.phase_var.set("目标角度或预计时间无效")
            return
        if math.isclose(target, 0.0, abs_tol=1e-9) or expected <= 0.0:
            self.phase_var.set("目标角度和预计时间必须有效")
            return

        plan = self.plans[index]
        plan.target_deg = target
        plan.expected_s = expected
        plan.status = "进行中"
        plan.boot_id = self.boot_id
        plan.started_at = datetime.now().isoformat(timespec="seconds")
        start_samples = [dict(sample) for sample in self.recent_samples(START_WINDOW_S)]
        latest = start_samples[-1]
        self.active = ActiveRun(
            plan_index=index,
            boot_id=self.boot_id,
            start_samples=start_samples,
            start_sequence=int(latest["s"]),
            start_timestamp_us=int(latest["t"]),
            start_counters={key: int(latest[key]) for key in ("l", "to", "e", "o")},
        )
        self.plans[self.current_index].started_at = datetime.now().isoformat(timespec="seconds")
        self.consumed_boot_id = self.boot_id
        self.row_vars[index]["status"].set("进行中")
        self.row_vars[index]["start"].configure(state="disabled")
        self.row_vars[index]["end"].configure(state="normal")
        self.phase_var.set(f"轮次 {index + 1}：目标 {target:+.0f}°")

    def end_run(self, index: int) -> None:
        if self.active is None or self.active.plan_index != index:
            return
        if self.active.ending:
            return
        self.active.ending = True
        self.active.settle_deadline = time.monotonic() + END_SETTLE_S
        self.row_vars[index]["status"].set("终点稳定中")
        self.row_vars[index]["end"].configure(state="disabled")
        self.phase_var.set(f"轮次 {index + 1}：终点稳定")

    def finalize_active(self) -> None:
        if self.active is None:
            return
        active = self.active
        plan = self.plans[active.plan_index]
        end_candidates = [sample for sample in active.samples
                          if float(sample["host_time"]) >= self.last_sample_host - END_WINDOW_S]
        try:
            if len(end_candidates) < 4:
                raise ValueError("终点稳定样本不足")
            if any(abs(float(sample["g"])) > STILL_GYRO_LIMIT_DPS for sample in end_candidates):
                raise ValueError("结束时仍在转动")
            result = calculate_result(plan.target_deg, active.start_samples, end_candidates,
                                      self.args.current_sens)
            latest = end_candidates[-1]
            result.update({
                "target_deg": plan.target_deg,
                "boot_id": active.boot_id,
                "duration_s": (int(latest["t"]) - active.start_timestamp_us) / 1_000_000.0,
                "start_sequence": active.start_sequence,
                "end_sequence": int(latest["s"]),
                "temperature_start_c": numeric_median(active.start_samples, "tc"),
                "temperature_end_c": numeric_median(end_candidates, "tc"),
                "counter_delta": {key: int(latest[key]) - active.start_counters[key]
                                  for key in ("l", "to", "e", "o")},
                "direction_ok": ((result["measured_nominal_deg"] > 0.0) ==
                                 (plan.target_deg > 0.0)),
                "gyro_nominal_peak_dps": max(abs(float(sample["gn"]))
                                                for sample in active.samples),
                "yaw_rate_projected_peak_dps": max(abs(float(sample["g"]))
                                                    for sample in active.samples),
            })
            if any(delta != 0 for delta in result["counter_delta"].values()):
                raise ValueError("采样错误计数增长")
            raw_path = self.write_run_csv(active, plan)
            plan.raw_file = str(raw_path)
            plan.result = result
            plan.status = "完成" if result["direction_ok"] else "方向错误"
            plan.ended_at = datetime.now().isoformat(timespec="seconds")
            row = self.row_vars[active.plan_index]
            row["status"].set(plan.status)
            row["scaled"].set(f"{result['measured_scaled_deg']:+.2f}° / {result['scaled_error_deg']:+.2f}°")
            row["nominal"].set(f"{result['measured_nominal_deg']:+.2f}° / {result['nominal_error_deg']:+.2f}°")
            row["sens"].set(f"{result['recommended_sens_from_nominal']:.3f}")
            self.phase_var.set(f"轮次 {active.plan_index + 1} 已完成，请复位板子")
        except Exception as exc:
            plan.status = f"无效: {exc}"
            self.row_vars[active.plan_index]["status"].set(plan.status)
            self.phase_var.set(plan.status)
        finally:
            self.active = None
            self.save_session()

    def abort_active(self, reason: str) -> None:
        if self.active is None:
            return
        index = self.active.plan_index
        self.plans[index].status = f"中止: {reason}"
        self.row_vars[index]["status"].set(self.plans[index].status)
        self.row_vars[index]["end"].configure(state="disabled")
        self.active = None

    def write_run_csv(self, active: ActiveRun, plan: RunPlan) -> Path:
        path = self.session_dir / f"run_{plan.index + 1:02d}_{plan.target_deg:+.0f}deg.csv"
        keys = ("host_time", "s", "t", "dt", "a", "y", "yn", "g", "gn", "b", "bn",
                "tc", "r", "st", "bo", "l", "to", "e", "o")
        with path.open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=keys)
            writer.writeheader()
            for sample in active.start_samples + active.samples:
                writer.writerow({key: sample.get(key) for key in keys})
        return path

    def save_session(self) -> None:
        payload = {
            "started_at": self.session_started.isoformat(timespec="seconds"),
            "port": self.args.port,
            "baud": self.args.baud,
            "period_ms": self.args.period_ms,
            "nominal_sens_lsb_per_dps": NOMINAL_SENS_LSB_PER_DPS,
            "current_sens_lsb_per_dps": self.args.current_sens,
            "runs": [asdict(plan) for plan in self.plans],
        }
        (self.session_dir / "session.json").write_text(
            json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")

        valid = [plan for plan in self.plans if plan.result and plan.result.get("direction_ok")]
        with (self.session_dir / "summary.csv").open("w", newline="", encoding="utf-8") as handle:
            fields = ("run", "target_deg", "duration_s", "measured_scaled_deg",
                      "scaled_error_deg", "measured_nominal_deg", "nominal_error_deg",
                      "recommended_sens_from_nominal", "recommended_sens_from_scaled",
                      "temperature_start_c", "temperature_end_c", "direction_ok")
            writer = csv.DictWriter(handle, fieldnames=fields)
            writer.writeheader()
            for plan in self.plans:
                if not plan.result:
                    continue
                row = {key: plan.result.get(key) for key in fields}
                row["run"] = plan.index + 1
                writer.writerow(row)

        if valid:
            values = [float(plan.result["recommended_sens_from_nominal"]) for plan in valid]
            self.summary_var.set(
                f"有效结果 {len(valid)} / {len(self.plans)}    推荐中位数 {statistics.median(values):.3f} LSB/dps")
        else:
            self.summary_var.set(f"有效结果 0 / {len(self.plans)}")

    def refresh_ui(self) -> None:
        usable, reason = self.boot_is_usable()
        self.metric_vars["boot"].set(str(self.boot_id))
        if self.latest is None:
            self.metric_vars["ready"].set("无数据")
            self.metric_vars["yaw"].set("-")
            self.metric_vars["gyro"].set("-")
            self.metric_vars["temp"].set("-")
            self.metric_vars["errors"].set("-")
        else:
            self.metric_vars["ready"].set(
                f"R{int(self.latest['r'])} S{int(self.latest['st'])} B{int(self.latest['bo'])}")
            self.metric_vars["yaw"].set(f"{float(self.latest['y']):+.2f}°")
            self.metric_vars["gyro"].set(f"{float(self.latest['g']):+.3f} dps")
            self.metric_vars["temp"].set(f"{float(self.latest['tc']):.2f}°C")
            self.metric_vars["errors"].set(
                f"{int(self.latest['l'])}/{int(self.latest['to'])}/{int(self.latest['e'])}/{int(self.latest['o'])}")

        if self.active is not None and self.latest is not None:
            start_y = numeric_median(self.active.start_samples, "y")
            delta = float(self.latest["y"]) - start_y
            self.metric_vars["delta"].set(f"{delta:+.2f}°")
        else:
            self.metric_vars["delta"].set("-")

        for index, row in enumerate(self.row_vars):
            if self.active is not None:
                row["start"].configure(state="disabled")
                row["end"].configure(
                    state="normal" if self.active.plan_index == index and not self.active.ending else "disabled")
            elif self.plans[index].result is not None:
                row["start"].configure(state="disabled")
                row["end"].configure(state="disabled")
            else:
                row["start"].configure(state="normal" if usable else "disabled")
                row["end"].configure(state="disabled")

        if self.active is None and self.latest is not None:
            if usable:
                self.phase_var.set(f"启动代次 {self.boot_id} 可开始")
            elif "复位" in reason:
                self.phase_var.set("等待下一次复位")
        self.root.after(250, self.refresh_ui)


class AutoCalibrationApp:
    """One-reset, multi-run calibration controlled by gyro motion detection."""

    def __init__(self, root: Any, args: argparse.Namespace) -> None:
        import tkinter as tk
        from tkinter import ttk

        self.root = root
        self.args = args
        self.events: queue.Queue[tuple[str, Any]] = queue.Queue()
        self.worker = SerialWorker(args.port, args.baud, args.period_ms, self.events)
        self.samples: deque[dict[str, Any]] = deque(maxlen=800)
        self.latest: dict[str, Any] | None = None
        self.last_sample_host = 0.0
        self.last_sequence: int | None = None
        self.last_timestamp_us: int | None = None
        self.boot_id = 0
        self.boot_ready_since: float | None = None
        self.group_boot_id: int | None = None
        self.state = "WAIT_READY"
        self.current_index = 0
        self.active: ActiveRun | None = None
        self.state_deadline: float | None = None
        self.motion_since: float | None = None
        self.motion_started_at: float | None = None
        self.stop_since: float | None = None
        self.session_started = datetime.now()
        self.session_dir = args.output_dir / self.session_started.strftime("%Y%m%d_%H%M%S")
        self.session_dir.mkdir(parents=True, exist_ok=True)
        self.raw_stream = (self.session_dir / "serial_raw.log").open("w", encoding="utf-8")

        targets = [720.0, -720.0, 720.0, -720.0, 720.0, -720.0]
        self.plans = [RunPlan(index, target, 0.0, status="等待")
                      for index, target in enumerate(targets)]
        self.row_vars: list[dict[str, Any]] = []

        root.title("BMI088 Yaw 自动动态标定")
        root.geometry("1160x700")
        root.minsize(1000, 640)
        root.protocol("WM_DELETE_WINDOW", self.close)

        style = ttk.Style(root)
        style.configure("Title.TLabel", font=("TkDefaultFont", 15, "bold"))
        style.configure("Prompt.TLabel", font=("TkDefaultFont", 18, "bold"))
        style.configure("Value.TLabel", font=("TkDefaultFont", 14, "bold"))
        style.configure("State.TLabel", font=("TkDefaultFont", 11, "bold"))

        main = ttk.Frame(root, padding=12)
        main.pack(fill="both", expand=True)
        main.columnconfigure(0, weight=1)
        main.rowconfigure(3, weight=1)

        top = ttk.Frame(main)
        top.grid(row=0, column=0, sticky="ew")
        top.columnconfigure(1, weight=1)
        ttk.Label(top, text="BMI088 Yaw 自动动态标定", style="Title.TLabel").grid(row=0, column=0, sticky="w")
        self.connection_var = tk.StringVar(value="正在连接")
        ttk.Label(top, textvariable=self.connection_var).grid(row=0, column=1, sticky="e")

        self.prompt_var = tk.StringVar(value="等待 IMU 启动稳定")
        ttk.Label(main, textvariable=self.prompt_var, style="Prompt.TLabel",
                  padding=(8, 18), anchor="center").grid(row=1, column=0, sticky="ew")

        metrics = ttk.Frame(main, padding=(0, 4, 0, 12))
        metrics.grid(row=2, column=0, sticky="ew")
        for col in range(7):
            metrics.columnconfigure(col, weight=1)
        self.metric_vars = {name: tk.StringVar(value="-") for name in
                            ("boot", "ready", "yaw", "delta", "gyro", "temp", "errors")}
        labels = (("启动代次", "boot"), ("IMU", "ready"), ("Yaw", "yaw"),
                  ("本轮变化", "delta"), ("Gyro Z", "gyro"), ("温度", "temp"),
                  ("错误 L/T/E/O", "errors"))
        for col, (label, key) in enumerate(labels):
            box = ttk.Frame(metrics, padding=(6, 3))
            box.grid(row=0, column=col, sticky="nsew")
            ttk.Label(box, text=label).pack(anchor="w")
            ttk.Label(box, textvariable=self.metric_vars[key], style="Value.TLabel").pack(anchor="w")

        table = ttk.Frame(main)
        table.grid(row=3, column=0, sticky="nsew")
        for col, weight in enumerate((0, 0, 0, 1, 1, 1)):
            table.columnconfigure(col, weight=weight)
        headers = ("轮次", "目标", "状态", "scaled 实测 / 误差",
                   "nominal 实测 / 误差", "推荐灵敏度")
        for col, text in enumerate(headers):
            ttk.Label(table, text=text, font=("TkDefaultFont", 10, "bold"),
                      padding=(5, 7)).grid(row=0, column=col, sticky="ew")
        for plan in self.plans:
            target_var = tk.StringVar(value=f"{plan.target_deg:+.0f}°")
            status_var = tk.StringVar(value=plan.status)
            scaled_var = tk.StringVar(value="-")
            nominal_var = tk.StringVar(value="-")
            sens_var = tk.StringVar(value="-")
            row = plan.index + 1
            ttk.Label(table, text=str(plan.index + 1), padding=6).grid(row=row, column=0)
            ttk.Label(table, textvariable=target_var, padding=6).grid(row=row, column=1)
            ttk.Label(table, textvariable=status_var, padding=6).grid(row=row, column=2, sticky="w")
            ttk.Label(table, textvariable=scaled_var, padding=6).grid(row=row, column=3, sticky="w")
            ttk.Label(table, textvariable=nominal_var, padding=6).grid(row=row, column=4, sticky="w")
            ttk.Label(table, textvariable=sens_var, padding=6).grid(row=row, column=5, sticky="w")
            self.row_vars.append({"target": target_var, "status": status_var,
                                  "scaled": scaled_var, "nominal": nominal_var,
                                  "sens": sens_var})

        controls = ttk.Frame(main, padding=(0, 12, 0, 0))
        controls.grid(row=4, column=0, sticky="ew")
        controls.columnconfigure(3, weight=1)
        self.start_button = ttk.Button(controls, text="开始自动组", command=self.start_group)
        self.retry_button = ttk.Button(controls, text="重做当前轮", command=self.retry_current,
                                       state="disabled")
        self.stop_button = ttk.Button(controls, text="停止自动组", command=self.stop_group,
                                      state="disabled")
        self.start_button.grid(row=0, column=0, padx=(0, 8))
        self.retry_button.grid(row=0, column=1, padx=8)
        self.stop_button.grid(row=0, column=2, padx=8)
        self.summary_var = tk.StringVar(value="有效结果 0 / 6")
        ttk.Label(controls, textvariable=self.summary_var, style="State.TLabel").grid(row=0, column=3, sticky="e")
        self.output_var = tk.StringVar(value=str(self.session_dir))
        ttk.Label(controls, textvariable=self.output_var).grid(row=1, column=0, columnspan=4,
                                                               sticky="e", pady=(8, 0))

        self.worker.start()
        root.after(GUI_POLL_MS, self.poll_events)
        root.after(100, self.tick_state)
        root.after(250, self.refresh_ui)

    def close(self) -> None:
        self.save_session()
        self.worker.stop()
        self.raw_stream.close()
        self.root.destroy()

    def detect_reset(self, sample: dict[str, Any]) -> None:
        sequence = int(sample["s"])
        timestamp_us = int(sample["t"])
        reset = ((self.last_sequence is not None and sequence + 100 < self.last_sequence) or
                 (self.last_timestamp_us is not None and
                  timestamp_us + 1_000_000 < self.last_timestamp_us))
        if reset:
            self.boot_id += 1
            self.boot_ready_since = None
            if self.state not in {"WAIT_READY", "READY", "COMPLETE", "STOPPED"}:
                self.pause_with_error("自动组运行中检测到复位")
        self.last_sequence = sequence
        self.last_timestamp_us = timestamp_us

    def poll_events(self) -> None:
        while True:
            try:
                kind, payload = self.events.get_nowait()
            except queue.Empty:
                break
            if kind == "status":
                self.connection_var.set(str(payload))
            elif kind == "closed":
                self.connection_var.set("串口已断开")
            elif kind == "line":
                received_at, line = payload
                self.raw_stream.write(f"{received_at:.6f}\t{line}\n")
                self.raw_stream.flush()
            elif kind == "sample":
                sample = payload
                self.detect_reset(sample)
                self.latest = sample
                self.last_sample_host = float(sample["host_time"])
                self.samples.append(sample)
                ready = int(sample["r"]) == 1 and int(sample["st"]) == 1 and int(sample["bo"]) == 1
                if ready:
                    if self.boot_ready_since is None:
                        self.boot_ready_since = self.last_sample_host
                else:
                    self.boot_ready_since = None
                if self.active is not None and self.active.boot_id == self.boot_id:
                    self.active.samples.append(dict(sample))
                self.process_motion(sample)
        self.root.after(GUI_POLL_MS, self.poll_events)

    def recent_samples(self, seconds: float) -> list[dict[str, Any]]:
        if self.latest is None:
            return []
        cutoff = float(self.latest["host_time"]) - seconds
        return [sample for sample in self.samples if float(sample["host_time"]) >= cutoff]

    def boot_is_usable(self) -> tuple[bool, str]:
        if self.latest is None or time.monotonic() - self.last_sample_host > DATA_TIMEOUT_S:
            return False, "无实时数据"
        if self.boot_ready_since is None or self.last_sample_host - self.boot_ready_since < START_WINDOW_S:
            return False, "等待 IMU 稳定"
        recent = self.recent_samples(START_WINDOW_S)
        if len(recent) < 4:
            return False, "稳定样本不足"
        if any(abs(float(sample["g"])) > STILL_GYRO_LIMIT_DPS for sample in recent):
            return False, "板子仍在转动"
        return True, "可开始"

    def start_group(self) -> None:
        usable, reason = self.boot_is_usable()
        if not usable:
            self.prompt_var.set(reason)
            return
        self.group_boot_id = self.boot_id
        self.current_index = next((plan.index for plan in self.plans if plan.result is None), 0)
        self.start_button.configure(state="disabled")
        self.stop_button.configure(state="normal")
        self.retry_button.configure(state="disabled")
        self.prepare_countdown()

    def prepare_countdown(self) -> None:
        if self.current_index >= len(self.plans):
            self.state = "COMPLETE"
            self.prompt_var.set("自动标定组完成")
            self.stop_button.configure(state="disabled")
            self.root.bell()
            self.save_session()
            return
        usable, reason = self.boot_is_usable()
        if not usable:
            self.state = "PAUSED"
            self.prompt_var.set(f"当前轮暂停：{reason}")
            self.retry_button.configure(state="normal")
            return
        plan = self.plans[self.current_index]
        plan.status = "倒计时"
        self.row_vars[self.current_index]["status"].set(plan.status)
        self.state = "COUNTDOWN"
        self.state_deadline = time.monotonic() + COUNTDOWN_S
        self.motion_since = None
        self.motion_started_at = None
        self.stop_since = None
        self.root.bell()

    def arm_current_run(self) -> None:
        recent = [dict(sample) for sample in self.recent_samples(START_WINDOW_S)]
        if len(recent) < 4 or any(abs(float(sample["g"])) > STILL_GYRO_LIMIT_DPS for sample in recent):
            self.pause_with_error("倒计时结束时未保持静止")
            return
        latest = recent[-1]
        self.active = ActiveRun(
            plan_index=self.current_index,
            boot_id=self.boot_id,
            start_samples=recent,
            start_sequence=int(latest["s"]),
            start_timestamp_us=int(latest["t"]),
            start_counters={key: int(latest[key]) for key in ("l", "to", "e", "o")},
        )
        self.state = "WAIT_MOTION"
        self.plans[self.current_index].status = "请旋转"
        self.row_vars[self.current_index]["status"].set("请旋转")
        self.root.bell()

    def process_motion(self, sample: dict[str, Any]) -> None:
        now = float(sample["host_time"])
        gyro = float(sample["g"])
        if self.state == "WAIT_MOTION":
            if abs(gyro) >= MOTION_START_DPS:
                if self.motion_since is None:
                    self.motion_since = now
                elif now - self.motion_since >= MOTION_CONFIRM_S:
                    self.state = "ROTATING"
                    self.motion_started_at = self.motion_since
                    self.plans[self.current_index].status = "旋转中"
                    self.row_vars[self.current_index]["status"].set("旋转中")
                    self.root.bell()
            else:
                self.motion_since = None
        elif self.state == "ROTATING":
            if abs(gyro) <= STILL_GYRO_LIMIT_DPS:
                if self.stop_since is None:
                    self.stop_since = now
                elif now - self.stop_since >= STOP_CONFIRM_S:
                    self.finalize_auto_run(now)
            else:
                self.stop_since = None

    def finalize_auto_run(self, now: float) -> None:
        if self.active is None or self.motion_started_at is None:
            self.pause_with_error("内部状态不完整")
            return
        active = self.active
        plan = self.plans[self.current_index]
        end_samples = [sample for sample in active.samples
                       if float(sample["host_time"]) >= now - END_WINDOW_S]
        try:
            if len(end_samples) < 4:
                raise ValueError("终点稳定样本不足")
            result = calculate_result(plan.target_deg, active.start_samples, end_samples,
                                      self.args.current_sens)
            latest = end_samples[-1]
            motion_duration = (self.stop_since or now) - self.motion_started_at
            result.update({
                "target_deg": plan.target_deg,
                "boot_id": active.boot_id,
                "duration_s": motion_duration,
                "capture_duration_s": (int(latest["t"]) - active.start_timestamp_us) / 1_000_000.0,
                "start_sequence": active.start_sequence,
                "end_sequence": int(latest["s"]),
                "temperature_start_c": numeric_median(active.start_samples, "tc"),
                "temperature_end_c": numeric_median(end_samples, "tc"),
                "counter_delta": {key: int(latest[key]) - active.start_counters[key]
                                  for key in ("l", "to", "e", "o")},
                "direction_ok": ((result["measured_nominal_deg"] > 0.0) ==
                                 (plan.target_deg > 0.0)),
            })
            if any(delta != 0 for delta in result["counter_delta"].values()):
                raise ValueError("采样错误计数增长")
            if not result["direction_ok"]:
                raise ValueError("旋转方向错误")
            if result["gyro_nominal_peak_dps"] >= GYRO_NOMINAL_SATURATION_DPS:
                raise ValueError(
                    f"陀螺接近饱和 {result['gyro_nominal_peak_dps']:.1f} dps")
            plan.raw_file = str(self.write_run_csv(active, plan))
            plan.result = result
            plan.status = "完成"
            plan.ended_at = datetime.now().isoformat(timespec="seconds")
            row = self.row_vars[self.current_index]
            row["status"].set("完成")
            row["scaled"].set(f"{result['measured_scaled_deg']:+.2f}° / {result['scaled_error_deg']:+.2f}°")
            row["nominal"].set(f"{result['measured_nominal_deg']:+.2f}° / {result['nominal_error_deg']:+.2f}°")
            row["sens"].set(f"{result['recommended_sens_from_nominal']:.3f}")
            self.active = None
            self.current_index += 1
            self.state = "BETWEEN"
            self.state_deadline = time.monotonic() + BETWEEN_RUNS_S
            self.save_session()
            self.root.bell()
        except Exception as exc:
            self.pause_with_error(str(exc))

    def pause_with_error(self, reason: str) -> None:
        if self.current_index < len(self.plans):
            self.plans[self.current_index].status = f"重做: {reason}"
            self.row_vars[self.current_index]["status"].set(self.plans[self.current_index].status)
        self.state = "PAUSED"
        self.active = None
        self.retry_button.configure(state="normal")
        self.prompt_var.set(f"已暂停：{reason}")
        self.root.bell()

    def retry_current(self) -> None:
        if self.state != "PAUSED":
            return
        self.retry_button.configure(state="disabled")
        self.prepare_countdown()

    def stop_group(self) -> None:
        self.state = "STOPPED"
        self.active = None
        self.start_button.configure(state="normal")
        self.retry_button.configure(state="disabled")
        self.stop_button.configure(state="disabled")
        self.prompt_var.set("自动组已停止")
        self.save_session()

    def tick_state(self) -> None:
        now = time.monotonic()
        if self.state == "COUNTDOWN" and self.state_deadline is not None:
            remaining = self.state_deadline - now
            if remaining <= 0.0:
                self.arm_current_run()
            else:
                target = self.plans[self.current_index].target_deg
                self.prompt_var.set(f"第 {self.current_index + 1} 轮 {target:+.0f}°，{math.ceil(remaining)} 秒后开始")
        elif self.state == "WAIT_MOTION":
            target = self.plans[self.current_index].target_deg
            self.prompt_var.set(f"现在旋转 {target:+.0f}°，完成后停住")
        elif self.state == "ROTATING":
            target = self.plans[self.current_index].target_deg
            elapsed = 0.0 if self.motion_started_at is None else now - self.motion_started_at
            if elapsed > MAX_MOTION_DURATION_S:
                self.pause_with_error(f"旋转超过 {MAX_MOTION_DURATION_S:.0f}s")
            else:
                self.prompt_var.set(
                    f"旋转中：目标 {target:+.0f}°，到位后停住；实际 {elapsed:.1f}s")
        elif self.state == "BETWEEN" and self.state_deadline is not None:
            remaining = self.state_deadline - now
            if remaining <= 0.0:
                self.prepare_countdown()
            else:
                self.prompt_var.set(f"本轮完成，保持静止；{math.ceil(remaining)} 秒后准备下一轮")
        self.root.after(100, self.tick_state)

    def write_run_csv(self, active: ActiveRun, plan: RunPlan) -> Path:
        path = self.session_dir / f"run_{plan.index + 1:02d}_{plan.target_deg:+.0f}deg.csv"
        keys = ("host_time", "s", "t", "dt", "a", "y", "yn", "g", "gn", "b", "bn",
                "tc", "r", "st", "bo", "l", "to", "e", "o")
        with path.open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=keys)
            writer.writeheader()
            for sample in active.start_samples + active.samples:
                writer.writerow({key: sample.get(key) for key in keys})
        return path

    def save_session(self) -> None:
        payload = {
            "mode": "automatic_one_reset_group",
            "started_at": self.session_started.isoformat(timespec="seconds"),
            "port": self.args.port,
            "baud": self.args.baud,
            "period_ms": self.args.period_ms,
            "nominal_sens_lsb_per_dps": NOMINAL_SENS_LSB_PER_DPS,
            "current_sens_lsb_per_dps": self.args.current_sens,
            "group_boot_id": self.group_boot_id,
            "runs": [asdict(plan) for plan in self.plans],
        }
        (self.session_dir / "session.json").write_text(
            json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
        valid = [plan for plan in self.plans if plan.result and plan.result.get("direction_ok")]
        fields = ("run", "target_deg", "duration_s", "measured_scaled_deg",
                  "scaled_error_deg", "measured_nominal_deg", "nominal_error_deg",
                  "recommended_sens_from_nominal", "recommended_sens_from_scaled",
                  "temperature_start_c", "temperature_end_c", "gyro_nominal_peak_dps",
                  "yaw_rate_projected_peak_dps", "direction_ok")
        with (self.session_dir / "summary.csv").open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=fields)
            writer.writeheader()
            for plan in self.plans:
                if plan.result is None:
                    continue
                row = {key: plan.result.get(key) for key in fields}
                row["run"] = plan.index + 1
                writer.writerow(row)
        if valid:
            values = [float(plan.result["recommended_sens_from_nominal"]) for plan in valid]
            self.summary_var.set(
                f"有效结果 {len(valid)} / {len(self.plans)}    中位数 {statistics.median(values):.3f} LSB/dps")
        else:
            self.summary_var.set(f"有效结果 0 / {len(self.plans)}")

    def refresh_ui(self) -> None:
        self.metric_vars["boot"].set(str(self.boot_id))
        if self.latest is None:
            self.metric_vars["ready"].set("无数据")
        else:
            self.metric_vars["ready"].set(
                f"R{int(self.latest['r'])} S{int(self.latest['st'])} B{int(self.latest['bo'])}")
            self.metric_vars["yaw"].set(f"{float(self.latest['y']):+.2f}°")
            self.metric_vars["gyro"].set(f"{float(self.latest['g']):+.3f} dps")
            self.metric_vars["temp"].set(f"{float(self.latest['tc']):.2f}°C")
            self.metric_vars["errors"].set(
                f"{int(self.latest['l'])}/{int(self.latest['to'])}/{int(self.latest['e'])}/{int(self.latest['o'])}")
        if self.active is not None and self.latest is not None:
            start_y = numeric_median(self.active.start_samples, "y")
            self.metric_vars["delta"].set(f"{float(self.latest['y']) - start_y:+.2f}°")
        else:
            self.metric_vars["delta"].set("-")
        if self.state in {"WAIT_READY", "READY", "STOPPED"}:
            usable, reason = self.boot_is_usable()
            self.start_button.configure(state="normal" if usable else "disabled")
            if self.state == "WAIT_READY":
                self.prompt_var.set("单次复位后等待稳定；稳定后点击开始自动组" if usable else reason)
        self.root.after(250, self.refresh_ui)


def run_self_test() -> int:
    line = ("imucal,s=100,t=123456,dt=2524,a=650,y=720.0,yn=716.0,g=0.01,gn=0.01,"
            "b=-0.05,bn=-0.05,tc=25.0,r=1,st=1,bo=1,l=0,to=0,e=0,o=0")
    sample = parse_imucal_line(line, 1.0)
    if sample is None:
        raise RuntimeError("parse self-test failed")
    start = [dict(sample, y=0.0, yn=0.0) for _ in range(5)]
    end = [dict(sample, y=710.0, yn=708.0) for _ in range(5)]
    result = calculate_result(720.0, start, end, DEFAULT_CURRENT_SENS)
    expected = NOMINAL_SENS_LSB_PER_DPS * 708.0 / 720.0
    if not math.isclose(result["recommended_sens_from_nominal"], expected, rel_tol=1e-9):
        raise RuntimeError("calculation self-test failed")
    print("self-test ok")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default=DEFAULT_PORT)
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD)
    parser.add_argument("--period-ms", type=int, default=DEFAULT_PERIOD_MS)
    parser.add_argument("--current-sens", type=float, default=DEFAULT_CURRENT_SENS)
    parser.add_argument("--output-dir", type=Path, default=Path("logs/bmi088_dynamic_cal"))
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    if args.self_test:
        return run_self_test()

    import tkinter as tk

    root = tk.Tk()
    AutoCalibrationApp(root, args)
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
