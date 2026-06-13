#!/usr/bin/env python3
"""Temporary BMI088 serial dashboard.

Reads the current firmware's ``bmi088,...`` diagnostic lines and shows status,
raw values, scaled values, bias, axis mapping, a raw log, and simple live plots.
"""

from __future__ import annotations

import argparse
import math
import queue
import re
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Any


DEFAULT_PORT = "/dev/ttyACM0"
DEFAULT_BAUD = 115200
HISTORY_POINTS = 300
LOG_LINES = 180
SERIAL_TIMEOUT_S = 0.02
GUI_POLL_INTERVAL_MS = 25
PLOT_INTERVAL_MS = 50

COLORS = {
    "x": "#0b66c3",
    "y": "#b23a48",
    "z": "#2a8f46",
    "yaw": "#6f42c1",
    "grid": "#d6dbe3",
    "axis": "#6b7280",
    "text": "#1f2937",
}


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
    if not value:
        return ""
    if re.fullmatch(r"[-+]?0x[0-9a-fA-F]+", value):
        return int(value, 16)
    if re.fullmatch(r"[-+]?\d+", value):
        return int(value, 10)
    if re.fullmatch(r"[-+]?(?:\d+\.\d*|\d*\.\d+)(?:[eE][-+]?\d+)?", value):
        return float(value)
    if re.fullmatch(r"[-+]?\d+(?:[eE][-+]?\d+)", value):
        return float(value)
    return value


def parse_value(text: str) -> Any:
    value = text.strip()
    if value.startswith("(") and value.endswith(")"):
        inner = value[1:-1]
        return tuple(parse_scalar(part) for part in split_csv_keep_parens(inner))
    return parse_scalar(value)


def parse_bmi088_line(line: str) -> dict[str, Any] | None:
    line = line.strip()
    if not line.startswith("bmi088,"):
        return None

    parts = split_csv_keep_parens(line)
    if len(parts) < 2:
        return None

    kind = parts[1]
    index = 2
    sequence: int | str | None = None
    if index < len(parts) and "=" not in parts[index]:
        sequence = parse_scalar(parts[index])
        index += 1

    fields: dict[str, Any] = {}
    for part in parts[index:]:
        if "=" not in part:
            continue
        key, raw_value = part.split("=", 1)
        fields[key.strip()] = parse_value(raw_value)

    return {
        "kind": kind,
        "sequence": sequence,
        "fields": fields,
        "line": line,
        "received_at": time.time(),
    }


def value_as_tuple(value: Any, length: int = 3) -> tuple[float, ...] | None:
    if not isinstance(value, tuple) or len(value) < length:
        return None
    result: list[float] = []
    for item in value[:length]:
        if isinstance(item, (int, float)):
            result.append(float(item))
        else:
            return None
    return tuple(result)


def value_as_float(value: Any) -> float | None:
    if isinstance(value, (int, float)):
        return float(value)
    return None


def format_value(key: str, value: Any) -> str:
    if value is None:
        return "-"
    if isinstance(value, tuple):
        return "(" + ", ".join(format_value("", item) for item in value) + ")"
    if isinstance(value, float):
        if math.isfinite(value):
            return f"{value:.3f}"
        return str(value)
    if isinstance(value, int):
        if key.startswith("id_") or key.startswith("exp_"):
            return f"0x{value:02X}"
        return str(value)
    return str(value)


@dataclass
class SamplePoint:
    timestamp: float
    accel: tuple[float, float, float] | None = None
    gyro: tuple[float, float, float] | None = None
    yaw: float | None = None


@dataclass
class Bmi088State:
    history_points: int = HISTORY_POINTS
    fields: dict[str, Any] = field(default_factory=dict)
    kind_counts: dict[str, int] = field(default_factory=dict)
    last_kind_time: dict[str, float] = field(default_factory=dict)
    samples: deque[SamplePoint] = field(init=False)
    logs: deque[str] = field(init=False)
    last_bmi088_time: float | None = None
    last_any_line_time: float | None = None
    log_version: int = 0

    def __post_init__(self) -> None:
        self.samples = deque(maxlen=self.history_points)
        self.logs = deque(maxlen=LOG_LINES)

    def append_log(self, line: str) -> None:
        self.last_any_line_time = time.time()
        self.logs.append(line)
        self.log_version += 1

    def update_from_event(self, event: dict[str, Any]) -> None:
        kind = str(event.get("kind", "unknown"))
        event_fields = dict(event.get("fields", {}))
        received_at = float(event.get("received_at", time.time()))

        self.kind_counts[kind] = self.kind_counts.get(kind, 0) + 1
        self.last_kind_time[kind] = received_at
        self.last_bmi088_time = received_at

        if event.get("sequence") is not None:
            event_fields[f"{kind}_seq"] = event["sequence"]
        self.fields.update(event_fields)

        acc = value_as_tuple(event_fields.get("acc_mps2"))
        gyro = value_as_tuple(event_fields.get("gyro_dps"))
        gyro_z = value_as_float(event_fields.get("gyro_z_dps"))
        if gyro is None and gyro_z is not None:
            gyro = (0.0, 0.0, gyro_z)
        yaw = value_as_float(event_fields.get("yaw_deg"))
        if yaw is None:
            yaw = value_as_float(self.fields.get("yaw_deg"))

        if kind in {"sample", "diag", "dyn"} and (acc is not None or gyro is not None or yaw is not None):
            self.samples.append(SamplePoint(received_at, acc, gyro, yaw))

    def age_text(self, now: float) -> str:
        if self.last_bmi088_time is None:
            return "no bmi088 data"
            return f"{now - self.last_bmi088_time:.1f}s ago"

    def latest_yaw(self) -> float | None:
        return value_as_float(self.fields.get("yaw_deg"))

    def series(self, name: str) -> list[tuple[float, float]]:
        data: list[tuple[float, float]] = []
        for sample in self.samples:
            source: tuple[float, ...] | None
            if name.startswith("acc"):
                source = sample.accel
                index = {"acc_x": 0, "acc_y": 1, "acc_z": 2}[name]
                if source is not None:
                    data.append((sample.timestamp, source[index]))
            elif name.startswith("gyro"):
                source = sample.gyro
                index = {"gyro_x": 0, "gyro_y": 1, "gyro_z": 2}[name]
                if source is not None:
                    data.append((sample.timestamp, source[index]))
            elif name == "yaw" and sample.yaw is not None:
                data.append((sample.timestamp, sample.yaw))
        return data


class SerialWorker:
    def __init__(self, port: str, baud: int, out_queue: queue.Queue[tuple[str, Any]]) -> None:
        self.port = port
        self.baud = baud
        self.out_queue = out_queue
        self.write_queue: queue.Queue[str] = queue.Queue()
        self.stop_event = threading.Event()
        self.thread: threading.Thread | None = None

    def start(self) -> None:
        if self.thread is not None and self.thread.is_alive():
            return
        self.stop_event.clear()
        self.thread = threading.Thread(target=self._run, name="bmi088-serial", daemon=True)
        self.thread.start()

    def stop(self) -> None:
        self.stop_event.set()
        if self.thread is not None:
            self.thread.join(timeout=1.0)
        self.thread = None

    def send(self, command: str) -> None:
        self.write_queue.put(command)

    def _run(self) -> None:
        try:
            import serial
        except ImportError as exc:
            self.out_queue.put(("status", f"pyserial missing: {exc}"))
            return

        ser = None
        try:
            ser = serial.Serial(self.port, self.baud, timeout=SERIAL_TIMEOUT_S)
            self.out_queue.put(("status", f"connected {self.port} @ {self.baud}"))
            buffer = b""
            while not self.stop_event.is_set():
                while True:
                    try:
                        command = self.write_queue.get_nowait()
                    except queue.Empty:
                        break
                    payload = command.strip().encode("ascii", errors="ignore") + b"\r\n"
                    ser.write(payload)
                    self.out_queue.put(("tx", command.strip()))

                chunk = ser.read(256)
                if not chunk:
                    continue
                buffer += chunk
                while b"\n" in buffer:
                    line_bytes, buffer = buffer.split(b"\n", 1)
                    line = line_bytes.decode("ascii", errors="replace").strip()
                    if line:
                        self.out_queue.put(("line", line))
        except Exception as exc:
            self.out_queue.put(("status", f"serial error: {exc}"))
        finally:
            if ser is not None:
                try:
                    ser.close()
                except Exception:
                    pass
            self.out_queue.put(("closed", "disconnected"))


class YawDial:
    def __init__(self, parent: Any) -> None:
        import tkinter as tk

        self.canvas = tk.Canvas(parent, width=190, height=190, background="#f8fafc",
                                highlightthickness=1, highlightbackground="#cbd5e1")
        self._yaw: float | None = None
        self.canvas.bind("<Configure>", lambda _event: self.draw())

    def grid(self, **kwargs: Any) -> None:
        self.canvas.grid(**kwargs)

    def set_yaw(self, yaw_deg: float | None) -> None:
        self._yaw = yaw_deg
        self.draw()

    def draw(self) -> None:
        canvas = self.canvas
        canvas.delete("all")
        width = max(canvas.winfo_width(), 180)
        height = max(canvas.winfo_height(), 180)
        cx = width * 0.5
        cy = height * 0.50
        radius = min(width, height) * 0.38
        outer = radius
        inner = radius * 0.82

        canvas.create_text(10, 12, text="Yaw", anchor="w", fill=COLORS["text"],
                           font=("TkDefaultFont", 10, "bold"))
        canvas.create_oval(cx - outer, cy - outer, cx + outer, cy + outer,
                           outline="#334155", width=2, fill="#ffffff")

        for deg in range(0, 360, 15):
            angle = math.radians(deg)
            tick_outer = outer * 0.96
            tick_inner = outer * (0.82 if deg % 45 == 0 else 0.90)
            x1 = cx + math.sin(angle) * tick_inner
            y1 = cy - math.cos(angle) * tick_inner
            x2 = cx + math.sin(angle) * tick_outer
            y2 = cy - math.cos(angle) * tick_outer
            canvas.create_line(x1, y1, x2, y2, fill="#64748b",
                               width=2 if deg % 45 == 0 else 1)

        labels = [(0, "0"), (90, "90"), (180, "180"), (270, "270")]
        for deg, label in labels:
            angle = math.radians(deg)
            x = cx + math.sin(angle) * outer * 0.64
            y = cy - math.cos(angle) * outer * 0.64
            canvas.create_text(x, y, text=label, fill="#475569",
                               font=("TkDefaultFont", 9, "bold"))

        if self._yaw is None or not math.isfinite(self._yaw):
            canvas.create_text(cx, cy, text="--", fill=COLORS["axis"],
                               font=("TkDefaultFont", 18, "bold"))
            canvas.create_text(cx, cy + outer + 16, text="waiting", fill=COLORS["axis"],
                               font=("TkDefaultFont", 10))
            return

        yaw = ((self._yaw % 360.0) + 360.0) % 360.0
        angle = math.radians(yaw)
        tip_x = cx + math.sin(angle) * inner
        tip_y = cy - math.cos(angle) * inner
        tail_x = cx - math.sin(angle) * outer * 0.18
        tail_y = cy + math.cos(angle) * outer * 0.18
        left_x = cx + math.sin(angle - math.radians(135)) * outer * 0.16
        left_y = cy - math.cos(angle - math.radians(135)) * outer * 0.16
        right_x = cx + math.sin(angle + math.radians(135)) * outer * 0.16
        right_y = cy - math.cos(angle + math.radians(135)) * outer * 0.16

        canvas.create_line(tail_x, tail_y, tip_x, tip_y, fill=COLORS["yaw"],
                           width=4, arrow="last", arrowshape=(16, 18, 8))
        canvas.create_polygon(tip_x, tip_y, left_x, left_y, right_x, right_y,
                              fill=COLORS["yaw"], outline=COLORS["yaw"])
        canvas.create_oval(cx - 5, cy - 5, cx + 5, cy + 5, fill="#111827", outline="")
        canvas.create_text(cx, cy + outer + 16, text=f"{self._yaw:.2f} deg",
                           fill=COLORS["text"], font=("TkDefaultFont", 12, "bold"))


class PlotCanvas:
    def __init__(self, parent: Any, title: str, unit: str, min_span: float,
                 height: int = 135) -> None:
        import tkinter as tk

        self.title = title
        self.unit = unit
        self.min_span = min_span
        self.canvas = tk.Canvas(parent, height=height, background="#f8fafc", highlightthickness=1,
                                highlightbackground="#cbd5e1")
        self.canvas.bind("<Configure>", lambda _event: self.draw([]))
        self._last_series: list[tuple[str, str, list[tuple[float, float]]]] = []

    def grid(self, **kwargs: Any) -> None:
        self.canvas.grid(**kwargs)

    def draw(self, series: list[tuple[str, str, list[tuple[float, float]]]] | None = None) -> None:
        if series is not None:
            self._last_series = series
        series = self._last_series

        canvas = self.canvas
        canvas.delete("all")
        width = max(canvas.winfo_width(), 240)
        height = max(canvas.winfo_height(), 120)
        left = 48
        right = 12
        top = 24
        bottom = 26
        plot_w = max(width - left - right, 1)
        plot_h = max(height - top - bottom, 1)

        all_points = [point for _name, _color, points in series for point in points]
        now = time.time()
        if all_points:
            min_t = min(point[0] for point in all_points)
            max_t = max(point[0] for point in all_points)
            if max_t - min_t < 1.0:
                min_t = max_t - 1.0
            values = [point[1] for point in all_points if math.isfinite(point[1])]
            if values:
                min_y = min(values)
                max_y = max(values)
            else:
                min_y = -1.0
                max_y = 1.0
        else:
            min_t = now - 1.0
            max_t = now
            min_y = -1.0
            max_y = 1.0

        if max_y - min_y < self.min_span:
            center = (max_y + min_y) * 0.5
            min_y = center - self.min_span * 0.5
            max_y = center + self.min_span * 0.5
        pad = (max_y - min_y) * 0.08
        min_y -= pad
        max_y += pad

        def x_map(t_value: float) -> float:
            return left + (t_value - min_t) / (max_t - min_t) * plot_w

        def y_map(y_value: float) -> float:
            return top + (max_y - y_value) / (max_y - min_y) * plot_h

        canvas.create_text(left, 12, text=f"{self.title} ({self.unit})", anchor="w",
                           fill=COLORS["text"], font=("TkDefaultFont", 10, "bold"))
        canvas.create_text(width - right, 12, text=f"{min_y:.1f}..{max_y:.1f}", anchor="e",
                           fill=COLORS["axis"], font=("TkDefaultFont", 9))

        for i in range(5):
            y = top + i * plot_h / 4
            canvas.create_line(left, y, width - right, y, fill=COLORS["grid"])
        if min_y <= 0.0 <= max_y:
            y0 = y_map(0.0)
            canvas.create_line(left, y0, width - right, y0, fill=COLORS["axis"])

        canvas.create_rectangle(left, top, width - right, height - bottom, outline="#94a3b8")

        legend_x = left
        for name, color, points in series:
            canvas.create_line(legend_x, height - 12, legend_x + 18, height - 12, fill=color, width=2)
            canvas.create_text(legend_x + 22, height - 12, text=name, anchor="w",
                               fill=COLORS["text"], font=("TkDefaultFont", 9))
            legend_x += 74
            if len(points) < 2:
                continue
            coords: list[float] = []
            for t_value, y_value in points:
                if math.isfinite(y_value):
                    coords.extend([x_map(t_value), y_map(y_value)])
            if len(coords) >= 4:
                canvas.create_line(*coords, fill=color, width=2, smooth=False)


class DashboardApp:
    STATUS_KEYS = [
        ("backend", "backend"),
        ("ready", "ready"),
        ("stable", "stable"),
        ("bias_ok", "bias_ok"),
        ("bias_n", "bias_n"),
        ("yaw_deg", "yaw_deg"),
        ("uptime_ms", "uptime_ms"),
        ("dt_ms", "dt_ms"),
        ("error", "error"),
        ("stage", "stage"),
        ("result", "result"),
    ]
    SAMPLE_KEYS = [
        ("id_accel", "id_accel"),
        ("id_gyro", "id_gyro"),
        ("exp_accel", "exp_accel"),
        ("exp_gyro", "exp_gyro"),
        ("raw_acc", "raw_acc"),
        ("raw_gyro", "raw_gyro"),
        ("acc_mps2", "acc_mps2"),
        ("gyro_dps", "gyro_dps"),
        ("peak_mps2", "peak_mps2"),
        ("peak_dps", "peak_dps"),
    ]
    BIAS_KEYS = [
        ("gyro_bias_dps", "gyro_bias_dps"),
        ("bias_track_ms", "bias_track_ms"),
        ("bias_z_track_ms", "bias_z_track_ms"),
        ("bias_z_dps", "bias_z_dps"),
        ("axis_acc", "axis_acc"),
        ("axis_gyro", "axis_gyro"),
        ("sign_acc", "sign_acc"),
        ("sign_gyro", "sign_gyro"),
        ("zsign", "zsign"),
        ("note", "note"),
    ]

    def __init__(self, root: Any, port: str, baud: int, initial_command: str | None) -> None:
        import tkinter as tk
        from tkinter import ttk

        self.root = root
        self.root.title("BMI088 temporary dashboard")
        self.root.geometry("1180x780")
        self.state = Bmi088State()
        self.event_queue: queue.Queue[tuple[str, Any]] = queue.Queue()
        self.worker: SerialWorker | None = None
        self.initial_command = initial_command
        self._log_render_version = -1

        self.status_var = tk.StringVar(value="disconnected")
        self.age_var = tk.StringVar(value="no bmi088 data")
        self.port_var = tk.StringVar(value=port)
        self.baud_var = tk.StringVar(value=str(baud))
        self.command_var = tk.StringVar(value="bmi088,once")
        self.metric_vars: dict[str, Any] = {}

        style = ttk.Style()
        try:
            style.theme_use("clam")
        except tk.TclError:
            pass
        style.configure("Header.TLabel", font=("TkDefaultFont", 10, "bold"))
        style.configure("Status.TLabel", foreground="#0f172a")

        self._build_layout(ttk)
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.root.after(GUI_POLL_INTERVAL_MS, self._poll_events)
        self.root.after(PLOT_INTERVAL_MS, self._redraw_plots)
        self.connect()

    def _build_layout(self, ttk: Any) -> None:
        import tkinter as tk

        root = self.root
        root.columnconfigure(0, weight=0, minsize=430)
        root.columnconfigure(1, weight=1)
        root.rowconfigure(2, weight=1)

        top = ttk.Frame(root, padding=(8, 8, 8, 4))
        top.grid(row=0, column=0, columnspan=2, sticky="ew")
        top.columnconfigure(9, weight=1)

        ttk.Label(top, text="Port").grid(row=0, column=0, padx=(0, 4))
        ttk.Entry(top, textvariable=self.port_var, width=18).grid(row=0, column=1, padx=(0, 8))
        ttk.Label(top, text="Baud").grid(row=0, column=2, padx=(0, 4))
        ttk.Entry(top, textvariable=self.baud_var, width=9).grid(row=0, column=3, padx=(0, 8))
        ttk.Button(top, text="Connect", command=self.connect).grid(row=0, column=4, padx=2)
        ttk.Button(top, text="Disconnect", command=self.disconnect).grid(row=0, column=5, padx=2)
        ttk.Entry(top, textvariable=self.command_var, width=20).grid(row=0, column=6, padx=(12, 4))
        ttk.Button(top, text="Send", command=self.send_custom).grid(row=0, column=7, padx=2)
        ttk.Button(top, text="Once", command=lambda: self.send_command("bmi088,once")).grid(row=0, column=8, padx=2)
        ttk.Button(top, text="100ms", command=lambda: self.send_command("bmi088,100")).grid(row=0, column=9, sticky="w", padx=2)
        ttk.Button(top, text="500ms", command=lambda: self.send_command("bmi088,500")).grid(row=0, column=10, sticky="w", padx=2)

        status_bar = ttk.Frame(root, padding=(8, 0, 8, 6))
        status_bar.grid(row=1, column=0, columnspan=2, sticky="new")
        status_bar.columnconfigure(1, weight=1)
        ttk.Label(status_bar, text="Status:", style="Header.TLabel").grid(row=0, column=0, sticky="w")
        ttk.Label(status_bar, textvariable=self.status_var, style="Status.TLabel").grid(row=0, column=1, sticky="w", padx=(6, 16))
        ttk.Label(status_bar, text="Last BMI088:", style="Header.TLabel").grid(row=0, column=2, sticky="e")
        ttk.Label(status_bar, textvariable=self.age_var).grid(row=0, column=3, sticky="e", padx=(6, 0))

        main = ttk.Frame(root, padding=(8, 4, 8, 8))
        main.grid(row=2, column=0, columnspan=2, sticky="nsew")
        main.columnconfigure(0, weight=0, minsize=430)
        main.columnconfigure(1, weight=1)
        main.rowconfigure(0, weight=1)

        left = ttk.Frame(main)
        left.grid(row=0, column=0, sticky="nsew", padx=(0, 8))
        left.columnconfigure(0, weight=1)

        top_left = ttk.Frame(left)
        top_left.grid(row=0, column=0, sticky="ew", pady=(0, 8))
        top_left.columnconfigure(0, weight=1)
        top_left.columnconfigure(1, weight=0)
        self._add_metrics_frame(ttk, top_left, "Status", self.STATUS_KEYS, 0, column=0, pady=(0, 0))
        self.yaw_dial = YawDial(top_left)
        self.yaw_dial.grid(row=0, column=1, sticky="ne", padx=(8, 0))

        self._add_metrics_frame(ttk, left, "Sample", self.SAMPLE_KEYS, 1)
        self._add_metrics_frame(ttk, left, "Bias / mapping", self.BIAS_KEYS, 2)

        counts = ttk.LabelFrame(left, text="Counters", padding=8)
        counts.grid(row=3, column=0, sticky="ew", pady=(8, 0))
        counts.columnconfigure(1, weight=1)
        for key in ["dyn_count", "imu_count", "sample_count", "bias_count", "diag_count"]:
            self.metric_vars[key] = tk.StringVar(value="-")
        for row, key in enumerate(["dyn_count", "imu_count", "sample_count", "bias_count", "diag_count"]):
            ttk.Label(counts, text=key).grid(row=row, column=0, sticky="w", pady=1)
            ttk.Label(counts, textvariable=self.metric_vars[key]).grid(row=row, column=1, sticky="w", padx=(12, 0), pady=1)

        right = ttk.Frame(main)
        right.grid(row=0, column=1, sticky="nsew")
        right.columnconfigure(0, weight=1)
        right.rowconfigure(0, weight=0)
        right.rowconfigure(1, weight=0)
        right.rowconfigure(2, weight=0)
        right.rowconfigure(3, weight=1)

        self.acc_plot = PlotCanvas(right, "Acceleration", "m/s^2", min_span=4.0)
        self.gyro_plot = PlotCanvas(right, "Gyro", "dps", min_span=10.0)
        self.yaw_plot = PlotCanvas(right, "Yaw", "deg", min_span=5.0, height=120)
        self.acc_plot.grid(row=0, column=0, sticky="ew", pady=(0, 8))
        self.gyro_plot.grid(row=1, column=0, sticky="ew", pady=(0, 8))
        self.yaw_plot.grid(row=2, column=0, sticky="ew", pady=(0, 8))

        log_frame = ttk.LabelFrame(right, text="Raw serial log", padding=4)
        log_frame.grid(row=3, column=0, sticky="nsew")
        log_frame.columnconfigure(0, weight=1)
        log_frame.rowconfigure(0, weight=1)
        self.log_text = tk.Text(log_frame, height=10, wrap="none", state="disabled",
                                background="#0f172a", foreground="#e5e7eb",
                                insertbackground="#e5e7eb", font=("Monospace", 9))
        self.log_text.grid(row=0, column=0, sticky="nsew")
        log_scroll = ttk.Scrollbar(log_frame, orient="vertical", command=self.log_text.yview)
        log_scroll.grid(row=0, column=1, sticky="ns")
        self.log_text.configure(yscrollcommand=log_scroll.set)

    def _add_metrics_frame(self, ttk: Any, parent: Any, title: str,
                           items: list[tuple[str, str]], row: int,
                           column: int = 0, pady: tuple[int, int] = (0, 8)) -> None:
        frame = ttk.LabelFrame(parent, text=title, padding=8)
        frame.grid(row=row, column=column, sticky="ew", pady=pady)
        frame.columnconfigure(1, weight=1)
        for item_row, (label, key) in enumerate(items):
            self.metric_vars[key] = self.metric_vars.get(key) or __import__("tkinter").StringVar(value="-")
            ttk.Label(frame, text=label).grid(row=item_row, column=0, sticky="nw", pady=1)
            ttk.Label(frame, textvariable=self.metric_vars[key], wraplength=300).grid(
                row=item_row, column=1, sticky="nw", padx=(12, 0), pady=1
            )

    def connect(self) -> None:
        self.disconnect()
        try:
            baud = int(self.baud_var.get())
        except ValueError:
            self.status_var.set("invalid baud")
            return
        port = self.port_var.get().strip() or DEFAULT_PORT
        self.worker = SerialWorker(port, baud, self.event_queue)
        self.worker.start()
        self.status_var.set(f"opening {port} @ {baud}")
        if self.initial_command:
            self.root.after(700, lambda: self.send_command(self.initial_command or ""))

    def disconnect(self) -> None:
        if self.worker is not None:
            self.worker.stop()
            self.worker = None
            self.status_var.set("disconnected")

    def close(self) -> None:
        self.disconnect()
        self.root.destroy()

    def send_command(self, command: str) -> None:
        command = command.strip()
        if not command:
            return
        if self.worker is None:
            self.state.append_log(f">> {command}  (not connected)")
            self._render_log(force=True)
            return
        self.worker.send(command)

    def send_custom(self) -> None:
        self.send_command(self.command_var.get())

    def _poll_events(self) -> None:
        updated = False
        while True:
            try:
                event_type, payload = self.event_queue.get_nowait()
            except queue.Empty:
                break
            if event_type == "line":
                line = str(payload)
                self.state.append_log(line)
                event = parse_bmi088_line(line)
                if event is not None:
                    self.state.update_from_event(event)
                    updated = True
            elif event_type == "tx":
                self.state.append_log(f">> {payload}")
            elif event_type == "status":
                self.status_var.set(str(payload))
            elif event_type == "closed":
                if self.worker is not None and not self.worker.stop_event.is_set():
                    self.status_var.set(str(payload))
        if updated:
            self._render_metrics()
        self._render_log()
        self.age_var.set(self.state.age_text(time.time()))
        self.root.after(GUI_POLL_INTERVAL_MS, self._poll_events)

    def _render_metrics(self) -> None:
        for key, var in self.metric_vars.items():
            if key.endswith("_count"):
                kind = key[:-6]
                var.set(str(self.state.kind_counts.get(kind, 0)))
            else:
                var.set(format_value(key, self.state.fields.get(key)))
        self.yaw_dial.set_yaw(self.state.latest_yaw())

    def _render_log(self, force: bool = False) -> None:
        if not force and self.state.log_version == self._log_render_version:
            return
        self._log_render_version = self.state.log_version
        self.log_text.configure(state="normal")
        self.log_text.delete("1.0", "end")
        self.log_text.insert("end", "\n".join(self.state.logs))
        if self.state.logs:
            self.log_text.insert("end", "\n")
        self.log_text.see("end")
        self.log_text.configure(state="disabled")

    def _redraw_plots(self) -> None:
        self.acc_plot.draw([
            ("ax", COLORS["x"], self.state.series("acc_x")),
            ("ay", COLORS["y"], self.state.series("acc_y")),
            ("az", COLORS["z"], self.state.series("acc_z")),
        ])
        self.gyro_plot.draw([
            ("gx", COLORS["x"], self.state.series("gyro_x")),
            ("gy", COLORS["y"], self.state.series("gyro_y")),
            ("gz", COLORS["z"], self.state.series("gyro_z")),
        ])
        self.yaw_plot.draw([
            ("yaw", COLORS["yaw"], self.state.series("yaw")),
        ])
        self.root.after(PLOT_INTERVAL_MS, self._redraw_plots)


SELF_TEST_LINES = [
    "bmi088,imu,17,backend=bmi088,ready=1,stable=1,bias_ok=1,bias_n=10,yaw_deg=-0.330,uptime_ms=8500,error=ok,stage=read_gyro,result=0",
    "bmi088,sample,17,id_accel=0x1E,id_gyro=0x0F,raw_acc=(12,-34,16100),raw_gyro=(1,-2,3),acc_mps2=(0.010,-0.020,9.806),gyro_dps=(0.100,-0.200,0.300),peak_mps2=9.806,peak_dps=0.300",
    "bmi088,bias,17,gyro_bias_dps=(0.001,-0.002,0.003),axis_acc=(0,1,2),axis_gyro=(0,1,2),sign_acc=(1,1,1),sign_gyro=(1,1,1),zsign=1",
    "bmi088,diag,backend=bmi088,ready=1,stable=1,bias_ok=1,bias_n=10,error=ok,stage=read_gyro,result=0,id_accel=0x1E,id_gyro=0x0F,exp_accel=0x1E,exp_gyro=0x0F,raw_acc=(12,-34,16100),raw_gyro=(1,-2,3),acc_mps2=(0.010,-0.020,9.806),gyro_dps=(0.100,-0.200,0.300),gyro_bias_dps=(0.001,-0.002,0.003),yaw_deg=-0.330,uptime_ms=8500,axis_acc=(0,1,2),axis_gyro=(0,1,2),sign_acc=(1,1,1),sign_gyro=(1,1,1),zsign=1,note=gyro_integral_yaw_drift",
]


def run_self_test() -> int:
    state = Bmi088State(history_points=10)
    for line in SELF_TEST_LINES:
        state.append_log(line)
        event = parse_bmi088_line(line)
        if event is None:
            print(f"parse failed: {line}")
            return 1
        state.update_from_event(event)

    checks = [
        state.fields.get("backend") == "bmi088",
        state.fields.get("id_accel") == 0x1E,
        state.fields.get("id_gyro") == 0x0F,
        state.fields.get("raw_acc") == (12, -34, 16100),
        state.fields.get("acc_mps2") == (0.010, -0.020, 9.806),
        len(state.samples) == 2,
    ]
    if not all(checks):
        print("self-test failed")
        print(state.fields)
        return 1

    print("self-test ok")
    print(f"counts={state.kind_counts}")
    print(f"latest yaw={format_value('yaw_deg', state.fields.get('yaw_deg'))}")
    print(f"latest acc={format_value('acc_mps2', state.fields.get('acc_mps2'))}")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="Temporary BMI088 serial dashboard")
    parser.add_argument("--port", default=DEFAULT_PORT, help=f"serial port, default {DEFAULT_PORT}")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD, help=f"serial baud, default {DEFAULT_BAUD}")
    parser.add_argument("--command", default=None,
                        help="optional command sent after connect, for example bmi088,500")
    parser.add_argument("--self-test", action="store_true", help="test parser without opening a GUI")
    args = parser.parse_args()

    if args.self_test:
        return run_self_test()

    import tkinter as tk

    root = tk.Tk()
    DashboardApp(root, args.port, args.baud, args.command)
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
