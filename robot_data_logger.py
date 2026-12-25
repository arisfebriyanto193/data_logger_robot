"""
Wall-Following Robot Data Acquisition GUI (4-Sensor)
Sesuai Modul Sistem Cerdas: Navigasi Robot Penyusur Dinding
Parameter: SD_front, SD_left, SD_right, SD_back
Kelas Aksi: Move-Forward, Sharp-Right-Turn, Slight-Right-Turn, Slight-Left-Turn
"""

from __future__ import annotations

import csv
import math
import queue
import random
import re
import threading
import time
import tkinter as tk
from collections import deque
from dataclasses import dataclass
from datetime import datetime
from tkinter import filedialog, messagebox, ttk
from typing import Optional

try:
    import serial
    import serial.tools.list_ports

    HAS_PYSERIAL = True
except ImportError:
    serial = None
    HAS_PYSERIAL = False


SENSOR_NAMES = ("SD_front", "SD_left", "SD_right", "SD_back")
SENSOR_LABELS = {
    "SD_front": "Depan (SD_front)",
    "SD_left": "Kiri (SD_left)",
    "SD_right": "Kanan (SD_right)",
    "SD_back": "Belakang (SD_back)",
}
SENSOR_COLORS = {
    "SD_front": "#ef4444",
    "SD_left": "#3b82f6",
    "SD_right": "#10b981",
    "SD_back": "#f59e0b",
}

ACTION_CLASSES = (
    "Move-Forward",
    "Sharp-Right-Turn",
    "Slight-Right-Turn",
    "Slight-Left-Turn",
)

ACTION_COMMANDS = {
    "Move-Forward": "F",
    "Sharp-Right-Turn": "R",
    "Slight-Right-Turn": "r",
    "Slight-Left-Turn": "l",
}

ACTION_SHORTCUTS = {
    "Move-Forward": "1 / W",
    "Sharp-Right-Turn": "2 / D",
    "Slight-Right-Turn": "3 / E",
    "Slight-Left-Turn": "4 / Q",
}

ACTION_COLORS = {
    "Move-Forward": "#16a34a",
    "Sharp-Right-Turn": "#dc2626",
    "Slight-Right-Turn": "#ea580c",
    "Slight-Left-Turn": "#2563eb",
}


@dataclass
class SensorSample:
    """Satu sampel bacaan 4 sensor + label opsional."""

    sd_front: float
    sd_left: float
    sd_right: float
    sd_back: float
    label: str
    timestamp: str


def parse_serial_line(line: str) -> Optional[tuple[float, float, float, float, Optional[str]]]:
    """
    Parse baris serial dari Arduino menjadi (front, left, right, back, optional_label).
    Mendukung:
      - CSV: "12.5,15.2,40.1,35.0" atau "12.5,15.2,40.1,35.0,Move-Forward"
      - Key-value: "F:12.5 L:15.2 R:40.1 B:35.0"
    """
    text = line.strip()
    if not text:
        return None

    # Format CSV
    parts = [p.strip() for p in text.split(",")]
    if len(parts) >= 4:
        try:
            vals = tuple(float(parts[i]) for i in range(4))
            lbl = parts[4] if len(parts) >= 5 and parts[4] in ACTION_CLASSES else None
            return vals[0], vals[1], vals[2], vals[3], lbl
        except ValueError:
            pass

    # Format key-value (F:.. L:.. R:.. B:..)
    kv_match = re.findall(r"([FLRB])\s*[:=]\s*([-+]?\d*\.?\d+)", text, re.IGNORECASE)
    if len(kv_match) >= 4:
        mapping = {k.upper(): float(v) for k, v in kv_match}
        if all(k in mapping for k in ("F", "L", "R", "B")):
            return mapping["F"], mapping["L"], mapping["R"], mapping["B"], None

    return None


class RobotDataLoggerApp(tk.Tk):
    """Aplikasi GUI Tkinter untuk pengambilan dan pelabelan data robot 4 sensor."""

    def __init__(self) -> None:
        super().__init__()
        self.title("Wall-Following Robot Data Logger (4 Parameter)")
        self.geometry("1220x780")
        self.minsize(1060, 680)

        # State koneksi & threading
        self.ser: Optional["serial.Serial"] = None
        self.serial_thread: Optional[threading.Thread] = None
        self.stop_event = threading.Event()
        self.data_queue: queue.Queue[tuple[str, object]] = queue.Queue()

        self.is_connected = False
        self.is_simulating = False
        self.sim_thread: Optional[threading.Thread] = None

        # State perekaman
        self.is_recording = False
        self.is_paused = False
        self.records: list[SensorSample] = []
        self.history: deque[tuple[float, float, float, float]] = deque(maxlen=100)
        self.latest_values: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
        self.sample_timestamps: deque[float] = deque(maxlen=20)

        # Variabel UI
        self.port_var = tk.StringVar()
        self.baud_var = tk.StringVar(value="9600")
        self.unit_var = tk.StringVar(value="cm")
        self.scale_var = tk.StringVar(value="1.0")
        self.active_label_var = tk.StringVar(value=ACTION_CLASSES[0])
        self.use_serial_label_var = tk.BooleanVar(value=False)
        self.send_teleop_var = tk.BooleanVar(value=False)
        self.include_timestamp_var = tk.BooleanVar(value=False)

        self.status_var = tk.StringVar(value="Siap (Belum terhubung)")
        self.rate_var = tk.StringVar(value="0.0 Hz")
        self.total_var = tk.StringVar(value="0 sampel")

        self.sensor_vars = {name: tk.StringVar(value="0.000 m") for name in SENSOR_NAMES}
        self.raw_vars = {name: tk.StringVar(value="Raw: 0.00") for name in SENSOR_NAMES}
        self.class_count_vars = {cls: tk.StringVar(value="0 (0.0%)") for cls in ACTION_CLASSES}

        self._build_ui()
        self._bind_shortcuts()
        self._refresh_ports()
        self.after(50, self._poll_queue)
        self.protocol("WM_DELETE_WINDOW", self._on_close)

    # ------------------------------------------------------------------ UI Setup
    def _build_ui(self) -> None:
        style = ttk.Style(self)
        if "clam" in style.theme_names():
            style.theme_use("clam")

        main = ttk.Frame(self, padding=10)
        main.pack(fill=tk.BOTH, expand=True)

        # 1. Top Connection & Settings Bar
        self._build_connection_bar(main)

        # 2. Middle Content: Left (Sensors + Radar + Chart) & Right (Labeling + Stats + Table)
        content = ttk.PanedWindow(main, orient=tk.HORIZONTAL)
        content.pack(fill=tk.BOTH, expand=True, pady=(8, 6))

        left_pane = ttk.Frame(content)
        right_pane = ttk.Frame(content)
        content.add(left_pane, weight=3)
        content.add(right_pane, weight=2)

        self._build_left_pane(left_pane)
        self._build_right_pane(right_pane)

        # 3. Bottom Serial Monitor & Status Bar
        self._build_bottom_bar(main)

    def _build_connection_bar(self, parent: ttk.Frame) -> None:
        frame = ttk.LabelFrame(parent, text="Koneksi Robot & Konfigurasi Sensor", padding=8)
        frame.pack(fill=tk.X)

        # Port & Baud
        ttk.Label(frame, text="Port (USB/Bluetooth):").pack(side=tk.LEFT, padx=(0, 4))
        self.port_combo = ttk.Combobox(frame, textvariable=self.port_var, width=22, state="readonly")
        self.port_combo.pack(side=tk.LEFT, padx=(0, 4))

        ttk.Button(frame, text="Refresh", width=8, command=self._refresh_ports).pack(side=tk.LEFT, padx=(0, 8))

        ttk.Label(frame, text="Baud:").pack(side=tk.LEFT, padx=(0, 4))
        baud_combo = ttk.Combobox(
            frame,
            textvariable=self.baud_var,
            values=("9600", "19200", "38400", "57600", "115200"),
            width=8,
            state="readonly",
        )
        baud_combo.pack(side=tk.LEFT, padx=(0, 8))

        self.btn_connect = ttk.Button(frame, text="Hubungkan", command=self._toggle_connection)
        self.btn_connect.pack(side=tk.LEFT, padx=(0, 6))

        self.btn_sim = ttk.Button(frame, text="Mode Simulasi", command=self._toggle_simulation)
        self.btn_sim.pack(side=tk.LEFT, padx=(0, 12))

        ttk.Separator(frame, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=6)

        # Unit & Scale
        ttk.Label(frame, text="Unit Input:").pack(side=tk.LEFT, padx=(6, 4))
        unit_combo = ttk.Combobox(
            frame, textvariable=self.unit_var, values=("cm", "meter"), width=7, state="readonly"
        )
        unit_combo.pack(side=tk.LEFT, padx=(0, 8))

        ttk.Label(frame, text="SKALA:").pack(side=tk.LEFT, padx=(0, 4))
        ttk.Entry(frame, textvariable=self.scale_var, width=6).pack(side=tk.LEFT, padx=(0, 8))

        # Rate indicator
        ttk.Label(frame, textvariable=self.rate_var, font=("Segoe UI", 9, "bold")).pack(side=tk.RIGHT, padx=6)

    def _build_left_pane(self, parent: ttk.Frame) -> None:
        # 4 Sensor Cards
        cards_frame = ttk.LabelFrame(parent, text="Pembacaan 4 Parameter Sensor (Real-Time)", padding=8)
        cards_frame.pack(fill=tk.X, pady=(0, 8))

        for idx, name in enumerate(SENSOR_NAMES):
            cards_frame.columnconfigure(idx, weight=1)
            card = tk.Frame(cards_frame, bg="#f8fafc", highlightbackground=SENSOR_COLORS[name], highlightthickness=2, padx=8, pady=6)
            card.grid(row=0, column=idx, sticky="ew", padx=4)

            tk.Label(card, text=SENSOR_LABELS[name], bg="#f8fafc", fg="#334155", font=("Segoe UI", 9, "bold")).pack(anchor="w")
            tk.Label(card, textvariable=self.sensor_vars[name], bg="#f8fafc", fg=SENSOR_COLORS[name], font=("Consolas", 16, "bold")).pack(anchor="w", pady=(2, 0))
            tk.Label(card, textvariable=self.raw_vars[name], bg="#f8fafc", fg="#64748b", font=("Segoe UI", 8)).pack(anchor="w")

        # Radar + Live Chart
        viz_frame = ttk.Frame(parent)
        viz_frame.pack(fill=tk.BOTH, expand=True)

        radar_box = ttk.LabelFrame(viz_frame, text="Radar 2D Robot", padding=6)
        radar_box.pack(side=tk.LEFT, fill=tk.BOTH, padx=(0, 6))
        self.radar_canvas = tk.Canvas(radar_box, width=250, height=280, bg="#0f172a", highlightthickness=0)
        self.radar_canvas.pack(fill=tk.BOTH, expand=True)

        chart_box = ttk.LabelFrame(viz_frame, text="Grafik Deret Waktu (100 Sampel Terakhir)", padding=6)
        chart_box.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self.chart_canvas = tk.Canvas(chart_box, bg="#ffffff", highlightthickness=1, highlightbackground="#cbd5e1")
        self.chart_canvas.pack(fill=tk.BOTH, expand=True)
        self.chart_canvas.bind("<Configure>", lambda _e: self._draw_chart())

    def _build_right_pane(self, parent: ttk.Frame) -> None:
        # Labeling & Recording Controls
        ctrl_box = ttk.LabelFrame(parent, text="Pelabelan Aksi & Perekaman Data", padding=8)
        ctrl_box.pack(fill=tk.X, pady=(0, 8))

        # 4 Action Label Buttons
        btn_grid = ttk.Frame(ctrl_box)
        btn_grid.pack(fill=tk.X, pady=(0, 6))
        self.label_buttons: dict[str, tk.Button] = {}

        for idx, cls in enumerate(ACTION_CLASSES):
            btn_grid.columnconfigure(idx % 2, weight=1)
            btn = tk.Button(
                btn_grid,
                text=f"{cls}\n[{ACTION_SHORTCUTS[cls]}]",
                font=("Segoe UI", 9, "bold"),
                relief=tk.RAISED,
                pady=6,
                command=lambda c=cls: self._select_label(c),
            )
            btn.grid(row=idx // 2, column=idx % 2, sticky="ew", padx=3, pady=3)
            self.label_buttons[cls] = btn

        self._update_label_buttons()

        # Options
        opt_frame = ttk.Frame(ctrl_box)
        opt_frame.pack(fill=tk.X, pady=4)
        ttk.Checkbutton(
            opt_frame,
            text="Gunakan label dari serial (jika Arduino mengirim kolom ke-5)",
            variable=self.use_serial_label_var,
        ).pack(anchor="w")
        ttk.Checkbutton(
            opt_frame,
            text="Kirim perintah gerak (F/R/r/l) ke robot saat pilih label",
            variable=self.send_teleop_var,
        ).pack(anchor="w")

        # Record / Pause / Stop / Clear / Export
        rec_frame = ttk.Frame(ctrl_box)
        rec_frame.pack(fill=tk.X, pady=(6, 2))
        self.btn_record = ttk.Button(rec_frame, text="Mulai Rekam", command=self._toggle_recording)
        self.btn_record.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))

        self.btn_pause = ttk.Button(rec_frame, text="Jeda [Space]", command=self._toggle_pause, state=tk.DISABLED)
        self.btn_pause.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))

        ttk.Button(rec_frame, text="Stop Motor [S]", command=self._send_stop_motor).pack(side=tk.LEFT, padx=(0, 0))

        exp_frame = ttk.Frame(ctrl_box)
        exp_frame.pack(fill=tk.X, pady=(4, 0))
        ttk.Button(exp_frame, text="Hapus 10 Terakhir", command=self._undo_last_10).pack(side=tk.LEFT, padx=(0, 4))
        ttk.Button(exp_frame, text="Reset Data", command=self._clear_records).pack(side=tk.LEFT, padx=(0, 4))
        ttk.Button(exp_frame, text="Simpan .data (UCI)", command=lambda: self._export_data("data")).pack(side=tk.RIGHT)
        ttk.Button(exp_frame, text="Simpan .csv", command=lambda: self._export_data("csv")).pack(side=tk.RIGHT, padx=(0, 4))

        ttk.Checkbutton(ctrl_box, text="Sertakan kolom timestamp saat export .csv", variable=self.include_timestamp_var).pack(
            anchor="w", pady=(4, 0)
        )

        # Class Balance Stats
        stats_box = ttk.LabelFrame(parent, text="Distribusi Kelas (Cek Imbalance)", padding=8)
        stats_box.pack(fill=tk.X, pady=(0, 8))

        for idx, cls in enumerate(ACTION_CLASSES):
            row = ttk.Frame(stats_box)
            row.pack(fill=tk.X, pady=1)
            tk.Label(row, text="●", fg=ACTION_COLORS[cls], font=("Segoe UI", 10)).pack(side=tk.LEFT)
            ttk.Label(row, text=cls, width=20).pack(side=tk.LEFT, padx=(4, 0))
            ttk.Label(row, textvariable=self.class_count_vars[cls], font=("Consolas", 9, "bold")).pack(side=tk.RIGHT)

        ttk.Separator(stats_box, orient=tk.HORIZONTAL).pack(fill=tk.X, pady=4)
        total_row = ttk.Frame(stats_box)
        total_row.pack(fill=tk.X)
        ttk.Label(total_row, text="Total Sampel Terekam:", font=("Segoe UI", 9, "bold")).pack(side=tk.LEFT)
        ttk.Label(total_row, textvariable=self.total_var, font=("Consolas", 9, "bold")).pack(side=tk.RIGHT)

        # Preview Table
        table_box = ttk.LabelFrame(parent, text="Preview Data Terekam (Terbaru di Atas)", padding=6)
        table_box.pack(fill=tk.BOTH, expand=True)

        cols = ("no", "front", "left", "right", "back", "label")
        self.tree = ttk.Treeview(table_box, columns=cols, show="headings", height=8)
        headings = {
            "no": "#",
            "front": "Front",
            "left": "Left",
            "right": "Right",
            "back": "Back",
            "label": "Class",
        }
        widths = {"no": 40, "front": 65, "left": 65, "right": 65, "back": 65, "label": 125}
        for c in cols:
            self.tree.heading(c, text=headings[c])
            self.tree.column(c, width=widths[c], anchor=tk.CENTER if c != "label" else tk.W)

        scroll = ttk.Scrollbar(table_box, orient=tk.VERTICAL, command=self.tree.yview)
        self.tree.configure(yscrollcommand=scroll.set)
        self.tree.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        scroll.pack(side=tk.RIGHT, fill=tk.Y)

    def _build_bottom_bar(self, parent: ttk.Frame) -> None:
        log_box = ttk.LabelFrame(parent, text="Serial Monitor & Status", padding=6)
        log_box.pack(fill=tk.X)

        self.log_text = tk.Text(log_box, height=4, state=tk.DISABLED, font=("Consolas", 8), bg="#0f172a", fg="#e2e8f0")
        self.log_text.pack(fill=tk.X, pady=(0, 4))

        status_row = ttk.Frame(log_box)
        status_row.pack(fill=tk.X)
        ttk.Label(status_row, textvariable=self.status_var).pack(side=tk.LEFT)
        ttk.Label(
            status_row,
            text="Shortcut: [1/W]=Forward  [2/D]=Sharp-Right  [3/E]=Slight-Right  [4/Q]=Slight-Left  [Space]=Jeda",
            foreground="#475569",
        ).pack(side=tk.RIGHT)

    # ------------------------------------------------------------------ Shortcuts
    def _bind_shortcuts(self) -> None:
        key_map = {
            "1": "Move-Forward",
            "w": "Move-Forward",
            "W": "Move-Forward",
            "2": "Sharp-Right-Turn",
            "d": "Sharp-Right-Turn",
            "D": "Sharp-Right-Turn",
            "3": "Slight-Right-Turn",
            "e": "Slight-Right-Turn",
            "E": "Slight-Right-Turn",
            "4": "Slight-Left-Turn",
            "q": "Slight-Left-Turn",
            "Q": "Slight-Left-Turn",
        }
        for key, label in key_map.items():
            self.bind(f"<Key-{key}>", lambda _e, lbl=label: self._on_shortcut_label(lbl))

        self.bind("<space>", lambda _e: self._on_shortcut_space())
        self.bind("<Key-s>", lambda _e: self._send_stop_motor())
        self.bind("<Key-S>", lambda _e: self._send_stop_motor())

    def _on_shortcut_label(self, label: str) -> None:
        if isinstance(self.focus_get(), (ttk.Entry, tk.Entry)):
            return
        self._select_label(label)

    def _on_shortcut_space(self) -> None:
        if isinstance(self.focus_get(), (ttk.Entry, tk.Entry)):
            return
        if self.is_recording:
            self._toggle_pause()

    # ------------------------------------------------------------------ Serial & Simulation
    def _refresh_ports(self) -> None:
        if not HAS_PYSERIAL:
            self.port_combo["values"] = ["(pyserial belum terpasang)"]
            self.port_var.set("(pyserial belum terpasang)")
            return

        ports = [f"{p.device} - {p.description}" for p in serial.tools.list_ports.comports()]
        if not ports:
            ports = ["(Tidak ada port terdeteksi)"]
        self.port_combo["values"] = ports
        self.port_var.set(ports[0])

    def _get_selected_device(self) -> Optional[str]:
        val = self.port_var.get()
        if not val or val.startswith("("):
            return None
        return val.split(" - ", 1)[0].strip()

    def _toggle_connection(self) -> None:
        if self.is_connected:
            self._disconnect_serial()
            return

        if not HAS_PYSERIAL:
            messagebox.showerror(
                "pyserial Diperlukan",
                "Library 'pyserial' belum terpasang.\nJalankan perintah:\n\npip install pyserial",
            )
            return

        if self.is_simulating:
            self._stop_simulation()

        device = self._get_selected_device()
        if not device:
            messagebox.showwarning("Port Kosong", "Pilih COM port Arduino/Bluetooth terlebih dahulu.")
            return

        baud = int(self.baud_var.get())
        try:
            self.ser = serial.Serial(device, baudrate=baud, timeout=0.5)
        except Exception as exc:
            messagebox.showerror("Gagal Terhubung", f"Tidak bisa membuka {device}:\n{exc}")
            return

        self.is_connected = True
        self.stop_event.clear()
        self.serial_thread = threading.Thread(target=self._serial_reader_loop, daemon=True)
        self.serial_thread.start()

        self.btn_connect.configure(text="Putuskan")
        self.status_var.set(f"Terhubung ke {device} @ {baud} bps")
        self._append_log(f"[INFO] Terhubung ke {device} @ {baud} bps")

    def _disconnect_serial(self) -> None:
        self.stop_event.set()
        self.is_connected = False
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
        self.btn_connect.configure(text="Hubungkan")
        self.status_var.set("Terputus")
        self._append_log("[INFO] Koneksi serial diputus.")

    def _serial_reader_loop(self) -> None:
        while not self.stop_event.is_set() and self.ser is not None:
            try:
                raw_bytes = self.ser.readline()
                if not raw_bytes:
                    continue
                line = raw_bytes.decode("utf-8", errors="replace").strip()
                if line:
                    self.data_queue.put(("serial_line", line))
            except Exception as exc:
                self.data_queue.put(("serial_error", str(exc)))
                break

    def _toggle_simulation(self) -> None:
        if self.is_simulating:
            self._stop_simulation()
            return

        if self.is_connected:
            self._disconnect_serial()

        self.is_simulating = True
        self.stop_event.clear()
        self.sim_thread = threading.Thread(target=self._simulation_loop, daemon=True)
        self.sim_thread.start()
        self.btn_sim.configure(text="Stop Simulasi")
        self.status_var.set("Mode Simulasi Aktif (~9 Hz)")
        self._append_log("[SIM] Mode simulasi dijalankan (~9 sampel/detik).")

    def _stop_simulation(self) -> None:
        self.stop_event.set()
        self.is_simulating = False
        self.btn_sim.configure(text="Mode Simulasi")
        self.status_var.set("Simulasi dihentikan")
        self._append_log("[SIM] Mode simulasi dihentikan.")

    def _simulation_loop(self) -> None:
        t = 0.0
        while not self.stop_event.is_set():
            # Simulasi data menyerupai lintasan wall-following (satuan cm jika unit='cm', atau m jika unit='meter')
            is_cm = self.unit_var.get() == "cm"
            factor = 100.0 if is_cm else 1.0

            front = (1.10 + 0.80 * math.sin(t * 0.6) + random.uniform(-0.04, 0.04)) * factor
            left = (0.48 + 0.16 * math.cos(t * 0.9) + random.uniform(-0.02, 0.02)) * factor
            right = (1.50 + 0.30 * math.sin(t * 0.4) + random.uniform(-0.03, 0.03)) * factor
            back = (1.30 + 0.25 * math.cos(t * 0.5) + random.uniform(-0.03, 0.03)) * factor

            front = max(0.05 * factor, front)
            left = max(0.05 * factor, left)
            right = max(0.05 * factor, right)
            back = max(0.05 * factor, back)

            line = f"{front:.2f},{left:.2f},{right:.2f},{back:.2f}"
            self.data_queue.put(("serial_line", line))
            t += 0.11
            time.sleep(0.11)  # ~9 Hz sesuai modul

    def _send_serial_command(self, cmd: str) -> None:
        if self.is_connected and self.ser is not None:
            try:
                self.ser.write(cmd.encode("ascii"))
                self._append_log(f"[TX] {cmd}")
            except Exception as exc:
                self._append_log(f"[ERR TX] {exc}")

    def _send_stop_motor(self) -> None:
        self._send_serial_command("S")

    # ------------------------------------------------------------------ Queue & Processing
    def _poll_queue(self) -> None:
        try:
            while True:
                kind, payload = self.data_queue.get_nowait()
                if kind == "serial_line":
                    self._handle_incoming_line(str(payload))
                elif kind == "serial_error":
                    self._append_log(f"[ERR] {payload}")
                    self._disconnect_serial()
        except queue.Empty:
            pass
        self.after(30, self._poll_queue)

    def _get_scale_factor(self) -> float:
        try:
            scale = float(self.scale_var.get())
            return scale if scale > 0 else 1.0
        except ValueError:
            return 1.0

    def _handle_incoming_line(self, line: str) -> None:
        parsed = parse_serial_line(line)
        if parsed is None:
            self._append_log(f"[RAW] {line}")
            return

        raw_f, raw_l, raw_r, raw_b, serial_lbl = parsed
        unit_div = 100.0 if self.unit_var.get() == "cm" else 1.0
        scale = self._get_scale_factor()

        val_f = round((raw_f / unit_div) * scale, 4)
        val_l = round((raw_l / unit_div) * scale, 4)
        val_r = round((raw_r / unit_div) * scale, 4)
        val_b = round((raw_b / unit_div) * scale, 4)

        self.latest_values = (val_f, val_l, val_r, val_b)
        self.history.append(self.latest_values)

        # Update rate
        now = time.time()
        self.sample_timestamps.append(now)
        if len(self.sample_timestamps) >= 2:
            dt = self.sample_timestamps[-1] - self.sample_timestamps[0]
            hz = (len(self.sample_timestamps) - 1) / dt if dt > 0 else 0.0
            self.rate_var.set(f"{hz:.1f} Hz")

        # Update cards
        raw_vals = (raw_f, raw_l, raw_r, raw_b)
        unit_txt = self.unit_var.get()
        for name, scaled, raw in zip(SENSOR_NAMES, self.latest_values, raw_vals):
            self.sensor_vars[name].set(f"{scaled:.3f} m")
            self.raw_vars[name].set(f"Raw: {raw:.2f} {unit_txt}")

        # Update visualizations
        self._draw_radar()
        self._draw_chart()

        # Record if active
        if self.is_recording and not self.is_paused:
            label = serial_lbl if (self.use_serial_label_var.get() and serial_lbl) else self.active_label_var.get()
            sample = SensorSample(
                sd_front=val_f,
                sd_left=val_l,
                sd_right=val_r,
                sd_back=val_b,
                label=label,
                timestamp=datetime.now().strftime("%H:%M:%S.%f")[:-3],
            )
            self.records.append(sample)
            self._insert_tree_row(len(self.records), sample)
            self._update_stats()

    # ------------------------------------------------------------------ Labeling & Recording
    def _select_label(self, label: str) -> None:
        self.active_label_var.set(label)
        self._update_label_buttons()
        if self.send_teleop_var.get():
            self._send_serial_command(ACTION_COMMANDS[label])

    def _update_label_buttons(self) -> None:
        active = self.active_label_var.get()
        for cls, btn in self.label_buttons.items():
            if cls == active:
                btn.configure(bg=ACTION_COLORS[cls], fg="#ffffff", relief=tk.SUNKEN)
            else:
                btn.configure(bg="#e2e8f0", fg="#0f172a", relief=tk.RAISED)

    def _toggle_recording(self) -> None:
        if not self.is_recording:
            if not (self.is_connected or self.is_simulating):
                messagebox.showwarning("Belum Terhubung", "Hubungkan robot atau aktifkan Mode Simulasi terlebih dahulu.")
                return
            self.is_recording = True
            self.is_paused = False
            self.btn_record.configure(text="Stop Rekam")
            self.btn_pause.configure(state=tk.NORMAL, text="Jeda [Space]")
            self.status_var.set("Merekam data...")
        else:
            self.is_recording = False
            self.is_paused = False
            self.btn_record.configure(text="Mulai Rekam")
            self.btn_pause.configure(state=tk.DISABLED, text="Jeda [Space]")
            self.status_var.set(f"Perekaman berhenti ({len(self.records)} sampel)")

    def _toggle_pause(self) -> None:
        if not self.is_recording:
            return
        self.is_paused = not self.is_paused
        if self.is_paused:
            self.btn_pause.configure(text="Lanjut [Space]")
            self.status_var.set("Perekaman dijeda")
        else:
            self.btn_pause.configure(text="Jeda [Space]")
            self.status_var.set("Merekam data...")

    def _undo_last_10(self) -> None:
        if not self.records:
            return
        remove_n = min(10, len(self.records))
        del self.records[-remove_n:]
        self._rebuild_tree()
        self._update_stats()
        self._append_log(f"[INFO] Menghapus {remove_n} sampel terakhir.")

    def _clear_records(self) -> None:
        if not self.records:
            return
        if not messagebox.askyesno("Reset Data", "Hapus semua data yang sudah direkam?"):
            return
        self.records.clear()
        self._rebuild_tree()
        self._update_stats()
        self._append_log("[INFO] Semua data terekam dihapus.")

    def _insert_tree_row(self, idx: int, sample: SensorSample) -> None:
        self.tree.insert(
            "",
            0,
            values=(
                idx,
                f"{sample.sd_front:.3f}",
                f"{sample.sd_left:.3f}",
                f"{sample.sd_right:.3f}",
                f"{sample.sd_back:.3f}",
                sample.label,
            ),
        )
        # Batasi baris yang ditampilkan di Treeview agar tetap ringan
        children = self.tree.get_children()
        if len(children) > 200:
            self.tree.delete(children[-1])

    def _rebuild_tree(self) -> None:
        for item in self.tree.get_children():
            self.tree.delete(item)
        start_idx = max(0, len(self.records) - 200)
        for i in range(start_idx, len(self.records)):
            self._insert_tree_row(i + 1, self.records[i])

    def _update_stats(self) -> None:
        total = len(self.records)
        self.total_var.set(f"{total} sampel")
        counts = {cls: 0 for cls in ACTION_CLASSES}
        for rec in self.records:
            if rec.label in counts:
                counts[rec.label] += 1
        for cls in ACTION_CLASSES:
            pct = (counts[cls] / total * 100.0) if total > 0 else 0.0
            self.class_count_vars[cls].set(f"{counts[cls]} ({pct:.1f}%)")

    # ------------------------------------------------------------------ Export
    def _export_data(self, fmt: str) -> None:
        if not self.records:
            messagebox.showwarning("Data Kosong", "Belum ada data yang direkam untuk disimpan.")
            return

        default_name = f"sensor_readings_4_{datetime.now().strftime('%Y%m%d_%H%M%S')}.{fmt}"
        filetypes = [("UCI Data File", "*.data")] if fmt == "data" else [("CSV File", "*.csv")]
        path = filedialog.asksaveasfilename(
            title="Simpan Dataset Robot",
            initialfile=default_name,
            defaultextension=f".{fmt}",
            filetypes=filetypes + [("All Files", "*.*")],
        )
        if not path:
            return

        try:
            with open(path, "w", newline="", encoding="utf-8") as f:
                writer = csv.writer(f)
                if fmt == "csv":
                    header = list(SENSOR_NAMES) + ["Class"]
                    if self.include_timestamp_var.get():
                        header.append("Timestamp")
                    writer.writerow(header)

                for rec in self.records:
                    row = [
                        f"{rec.sd_front:.4f}",
                        f"{rec.sd_left:.4f}",
                        f"{rec.sd_right:.4f}",
                        f"{rec.sd_back:.4f}",
                        rec.label,
                    ]
                    if fmt == "csv" and self.include_timestamp_var.get():
                        row.append(rec.timestamp)
                    writer.writerow(row)

            self._append_log(f"[SAVE] {len(self.records)} sampel disimpan ke {path}")
            messagebox.showinfo("Berhasil", f"{len(self.records)} sampel berhasil disimpan ke:\n{path}")
        except Exception as exc:
            messagebox.showerror("Gagal Menyimpan", str(exc))

    # ------------------------------------------------------------------ Canvas Drawings
    def _draw_radar(self) -> None:
        c = self.radar_canvas
        c.delete("all")
        w = max(c.winfo_width(), 200)
        h = max(c.winfo_height(), 200)
        cx, cy = w / 2, h / 2
        max_radius = min(w, h) * 0.40
        max_dist = 3.0  # Skala visual 3.0 meter

        # Ring jarak
        for frac in (0.33, 0.66, 1.0):
            r = max_radius * frac
            c.create_oval(cx - r, cy - r, cx + r, cy + r, outline="#334155", dash=(2, 4))

        # Sumbu
        c.create_line(cx, cy - max_radius, cx, cy + max_radius, fill="#1e293b")
        c.create_line(cx - max_radius, cy, cx + max_radius, cy, fill="#1e293b")

        f_val, l_val, r_val, b_val = self.latest_values
        directions = [
            ("F", f_val, 0, -1, SENSOR_COLORS["SD_front"]),
            ("L", l_val, -1, 0, SENSOR_COLORS["SD_left"]),
            ("R", r_val, 1, 0, SENSOR_COLORS["SD_right"]),
            ("B", b_val, 0, 1, SENSOR_COLORS["SD_back"]),
        ]

        for tag, dist, dx, dy, color in directions:
            norm = min(max(dist / max_dist, 0.05), 1.0)
            px = cx + dx * (norm * max_radius)
            py = cy + dy * (norm * max_radius)
            c.create_line(cx, cy, px, py, fill=color, width=4)
            c.create_oval(px - 5, py - 5, px + 5, py + 5, fill=color, outline="#ffffff")
            lx = cx + dx * (max_radius + 14)
            ly = cy + dy * (max_radius + 14)
            c.create_text(lx, ly, text=f"{tag}:{dist:.2f}", fill="#e2e8f0", font=("Consolas", 8, "bold"))

        # Badan robot di tengah
        c.create_rectangle(cx - 14, cy - 18, cx + 14, cy + 18, fill="#eab308", outline="#ffffff", width=2)
        c.create_polygon(cx, cy - 14, cx - 6, cy - 4, cx + 6, cy - 4, fill="#0f172a")

    def _draw_chart(self) -> None:
        c = self.chart_canvas
        c.delete("all")
        w = max(c.winfo_width(), 200)
        h = max(c.winfo_height(), 150)

        pad_l, pad_r, pad_t, pad_b = 38, 12, 16, 22
        plot_w = max(w - pad_l - pad_r, 10)
        plot_h = max(h - pad_t - pad_b, 10)

        # Grid horizontal (0 - 5 m)
        max_y = 5.0
        for g in range(6):
            y = pad_t + plot_h * (1 - g / max_y)
            c.create_line(pad_l, y, pad_l + plot_w, y, fill="#e2e8f0")
            c.create_text(pad_l - 6, y, text=f"{g}m", anchor="e", fill="#64748b", font=("Segoe UI", 8))

        if len(self.history) < 2:
            c.create_text(w / 2, h / 2, text="Menunggu data sensor...", fill="#94a3b8", font=("Segoe UI", 10))
            return

        pts_count = len(self.history)
        x_step = plot_w / max(pts_count - 1, 1)

        for s_idx, name in enumerate(SENSOR_NAMES):
            coords: list[float] = []
            for i, sample in enumerate(self.history):
                x = pad_l + i * x_step
                val = min(max(sample[s_idx], 0.0), max_y)
                y = pad_t + plot_h * (1.0 - val / max_y)
                coords.extend((x, y))
            c.create_line(*coords, fill=SENSOR_COLORS[name], width=2, smooth=False)

        # Legend
        lx = pad_l + 6
        for name in SENSOR_NAMES:
            c.create_rectangle(lx, 4, lx + 10, 12, fill=SENSOR_COLORS[name], outline="")
            c.create_text(lx + 14, 8, text=name, anchor="w", fill="#334155", font=("Segoe UI", 8, "bold"))
            lx += 75

    # ------------------------------------------------------------------ Helpers
    def _append_log(self, msg: str) -> None:
        self.log_text.configure(state=tk.NORMAL)
        self.log_text.insert(tk.END, msg + "\n")
        self.log_text.see(tk.END)
        self.log_text.configure(state=tk.DISABLED)

    def _on_close(self) -> None:
        self.stop_event.set()
        self._disconnect_serial()
        self.destroy()


if __name__ == "__main__":
    app = RobotDataLoggerApp()
    app.mainloop()
