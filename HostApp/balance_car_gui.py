"""STM32 Balance Car Bluetooth Host GUI (Step 4+).

Protocol: [0xAA, 0x55, CMD, LEN, PAYLOAD..., XOR_CHECKSUM]
Default JDY-31 baudrate: 9600 bps.
"""

from collections import deque
import json
import os
import queue
import struct
import threading
import time
import tkinter as tk
from tkinter import messagebox, simpledialog, ttk

import serial
import serial.tools.list_ports

SOF_0 = 0xAA
SOF_1 = 0x55

CMD_HEARTBEAT = 0x01
CMD_DRIVE = 0x02
CMD_CAR_CTRL = 0x03
CMD_SET_PID = 0x04
CMD_GET_PID = 0x05

RSP_TELEMETRY = 0x81
RSP_PID = 0x84

ACT_STOP = 0
ACT_START_BAL = 1
ACT_CALIB_IMU = 2
ACT_ZERO_ENC = 3
ACT_TOGGLE_AXIS = 4

IMU_STATE_NAMES = {0: "OFF", 1: "WAIT", 2: "CAL", 3: "RUN"}
IMU_AXIS_NAMES = {0: "X-FWD", 1: "Y-FWD"}

PRESET_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "pid_presets.json")
PID_KEYS = ["bal_kp", "bal_kd", "vel_kp", "vel_ki", "turn_kp", "turn_kd", "mech_zero"]
DEFAULT_PRESETS = {
    "Default": {
        "bal_kp": 225.0, "bal_kd": 12.0,
        "vel_kp": 200.0, "vel_ki": 0.20,
        "turn_kp": 25.0, "turn_kd": 3.50,
        "mech_zero": 1.00,
    },
    "Tile (Smooth)": {
        "bal_kp": 170.0, "bal_kd": 0.80,
        "vel_kp": 75.0, "vel_ki": 0.35,
        "turn_kp": 22.0, "turn_kd": 3.50,
        "mech_zero": 0.00,
    },
    "Carpet (Firm)": {
        "bal_kp": 210.0, "bal_kd": 0.95,
        "vel_kp": 95.0, "vel_ki": 0.45,
        "turn_kp": 28.0, "turn_kd": 3.80,
        "mech_zero": 0.00,
    },
}


def build_frame(cmd: int, payload: bytes = b"") -> bytes:
    length = len(payload)
    chk = cmd ^ length
    for b in payload:
        chk ^= b
    return bytes([SOF_0, SOF_1, cmd, length]) + payload + bytes([chk])


class FrameParser:
    def __init__(self) -> None:
        self.state = 0
        self.cmd = 0
        self.length = 0
        self.chk = 0
        self.buf = bytearray()

    def feed(self, byte: int):
        if self.state == 0:
            if byte == SOF_0:
                self.state = 1
        elif self.state == 1:
            if byte == SOF_1:
                self.state = 2
            elif byte != SOF_0:
                self.state = 0
        elif self.state == 2:
            self.cmd = byte
            self.chk = byte
            self.state = 3
        elif self.state == 3:
            if byte > 48:
                self.state = 0
            else:
                self.length = byte
                self.chk ^= byte
                self.buf.clear()
                self.state = 5 if byte == 0 else 4
        elif self.state == 4:
            self.buf.append(byte)
            self.chk ^= byte
            if len(self.buf) >= self.length:
                self.state = 5
        elif self.state == 5:
            self.state = 0
            if byte == self.chk:
                return self.cmd, bytes(self.buf)
        return None


class BalanceCarGUI(tk.Tk):
    def __init__(self) -> None:
        super().__init__()
        self.title("STM32 Balance Car - Bluetooth Host")
        self.geometry("1080x700")
        self.minsize(960, 640)
        self.configure(bg="#12161f")

        self.ser = None
        self.rx_thread = None
        self.running = False
        self.rx_queue: queue.Queue = queue.Queue()
        self.rx_count = 0
        self.tx_count = 0
        self.last_telem_ts = 0.0

        self.pitch_hist = deque([0.0] * 180, maxlen=180)
        self.gyro_hist = deque([0.0] * 180, maxlen=180)
        self.enc_hist = deque([0.0] * 180, maxlen=180)

        self.joy_x = 0.0
        self.joy_y = 0.0
        self.keys_down: set[str] = set()

        self._setup_style()
        self._build_ui()
        self._refresh_ports()
        self._bind_keyboard()

        self.after(30, self._poll_rx)
        self.after(80, self._periodic_tx)
        self.protocol("WM_DELETE_WINDOW", self._on_close)

    def _setup_style(self) -> None:
        style = ttk.Style(self)
        style.theme_use("clam")
        style.configure("TFrame", background="#12161f")
        style.configure("Card.TFrame", background="#1b2230", relief="flat")
        style.configure("TLabel", background="#12161f", foreground="#e2e8f0", font=("Segoe UI", 10))
        style.configure("Card.TLabel", background="#1b2230", foreground="#e2e8f0", font=("Segoe UI", 10))
        style.configure("Val.TLabel", background="#1b2230", foreground="#38bdf8", font=("Consolas", 13, "bold"))
        style.configure("SubVal.TLabel", background="#1b2230", foreground="#a3e635", font=("Consolas", 11))
        style.configure("Title.TLabel", background="#1b2230", foreground="#94a3b8", font=("Segoe UI", 9, "bold"))

    def _build_ui(self) -> None:
        # Top connection bar
        top = tk.Frame(self, bg="#1b2230", padx=12, pady=8)
        top.pack(fill=tk.X, padx=10, pady=(10, 6))

        tk.Label(top, text="Port:", bg="#1b2230", fg="#cbd5e1", font=("Segoe UI", 10)).pack(side=tk.LEFT)
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(top, textvariable=self.port_var, width=22, state="readonly")
        self.port_combo.pack(side=tk.LEFT, padx=(4, 6))

        tk.Button(
            top, text="Refresh", command=self._refresh_ports,
            bg="#334155", fg="white", relief="flat", padx=8
        ).pack(side=tk.LEFT, padx=2)

        tk.Label(top, text="Baud:", bg="#1b2230", fg="#cbd5e1", font=("Segoe UI", 10)).pack(side=tk.LEFT, padx=(10, 4))
        self.baud_var = tk.StringVar(value="9600")
        ttk.Combobox(
            top, textvariable=self.baud_var, values=["9600", "38400", "115200"], width=8, state="readonly"
        ).pack(side=tk.LEFT)

        self.conn_btn = tk.Button(
            top, text="Connect", command=self._toggle_connect,
            bg="#0284c7", fg="white", font=("Segoe UI", 10, "bold"), relief="flat", padx=14
        )
        self.conn_btn.pack(side=tk.LEFT, padx=10)

        self.link_lbl = tk.Label(
            top, text="DISCONNECTED | RX:0 TX:0",
            bg="#1b2230", fg="#94a3b8", font=("Consolas", 10)
        )
        self.link_lbl.pack(side=tk.LEFT, padx=10)

        tk.Button(
            top, text="EMERGENCY STOP (SPACE)", command=self._emergency_stop,
            bg="#dc2626", fg="white", font=("Segoe UI", 10, "bold"), relief="flat", padx=14
        ).pack(side=tk.RIGHT)

        # Main split
        body = tk.Frame(self, bg="#12161f")
        body.pack(fill=tk.BOTH, expand=True, padx=10, pady=(0, 10))
        body.columnconfigure(0, weight=3)
        body.columnconfigure(1, weight=2)
        body.rowconfigure(0, weight=1)

        # Left column: Telemetry + Waveform
        left = tk.Frame(body, bg="#12161f")
        left.grid(row=0, column=0, sticky="nsew", padx=(0, 6))

        self._build_telemetry_cards(left)
        self._build_waveform_card(left)

        # Right column: Joystick + Actions + PID
        right = tk.Frame(body, bg="#12161f")
        right.grid(row=0, column=1, sticky="nsew", padx=(6, 0))

        self._build_control_card(right)
        self._build_pid_card(right)

    def _build_telemetry_cards(self, parent: tk.Frame) -> None:
        card = ttk.Frame(parent, style="Card.TFrame", padding=10)
        card.pack(fill=tk.X, pady=(0, 8))

        ttk.Label(card, text="LIVE TELEMETRY", style="Title.TLabel").grid(row=0, column=0, columnspan=4, sticky="w", pady=(0, 6))

        self.telem_vars = {}
        items = [
            ("pitch", "Pitch (deg)", "0.00"),
            ("gyro", "Gyro (d/s)", "0.0"),
            ("yaw", "Yaw (d/s)", "0.0"),
            ("imu_st", "IMU State", "OFF / X-FWD"),
            ("enc_l", "Enc L (5ms)", "0"),
            ("enc_r", "Enc R (5ms)", "0"),
            ("pwm_l", "PWM L", "0"),
            ("pwm_r", "PWM R", "0"),
        ]
        for idx, (key, label, default) in enumerate(items):
            r = 1 + (idx // 4) * 2
            c = idx % 4
            ttk.Label(card, text=label, style="Card.TLabel").grid(row=r, column=c, sticky="w", padx=8)
            var = tk.StringVar(value=default)
            self.telem_vars[key] = var
            ttk.Label(card, textvariable=var, style="Val.TLabel").grid(row=r + 1, column=c, sticky="w", padx=8, pady=(0, 6))
            card.columnconfigure(c, weight=1)

        # Raw 6-axis row
        raw_frame = tk.Frame(card, bg="#0f172a", padx=8, pady=6)
        raw_frame.grid(row=5, column=0, columnspan=4, sticky="ew", pady=(4, 0))
        self.raw_var = tk.StringVar(value="RAW  AX:0  AY:0  AZ:0  |  GX:0  GY:0  GZ:0")
        tk.Label(raw_frame, textvariable=self.raw_var, bg="#0f172a", fg="#94a3b8", font=("Consolas", 10)).pack(anchor="w")

    def _build_waveform_card(self, parent: tk.Frame) -> None:
        card = ttk.Frame(parent, style="Card.TFrame", padding=10)
        card.pack(fill=tk.BOTH, expand=True)

        hdr = tk.Frame(card, bg="#1b2230")
        hdr.pack(fill=tk.X, pady=(0, 4))
        ttk.Label(hdr, text="REALTIME WAVEFORM (20 Hz)", style="Title.TLabel").pack(side=tk.LEFT)
        tk.Label(hdr, text="■ Pitch(deg)   ■ Gyro/10   ■ EncAvg", bg="#1b2230", fg="#38bdf8", font=("Consolas", 9)).pack(side=tk.RIGHT)

        self.wave_canvas = tk.Canvas(card, bg="#0b0f17", highlightthickness=1, highlightbackground="#334155")
        self.wave_canvas.pack(fill=tk.BOTH, expand=True)

    def _build_control_card(self, parent: tk.Frame) -> None:
        card = ttk.Frame(parent, style="Card.TFrame", padding=10)
        card.pack(fill=tk.X, pady=(0, 8))

        ttk.Label(card, text="REMOTE CONTROL (JOYSTICK / WASD)", style="Title.TLabel").pack(anchor="w", pady=(0, 6))

        row = tk.Frame(card, bg="#1b2230")
        row.pack(fill=tk.X)

        self.joy_size = 170
        self.joy_canvas = tk.Canvas(
            row, width=self.joy_size, height=self.joy_size,
            bg="#0b0f17", highlightthickness=1, highlightbackground="#334155"
        )
        self.joy_canvas.pack(side=tk.LEFT, padx=(0, 12))
        self.joy_canvas.bind("<B1-Motion>", self._on_joy_drag)
        self.joy_canvas.bind("<Button-1>", self._on_joy_drag)
        self.joy_canvas.bind("<ButtonRelease-1>", self._on_joy_release)
        self._draw_joystick()

        btns = tk.Frame(row, bg="#1b2230")
        btns.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        tk.Label(btns, text="Max Drive Scale:", bg="#1b2230", fg="#cbd5e1", font=("Segoe UI", 9)).pack(anchor="w")
        self.scale_var = tk.IntVar(value=500)
        tk.Scale(
            btns, from_=100, to=1000, orient=tk.HORIZONTAL, variable=self.scale_var,
            bg="#1b2230", fg="#e2e8f0", highlightthickness=0, troughcolor="#0f172a"
        ).pack(fill=tk.X, pady=(0, 6))

        self.cmd_var = tk.StringVar(value="CMD  SPD: 0   TRN: 0")
        tk.Label(btns, textvariable=self.cmd_var, bg="#1b2230", fg="#38bdf8", font=("Consolas", 10, "bold")).pack(anchor="w", pady=(0, 6))

        act_row = tk.Frame(btns, bg="#1b2230")
        act_row.pack(fill=tk.X)
        tk.Button(act_row, text="Start Balance", command=lambda: self._send_ctrl(ACT_START_BAL), bg="#16a34a", fg="white", font=("Segoe UI", 9, "bold"), relief="flat").pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 3))
        tk.Button(act_row, text="Calib IMU (3s)", command=lambda: self._send_ctrl(ACT_CALIB_IMU), bg="#334155", fg="white", relief="flat").pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(3, 0))

        act_row2 = tk.Frame(btns, bg="#1b2230")
        act_row2.pack(fill=tk.X, pady=(4, 0))
        tk.Button(act_row2, text="Axis X/Y", command=lambda: self._send_ctrl(ACT_TOGGLE_AXIS), bg="#334155", fg="white", relief="flat").pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 3))
        tk.Button(act_row2, text="Zero Encoders", command=lambda: self._send_ctrl(ACT_ZERO_ENC), bg="#334155", fg="white", relief="flat").pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(3, 0))

    def _build_pid_card(self, parent: tk.Frame) -> None:
        card = ttk.Frame(parent, style="Card.TFrame", padding=10)
        card.pack(fill=tk.BOTH, expand=True)

        ttk.Label(card, text="PID PARAMETERS (STM32 SYNC)", style="Title.TLabel").grid(row=0, column=0, columnspan=2, sticky="w", pady=(0, 6))

        fields = [
            ("bal_kp", "Balance Kp", "225.000"),
            ("bal_kd", "Balance Kd", "12.000"),
            ("vel_kp", "Velocity Kp", "200.000"),
            ("vel_ki", "Velocity Ki", "0.200"),
            ("turn_kp", "Turn Kp", "25.000"),
            ("turn_kd", "Turn Kd", "3.500"),
            ("mech_zero", "Mech Zero (deg)", "1.000"),
        ]
        self.pid_vars = {}
        for idx, (k, label, default) in enumerate(fields, start=1):
            ttk.Label(card, text=label, style="Card.TLabel").grid(row=idx, column=0, sticky="w", pady=3)
            var = tk.StringVar(value=default)
            self.pid_vars[k] = var
            tk.Entry(card, textvariable=var, bg="#0f172a", fg="#e2e8f0", insertbackground="white", relief="flat", font=("Consolas", 10), width=14).grid(row=idx, column=1, sticky="e", pady=3)

        card.columnconfigure(0, weight=1)
        card.columnconfigure(1, weight=1)

        btn_row = tk.Frame(card, bg="#1b2230")
        btn_row.grid(row=len(fields) + 1, column=0, columnspan=2, sticky="ew", pady=(10, 0))
        tk.Button(btn_row, text="Read PID", command=self._read_pid, bg="#334155", fg="white", relief="flat", pady=5).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))
        tk.Button(btn_row, text="Write PID", command=self._write_pid, bg="#0284c7", fg="white", relief="flat", pady=5).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(4, 0))

        # Local presets row
        preset_row = tk.Frame(card, bg="#1b2230")
        preset_row.grid(row=len(fields) + 2, column=0, columnspan=2, sticky="ew", pady=(8, 0))
        ttk.Label(preset_row, text="Preset:", style="Card.TLabel").pack(side=tk.LEFT, padx=(0, 4))
        self.preset_var = tk.StringVar()
        self.preset_combo = ttk.Combobox(preset_row, textvariable=self.preset_var, width=13, state="readonly")
        self.preset_combo.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))

        tk.Button(preset_row, text="Load", command=self._load_preset, bg="#334155", fg="white", relief="flat", padx=6).pack(side=tk.LEFT, padx=2)
        tk.Button(preset_row, text="Save", command=self._save_preset, bg="#16a34a", fg="white", relief="flat", padx=6).pack(side=tk.LEFT, padx=2)
        tk.Button(preset_row, text="Del", command=self._delete_preset, bg="#475569", fg="white", relief="flat", padx=6).pack(side=tk.LEFT, padx=(2, 0))

        self._load_presets_file()

    def _refresh_ports(self) -> None:
        ports = [f"{p.device} - {p.description}" for p in serial.tools.list_ports.comports()]
        self.port_combo["values"] = ports
        if ports and not self.port_var.get():
            self.port_combo.current(0)

    def _toggle_connect(self) -> None:
        if self.ser and self.ser.is_open:
            self._disconnect()
            return

        sel = self.port_var.get()
        if not sel:
            messagebox.showwarning("No Port", "Please select a Bluetooth COM port.")
            return
        dev = sel.split(" - ")[0].strip()
        baud = int(self.baud_var.get())

        try:
            self.ser = serial.Serial(dev, baudrate=baud, timeout=0.05)
        except Exception as exc:
            messagebox.showerror("Connection Error", f"Failed to open {dev}:\n{exc}")
            return

        self.running = True
        self.rx_count = 0
        self.tx_count = 0
        self.rx_thread = threading.Thread(target=self._rx_worker, daemon=True)
        self.rx_thread.start()
        self.conn_btn.config(text="Disconnect", bg="#475569")
        self._read_pid()

    def _disconnect(self) -> None:
        self.running = False
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
        self.conn_btn.config(text="Connect", bg="#0284c7")
        self.link_lbl.config(text="DISCONNECTED | RX:0 TX:0", fg="#94a3b8")

    def _send_packet(self, cmd: int, payload: bytes = b"") -> None:
        if not self.ser or not self.ser.is_open:
            return
        try:
            self.ser.write(build_frame(cmd, payload))
            self.tx_count += 1
        except Exception:
            self._disconnect()

    def _rx_worker(self) -> None:
        parser = FrameParser()
        while self.running and self.ser and self.ser.is_open:
            try:
                data = self.ser.read(64)
            except Exception:
                break
            if not data:
                continue
            for b in data:
                res = parser.feed(b)
                if res is not None:
                    self.rx_queue.put(res)

    def _poll_rx(self) -> None:
        updated = False
        while not self.rx_queue.empty():
            cmd, payload = self.rx_queue.get_nowait()
            self.rx_count += 1
            self.last_telem_ts = time.time()
            if cmd == RSP_TELEMETRY and len(payload) >= 28:
                self._handle_telemetry(payload)
                updated = True
            elif cmd == RSP_PID and len(payload) >= 28:
                self._handle_pid_ack(payload)

        if self.ser and self.ser.is_open:
            age = time.time() - self.last_telem_ts
            alive = "ONLINE" if age < 1.0 else "WAIT"
            color = "#22c55e" if age < 1.0 else "#f59e0b"
            self.link_lbl.config(text=f"{alive} | RX:{self.rx_count} TX:{self.tx_count}", fg=color)

        if updated:
            self._draw_waveform()

        self.after(30, self._poll_rx)

    def _handle_telemetry(self, payload: bytes) -> None:
        pitch_c, gyro_c, yaw_c, enc_l, enc_r, pwm_l, pwm_r, imu_st, imu_ax, ax, ay, az, gx, gy, gz = struct.unpack(
            "<hhhhhhhBBhhhhhh", payload[:28]
        )
        pitch = pitch_c / 100.0
        gyro = gyro_c / 10.0
        yaw = yaw_c / 10.0

        self.telem_vars["pitch"].set(f"{pitch:+.2f}")
        self.telem_vars["gyro"].set(f"{gyro:+.1f}")
        self.telem_vars["yaw"].set(f"{yaw:+.1f}")
        self.telem_vars["imu_st"].set(f"{IMU_STATE_NAMES.get(imu_st, '?')} / {IMU_AXIS_NAMES.get(imu_ax, '?')}")
        self.telem_vars["enc_l"].set(f"{enc_l:+d}")
        self.telem_vars["enc_r"].set(f"{enc_r:+d}")
        self.telem_vars["pwm_l"].set(f"{pwm_l:+d}")
        self.telem_vars["pwm_r"].set(f"{pwm_r:+d}")
        self.raw_var.set(f"RAW  AX:{ax:+6d} AY:{ay:+6d} AZ:{az:+6d} | GX:{gx:+6d} GY:{gy:+6d} GZ:{gz:+6d}")

        self.pitch_hist.append(pitch)
        self.gyro_hist.append(gyro / 10.0)
        self.enc_hist.append((enc_l + enc_r) * 0.5)

    def _handle_pid_ack(self, payload: bytes) -> None:
        vals = struct.unpack("<7f", payload[:28])
        keys = ["bal_kp", "bal_kd", "vel_kp", "vel_ki", "turn_kp", "turn_kd", "mech_zero"]
        for k, v in zip(keys, vals):
            self.pid_vars[k].set(f"{v:.3f}")

    def _draw_waveform(self) -> None:
        c = self.wave_canvas
        w = max(c.winfo_width(), 100)
        h = max(c.winfo_height(), 80)
        c.delete("all")

        mid_y = h / 2.0
        c.create_line(0, mid_y, w, mid_y, fill="#1e293b", dash=(4, 4))

        def plot(series, color, scale):
            pts = []
            n = len(series)
            for i, val in enumerate(series):
                x = (i / max(n - 1, 1)) * w
                y = mid_y - val * scale
                y = max(4, min(h - 4, y))
                pts.extend((x, y))
            if len(pts) >= 4:
                c.create_line(pts, fill=color, width=2)

        y_scale = (h * 0.42) / 45.0
        plot(self.enc_hist, "#22c55e", y_scale)
        plot(self.gyro_hist, "#f59e0b", y_scale)
        plot(self.pitch_hist, "#38bdf8", y_scale)

    def _draw_joystick(self) -> None:
        c = self.joy_canvas
        s = self.joy_size
        mid = s / 2.0
        r = s * 0.40
        c.delete("all")
        c.create_oval(mid - r, mid - r, mid + r, mid + r, outline="#334155", width=2)
        c.create_line(mid, 10, mid, s - 10, fill="#1e293b")
        c.create_line(10, mid, s - 10, mid, fill="#1e293b")

        dx = self.joy_x
        dy = self.joy_y
        if "w" in self.keys_down or "up" in self.keys_down:
            dy = 1.0
        elif "s" in self.keys_down or "down" in self.keys_down:
            dy = -1.0
        if "d" in self.keys_down or "right" in self.keys_down:
            dx = 1.0
        elif "a" in self.keys_down or "left" in self.keys_down:
            dx = -1.0

        kx = mid + dx * r
        ky = mid - dy * r
        c.create_oval(kx - 14, ky - 14, kx + 14, ky + 14, fill="#0284c7", outline="#38bdf8", width=2)

    def _on_joy_drag(self, event) -> None:
        mid = self.joy_size / 2.0
        r = self.joy_size * 0.40
        dx = (event.x - mid) / r
        dy = (mid - event.y) / r
        mag = (dx * dx + dy * dy) ** 0.5
        if mag > 1.0:
            dx /= mag
            dy /= mag
        self.joy_x = dx
        self.joy_y = dy
        self._draw_joystick()

    def _on_joy_release(self, _event) -> None:
        self.joy_x = 0.0
        self.joy_y = 0.0
        self._draw_joystick()
        spd, trn = self._current_drive_cmd()
        self._send_packet(CMD_DRIVE, struct.pack("<hh", spd, trn))

    def _bind_keyboard(self) -> None:
        self.bind_all("<KeyPress>", self._on_key_down)
        self.bind_all("<KeyRelease>", self._on_key_up)

    def _on_key_down(self, event) -> None:
        k = event.keysym.lower()
        if k == "escape":
            self.focus_set()
            return
        if isinstance(event.widget, tk.Entry):
            return
        if k == "space":
            self._emergency_stop()
            return
        if k in ("w", "a", "s", "d", "up", "down", "left", "right"):
            self.keys_down.add(k)
            self._draw_joystick()
            return "break"

    def _on_key_up(self, event) -> None:
        k = event.keysym.lower()
        if k in self.keys_down:
            self.keys_down.discard(k)
            self._draw_joystick()
            spd, trn = self._current_drive_cmd()
            self._send_packet(CMD_DRIVE, struct.pack("<hh", spd, trn))
            return "break"

    def _current_drive_cmd(self):
        spd = self.joy_y
        trn = self.joy_x
        if "w" in self.keys_down or "up" in self.keys_down:
            spd = 1.0
        elif "s" in self.keys_down or "down" in self.keys_down:
            spd = -1.0
        if "d" in self.keys_down or "right" in self.keys_down:
            trn = 1.0
        elif "a" in self.keys_down or "left" in self.keys_down:
            trn = -1.0
        scale = self.scale_var.get()
        return int(spd * scale), int(trn * scale)

    def _periodic_tx(self) -> None:
        spd, trn = self._current_drive_cmd()
        self.cmd_var.set(f"CMD  SPD:{spd:+5d}  TRN:{trn:+5d}")
        if self.ser and self.ser.is_open:
            self._send_packet(CMD_DRIVE, struct.pack("<hh", spd, trn))
        self.after(100, self._periodic_tx)

    def _send_ctrl(self, action: int, arg: int = 0) -> None:
        self.focus_set()
        self._send_packet(CMD_CAR_CTRL, bytes([action, arg]))

    def _emergency_stop(self) -> None:
        self.joy_x = 0.0
        self.joy_y = 0.0
        self.keys_down.clear()
        self._draw_joystick()
        self._send_ctrl(ACT_STOP)

    def _read_pid(self) -> None:
        self._send_packet(CMD_GET_PID)

    def _write_pid(self) -> None:
        try:
            vals = [float(self.pid_vars[k].get()) for k in PID_KEYS]
        except ValueError:
            messagebox.showerror("Invalid PID", "All PID fields must be valid numbers.")
            return
        self._send_packet(CMD_SET_PID, struct.pack("<7f", *vals))
        self.focus_set()

    def _load_presets_file(self) -> None:
        self.presets = {name: dict(vals) for name, vals in DEFAULT_PRESETS.items()}
        if os.path.exists(PRESET_FILE):
            try:
                with open(PRESET_FILE, "r", encoding="utf-8") as f:
                    loaded = json.load(f)
                if isinstance(loaded, dict):
                    for name, vals in loaded.items():
                        if isinstance(vals, dict) and all(k in vals for k in PID_KEYS):
                            self.presets[name] = {k: float(vals[k]) for k in PID_KEYS}
            except Exception:
                pass
        else:
            self._save_presets_file()
        self._refresh_preset_combo()

    def _save_presets_file(self) -> None:
        try:
            with open(PRESET_FILE, "w", encoding="utf-8") as f:
                json.dump(self.presets, f, indent=2, ensure_ascii=False)
        except Exception as exc:
            messagebox.showerror("Save Error", f"Failed to write {PRESET_FILE}:\n{exc}")

    def _refresh_preset_combo(self, select_name: str = "") -> None:
        names = list(self.presets.keys())
        self.preset_combo["values"] = names
        if select_name and select_name in self.presets:
            self.preset_var.set(select_name)
        elif names and self.preset_var.get() not in self.presets:
            self.preset_var.set(names[0])

    def _load_preset(self) -> None:
        name = self.preset_var.get()
        if name not in self.presets:
            return
        vals = self.presets[name]
        for k in PID_KEYS:
            self.pid_vars[k].set(f"{float(vals[k]):.3f}")
        if self.ser and self.ser.is_open:
            self._write_pid()

    def _save_preset(self) -> None:
        try:
            vals = {k: float(self.pid_vars[k].get()) for k in PID_KEYS}
        except ValueError:
            messagebox.showerror("Invalid PID", "All PID fields must be valid numbers.")
            return
        current = self.preset_var.get() or "MyPreset"
        name = simpledialog.askstring("Save PID Preset", "Preset name:", initialvalue=current, parent=self)
        if not name:
            return
        name = name.strip()
        if not name:
            return
        self.presets[name] = vals
        self._save_presets_file()
        self._refresh_preset_combo(select_name=name)

    def _delete_preset(self) -> None:
        name = self.preset_var.get()
        if not name or name not in self.presets:
            return
        if len(self.presets) <= 1:
            messagebox.showwarning("Cannot Delete", "Keep at least one preset.")
            return
        del self.presets[name]
        self._save_presets_file()
        self._refresh_preset_combo()

    def _on_close(self) -> None:
        self._emergency_stop()
        self._disconnect()
        self.destroy()


if __name__ == "__main__":
    app = BalanceCarGUI()
    app.mainloop()
