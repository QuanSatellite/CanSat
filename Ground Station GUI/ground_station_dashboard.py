#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
==========================================================
        CANSAT GROUND STATION DASHBOARD  (laptop side)
==========================================================

Talks to the ESP32 ground-station firmware over USB serial.

  * Live telemetry dashboard: temperature, pressure, altitude,
    vertical speed, apogee, flight phase, RSSI / SNR, packet loss
  * Sensor analysis: min / max / average table + live plots
  * Automatic CSV logging of every telemetry packet
  * Chat with the other ground station through the CanSat relay
      - text messages
      - photos (compressed, chunked, with acknowledge / re-send)
  * Raw serial log and manual commands

Install:
    pip install pyserial pillow matplotlib

Run:
    python ground_station_dashboard.py
    python ground_station_dashboard.py --demo     (fake telemetry, no hardware)

Protocol used on top of the ESP32 firmware (all ASCII):
    TEXT   : firmware command  "CHAT <text>"
    PHOTO  : "RAW APP|SRC=..|DST=..|TYPE=IMG|SEQ=<id>:<idx>:<total>|DATA=<base64>"
    ACK    : "RAW APP|SRC=..|DST=..|TYPE=IMGACK|SEQ=<id>|DATA=OK"
    NAK    : "RAW APP|SRC=..|DST=..|TYPE=IMGNAK|SEQ=<id>|DATA=<missing,idx,list>"
==========================================================
"""

import base64
import csv
import io
import itertools
import math
import os
import queue
import random
import re
import subprocess
import sys
import threading
import time
from collections import deque
from datetime import datetime

import tkinter as tk
from tkinter import ttk, filedialog, messagebox

try:
    import serial
    import serial.tools.list_ports
    from PIL import Image, ImageOps, ImageTk
    import matplotlib
    matplotlib.use("TkAgg")
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
except ImportError as exc:  # pragma: no cover
    print("Missing package:", exc)
    print("Install with:  pip install pyserial pillow matplotlib")
    sys.exit(1)


# ========================================================
#                      SETTINGS
# ========================================================

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
LOG_DIR = os.path.join(BASE_DIR, "logs")
RX_DIR = os.path.join(BASE_DIR, "received_images")
TX_DIR = os.path.join(BASE_DIR, "sent_images")
for _d in (LOG_DIR, RX_DIR, TX_DIR):
    os.makedirs(_d, exist_ok=True)

BAUD = 115200

# Must match the firmware (used only to estimate airtime / pacing)
LORA_SF = 9
LORA_BW = 125000
LORA_CR = 7          # 4/7
LORA_PREAMBLE = 8

MAX_PACKET = 200           # firmware limit
MAX_TEXT_BYTES = 140       # chat text limit (header takes the rest)
B64_CHUNK = 120            # base64 chars per photo packet (90 bytes of JPEG)
TELEMETRY_PERIOD_S = 5.0   # CanSat telemetry interval (for link status)

NAK_IDLE_S = 20            # receiver: silence before requesting missing chunks
MAX_NAKS = 12              # receiver: give up after this many requests
WAIT_CONFIRM_S = 60        # sender: wait for ACK/NAK before pinging
MAX_PINGS = 4

PRESETS = {
    "Tiny   - 64 px, up to 1 KB":    (64, 1000),
    "Small  - 96 px, up to 2 KB":    (96, 2000),
    "Medium - 128 px, up to 3.5 KB": (128, 3500),
    "Large  - 192 px, up to 6 KB":   (192, 6000),
}

# Theme
BG = "#0e1217"
PANEL = "#161c24"
PANEL2 = "#1d2530"
BORDER = "#2a3441"
FG = "#e8eef5"
MUTED = "#8593a5"
ACCENT = "#4cc2ff"
GOOD = "#3ddc97"
WARN = "#ffb454"
BAD = "#ff6b6b"
PURPLE = "#b794f6"
PINK = "#ff8fab"
ME_BG = "#1f6feb"
PEER_BG = "#2a3544"
FONT = "Segoe UI"

RESAMPLE = getattr(Image, "Resampling", Image)


# ========================================================
#                      HELPERS
# ========================================================

def lora_airtime(payload_len, sf=LORA_SF, bw=LORA_BW, cr=LORA_CR,
                 preamble=LORA_PREAMBLE, crc=True):
    """Time on air (seconds) of one LoRa packet, explicit header."""
    t_sym = (2 ** sf) / bw
    de = 1 if t_sym > 0.016 else 0
    cr_idx = cr - 4
    num = 8 * payload_len - 4 * sf + 28 + (16 if crc else 0)
    den = 4 * (sf - 2 * de)
    n_payload = 8 + max(math.ceil(num / den) * (cr_idx + 4), 0)
    return (preamble + 4.25 + n_payload) * t_sym


def parse_kv(payload):
    """'TEL|A=1|B=2' -> {'A': '1', 'B': '2'}"""
    out = {}
    for part in payload.split("|")[1:]:
        if "=" in part:
            k, v = part.split("=", 1)
            out[k] = v
    return out


def parse_app(payload):
    """Parse APP packet. DATA always takes the remainder of the packet."""
    out = {}
    parts = payload.split("|")
    for i in range(1, len(parts)):
        if "=" not in parts[i]:
            continue
        k, v = parts[i].split("=", 1)
        if k == "DATA":
            out["DATA"] = "|".join([v] + parts[i + 1:])
            break
        out[k] = v
    return out


def clip_bytes(text, limit):
    raw = text.encode("utf-8")
    if len(raw) <= limit:
        return text
    return raw[:limit].decode("utf-8", "ignore")


def fmt_duration(sec):
    sec = int(max(0, sec))
    return f"{sec // 60}:{sec % 60:02d}"


def open_path(path):
    try:
        if sys.platform.startswith("win"):
            os.startfile(path)  # type: ignore[attr-defined]
        elif sys.platform == "darwin":
            subprocess.Popen(["open", path])
        else:
            subprocess.Popen(["xdg-open", path])
    except Exception as exc:
        messagebox.showerror("Open", f"Could not open:\n{path}\n\n{exc}")


def compress_photo(path, max_dim, cap_bytes, gray):
    """Shrink a photo until its JPEG fits into cap_bytes."""
    img = Image.open(path)
    img = ImageOps.exif_transpose(img)
    img = img.convert("L" if gray else "RGB")
    dim = max_dim
    while dim >= 24:
        im = img.copy()
        im.thumbnail((dim, dim), RESAMPLE.LANCZOS)
        for quality in (60, 50, 40, 32, 25, 18, 12, 8):
            buf = io.BytesIO()
            im.save(buf, "JPEG", quality=quality, optimize=True)
            if buf.tell() <= cap_bytes:
                return buf.getvalue(), im.size, quality
        dim = int(dim * 0.8)
    raise ValueError("Could not compress the photo enough.")


# ========================================================
#                 TELEMETRY ANALYSIS
# ========================================================

class Telemetry:
    METRICS = ("temp", "press", "alt", "rssi", "snr")

    def __init__(self):
        self.reset()

    def reset(self):
        self.t0 = None
        self.count = 0
        self.lost = 0
        self.last_seq = None
        self.last_up = None
        self.last_rx = None
        self.series = {k: deque(maxlen=720) for k in ("t",) + self.METRICS}
        self.stats = {k: {"min": None, "max": None, "sum": 0.0, "n": 0, "last": None}
                      for k in self.METRICS}
        self.win = deque(maxlen=3)
        self.vs = 0.0
        self.max_alt = None
        self.max_alt_up = None
        self.liftoff_up = None
        self.landed_up = None
        self.descent_rates = []
        self.phase = "Waiting for data"

    def _stat(self, key, value):
        s = self.stats[key]
        s["last"] = value
        s["min"] = value if s["min"] is None else min(s["min"], value)
        s["max"] = value if s["max"] is None else max(s["max"], value)
        s["sum"] += value
        s["n"] += 1

    def add(self, now, rssi, snr, f):
        seq = int(f["SEQ"])
        up = int(f["UPTIME"])
        temp = float(f["TEMP_C"])
        press_pa = int(f["PRESSURE_PA"])
        alt = float(f["ALT_M"])
        press = press_pa / 100.0

        # CanSat rebooted -> restart sequence tracking
        if self.last_seq is not None and (seq <= self.last_seq or up < (self.last_up or 0)):
            self.last_seq = None
            self.win.clear()
            self.liftoff_up = None
            self.landed_up = None
        if self.last_seq is not None and seq > self.last_seq + 1:
            self.lost += seq - self.last_seq - 1

        self.last_seq = seq
        self.last_up = up
        self.last_rx = now
        self.count += 1
        if self.t0 is None:
            self.t0 = now

        # vertical speed over the last few packets
        self.win.append((up / 1000.0, alt))
        if len(self.win) >= 2 and self.win[-1][0] > self.win[0][0]:
            self.vs = (self.win[-1][1] - self.win[0][1]) / (self.win[-1][0] - self.win[0][0])
        else:
            self.vs = 0.0

        if self.max_alt is None or alt > self.max_alt:
            self.max_alt = alt
            self.max_alt_up = up
        if self.liftoff_up is None and alt > 5:
            self.liftoff_up = up
            self.landed_up = None

        self.phase = self._phase(alt)
        if self.phase == "Landed" and self.landed_up is None and self.liftoff_up is not None:
            self.landed_up = up
        if self.vs < -1.5:
            self.descent_rates.append(self.vs)

        for key, val in (("temp", temp), ("press", press), ("alt", alt),
                         ("rssi", rssi), ("snr", snr)):
            self._stat(key, val)

        t = now - self.t0
        self.series["t"].append(t)
        for key, val in (("temp", temp), ("press", press), ("alt", alt),
                         ("rssi", rssi), ("snr", snr)):
            self.series[key].append(val)

        return {"seq": seq, "uptime_ms": up, "temp": temp, "press": press,
                "press_pa": press_pa, "alt": alt, "rssi": rssi, "snr": snr}

    def _phase(self, alt):
        flown = self.max_alt is not None and self.max_alt > 10
        if abs(self.vs) < 0.7 and alt < 5:
            return "Landed" if flown else "On ground"
        if self.vs > 1.5:
            return "Ascending"
        if self.vs < -15:
            return "Free fall"
        if self.vs < -1.5:
            return "Descending"
        return "Coasting / hovering"

    @property
    def loss_pct(self):
        total = self.count + self.lost
        return (self.lost / total * 100.0) if total else 0.0

    def avg_descent(self):
        if not self.descent_rates:
            return None
        return sum(self.descent_rates) / len(self.descent_rates)

    def flight_time(self):
        if self.liftoff_up is None or self.last_up is None:
            return None
        end = self.landed_up if self.landed_up is not None else self.last_up
        return max(0.0, (end - self.liftoff_up) / 1000.0)


# ========================================================
#                SERIAL LINK + TX WORKER
# ========================================================

class SerialLink:
    """Reads lines from the ESP32 in a background thread."""

    def __init__(self, ui_q):
        self.ui_q = ui_q
        self.ser = None
        self.running = False
        self.wlock = threading.Lock()
        self.tx_event = threading.Event()
        self.tx_ok = False

    @property
    def connected(self):
        return bool(self.ser is not None and self.ser.is_open and self.running)

    def open(self, port, baud=BAUD):
        self.close()
        self.ser = serial.Serial(port, baud, timeout=0.2)
        self.running = True
        threading.Thread(target=self._reader, args=(self.ser,), daemon=True).start()

    def close(self):
        self.running = False
        ser, self.ser = self.ser, None
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass

    def write(self, text):
        with self.wlock:
            self.ser.write((text + "\n").encode("utf-8"))

    def _classify(self, line):
        """Detect the result of an uplink transmission."""
        if line.startswith("UPLINK SUCCESS"):
            self.tx_ok = True
            self.tx_event.set()
        elif line.startswith(("UPLINK FAILED", "Frequency switching failed",
                              "ERROR: Packet too large", "RAW packets must")):
            self.tx_ok = False
            self.tx_event.set()

    def _reader(self, ser):
        buf = b""
        while self.running and self.ser is ser:
            try:
                data = ser.read(ser.in_waiting or 1)
            except Exception as exc:
                if self.running and self.ser is ser:
                    self.running = False
                    self.ui_q.put(("disconnected", str(exc)))
                return
            if not data:
                continue
            buf += data
            if len(buf) > 8192 and b"\n" not in buf:
                buf = b""
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode("utf-8", "replace").strip()
                if line:
                    self._classify(line)
                    self.ui_q.put(("line", line))


class TxItem:
    __slots__ = ("cmd", "pkt_len", "prio", "on_done", "cancel")

    def __init__(self, cmd, pkt_len, prio, on_done, cancel):
        self.cmd = cmd
        self.pkt_len = pkt_len
        self.prio = prio
        self.on_done = on_done
        self.cancel = cancel


class TxWorker(threading.Thread):
    """
    Sends one uplink packet at a time.

    After every packet the CanSat re-transmits it on the downlink and is
    deaf for about one airtime, so we wait airtime + margin before the next.
    """

    def __init__(self, link, ui_q):
        super().__init__(daemon=True)
        self.link = link
        self.ui_q = ui_q
        self.q = queue.PriorityQueue()
        self.counter = itertools.count()

    def submit(self, item):
        self.q.put((item.prio, next(self.counter), item))

    def run(self):
        while True:
            _, _, item = self.q.get()
            if item.cancel and item.cancel():
                continue
            ok = False
            if self.link.connected:
                self.link.tx_event.clear()
                try:
                    self.link.write(item.cmd)
                    got = self.link.tx_event.wait(15)
                    ok = bool(got and self.link.tx_ok)
                except Exception:
                    ok = False
            if item.on_done:
                self.ui_q.put(("call", item.on_done, ok))
            if ok:
                time.sleep(lora_airtime(item.pkt_len) + 0.5)
            else:
                time.sleep(1.0)


# ========================================================
#                       UI PARTS
# ========================================================

class Card(tk.Frame):
    def __init__(self, parent, title, unit=""):
        super().__init__(parent, bg=PANEL, highlightthickness=1,
                         highlightbackground=BORDER, padx=12, pady=8)
        tk.Label(self, text=title, bg=PANEL, fg=MUTED,
                 font=(FONT, 8, "bold"), anchor="w").pack(fill="x")
        self.value = tk.Label(self, text="--", bg=PANEL, fg=FG,
                              font=(FONT, 20, "bold"), anchor="w")
        self.value.pack(fill="x")
        self.unit = tk.Label(self, text=unit, bg=PANEL, fg=MUTED,
                             font=(FONT, 8), anchor="w")
        self.unit.pack(fill="x")

    def set(self, text, color=None, unit=None):
        self.value.config(text=text, fg=color or FG)
        if unit is not None:
            self.unit.config(text=unit)


class TransferView:
    """A photo bubble in the chat (progress bar + thumbnail)."""

    def __init__(self, app, mine, who, title):
        self.app = app
        t = app.chat
        side = "me" if mine else "peer"
        t.configure(state="normal")
        t.insert("end", f"{who} · {datetime.now():%H:%M:%S}\n", f"cap_{side}")

        self.frame = tk.Frame(t, bg=PANEL2, padx=10, pady=8,
                              highlightthickness=1, highlightbackground=BORDER)
        self.title = tk.Label(self.frame, text=title, bg=PANEL2, fg=FG,
                              font=(FONT, 10, "bold"), anchor="w")
        self.title.pack(fill="x")
        self.img_label = None
        self.photo = None
        self.status = tk.Label(self.frame, text="", bg=PANEL2, fg=MUTED,
                               font=(FONT, 9), anchor="w")
        self.status.pack(fill="x", pady=(4, 2))
        self.bar = ttk.Progressbar(self.frame, length=300, maximum=100,
                                   style="Blue.Horizontal.TProgressbar")
        self.bar.pack(fill="x")

        start = t.index("end-1c")
        t.window_create("end", window=self.frame, padx=10, pady=2)
        t.tag_add(f"cap_{side}", start, "end-1c")
        t.insert("end", "\n", f"cap_{side}")
        t.configure(state="disabled")
        t.see("end")

    def set_progress(self, frac, text, color=None):
        self.bar["value"] = max(0.0, min(1.0, frac)) * 100
        self.status.config(text=text, fg=color or MUTED)
        self.app.chat.see("end")

    def set_image(self, pil, path):
        w, h = pil.size
        factor = max(1, int(260 / max(w, h)))
        disp = pil.resize((w * factor, h * factor),
                          RESAMPLE.BICUBIC if factor > 1 else RESAMPLE.LANCZOS)
        self.photo = ImageTk.PhotoImage(disp)
        self.app.img_refs.append(self.photo)
        if self.img_label is None:
            self.img_label = tk.Label(self.frame, image=self.photo, bg=PANEL2,
                                      cursor="hand2")
            self.img_label.pack(before=self.status, pady=(6, 2))
            self.img_label.bind("<Double-Button-1>", lambda e, p=path: open_path(p))
        else:
            self.img_label.config(image=self.photo)
        self.app.chat.see("end")


class ImageTx:
    def __init__(self, img_id, chunks, view, started):
        self.id = img_id
        self.chunks = chunks
        self.total = len(chunks)
        self.view = view
        self.state = "sending"      # sending | waiting | done | failed
        self.sent = set()
        self.queued = set()
        self.fails = {}
        self.pending = 0
        self.rounds = 0
        self.pings = 0
        self.wait_since = 0.0
        self.started = started


class ImageRx:
    def __init__(self, src, img_id, total, view):
        self.src = src
        self.id = img_id
        self.total = total
        self.view = view
        self.chunks = {}
        self.last_rx = time.time()
        self.last_ack = 0.0
        self.naks = 0
        self.done = False
        self.failed = False


# ========================================================
#                      MAIN APPLICATION
# ========================================================

class App(tk.Tk):

    def __init__(self, demo=False):
        super().__init__()
        self.title("CanSat Ground Station")
        self.geometry("1320x820")
        self.minsize(1100, 700)
        self.configure(bg=BG)

        self.demo = demo
        self.ui_q = queue.Queue()
        self.link = SerialLink(self.ui_q)
        self.txw = TxWorker(self.link, self.ui_q)
        self.txw.start()

        self.station = "GS1"
        self.peer = "GS2"
        self.tel = Telemetry()
        self.csv_file = None
        self.csv_writer = None
        self.plot_dirty = False
        self.img_refs = []
        self.tx_images = {}
        self.rx_images = {}
        self._tagc = itertools.count()
        self.ports = {}

        self.setup_style()
        self.build_header()
        self.build_tabs()
        self.refresh_ports()

        self.chat_sys("Connect to the ESP32 ground station to start chatting.")
        self.after(40, self.poll)
        self.after(1000, self.tick)
        self.protocol("WM_DELETE_WINDOW", self.on_close)

        if self.demo:
            self.status_dot.config(text="● DEMO MODE", fg=WARN)
            self.chat_sys("Demo mode: showing simulated telemetry.")
            self._demo_n = 0
            self.after(800, self.demo_step)

    # ----------------------------------------------------
    #  Styling
    # ----------------------------------------------------
    def setup_style(self):
        s = ttk.Style(self)
        s.theme_use("clam")
        s.configure(".", background=BG, foreground=FG, font=(FONT, 10))
        s.configure("TFrame", background=BG)
        s.configure("TLabel", background=BG, foreground=FG)
        s.configure("TButton", background=PANEL2, foreground=FG, borderwidth=0,
                    padding=(12, 6), focusthickness=0)
        s.map("TButton", background=[("active", BORDER), ("disabled", PANEL)],
              foreground=[("disabled", MUTED)])
        s.configure("Accent.TButton", background=ACCENT, foreground="#06121c",
                    font=(FONT, 10, "bold"))
        s.map("Accent.TButton", background=[("active", "#7cd3ff")])
        s.configure("TNotebook", background=BG, borderwidth=0, tabmargins=(12, 8, 12, 0))
        s.configure("TNotebook.Tab", background=PANEL, foreground=MUTED,
                    padding=(18, 8), borderwidth=0)
        s.map("TNotebook.Tab", background=[("selected", PANEL2)],
              foreground=[("selected", FG)])
        s.configure("TCombobox", fieldbackground=PANEL2, background=PANEL2,
                    foreground=FG, arrowcolor=FG, borderwidth=0)
        s.map("TCombobox", fieldbackground=[("readonly", PANEL2)],
              foreground=[("readonly", FG)])
        s.configure("TEntry", fieldbackground=PANEL2, foreground=FG, borderwidth=0,
                    insertcolor=FG, padding=6)
        s.configure("TCheckbutton", background=BG, foreground=FG)
        s.configure("Treeview", background=PANEL2, fieldbackground=PANEL2,
                    foreground=FG, rowheight=28, borderwidth=0)
        s.configure("Treeview.Heading", background=PANEL, foreground=MUTED,
                    font=(FONT, 9, "bold"), borderwidth=0)
        s.map("Treeview", background=[("selected", BORDER)])
        s.configure("Blue.Horizontal.TProgressbar", troughcolor=PANEL,
                    background=ACCENT, borderwidth=0, thickness=8)
        s.configure("Vertical.TScrollbar", background=PANEL2, troughcolor=PANEL,
                    borderwidth=0, arrowcolor=MUTED)
        self.option_add("*TCombobox*Listbox.background", PANEL2)
        self.option_add("*TCombobox*Listbox.foreground", FG)
        self.option_add("*TCombobox*Listbox.selectBackground", ACCENT)
        self.option_add("*TCombobox*Listbox.selectForeground", "#06121c")

    # ----------------------------------------------------
    #  Header (connection bar)
    # ----------------------------------------------------
    def build_header(self):
        bar = tk.Frame(self, bg=PANEL, padx=14, pady=10)
        bar.pack(fill="x")

        tk.Label(bar, text="CANSAT", bg=PANEL, fg=ACCENT,
                 font=(FONT, 15, "bold")).pack(side="left")
        tk.Label(bar, text=" GROUND STATION", bg=PANEL, fg=FG,
                 font=(FONT, 15)).pack(side="left")
        self.id_label = tk.Label(bar, text="", bg=PANEL, fg=MUTED, font=(FONT, 10))
        self.id_label.pack(side="left", padx=18)
        self.update_id_label()

        self.status_dot = tk.Label(bar, text="● DISCONNECTED", bg=PANEL, fg=BAD,
                                   font=(FONT, 10, "bold"))
        self.status_dot.pack(side="right", padx=(14, 0))

        self.btn_connect = ttk.Button(bar, text="Connect", style="Accent.TButton",
                                      command=self.toggle_connect)
        self.btn_connect.pack(side="right", padx=(8, 0))
        ttk.Button(bar, text="⟳", width=3, command=self.refresh_ports).pack(
            side="right", padx=(8, 0))
        self.port_var = tk.StringVar()
        self.port_cb = ttk.Combobox(bar, textvariable=self.port_var, width=42,
                                    state="readonly")
        self.port_cb.pack(side="right")
        tk.Label(bar, text="Serial port", bg=PANEL, fg=MUTED,
                 font=(FONT, 9)).pack(side="right", padx=(0, 8))

    def update_id_label(self):
        self.id_label.config(text=f"Station {self.station}  ⇄  Peer {self.peer}")
        if hasattr(self, "chat_title"):
            self.chat_title.config(text=f"Chat with {self.peer}  (relayed by the CanSat)")

    def refresh_ports(self):
        self.ports = {f"{p.device} - {p.description}": p.device
                      for p in serial.tools.list_ports.comports()}
        self.port_cb["values"] = list(self.ports)
        if self.ports and self.port_var.get() not in self.ports:
            self.port_cb.current(0)

    def toggle_connect(self):
        if self.link.connected:
            self.link.close()
            self.set_connected(False)
            self.chat_sys("Disconnected.")
            return
        label = self.port_var.get()
        if label not in self.ports:
            messagebox.showwarning("Serial port", "Select the ESP32 serial port first.")
            return
        try:
            self.link.open(self.ports[label])
        except Exception as exc:
            messagebox.showerror("Serial port", f"Cannot open {label}\n\n{exc}")
            return
        self.set_connected(True)
        self.chat_sys(f"Connected to {self.ports[label]}.")
        self.after(4000, lambda: self.link.connected and self.send_direct("STATUS"))

    def set_connected(self, on):
        if on:
            self.status_dot.config(text="● CONNECTED", fg=GOOD)
            self.btn_connect.config(text="Disconnect")
        else:
            self.status_dot.config(text="● DISCONNECTED", fg=BAD)
            self.btn_connect.config(text="Connect")

    def send_direct(self, cmd):
        """Write a command without waiting for an uplink result."""
        try:
            self.link.write(cmd)
        except Exception as exc:
            self.log_line(f"[GUI] write failed: {exc}")

    # ----------------------------------------------------
    #  Tabs
    # ----------------------------------------------------
    def build_tabs(self):
        self.nb = ttk.Notebook(self)
        self.nb.pack(fill="both", expand=True)
        self.tab_dash = ttk.Frame(self.nb)
        self.tab_chat = ttk.Frame(self.nb)
        self.tab_log = ttk.Frame(self.nb)
        self.nb.add(self.tab_dash, text="Dashboard")
        self.nb.add(self.tab_chat, text="Chat")
        self.nb.add(self.tab_log, text="Serial log")
        self.build_dashboard(self.tab_dash)
        self.build_chat(self.tab_chat)
        self.build_log(self.tab_log)
        self.nb.bind("<<NotebookTabChanged>>", self.on_tab_changed)

    def on_tab_changed(self, _evt=None):
        idx = self.nb.index("current")
        if idx == 1:
            self.nb.tab(1, text="Chat")
            self.entry.focus_set()
        if idx == 0:
            self.plot_dirty = True

    def notify_chat(self):
        if self.nb.index("current") != 1:
            self.nb.tab(1, text="Chat ●")
        try:
            self.bell()
        except Exception:
            pass

    # ----------------------------------------------------
    #  Dashboard tab
    # ----------------------------------------------------
    def build_dashboard(self, parent):
        top = ttk.Frame(parent)
        top.pack(fill="x", padx=12, pady=(10, 4))
        specs = [
            ("temp", "TEMPERATURE", "°C"),
            ("press", "PRESSURE", "hPa"),
            ("alt", "ALTITUDE", "m above launch"),
            ("vs", "VERTICAL SPEED", "m/s"),
            ("apogee", "APOGEE", "m"),
            ("phase", "FLIGHT PHASE", ""),
            ("rssi", "RSSI", "dBm"),
            ("snr", "SNR", "dB"),
            ("loss", "PACKET LOSS", "% of telemetry"),
            ("pkts", "PACKETS RECEIVED", ""),
            ("uptime", "CANSAT UPTIME", "mm:ss"),
            ("link", "LINK", ""),
        ]
        self.cards = {}
        for i, (key, title, unit) in enumerate(specs):
            card = Card(top, title, unit)
            card.grid(row=i // 6, column=i % 6, sticky="nsew", padx=4, pady=4)
            top.columnconfigure(i % 6, weight=1, uniform="cards")
            self.cards[key] = card

        body = ttk.Frame(parent)
        body.pack(fill="both", expand=True, padx=12, pady=(4, 12))
        body.columnconfigure(0, weight=3)
        body.columnconfigure(1, weight=1, minsize=330)
        body.rowconfigure(0, weight=1)

        # plots
        plot_frame = tk.Frame(body, bg=PANEL, highlightthickness=1,
                              highlightbackground=BORDER)
        plot_frame.grid(row=0, column=0, sticky="nsew", padx=(4, 8), pady=4)
        self.build_plots(plot_frame)

        # analysis
        side = tk.Frame(body, bg=PANEL, highlightthickness=1,
                        highlightbackground=BORDER, padx=12, pady=12)
        side.grid(row=0, column=1, sticky="nsew", pady=4)
        tk.Label(side, text="SENSOR ANALYSIS", bg=PANEL, fg=MUTED,
                 font=(FONT, 9, "bold")).pack(anchor="w")

        cols = ("last", "min", "max", "avg")
        self.tree = ttk.Treeview(side, columns=("metric",) + cols, show="headings",
                                 height=5)
        self.tree.heading("metric", text="Metric")
        self.tree.column("metric", width=105, anchor="w")
        for c in cols:
            self.tree.heading(c, text=c.capitalize())
            self.tree.column(c, width=62, anchor="e")
        self.metric_fmt = {
            "temp": ("Temp °C", "{:.2f}"),
            "press": ("Press hPa", "{:.1f}"),
            "alt": ("Alt m", "{:.1f}"),
            "rssi": ("RSSI dBm", "{:.0f}"),
            "snr": ("SNR dB", "{:.1f}"),
        }
        for key, (name, _) in self.metric_fmt.items():
            self.tree.insert("", "end", iid=key, values=(name, "-", "-", "-", "-"))
        self.tree.pack(fill="x", pady=(8, 12))

        self.summary = {}
        for key, title in (("apogee", "Apogee"),
                           ("apogee_t", "Time of apogee"),
                           ("avg_desc", "Avg descent rate"),
                           ("ftime", "Flight time"),
                           ("lost", "Telemetry lost"),
                           ("logfile", "Log file")):
            row = tk.Frame(side, bg=PANEL)
            row.pack(fill="x", pady=2)
            tk.Label(row, text=title, bg=PANEL, fg=MUTED, font=(FONT, 9)).pack(side="left")
            lab = tk.Label(row, text="-", bg=PANEL, fg=FG, font=(FONT, 10, "bold"),
                           anchor="e", wraplength=190, justify="right")
            lab.pack(side="right")
            self.summary[key] = lab

        btns = tk.Frame(side, bg=PANEL)
        btns.pack(fill="x", pady=(14, 0))
        ttk.Button(btns, text="Reset analysis", command=self.reset_analysis).pack(
            side="left")
        ttk.Button(btns, text="Open logs", command=lambda: open_path(LOG_DIR)).pack(
            side="right")

    def build_plots(self, parent):
        try:
            self.fig = Figure(figsize=(7, 5), dpi=100, facecolor=PANEL,
                              layout="constrained")
        except TypeError:
            self.fig = Figure(figsize=(7, 5), dpi=100, facecolor=PANEL)
            self.fig.set_tight_layout(True)
        self.lines = {}
        self.plot_axes = []
        specs = [("alt", "Altitude (m)", ACCENT),
                 ("temp", "Temperature (°C)", WARN),
                 ("press", "Pressure (hPa)", PURPLE),
                 ("rssi", "RSSI (dBm)  /  SNR (dB)", GOOD)]
        for i, (key, title, color) in enumerate(specs):
            ax = self.fig.add_subplot(2, 2, i + 1)
            self.style_axis(ax)
            ax.set_title(title, color=FG, fontsize=10, loc="left")
            (line,) = ax.plot([], [], color=color, lw=1.8, marker="o", ms=3)
            self.lines[key] = line
            self.plot_axes.append(ax)
            if i >= 2:
                ax.set_xlabel("time (s)", color=MUTED, fontsize=8)
        ax_snr = self.plot_axes[3].twinx()
        self.style_axis(ax_snr)
        ax_snr.grid(False)
        (self.lines["snr"],) = ax_snr.plot([], [], color=PINK, lw=1.5, marker="o", ms=2)
        self.plot_axes.append(ax_snr)

        self.canvas = FigureCanvasTkAgg(self.fig, master=parent)
        self.canvas.get_tk_widget().pack(fill="both", expand=True)

    @staticmethod
    def style_axis(ax):
        ax.set_facecolor(PANEL2)
        ax.tick_params(colors=MUTED, labelsize=8)
        for sp in ax.spines.values():
            sp.set_color(BORDER)
        ax.grid(True, color=BORDER, lw=0.6)
        ax.margins(x=0.02, y=0.15)

    def redraw_plots(self):
        s = self.tel.series
        t = list(s["t"])
        for key in ("alt", "temp", "press", "rssi", "snr"):
            self.lines[key].set_data(t, list(s[key]))
        for ax in self.plot_axes:
            ax.relim()
            ax.autoscale_view()
        self.canvas.draw_idle()

    def reset_analysis(self):
        self.tel.reset()
        for key in self.metric_fmt:
            self.tree.item(key, values=(self.metric_fmt[key][0], "-", "-", "-", "-"))
        for lab in self.summary.values():
            lab.config(text="-")
        for card in self.cards.values():
            card.set("--")
        self.close_csv()
        self.plot_dirty = True

    # ----------------------------------------------------
    #  Chat tab
    # ----------------------------------------------------
    def build_chat(self, parent):
        wrap = ttk.Frame(parent)
        wrap.pack(fill="both", expand=True, padx=12, pady=10)

        self.chat_title = tk.Label(wrap, text="", bg=BG, fg=FG,
                                   font=(FONT, 12, "bold"), anchor="w")
        self.chat_title.pack(fill="x", pady=(0, 6))
        self.update_id_label()

        mid = ttk.Frame(wrap)
        mid.pack(fill="both", expand=True)
        self.chat = tk.Text(mid, bg=PANEL, fg=FG, bd=0, wrap="word",
                            state="disabled", padx=10, pady=10,
                            font=(FONT, 11), cursor="arrow",
                            highlightthickness=1, highlightbackground=BORDER,
                            insertbackground=FG)
        sb = ttk.Scrollbar(mid, command=self.chat.yview)
        self.chat.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        self.chat.pack(side="left", fill="both", expand=True)

        t = self.chat
        t.tag_configure("me", justify="right", background=ME_BG, foreground="#ffffff",
                        lmargin1=170, lmargin2=170, rmargin=14, spacing1=1, spacing3=8)
        t.tag_configure("peer", justify="left", background=PEER_BG, foreground=FG,
                        lmargin1=14, lmargin2=14, rmargin=170, spacing1=1, spacing3=8)
        t.tag_configure("cap_me", justify="right", foreground=MUTED, font=(FONT, 8),
                        lmargin1=170, lmargin2=170, rmargin=14, spacing1=8)
        t.tag_configure("cap_peer", justify="left", foreground=MUTED, font=(FONT, 8),
                        lmargin1=14, lmargin2=14, rmargin=170, spacing1=8)
        t.tag_configure("sys", justify="center", foreground=MUTED,
                        font=(FONT, 9, "italic"), spacing1=6, spacing3=6)

        # photo options
        opts = ttk.Frame(wrap)
        opts.pack(fill="x", pady=(8, 0))
        tk.Label(opts, text="Photo size", bg=BG, fg=MUTED, font=(FONT, 9)).pack(side="left")
        self.preset_var = tk.StringVar(value=list(PRESETS)[1])
        ttk.Combobox(opts, textvariable=self.preset_var, values=list(PRESETS),
                     state="readonly", width=32).pack(side="left", padx=8)
        self.gray_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(opts, text="Grayscale (smaller, faster)",
                        variable=self.gray_var).pack(side="left", padx=8)
        self.queue_lbl = tk.Label(opts, text="", bg=BG, fg=MUTED, font=(FONT, 9))
        self.queue_lbl.pack(side="right")

        # input row
        row = ttk.Frame(wrap)
        row.pack(fill="x", pady=(8, 0))
        self.entry = ttk.Entry(row, font=(FONT, 11))
        self.entry.pack(side="left", fill="x", expand=True, ipady=4)
        self.entry.bind("<Return>", lambda e: self.send_text())
        self.entry.bind("<KeyRelease>", lambda e: self.update_counter())
        self.counter = tk.Label(row, text=f"0/{MAX_TEXT_BYTES}", bg=BG, fg=MUTED,
                                font=(FONT, 9), width=8)
        self.counter.pack(side="left", padx=6)
        ttk.Button(row, text="📷  Photo…", command=self.send_photo).pack(side="left", padx=4)
        ttk.Button(row, text="Send", style="Accent.TButton",
                   command=self.send_text).pack(side="left", padx=(4, 0))

    def update_counter(self):
        n = len(self.entry.get().encode("utf-8"))
        self.counter.config(text=f"{n}/{MAX_TEXT_BYTES}",
                            fg=BAD if n > MAX_TEXT_BYTES else MUTED)

    def chat_sys(self, text):
        t = self.chat
        t.configure(state="normal")
        t.insert("end", text + "\n", "sys")
        t.configure(state="disabled")
        t.see("end")

    def chat_line(self, mine, name, text, meta="", status=None):
        t = self.chat
        body = "me" if mine else "peer"
        cap = f"cap_{body}"
        t.configure(state="normal")
        stamp = datetime.now().strftime("%H:%M:%S")
        t.insert("end", f"{name} · {stamp}{('  ·  ' + meta) if meta else ''}\n", cap)
        t.insert("end", f"  {text}  ", body)
        tag = None
        if status is not None:
            tag = f"st{next(self._tagc)}"
            t.insert("end", f" {status}", (cap, tag))
        t.insert("end", "\n", body)
        t.configure(state="disabled")
        t.see("end")
        return tag

    def chat_status(self, tag, text, color=MUTED):
        if not tag:
            return
        t = self.chat
        rng = t.tag_ranges(tag)
        if not rng:
            return
        start, end = str(rng[0]), str(rng[1])
        t.configure(state="normal")
        t.delete(start, end)
        t.insert(start, f" {text}", ("cap_me", tag))
        t.tag_configure(tag, foreground=color)
        t.configure(state="disabled")

    # ----- sending text -----
    def send_text(self):
        text = self.entry.get().strip()
        if not text:
            return
        if not self.link.connected:
            messagebox.showwarning("Not connected", "Connect to the ground station first.")
            return
        text = clip_bytes(text.replace("|", "/"), MAX_TEXT_BYTES)
        tag = self.chat_line(True, self.station, text, status="⏳")
        self.submit(
            f"CHAT {text}", 46 + len(text.encode("utf-8")), prio=0,
            on_done=lambda ok, tag=tag: self.chat_status(
                tag, "✓ sent to CanSat" if ok else "✗ failed",
                GOOD if ok else BAD))
        self.entry.delete(0, "end")
        self.update_counter()

    def submit(self, cmd, pkt_len, prio=1, on_done=None, cancel=None):
        if not self.link.connected:
            if on_done:
                self.after(10, lambda: on_done(False))
            return
        self.txw.submit(TxItem(cmd, pkt_len, prio, on_done, cancel))

    # ----- sending photos -----
    def send_photo(self):
        if not self.link.connected:
            messagebox.showwarning("Not connected", "Connect to the ground station first.")
            return
        path = filedialog.askopenfilename(
            title="Choose a photo",
            filetypes=[("Images", "*.jpg *.jpeg *.png *.bmp *.gif *.webp"), ("All", "*.*")])
        if not path:
            return
        max_dim, cap = PRESETS[self.preset_var.get()]
        try:
            jpeg, size, quality = compress_photo(path, max_dim, cap, self.gray_var.get())
        except Exception as exc:
            messagebox.showerror("Photo", f"Cannot prepare photo:\n{exc}")
            return

        b64 = base64.b64encode(jpeg).decode("ascii")
        chunks = [b64[i:i + B64_CHUNK] for i in range(0, len(b64), B64_CHUNK)]
        total = len(chunks)
        if total > 999:
            messagebox.showerror("Photo", "Photo is too large for the protocol.")
            return

        img_id = random.randint(1, 999)
        while img_id in self.tx_images:
            img_id = random.randint(1, 999)
        probe = self.img_packet(img_id, total - 1, total, chunks[-1])
        if len(probe) > MAX_PACKET:
            messagebox.showerror("Photo", "Packet would exceed the 200 byte limit "
                                          "(station IDs too long).")
            return

        airtime = lora_airtime(len(probe))
        cycle = 2 * airtime + 0.5
        est_lo = total * cycle
        est_hi = est_lo * 2.2
        info = (f"{size[0]}×{size[1]} px, JPEG quality {quality}\n"
                f"{len(jpeg)} bytes  →  {total} packets\n"
                f"Estimated time: {fmt_duration(est_lo)} – {fmt_duration(est_hi)} (min:sec)")
        if not self.confirm_photo(jpeg, info):
            return

        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        saved = os.path.join(TX_DIR, f"{self.station}_to_{self.peer}_{img_id}_{stamp}.jpg")
        with open(saved, "wb") as fh:
            fh.write(jpeg)

        view = TransferView(self, True, self.station,
                            f"Photo → {self.peer}   ({size[0]}×{size[1]}, "
                            f"{len(jpeg)} B, {total} packets)")
        view.set_image(Image.open(io.BytesIO(jpeg)), saved)
        tx = ImageTx(img_id, chunks, view, time.time())
        self.tx_images[img_id] = tx
        view.set_progress(0.0, "Queued…")
        for idx in range(total):
            self.enqueue_chunk(tx, idx)

    def confirm_photo(self, jpeg, info):
        dlg = tk.Toplevel(self)
        dlg.title("Send photo")
        dlg.configure(bg=PANEL, padx=18, pady=16)
        dlg.transient(self)
        dlg.grab_set()
        pil = Image.open(io.BytesIO(jpeg))
        factor = max(1, int(240 / max(pil.size)))
        disp = pil.resize((pil.width * factor, pil.height * factor), RESAMPLE.BICUBIC)
        photo = ImageTk.PhotoImage(disp)
        lab = tk.Label(dlg, image=photo, bg=PANEL)
        lab.image = photo
        lab.pack()
        tk.Label(dlg, text=info, bg=PANEL, fg=FG, font=(FONT, 10),
                 justify="left").pack(pady=10)
        tk.Label(dlg, text="Photos travel over LoRa (about 1 kbit/s) and the CanSat "
                           "relay, so keep them small.",
                 bg=PANEL, fg=MUTED, font=(FONT, 9), wraplength=300).pack()
        result = {"ok": False}

        def yes():
            result["ok"] = True
            dlg.destroy()

        row = tk.Frame(dlg, bg=PANEL)
        row.pack(pady=(12, 0))
        ttk.Button(row, text="Cancel", command=dlg.destroy).pack(side="left", padx=6)
        ttk.Button(row, text="Send", style="Accent.TButton", command=yes).pack(
            side="left", padx=6)
        self.wait_window(dlg)
        return result["ok"]

    def img_packet(self, img_id, idx, total, b64):
        return (f"APP|SRC={self.station}|DST={self.peer}|TYPE=IMG"
                f"|SEQ={img_id}:{idx}:{total}|DATA={b64}")

    def enqueue_chunk(self, tx, idx, prio=1):
        if idx in tx.queued or tx.state == "done":
            return
        tx.queued.add(idx)
        tx.pending += 1
        if tx.state in ("waiting", "failed"):
            tx.state = "sending"
        pkt = self.img_packet(tx.id, idx, tx.total, tx.chunks[idx])
        self.submit(
            f"RAW {pkt}", len(pkt), prio,
            on_done=lambda ok, tx=tx, idx=idx: self.chunk_done(tx, idx, ok),
            cancel=lambda tx=tx: tx.state == "done")

    def chunk_done(self, tx, idx, ok):
        tx.queued.discard(idx)
        tx.pending -= 1
        if ok:
            tx.sent.add(idx)
        else:
            tx.fails[idx] = tx.fails.get(idx, 0) + 1
            if tx.fails[idx] <= 2 and tx.state != "done":
                self.enqueue_chunk(tx, idx)
        if tx.state == "done":
            return
        tx.view.set_progress(
            len(tx.sent) / tx.total,
            f"Uplink: {len(tx.sent)}/{tx.total} packets sent"
            + (f"  ·  re-send round {tx.rounds}" if tx.rounds else ""))
        if tx.pending <= 0 and tx.state == "sending":
            tx.state = "waiting"
            tx.wait_since = time.time()
            tx.view.set_progress(len(tx.sent) / tx.total,
                                 "All packets sent - waiting for the receiver to confirm…")

    def send_control(self, packet):
        self.submit(f"RAW {packet}", len(packet), prio=0)

    # ----------------------------------------------------
    #  Incoming data
    # ----------------------------------------------------
    def poll(self):
        try:
            for _ in range(300):
                item = self.ui_q.get_nowait()
                kind = item[0]
                if kind == "line":
                    self.handle_line(item[1])
                elif kind == "call":
                    item[1](*item[2:])
                elif kind == "disconnected":
                    self.set_connected(False)
                    self.chat_sys(f"Serial connection lost: {item[1]}")
        except queue.Empty:
            pass
        self.after(40, self.poll)

    def handle_line(self, text):
        self.log_line(text)
        m = re.match(r"^(?:Station ID|Station):\s*(\S+)", text)
        if m:
            self.station = m.group(1)
            self.update_id_label()
        m = re.match(r"^(?:Peer ID|Peer):\s*(\S+)", text)
        if m:
            self.peer = m.group(1)
            self.update_id_label()

        if not text.startswith("RX|"):
            return
        parts = text.split("|", 3)
        if len(parts) < 4:
            return
        try:
            rssi = float(parts[1])
            snr = float(parts[2])
        except ValueError:
            return
        payload = parts[3]
        if payload.startswith("TEL|"):
            self.on_telemetry(rssi, snr, payload)
        elif payload.startswith("APP|"):
            self.on_app(rssi, snr, payload)

    def on_telemetry(self, rssi, snr, payload):
        try:
            row = self.tel.add(time.time(), rssi, snr, parse_kv(payload))
        except (KeyError, ValueError) as exc:
            self.log_line(f"[GUI] bad telemetry packet: {exc}")
            return
        self.update_dashboard(row)
        self.log_csv(row)
        self.plot_dirty = True

    def on_app(self, rssi, snr, payload):
        f = parse_app(payload)
        src = f.get("SRC", "?")
        dst = f.get("DST", "")
        if src == self.station or dst not in (self.station, "ALL"):
            return
        kind = f.get("TYPE", "")
        data = f.get("DATA", "")
        if kind == "CHAT":
            self.chat_line(False, src, data, meta=f"{rssi:.0f} dBm · {snr:.1f} dB")
            self.notify_chat()
        elif kind == "IMG":
            self.on_img_chunk(src, f, rssi, snr)
        elif kind == "IMGACK":
            self.on_img_ack(f)
        elif kind == "IMGNAK":
            self.on_img_nak(f)
        else:
            self.chat_sys(f"Unknown packet type '{kind}' from {src}")

    # ----- photo receiving -----
    def on_img_chunk(self, src, f, rssi, snr):
        try:
            img_id, idx, total = (int(x) for x in f["SEQ"].split(":"))
        except (KeyError, ValueError):
            return
        if not (0 <= idx < total <= 999):
            return
        key = (src, img_id)
        rx = self.rx_images.get(key)
        if rx is None:
            view = TransferView(self, False, src, f"Photo from {src}")
            rx = ImageRx(src, img_id, total, view)
            self.rx_images[key] = rx
            self.notify_chat()
        now = time.time()
        rx.last_rx = now
        if rx.done:
            if now - rx.last_ack > 8:
                self.send_ack(rx)
            return
        rx.chunks[idx] = f.get("DATA", "")
        rx.view.set_progress(len(rx.chunks) / rx.total,
                             f"Receiving… {len(rx.chunks)}/{rx.total} packets  "
                             f"({rssi:.0f} dBm, {snr:.1f} dB)")
        if len(rx.chunks) == rx.total:
            self.finish_rx(rx)

    def finish_rx(self, rx):
        try:
            data = base64.b64decode(
                "".join(rx.chunks[i] for i in range(rx.total)), validate=True)
            pil = Image.open(io.BytesIO(data))
            pil.load()
        except Exception as exc:
            rx.done = True
            rx.view.set_progress(0, f"Photo corrupted ({exc}) - discarded", BAD)
            return
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        path = os.path.join(RX_DIR, f"{rx.src}_{rx.id}_{stamp}.jpg")
        with open(path, "wb") as fh:
            fh.write(data)
        rx.done = True
        rx.view.set_image(pil, path)
        rx.view.set_progress(1.0, f"Received ✓  {len(data)} bytes, {rx.total} packets "
                                  f"(double-click to open)", GOOD)
        self.send_ack(rx)

    def send_ack(self, rx):
        rx.last_ack = time.time()
        self.send_control(f"APP|SRC={self.station}|DST={rx.src}|TYPE=IMGACK"
                          f"|SEQ={rx.id}|DATA=OK")

    def send_nak(self, rx, missing):
        self.send_control(f"APP|SRC={self.station}|DST={rx.src}|TYPE=IMGNAK"
                          f"|SEQ={rx.id}|DATA={','.join(str(i) for i in missing)}")

    # ----- photo sending replies -----
    def on_img_ack(self, f):
        try:
            tx = self.tx_images.get(int(f.get("SEQ", "")))
        except ValueError:
            return
        if tx is None or tx.state == "done":
            return
        tx.state = "done"
        tx.view.set_progress(1.0, f"Delivered ✓  in {fmt_duration(time.time() - tx.started)}",
                             GOOD)
        self.notify_chat()

    def on_img_nak(self, f):
        try:
            tx = self.tx_images.get(int(f.get("SEQ", "")))
        except ValueError:
            return
        if tx is None or tx.state == "done":
            return
        missing = []
        for tok in f.get("DATA", "").split(","):
            tok = tok.strip()
            if tok.isdigit() and int(tok) < tx.total:
                missing.append(int(tok))
        if not missing:
            return
        tx.rounds += 1
        tx.pings = 0
        tx.view.set_progress(
            len(tx.sent) / tx.total,
            f"Receiver is missing {len(missing)} packets - re-sending (round {tx.rounds})…",
            WARN)
        for idx in sorted(missing):
            self.enqueue_chunk(tx, idx)

    # ----------------------------------------------------
    #  Dashboard updates
    # ----------------------------------------------------
    def update_dashboard(self, row):
        tel = self.tel
        c = self.cards
        c["temp"].set(f"{row['temp']:.1f}")
        c["press"].set(f"{row['press']:.1f}")
        c["alt"].set(f"{row['alt']:.1f}")
        vs_col = FG if abs(tel.vs) < 1.5 else (GOOD if tel.vs > 0 else WARN)
        c["vs"].set(f"{tel.vs:+.1f}", vs_col)
        c["apogee"].set(f"{tel.max_alt:.1f}" if tel.max_alt is not None else "--")
        c["phase"].set(tel.phase, ACCENT)
        c["phase"].value.config(font=(FONT, 14, "bold"))
        r = row["rssi"]
        c["rssi"].set(f"{r:.0f}", GOOD if r > -100 else (WARN if r > -115 else BAD))
        s = row["snr"]
        c["snr"].set(f"{s:.1f}", GOOD if s > 0 else (WARN if s > -10 else BAD))
        loss = tel.loss_pct
        c["loss"].set(f"{loss:.0f}", GOOD if loss < 5 else (WARN if loss < 20 else BAD))
        c["pkts"].set(str(tel.count))
        c["uptime"].set(fmt_duration(row["uptime_ms"] / 1000.0))

        for key, (_, fmt) in self.metric_fmt.items():
            st = tel.stats[key]
            if st["n"]:
                self.tree.item(key, values=(
                    self.metric_fmt[key][0], fmt.format(st["last"]),
                    fmt.format(st["min"]), fmt.format(st["max"]),
                    fmt.format(st["sum"] / st["n"])))

        sm = self.summary
        sm["apogee"].config(text=f"{tel.max_alt:.1f} m" if tel.max_alt is not None else "-")
        sm["apogee_t"].config(
            text=fmt_duration(tel.max_alt_up / 1000.0) + " uptime"
            if tel.max_alt_up is not None else "-")
        ad = tel.avg_descent()
        sm["avg_desc"].config(text=f"{ad:.1f} m/s" if ad is not None else "-")
        ft = tel.flight_time()
        sm["ftime"].config(text=fmt_duration(ft) if ft is not None else "-")
        sm["lost"].config(text=f"{tel.lost} of {tel.count + tel.lost}")

    def log_csv(self, row):
        if self.csv_writer is None:
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            path = os.path.join(LOG_DIR, f"telemetry_{self.station}_{stamp}.csv")
            self.csv_file = open(path, "w", newline="", encoding="utf-8")
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow(["pc_time", "rssi_dbm", "snr_db", "seq",
                                      "uptime_ms", "temp_c", "pressure_pa", "alt_m"])
            self.summary["logfile"].config(text=os.path.basename(path))
        self.csv_writer.writerow([datetime.now().isoformat(timespec="seconds"),
                                  row["rssi"], row["snr"], row["seq"],
                                  row["uptime_ms"], row["temp"], row["press_pa"],
                                  row["alt"]])
        self.csv_file.flush()

    def close_csv(self):
        if self.csv_file:
            try:
                self.csv_file.close()
            except Exception:
                pass
        self.csv_file = None
        self.csv_writer = None

    # ----------------------------------------------------
    #  Serial log tab
    # ----------------------------------------------------
    def build_log(self, parent):
        wrap = ttk.Frame(parent)
        wrap.pack(fill="both", expand=True, padx=12, pady=10)
        mid = ttk.Frame(wrap)
        mid.pack(fill="both", expand=True)
        self.log = tk.Text(mid, bg=PANEL, fg="#b7c4d4", bd=0, wrap="none",
                           font=("Consolas", 10), state="disabled",
                           highlightthickness=1, highlightbackground=BORDER)
        sb = ttk.Scrollbar(mid, command=self.log.yview)
        self.log.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        self.log.pack(side="left", fill="both", expand=True)

        row = ttk.Frame(wrap)
        row.pack(fill="x", pady=(8, 0))
        self.cmd_entry = ttk.Entry(row, font=("Consolas", 10))
        self.cmd_entry.pack(side="left", fill="x", expand=True, ipady=3)
        self.cmd_entry.bind("<Return>", lambda e: self.send_manual())
        ttk.Button(row, text="Send command", command=self.send_manual).pack(
            side="left", padx=6)
        ttk.Button(row, text="STATUS",
                   command=lambda: self.send_direct("STATUS")).pack(side="left")
        self.autoscroll = tk.BooleanVar(value=True)
        ttk.Checkbutton(row, text="Auto-scroll", variable=self.autoscroll).pack(
            side="left", padx=10)
        ttk.Button(row, text="Clear", command=self.clear_log).pack(side="left")

    def send_manual(self):
        cmd = self.cmd_entry.get().strip()
        if cmd:
            self.log_line(f">>> {cmd}")
            self.send_direct(cmd)
            self.cmd_entry.delete(0, "end")

    def clear_log(self):
        self.log.configure(state="normal")
        self.log.delete("1.0", "end")
        self.log.configure(state="disabled")

    def log_line(self, text):
        t = self.log
        t.configure(state="normal")
        t.insert("end", f"{datetime.now():%H:%M:%S}  {text}\n")
        lines = int(t.index("end-1c").split(".")[0])
        if lines > 2000:
            t.delete("1.0", f"{lines - 2000}.0")
        t.configure(state="disabled")
        if self.autoscroll.get():
            t.see("end")

    # ----------------------------------------------------
    #  Periodic tasks
    # ----------------------------------------------------
    def tick(self):
        now = time.time()

        # link status
        last = self.tel.last_rx
        if last is None:
            self.cards["link"].set("NO DATA", MUTED)
        else:
            age = now - last
            if age < TELEMETRY_PERIOD_S * 2.5:
                self.cards["link"].set("LIVE", GOOD, f"{age:.0f} s since last packet")
            elif age < 30:
                self.cards["link"].set("WEAK", WARN, f"{age:.0f} s since last packet")
            else:
                self.cards["link"].set("LOST", BAD, f"{age:.0f} s since last packet")

        # TX queue
        n = self.txw.q.qsize()
        self.queue_lbl.config(text=f"TX queue: {n} packet(s)" if n else "")

        # photo receiver: request missing chunks after silence
        for rx in list(self.rx_images.values()):
            if rx.done or rx.failed or now - rx.last_rx < NAK_IDLE_S:
                continue
            if rx.naks >= MAX_NAKS:
                rx.failed = True
                rx.view.set_progress(len(rx.chunks) / rx.total,
                                     f"Incomplete: {len(rx.chunks)}/{rx.total} packets "
                                     f"- gave up", BAD)
                continue
            missing = [i for i in range(rx.total) if i not in rx.chunks][:30]
            rx.naks += 1
            rx.last_rx = now
            self.send_nak(rx, missing)
            rx.view.set_progress(len(rx.chunks) / rx.total,
                                 f"{len(rx.chunks)}/{rx.total} packets - asked sender to "
                                 f"re-send {len(missing)} (attempt {rx.naks})", WARN)

        # photo sender: ping when nobody confirmed
        for tx in list(self.tx_images.values()):
            if tx.state == "waiting" and now - tx.wait_since > WAIT_CONFIRM_S:
                if tx.pings >= MAX_PINGS:
                    tx.state = "failed"
                    tx.view.set_progress(len(tx.sent) / tx.total,
                                         "No confirmation from the receiver - delivery "
                                         "unknown", BAD)
                else:
                    tx.pings += 1
                    tx.view.set_progress(len(tx.sent) / tx.total,
                                         f"Waiting for confirmation… ping {tx.pings}/"
                                         f"{MAX_PINGS}", WARN)
                    self.enqueue_chunk(tx, tx.total - 1)
                    tx.wait_since = now

        # plots
        if self.plot_dirty and self.nb.index("current") == 0:
            self.redraw_plots()
            self.plot_dirty = False

        self.after(1000, self.tick)

    # ----------------------------------------------------
    #  Demo mode (no hardware)
    # ----------------------------------------------------
    def demo_step(self):
        self._demo_n += 1
        n = self._demo_n
        phase = n % 140
        if phase < 15:
            alt = random.uniform(-0.3, 0.3)
        elif phase < 55:
            alt = (phase - 15) / 40.0 * 420.0
        elif phase < 125:
            alt = 420.0 * (1 - (phase - 55) / 70.0)
        else:
            alt = random.uniform(-0.3, 0.3)
        alt = max(alt, 0.0) + random.uniform(-0.4, 0.4)
        press = int(101300 * (1 - alt / 44330.0) ** 5.255)
        temp = 24.0 - 0.0065 * alt + random.uniform(-0.2, 0.2)
        rssi = -88 - alt / 12.0 + random.uniform(-2, 2)
        snr = 9.0 - alt / 60.0 + random.uniform(-1, 1)
        if random.random() > 0.12:
            line = (f"RX|{rssi:.1f}|{snr:.1f}|TEL|ID=CANSAT|SEQ={n}|UPTIME={n * 5000}"
                    f"|TEMP_C={temp:.2f}|PRESSURE_PA={press}|ALT_M={alt:.2f}")
            self.ui_q.put(("line", line))
        self.after(700, self.demo_step)

    # ----------------------------------------------------
    def on_close(self):
        self.link.close()
        self.close_csv()
        self.destroy()


def main():
    app = App(demo="--demo" in sys.argv)
    app.mainloop()


if __name__ == "__main__":
    main()
