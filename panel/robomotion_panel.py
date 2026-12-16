#!/usr/bin/env python3
"""Robomotion – panel sterowania robotem (Tkinter).

Uruchom:  ~/robomotion/.venv/bin/python ~/robomotion/panel/robomotion_panel.py
Wymaga:   pyserial (jest w ~/robomotion/.venv)
"""
import json
import math
import queue
import shutil
import socket
import sys
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, ttk
from tkinter import font as tkfont

try:
    import serial
    from serial.tools import list_ports
except ImportError:  # panel działa też bez pyserial (tylko podgląd)
    serial = None
    list_ports = None

# ---------------------------------------------------------------------------
# Model robota: plik JSON (domyślnie panel/robot.json). Opis formatu w README.
# ---------------------------------------------------------------------------
CONFIG_DIR = Path.home() / ".config" / "robomotion"
BUNDLE_DIR = Path(getattr(sys, "_MEIPASS", Path(__file__).resolve().parent))  # w .exe: spakowane pliki
SETTINGS_FILE = CONFIG_DIR / "ustawienia.json"
FRAMES_FILE = CONFIG_DIR / "klatki.json"


def default_model_file():
    """Ze źródeł: panel/robot.json. W .exe: kopia w folderze użytkownika, żeby dało się ją edytować."""
    if not getattr(sys, "frozen", False):
        return BUNDLE_DIR / "robot.json"
    dst = CONFIG_DIR / "modele"
    if not (dst / "robot.json").exists():
        dst.mkdir(parents=True, exist_ok=True)
        shutil.copy(BUNDLE_DIR / "robot.json", dst / "robot.json")
        if (BUNDLE_DIR / "przyklady").is_dir():
            shutil.copytree(BUNDLE_DIR / "przyklady", dst / "przyklady", dirs_exist_ok=True)
    return dst / "robot.json"

# Paleta i czcionki
BG, PANEL, FIELD, LINE, TEXT, DIM = "#0c0e11", "#13161b", "#0a0c0f", "#262c35", "#c5ccd6", "#69737f"
ACCENT, OK, BAD, WARN = "#3fb6e8", "#4cc38a", "#e5534b", "#d4a72c"
C_BODY, C_LIMB, C_JOINT, C_GRID, C_GRID2 = "#5f6a78", "#aab4c0", "#3fb6e8", "#161a20", "#232932"
MONO = "DejaVu Sans Mono"
F, F_B, F_S, F_H = (MONO, 9), (MONO, 9, "bold"), (MONO, 8), (MONO, 11, "bold")


def pick_fonts(root):
    """Pierwsza dostępna czcionka o stałej szerokości (Linux / Windows / macOS)."""
    global MONO, F, F_B, F_S, F_H
    have = set(tkfont.families(root))
    MONO = next((f for f in ("DejaVu Sans Mono", "Consolas", "Cascadia Mono", "Menlo", "Liberation Mono",
                             "Courier New") if f in have), "Courier")
    F, F_B, F_S, F_H = (MONO, 9), (MONO, 9, "bold"), (MONO, 8), (MONO, 11, "bold")

# ---------------------------------------------------------------------------
# Matematyka 3D
# ---------------------------------------------------------------------------
def rot(axis, a):
    c, s = math.cos(a), math.sin(a)
    if axis == "x":
        return ((1, 0, 0), (0, c, -s), (0, s, c))
    if axis == "y":
        return ((c, 0, s), (0, 1, 0), (-s, 0, c))
    return ((c, -s, 0), (s, c, 0), (0, 0, 1))


def mmul(a, b):
    return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)) for i in range(3))


def mvec(a, v):
    return tuple(sum(a[i][k] * v[k] for k in range(3)) for i in range(3))


def vadd(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


IDENT = ((1, 0, 0), (0, 1, 0), (0, 0, 1))


def box_edges(c, size):
    hx, hy, hz = size[0] / 2, size[1] / 2, size[2] / 2
    pts = [(c[0] + sx * hx, c[1] + sy * hy, c[2] + sz * hz) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
    edges = [(0, 1), (2, 3), (4, 5), (6, 7), (0, 2), (1, 3), (4, 6), (5, 7), (0, 4), (1, 5), (2, 6), (3, 7)]
    return [(pts[a], pts[b]) for a, b in edges]


def load_model(path):
    """Wczytuje i sprawdza model robota z pliku JSON."""
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    seen = set()
    for i, j in enumerate(data.get("joints", [])):
        name = j.get("name")
        if not name:
            raise ValueError(f"staw nr {i + 1}: brak pola \"name\"")
        if name in seen:
            raise ValueError(f"staw {name}: nazwa powtórzona")
        par = j.get("parent")
        if par and par not in seen:
            raise ValueError(f"staw {name}: rodzic \"{par}\" musi być opisany wcześniej w pliku")
        if j.get("axis", "z").lstrip("-") not in ("x", "y", "z"):
            raise ValueError(f"staw {name}: axis musi być x, y, z, -x, -y albo -z")
        seen.add(name)
    data.setdefault("name", Path(path).stem)
    data.setdefault("body", [])
    data.setdefault("joints", [])
    return data


def build_model(model, pose):
    """Rysunek kreskowy: ('line', p1, p2, szer, kolor, staw), ('node', p, staw), ('end', p, staw)."""
    prims = []
    for b in model["body"]:  # nieruchome elementy (tułów, rama)
        if "box" in b:
            for a, c in box_edges(b["box"], b["size"]):
                prims.append(("line", a, c, 1, C_BODY, None))
        elif "line" in b:
            prims.append(("line", tuple(b["line"][0]), tuple(b["line"][1]), 1, C_BODY, None))

    frames = {}  # staw -> (obrót, koniec ogniwa)
    for j in model["joints"]:
        name = j["name"]
        r0, base = frames[j["parent"]] if j.get("parent") else (IDENT, (0, 0, 0))
        p = vadd(base, mvec(r0, j.get("pos", (0, 0, 0))))
        if j.get("yaw"):
            r0 = mmul(r0, rot("y", math.radians(j["yaw"])))
        axis, sign = j.get("axis", "z"), j.get("sign", 1)
        if axis.startswith("-"):
            axis, sign = axis[1:], -sign
        r = mmul(r0, rot(axis, math.radians(pose.get(name, 0.0) * sign)))
        d = j.get("dir", (0, -1, 0))
        n = math.sqrt(sum(c * c for c in d)) or 1.0
        length = j.get("len", 0.5)
        q = vadd(p, mvec(r, tuple(c / n * length for c in d)))
        prims.append(("line", p, q, 3, C_LIMB, name))
        prims.append(("node", p, name))
        tip = j.get("tip")
        if tip == "ball":
            prims.append(("end", q, name))
        elif isinstance(tip, list):
            prims.append(("line", q, vadd(q, mvec(r, tip)), 3, C_LIMB, name))
        frames[name] = (r, q)
    return prims


def model_bounds(model):
    """Środek i promień modelu w pozycji zerowej – do ustawienia kamery."""
    pts = [(0, 0, 0)]
    for pr in build_model(model, {}):
        pts += [pr[1], pr[2]] if pr[0] == "line" else [pr[1]]
    lo = [min(p[i] for p in pts) for i in range(3)]
    hi = [max(p[i] for p in pts) for i in range(3)]
    center = tuple((lo[i] + hi[i]) / 2 for i in range(3))
    radius = max(0.5, max(hi[i] - lo[i] for i in range(3)) / 2)
    return center, radius


class View3D(tk.Canvas):
    """Widok 3D na Canvasie: obrót kamery, zoom, łapanie stawów myszką."""

    def __init__(self, master, app):
        super().__init__(master, bg=BG, highlightthickness=0)
        self.app = app
        self.yaw, self.pitch, self.dist = 0.45, 0.35, 8.0
        self.target = (0, 1.7, 0)
        self.grid_half = 3.0
        self.hits = []  # (x1, y1, x2, y2, staw) na ekranie
        self.drag_joint = None
        self.last = None
        self.bind("<Configure>", lambda e: self.redraw())
        self.bind("<ButtonPress-1>", self.on_press)
        self.bind("<B1-Motion>", self.on_drag)
        self.bind("<ButtonRelease-1>", lambda e: setattr(self, "drag_joint", None))
        self.bind("<MouseWheel>", lambda e: self.zoom(-1 if e.delta > 0 else 1))
        self.bind("<Button-4>", lambda e: self.zoom(-1))
        self.bind("<Button-5>", lambda e: self.zoom(1))

    def fit(self):
        center, radius = model_bounds(self.app.model)
        self.target = center
        self.dist = max(3.0, radius * 4.4)
        self.grid_half = max(1.0, math.ceil(radius * 1.6))
        self.redraw()

    def zoom(self, d):
        self.dist = min(60, max(1, self.dist * (1.1 if d > 0 else 0.9)))
        self.redraw()

    def project(self, p):
        x, y, z = p[0] - self.target[0], p[1] - self.target[1], p[2] - self.target[2]
        cy, sy = math.cos(-self.yaw), math.sin(-self.yaw)
        x, z = cy * x + sy * z, -sy * x + cy * z
        cp, sp = math.cos(-self.pitch), math.sin(-self.pitch)
        y, z = cp * y - sp * z, sp * y + cp * z
        depth = max(0.1, self.dist - z)
        f = min(self.winfo_width(), self.winfo_height()) * 1.2
        return self.winfo_width() / 2 + x * f / depth, self.winfo_height() / 2 - y * f / depth, depth, f / depth

    def line3(self, p1, p2, **kw):
        a, b = self.project(p1), self.project(p2)
        return self.create_line(a[0], a[1], b[0], b[1], **kw), a, b

    def redraw(self):
        self.delete("all")
        w, h = self.winfo_width(), self.winfo_height()
        if w < 10:
            return
        g, step = self.grid_half, self.grid_half / 6
        for i in range(-6, 7):  # siatka podłogi, co druga linia mocniej
            v, col = i * step, (C_GRID2 if i % 2 == 0 else C_GRID)
            self.line3((v, 0, -g), (v, 0, g), fill=col)
            self.line3((-g, 0, v), (g, 0, v), fill=col)
        o = self.project((0, 0, 0))
        for vec, col, lab in (((0.8, 0, 0), "#c8504a", "X"), ((0, 0.8, 0), "#4ca86a", "Y"), ((0, 0, 0.8), "#4f86c6", "Z")):
            e = self.project(vec)
            self.create_line(o[0], o[1], e[0], e[1], fill=col, arrow=tk.LAST, arrowshape=(6, 7, 2))
            self.create_text(e[0] + 5, e[1], text=lab, fill=col, font=F_S, anchor="w")

        sel, pose = self.app.selected, self.app.pose
        self.hits, nodes, ends = [], [], []
        for pr in build_model(self.app.model, pose):
            if pr[0] == "line":
                _, p1, p2, wd, col, joint = pr
                if joint and joint == sel:
                    col, wd = ACCENT, wd + 1
                _, a, b = self.line3(p1, p2, width=wd, fill=col, capstyle=tk.ROUND)
                if joint:
                    self.hits.append((a[0], a[1], b[0], b[1], joint))
            elif pr[0] == "node":
                nodes.append(pr)
            else:
                ends.append(pr)
        for _, p, joint in ends:
            a = self.project(p)
            self.create_oval(a[0] - 4, a[1] - 4, a[0] + 4, a[1] + 4, outline=C_LIMB, fill=BG)
        labels = self.app.show_labels.get()
        for _, p, joint in nodes:
            a, on = self.project(p), joint == sel
            self.create_rectangle(a[0] - 4, a[1] - 4, a[0] + 4, a[1] + 4,
                                  outline=ACCENT if on else C_JOINT, fill=ACCENT if on else BG)
            if labels or on:
                self.create_text(a[0] + 8, a[1] - 6, anchor="sw", font=F_S, fill=ACCENT if on else DIM,
                                 text=f"{joint} {pose.get(joint, 0):+.1f}°")
            self.hits.append((a[0], a[1], a[0], a[1], joint))

        self.create_text(10, 10, anchor="nw", font=F_S, fill=DIM,
                         text=f"MODEL {self.app.model['name']}  ({len(self.app.model['joints'])} st.)   "
                              f"CAM  az {math.degrees(self.yaw):+6.1f}°  el {math.degrees(self.pitch):+5.1f}°  d {self.dist:4.1f}")
        if sel:
            j = self.app.joint(sel)
            rng = f"[{j['min']:+.0f}, {j['max']:+.0f}]  ID {j['id']}" if j else ""
            self.create_text(10, 26, anchor="nw", font=F_S, fill=ACCENT,
                             text=f"SEL  {sel}  {pose.get(sel, 0):+7.1f}°  {rng}")
        self.create_text(10, h - 10, anchor="sw", fill=DIM, font=F_S,
                         text="LMB staw: obrót   LMB tło: kamera   kółko: zoom")

    def pick(self, x, y):
        best, best_d = None, 14.0
        for x1, y1, x2, y2, joint in self.hits:
            dx, dy = x2 - x1, y2 - y1
            t = 0 if dx == dy == 0 else max(0, min(1, ((x - x1) * dx + (y - y1) * dy) / (dx * dx + dy * dy)))
            d = math.hypot(x - (x1 + t * dx), y - (y1 + t * dy))
            if d < best_d:
                best, best_d = joint, d
        return best

    def on_press(self, e):
        self.last = (e.x, e.y)
        self.drag_joint = self.pick(e.x, e.y)
        if self.drag_joint:
            self.app.select_joint(self.drag_joint)

    def on_drag(self, e):
        dx, dy = e.x - self.last[0], e.y - self.last[1]
        self.last = (e.x, e.y)
        if self.drag_joint:
            self.app.set_joint(self.drag_joint, self.app.pose.get(self.drag_joint, 0) + (dx - dy) * 0.5)
        else:
            self.yaw -= dx * 0.01
            self.pitch = max(-0.3, min(1.4, self.pitch + dy * 0.01))
            self.redraw()


# ---------------------------------------------------------------------------
# Połączenie szeregowe
# ---------------------------------------------------------------------------
class SerialLink:
    def __init__(self):
        self.ser = None
        self.lines = queue.Queue()
        self.running = False
        self.tx = self.rx = 0

    @property
    def connected(self):
        return self.ser is not None and self.ser.is_open

    def open(self, port):
        s = serial.Serial()
        s.port, s.baudrate, s.timeout = port, 115200, 0.1
        s.dtr = False  # nie resetuj ESP32 przy otwarciu portu
        s.rts = False
        s.open()
        self.ser, self.running = s, True
        threading.Thread(target=self._reader, daemon=True).start()

    def close(self):
        self.running = False
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None

    def send(self, cmd):
        if self.connected:
            try:
                self.ser.write((cmd + "\n").encode())
                self.tx += 1
            except Exception as e:
                self.lines.put(("err", str(e)))

    def _reader(self):
        buf = b""
        while self.running:
            try:
                data = self.ser.read(512)
            except Exception as e:
                self.lines.put(("err", str(e)))
                break
            if not data:
                continue
            buf += data
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                self.rx += 1
                self.lines.put(("line", line.decode("utf-8", "replace").rstrip("\r")))


class TcpLink(SerialLink):
    """To samo co SerialLink, ale przez WiFi (TCP do sieci, którą tworzy robot)."""

    def __init__(self):
        super().__init__()
        self.sock = None

    @property
    def connected(self):
        return self.sock is not None

    def open(self, host, port):
        s = socket.create_connection((host, port), timeout=4)
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        s.settimeout(0.2)
        self.sock, self.running = s, True
        threading.Thread(target=self._reader, daemon=True).start()

    def close(self):
        self.running = False
        if self.sock:
            try:
                self.sock.close()
            except OSError:
                pass
        self.sock = None

    def send(self, cmd):
        if self.sock:
            try:
                self.sock.sendall((cmd + "\n").encode())
                self.tx += 1
            except OSError as e:
                self.lines.put(("err", str(e)))

    def _reader(self):
        buf = b""
        while self.running:
            try:
                data = self.sock.recv(1024)
            except socket.timeout:
                continue
            except OSError as e:
                if self.running:
                    self.lines.put(("err", str(e)))
                break
            if not data:
                if self.running:
                    self.lines.put(("err", "robot zamknął połączenie WiFi"))
                break
            buf += data
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                self.rx += 1
                self.lines.put(("line", line.decode("utf-8", "replace").rstrip("\r")))


# ---------------------------------------------------------------------------
# Aplikacja
# ---------------------------------------------------------------------------
class App:
    def __init__(self, root):
        self.root = root
        self.usb_link, self.wifi_link = SerialLink(), TcpLink()
        self.link = self.usb_link
        self.settings = self.load_settings()
        self.model_path = Path(self.settings.get("model") or default_model_file())
        if not self.model_path.exists():  # np. ustawienia z innego komputera
            self.model_path = default_model_file()
        self.model = self.read_model(self.model_path) or {"name": "(brak)", "body": [], "joints": []}
        self.joints = self.joints_from_model()
        self.pose = {j["name"]: 0.0 for j in self.joints}
        self.selected = None
        self.dirty, self.send_ms, self.streaming = False, 80, False
        self.add_next_pose = False
        self.frames = self.load_frames()
        self.playback = None
        self._updating = False
        self.last_pose_t = 0.0
        self.bus = None          # wynik skanu: [(id, pozycja), ...] albo None
        self.autoscan = False    # skan po połączeniu
        self.scan_win = None
        self.show_labels = tk.BooleanVar(value=False)

        root.title("Robomotion – panel sterowania")
        root.geometry("1400x880")
        root.configure(bg=BG)
        pick_fonts(root)
        self.setup_style()
        self.build_ui()
        self.build_menu()
        self.view.fit()
        self.rebuild_joint_panel()
        self.refresh_frames()
        self.refresh_ports()

        root.after(30, self.poll_serial)
        root.after(66, self.live_sender)
        root.after(200, self.mirror_poller)
        root.after(250, self.update_statusbar)
        root.protocol("WM_DELETE_WINDOW", self.on_close)

    # ---------- wygląd ----------
    def setup_style(self):
        st = ttk.Style()
        st.theme_use("clam")
        self.root.option_add("*Font", F)
        st.configure(".", background=PANEL, foreground=TEXT, fieldbackground=FIELD, bordercolor=LINE,
                     lightcolor=PANEL, darkcolor=PANEL, troughcolor=FIELD, font=F)
        st.configure("TButton", background="#1a1e25", bordercolor=LINE, padding=(8, 3))
        st.map("TButton", background=[("pressed", "#262c35"), ("active", "#20252d"), ("disabled", PANEL)],
               foreground=[("disabled", "#434a54")], bordercolor=[("active", ACCENT)])
        st.configure("Accent.TButton", foreground=ACCENT, bordercolor=ACCENT)
        st.map("Accent.TButton", background=[("active", "#12303c")])
        st.configure("Rec.TButton", foreground=BAD)
        st.configure("RecOn.TButton", background=BAD, foreground="#ffffff", bordercolor=BAD)
        for wcls in ("TCheckbutton", "TRadiobutton"):
            st.configure(wcls, background=PANEL, indicatorbackground=FIELD, indicatorforeground=ACCENT)
            st.map(wcls, background=[("active", PANEL)], indicatorbackground=[("selected", FIELD)])
        st.configure("TLabel", background=PANEL)
        st.configure("Dim.TLabel", foreground=DIM)
        st.configure("Head.TLabel", foreground=DIM, font=F_B)
        st.configure("Title.TLabel", font=F_H)
        st.configure("TFrame", background=PANEL)
        st.configure("Bar.TFrame", background=FIELD)
        st.configure("Bar.TLabel", background=FIELD, foreground=DIM, font=F_S)
        st.configure("TEntry", fieldbackground=FIELD, insertcolor=TEXT)
        st.configure("TSpinbox", fieldbackground=FIELD, arrowcolor=TEXT, insertcolor=TEXT)
        st.configure("TCombobox", arrowcolor=TEXT, background="#1a1e25")
        st.map("TCombobox", fieldbackground=[("readonly", FIELD)], foreground=[("readonly", TEXT)],
               selectbackground=[("readonly", FIELD)], selectforeground=[("readonly", TEXT)])
        st.configure("TSeparator", background=LINE)
        st.configure("Treeview", background=FIELD, fieldbackground=FIELD, foreground=TEXT, font=F_S,
                     rowheight=20, bordercolor=LINE)
        st.map("Treeview", background=[("selected", "#12303c")], foreground=[("selected", ACCENT)])
        st.configure("Treeview.Heading", background=PANEL, foreground=DIM, font=F_B, relief="flat")
        self.root.option_add("*TCombobox*Listbox.background", FIELD)
        self.root.option_add("*TCombobox*Listbox.foreground", TEXT)

    def build_ui(self):
        r = self.root
        # --- pasek górny ---
        top = ttk.Frame(r, padding=(10, 6))
        top.pack(fill="x")
        ttk.Label(top, text="ROBOMOTION", style="Title.TLabel").pack(side="left")
        ttk.Label(top, text="ctl", style="Dim.TLabel").pack(side="left", padx=(4, 14))
        self.dot = tk.Canvas(top, width=10, height=10, bg=PANEL, highlightthickness=0)
        self.dot_id = self.dot.create_rectangle(1, 1, 9, 9, fill=BAD, outline="")
        self.dot.pack(side="left")
        self.mode = tk.StringVar(value="usb")
        for text, val in (("USB", "usb"), ("TCP/WiFi", "wifi")):
            ttk.Radiobutton(top, text=text, value=val, variable=self.mode,
                            command=self.on_mode).pack(side="left", padx=(8, 0))
        self.usb_box = ttk.Frame(top)
        self.port_var = tk.StringVar()
        self.port_box = ttk.Combobox(self.usb_box, textvariable=self.port_var, width=18, state="readonly")
        self.port_box.pack(side="left", padx=6)
        ttk.Button(self.usb_box, text="↻", width=2, command=self.refresh_ports).pack(side="left")
        self.wifi_box = ttk.Frame(top)
        self.host_var = tk.StringVar(value="192.168.4.1")
        self.tcp_port_var = tk.StringVar(value="23")
        ttk.Entry(self.wifi_box, textvariable=self.host_var, width=14).pack(side="left", padx=(6, 2))
        ttk.Label(self.wifi_box, text=":").pack(side="left")
        ttk.Entry(self.wifi_box, textvariable=self.tcp_port_var, width=5).pack(side="left", padx=(2, 0))
        self.conn_anchor = ttk.Frame(top)
        self.conn_anchor.pack(side="left")
        self.usb_box.pack(side="left", before=self.conn_anchor)
        self.btn_connect = ttk.Button(top, text="POŁĄCZ", style="Accent.TButton", command=self.toggle_connect)
        self.btn_connect.pack(side="left", padx=6)
        self.status = ttk.Label(top, text="offline", style="Dim.TLabel")
        self.status.pack(side="left", padx=6)

        self.live = tk.BooleanVar(value=True)
        self.mirror = tk.BooleanVar(value=False)
        ttk.Button(top, text="ZERO", command=self.all_zero).pack(side="right", padx=2)
        self.btn_scan = ttk.Button(top, text="SKANUJ SERWA", command=self.scan)
        self.btn_scan.pack(side="right", padx=(2, 10))
        ttk.Button(top, text="TORQUE ON", command=self.torque_on).pack(side="right", padx=2)
        ttk.Button(top, text="TORQUE OFF", command=self.torque_off).pack(side="right", padx=2)
        ttk.Separator(top, orient="vertical").pack(side="right", fill="y", padx=8)
        ttk.Checkbutton(top, text="ETYKIETY", variable=self.show_labels,
                        command=lambda: self.view.redraw()).pack(side="right", padx=4)
        ttk.Checkbutton(top, text="ENKODERY", variable=self.mirror).pack(side="right", padx=4)
        ttk.Checkbutton(top, text="LIVE", variable=self.live).pack(side="right", padx=4)

        # --- pasek stanu (na samym dole) ---
        bar = ttk.Frame(r, style="Bar.TFrame", padding=(10, 3))
        bar.pack(side="bottom", fill="x")
        self.sb = {}
        for key in ("link", "traffic", "pose", "info"):
            self.sb[key] = ttk.Label(bar, style="Bar.TLabel")
            self.sb[key].pack(side="left", padx=(0, 24))

        # --- dół: sekwencja + nagrywanie ---
        bottom = ttk.Frame(r, padding=(10, 6))
        bottom.pack(side="bottom", fill="x")
        self.build_timeline(bottom)

        # --- środek ---
        mid = tk.PanedWindow(r, orient="horizontal", bg=LINE, sashwidth=1, bd=0)
        mid.pack(fill="both", expand=True)

        left = ttk.Frame(mid, padding=(10, 8))
        ttk.Label(left, text=f"{'ID':>3}  {'STAW':<10} {'KĄT':>9}  {'ZAKRES':>9}", style="Head.TLabel").pack(anchor="w")
        tk.Frame(left, bg=LINE, height=1).pack(fill="x", pady=(4, 2))
        holder = tk.Canvas(left, bg=PANEL, highlightthickness=0, width=300)
        sb = ttk.Scrollbar(left, orient="vertical", command=holder.yview)
        self.joint_frame = ttk.Frame(holder)
        self.joint_frame.bind("<Configure>", lambda e: holder.configure(scrollregion=holder.bbox("all")))
        holder.create_window((0, 0), window=self.joint_frame, anchor="nw")
        holder.configure(yscrollcommand=sb.set)
        holder.pack(side="left", fill="both", expand=True)
        sb.pack(side="right", fill="y")
        mid.add(left, minsize=330)

        self.view = View3D(mid, self)
        mid.add(self.view, minsize=400, stretch="always")

        right = ttk.Frame(mid, padding=(10, 8))
        ttk.Label(right, text="KONSOLA", style="Head.TLabel").pack(anchor="w")
        tk.Frame(right, bg=LINE, height=1).pack(fill="x", pady=(4, 6))
        entry_row = ttk.Frame(right)
        entry_row.pack(side="bottom", fill="x", pady=(6, 0))
        ttk.Label(entry_row, text=">", foreground=ACCENT).pack(side="left", padx=(0, 4))
        self.cmd = ttk.Entry(entry_row)
        self.cmd.pack(side="left", fill="x", expand=True)
        self.cmd.bind("<Return>", self.send_cmd)
        ttk.Button(entry_row, text="WYŚLIJ", command=self.send_cmd).pack(side="left", padx=(6, 0))
        self.log_box = tk.Text(right, bg=FIELD, fg=TEXT, insertbackground=TEXT, relief="flat",
                               font=F_S, wrap="word", width=46, state="disabled", padx=6, pady=4)
        self.log_box.tag_configure("ts", foreground="#4a525c")
        self.log_box.tag_configure("tx", foreground=ACCENT)
        self.log_box.tag_configure("rx", foreground=TEXT)
        self.log_box.tag_configure("err", foreground=BAD)
        self.log_box.tag_configure("sys", foreground=WARN)
        self.log_box.pack(fill="both", expand=True)
        mid.add(right, minsize=320)

    def section(self, parent, text):
        row = ttk.Frame(parent)
        row.pack(fill="x", pady=(0, 6))
        ttk.Label(row, text=f"{text:<12}", style="Head.TLabel").pack(side="left", padx=(0, 8))
        return row

    def build_timeline(self, parent):
        row = self.section(parent, "SEKWENCJA")
        ttk.Label(row, text="T[ms]", style="Dim.TLabel").pack(side="left")
        self.ms_var = tk.IntVar(value=500)
        ttk.Spinbox(row, from_=0, to=60000, increment=50, width=6,
                    textvariable=self.ms_var).pack(side="left", padx=(4, 10))
        ttk.Button(row, text="+ KLATKA (MODEL)", command=self.add_frame).pack(side="left", padx=2)
        self.btn_add_robot = ttk.Button(row, text="+ KLATKA (ROBOT)", command=self.add_from_robot)
        self.btn_add_robot.pack(side="left", padx=2)
        ttk.Button(row, text="ZASTĄP", command=self.replace_frame).pack(side="left", padx=2)
        ttk.Button(row, text="USUŃ", command=self.delete_frame).pack(side="left", padx=2)
        ttk.Button(row, text="▲", width=2, command=lambda: self.move_frame(-1)).pack(side="left", padx=2)
        ttk.Button(row, text="▼", width=2, command=lambda: self.move_frame(1)).pack(side="left", padx=2)
        ttk.Separator(row, orient="vertical").pack(side="left", fill="y", padx=8)
        ttk.Button(row, text="EKSPORT", command=self.export_dialog).pack(side="left", padx=2)
        ttk.Button(row, text="IMPORT", command=self.import_dialog).pack(side="left", padx=2)
        ttk.Button(row, text="WYCZYŚĆ", command=self.clear_frames).pack(side="left", padx=2)

        row = self.section(parent, "ODTWARZANIE")
        ttk.Button(row, text="PODGLĄD", command=lambda: self.play(False)).pack(side="left", padx=2)
        self.btn_play_robot = ttk.Button(row, text="WYKONAJ NA ROBOCIE", style="Accent.TButton",
                                         command=lambda: self.play(True))
        self.btn_play_robot.pack(side="left", padx=2)
        ttk.Button(row, text="STOP", command=self.stop).pack(side="left", padx=2)
        self.loop = tk.BooleanVar()
        ttk.Checkbutton(row, text="PĘTLA", variable=self.loop).pack(side="left", padx=8)

        rec = self.section(parent, "NAGRYWANIE")
        self.btn_rec = ttk.Button(rec, text="● REC", style="Rec.TButton", command=self.rec_start)
        self.btn_rec.pack(side="left", padx=2)
        self.rec_buttons = [self.btn_rec]
        for text, cmd in (("STOP REC", lambda: self.link.send("record stop")),
                          ("REPLAY", lambda: self.send(f"replay 1 {self.tempo.get()}")),
                          ("REPLAY ∞", lambda: self.send(f"replay 0 {self.tempo.get()}")),
                          ("ZAPISZ FLASH", lambda: self.send("record save"))):
            b = ttk.Button(rec, text=text, command=cmd)
            b.pack(side="left", padx=2)
            self.rec_buttons.append(b)
        ttk.Label(rec, text="TEMPO", style="Dim.TLabel").pack(side="left", padx=(10, 4))
        self.tempo = tk.StringVar(value="1")
        ttk.Combobox(rec, textvariable=self.tempo, values=["0.5", "0.75", "1", "1.5", "2"], width=4,
                     state="readonly").pack(side="left")
        self.rec_sel = tk.BooleanVar()
        ttk.Checkbutton(rec, text="TYLKO WYBRANY STAW", variable=self.rec_sel).pack(side="left", padx=10)
        self.rec_info = ttk.Label(rec, text="", foreground=WARN)
        self.rec_info.pack(side="left", padx=10)

        ttk.Label(parent, text=f"  {'#':>3}  {'T[ms]':>6}  POZA [°]", style="Head.TLabel").pack(anchor="w")
        self.frame_list = tk.Listbox(parent, height=5, bg=FIELD, fg=TEXT, selectbackground="#12303c",
                                     selectforeground=ACCENT, relief="flat", highlightthickness=1,
                                     highlightbackground=LINE, highlightcolor=LINE,
                                     font=F_S, activestyle="none", exportselection=False)
        self.frame_list.pack(fill="x", pady=(2, 0))
        self.frame_list.bind("<<ListboxSelect>>", self.on_frame_select)
        self.update_conn_widgets()

    # ---------- model robota ----------
    def load_settings(self):
        try:
            return json.loads(SETTINGS_FILE.read_text())
        except Exception:
            return {}

    def save_settings(self):
        SETTINGS_FILE.parent.mkdir(parents=True, exist_ok=True)
        SETTINGS_FILE.write_text(json.dumps(self.settings, indent=1))

    def read_model(self, path):
        try:
            return load_model(path)
        except Exception as e:
            messagebox.showerror("Błąd modelu robota", f"{path}\n\n{e}")
            return None

    def joints_from_model(self):
        return [dict(name=j["name"], min=j.get("min", -90), max=j.get("max", 90), id=j.get("id", i + 1),
                     online=False) for i, j in enumerate(self.model["joints"])]

    def build_menu(self):
        m = tk.Menu(self.root, bg=PANEL, fg=TEXT, activebackground="#12303c", activeforeground=ACCENT,
                    relief="flat", bd=0)
        fm = tk.Menu(m, tearoff=0, bg=PANEL, fg=TEXT, activebackground="#12303c", activeforeground=ACCENT)
        fm.add_command(label="Otwórz model robota…", command=self.open_model)
        fm.add_command(label="Przeładuj model", command=lambda: self.set_model(self.model_path))
        fm.add_separator()
        fm.add_command(label="Generuj tabelę stawów do config.h…", command=self.config_dialog)
        fm.add_separator()
        fm.add_command(label="Zakończ", command=self.on_close)
        m.add_cascade(label="Robot", menu=fm)
        self.root.configure(menu=m)

    def open_model(self):
        path = filedialog.askopenfilename(title="Model robota", initialdir=str(self.model_path.parent),
                                          filetypes=[("Model robota", "*.json"), ("Wszystkie", "*")])
        if path:
            self.set_model(Path(path))

    def set_model(self, path):
        model = self.read_model(path)
        if not model:
            return
        self.model, self.model_path = model, Path(path)
        self.settings["model"] = str(self.model_path)
        self.save_settings()
        if not self.link.connected:  # po połączeniu listę stawów i tak przysyła robot
            self.joints = self.joints_from_model()
        for j in self.joints:
            self.pose.setdefault(j["name"], 0.0)
        self.rebuild_joint_panel()
        self.view.fit()
        self.log(f"model: {self.model['name']} ({len(self.model['joints'])} stawów) z {self.model_path}", "sys")

    def config_dialog(self):
        rows = []
        for i, j in enumerate(self.model["joints"]):
            name = '"' + j["name"] + '",'
            rows.append(f"  {{{name:<16}{j.get('id', i + 1):3d},  2048,  +1, {j.get('min', -90):4.0f}, {j.get('max', 90):4.0f}}},")
        text = ("static const JointConfig JOINTS[] = {\n"
                "  // name           id  center dir  min   max\n" + "\n".join(rows) + "\n};\n")
        self.text_dialog("Tabela stawów do config.h",
                         "Zastąp tym tablicę JOINTS w include/config.h i wgraj program. Kierunek (dir) "
                         "i środek (center) ustawisz po kalibracji: `zero all` daje center 2048, a jeśli staw "
                         "kręci się odwrotnie niż na modelu, zmień dir na -1.", text)

    # ---------- skan magistrali ----------
    def scan(self, show=True):
        self.scan_show = show
        self.log("skan magistrali (ID 1-253, ok. 2 s)…", "sys")
        self.link.send("scan")

    def scan_rows(self):
        """Łączy wynik skanu z listą stawów z config.h: (id, pozycja, staw, status)."""
        by_id = {j["id"]: j for j in self.joints}
        found = {i for i, _ in self.bus}
        rows = []
        for i, raw in self.bus:
            j = by_id.get(i)
            rows.append((i, raw, j["name"] if j else "", "OK" if j else "NOWE (brak w config.h)"))
        for j in self.joints:
            if j["id"] not in found:
                rows.append((j["id"], None, j["name"], "NIE ODPOWIADA"))
        return sorted(rows)

    def on_scan_result(self):
        rows = self.scan_rows()
        new = sum(r[3].startswith("NOWE") for r in rows)
        missing = sum(r[3] == "NIE ODPOWIADA" for r in rows)
        self.log(f"na magistrali {len(self.bus)} serw: {len(self.bus) - new} z config.h, {new} nowych, "
                 f"{missing} nie odpowiada", "err" if new or missing else "sys")
        if getattr(self, "scan_show", True) or new or missing:
            self.show_scan_window(rows, new, missing)

    def show_scan_window(self, rows, new, missing):
        if self.scan_win and self.scan_win.winfo_exists():
            self.scan_win.destroy()
        d = self.scan_win = tk.Toplevel(self.root, bg=PANEL)
        d.title("Serwa na magistrali")
        d.geometry("620x420")
        ttk.Label(d, text=f"NA MAGISTRALI {len(self.bus)}   W CONFIG.H {len(self.joints)}   "
                          f"NOWE {new}   NIE ODPOWIADA {missing}", style="Head.TLabel").pack(anchor="w", padx=10, pady=8)
        cols = ("id", "raw", "deg", "joint", "status")
        tv = ttk.Treeview(d, columns=cols, show="headings", height=12)
        for c, title, w, anchor in (("id", "ID", 50, "e"), ("raw", "POZYCJA", 80, "e"), ("deg", "≈KĄT", 70, "e"),
                                    ("joint", "STAW", 140, "w"), ("status", "STATUS", 220, "w")):
            tv.heading(c, text=title, anchor=anchor)
            tv.column(c, width=w, anchor=anchor, stretch=c == "status")
        tv.tag_configure("new", foreground=WARN)
        tv.tag_configure("missing", foreground=BAD)
        for i, raw, name, status in rows:
            deg = "" if raw is None else f"{(raw - 2048) * 360 / 4096:+.1f}"
            tag = "new" if status.startswith("NOWE") else "missing" if status == "NIE ODPOWIADA" else ""
            tv.insert("", "end", values=(i, "" if raw is None else raw, deg, name, status), tags=(tag,))
        tv.pack(fill="both", expand=True, padx=10)
        hint = []
        if new:
            hint.append("NOWE: serwo odpowiada, ale nie ma go w config.h – dodaj je do modelu i wygeneruj config.h.")
        if missing:
            hint.append("NIE ODPOWIADA: sprawdź kabel, zasilanie i ID (dwa serwa z tym samym ID się zagłuszają).")
        if hint:
            ttk.Label(d, text="\n".join(hint), style="Dim.TLabel", wraplength=590).pack(anchor="w", padx=10, pady=(6, 0))
        row = ttk.Frame(d, padding=10)
        row.pack(fill="x")
        ttk.Button(row, text="ZAMKNIJ", command=d.destroy).pack(side="right")
        ttk.Button(row, text="SKANUJ PONOWNIE", command=self.scan).pack(side="right", padx=6)
        if new:
            ttk.Button(row, text="DODAJ NOWE DO MODELU", style="Accent.TButton",
                       command=lambda: self.add_new_to_model(d)).pack(side="right")

    def add_new_to_model(self, win):
        known = {j.get("id") for j in self.model["joints"]} | {j["id"] for j in self.joints}
        new_ids = [i for i, _ in self.bus if i not in known]
        if not new_ids:
            return
        names = {j["name"] for j in self.model["joints"]}
        for k, i in enumerate(new_ids):  # rządek z boku modelu; położenie poprawisz w pliku
            name = f"serwo_{i}"
            while name in names:
                name += "_"
            names.add(name)
            self.model["joints"].append({"name": name, "id": i, "min": -90, "max": 90,
                                         "pos": [-1.5 + 0.6 * k, 0.4, -1.5], "axis": "z", "len": 0.4,
                                         "tip": "ball"})
        self.model_path.write_text(json.dumps(self.model, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
        win.destroy()
        self.set_model(self.model_path)
        messagebox.showinfo(
            "Dodano serwa",
            f"Dopisano {len(new_ids)} serw do {self.model_path.name} jako serwo_<ID>.\n\n"
            "1. Zmień w tym pliku ich nazwy i położenie (pos, parent, axis).\n"
            "2. Robot → Generuj tabelę stawów do config.h, wklej do include/config.h.\n"
            "3. Wgraj program na ESP32 – wtedy będzie można nimi sterować.")

    # ---------- stawy ----------
    def joint(self, name):
        return next((j for j in self.joints if j["name"] == name), None)

    def rebuild_joint_panel(self):
        for w in self.joint_frame.winfo_children():
            w.destroy()
        self.joint_widgets = {}
        for j in self.joints:
            off = self.link.connected and not j["online"]
            box = tk.Frame(self.joint_frame, bg=PANEL, highlightthickness=1, highlightbackground=PANEL)
            box.pack(fill="x", pady=1)
            head = tk.Frame(box, bg=PANEL)
            head.pack(fill="x", padx=4, pady=(3, 0))
            tk.Label(head, text=f"{j['id']:>3}", bg=PANEL, fg=DIM, font=F).pack(side="left")
            name = tk.Label(head, text=f"  {j['name']:<10}", bg=PANEL, fg=BAD if off else TEXT, font=F_B,
                            cursor="hand2")
            name.pack(side="left")
            name.bind("<Button-1>", lambda e, n=j["name"]: self.select_joint(n))
            rng = "OFFLINE" if off else f"{j['min']:+4.0f}..{j['max']:+4.0f}"
            tk.Label(head, text=f"{rng:>11}", bg=PANEL, fg=BAD if off else DIM, font=F_S).pack(side="right")
            val = tk.Label(head, text="", bg=PANEL, fg=ACCENT, font=F)
            val.pack(side="right")
            sc = tk.Scale(box, from_=j["min"], to=j["max"], orient="horizontal", resolution=0.5, showvalue=False,
                          bg=C_BODY, troughcolor=FIELD, highlightthickness=0, sliderrelief="flat",
                          activebackground=ACCENT, bd=0, width=6, sliderlength=10,
                          command=lambda v, n=j["name"]: self.on_scale(n, v))
            sc.pack(fill="x", padx=4, pady=(1, 4))
            sc.bind("<ButtonPress-1>", lambda e, n=j["name"]: self.select_joint(n))
            self.joint_widgets[j["name"]] = (box, val, sc)
        self.refresh_joint_panel()

    def refresh_joint_panel(self):
        self._updating = True
        for n, (box, val, sc) in self.joint_widgets.items():
            v = self.pose.get(n, 0.0)
            sc.set(v)
            val.configure(text=f"{v:+7.1f}")
            on = n == self.selected
            box.configure(highlightbackground=ACCENT if on else PANEL)
            sc.configure(bg=ACCENT if on else C_BODY)
        self._updating = False
        self.view.redraw()

    def on_scale(self, name, v):
        # Tk woła to też po programowym .set() (z opóźnieniem) – ignoruj takie echo.
        if not self._updating and abs(float(v) - self.pose.get(name, 0.0)) >= 0.5:
            self.set_joint(name, float(v))

    def select_joint(self, name):
        self.selected = name
        self.refresh_joint_panel()

    def clamp(self, name, v):
        j = self.joint(name)
        return min(j["max"], max(j["min"], v)) if j else None

    def set_joint(self, name, deg, send=True):
        v = self.clamp(name, deg)
        if v is None:
            return
        self.pose[name] = v
        self.refresh_joint_panel()
        if send:
            self.mark_dirty()

    def set_pose(self, p, send=True, ms=80):
        for k, v in p.items():
            c = self.clamp(k, v)
            if c is not None:
                self.pose[k] = c
        self.refresh_joint_panel()
        if send:
            self.mark_dirty(ms)

    def all_zero(self):
        self.set_pose({j["name"]: 0.0 for j in self.joints}, ms=1200)

    # ---------- port szeregowy ----------
    def refresh_ports(self):
        if not list_ports:
            self.port_box["values"] = ["(brak pyserial)"]
            return
        ports = [p.device for p in list_ports.comports() if "ttyS" not in p.device]
        self.port_box["values"] = ports or ["(brak portu)"]
        if ports and self.port_var.get() not in ports:
            self.port_var.set(ports[0])
        elif not ports:
            self.port_var.set("(brak portu)")

    def on_mode(self):
        if self.link.connected:  # zmiana trybu w trakcie = rozłącz
            self.toggle_connect()
        wifi = self.mode.get() == "wifi"
        (self.usb_box if wifi else self.wifi_box).pack_forget()
        (self.wifi_box if wifi else self.usb_box).pack(side="left", before=self.conn_anchor)
        self.link = self.wifi_link if wifi else self.usb_link

    def toggle_connect(self):
        if self.link.connected:
            self.link.close()
            self.set_status("offline")
            self.update_conn_widgets()
            self.rebuild_joint_panel()
            return
        if self.mode.get() == "wifi":
            self.connect_wifi()
            return
        if serial is None:
            messagebox.showerror("Brak pyserial", "Uruchom panel przez ~/robomotion/.venv/bin/python")
            return
        port = self.port_var.get()
        if not port.startswith("/dev/") and not port.upper().startswith("COM"):
            messagebox.showwarning("Brak portu", "Podłącz ESP32 kablem USB i kliknij ⟳.")
            return
        try:
            self.link.open(port)
        except Exception as e:
            hint = "\n\nNa Manjaro: sudo usermod -aG uucp $USER i zaloguj się ponownie." if "ermission" in str(e) else ""
            messagebox.showerror("Nie udało się połączyć", f"{e}{hint}")
            return
        self.set_status(f"online  {port}")
        self.autoscan, self.bus = True, None
        self.update_conn_widgets()
        self.root.after(300, lambda: self.link.send("joints"))
        self.root.after(2500, lambda: self.link.send("joints"))  # gdyby ESP32 jednak się zrestartował

    def connect_wifi(self):
        host = self.host_var.get().strip()
        try:
            port = int(self.tcp_port_var.get())
        except ValueError:
            port = 23
        self.set_status(f"connect {host}:{port} …")
        self.root.update_idletasks()
        try:
            self.wifi_link.open(host, port)
        except OSError as e:
            self.set_status("offline")
            messagebox.showerror(
                "Nie udało się połączyć przez WiFi",
                f"{e}\n\nPołącz komputer z siecią WiFi robota „Robomotion” (hasło: robot1234) "
                f"i spróbuj ponownie. Adres robota w jego sieci to 192.168.4.1.")
            return
        self.set_status(f"online  {host}:{port}")
        self.autoscan, self.bus = True, None
        self.update_conn_widgets()
        self.root.after(300, lambda: self.link.send("joints"))

    def update_conn_widgets(self):
        on = self.link.connected
        if hasattr(self, "dot"):
            self.dot.itemconfigure(self.dot_id, fill=OK if on else BAD)
            self.btn_connect.configure(text="ROZŁĄCZ" if on else "POŁĄCZ")
        state = "normal" if on else "disabled"
        for b in [self.btn_add_robot, self.btn_play_robot, self.btn_scan] + self.rec_buttons:
            b.configure(state=state)

    def set_status(self, text):
        self.status.configure(text=text)

    def send(self, cmd, quiet=False):
        if not self.link.connected:
            return
        if not quiet:
            self.log(cmd, "tx")
        self.link.send(cmd)

    def send_cmd(self, _e=None):
        c = self.cmd.get().strip()
        if c:
            self.send(c)
        self.cmd.delete(0, "end")

    def log(self, text, kind="rx"):
        now = time.time()
        ts = time.strftime("%H:%M:%S", time.localtime(now)) + f".{int(now * 1000) % 1000:03d} "
        if kind == "rx" and ("BLAD" in text or "Błąd" in text or "Nieznan" in text):
            kind = "err"
        arrow = {"tx": "> ", "rx": "< ", "err": "! ", "sys": "# "}[kind]
        self.log_box.configure(state="normal")
        self.log_box.insert("end", ts, "ts", arrow + text + "\n", kind)
        lines = int(self.log_box.index("end-1c").split(".")[0])
        if lines > 600:
            self.log_box.delete("1.0", f"{lines - 500}.0")
        self.log_box.see("end")
        self.log_box.configure(state="disabled")

    def update_statusbar(self):
        lk = self.link
        if lk.connected:
            where = (f"USB {self.port_var.get()} 115200 8N1" if lk is self.usb_link
                     else f"TCP {self.host_var.get()}:{self.tcp_port_var.get()}")
        else:
            where = "--"
        age = f"{time.monotonic() - self.last_pose_t:5.1f}s" if self.last_pose_t else "   --"
        online = sum(j["online"] for j in self.joints)
        total = sum(f["ms"] for f in self.frames) / 1000
        self.sb["link"].configure(text=f"LINK {where}")
        self.sb["traffic"].configure(text=f"TX {lk.tx:6d}  RX {lk.rx:6d}")
        self.sb["pose"].configure(text=f"POSE age {age}")
        bus = "--" if self.bus is None else str(len(self.bus))
        self.sb["info"].configure(text=f"SERVO {online}/{len(self.joints)}   BUS {bus}   "
                                       f"SEQ {len(self.frames)} kl. / {total:.1f}s")
        self.root.after(250, self.update_statusbar)

    def poll_serial(self):
        try:
            while True:
                kind, line = self.link.lines.get_nowait()
                if kind == "err":
                    self.log("link: " + line, "err")
                    self.link.close()
                    self.set_status("offline (link error)")
                    self.update_conn_widgets()
                else:
                    self.handle_line(line)
        except queue.Empty:
            pass
        self.root.after(30, self.poll_serial)

    @staticmethod
    def parse_pairs(tokens):
        p = {}
        for t in tokens:
            k, _, v = t.partition("=")
            try:
                p[k] = float(v)
            except ValueError:
                pass
        return p

    def handle_line(self, line):
        if line.startswith("@JOINTS"):
            self.joints = []
            for t in line.split()[1:]:
                f = t.split(":")
                jid = int(f[4]) if len(f) > 4 else len(self.joints) + 1
                self.joints.append(dict(name=f[0], min=float(f[1]), max=float(f[2]), id=jid, online=f[3] == "1"))
                self.pose.setdefault(f[0], 0.0)
            online = sum(j["online"] for j in self.joints)
            self.set_status(f"online  {online}/{len(self.joints)} servo")
            self.rebuild_joint_panel()
            self.link.send("getpose")
            if self.autoscan:
                self.autoscan = False
                self.root.after(400, lambda: self.scan(show=False))
            return
        if line.startswith("@SCAN"):
            self.bus = []
            for t in line.split()[1:]:
                i, _, raw = t.partition(":")
                self.bus.append((int(i), int(raw)))
            self.on_scan_result()
            return
        if line.startswith("@POSE"):
            self.last_pose_t = time.monotonic()
            self.set_pose(self.parse_pairs(line.split()[1:]), send=False)
            if self.add_next_pose:
                self.add_next_pose = False
                self.add_frame()
            return
        if line.startswith("Robomotion:"):
            self.root.after(300, lambda: self.link.send("joints"))
        self.handle_rec_line(line)
        self.log(line)

    # ---------- wysyłanie na żywo ----------
    def mark_dirty(self, ms=80):
        self.dirty = True
        self.send_ms = max(self.send_ms, ms)

    def live_sender(self):
        if self.dirty and self.link.connected and (self.streaming or (self.live.get() and not self.mirror.get())):
            self.dirty = False
            parts = [f"{j['name']}={self.pose[j['name']]:.1f}" for j in self.joints if j["online"]]
            if parts:
                self.link.send(f"go {self.send_ms} " + " ".join(parts))
            self.send_ms = 80
        self.root.after(66, self.live_sender)

    def mirror_poller(self):
        if self.link.connected and self.mirror.get() and not self.streaming:
            self.link.send("getpose")
        self.root.after(200, self.mirror_poller)

    def torque_off(self):
        self.mirror.set(True)
        self.send("torque off")

    def torque_on(self):
        self.mirror.set(False)
        self.send("torque on")
        self.root.after(300, lambda: self.link.send("getpose"))

    # ---------- oś czasu ----------
    def load_frames(self):
        try:
            return json.loads(FRAMES_FILE.read_text())
        except Exception:
            return []

    def save_frames(self):
        FRAMES_FILE.parent.mkdir(parents=True, exist_ok=True)
        FRAMES_FILE.write_text(json.dumps(self.frames, indent=1))

    def sel_index(self):
        s = self.frame_list.curselection()
        return s[0] if s else -1

    def refresh_frames(self, playing=-1, select=None):
        cur = self.sel_index() if select is None else select
        self.frame_list.delete(0, "end")
        for i, f in enumerate(self.frames):
            mark = "> " if i == playing else "  "
            desc = "  ".join(f"{k}={v:+.1f}" for k, v in f["pose"].items())
            self.frame_list.insert("end", f"{mark}{i + 1:>3}  {f['ms']:>6}  {desc}")
        if self.frames:
            if 0 <= cur < len(self.frames):
                self.frame_list.selection_set(cur)
                self.frame_list.see(cur)
        else:
            self.frame_list.insert("end", "  (pusta sekwencja: ustaw pozę i kliknij + KLATKA)")

    def current_ms(self):
        try:
            return max(0, min(60000, int(self.ms_var.get())))
        except (tk.TclError, ValueError):
            return 500

    def add_frame(self):
        i = self.sel_index()
        pos = i + 1 if 0 <= i < len(self.frames) else len(self.frames)
        self.frames.insert(pos, {"ms": self.current_ms(), "pose": dict(self.pose)})
        self.save_frames()
        self.refresh_frames(select=pos)

    def add_from_robot(self):
        self.add_next_pose = True
        self.link.send("getpose")

    def replace_frame(self):
        i = self.sel_index()
        if 0 <= i < len(self.frames):
            self.frames[i] = {"ms": self.current_ms(), "pose": dict(self.pose)}
            self.save_frames()
            self.refresh_frames(select=i)

    def delete_frame(self):
        i = self.sel_index()
        if 0 <= i < len(self.frames):
            del self.frames[i]
            self.save_frames()
            self.refresh_frames(select=min(i, len(self.frames) - 1))

    def move_frame(self, d):
        i = self.sel_index()
        t = i + d
        if 0 <= i < len(self.frames) and 0 <= t < len(self.frames):
            self.frames[i], self.frames[t] = self.frames[t], self.frames[i]
            self.save_frames()
            self.refresh_frames(select=t)

    def clear_frames(self):
        if self.frames and messagebox.askyesno("Wyczyść", "Usunąć wszystkie klatki?"):
            self.frames = []
            self.save_frames()
            self.refresh_frames()

    def on_frame_select(self, _e=None):
        i = self.sel_index()
        if self.playback or not (0 <= i < len(self.frames)):
            return
        f = self.frames[i]
        self.ms_var.set(f["ms"])
        self.set_pose(f["pose"], ms=800)  # wolno, żeby robot nie szarpnął

    # Odtwarzanie: łagodna interpolacja jak w ESP32; opcjonalnie strumień do robota
    def play(self, to_robot):
        if not self.frames:
            return
        if to_robot:
            self.mirror.set(False)
        self.streaming = to_robot
        self.playback = {"i": -1, "to_robot": to_robot}
        self.next_segment()
        self.play_tick()

    def next_segment(self):
        pb = self.playback
        pb["i"] += 1
        if pb["i"] >= len(self.frames):
            if not self.loop.get():
                self.stop(send_stop=False)
                return False
            pb["i"] = 0
        f = self.frames[pb["i"]]
        pb["from"] = dict(self.pose)
        pb["to"] = {**self.pose, **f["pose"]}
        pb["ms"] = f["ms"]
        pb["t0"] = time.monotonic()
        self.refresh_frames(playing=pb["i"], select=pb["i"])
        return True

    def play_tick(self):
        pb = self.playback
        if not pb:
            return
        t = 1.0 if pb["ms"] == 0 else min(1.0, (time.monotonic() - pb["t0"]) * 1000 / pb["ms"])
        e = 0.5 - 0.5 * math.cos(math.pi * t)
        self.set_pose({k: pb["from"].get(k, 0) + (v - pb["from"].get(k, 0)) * e for k, v in pb["to"].items()},
                      send=pb["to_robot"])
        if t >= 1.0 and not self.next_segment():
            return
        self.root.after(20, self.play_tick)

    def stop(self, send_stop=True):
        self.playback = None
        self.streaming = False
        self.refresh_frames()
        if send_stop:
            self.send("stop", quiet=True)

    # ---------- eksport / import ----------
    def frames_to_text(self):
        return "\n".join(f"{f['ms']}  " + " ".join(f"{k}={v:.1f}" for k, v in f["pose"].items())
                         for f in self.frames)

    def text_dialog(self, title, info, text, on_ok=None):
        d = tk.Toplevel(self.root, bg=PANEL)
        d.title(title)
        d.geometry("720x420")
        ttk.Label(d, text=info, style="Dim.TLabel", wraplength=680).pack(anchor="w", padx=10, pady=8)
        t = tk.Text(d, bg=FIELD, fg=TEXT, insertbackground=TEXT, font=F_S, relief="flat")
        t.insert("1.0", text)
        t.pack(fill="both", expand=True, padx=10)
        row = ttk.Frame(d, padding=10)
        row.pack(fill="x")

        def copy():
            self.root.clipboard_clear()
            self.root.clipboard_append(t.get("1.0", "end-1c"))

        def ok():
            if on_ok:
                on_ok(t.get("1.0", "end-1c"))
            d.destroy()

        ttk.Button(row, text="Zamknij", command=d.destroy).pack(side="right")
        ttk.Button(row, text="OK", style="Accent.TButton", command=ok).pack(side="right", padx=6)
        ttk.Button(row, text="Kopiuj", command=copy).pack(side="right")

    def export_dialog(self):
        self.text_dialog("Eksport tańca",
                         'Wklej ten tekst do src/moves.h jako nowy ruch, np. {"moj_taniec", R"( ... )"}, '
                         "i wgraj program. Robot zatańczy wtedy sam, bez komputera.",
                         self.frames_to_text())

    def import_dialog(self):
        def do_import(text):
            out, cur = [], dict(self.pose)
            for line in text.replace(";", "\n").splitlines():
                line = line.split("#")[0].strip()
                if not line or not line[0].isdigit():
                    continue
                ms, *rest = line.split()
                p = self.parse_pairs(rest)
                if "*" in p:
                    v = p.pop("*")
                    cur.update({j["name"]: v for j in self.joints})
                cur.update(p)
                out.append({"ms": int(ms), "pose": dict(cur)})
            if out:
                self.frames = out
                self.save_frames()
                self.refresh_frames()

        self.text_dialog("Import tańca", "Wklej ruch z src/moves.h albo wynik komendy „rec show”.", "", do_import)

    # ---------- nagrywanie ręką (próbkuje ESP32) ----------
    def rec_start(self):
        self.live.set(False)
        if self.rec_sel.get() and self.selected:
            self.send(f"record 25 {self.selected}")
        else:
            self.send("record 25")

    def handle_rec_line(self, line):
        info = self.rec_info.configure
        s = line.strip()
        if line.startswith("Nagrywanie"):
            info(text="ODLICZANIE")
            self.mirror.set(True)
        elif s.endswith("...") and s[:-3].isdigit():
            info(text=f"START ZA {s[:-3]} s")
        elif line.startswith("● NAGRYWAM"):
            info(text="● REC  (prowadź robota ręką)")
            self.btn_rec.configure(style="RecOn.TButton")
        elif line.startswith("■ Koniec nagrania"):
            self.btn_rec.configure(style="Rec.TButton")
            secs = next((w for w in line.split() if w.replace(".", "").isdigit() and "." in w), "")
            info(text=f"NAGRANO {secs} s")
        elif line.startswith("▶ Odtwarzam"):
            info(text="REPLAY")
            self.mirror.set(True)
        elif line.startswith("■ Koniec odtwarzania") or line.startswith("■ Zatrzymano"):
            self.btn_rec.configure(style="Rec.TButton")
            info(text="IDLE")
            if line.startswith("■ Koniec odtwarzania"):
                self.mirror.set(False)
                self.link.send("getpose")
        elif line.startswith("Nagranie zapisane"):
            info(text="ZAPISANO W FLASH")
        elif line.startswith("Wczytano nagranie"):
            info(text=line)

    def on_close(self):
        self.usb_link.close()
        self.wifi_link.close()
        self.root.destroy()


def main():
    root = tk.Tk()
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
