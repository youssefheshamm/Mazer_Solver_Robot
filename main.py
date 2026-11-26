#!/usr/bin/env python3
"""
maze_viewer.py - live map viewer for the ECNG 4504 maze robot (Phase 1)

Draws the maze graph while the robot discovers it, from the '@' telemetry lines that
MazeRobot_Phase1.ino prints on the USB serial port (115200 baud):

    @C                               map cleared
    @N,id,x,y,exits,flags,visits     node (x,y in mm, NORTH = up; exits bit mask N=1 E=2 S=4 W=8)
    @E,a,dir,b,len                   edge: exit dir (0..3 = N,E,S,W) of node a leads to node b
    @T,from,dir,expected             edge the robot is driving now (expected -1 = new edge)
    @R,n0,D,n1,D,...,nk              shortest route (nodes and the exit letter taken at each)
    @P,ms,x,y,heading,motion,mission,sensors   robot pose 10x per second
    @F,reason                        fault
All other lines (the normal robot log) appear in the log panel.

Setup (once):   pip install pyserial
Run:            python maze_viewer.py                 (choose the port, press Connect)
                python maze_viewer.py --port COM5     (Windows)  /dev/ttyACM0 (Linux)  /dev/cu.usbmodem* (Mac)
Replay a run:   python maze_viewer.py --replay logs/run_20261119_221500.txt
Every live session is saved to logs/run_<date>_<time>.txt next to this file (for your report).

Close the Arduino IDE Serial Monitor first: only one program can open the port at a time.

BLE (ESP32 bridge, see ESP32_BLE_Bridge.ino) - no cable, no pairing, no COM port:
    pip install bleak
    python maze_viewer.py --port BLE          (or pick "BLE (MazeRobot - ESP32 bridge)" in the port list)
It scans up to 15 s for a BLE device named MazeRobot, connects, and works like the USB link. Only one program
can be connected to the ESP32 at a time (close any phone BLE app first).

Classic Bluetooth (HC-05 on the robot, see HC05_AT_Setup.ino): pair the HC-05 with this computer first (PIN 1234).
It then appears as an ordinary serial port and is chosen exactly like the USB one:
    Windows  "Standard Serial over Bluetooth link (COMx)": use the OUTGOING port (Settings > More Bluetooth
             settings > COM Ports); the "incoming" one will not open
    Linux    sudo rfcomm bind 0 <HC-05 MAC>   -> /dev/rfcomm0
    Mac      /dev/cu.HC-05...
Over Bluetooth the Mega does not reset when the viewer connects (no DTR line), so the map request goes out
sooner, and the status line warns if no data arrives for 3 s (the robot sends a '@P' pose line 10x per second).
"""
import argparse
import datetime
import math
import os
import queue
import sys
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

try:
    import serial
    import serial.tools.list_ports
except ImportError:          # the replay mode still works without pyserial
    serial = None
try:
    import bleak
# BLE mode (ESP32 bridge) needs:  pip install bleak
except ImportError:
    bleak = None

DIRS = "NESW"
DX, DY = (0, 1, 0, -1), (1, 0, -1, 0)
MOTIONS = ["IDLE", "SENSOR_MONITOR", "LEAVE_START", "FOLLOW_LINE", "APPROACH_NODE",
           # same order as Robot::Motion in the sketch
           "TURNING", "WAIT_SOLVE", "STOPPED"]
MISSIONS = ["NONE", "EXPLORING", "BACKTRACKING",
            "RETURNING", "SOLVING", "DONE", "FAULT"]
NF_CIRCLE, NF_START, NF_FINISH, NF_DEAD_END = 1, 2, 4, 8
CIRCLE_RADIUS_MM = 100
# start / finish marker radius on screen: a small fixed size (was the real 100 mm, to scale)
CIRCLE_DRAW_PX = 12
# the view never shows less than this many mm across (was 800): the first small moves fill the screen
MIN_SPAN_MM = 250
MARGIN_MM = 60                     # empty border around the map, in mm (was 150)
TRAIL_STEP_MM = 2                  # a trail point every 2 mm moved (was 5)
# drawn track width limit so a zoomed-in map does not turn into blobs
MAX_LINE_PX = 16
# --- map cleanup (drawing only; the robot's data and the saved logs are never changed) ---
# Two parallel lines closer than this are one line: the robot's odometry drifted, the reading is wrong.
PARALLEL_MERGE_MM = 30             # (was 60) about one track width: closer than this they overlap anyway
CROSSING_MARGIN_MM = 20            # a crossing this close to the end of a line is an ordinary junction
NODE_MERGE_MM = 25                 # (was 40) nodes that land this close together are drawn as one node
# connected but silent this long = link down / robot off
NO_DATA_WARN_S = 3.0
# advertised name of the ESP32 bridge
BLE_NAME = "MazeRobot"
# Nordic UART service (what the bridge exposes)
NUS_SERVICE = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
NUS_RX = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"         # PC -> robot (write)
NUS_TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"         # robot -> PC (notify)


def port_device(text):
    """'COM7  (Standard Serial over Bluetooth link (COM7))' -> 'COM7'. A bare port name passes through."""
    return text.split("  (")[0].strip()


def looks_bluetooth(text):
    """True for the usual names of a paired HC-05 serial port on Windows / Linux / Mac."""
    t = (text or "").lower()
    return any(k in t for k in ("bluetooth", "rfcomm", "hc-05", "hc05"))


def is_ble(text):
    """The port-list entry 'BLE  (MazeRobot - ESP32 bridge)' (or just --port BLE) selects the BLE link."""
    return port_device(text).upper() == "BLE"


class BleLink:
    """Looks like a serial port to the viewer (write / close) but talks BLE to the ESP32 bridge
    (Nordic UART service). It runs its own asyncio loop in a thread and feeds the viewer's queue:
        ("ble_up", name)  connected      ("line", text)  one line from the robot      ("error", text)  failure"""

    def __init__(self, name, rx_queue):
        self.name, self.q = name, rx_queue
        self.loop = self.client = self.stop = None
        self.closing = False
        self.buf = b""
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        import asyncio
        try:
            asyncio.run(self._main())
        except Exception as ex:
            if not self.closing:
                self.q.put(("error", f"BLE: {ex}"))

    async def _main(self):
        import asyncio
        self.loop = asyncio.get_running_loop()
        self.stop = asyncio.Event()
        want = self.name.lower()

        def match(dev, adv):
            names = (dev.name or "", getattr(adv, "local_name", None) or "")
            return any(n.lower() == want for n in names) or \
                NUS_SERVICE in [u.lower() for u in (
                    getattr(adv, "service_uuids", None) or [])]

        dev = await bleak.BleakScanner.find_device_by_filter(match, timeout=15)
        if self.closing:
            return
        if dev is None:
            raise RuntimeError(f"no BLE device named '{self.name}' found - is the ESP32 powered, "
                               f"and is no other program (phone app?) connected to it?")

        def lost(_client):
            if not self.closing:
                self.q.put(("error", "BLE link lost"))
            self.loop.call_soon_threadsafe(self.stop.set)

        async with bleak.BleakClient(dev, disconnected_callback=lost) as client:
            self.client = client
            await client.start_notify(NUS_TX, self._on_data)
            self.q.put(("ble_up", dev.name or self.name))
            await self.stop.wait()

    def _on_data(self, _sender, data):
        self.buf += bytes(data)
        *lines, self.buf = self.buf.split(b"\n")
        for raw in lines:
            self.q.put(
                ("line", raw.decode("ascii", errors="replace").rstrip("\r")))

    def write(self, data):
        if not (self.loop and self.client and self.client.is_connected):
            raise IOError("BLE not connected yet")
        import asyncio
        asyncio.run_coroutine_threadsafe(self._write(bytes(data)), self.loop)
        return len(data)

    async def _write(self, data):
        try:
            await self.client.write_gatt_char(NUS_RX, data, response=False)
        except Exception as ex:
            if not self.closing:
                self.q.put(("error", f"BLE write failed: {ex}"))

    def close(self):
        self.closing = True
        if self.loop and self.stop:
            self.loop.call_soon_threadsafe(self.stop.set)


# ================================================================================ cleanup ==
def _snap_axis(m, key, parity):
    """Snapped coordinate (key = 'x' or 'y') for every node that has an edge along that axis.
    parity 0 = vertical edges (N/S, they all share one x), 1 = horizontal edges (E/W, one y).
      1) nodes joined by such edges are one straight line -> one common coordinate (their mean)
      2) lines whose coordinates are within PARALLEL_MERGE_MM of each other are the same line"""
    parent = {}

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    for (a, d), (b, _ln) in m.edges.items():
        if d % 2 == parity and a in m.nodes and b in m.nodes:
            parent.setdefault(a, a)
            parent.setdefault(b, b)
            parent[find(a)] = find(b)
    comps = {}
    for i in parent:
        comps.setdefault(find(i), []).append(i)
    mean = {r: sum(m.nodes[i][key] for i in ids) / len(ids) for r, ids in comps.items()}
    out, group = {}, []

    def flush():
        if group:
            rep = sum(mean[r] for r in group) / len(group)
            for r in group:
                for i in comps[r]:
                    out[i] = rep
    for r in sorted(mean, key=mean.get):
        if group and mean[r] - mean[group[0]] > PARALLEL_MERGE_MM:
            flush()
            group = []
        group.append(r)
    flush()
    return out


def layout_map(m):
    """Cleaned geometry for drawing. Returns (pos, crossings, segs):
       pos       {node id: (x, y)}  parallel lines merged, straight edges exactly vertical / horizontal
       crossings [(x, y)]           a horizontal and a vertical edge cross with no node there
       segs      [(x0, y0, x1, y1)] the cleaned edges (used to keep the robot arrow on the track)"""
    sx, sy = _snap_axis(m, "x", 0), _snap_axis(m, "y", 1)
    pos = {i: (sx.get(i, n["x"]), sy.get(i, n["y"])) for i, n in m.nodes.items()}
    segs, vert, horiz = [], [], []
    for (a, d), (b, _ln) in m.edges.items():
        if a < b and a in pos and b in pos:
            (ax, ay), (bx, by) = pos[a], pos[b]
            segs.append((ax, ay, bx, by))
            if d % 2 == 0:
                vert.append((a, b, ax, min(ay, by), max(ay, by)))
            else:
                horiz.append((a, b, ay, min(ax, bx), max(ax, bx)))
    crossings = []
    mg = CROSSING_MARGIN_MM
    for a1, b1, y, x0, x1 in horiz:
        for a2, b2, x, y0, y1 in vert:
            if a1 in (a2, b2) or b1 in (a2, b2):      # they share a node: that is a normal junction
                continue
            if x0 + mg < x < x1 - mg and y0 + mg < y < y1 - mg:
                if all(math.hypot(x - px, y - py) > NODE_MERGE_MM
                       for px, py in list(pos.values()) + crossings):
                    crossings.append((x, y))
    return pos, crossings, segs


def snap_to_track(segs, x, y, tol=PARALLEL_MERGE_MM):
    """The nearest point on the cleaned track if it is within tol, else the point itself."""
    best, bd = (x, y), tol
    for x0, y0, x1, y1 in segs:
        dx, dy = x1 - x0, y1 - y0
        L2 = dx * dx + dy * dy
        t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((x - x0) * dx + (y - y0) * dy) / L2))
        px, py = x0 + t * dx, y0 + t * dy
        d = math.hypot(x - px, y - py)
        if d < bd:
            best, bd = (px, py), d
    return best


# =============================================================================== model ==
class MazeModel:
    """Everything the robot has told us, rebuilt from the telemetry lines."""

    def __init__(self):
        self.reset()
        self.pose = None              # (ms, x, y, heading letter)
        self.motion = self.mission = None
        self.sensors = "....."

    def reset(self):
        self.nodes = {}               # id -> dict(x, y, exits, flags, visits)
        self.edges = {}               # (node, dir) -> (other node, length mm)
        self.route = []               # [(node, dir letter or None), ...]
        self.travel = None            # (from, dir, expected or -1)
        self.trail = []               # [(x, y)]
        self.fault = None

    def feed(self, line):
        """Returns 'map' if something to draw changed, 'text' for an ordinary log line, None otherwise."""
        line = line.strip()
        if not line:
            return None
        if not line.startswith("@"):
            return "text"
        p = line[1:].split(",")
        try:
            k = p[0]
            if k == "C":
                self.reset()
            elif k == "N":
                i, x, y, ex, fl, vi = (int(v) for v in p[1:7])
                self.nodes[i] = dict(x=x, y=y, exits=ex, flags=fl, visits=vi)
            elif k == "E":
                a, d, b, ln = (int(v) for v in p[1:5])
                self.edges[(a, d)] = (b, ln)
                self.edges[(b, (d + 2) % 4)] = (a, ln)
            elif k == "T":
                self.travel = (int(p[1]), int(p[2]), int(p[3]))
            elif k == "R":
                vals = p[1:]
                self.route = [(int(vals[i]), vals[i + 1] if i + 1 < len(vals) else None)
                              for i in range(0, len(vals), 2)]
            elif k == "P":
                ms, x, y = int(p[1]), int(p[2]), int(p[3])
                h, mo, mi, bits = p[4], int(p[5]), int(p[6]), p[7]
                if len(h) != 1 or h not in DIRS or len(bits) != 5:
                    return None
                self.pose = (ms, x, y, h)
                self.motion = MOTIONS[mo] if mo < len(MOTIONS) else str(mo)
                self.mission = MISSIONS[mi] if mi < len(MISSIONS) else str(mi)
                self.sensors = bits
                if self.mission not in ("NONE", "DONE", "FAULT"):
                    if not self.trail or math.hypot(x - self.trail[-1][0], y - self.trail[-1][1]) > TRAIL_STEP_MM:
                        self.trail.append((x, y))
                        if len(self.trail) > 5000:
                            del self.trail[:1000]
            elif k == "F":
                self.fault = ",".join(p[1:])
            else:
                return None
        except (ValueError, IndexError):
            # a garbled line (two lines mixed on the wire): skip it
            return None
        return "map"

    # ---- derived facts for the status panel ----
    def unexplored(self):
        return [(i, d) for i, n in self.nodes.items() for d in range(4)
                if n["exits"] & (1 << d) and (i, d) not in self.edges]

    def edge_count(self):
        return len(self.edges) // 2

    def finish(self):
        return next((i for i, n in self.nodes.items() if n["flags"] & NF_FINISH), None)


def self_test(path):
    """python maze_viewer.py --selftest LOG : parse a log without opening a window."""
    m = MazeModel()
    with open(path, errors="replace") as f:
        for line in f:
            m.feed(line)
    print(f"nodes {len(m.nodes)}, edges {m.edge_count()}, unexplored {len(m.unexplored())}, "
          f"finish {m.finish()}, route {[n for n, _ in m.route]}, trail points {len(m.trail)}, "
          f"last state {m.mission}/{m.motion}, fault {m.fault}")


# ================================================================================= app ==
class App:
    BG = "#fbfbf8"

    def __init__(self, root, args):
        self.root = root
        self.model = MazeModel()
        self.rx = queue.Queue()
        self.ser = None
        self.reader = None
        self.logfile = None
        self.replay_lines = []
        self.dirty = True
        self.last_draw = 0.0
        self.selected = None           # clicked node id
        self.view = None               # world->canvas transform of the last frame
        self.last_rx = 0.0             # time of the last line received from the robot
        # normal connection status text (replaced by a warning when silent)
        self.con_label = ""
        self.con_shown = ""
        self.link_up = True            # False while a BLE link is still scanning / connecting
        self.log_name = ""
        self.pos = {}                  # cleaned node positions of the last frame (for clicking)
        self.n_cross = 0               # intersection nodes added by the cleanup in the last frame

        root.title("Maze robot - live map")
        root.geometry("1280x800")
        root.minsize(900, 600)
        self._build_ui()
        self.refresh_ports()
        if args.port:
            self.port_var.set(args.port)
            self.root.after(300, self.connect)
        if args.replay:
            self.root.after(300, lambda: self.start_replay(args.replay))
        self.root.after(30, self.poll)
        root.protocol("WM_DELETE_WINDOW", self.on_close)

    # ------------------------------------------------------------------ UI layout --
    def _build_ui(self):
        main = ttk.Frame(self.root)
        main.pack(fill="both", expand=True)
        self.canvas = tk.Canvas(main, bg=self.BG, highlightthickness=0)
        self.canvas.pack(side="left", fill="both", expand=True)
        self.canvas.bind("<Configure>", lambda e: self.mark_dirty())
        self.canvas.bind("<Button-1>", self.on_click)

        side = ttk.Frame(main, width=380, padding=6)
        side.pack(side="right", fill="y")
        side.pack_propagate(False)

        con = ttk.LabelFrame(side, text="Connection", padding=6)
        con.pack(fill="x")
        self.port_var = tk.StringVar()
        self.port_box = ttk.Combobox(con, textvariable=self.port_var, width=30)
        self.port_box.grid(row=0, column=0, columnspan=2, sticky="we")
        ttk.Button(con, text="↻", width=3, command=self.refresh_ports).grid(
            row=0, column=2, padx=2)
        self.baud_var = tk.StringVar(value="115200")
        ttk.Entry(con, textvariable=self.baud_var,
                  width=8).grid(row=0, column=3)
        self.con_btn = ttk.Button(
            con, text="Connect", command=self.toggle_connect)
        self.con_btn.grid(row=1, column=0, sticky="we", pady=(4, 0))
        ttk.Button(con, text="Replay log…", command=self.choose_replay).grid(row=1, column=1, columnspan=2,
                                                                             sticky="we", pady=(4, 0))
        self.replay_speed = tk.IntVar(value=30)
        ttk.Scale(con, from_=1, to=300, variable=self.replay_speed, orient="horizontal").grid(
            row=1, column=3, sticky="we", pady=(4, 0))
        ttk.Label(con, text="replay speed", foreground="#888").grid(
            row=2, column=3, sticky="e")
        self.con_status = ttk.Label(
            con, text="not connected", foreground="#888")
        self.con_status.grid(row=3, column=0, columnspan=4, sticky="w")
        con.columnconfigure(1, weight=1)

        cmd = ttk.LabelFrame(side, text="Robot commands", padding=6)
        cmd.pack(fill="x", pady=6)
        buttons = [("Train (t)", "t"), ("Resume (r)", "r"), ("Solve (g)", "g"), ("Map (p)", "p"),
                   ("Route (o)", "o"), ("Sensors (s)",
                                        "s"), ("Motor test (m)", "m"), ("Load (l)", "l"),
                   ("Clear (c)", "c")]
        for i, (label, c) in enumerate(buttons):
            ttk.Button(cmd, text=label, command=lambda c=c: self.send(c)).grid(row=i // 3, column=i % 3,
                                                                               sticky="we", padx=1, pady=1)
        stop = tk.Button(cmd, text="STOP (x)", bg="#c62828", fg="white", activebackground="#8e0000",
                         font=("TkDefaultFont", 11, "bold"), command=lambda: self.send("x"))
        stop.grid(row=3, column=0, columnspan=3, sticky="we", pady=(4, 0))
        for c in range(3):
            cmd.columnconfigure(c, weight=1)

        st = ttk.LabelFrame(side, text="Robot", padding=6)
        st.pack(fill="x")
        self.status = {}
        for r, key in enumerate(["Mission", "Motion", "Position", "Driving", "Map", "Route", "Selected"]):
            ttk.Label(st, text=key + ":",
                      foreground="#555").grid(row=r, column=0, sticky="nw")
            lab = ttk.Label(st, text="-", wraplength=280, justify="left")
            lab.grid(row=r, column=1, sticky="w")
            self.status[key] = lab
        ttk.Label(st, text="Sensors:", foreground="#555").grid(
            row=7, column=0, sticky="w")
        self.bar = tk.Canvas(st, width=5 * 30 + 4, height=30,
                             bg="white", highlightthickness=0)
        self.bar.grid(row=7, column=1, sticky="w", pady=2)

        opt = ttk.Frame(side)
        opt.pack(fill="x", pady=4)
        self.show_trail = tk.BooleanVar(value=True)
        self.show_len = tk.BooleanVar(value=False)
        ttk.Checkbutton(opt, text="trail", variable=self.show_trail,
                        command=self.mark_dirty).pack(side="left")
        ttk.Checkbutton(opt, text="edge lengths", variable=self.show_len,
                        command=self.mark_dirty).pack(side="left")

        logf = ttk.LabelFrame(side, text="Robot log", padding=2)
        logf.pack(fill="both", expand=True)
        self.log = tk.Text(logf, height=10, font=(
            "Consolas", 9), wrap="word", state="disabled")
        sb = ttk.Scrollbar(logf, command=self.log.yview)
        self.log.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        self.log.pack(fill="both", expand=True)
        self.log.tag_configure("fault", foreground="#c62828")
        self.log.tag_configure("event", foreground="#1565c0")
        self.log.tag_configure("node", foreground="#2e7d32")
        ent = ttk.Frame(side)
        ent.pack(fill="x", pady=(4, 0))
        self.cmd_var = tk.StringVar()
        e = ttk.Entry(ent, textvariable=self.cmd_var)
        e.pack(side="left", fill="x", expand=True)
        e.bind("<Return>", lambda ev: self.send_entry())
        ttk.Button(ent, text="Send", command=self.send_entry).pack(
            side="right")

    # ----------------------------------------------------------------- serial port --
    def refresh_ports(self):
        infos = list(serial.tools.list_ports.comports()) if serial else []
        labels = [f"{p.device}  ({p.description})" if p.description and p.description != "n/a" else p.device
                  for p in infos]
        # no cable, no pairing, no COM port
        labels.append(f"BLE  ({BLE_NAME} - ESP32 bridge)")
        self.port_box["values"] = labels
        if labels and not self.port_var.get():
            usb = [lab for p, lab in zip(infos, labels)
                   if "arduino" in (p.description or "").lower() or "acm" in p.device.lower()]
            bt = [lab for lab in labels if looks_bluetooth(lab)]
            # USB cable first, then Bluetooth
            self.port_var.set((usb or bt or labels)[0])

    def toggle_connect(self):
        self.disconnect() if self.ser else self.connect()

    def open_log(self):
        folder = os.path.join(os.path.dirname(
            os.path.abspath(__file__)), "logs")
        os.makedirs(folder, exist_ok=True)
        self.log_name = datetime.datetime.now().strftime("run_%Y%m%d_%H%M%S.txt")
        self.logfile = open(os.path.join(folder, self.log_name), "w")
        return self.log_name

    def connect_ble(self):
        if bleak is None:
            messagebox.showerror(
                "bleak missing", "Install it first:\n\n    pip install bleak")
            return
        # becomes True when the link thread posts 'ble_up'
        self.link_up = False
        self.ser = BleLink(BLE_NAME, self.rx)
        self.open_log()
        self.con_btn.configure(text="Disconnect")
        self.con_label = f"BLE: looking for '{BLE_NAME}' ... (up to 15 s)"
        self.con_shown = self.con_label
        self.con_status.configure(text=self.con_label, foreground="#1565c0")

    def connect(self):
        text = self.port_var.get().strip()
        if is_ble(text):
            self.connect_ble()
            return
        if serial is None:
            messagebox.showerror(
                "pyserial missing", "Install it first:\n\n    pip install pyserial")
            return
        port = port_device(text)
        if not port:
            messagebox.showinfo(
                "No port", "Plug in the robot's USB cable (or pair the HC-05) and choose its port.")
            return
        bt = looks_bluetooth(text)
        self.con_status.configure(
            text=f"opening {port} ...", foreground="#888")
        # a Bluetooth port can take a few seconds to open
        self.root.update_idletasks()
        try:
            s = serial.Serial()
            s.port, s.baudrate, s.timeout = port, int(self.baud_var.get()), 0.1
            # a dead Bluetooth link must not freeze the window
            s.write_timeout = 1
            if not bt:
                s.dtr = s.rts = False            # USB: DTR/RTS low so the Mega does not reset
            s.open()                             # (works on Windows; on Linux/Mac it may still reset)
            self.ser = s
        except Exception as ex:
            hint = ("Is the HC-05 paired and powered? On Windows it has two COM ports: use the OUTGOING one "
                    "(Settings > More Bluetooth settings > COM Ports). Close any other program using it."
                    if bt else "Is the Arduino IDE Serial Monitor still open? Close it and retry.")
            messagebox.showerror("Could not open " + port, f"{ex}\n\n{hint}")
            self.con_status.configure(text="not connected", foreground="#888")
            self.ser = None
            return
        self.link_up = True
        name = self.open_log()
        self.reader = threading.Thread(
            target=self.read_loop, args=(self.ser,), daemon=True)
        self.reader.start()
        self.con_btn.configure(text="Disconnect")
        self.con_label = f"connected to {port}{' (Bluetooth)' if bt else ''} - saving logs/{name}"
        self.con_status.configure(text=self.con_label, foreground="#2e7d32")
        self.con_shown = self.con_label
        self.last_rx = time.time()
        # USB: the Mega resets on connect, wait for it to boot. Bluetooth: no reset, ask right away.
        # 'p' = print the map -> redraw
        self.root.after(600 if bt else 2500, lambda: self.send("p"))

    def disconnect(self):
        ser, self.ser = self.ser, None
        if ser:
            try:
                ser.close()
            except Exception:
                pass
        if self.logfile:
            self.logfile.close()
            self.logfile = None
        self.con_btn.configure(text="Connect")
        self.link_up = True
        self.con_label = self.con_shown = ""
        self.con_status.configure(text="not connected", foreground="#888")

    def read_loop(self, ser):
        buf = b""
        while self.ser is ser:
            try:
                chunk = ser.read(512)
            except Exception as ex:
                self.rx.put(("error", str(ex)))
                return
            if not chunk:
                continue
            buf += chunk
            *lines, buf = buf.split(b"\n")
            for raw in lines:
                self.rx.put(
                    ("line", raw.decode("ascii", errors="replace").rstrip("\r")))

    def send(self, text):
        if not self.ser:
            self.append_log("(not connected - command not sent)\n", "fault")
            return
        try:
            self.ser.write(text.encode("ascii"))
            self.append_log(f"> {text}\n", "event")
        except Exception as ex:
            self.append_log(f"(send failed: {ex})\n", "fault")

    def send_entry(self):
        t = self.cmd_var.get()
        if t:
            self.send(t)
            self.cmd_var.set("")

    # ---------------------------------------------------------------------- replay --
    def choose_replay(self):
        path = filedialog.askopenfilename(title="Open a saved robot log",
                                          filetypes=[("Text logs", "*.txt *.log"), ("All files", "*.*")])
        if path:
            self.start_replay(path)

    def start_replay(self, path):
        try:
            with open(path, errors="replace") as f:
                self.replay_lines = f.read().splitlines()
        except OSError as ex:
            messagebox.showerror("Replay", str(ex))
            return
        self.model = MazeModel()
        self.clear_log()
        self.con_status.configure(
            text=f"replaying {os.path.basename(path)} (slider = speed)", foreground="#1565c0")

    # ---------------------------------------------------------------- main loop ---
    def poll(self):
        n = 0
        while n < 2000:
            try:
                kind, payload = self.rx.get_nowait()
            except queue.Empty:
                break
            n += 1
            if kind == "error":
                self.append_log(f"(link error: {payload})\n", "fault")
                self.disconnect()
                break
            if kind == "ble_up":                  # the BLE link finished scanning and connected
                self.link_up = True
                self.last_rx = time.time()
                self.con_label = f"connected via BLE ({payload}) - saving logs/{self.log_name}"
                self.con_shown = self.con_label
                self.con_status.configure(
                    text=self.con_label, foreground="#2e7d32")
                # 'p' = print the map -> redraw
                self.root.after(300, lambda: self.send("p"))
                continue
            self.last_rx = time.time()
            if self.logfile:
                self.logfile.write(payload + "\n")
            self.handle(payload)
        if self.ser and self.con_label and self.link_up:   # the robot talks 10x per second: silence = problem
            quiet = time.time() - self.last_rx
            if quiet > NO_DATA_WARN_S:
                want, col = (
                    f"{self.con_label}  |  NO DATA for {int(quiet)} s - robot off or link lost?", "#e65100")
            else:
                want, col = self.con_label, "#2e7d32"
            if want != self.con_shown:
                self.con_shown = want
                self.con_status.configure(text=want, foreground=col)
        for _ in range(int(self.replay_speed.get()) if self.replay_lines else 0):
            if not self.replay_lines:
                self.con_status.configure(
                    text="replay finished", foreground="#888")
                break
            self.handle(self.replay_lines.pop(0))
        if self.dirty and time.time() - self.last_draw > 0.05:
            self.draw()
        self.root.after(30, self.poll)

    def handle(self, line):
        what = self.model.feed(line)
        if what == "map":
            self.dirty = True
        elif what == "text":
            tag = "fault" if "FAULT" in line else "node" if "] node " in line else \
                  "event" if line.lstrip().startswith("***") or "MISSION" in line else None
            self.append_log(line + "\n", tag)

    def append_log(self, text, tag=None):
        self.log.configure(state="normal")
        self.log.insert("end", text, tag or ())
        if int(self.log.index("end-1c").split(".")[0]) > 1500:
            self.log.delete("1.0", "500.0")
        self.log.see("end")
        self.log.configure(state="disabled")

    def clear_log(self):
        self.log.configure(state="normal")
        self.log.delete("1.0", "end")
        self.log.configure(state="disabled")

    def mark_dirty(self):
        self.dirty = True

    # ---------------------------------------------------------------------- drawing --
    def draw(self):
        self.dirty = False
        self.last_draw = time.time()
        m, c = self.model, self.canvas
        c.delete("all")
        W, H = max(c.winfo_width(), 100), max(c.winfo_height(), 100)

        # world bounds -> scale. The view always fits the whole map; MIN_SPAN_MM only limits how far
        # it zooms IN at the start, so even the first few cm of movement are clearly visible.
        pos, crossings, segs = layout_map(m)       # cleaned geometry: merged parallels + intersections
        self.pos, self.n_cross = pos, len(crossings)
        pose_xy = snap_to_track(segs, m.pose[1], m.pose[2]) if m.pose else None
        xs = [p[0] for p in pos.values()] + [p[0] for p in crossings] + [p[0] for p in m.trail]
        ys = [p[1] for p in pos.values()] + [p[1] for p in crossings] + [p[1] for p in m.trail]
        if pose_xy:
            xs.append(pose_xy[0])
            ys.append(pose_xy[1])
        if not xs:
            xs, ys = [0], [0]
        minx, maxx = min(xs) - MARGIN_MM, max(xs) + MARGIN_MM
        miny, maxy = min(ys) - MARGIN_MM, max(ys) + MARGIN_MM
        span = MIN_SPAN_MM
        if maxx - minx < span:
            cx = (minx + maxx) / 2
            minx, maxx = cx - span / 2, cx + span / 2
        if maxy - miny < span:
            cy = (miny + maxy) / 2
            miny, maxy = cy - span / 2, cy + span / 2
        s = min((W - 40) / (maxx - minx), (H - 60) / (maxy - miny))
        ox = (W - (maxx - minx) * s) / 2
        oy = 40 + (H - 60 - (maxy - miny) * s) / 2

        def P(x, y):
            return ox + (x - minx) * s, oy + (maxy - y) * s
        self.view = (P, s)

        # 10 cm grid
        g0 = int(math.floor(minx / 100)) * 100
        for gx in range(g0, int(maxx) + 100, 100):
            a, _ = P(gx, 0)
            c.create_line(a, oy, a, oy + (maxy - miny) * s, fill="#ececec")
        g0 = int(math.floor(miny / 100)) * 100
        for gy in range(g0, int(maxy) + 100, 100):
            _, b = P(0, gy)
            c.create_line(ox, b, ox + (maxx - minx) * s, b, fill="#ececec")

        lw = min(MAX_LINE_PX, max(4, 30 * s))    # a 3 cm line, between 4 and MAX_LINE_PX px

        # start / finish markers: small, and drawn FIRST so the track is always visible on top of them
        for i, n in m.nodes.items():
            if n["flags"] & NF_CIRCLE:
                x, y = P(*pos[i])
                r = CIRCLE_DRAW_PX
                col = "#2e7d32" if n["flags"] & NF_START else "#c62828"
                c.create_oval(x - r, y - r, x + r, y + r, fill=col,
                              stipple="gray50", outline=col, width=2)
                c.create_text(x, y - r - 9, text="START" if n["flags"] & NF_START else "FINISH", fill=col,
                              font=("TkDefaultFont", 9, "bold"))

        # shortest route (under everything)
        if len(m.route) >= 2:
            pts = [P(*pos[i]) for i, _ in m.route if i in m.nodes]
            if len(pts) >= 2:
                c.create_line(*[v for p in pts for v in p], fill="#a5d6a7", width=lw + 14,
                              capstyle="round", joinstyle="round")

        # known edges = the black track the robot has driven
        for (a, d), (b, ln) in m.edges.items():
            if a < b and a in m.nodes and b in m.nodes:
                pa, pb = P(*pos[a]), P(*pos[b])
                c.create_line(*pa, *pb, fill="#222",
                              width=lw, capstyle="round")
                if self.show_len.get():
                    c.create_text((pa[0] + pb[0]) / 2 + 8, (pa[1] + pb[1]) / 2 - 8, text=f"{ln}",
                                  fill="#666", font=("TkDefaultFont", 8))

        # exits seen but not driven yet: dashed orange stubs
        for i, d in m.unexplored():
            nx, ny = pos[i]
            pa = P(nx, ny)
            pb = P(nx + DX[d] * 120, ny + DY[d] * 120)
            c.create_line(*pa, *pb, fill="#fb8c00", width=max(3,
                          lw * 0.6), dash=(6, 4), arrow="last")

        # the edge being driven now
        if m.travel and m.travel[0] in m.nodes:
            f, d, e = m.travel
            nx, ny = pos[f]
            pa = P(nx, ny)
            if e >= 0 and e in m.nodes:
                pb = P(*pos[e])
            else:
                pb = P(nx + DX[d] * 200, ny + DY[d] * 200)
            c.create_line(*pa, *pb, fill="#00acc1", width=3,
                          dash=(10, 6), arrow="last")

        # nodes. Nodes that land on the same spot after the cleanup are drawn once ("3/7").
        groups = []                                   # [x, y, [node ids]]
        for i in sorted(m.nodes):
            x, y = pos[i]
            for g in groups:
                if math.hypot(g[0] - x, g[1] - y) <= NODE_MERGE_MM:
                    g[2].append(i)
                    break
            else:
                groups.append([x, y, [i]])
        for gx, gy, ids in groups:
            x, y = P(gx, gy)
            r = 7
            dead = all(m.nodes[i]["flags"] & NF_DEAD_END for i in ids)
            col = "#757575" if dead else "#1565c0"
            ring = "#fdd835" if m.travel and m.travel[0] in ids else (
                "#ff00ff" if self.selected in ids else "white")
            c.create_oval(x - r, y - r, x + r, y + r,
                          fill=col, outline=ring, width=3)
            c.create_text(x + 12, y - 11, text="/".join(str(i) for i in ids), fill="#333",
                          font=("TkDefaultFont", 9, "bold"))

        # intersection nodes: two lines cross but the robot never saw a junction there
        for k, (gx, gy) in enumerate(crossings, 1):
            x, y = P(gx, gy)
            r = 7
            c.create_oval(x - r, y - r, x + r, y + r, fill="#00897b", outline="white", width=3)
            c.create_text(x + 12, y - 11, text=f"X{k}", fill="#00695c",
                          font=("TkDefaultFont", 9, "bold"))

        # trail + robot
        if self.show_trail.get() and len(m.trail) >= 2:
            c.create_line(*[v for p in m.trail[-3000:]
                          for v in P(*p)], fill="#8e24aa", width=1)
        if m.pose:
            h = m.pose[3]
            cx, cy = P(*pose_xy)                      # kept on the cleaned track
            ang = {"N": -90, "E": 0, "S": 90, "W": 180}[h] * math.pi / 180
            L = 16
            pts = [(cx + L * math.cos(ang), cy + L * math.sin(ang)),
                   (cx + L * 0.6 * math.cos(ang + 2.5),
                    cy + L * 0.6 * math.sin(ang + 2.5)),
                   (cx + L * 0.6 * math.cos(ang - 2.5), cy + L * 0.6 * math.sin(ang - 2.5))]
            c.create_polygon(*[v for p in pts for v in p],
                             fill="#8e24aa", outline="white", width=2)

        # headline
        head = f"{m.mission or '-'}   ·   {m.motion or '-'}"
        if m.fault:
            head += f"   ·   FAULT: {m.fault}"
        c.create_text(12, 14, anchor="w", text=head, font=("TkDefaultFont", 12, "bold"),
                      fill="#c62828" if m.fault and m.mission == "FAULT" else "#222")
        c.create_text(W - 12, 14, anchor="e", fill="#777", font=("TkDefaultFont", 9),
                      text="black = driven   orange = not explored   cyan = driving now   green = shortest route   "
                           "teal = intersection")
        self.update_status()

    def update_status(self):
        m = self.model
        S = self.status
        S["Mission"].configure(
            text=m.mission or "-", foreground="#c62828" if m.mission == "FAULT" else "#222")
        S["Motion"].configure(text=m.motion or "-")
        S["Position"].configure(
            text=f"x {m.pose[1]} mm, y {m.pose[2]} mm, facing {m.pose[3]}" if m.pose else "-")
        if m.travel:
            f, d, e = m.travel
            S["Driving"].configure(
                text=f"node {f} exit {DIRS[d]} → " + (f"node {e} (known)" if e >= 0 else "new edge"))
        else:
            S["Driving"].configure(text="-")
        fin = m.finish()
        S["Map"].configure(text=f"{len(m.nodes)} nodes, {m.edge_count()} edges, {len(m.unexplored())} unexplored"
                           + (f", {self.n_cross} intersection(s) added" if self.n_cross else "")
                           + (f", finish = node {fin}" if fin is not None else ", finish not found yet"))
        S["Route"].configure(text=" → ".join(str(n)
                             for n, _ in m.route) if m.route else "-")
        if self.selected in m.nodes:
            n = m.nodes[self.selected]
            ex = "".join(DIRS[d] if n["exits"] & (
                1 << d) else "." for d in range(4))
            nb = ", ".join(f"{DIRS[d]}→{m.edges[(self.selected, d)][0]}" for d in range(4)
                           if (self.selected, d) in m.edges)
            S["Selected"].configure(text=f"node {self.selected} at ({n['x']},{n['y']}) exits {ex} "
                                    f"visits {n['visits']}  {nb}")
        self.bar.delete("all")
        for i, ch in enumerate(m.sensors[:5]):
            self.bar.create_rectangle(2 + i * 30, 2, 2 + i * 30 + 28, 28,
                                      fill="#111" if ch == "#" else "white", outline="#999")

    def on_click(self, ev):
        if not self.view:
            return
        P, _ = self.view
        best, bd = None, 15
        for i, n in self.model.nodes.items():
            x, y = P(*self.pos.get(i, (n["x"], n["y"])))
            d = math.hypot(x - ev.x, y - ev.y)
            if d < bd:
                best, bd = i, d
        self.selected = best
        self.mark_dirty()

    def on_close(self):
        self.disconnect()
        self.root.destroy()


def main():
    ap = argparse.ArgumentParser(
        description="Live map viewer for the ECNG 4504 maze robot")
    ap.add_argument("--port", help="serial port, e.g. COM5 or /dev/ttyACM0")
    ap.add_argument("--replay", help="replay a saved log file")
    ap.add_argument(
        "--selftest", help="parse a log and print a summary (no window)")
    args = ap.parse_args()
    if args.selftest:
        self_test(args.selftest)
        return
    root = tk.Tk()
    App(root, args)
    root.mainloop()


if __name__ == "__main__":
    main()