#!/usr/bin/env python3
"""
aim_tune_gui.py - window with live graphs for aim_tune.py.

Start it with "python aim_tune.py" (add --sim to try it without hardware).
Needs tkinter, numpy and pyserial. matplotlib is optional (PNG export only).

One worker thread owns the serial link. The window never talks to the drive
itself: it queues commands and picks up samples and events 25 times a second.
"""

import collections
import math
import os
import queue
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk
from types import SimpleNamespace

import numpy as np

import aim_tune as core

SIM = "Simulated drive"
BAUDS = (9600, 19200, 38400, 115200)
PARAMS = {      # name: (label, hint)
    "pos_kp": ("Position Kp", "Higher is stiffer."),
    "spd_kp": ("Speed Kp", "Higher is stiffer."),
    "spd_ti": ("Speed Ti (ms)", "Lower is stiffer. 2000 is almost no integral action."),
    "acc": ("Acceleration (rpm/s)", "From 60000 up the drive's own ramp is off."),
    "max_rpm": ("Max speed (rpm)", "Top speed of position moves."),
}
LABEL_TO_PARAM = {v[0]: k for k, v in PARAMS.items()}

BG, SURFACE = "#f3f3f1", "#ffffff"
INK, MUTED, GRID, AXIS = "#191919", "#666666", "#e6e6e3", "#b5b5b0"
STOP_RED = "#c62828"
# Fixed categorical order, checked for colour-blind separation
SERIES = ("#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2",
          "#ec4647")
NAN = float("nan")


def fmt(v, digits=0):
    if not math.isfinite(v):
        return "–"
    return f"{round(v, digits) + 0.0:.{digits}f}".replace("-", "−")     # + 0.0: no "-0"


# ----------------------------------------------------------------------------
# Serial worker
# ----------------------------------------------------------------------------
class Worker(threading.Thread):
    MONITOR_PERIOD = 0.01

    def __init__(self, port, baud, addr):
        super().__init__(daemon=True)
        self.port, self.baud, self.addr = port, baud, addr
        self.commands = queue.Queue()
        self.events = queue.Queue()
        self.samples = collections.deque(maxlen=20000)
        self.stop_test = threading.Event()
        self.quit = threading.Event()

    # --- called from the window ---------------------------------------------
    def send(self, name, *args):
        self.commands.put((name, args))

    def shutdown(self):
        self.stop_test.set()
        self.quit.set()

    # --- worker thread ------------------------------------------------------
    def emit(self, kind, data=None):
        self.events.put((kind, data))

    def log(self, text):
        self.emit("log", text)

    def push(self, s, target=None):
        self.samples.append((time.perf_counter(), s["pos"], NAN if target is None else target,
                             s["rpm"], s["amp"], s["pwm"], s["volt"], s["temp"]))

    def run(self):
        bus, reason = None, None
        try:
            bus = (core.SimDrive() if self.port == SIM
                   else core.RTU(self.port, self.baud, self.addr))
            self.d = core.Drive(bus)
            self.emit("connected", self.read_params())
            self.emit("status", self.read_status())
            self.monitor()
        except Exception as e:  # noqa - termios.error and friends are not OSErrors
            reason = str(e) or type(e).__name__
        finally:
            if bus is not None:
                try:
                    bus.close()
                except Exception:  # noqa
                    pass
            self.emit("disconnected", reason)

    def monitor(self):
        fails, next_status = 0, 0.0
        while not self.quit.is_set():
            try:
                name, args = self.commands.get_nowait()
            except queue.Empty:
                pass
            else:
                try:
                    getattr(self, "do_" + name)(*args)
                except (core.ModbusError, ValueError, RuntimeError) as e:
                    self.emit("failed", f"{name}: {e}")
                finally:
                    self.emit("idle")
                next_status = 0.0
                continue
            t0 = time.perf_counter()
            try:
                self.push(self.d.sample())
                if t0 >= next_status:
                    self.emit("status", self.read_status())
                    next_status = t0 + 1.0
                fails = 0
            except core.ModbusError as e:
                fails += 1
                if fails >= 5:
                    raise core.ModbusError(f"drive stopped answering ({e})")
            time.sleep(max(0.0, self.MONITOR_PERIOD - (time.perf_counter() - t0)))

    def read_params(self):
        return {k: self.d.get(k) for k in PARAMS}

    def read_status(self):
        return {k: self.d.get(k) for k in ("mb_en", "drv_en", "alarm")}

    def take_control(self):
        """The drive only accepts parameter writes with Modbus enable on."""
        if not self.d.get("mb_en"):
            self.log("Switching the drive to Modbus control: it now ignores its step/dir input.")
            self.d.set("mb_en", 1)

    def do_reload(self):
        self.emit("synced", self.read_params())

    def do_write(self, values, save):
        self.take_control()
        done = "params"
        try:
            for k, v in values.items():
                v = core.match_parity(k, v, self.d.get(k), self.log)
                self.d.set(k, v)
                got = self.d.get(k)
                self.log(f"{PARAMS[k][0]} = {got}")
                if got != v:
                    raise RuntimeError(f"{PARAMS[k][0]}: wrote {v} but the drive reports {got}")
            if save:
                self.d.set("save", 1)
                self.log("Saved to flash. Power cycle the drive and reconnect to confirm.")
            done = "synced"
        finally:
            self.emit(done, self.read_params())

    def do_output(self, on):
        self.take_control()
        if on:      # target the present position first, so the motor does not jump
            pos = self.d.position()
            if pos == 0 and self.d.get("gear_num") == 0:
                pos = 1
            self.d.move_abs(pos)
        self.d.set("drv_en", int(on))
        self.log("Motor on, holding position." if on else "Motor off, shaft is free.")

    def do_home(self, direction, cpm, max_mm):
        if not self.d.get("drv_en"):
            raise RuntimeError("the motor is off. Turn it on first.")
        alarm = self.d.get("alarm")
        if alarm and alarm != 0x10:
            raise RuntimeError(f"alarm 0x{alarm:02X} is active ({core.ALARMS.get(alarm, '?')})")
        self.take_control()
        try:
            home = core.find_home(self.d, direction, cpm, max_mm, self.log, self.push,
                                  self.stop_test)
        except core.Aborted:
            self.log("Homing stopped by user.")
        else:
            self.emit("homed", (home, direction))
        self.emit("params", self.read_params())

    def do_test(self, kind, sets, args):
        if not self.d.get("drv_en"):
            raise RuntimeError("the motor is off. Turn it on first.")
        self.take_control()
        tuner = core.Tuner(self.d, args, log=self.log, on_sample=self.push, stop=self.stop_test)

        def on_result(gains, runs):
            self.emit("result", (kind, {**{k: tuner.orig[k] for k in PARAMS}, **gains}, runs, args))

        results, error = tuner.run_all(
            kind, sets, on_result, lambda i, n, gains: self.emit("progress", (i, n, gains)))
        if results:
            core.summarize(kind, results, args.out)
            self.log(f"Raw data in {os.path.abspath(args.out)}")
        self.emit("test_done", error)
        self.emit("params", self.read_params())


# ----------------------------------------------------------------------------
# Sample history for the live graphs
# ----------------------------------------------------------------------------
class History:
    COLS = ("t", "pos", "target", "rpm", "amp", "pwm", "volt", "temp")

    def __init__(self, keep=40000):
        self.keep = keep
        self.buf = np.empty((2 * keep, len(self.COLS)))
        self.n = 0

    def extend(self, rows):
        if not rows:
            return
        rows = np.asarray(rows, float)[-self.keep:]
        if self.n + len(rows) > len(self.buf):
            self.buf[:self.keep] = self.buf[self.n - self.keep:self.n].copy()
            self.n = self.keep
        self.buf[self.n:self.n + len(rows)] = rows
        self.n += len(rows)

    def window(self, t0, t1):
        t = self.buf[:self.n, 0]
        a, b = np.searchsorted(t, (t0, t1))
        return {c: self.buf[a:b, i].copy() for i, c in enumerate(self.COLS)}


# ----------------------------------------------------------------------------
# Plot widget: stacked panels sharing one time axis, with a crosshair
# ----------------------------------------------------------------------------
Line = collections.namedtuple("Line", "name color x y")


class Panel:
    def __init__(self, title, lines, digits=1, min_span=1.0, ylim=None, marks=()):
        self.title, self.lines, self.digits = title, lines, digits
        self.min_span, self.ylim, self.marks = min_span, ylim, marks


def nice_step(span, count):
    raw = span / max(count, 1)
    mag = 10.0 ** math.floor(math.log10(raw))
    return next(m * mag for m in (1, 2, 5, 10) if m * mag >= raw * 0.999)


def ticks(lo, hi, step):
    return [i * step for i in range(math.ceil(lo / step - 1e-6),
                                    math.floor(hi / step + 1e-6) + 1)]


def tick_text(v, step):
    return f"{v + 0.0:.{max(0, -math.floor(math.log10(step) + 1e-9))}f}".replace("-", "−")


class PlotView(tk.Canvas):
    LEFT, RIGHT, HEAD, FOOT = 70, 16, 26, 40

    def __init__(self, master, xlabel):
        super().__init__(master, bg=SURFACE, highlightthickness=0, width=640, height=420)
        self.xlabel = xlabel
        self.panels, self.xlim, self.message = [], (0, 1), ""
        self.show_names, self.latest = True, False
        self.mouse_x = None
        self.bind("<Configure>", lambda e: self.redraw())
        self.bind("<Motion>", lambda e: self.hover(e.x))
        self.bind("<Leave>", lambda e: self.hover(None))

    def show(self, panels, xlim, message="", show_names=True, latest=False):
        """latest: without a crosshair, print the newest value in the panel header."""
        self.panels, self.xlim, self.message = panels, xlim, message
        self.show_names, self.latest = show_names, latest
        self.redraw()

    def hover(self, x):
        self.mouse_x = x
        self.draw_hover()

    def px(self, x):
        x0, x1 = self.xlim
        return self.LEFT + (np.asarray(x) - x0) / (x1 - x0) * self.plot_w

    def redraw(self):
        self.delete("all")
        w, h = self.winfo_width(), self.winfo_height()
        self.plot_w = w - self.LEFT - self.RIGHT
        if self.message or not self.panels:
            self.create_text(w / 2, h / 2, text=self.message, fill=MUTED, width=w * 0.7,
                             justify="center", font="TkDefaultFont")
            return
        cell = (h - self.FOOT) / len(self.panels)
        if self.plot_w < 50 or cell < self.HEAD + 20:
            return
        xstep = nice_step(self.xlim[1] - self.xlim[0], self.plot_w / 90)
        xticks = ticks(*self.xlim, xstep)
        for i, p in enumerate(self.panels):
            top, bottom = i * cell + self.HEAD, (i + 1) * cell - 6
            self.draw_panel(p, top, bottom, xticks)
        for v in xticks:
            self.create_text(float(self.px(v)), h - self.FOOT + 8, text=tick_text(v, xstep),
                             fill=MUTED, font="TkSmallCaptionFont")
        self.create_text(self.LEFT + self.plot_w / 2, h - 12, text=self.xlabel, fill=MUTED,
                         font="TkSmallCaptionFont")
        self.draw_hover()

    def y_range(self, p, rows):
        if p.ylim:
            lo, hi = p.ylim
        else:
            vals = [l.y[np.isfinite(l.y)] for l in p.lines]
            vals = [v for v in vals if v.size]
            lo = min((v.min() for v in vals), default=0.0)
            hi = max((v.max() for v in vals), default=0.0)
            extra = max(p.min_span - (hi - lo), 0.04 * (hi - lo)) / 2
            lo, hi = lo - extra, hi + extra
        step = nice_step(hi - lo, max(rows, 4) if p.ylim else rows)
        if not p.ylim:
            lo, hi = math.floor(lo / step) * step, math.ceil(hi / step) * step
        return lo, hi, step

    def draw_panel(self, p, top, bottom, xticks):
        left, right = self.LEFT, self.LEFT + self.plot_w
        lo, hi, step = self.y_range(p, (bottom - top) / 34)

        def py(y):
            return bottom - (y - lo) / (hi - lo) * (bottom - top)

        for v in xticks:
            x = float(self.px(v))
            self.create_line(x, top, x, bottom, fill=GRID)
        for v in ticks(lo, hi, step):
            y = py(v)
            self.create_line(left, y, right, y, fill=AXIS if abs(v) < step / 2 else GRID)
            self.create_text(left - 8, y, text=tick_text(v, step), anchor="e", fill=MUTED,
                             font="TkSmallCaptionFont")
        for v in p.marks:
            if lo < v < hi:
                self.create_line(left, py(v), right, py(v), fill=MUTED, dash=(3, 4))
        self.create_text(left, top - 13, text=p.title, anchor="w", fill=INK,
                         font="TkHeadingFont")
        for line in p.lines:
            for pts in self.polylines(line, lo, hi, py):
                self.create_line(*pts, fill=line.color, width=2)
        p.box = (top, bottom, py, lo, hi)

    def polylines(self, line, lo, hi, py):
        """Pixel coordinates per unbroken stretch, thinned to min/max per column."""
        ok = np.isfinite(line.y)
        # Outside a fixed range keep only the points next to a visible one
        seen = ok & (line.y >= lo) & (line.y <= hi)
        near = seen.copy()
        near[1:] |= seen[:-1]
        near[:-1] |= seen[1:]
        ok &= near
        edges = np.flatnonzero(np.diff(np.concatenate(([0], ok.astype(np.int8), [0]))))
        for a, b in zip(edges[::2], edges[1::2]):
            if b - a < 2:
                continue
            x = self.px(line.x[a:b])
            y = py(np.clip(line.y[a:b], lo, hi))
            if b - a > 2 * self.plot_w:
                col = x.astype(int)
                first = np.flatnonzero(np.diff(col, prepend=col[0] - 1))
                y = np.column_stack((np.minimum.reduceat(y, first),
                                     np.maximum.reduceat(y, first))).ravel()
                x = np.repeat(x[first], 2)
            if len(x) >= 2:
                yield np.column_stack((x, y)).ravel().tolist()

    def draw_hover(self):
        self.delete("hover")
        if self.message or not self.panels or not hasattr(self.panels[0], "box"):
            return
        inside = (self.mouse_x is not None
                  and self.LEFT <= self.mouse_x <= self.LEFT + self.plot_w)
        at = None
        if inside:
            x0, x1 = self.xlim
            at = x0 + (self.mouse_x - self.LEFT) / self.plot_w * (x1 - x0)
            self.create_line(self.mouse_x, self.panels[0].box[0], self.mouse_x,
                             self.panels[-1].box[1], fill=MUTED, tags="hover")
            item = self.create_text(self.mouse_x, self.winfo_height() - self.FOOT + 8,
                                    text=f"{at:.3f} s", fill=INK, font="TkSmallCaptionFont",
                                    tags="hover")
            x0, y0, x1, y1 = self.bbox(item)
            self.create_rectangle(x0 - 6, y0, x1 + 6, y1, fill=SURFACE, outline="", tags="hover")
            self.tag_raise(item)
        for p in self.panels:
            self.draw_header(p, at)

    def draw_header(self, p, at):
        """Legend and values, right-aligned above the panel."""
        top, _, py, lo, hi = p.box
        x, seen = self.LEFT + self.plot_w, set()
        entries = []
        for line in p.lines:
            if line.name in seen:       # repeats of one setting share a colour and an entry
                continue
            seen.add(line.name)
            value = ""
            if len(line.x) and (at is not None or self.latest):
                i = len(line.x) - 1
                if at is not None:
                    i = min(int(np.searchsorted(line.x, at)), i)
                value = fmt(line.y[i], p.digits)
                if at is not None and lo <= line.y[i] <= hi:
                    cx, cy = self.mouse_x, py(line.y[i])
                    self.create_oval(cx - 5, cy - 5, cx + 5, cy + 5, fill=line.color,
                                     outline=SURFACE, width=2, tags="hover")
            name = line.name if self.show_names and len(p.lines) > 1 else ""
            entries.append((line.color, f"{name} {value}".strip()))
        for color, text in reversed(entries):
            if text:
                item = self.create_text(x, top - 13, text=text, anchor="e", fill=INK,
                                        font="TkDefaultFont", tags="hover")
                x = self.bbox(item)[0] - 5
            self.create_rectangle(x - 10, top - 18, x, top - 8, fill=color, outline="",
                                  tags="hover")
            x -= 24


# ----------------------------------------------------------------------------
# Main window
# ----------------------------------------------------------------------------
LIVE_PANELS = {     # key: (title, shown at start)
    "pos": ("Position", True), "err": ("Distance to target", False),
    "rpm": ("Speed", True), "amp": ("Current", True),
    "pwm": ("PWM output", False), "volt": ("Voltage", False),
}
GAIN_COLS = [("pos_kp", "Pos Kp"), ("spd_kp", "Spd Kp"), ("spd_ti", "Spd Ti"),
             ("acc", "Accel"), ("max_rpm", "Max rpm")]
METRIC_COLS = {     # errors are in encoder counts
    "step": [("settle", "Settle ms"), ("over", "Overshoot"), ("final", "Final err"),
             ("peak", "Peak A"), ("rate", "Samples/s")],
    "sine": [("rms", "RMS err"), ("max", "Max err"), ("gain", "Gain"),
             ("lag", "Lag °"), ("rate", "Samples/s")],
}


class App:
    def __init__(self, root, args):
        self.root, self.args = root, args
        self.worker = None
        self.connected = self.busy = self.testing = self.closing = False
        self.status, self.params, self.initial = {}, {}, {}
        self.hist = History()
        self.homed = None           # (home counts, homing direction)
        self.zero = None            # counts shown as 0 mm in the live graph
        self.paused_at = None
        self.results, self.slots = {}, {}       # result id -> data / colour slot
        root.title("AIM servo tuner")
        root.geometry(f"{min(1240, root.winfo_screenwidth())}x"
                      f"{min(860, root.winfo_screenheight() - 60)}")      # keep STOP on screen
        root.minsize(1120, 740)
        self.style()
        self.build()
        self.refresh_ports(args.port)
        if args.sim:
            self.port.set(SIM)
        self.update_controls()
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.bind("<Escape>", lambda e: self.stop())
        if args.sim or args.port:
            self.toggle_connection()
        self.tick()

    # --- construction -------------------------------------------------------
    def style(self):
        self.root.configure(bg=BG)
        s = ttk.Style()
        s.theme_use("clam")
        s.configure(".", background=BG, foreground=INK)
        s.configure("TLabelframe", bordercolor=GRID)
        s.configure("TButton", padding=3)
        s.configure("Muted.TLabel", foreground=MUTED)
        s.configure("Bad.TLabel", foreground=STOP_RED)
        s.configure("Run.TButton", background=SERIES[0], foreground="#ffffff", padding=6)
        s.map("Run.TButton", background=[("disabled", BG), ("active", "#1c64b5")],
              foreground=[("disabled", MUTED)])
        s.configure("Stop.TButton", background=STOP_RED, foreground="#ffffff",
                    font="TkHeadingFont", padding=(18, 6))
        s.map("Stop.TButton", background=[("disabled", BG), ("active", "#a11f1f")],
              foreground=[("disabled", MUTED)])
        s.configure("Treeview", background=SURFACE, fieldbackground=SURFACE, rowheight=24)
        s.map("Treeview", background=[("selected", "#dfeaf7")], foreground=[("selected", INK)])

    def build(self):
        self.build_top()
        body = ttk.Frame(self.root, padding=(10, 0, 10, 10))
        body.pack(fill="both", expand=True)
        left = ttk.Frame(body)
        left.pack(side="left", fill="y", padx=(0, 10))
        self.build_gains(left)
        self.build_tests(left)
        right = ttk.Frame(body)
        right.pack(side="left", fill="both", expand=True)
        box = ttk.Frame(right)
        box.pack(side="bottom", fill="x", pady=(8, 0))
        self.logbox = tk.Text(box, height=6, wrap="word", state="disabled", bg=SURFACE, fg=INK,
                              relief="flat", font="TkFixedFont", padx=6, pady=4)
        bar = ttk.Scrollbar(box, command=self.logbox.yview)
        self.logbox.configure(yscrollcommand=bar.set)
        bar.pack(side="right", fill="y")
        self.logbox.pack(side="left", fill="x", expand=True)
        self.tabs = ttk.Notebook(right)
        self.tabs.pack(fill="both", expand=True)
        self.build_live()
        self.build_results()

    def build_top(self):
        top = ttk.Frame(self.root, padding=10)
        top.pack(fill="x")
        self.stop_btn = ttk.Button(top, text="STOP (Esc)", style="Stop.TButton", command=self.stop)
        self.stop_btn.pack(side="right")
        self.motor_btn = ttk.Button(top, text="Motor off", command=self.toggle_motor)
        self.motor_btn.pack(side="right", padx=8)
        self.home_btn = ttk.Button(top, text="Home", command=self.run_home)
        self.home_btn.pack(side="right")
        self.home_dir = ttk.Combobox(top, width=3, state="readonly", values=("−", "+"))
        self.home_dir.set("−")
        self.home_dir.pack(side="right", padx=(4, 8))
        ttk.Label(top, text="Home towards").pack(side="right")
        self.rail = ttk.Entry(top, width=6, justify="right")
        self.rail.pack(side="right", padx=(4, 10))
        ttk.Label(top, text="Rail length (mm)").pack(side="right")
        self.port = ttk.Combobox(top, width=18)
        self.port.pack(side="left")
        self.refresh_btn = ttk.Button(top, text="Rescan", width=7, command=self.refresh_ports)
        self.refresh_btn.pack(side="left", padx=(4, 10))
        ttk.Label(top, text="Baud").pack(side="left")
        self.baud = ttk.Combobox(top, width=7, values=BAUDS)
        self.baud.set(self.args.baud)
        self.baud.pack(side="left", padx=(4, 10))
        ttk.Label(top, text="Address").pack(side="left")
        self.addr = ttk.Entry(top, width=4)
        self.addr.insert(0, self.args.addr)
        self.addr.pack(side="left", padx=(4, 10))
        self.connect_btn = ttk.Button(top, text="Connect", command=self.toggle_connection)
        self.connect_btn.pack(side="left")
        line = ttk.Frame(self.root, padding=(10, 0, 10, 8))
        line.pack(fill="x")
        self.state_lbl = ttk.Label(line, text="Not connected")
        self.state_lbl.pack(side="left")
        self.alarm_lbl = ttk.Label(line, style="Bad.TLabel")
        self.alarm_lbl.pack(side="left", padx=16)
        self.tele_lbl = ttk.Label(line, style="Muted.TLabel")
        self.tele_lbl.pack(side="right")

    def build_gains(self, parent):
        f = ttk.Labelframe(parent, text="Drive settings", padding=8)
        f.pack(fill="x")
        for c, text in enumerate(("", "In drive", "New")):
            ttk.Label(f, text=text, style="Muted.TLabel").grid(row=0, column=c, sticky="e", padx=4)
        self.drive_lbl, self.new = {}, {}
        for r, (k, (label, hint)) in enumerate(PARAMS.items(), 1):
            lo, hi = core.TUNABLE[k]
            ttk.Label(f, text=label).grid(row=r, column=0, sticky="w")
            self.drive_lbl[k] = ttk.Label(f, text="–", width=7, anchor="e")
            self.drive_lbl[k].grid(row=r, column=1, padx=4)
            self.new[k] = ttk.Entry(f, width=8, justify="right")
            self.new[k].grid(row=r, column=2, pady=2, padx=4)
            text = f"{label}: {lo} to {hi}. {hint}"
            self.new[k].bind("<FocusIn>", lambda e, t=text: self.hint.configure(text=t))
        self.hint = ttk.Label(f, style="Muted.TLabel", wraplength=300,
                              text="Tests use the New values, then put the drive back.")
        self.hint.grid(row=6, column=0, columnspan=3, sticky="w", pady=(6, 6))
        b = ttk.Frame(f)
        b.grid(row=7, column=0, columnspan=3, sticky="ew")
        b.columnconfigure((0, 1), weight=1, uniform="b")
        self.gain_btns = []
        for i, (text, cmd) in enumerate((
                ("Apply", lambda: self.write_gains(False)), ("Save to flash…", self.save_gains),
                ("Read from drive", lambda: self.command("reload")),
                ("Undo all changes", self.undo_gains))):
            btn = ttk.Button(b, text=text, command=cmd)
            btn.grid(row=i // 2, column=i % 2, sticky="ew", padx=2, pady=2)
            self.gain_btns.append(btn)

    def build_tests(self, parent):
        f = ttk.Labelframe(parent, text="Test", padding=8)
        f.pack(fill="x", pady=(10, 0))
        self.fields = {}
        # Packed first, so a low window squeezes the fields and not the Run button
        self.run_btn = ttk.Button(f, text="Run test", style="Run.TButton", command=self.run_test)
        self.run_btn.pack(side="bottom", fill="x")
        self.move_lbl = ttk.Label(f, wraplength=300, padding=(6, 4))
        self.move_lbl.pack(side="bottom", fill="x")

        def field(frame, row, key, label, default):
            ttk.Label(frame, text=label).grid(row=row, column=0, sticky="w")
            e = ttk.Entry(frame, width=10, justify="right")
            e.insert(0, default)
            e.grid(row=row, column=1, sticky="e", pady=2, padx=4)
            e.bind("<KeyRelease>", lambda ev: self.describe_move())
            frame.columnconfigure(0, weight=1)
            self.fields[key] = e

        self.kind_tabs = ttk.Notebook(f)
        self.kind_tabs.pack(fill="x")
        step, sine = ttk.Frame(self.kind_tabs, padding=6), ttk.Frame(self.kind_tabs, padding=6)
        self.kind_tabs.add(step, text="Step")
        self.kind_tabs.add(sine, text="Slow sine")
        field(step, 0, "distance_mm", "Distance (mm, − reverses)", "30")
        field(step, 1, "reps", "Repeats", "2")
        field(step, 2, "window", "Record per move (s)", "1.5")
        field(sine, 0, "amp_mm", "Amplitude (mm, − reverses)", "5")
        field(sine, 1, "freqs", "Frequencies (Hz)", "0.5, 1, 2")
        field(sine, 2, "cycles", "Cycles", "4")
        g = ttk.Frame(f, padding=(6, 6, 6, 0))
        g.pack(fill="x")
        ttk.Label(g, text="Sweep").grid(row=0, column=0, sticky="w")
        self.sweep = ttk.Combobox(g, width=20, state="readonly",
                                  values=["Nothing", *LABEL_TO_PARAM])
        self.sweep.set("Nothing")
        self.sweep.grid(row=0, column=1, sticky="e", padx=4, pady=2)
        self.sweep.bind("<<ComboboxSelected>>", lambda e: self.update_controls())
        ttk.Label(g, text="Values").grid(row=1, column=0, sticky="w")
        self.sweep_vals = ttk.Entry(g, width=22)
        self.sweep_vals.grid(row=1, column=1, sticky="e", padx=4, pady=2)
        g.columnconfigure(0, weight=1)
        m = ttk.Frame(f, padding=(6, 6, 6, 0))
        m.pack(fill="x")
        field(m, 0, "tol", "Settle band (± counts)", "20")
        field(m, 1, "max_travel_mm", "Travel limit (mm)", f"{self.args.max_travel_mm:g}")
        field(m, 2, "mm_per_rev", "Travel per motor rev (mm)", f"{self.args.mm_per_rev:.3f}")
        o = ttk.Frame(f, padding=(6, 4, 6, 0))
        o.pack(fill="x")
        ttk.Label(o, text="Results in").pack(side="left")
        self.pick_btn = ttk.Button(o, text="…", width=2, command=self.pick_folder)
        self.pick_btn.pack(side="right", padx=4)
        self.out = ttk.Entry(o, width=20)
        self.out.insert(0, self.args.out)
        self.out.pack(side="right")
        self.kind_tabs.bind("<<NotebookTabChanged>>", lambda e: self.describe_move())

    def build_live(self):
        f = ttk.Frame(self.tabs)
        self.tabs.add(f, text="Live")
        bar = ttk.Frame(f, padding=6)
        bar.pack(fill="x")
        self.show_panel = {}
        for k, (title, on) in LIVE_PANELS.items():
            self.show_panel[k] = tk.BooleanVar(value=on)
            ttk.Checkbutton(bar, text=title, variable=self.show_panel[k]).pack(side="left", padx=3)
        self.pause_btn = ttk.Button(bar, text="Pause", width=7, command=self.toggle_pause)
        self.pause_btn.pack(side="right")
        ttk.Button(bar, text="Zero", width=5, command=self.set_zero).pack(side="right", padx=4)
        self.span = ttk.Combobox(bar, width=5, state="readonly",
                                 values=("2 s", "5 s", "10 s", "30 s", "60 s"))
        self.span.set("10 s")
        self.span.pack(side="right", padx=4)
        self.live = PlotView(f, "seconds before now")
        self.live.pack(fill="both", expand=True)

    def build_results(self):
        f = ttk.Frame(self.tabs)
        self.tabs.add(f, text="Results")
        bar = ttk.Frame(f, padding=6)
        bar.pack(fill="x")
        self.kind = tk.StringVar(value="step")
        for k, text in (("step", "Step tests"), ("sine", "Sine tests")):
            ttk.Radiobutton(bar, text=text, value=k, variable=self.kind,
                            command=self.fill_table).pack(side="left", padx=3)
        self.zoom = tk.BooleanVar(value=True)
        self.zoom_btn = ttk.Checkbutton(bar, text="Zoom in on the settle band",
                                        variable=self.zoom, command=self.draw_results)
        self.zoom_btn.pack(side="left", padx=16)
        ttk.Button(bar, text="Clear", width=6, command=self.clear_results).pack(side="right")
        ttk.Button(bar, text="Copy settings to New",
                   command=self.use_result).pack(side="right", padx=4)
        t = ttk.Frame(f)
        t.pack(side="bottom", fill="x")
        self.table = ttk.Treeview(t, height=5, selectmode="extended")
        sb = ttk.Scrollbar(t, command=self.table.yview)
        self.table.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        self.table.pack(side="left", fill="x", expand=True)
        self.table.bind("<<TreeviewSelect>>", lambda e: self.draw_results())
        self.swatch = []
        for color in (*SERIES, SURFACE):
            img = tk.PhotoImage(width=12, height=12)
            img.put(color, to=(0, 0, 12, 12))
            self.swatch.append(img)
        self.res_plot = PlotView(f, "seconds since start of move")
        self.res_plot.pack(fill="both", expand=True)
        self.fill_table()

    # --- small helpers ------------------------------------------------------
    def log(self, text):
        self.logbox.configure(state="normal")
        self.logbox.insert("end", f"{time.strftime('%H:%M:%S')}  {text.strip()}\n")
        self.logbox.configure(state="disabled")
        self.logbox.see("end")

    def error(self, text):
        self.log(f"Error: {text}")
        messagebox.showerror("AIM servo tuner", text, parent=self.root)

    def number(self, key, cast=float, lo=None, hi=None):
        e = self.fields[key]
        label = e.master.grid_slaves(row=e.grid_info()["row"], column=0)[0]["text"]
        try:
            v = cast(e.get().strip().replace(",", ".").replace("−", "-"))
        except ValueError:
            raise ValueError(f"{label}: '{e.get()}' is not a valid number")
        if not math.isfinite(v) or (lo is not None and v < lo) or (hi is not None and v > hi):
            raise ValueError(f"{label}: must be " + (f"{lo:g} to {hi:g}" if hi is not None
                                                    else f"at least {lo:g}"))
        return v

    def mm_per_count(self):
        try:
            return self.number("mm_per_rev", lo=0.01) / core.COUNTS_PER_REV
        except ValueError:
            return core.DEFAULT_MM_PER_REV / core.COUNTS_PER_REV

    def check_gain(self, k, text):
        lo, hi = core.TUNABLE[k]
        try:
            v = int(text)
        except ValueError:
            raise ValueError(f"{PARAMS[k][0]}: '{text}' is not a whole number")
        if not lo <= v <= hi:
            raise ValueError(f"{PARAMS[k][0]}: must be {lo} to {hi}")
        return v

    def changed_gains(self):
        new = {k: self.check_gain(k, e.get().strip()) for k, e in self.new.items()}
        return {k: v for k, v in new.items() if v != self.params.get(k)}

    def set_new(self, values):
        for k, v in values.items():
            self.new[k].delete(0, "end")
            self.new[k].insert(0, v)

    def update_controls(self):
        def enable(w, on):
            w.state(["!disabled" if on else "disabled"])
        free = self.connected and not self.busy
        for w in (*self.gain_btns, self.run_btn, self.home_btn):
            enable(w, free)
        enable(self.pick_btn, not self.testing)      # its dialog would block the STOP button
        enable(self.motor_btn, self.connected)
        enable(self.stop_btn, self.testing)
        for w in (self.port, self.baud, self.addr, self.refresh_btn):
            enable(w, self.worker is None)
        enable(self.connect_btn, not self.closing)
        enable(self.sweep_vals, self.sweep.get() != "Nothing")
        self.connect_btn.configure(text="Disconnect" if self.worker else "Connect")
        self.motor_btn.configure(text="Motor off" if self.status.get("drv_en", 1) else "Motor on")

    def command(self, name, *args):
        if self.connected and not self.busy:
            self.busy = True
            self.worker.send(name, *args)
            self.update_controls()

    # --- connection ---------------------------------------------------------
    def refresh_ports(self, want=None):
        try:
            from serial.tools import list_ports
            ports = sorted(p.device for p in list_ports.comports())
        except ImportError:
            ports = []
            self.log("pyserial is not installed: only the simulated drive is available.")
        self.port["values"] = [*ports, SIM]
        usb = [p for p in ports if "USB" in p]
        self.port.set(want or self.port.get() or (usb or ports or [SIM])[0])

    def toggle_connection(self):
        if self.worker:
            self.worker.shutdown()
            self.state_lbl.configure(text="Disconnecting…")
            return
        try:
            baud, addr = int(self.baud.get()), int(self.addr.get())
            if baud <= 0 or not 1 <= addr <= 247:
                raise ValueError
        except ValueError:
            self.error("Baud must be a number and the address 1 to 247.")
            return
        self.hist, self.zero, self.paused_at, self.homed = History(), None, None, None
        self.pause_btn.configure(text="Pause")
        self.worker = Worker(self.port.get(), baud, addr)
        self.worker.start()
        self.state_lbl.configure(text=f"Connecting to {self.worker.port}…")
        self.update_controls()

    def stop(self):
        if self.worker and self.testing:
            self.worker.stop_test.set()
            self.state_lbl.configure(text="Stopping…")

    def toggle_motor(self):
        if not self.connected:
            return
        turn_on = not self.status.get("drv_en", 1)
        if turn_on:
            self.command("output", True)
        else:       # also works during a test: abort it, then release the shaft
            self.stop()
            self.busy = True
            self.worker.send("output", False)
            self.update_controls()

    def close(self):
        if self.closing:
            return
        self.closing = True
        if self.worker:     # let the worker stop the motor and restore the gains first
            self.worker.shutdown()
            self.state_lbl.configure(text="Closing…")
            self.update_controls()
            self.close_by = time.perf_counter() + 8
        else:
            self.root.destroy()

    # --- gains --------------------------------------------------------------
    def write_gains(self, save):
        try:
            gains = self.changed_gains()
        except ValueError as e:
            self.error(str(e))
            return
        if gains or save:
            self.command("write", gains, save)
        else:
            self.log("Nothing to apply: the New values are already in the drive.")

    def save_gains(self):
        try:
            values = {**self.params, **self.changed_gains()}
        except ValueError as e:
            self.error(str(e))
            return
        lines = "\n".join(f"{PARAMS[k][0]}: {values[k]}" for k in PARAMS)
        if messagebox.askokcancel("Save to flash", "Store these settings permanently in the "
                                  f"drive?\n\n{lines}", parent=self.root):
            self.write_gains(True)

    def undo_gains(self):
        """Back to what was in the drive when we connected."""
        self.set_new(self.initial)
        self.write_gains(False)

    # --- homing -------------------------------------------------------------
    def rail_length(self):
        """Stop-to-stop travel in mm, or None when left empty."""
        text = self.rail.get().strip().replace(",", ".")
        if not text:
            return None
        try:
            v = float(text)
        except ValueError:
            v = NAN
        if not 2 * core.HOME_BACKOFF_MM < v <= 5000:
            raise ValueError("Rail length: give the travel between the end stops, more than "
                             f"{2 * core.HOME_BACKOFF_MM:g} mm, or leave it empty.")
        return v

    def run_home(self):
        if not self.connected or self.busy:
            return
        try:
            rail = self.rail_length()
            cpm = core.COUNTS_PER_REV / self.number("mm_per_rev", lo=0.01)
        except ValueError as e:
            self.error(str(e))
            return
        self.homed = None
        self.start_motion()
        self.state_lbl.configure(text="Homing…")
        self.command("home", 1 if self.home_dir.get() == "+" else -1, cpm,
                     rail + 20 if rail else 1000)

    def homed_bounds(self, mm_per_rev):
        """Allowed (low, high) position in counts, or None when not homed."""
        rail = self.rail_length()
        if self.homed is None:
            return None
        home, direction = self.homed
        usable = (math.inf if rail is None else
                  (rail - 2 * core.HOME_BACKOFF_MM) * core.COUNTS_PER_REV / mm_per_rev)
        return tuple(sorted((home, home - direction * usable)))

    def start_motion(self):
        self.worker.stop_test.clear()
        self.testing = True
        if self.paused_at is not None:
            self.toggle_pause()
        self.tabs.select(0)

    # --- tests --------------------------------------------------------------
    def test_kind(self):
        return "step" if self.kind_tabs.index("current") == 0 else "sine"

    def describe_move(self):
        try:
            mm = (self.number("distance_mm") if self.test_kind() == "step"
                  else 2 * self.number("amp_mm"))
            text = f"Moves between the present position and {mm:+g} mm from it."
        except ValueError:
            text = ""
        self.move_lbl.configure(text=text)

    def pick_folder(self):
        d = filedialog.askdirectory(parent=self.root)
        if d:
            self.out.delete(0, "end")
            self.out.insert(0, d)

    def read_test(self):
        kind = self.test_kind()
        a = SimpleNamespace(keep=False, tol=self.number("tol", int, 1, 10000),
                            max_travel_mm=self.number("max_travel_mm", lo=0.1),
                            mm_per_rev=self.number("mm_per_rev", lo=0.01))
        if kind == "step":
            a.distance_mm = self.number("distance_mm")
            a.reps = self.number("reps", int, 1, 50)
            a.window = self.number("window", lo=0.2, hi=20)
            reach = a.distance_mm
        else:
            a.amp_mm = self.number("amp_mm")
            a.cycles = self.number("cycles", lo=2, hi=100)
            try:
                a.freqs = [float(x) for x in self.fields["freqs"].get().split(",") if x.strip()]
            except ValueError:
                a.freqs = []
            if not a.freqs or not all(0.05 <= f <= 20 for f in a.freqs):
                raise ValueError("Frequencies: give 0.05 to 20 Hz, separated by commas "
                                 "(decimal point, for example 0.5, 1, 2)")
            reach = 2 * a.amp_mm
        a.bounds = self.homed_bounds(a.mm_per_rev)
        if reach == 0:
            raise ValueError("The test distance is 0 mm.")
        if abs(reach) > a.max_travel_mm:
            raise ValueError(f"The test moves {abs(reach):g} mm, the travel limit is "
                             f"{a.max_travel_mm:g} mm.")
        base = self.changed_gains()
        sets = [base]
        if self.sweep.get() != "Nothing":
            k = LABEL_TO_PARAM[self.sweep.get()]
            vals = [x.strip() for x in self.sweep_vals.get().split(",") if x.strip()]
            if not vals:
                raise ValueError("Sweep: give one or more values, separated by commas.")
            sets = [{**base, k: self.check_gain(k, v)} for v in vals]
        a.out = os.path.join(self.out.get().strip() or "tune_results",
                             time.strftime("%Y%m%d_%H%M%S_") + kind)
        return kind, sets, a

    def run_test(self):
        if not self.connected or self.busy:
            return
        try:
            kind, sets, a = self.read_test()
        except ValueError as e:
            self.error(str(e))
            return
        if kind == "sine" and max(a.freqs) > 5:
            self.log("Note: above 2 to 5 Hz the result mostly shows the Modbus update rate.")
        self.new_results = []
        self.start_motion()
        self.command("test", kind, sets, a)

    # --- results ------------------------------------------------------------
    def add_result(self, kind, gains, runs, args):
        groups = [runs] if kind == "step" else [[r] for r in runs]
        for group in groups:
            ms = [r[5] for r in group]

            def mean(key):
                v = [m[key] for m in ms if math.isfinite(m[key])]
                return sum(v) / len(v) if v else NAN

            if kind == "step":
                test = f"{args.distance_mm:g} mm"
                missed = sum(math.isnan(m["settle_s"]) for m in ms)
                cells = {"settle": f"{missed}/{len(ms)} missed" if missed
                         else fmt(mean("settle_s") * 1000),
                         "over": fmt(mean("overshoot_cnt")), "final": fmt(mean("final_err_cnt"), 1),
                         "peak": fmt(mean("peak_A"), 2)}
            else:
                test = f"{args.amp_mm:g} mm, {ms[0]['freq_hz']:g} Hz"
                cells = {"rms": fmt(mean("rms_err_cnt"), 1), "max": fmt(mean("max_err_cnt")),
                         "gain": fmt(mean("gain"), 3), "lag": fmt(mean("lag_deg"), 1)}
            cells["rate"] = fmt(mean("rate_hz"))
            traces = []
            for _, _, start, target, rows, _ in group:
                col = {c: np.array([r[c] for r in rows], float) for c in ("t", "pos", "rpm", "amp")}
                if kind == "step":
                    col["err"] = (col["pos"] - target) * (1 if target >= start else -1)
                else:
                    col["err"] = np.array([r["cmd"] for r in rows], float) - col["pos"]
                traces.append(col)
            self.result_count = getattr(self, "result_count", 0) + 1
            rid = str(self.result_count)
            self.results[rid] = SimpleNamespace(kind=kind, gains=gains, test=test, cells=cells,
                                                traces=traces, tol=args.tol)
            self.new_results.append(rid)

    def fill_table(self, select=()):
        kind, t = self.kind.get(), self.table
        self.zoom_btn.state(["!disabled" if kind == "step" else "disabled"])
        t.delete(*t.get_children())
        self.slots = {}
        cols = [("test", "Test"), *GAIN_COLS, *METRIC_COLS[kind]]
        t["columns"] = [c for c, _ in cols]
        t.heading("#0", text="#")
        t.column("#0", width=58, stretch=False)
        for c, title in cols:
            t.heading(c, text=title, anchor="e")
            t.column(c, width=56 if c in PARAMS else 84, minwidth=50, anchor="e")
        for rid, r in self.results.items():
            if r.kind == kind:
                vals = [r.test, *(r.gains[k] for k, _ in GAIN_COLS),
                        *(r.cells[k] for k, _ in METRIC_COLS[kind])]
                t.insert("", "end", iid=rid, text=f" {rid}", values=vals, image=self.swatch[-1])
        if select:
            t.selection_set(select[:len(SERIES)])
            t.see(select[-1])
        self.draw_results()

    def draw_results(self):
        sel = self.table.selection()
        # A result keeps its colour for as long as it stays selected
        self.slots = {r: s for r, s in self.slots.items() if r in sel}
        for rid in sel:
            free = [i for i in range(len(SERIES)) if i not in self.slots.values()]
            if rid not in self.slots and free:
                self.slots[rid] = free[0]
        for rid in self.table.get_children():
            self.table.item(rid, image=self.swatch[self.slots.get(rid, -1)])
        if not self.slots:
            some = bool(self.table.get_children())
            self.res_plot.show([], (0, 1), "Select one or more rows to compare them." if some
                               else "No results yet. Run a test to fill this page.")
            return
        shown = [(rid, self.results[rid], SERIES[s]) for rid, s in self.slots.items()]

        def lines(col):
            return [Line(rid, color, tr["t"], tr[col]) for rid, r, color in shown
                    for tr in r.traces]

        tol = max(r.tol for _, r, _ in shown)
        step = self.kind.get() == "step"
        lim = max(tol * 20, 200)
        self.res_plot.show(
            [Panel("Error to target (counts, + is overshoot)" if step
                   else "Following error (counts)", lines("err"), 0, 10,
                   (-lim, lim) if step and self.zoom.get() else None,
                   (-tol, tol) if step else ()),
             Panel("Speed (rpm)", lines("rpm"), 0, 10),
             Panel("Current (A)", lines("amp"), 2, 0.1)],
            (0, max(tr["t"][-1] for _, r, _ in shown for tr in r.traces)), show_names=False)

    def use_result(self):
        sel = self.table.selection()
        if len(sel) != 1:
            self.log("Select exactly one result to copy its settings.")
            return
        self.set_new(self.results[sel[0]].gains)
        self.log(f"Settings of result {sel[0]} copied to New. Press Apply to use them.")

    def clear_results(self):
        self.results = {k: r for k, r in self.results.items() if r.kind != self.kind.get()}
        self.fill_table()

    # --- live graph ---------------------------------------------------------
    def toggle_pause(self):
        self.paused_at = None if self.paused_at is not None else time.perf_counter()
        self.pause_btn.configure(text="Pause" if self.paused_at is None else "Resume")

    def set_zero(self):
        if self.hist.n:
            self.zero = self.hist.buf[self.hist.n - 1, 1]

    def draw_live(self):
        if not self.hist.n:
            self.live.show([], (0, 1), "Connect to a drive to see live data.\nConnecting only "
                           "reads: nothing is written until you apply settings or run a test.")
            return
        if self.zero is None:
            self.zero = self.hist.buf[0, 1]
        span = float(self.span.get().split()[0])
        # After a disconnect, stay at the last data instead of scrolling it away
        now = self.paused_at or (time.perf_counter() if self.worker
                                 else self.hist.buf[self.hist.n - 1, 0])
        d = self.hist.window(now - span, now + 1e-6)
        t, mm = d["t"] - now, self.mm_per_count()
        pos, target = (d["pos"] - self.zero) * mm, (d["target"] - self.zero) * mm

        def one(title, y, digits, min_span):
            return Panel(title, [Line(title, SERIES[0], t, y)], digits, min_span)

        make = {
            "pos": lambda: Panel("Position (mm)", [Line("Target", SERIES[1], t, target),
                                                   Line("Actual", SERIES[0], t, pos)], 2, 0.1),
            "err": lambda: one("Distance to target (mm)", target - pos, 3, 0.1),
            "rpm": lambda: one("Speed (rpm)", d["rpm"], 0, 10),
            "amp": lambda: one("Current (A)", d["amp"], 2, 0.1),
            "pwm": lambda: one("PWM output (%)", d["pwm"], 1, 5),
            "volt": lambda: one("Voltage (V)", d["volt"], 1, 2),
        }
        panels = [make[k]() for k, v in self.show_panel.items() if v.get()]
        self.live.show(panels, (-span, 0), "" if panels else "Tick a graph above to show it.",
                       latest=True)

    def update_telemetry(self):
        if not self.connected or not self.hist.n:
            self.tele_lbl.configure(text="")
            return
        last = self.hist.buf[self.hist.n - 1]
        rate = len(self.hist.window(last[0] - 1.0, last[0])["t"])
        self.tele_lbl.configure(text=f"{fmt(last[6], 1)} V     {fmt(last[7])} °C     "
                                f"{rate} samples/s")

    # --- event loop ---------------------------------------------------------
    def tick(self):
        w = self.worker
        if w:
            rows = []
            while w.samples:
                rows.append(w.samples.popleft())
            self.hist.extend(rows)
            while self.worker is w:
                try:
                    kind, data = w.events.get_nowait()
                except queue.Empty:
                    break
                getattr(self, "on_" + kind)(data)
        if self.closing and (self.worker is None or time.perf_counter() > self.close_by):
            self.root.destroy()
            return
        if self.tabs.index("current") == 0:
            self.draw_live()
        self.update_telemetry()
        self.root.after(40, self.tick)

    def on_log(self, text):
        self.log(text)

    def on_connected(self, params):
        self.connected = True
        self.initial = dict(params)
        self.on_synced(params)
        self.state_lbl.configure(text=f"Connected to {self.worker.port}")
        self.log(f"Connected to {self.worker.port}.")
        self.update_controls()

    def on_disconnected(self, reason):
        was_connected = self.connected
        port = self.worker.port
        self.worker = None
        self.connected = self.busy = self.testing = False
        self.status = {}
        self.state_lbl.configure(text="Not connected")
        self.alarm_lbl.configure(text="")
        self.update_controls()
        if self.closing:
            return
        if not reason:
            self.log("Disconnected.")
        elif was_connected:
            self.error(f"Connection to {port} lost: {reason}")
        else:
            self.error(f"Could not connect to {port}: {reason}\n\nCheck the port, address and "
                       "baud rate (19200 from the factory), and that the RS485 side of the "
                       "motor has 5 V.")

    def on_params(self, params):
        self.params = params
        for k, v in params.items():
            self.drive_lbl[k].configure(text=v)

    def on_synced(self, params):
        self.on_params(params)
        self.set_new(params)

    def on_status(self, st):
        self.status = st
        a = st["alarm"]
        self.alarm_lbl.configure(text=f"⚠ Alarm 0x{a:02X}: {core.ALARMS.get(a, 'unknown')}"
                                 if a else "")
        if not self.testing and self.connected and not self.closing:
            self.state_lbl.configure(
                text=f"Connected to {self.worker.port}     Motor {'on' if st['drv_en'] else 'off'}"
                     f"     Control: {'Modbus' if st['mb_en'] else 'step/dir input'}"
                     f"     {'Homed' if self.homed else 'Not homed'}")
        self.update_controls()

    def on_progress(self, data):
        i, n, gains = data
        what = ", ".join(f"{PARAMS[k][0]} {v}" for k, v in gains.items()) or "current settings"
        self.state_lbl.configure(text=f"Testing {i + 1} of {n}: {what}")

    def on_result(self, data):
        self.add_result(*data)

    def on_test_done(self, error):
        self.state_lbl.configure(text="Test stopped" if error else "Test finished")
        if self.new_results:
            self.kind.set(self.results[self.new_results[0]].kind)
            self.fill_table(self.new_results)
            if not error:
                self.tabs.select(1)
        if error and error != "stopped by user" and not self.closing:
            self.root.after_idle(self.error, f"Test stopped: {error}")

    def on_homed(self, data):
        self.homed = data
        self.zero = data[0]
        self.log(f"Homed. Home is {core.HOME_BACKOFF_MM:g} mm from the end stop and is now 0 mm "
                 "in the live graph.")
        if not self.rail.get().strip():
            self.log("Tests are kept off this end stop only: enter the rail length to guard the "
                     "other end too.")

    def on_failed(self, text):
        self.root.after_idle(self.error, text)

    def on_idle(self, _):
        self.busy = not self.worker.commands.empty()
        self.testing = False
        self.update_controls()


def run(args):
    try:
        root = tk.Tk(className="AimTune")
    except tk.TclError as e:
        raise SystemExit(f"cannot open a window: {e}")
    App(root, args)
    root.mainloop()


if __name__ == "__main__":
    core.main()
