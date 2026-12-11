"""
dashboard.py
Guided, single-screen dashboard for the Reverse Indenter (tkinter).

Layout
  Top bar   : live Force / Position / Cycle readouts, status, E-STOP (Esc key).
  Left      : three numbered steps (1 Zero sensor -> 2 Go to start -> 3 Run),
              test settings in mm and seconds, Save results, and a collapsed
              "Advanced" panel (home position, jog, live force, read position).
  Right     : tabs for Force & position vs time, Force vs depth, and the Log.

Behaviour
  * Each step's button only lights up when it is that step's turn; finished
    steps show a check mark.
  * Settings are validated as you type and remembered between sessions.
  * Every hardware action runs in a worker thread; E-STOP is always available.
  * Colors come from theme.py ("light" by default, "dark" via --theme dark).
    Buttons are drawn as labels so the colors also show on macOS.
"""

import json
import os
import queue
import threading
import time
import tkinter as tk
from datetime import datetime
from tkinter import filedialog, messagebox, ttk
from typing import Callable, Dict, Optional

from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

import config
from cycle_engine import EmergencyStop, ReverseCycleEngine, ReverseSystemState
from hardware import ForceDAQ, MotorDriver
from theme import FONT, MONO, THEMES

SETTINGS_PATH = os.path.join(os.path.expanduser("~"), ".reverse_indenter_settings.json")
# v2: default speed doubled (stroke time 4 s -> 2 s) and default sample name changed.
# Settings saved by an older version drop those keys so the new defaults apply.
SETTINGS_VERSION = 2
DEFAULT_SAMPLE_NAME = "BioDesign Sample"


# =============================================================================
# Small widgets
# =============================================================================
class FlatButton(tk.Label):
    """A colored, flat button that looks the same on Windows and macOS."""

    def __init__(self, master, text: str, command: Callable[[], None], c: Dict[str, str],
                 kind: str = "accent", size: int = 11, bold: bool = True, pady: int = 8, **kw):
        self.c, self.kind, self.command = c, kind, command
        self._enabled = True
        super().__init__(master, text=text, cursor="hand2", padx=14, pady=pady,
                         font=(FONT, size, "bold" if bold else "normal"), **kw)
        self.bind("<Button-1>", self._click)
        self.bind("<Enter>", lambda e: self._paint(hover=True))
        self.bind("<Leave>", lambda e: self._paint())
        self._paint()

    def _colors(self, hover: bool):
        c = self.c
        if not self._enabled:
            return c["disabled_bg"], c["disabled_text"]
        if self.kind == "danger":
            return (c["danger_hover"] if hover else c["danger"]), "#FFFFFF"
        if self.kind == "warn":
            return (c["warn_bg"], c["warn"]) if not hover else (c["warn"], "#FFFFFF")
        if self.kind == "ghost":
            return (c["border"] if hover else c["panel"]), c["text"]
        return (c["accent_hover"] if hover else c["accent"]), c["accent_text"]

    def _paint(self, hover: bool = False) -> None:
        bg, fg = self._colors(hover)
        self.config(bg=bg, fg=fg, cursor="hand2" if self._enabled else "arrow")

    def _click(self, _e=None) -> None:
        if self._enabled:
            self.command()

    def set_enabled(self, on: bool) -> None:
        if on != self._enabled:
            self._enabled = on
            self._paint()

    def set_text(self, text: str) -> None:
        if self.cget("text") != text:
            self.config(text=text)


class StepCard(tk.Frame):
    """Numbered card: badge + title + hint + a body frame for controls."""

    def __init__(self, master, number: int, title: str, c: Dict[str, str]):
        super().__init__(master, bg=c["panel"], highlightthickness=1,
                         highlightbackground=c["border"], padx=12, pady=10)
        self.c = c
        head = tk.Frame(self, bg=c["panel"])
        head.pack(fill=tk.X)
        self.badge = tk.Label(head, text=str(number), width=2, font=(FONT, 11, "bold"),
                              bg=c["border"], fg=c["text"])
        self.badge.pack(side=tk.LEFT)
        self.number = number
        tk.Label(head, text=title, font=(FONT, 12, "bold"), bg=c["panel"],
                 fg=c["text"]).pack(side=tk.LEFT, padx=(8, 0))
        self.hint = tk.Label(self, text="", font=(FONT, 9), bg=c["panel"], fg=c["muted"],
                             anchor="w", justify=tk.LEFT, wraplength=360)
        self.hint.pack(fill=tk.X, pady=(4, 6))
        self.body = tk.Frame(self, bg=c["panel"])
        self.body.pack(fill=tk.X)

    def set_state(self, state: str, hint: str) -> None:
        """state: 'todo' | 'active' | 'done'"""
        c = self.c
        if state == "done":
            self.badge.config(text="✓", bg=c["ok"], fg="#FFFFFF")
            self.config(highlightbackground=c["border"])
        elif state == "active":
            self.badge.config(text=str(self.number), bg=c["accent"], fg="#FFFFFF")
            self.config(highlightbackground=c["accent"])
        else:
            self.badge.config(text=str(self.number), bg=c["border"], fg=c["muted"])
            self.config(highlightbackground=c["border"])
        if self.hint.cget("text") != hint:
            self.hint.config(text=hint)


# =============================================================================
# Dashboard
# =============================================================================
class ReverseIndenterDashboard:
    def __init__(self, root: tk.Tk, motor: Optional[MotorDriver] = None,
                 daq: Optional[ForceDAQ] = None, title_suffix: str = "",
                 theme: str = "light", settings_path: str = SETTINGS_PATH):
        self.root = root
        self.c = THEMES.get(theme, THEMES["light"])
        self.settings_path = settings_path
        self.root.title("Reverse Indenter" + title_suffix)
        self.root.geometry("1320x820")
        self.root.minsize(1180, 740)
        self.root.configure(bg=self.c["bg"])

        self.state = ReverseSystemState()
        self.motor = motor or MotorDriver()
        self.daq = daq or ForceDAQ()
        self.engine = ReverseCycleEngine(self.state, self.motor, self.daq,
                                         log_callback=self._enqueue_log)

        self._ui_queue: "queue.Queue[tuple]" = queue.Queue()
        self._live_monitor_running = False
        self._live_thread: Optional[threading.Thread] = None
        self._plotted_n = -1
        self._params_ok = False
        self._last_metrics: Optional[dict] = None
        self._action = ""          # name of the running action, for the status pill
        self._advanced_open = False

        self._style_ttk()
        self._build_vars()
        self._build_ui()
        self._on_params_changed()
        self._enqueue_log("Ready. Follow steps 1 → 2 → 3 on the left.")

        self.root.bind_all("<Escape>", lambda e: self._on_estop())
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.after(100, self._ui_tick)

    # ------------------------------------------------------------------ setup
    def _style_ttk(self) -> None:
        c = self.c
        st = ttk.Style(self.root)
        try:
            st.theme_use("clam")   # the only built-in theme that honours colors everywhere
        except tk.TclError:
            pass
        st.configure("TNotebook", background=c["bg"], borderwidth=0)
        st.configure("TNotebook.Tab", background=c["bg"], foreground=c["muted"],
                     padding=(14, 6), font=(FONT, 10, "bold"), borderwidth=0)
        st.map("TNotebook.Tab", background=[("selected", c["panel"])],
               foreground=[("selected", c["accent"])])
        st.configure("Cycle.Horizontal.TProgressbar", troughcolor=c["topbar"],
                     background=c["accent"], bordercolor=c["topbar"],
                     lightcolor=c["accent"], darkcolor=c["accent"])
        st.configure("TCheckbutton", background=c["panel"], foreground=c["text"],
                     font=(FONT, 9))

    def _build_vars(self) -> None:
        s = self._load_settings()
        self.var_home = tk.StringVar(value=str(s.get("home_steps", config.DEFAULT_HOME_STEPS)))
        self.var_stroke_mm = tk.StringVar(value=str(s.get("stroke_mm", config.DEFAULT_STROKE_MM)))
        self.var_stroke_time = tk.StringVar(value=str(s.get("stroke_time_s", config.DEFAULT_STROKE_TIME_S)))
        self.var_dwell_time = tk.StringVar(value=str(s.get("dwell_time_s", config.DEFAULT_DWELL_TIME_S)))
        self.var_cycles = tk.StringVar(value=str(s.get("cycles", config.DEFAULT_CYCLES)))
        self.var_cutoff = tk.StringVar(value=str(s.get("force_cutoff_g", config.DEFAULT_FORCE_CUTOFF_G)))
        self.var_auto_home = tk.BooleanVar(value=bool(s.get("auto_return_home", True)))
        self.var_sample = tk.StringVar(value=str(s.get("sample_name", DEFAULT_SAMPLE_NAME)))
        self.var_jog = tk.StringVar(value=str(s.get("jog_steps", 400)))
        self._last_dir = s.get("last_dir", os.path.expanduser("~"))
        for v in (self.var_home, self.var_stroke_mm, self.var_stroke_time, self.var_dwell_time,
                  self.var_cycles, self.var_cutoff):
            v.trace_add("write", lambda *_: self._on_params_changed())
        self.var_auto_home.trace_add("write", lambda *_: self._on_params_changed())

    def _load_settings(self) -> dict:
        try:
            with open(self.settings_path, "r", encoding="utf-8") as fh:
                data = json.load(fh)
        except Exception:  # noqa: BLE001 - first run or unreadable file
            return {}
        if not isinstance(data, dict):
            return {}
        if data.get("version", 1) < SETTINGS_VERSION:
            for key in ("stroke_time_s", "dwell_time_s"):
                data.pop(key, None)
            if data.get("sample_name") in (None, "", "SAMPLE"):
                data.pop("sample_name", None)
        return data

    def _save_settings(self) -> None:
        data = {
            "version": SETTINGS_VERSION,
            "home_steps": self.var_home.get(), "stroke_mm": self.var_stroke_mm.get(),
            "stroke_time_s": self.var_stroke_time.get(), "dwell_time_s": self.var_dwell_time.get(),
            "cycles": self.var_cycles.get(), "force_cutoff_g": self.var_cutoff.get(),
            "auto_return_home": bool(self.var_auto_home.get()),
            "sample_name": self.var_sample.get(), "jog_steps": self.var_jog.get(),
            "last_dir": self._last_dir,
        }
        try:
            with open(self.settings_path, "w", encoding="utf-8") as fh:
                json.dump(data, fh, indent=2)
        except OSError:
            pass

    # --------------------------------------------------------------- layout
    def _build_ui(self) -> None:
        c = self.c
        self._build_topbar()
        # status bar is packed before the body so the body can never cover it
        self.lbl_statusbar = tk.Label(self.root, text="", anchor="w", font=(FONT, 9),
                                      bg=c["panel"], fg=c["muted"], padx=14, pady=4)
        self.lbl_statusbar.pack(fill=tk.X, side=tk.BOTTOM)

        body = tk.Frame(self.root, bg=c["bg"], padx=14, pady=12)
        body.pack(fill=tk.BOTH, expand=True)

        # Left column (scrolls if the window is short)
        left_outer = tk.Frame(body, bg=c["bg"], width=410)
        left_outer.pack(side=tk.LEFT, fill=tk.Y)
        left_outer.pack_propagate(False)
        canvas = tk.Canvas(left_outer, bg=c["bg"], highlightthickness=0, width=400)
        canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        left = tk.Frame(canvas, bg=c["bg"])
        win = canvas.create_window((0, 0), window=left, anchor="nw")
        left.bind("<Configure>", lambda e: canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.bind("<Configure>", lambda e: canvas.itemconfigure(win, width=e.width))
        canvas.bind_all("<MouseWheel>", lambda e: canvas.yview_scroll(int(-e.delta / 120) or
                                                                     (-1 if e.delta > 0 else 1), "units"))

        self._build_steps(left)
        self._build_settings(left)
        self._build_advanced(left)

        right = tk.Frame(body, bg=c["bg"])
        right.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(14, 0))
        self._build_plots(right)

    def _readout(self, parent, label: str, big: int):
        c = self.c
        box = tk.Frame(parent, bg=c["topbar"])
        box.pack(side=tk.LEFT, padx=(0, 34))
        tk.Label(box, text=label, font=(FONT, 9, "bold"), bg=c["topbar"],
                 fg=c["topbar_muted"]).pack(anchor="w")
        val = tk.Label(box, text="--", font=(FONT, big, "bold"), bg=c["topbar"],
                       fg=c["topbar_text"])
        val.pack(anchor="w")
        sub = tk.Label(box, text="", font=(FONT, 9), bg=c["topbar"], fg=c["topbar_muted"])
        sub.pack(anchor="w")
        return val, sub

    def _build_topbar(self) -> None:
        c = self.c
        bar = tk.Frame(self.root, bg=c["topbar"], padx=18, pady=10)
        bar.pack(fill=tk.X)

        self.btn_estop = FlatButton(bar, "■  E-STOP  (Esc)", self._on_estop, c, kind="danger",
                                    size=14, pady=14)
        self.btn_estop.pack(side=tk.RIGHT)
        self.btn_reset = FlatButton(bar, "Reset E-Stop", self._on_reset_estop, c, kind="warn",
                                    size=10)
        # packed only while latched

        title = tk.Frame(bar, bg=c["topbar"])
        title.pack(side=tk.LEFT, padx=(0, 34))
        tk.Label(title, text="Reverse Indenter", font=(FONT, 15, "bold"), bg=c["topbar"],
                 fg=c["topbar_text"]).pack(anchor="w")
        self.lbl_pill = tk.Label(title, text="", font=(FONT, 9, "bold"), padx=8, pady=2)
        self.lbl_pill.pack(anchor="w", pady=(4, 0))

        self.val_force, self.sub_force = self._readout(bar, "FORCE", 26)
        self.val_pos, self.sub_pos = self._readout(bar, "DEPTH FROM HOME", 20)
        cyc_box = tk.Frame(bar, bg=c["topbar"])
        cyc_box.pack(side=tk.LEFT)
        tk.Label(cyc_box, text="CYCLE", font=(FONT, 9, "bold"), bg=c["topbar"],
                 fg=c["topbar_muted"]).pack(anchor="w")
        self.val_cycle = tk.Label(cyc_box, text="–", font=(FONT, 20, "bold"), bg=c["topbar"],
                                  fg=c["topbar_text"])
        self.val_cycle.pack(anchor="w")
        self.progress = ttk.Progressbar(cyc_box, style="Cycle.Horizontal.TProgressbar",
                                        length=150, maximum=100)
        self.progress.pack(anchor="w", pady=(2, 0))

    def _entry(self, parent, var, width=8):
        c = self.c
        return tk.Entry(parent, textvariable=var, width=width, font=(FONT, 11), justify=tk.RIGHT,
                        bg=c["panel"], fg=c["text"], insertbackground=c["text"], relief=tk.FLAT,
                        highlightthickness=1, highlightbackground=c["border"],
                        highlightcolor=c["accent"])

    def _build_steps(self, left) -> None:
        c = self.c
        self.card1 = StepCard(left, 1, "Zero the force sensor", c)
        self.card1.pack(fill=tk.X, pady=(0, 10))
        self.btn_zero = FlatButton(self.card1.body, "Zero sensor", self._on_tare, c)
        self.btn_zero.pack(fill=tk.X)

        self.card2 = StepCard(left, 2, "Go to the start point", c)
        self.card2.pack(fill=tk.X, pady=(0, 10))
        self.btn_start_pt = FlatButton(self.card2.body, "Move to start point", self._on_move_farthest, c)
        self.btn_start_pt.pack(fill=tk.X)

        self.card3 = StepCard(left, 3, "Run the test", c)
        self.card3.pack(fill=tk.X, pady=(0, 10))
        row = tk.Frame(self.card3.body, bg=c["panel"])
        row.pack(fill=tk.X)
        self.btn_run = FlatButton(row, "▶  Start test", self._on_start_cycle, c)
        self.btn_run.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 6))
        self.btn_stop = FlatButton(row, "Stop", self._on_stop, c, kind="warn")
        self.btn_stop.pack(side=tk.LEFT)
        self.lbl_result = tk.Label(self.card3.body, text="", font=(MONO, 9), bg=c["panel"],
                                   fg=c["text"], justify=tk.LEFT, anchor="w")
        self.lbl_result.pack(fill=tk.X, pady=(8, 0))

        save = tk.Frame(self.card3.body, bg=c["panel"])
        save.pack(fill=tk.X, pady=(8, 0))
        tk.Label(save, text="Sample name", font=(FONT, 9), bg=c["panel"],
                 fg=c["muted"]).pack(side=tk.LEFT)
        self._entry(save, self.var_sample, width=14).pack(side=tk.LEFT, padx=6)
        self.btn_save = FlatButton(save, "Save results…", self._on_export, c, kind="ghost",
                                   size=10, pady=4)
        self.btn_save.config(highlightthickness=1, highlightbackground=c["border"])
        self.btn_save.pack(side=tk.LEFT, fill=tk.X, expand=True)

    def _build_settings(self, left) -> None:
        c = self.c
        card = tk.Frame(left, bg=c["panel"], highlightthickness=1,
                        highlightbackground=c["border"], padx=12, pady=10)
        card.pack(fill=tk.X, pady=(0, 10))
        tk.Label(card, text="Test settings", font=(FONT, 12, "bold"), bg=c["panel"],
                 fg=c["text"]).pack(anchor="w")
        grid = tk.Frame(card, bg=c["panel"])
        grid.pack(fill=tk.X, pady=(6, 0))
        rows = [
            ("Indent depth", self.var_stroke_mm, "mm"),
            ("Stroke time", self.var_stroke_time, "s"),
            ("Time per move", self.var_dwell_time, "s"),
            ("Cycles", self.var_cycles, ""),
            ("Force limit", self.var_cutoff, "g"),
        ]
        for r, (label, var, unit) in enumerate(rows):
            tk.Label(grid, text=label, font=(FONT, 10), bg=c["panel"], fg=c["text"],
                     anchor="w").grid(row=r, column=0, sticky="w", pady=3)
            self._entry(grid, var).grid(row=r, column=1, padx=8, pady=3)
            tk.Label(grid, text=unit, font=(FONT, 10), bg=c["panel"],
                     fg=c["muted"]).grid(row=r, column=2, sticky="w")
        grid.columnconfigure(0, weight=1)
        self.lbl_calc = tk.Label(card, text="", font=(FONT, 9), bg=c["panel"], fg=c["muted"],
                                 justify=tk.LEFT, anchor="w", wraplength=360)
        self.lbl_calc.pack(fill=tk.X, pady=(6, 0))
        ttk.Checkbutton(card, text="Return to home when the test ends",
                        variable=self.var_auto_home).pack(anchor="w", pady=(6, 0))

    def _build_advanced(self, left) -> None:
        c = self.c
        self.btn_adv = FlatButton(left, "▸  Advanced", self._toggle_advanced, c, kind="ghost",
                                  size=10, bold=False, pady=4)
        self.btn_adv.config(anchor="w")
        self.btn_adv.pack(fill=tk.X)
        self.adv = tk.Frame(left, bg=c["panel"], highlightthickness=1,
                            highlightbackground=c["border"], padx=12, pady=10)

        r1 = tk.Frame(self.adv, bg=c["panel"])
        r1.pack(fill=tk.X)
        tk.Label(r1, text="Home position", font=(FONT, 10), bg=c["panel"],
                 fg=c["text"]).pack(side=tk.LEFT)
        self._entry(r1, self.var_home).pack(side=tk.LEFT, padx=8)
        tk.Label(r1, text="steps", font=(FONT, 10), bg=c["panel"], fg=c["muted"]).pack(side=tk.LEFT)

        r2 = tk.Frame(self.adv, bg=c["panel"])
        r2.pack(fill=tk.X, pady=(8, 0))
        tk.Label(r2, text="Jog", font=(FONT, 10), bg=c["panel"], fg=c["text"]).pack(side=tk.LEFT)
        self._entry(r2, self.var_jog, width=6).pack(side=tk.LEFT, padx=8)
        self.btn_jog_m = FlatButton(r2, "◂ Retract", lambda: self._on_jog(-1), c, kind="ghost",
                                    size=10, pady=4)
        self.btn_jog_m.pack(side=tk.LEFT, padx=(0, 4))
        self.btn_jog_p = FlatButton(r2, "Advance ▸", lambda: self._on_jog(1), c, kind="ghost",
                                    size=10, pady=4)
        self.btn_jog_p.pack(side=tk.LEFT)

        r3 = tk.Frame(self.adv, bg=c["panel"])
        r3.pack(fill=tk.X, pady=(8, 0))
        self.btn_home = FlatButton(r3, "Return home", self._on_return_home, c, kind="ghost",
                                   size=10, pady=4)
        self.btn_home.pack(side=tk.LEFT, padx=(0, 4))
        self.btn_read = FlatButton(r3, "Read position", self._on_read_pos, c, kind="ghost",
                                   size=10, pady=4)
        self.btn_read.pack(side=tk.LEFT, padx=(0, 4))
        self.btn_live = FlatButton(r3, "Live force: off", self._on_toggle_live, c, kind="ghost",
                                   size=10, pady=4)
        self.btn_live.pack(side=tk.LEFT)
        for b in (self.btn_jog_m, self.btn_jog_p, self.btn_home, self.btn_read, self.btn_live):
            b.config(highlightthickness=1, highlightbackground=c["border"])

        self.lbl_hw = tk.Label(self.adv, text="", font=(MONO, 8), bg=c["panel"], fg=c["muted"],
                               justify=tk.LEFT, anchor="w")
        self.lbl_hw.pack(fill=tk.X, pady=(8, 0))

    def _toggle_advanced(self) -> None:
        self._advanced_open = not self._advanced_open
        if self._advanced_open:
            self.adv.pack(fill=tk.X, pady=(4, 0))
            self.btn_adv.set_text("▾  Advanced")
        else:
            self.adv.pack_forget()
            self.btn_adv.set_text("▸  Advanced")

    def _style_axes(self, ax, xlabel: str, ylabel: str) -> None:
        c = self.c
        ax.set_facecolor(c["plot_bg"])
        ax.set_xlabel(xlabel, color=c["plot_text"], fontsize=9)
        ax.set_ylabel(ylabel, color=c["plot_text"], fontsize=9)
        ax.tick_params(colors=c["plot_text"], labelsize=8)
        ax.grid(True, color=c["plot_grid"], linewidth=0.8)
        for side, sp in ax.spines.items():
            sp.set_visible(side in ("left", "bottom"))
            sp.set_color(c["border"])

    def _build_plots(self, right) -> None:
        c = self.c
        self.notebook = ttk.Notebook(right)
        self.notebook.pack(fill=tk.BOTH, expand=True)
        tab_t = tk.Frame(self.notebook, bg=c["panel"])
        tab_xy = tk.Frame(self.notebook, bg=c["panel"])
        tab_log = tk.Frame(self.notebook, bg=c["panel"])
        self.notebook.add(tab_t, text="Force & depth vs time")
        self.notebook.add(tab_xy, text="Force vs depth")
        self.notebook.add(tab_log, text="Log")

        self.fig_t = Figure(figsize=(7, 6), dpi=100, facecolor=c["plot_fig"])
        self.ax_pos = self.fig_t.add_subplot(211)
        self.ax_frc = self.fig_t.add_subplot(212, sharex=self.ax_pos)
        self._style_axes(self.ax_pos, "", "Depth from home (mm)")
        self._style_axes(self.ax_frc, "Time (s)", "Force (g)")
        (self.line_pos,) = self.ax_pos.plot([], [], color=c["trace_pos"], lw=1.8)
        (self.line_frc,) = self.ax_frc.plot([], [], color=c["trace_force"], lw=1.8)
        self.fig_t.tight_layout(pad=1.6)
        self.canvas_t = FigureCanvasTkAgg(self.fig_t, master=tab_t)
        self.canvas_t.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        self.fig_xy = Figure(figsize=(7, 6), dpi=100, facecolor=c["plot_fig"])
        self.ax_xy = self.fig_xy.add_subplot(111)
        self._style_axes(self.ax_xy, "Depth from home (mm)", "Force (g)")
        (self.line_xy,) = self.ax_xy.plot([], [], color=c["trace_xy"], lw=1.6)
        self.fig_xy.tight_layout(pad=1.6)
        self.canvas_xy = FigureCanvasTkAgg(self.fig_xy, master=tab_xy)
        self.canvas_xy.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        self.txt_log = tk.Text(tab_log, font=(MONO, 9), state=tk.DISABLED, wrap=tk.WORD,
                               bg=c["panel"], fg=c["text"], relief=tk.FLAT, padx=10, pady=8)
        self.txt_log.pack(fill=tk.BOTH, expand=True)

    # ============================================================== helpers
    def _enqueue_log(self, msg: str) -> None:
        ts = datetime.now().strftime("%H:%M:%S")
        self._ui_queue.put(("log", f"[{ts}] {msg}"))

    def _run_worker(self, title: str, fn: Callable[[], object],
                    on_result: Optional[Callable[[object], None]] = None) -> None:
        self._stop_live_monitor_if_running()
        self.state.is_busy = True
        self._action = title

        def _worker() -> None:
            try:
                result = fn()
                if on_result is not None:
                    self._ui_queue.put(("call", on_result, result))
            except EmergencyStop as exc:
                self._enqueue_log(f"[{title}] {exc}")
            except Exception as exc:  # noqa: BLE001
                self._enqueue_log(f"[{title} error] {exc}")
                self._ui_queue.put(("error", f"{title} failed", str(exc)))
            finally:
                self._ui_queue.put(("busy_done",))

        threading.Thread(target=_worker, daemon=True, name=title).start()

    def _stop_live_monitor_if_running(self) -> None:
        if self._live_monitor_running:
            self._live_monitor_running = False
            if self._live_thread and self._live_thread.is_alive():
                self._live_thread.join(timeout=1.5)
            self.daq.stop_stream()

    def _on_params_changed(self) -> None:
        """Validates and applies settings as the user types; shows the result inline."""
        if self.state.is_busy:
            return
        try:
            self.engine.apply_parameters(
                home_steps=int(self.var_home.get()),
                stroke_mm=float(self.var_stroke_mm.get()),
                stroke_time_s=float(self.var_stroke_time.get()),
                dwell_time_s=float(self.var_dwell_time.get()),
                cycles=int(self.var_cycles.get()),
                force_cutoff_g=float(self.var_cutoff.get()),
                auto_return_home=bool(self.var_auto_home.get()),
            )
            period, hold = self.engine.command_period_s()
            st = self.state
            hold_txt = (f"holds {hold:.1f} s at each end" if hold > 0.05
                        else "no hold at the ends (time per move ≤ travel time)")
            self.lbl_calc.config(fg=self.c["muted"], text=(
                f"Start point {st.farthest_steps} steps ({st.farthest_steps / config.STEPS_PER_MM:.3f} mm). "
                f"Speed {st.speed_steps_s / config.STEPS_PER_MM:.2f} mm/s. "
                f"Each move {period:.1f} s, {hold_txt}. "
                f"Total ≈ {period * 2 * st.cycles / 60:.1f} min."))
            self._params_ok = True
        except ValueError as exc:
            msg = str(exc)
            if "invalid literal" in msg or "could not convert" in msg:
                msg = "Please enter numbers only (cycles and home position are whole numbers)."
            self.lbl_calc.config(fg=self.c["danger"], text=msg)
            self._params_ok = False
        except RuntimeError:
            pass

    def _params_ready(self) -> bool:
        if not self._params_ok:
            messagebox.showerror("Check settings", self.lbl_calc.cget("text"))
        return self._params_ok

    # ============================================================== actions
    def _on_tare(self) -> None:
        if self.state.is_busy:
            return
        st = self.state
        if st.live_pos_measured and st.live_pos_steps > st.home_steps + 50:
            if not messagebox.askyesno(
                    "Zero away from home?",
                    f"The tip is at {st.live_pos_steps} steps, past home ({st.home_steps}).\n"
                    "Zeroing while touching the sample gives a wrong zero.\n\nZero anyway?"):
                return

        def _done(v_zero: object) -> None:
            self.state.live_force_g = 0.0
            sd = self.daq.last_static_std
            noise = (f" (noise {sd * 1000:.2f} mV = {sd * self.daq.grams_per_volt:.1f} g RMS)"
                     if sd is not None else "")
            self._enqueue_log(f"[Zero] Sensor zeroed at {v_zero:.5f} V{noise}.")
            if self.daq.tare_near_floor():
                messagebox.showwarning(
                    "Sensor output at 0 V",
                    f"The unloaded output is {v_zero:.4f} V, at the amplifier's 0 V floor.\n"
                    "Small forces will read as 0 g. Consider offsetting the UAB-3000 zero so the "
                    "unloaded output is slightly positive.")

        self._run_worker("Zero sensor", self.daq.tare_baseline, _done)

    def _on_move_farthest(self) -> None:
        if self.state.is_busy or not self._params_ready():
            return
        self._save_settings()
        self._run_worker("Move to start point", self.engine.move_to_farthest_start)

    def _on_start_cycle(self) -> None:
        if self.state.is_busy or not self._params_ready():
            return
        self._save_settings()
        self._plotted_n = -1
        self._last_metrics = None
        self.lbl_result.config(text="")
        self._run_worker("Test", self.engine.run_reverse_cycles, self._show_summary)

    def _show_summary(self, m: object) -> None:
        self._last_metrics = m
        fmt = ReverseCycleEngine._fmt
        txt = (f"Peak force      {m['max_force_g']:.1f} g\n"
               f"Loading k       {fmt(m['loading_stiffness_g_mm'])} g/mm\n"
               f"Unloading k     {fmt(m['unloading_stiffness_g_mm'])} g/mm\n"
               f"Samples         {m['samples']}")
        if m["clamped_fraction"] > 0.01:
            txt += f"\n⚠ {m['clamped_fraction'] * 100:.0f}% of samples at the 0 V floor"
        self.lbl_result.config(text=txt)

    def _on_stop(self) -> None:
        if not self.state.is_busy:
            return
        self.state.stop_requested = True
        self._enqueue_log("[Stop] Finishing the current move (force still monitored), then stopping.")

    def _on_estop(self) -> None:
        self._enqueue_log("[E-STOP] Sending halt…")

        def _fn() -> None:
            if self.engine.emergency_stop():
                self._enqueue_log("[E-STOP] Halt sent. Press Reset E-Stop before moving again.")
            else:
                self._enqueue_log("[E-STOP] FAILED to send halt. Use the controller's hardware stop!")
                self._ui_queue.put(("error", "E-STOP FAILED",
                                    "Could not send the halt command. Use the hardware stop."))

        threading.Thread(target=_fn, daemon=True, name="estop").start()

    def _on_reset_estop(self) -> None:
        try:
            self.engine.reset_emergency_stop()
            self._enqueue_log("[E-STOP] Reset. Check the sample, then continue from step 2.")
        except Exception as exc:  # noqa: BLE001
            messagebox.showerror("Reset E-Stop", str(exc))

    def _on_export(self) -> None:
        if self.state.is_busy or not self.state.time_s:
            return
        name = "_".join(self.var_sample.get().split())   # "BioDesign Sample" -> "BioDesign_Sample"
        name = "".join(ch for ch in name if ch.isalnum() or ch in "-_") or "BioDesign_Sample"
        chosen = filedialog.asksaveasfilename(
            parent=self.root, title="Save results",
            initialdir=self._last_dir,
            initialfile=f"{name}_{datetime.now().strftime('%Y%m%d_%H%M%S')}",
            filetypes=[("CSV + MATLAB raw file", "*"), ("CSV file", "*.csv")])
        if not chosen:
            return
        try:
            paths = self.engine.export_data(chosen)
            self._last_dir = os.path.dirname(chosen)
            self._save_settings()
            self._enqueue_log("[Saved] " + " | ".join(paths))
            messagebox.showinfo("Saved", "Saved:\n\n" + "\n".join(os.path.basename(p) for p in paths)
                                + f"\n\nin {self._last_dir}")
        except Exception as exc:  # noqa: BLE001
            self._enqueue_log(f"[Save error] {exc}")
            messagebox.showerror("Save failed", str(exc))

    def _on_toggle_live(self) -> None:
        if self.state.is_busy:
            return
        if self._live_monitor_running:
            self._stop_live_monitor_if_running()
            self._enqueue_log("[Live force] Off.")
            return
        self._live_monitor_running = True
        self._enqueue_log("[Live force] On.")

        def _worker() -> None:
            try:
                self.daq.start_stream()
                while self._live_monitor_running:
                    v, f = self.daq.read_live(check_safety=False)
                    self.state.live_voltage_v, self.state.live_force_g = v, f
                    self.state.live_clamped = self.daq.last_clamped
                    time.sleep(0.10)
            except Exception as exc:  # noqa: BLE001
                self._ui_queue.put(("error", "Live force error", str(exc)))
            finally:
                self.daq.stop_stream()
                self._live_monitor_running = False

        self._live_thread = threading.Thread(target=_worker, daemon=True)
        self._live_thread.start()

    def _on_read_pos(self) -> None:
        if self.state.is_busy:
            return

        def _fn() -> None:
            pos = self.motor.read_position()
            self.state.live_pos_steps, self.state.live_pos_measured = pos, True
            self.state.ready_at_farthest = (
                abs(pos - self.state.farthest_steps) <= config.ARRIVAL_TOLERANCE_STEPS)
            self._enqueue_log(f"[Position] {pos} steps ({pos / config.STEPS_PER_MM:.3f} mm).")

        self._run_worker("Read position", _fn)

    def _on_return_home(self) -> None:
        if self.state.is_busy or not self._params_ready():
            return

        def _fn() -> None:
            self._enqueue_log(f"[Home] At {self.engine.return_home()} steps.")

        self._run_worker("Return home", _fn)

    def _on_jog(self, sign: int) -> None:
        if self.state.is_busy:
            return
        try:
            amt = int(self.var_jog.get()) * sign
        except ValueError:
            messagebox.showerror("Jog", "Jog amount must be a whole number of steps.")
            return
        if amt == 0:
            return

        def _fn() -> None:
            pos = self.engine.manual_move(amt, label="Jog")
            self._enqueue_log(f"[Jog] {amt:+d} steps → {pos} steps.")

        self._run_worker("Jog", _fn)

    # ============================================================ refresh
    def _ui_tick(self) -> None:
        try:
            self._drain_queue()
            self._refresh_status()
            self._refresh_plots()
        except Exception as exc:  # noqa: BLE001 - never let the tick loop die
            print(f"UI tick error: {exc}")
        finally:
            self.root.after(100, self._ui_tick)

    def _drain_queue(self) -> None:
        while True:
            try:
                item = self._ui_queue.get_nowait()
            except queue.Empty:
                return
            kind = item[0]
            if kind == "log":
                self.txt_log.config(state=tk.NORMAL)
                self.txt_log.insert(tk.END, item[1] + "\n")
                self.txt_log.see(tk.END)
                self.txt_log.config(state=tk.DISABLED)
                self.lbl_statusbar.config(text=item[1])
            elif kind == "busy_done":
                self.state.is_busy = False
                self._action = ""
                self._on_params_changed()
            elif kind == "call":
                item[1](item[2])
            elif kind == "error":
                messagebox.showerror(item[1], item[2])

    def _pill(self, text: str, fg: str, bg: str) -> None:
        self.lbl_pill.config(text=text, fg=fg, bg=bg)

    def _refresh_status(self) -> None:
        c, st = self.c, self.state
        busy = st.is_busy
        estop = st.emergency_stop or self.motor.emergency_stopped
        tared = self.daq.is_tared
        ready = st.ready_at_farthest
        has_data = bool(st.time_s)

        # --- readouts ---
        f = st.live_force_g
        near_limit = f >= 0.9 * st.force_cutoff_g
        self.val_force.config(text=f"{f:.1f} g", fg=c["danger"] if near_limit else c["topbar_text"])
        self.sub_force.config(text=("at 0 V floor" if st.live_clamped else
                                    f"limit {st.force_cutoff_g:.0f} g"))
        depth = (st.live_pos_steps - st.home_steps) / config.STEPS_PER_MM
        if busy or st.live_pos_measured:
            self.val_pos.config(text=f"{depth:+.3f} mm")
            self.sub_pos.config(text=f"{st.live_pos_steps} steps" +
                                ("" if st.live_pos_measured else " (est.)"))
        else:
            self.val_pos.config(text="—")
            self.sub_pos.config(text="not read yet (Advanced → Read position)")
        cyc_now = st.cycle_num[-1] if (has_data and st.cycle_num) else 0
        self.val_cycle.config(text=f"{cyc_now} / {st.cycles}" if has_data else f"– / {st.cycles}")
        if has_data and st.phase:
            done_half = 2 * (cyc_now - 1) + (1 if st.phase[-1] == "Pull_To_Home" else 2)
            self.progress["value"] = 100.0 * max(0, done_half - (1 if busy else 0)) / (2 * st.cycles)
        else:
            self.progress["value"] = 0

        # --- status pill & E-stop ---
        if estop:
            self._pill("E-STOP LATCHED", "#FFFFFF", c["danger"])
            if not self.btn_reset.winfo_ismapped():
                self.btn_reset.pack(side=tk.RIGHT, padx=(0, 10))
        else:
            if self.btn_reset.winfo_ismapped():
                self.btn_reset.pack_forget()
            if busy:
                self._pill(f"● {self._action}…", "#FFFFFF", c["accent"])
            elif ready:
                self._pill("READY TO RUN", "#FFFFFF", c["ok"])
            else:
                self._pill("IDLE", c["topbar_text"], c["topbar"])
        self.btn_reset.set_enabled(estop and not busy)

        # --- guided steps ---
        can = not busy and not estop
        self.card1.set_state("done" if tared else "active",
                             f"Zeroed at {self.daq.v_tare:.4f} V. Zero again any time the tip is at home "
                             "and not touching." if tared else
                             "With the tip at home and not touching the sample, press Zero.")
        self.btn_zero.set_enabled(can)

        s2 = "done" if ready else ("active" if tared else "todo")
        self.card2.set_state(s2, (f"At the start point ({st.farthest_steps} steps)." if ready else
                                  f"Moves the tip to home + indent depth = {st.farthest_steps} steps, "
                                  "watching the force on the way." if tared else
                                  "Do step 1 first."))
        self.btn_start_pt.set_enabled(can and tared and self._params_ok)

        running = busy and self._action == "Test"
        s3 = "active" if (ready or running) else ("done" if has_data else "todo")
        self.card3.set_state(s3, ("Running. Stop finishes the current move, then returns home."
                                  if running else
                                  f"Runs {st.cycles} cycles: start point → home → start point."
                                  if ready else
                                  "Done. Save the results, or go back to step 2 to test again."
                                  if has_data else "Do step 2 first."))
        self.btn_run.set_enabled(can and ready and self._params_ok)
        self.btn_stop.set_enabled(busy)
        self.btn_save.set_enabled(not busy and has_data)

        for b in (self.btn_jog_m, self.btn_jog_p, self.btn_home, self.btn_read):
            b.set_enabled(can)
        self.btn_live.set_enabled(not busy)
        self.btn_live.set_text("Live force: on" if self._live_monitor_running else "Live force: off")
        tare = f"{self.daq.v_tare:.5f} V" if tared else "not set"
        self.lbl_hw.config(text=f"DAQ {st.live_voltage_v:.5f} V | zero {tare}\n"
                                f"{config.COM_PORT} · {config.DAQ_CHANNEL} · {config.GRAMS_PER_VOLT} g/V")

    def _refresh_plots(self) -> None:
        t_arr, _s, d_arr, f_arr = self.state.snapshot_arrays()
        if len(t_arr) == self._plotted_n:
            return
        self._plotted_n = len(t_arr)
        self.line_pos.set_data(t_arr, d_arr)
        self.line_frc.set_data(t_arr, f_arr)
        self.line_xy.set_data(d_arr, f_arr)
        for ax in (self.ax_pos, self.ax_frc, self.ax_xy):
            ax.relim()
            ax.autoscale_view()
        self.canvas_t.draw_idle()
        self.canvas_xy.draw_idle()

    def _on_close(self) -> None:
        if self.state.is_busy:
            if not messagebox.askyesno("Indenter is moving",
                                       "An action is still running. Stop the motor and close?"):
                return
            self.engine.emergency_stop()
        self._save_settings()
        self._stop_live_monitor_if_running()
        self.state.stop_requested = True
        self.daq.stop_stream()
        self.root.destroy()
