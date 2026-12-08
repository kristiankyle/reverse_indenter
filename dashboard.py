"""
dashboard.py
Control & Real-Time Acquisition Dashboard for the Reverse Indenter System (tkinter).

Changes from the previous version:
  * No serial or DAQ I/O on the Tk main thread. Jog, Read Pos and Tare used to
    block the GUI (a jog could freeze it for 2 s, during which E-STOP could not
    be clicked). Every hardware action now runs in a worker thread.
  * E-STOP runs immediately in its own thread, stays latched, and is cleared
    with the new "Reset E-Stop" button. Jog/Return Home no longer silently clear it.
  * Jog and Return Home are force-monitored and respect the absolute travel limits.
  * Tare asks for confirmation if the stage is not at Home, and warns when the
    unloaded voltage sits on the UAB-3000's 0 V floor.
  * All motion buttons are disabled while busy; closing the window during a run
    asks first and stops the motor.
  * Plots only redraw when new samples arrive; the UI tick can no longer die on
    an exception.
"""

from datetime import datetime
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
from typing import Callable, Optional

from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

import config
from hardware import MotorDriver, ForceDAQ
from cycle_engine import ReverseSystemState, ReverseCycleEngine, EmergencyStop


class ReverseIndenterDashboard:
    def __init__(self, root: tk.Tk, motor: Optional[MotorDriver] = None,
                 daq: Optional[ForceDAQ] = None, title_suffix: str = ""):
        self.root = root
        self.root.title("Reverse Indenter Control & Acquisition System" + title_suffix)
        self.root.geometry("1260x800")
        self.root.minsize(1100, 700)

        self.state = ReverseSystemState()
        self.motor = motor or MotorDriver()
        self.daq = daq or ForceDAQ()
        self.engine = ReverseCycleEngine(
            self.state, self.motor, self.daq, log_callback=self._enqueue_log
        )

        self._ui_queue: "queue.Queue[tuple]" = queue.Queue()
        self._live_monitor_running = False
        self._live_thread: Optional[threading.Thread] = None
        self._plotted_n = -1
        self._busy_widgets = []

        self._build_ui()
        self._apply_parameters_silently()
        self._enqueue_log(
            "System ready. Step 1: Zero/Tare while unloaded at Home -> "
            "Step 2: 'Move to Farthest Point' -> Step 3: 'START REVERSE CYCLE'."
        )

        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.after(100, self._ui_tick)

    # =========================================================================
    # UI Layout
    # =========================================================================
    def _build_ui(self) -> None:
        bg = "#1b2631"
        banner = tk.Frame(self.root, bg=bg, pady=8, padx=14)
        banner.pack(fill=tk.X)

        self.lbl_force = tk.Label(banner, text="Force: 0.0 g", font=("Segoe UI", 22, "bold"),
                                  fg="#2ecc71", bg=bg)
        self.lbl_force.pack(side=tk.LEFT, padx=(0, 28))

        self.lbl_pos = tk.Label(banner, text="Pos: -- steps", font=("Segoe UI", 16, "bold"),
                                fg="#5dade2", bg=bg)
        self.lbl_pos.pack(side=tk.LEFT, padx=(0, 28))

        self.lbl_ready = tk.Label(banner, text="STATUS: NOT AT FARTHEST START",
                                  font=("Segoe UI", 11, "bold"), fg="#f4d03f", bg=bg)
        self.lbl_ready.pack(side=tk.LEFT)

        self.lbl_daq_v = tk.Label(banner, text="DAQ: 0.00000 V | Tare: --",
                                  font=("Consolas", 10), fg="#d5dbdb", bg=bg)
        self.lbl_daq_v.pack(side=tk.RIGHT)

        body = tk.Frame(self.root, padx=8, pady=8)
        body.pack(fill=tk.BOTH, expand=True)
        left = tk.Frame(body, width=420)
        left.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 10))
        left.pack_propagate(False)
        right = tk.Frame(body)
        right.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)

        # --- Panel 1: Tare & live monitor ---
        f1 = ttk.LabelFrame(left, text=f"1. Load Cell & Live Monitor ({config.DAQ_CHANNEL} | "
                                       f"{config.GRAMS_PER_VOLT} g/V)", padding=6)
        f1.pack(fill=tk.X, pady=(0, 6))
        row1 = tk.Frame(f1)
        row1.pack(fill=tk.X)
        self.btn_tare = ttk.Button(row1, text="Zero / Tare Baseline (Unloaded)", command=self._on_tare)
        self.btn_tare.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))
        self.btn_live = tk.Button(row1, text="Live Force: OFF", bg="#d6eaf8",
                                  command=self._on_toggle_live)
        self.btn_live.pack(side=tk.LEFT, fill=tk.X, expand=True)

        # --- Panel 2: Parameters ---
        f2 = ttk.LabelFrame(left, text="2. Reverse Cycle Parameters", padding=6)
        f2.pack(fill=tk.X, pady=(0, 6))
        self.var_home = tk.StringVar(value=str(config.DEFAULT_HOME_STEPS))
        self.var_stroke_mm = tk.StringVar(value=str(config.DEFAULT_STROKE_MM))
        self.var_stroke_time = tk.StringVar(value=str(config.DEFAULT_STROKE_TIME_S))
        self.var_dwell_time = tk.StringVar(value=str(config.DEFAULT_DWELL_TIME_S))
        self.var_cycles = tk.StringVar(value=str(config.DEFAULT_CYCLES))
        self.var_cutoff = tk.StringVar(value=str(config.DEFAULT_FORCE_CUTOFF_G))
        self.var_auto_home = tk.BooleanVar(value=True)

        grid = tk.Frame(f2)
        grid.pack(fill=tk.X)
        fields = [
            ("Home Pos (steps):", self.var_home, "Stroke Dist (mm):", self.var_stroke_mm),
            ("Stroke Time (s):", self.var_stroke_time, "Period/Dwell (s):", self.var_dwell_time),
            ("Cycles (count):", self.var_cycles, "Force Cutoff (g):", self.var_cutoff),
        ]
        for r, (l1, v1, l2, v2) in enumerate(fields):
            tk.Label(grid, text=l1).grid(row=r, column=0, sticky="w", pady=2)
            tk.Entry(grid, textvariable=v1, width=8).grid(row=r, column=1, padx=(2, 10), pady=2)
            tk.Label(grid, text=l2).grid(row=r, column=2, sticky="w", pady=2)
            tk.Entry(grid, textvariable=v2, width=8).grid(row=r, column=3, padx=2, pady=2)

        tk.Checkbutton(f2, text="Auto-return to Home when the sequence ends or is stopped",
                       variable=self.var_auto_home).pack(anchor="w", pady=(4, 2))
        self.lbl_calc = tk.Label(f2, text="", fg="#1f618d", font=("Segoe UI", 9, "bold"),
                                 justify=tk.LEFT)
        self.lbl_calc.pack(pady=(2, 4))
        self.btn_apply = ttk.Button(f2, text="Apply Parameters & Set Speed (@0SI)",
                                    command=self._on_apply_params)
        self.btn_apply.pack(fill=tk.X)

        # --- Panel 3: Positioning ---
        f3 = ttk.LabelFrame(left, text=f"3. Pre-Positioning & Manual Motor Control ({config.COM_PORT})",
                            padding=6)
        f3.pack(fill=tk.X, pady=(0, 6))
        self.btn_set_farthest = tk.Button(
            f3, text="MOVE TO FARTHEST POINT (SET START)", bg="#2e86c1", fg="white",
            font=("Segoe UI", 10, "bold"), pady=6, command=self._on_move_farthest)
        self.btn_set_farthest.pack(fill=tk.X, pady=(0, 6))

        jog_row1 = tk.Frame(f3)
        jog_row1.pack(fill=tk.X, pady=(0, 4))
        self.btn_read = ttk.Button(jog_row1, text="Read Pos ('a')", command=self._on_read_pos)
        self.btn_read.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))
        self.btn_home = ttk.Button(jog_row1, text="Return Home", command=self._on_return_home)
        self.btn_home.pack(side=tk.LEFT, fill=tk.X, expand=True)

        jog_row2 = tk.Frame(f3)
        jog_row2.pack(fill=tk.X)
        tk.Label(jog_row2, text="Jog:").pack(side=tk.LEFT)
        self.var_jog = tk.StringVar(value="400")
        tk.Entry(jog_row2, textvariable=self.var_jog, width=6).pack(side=tk.LEFT, padx=4)
        self.btn_jog_m = ttk.Button(jog_row2, text="Pull - (@0U-)", command=lambda: self._on_jog(-1))
        self.btn_jog_m.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))
        self.btn_jog_p = ttk.Button(jog_row2, text="Push + (@0U+)", command=lambda: self._on_jog(1))
        self.btn_jog_p.pack(side=tk.LEFT, fill=tk.X, expand=True)

        # --- Panel 4: Execution & export ---
        f4 = ttk.LabelFrame(left, text="4. Reverse Sequence Execution & Data Export", padding=6)
        f4.pack(fill=tk.X, pady=(0, 6))
        self.btn_start = tk.Button(
            f4, text="START REVERSE CYCLE (FAR -> HOME -> FAR)", bg="#27ae60", fg="white",
            font=("Segoe UI", 10, "bold"), pady=8, command=self._on_start_cycle)
        self.btn_start.pack(fill=tk.X, pady=(0, 5))

        stop_row = tk.Frame(f4)
        stop_row.pack(fill=tk.X, pady=(0, 5))
        self.btn_stop = tk.Button(stop_row, text="Stop (after current move)", bg="#f39c12",
                                  fg="black", font=("Segoe UI", 9, "bold"), command=self._on_stop)
        self.btn_stop.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))
        self.btn_estop = tk.Button(stop_row, text="EMERGENCY STOP", bg="#c0392b", fg="white",
                                   font=("Segoe UI", 9, "bold"), command=self._on_estop)
        self.btn_estop.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))
        self.btn_reset = tk.Button(stop_row, text="Reset E-Stop", command=self._on_reset_estop)
        self.btn_reset.pack(side=tk.LEFT)

        self.btn_export = ttk.Button(f4, text="Export Recorded Data (.csv + MATLAB 'File' + meta)",
                                     command=self._on_export)
        self.btn_export.pack(fill=tk.X)
        self.lbl_summary = tk.Label(f4, text="Samples: 0 | Peak: 0.0 g\nk_load: n/a | k_unload: n/a g/mm",
                                    font=("Consolas", 9), justify=tk.LEFT)
        self.lbl_summary.pack(pady=(4, 0))

        # --- Panel 5: Log ---
        f5 = ttk.LabelFrame(left, text="System Status & Hardware Log", padding=4)
        f5.pack(fill=tk.BOTH, expand=True)
        self.txt_log = tk.Text(f5, height=8, font=("Consolas", 8), state=tk.DISABLED, wrap=tk.WORD)
        self.txt_log.pack(fill=tk.BOTH, expand=True)

        self._busy_widgets = [self.btn_tare, self.btn_live, self.btn_apply, self.btn_set_farthest,
                              self.btn_read, self.btn_home, self.btn_jog_m, self.btn_jog_p,
                              self.btn_start, self.btn_export, self.btn_reset]

        # --- Right: plots ---
        self.notebook = ttk.Notebook(right)
        self.notebook.pack(fill=tk.BOTH, expand=True)
        tab_wave = tk.Frame(self.notebook)
        tab_xy = tk.Frame(self.notebook)
        self.notebook.add(tab_wave, text="Real-Time Waveform (Displacement & Force)")
        self.notebook.add(tab_xy, text="X-Y Plot (Displacement vs. Force)")

        self.fig_wave = Figure(figsize=(7, 6), dpi=100, facecolor="#1c1c1c")
        self.ax_pos = self.fig_wave.add_subplot(211, facecolor="#0d0d0d")
        self.ax_frc = self.fig_wave.add_subplot(212, facecolor="#0d0d0d", sharex=self.ax_pos)
        self.ax_pos.set_title("Reverse Cycle Real-Time Waveform", color="white", fontsize=11)
        self.ax_pos.set_ylabel("Position (steps, est. during moves)", color="white")
        self.ax_frc.set_xlabel("Time (s)", color="white")
        self.ax_frc.set_ylabel("Force (g)", color="white")
        for ax in (self.ax_pos, self.ax_frc):
            ax.tick_params(colors="white")
            ax.grid(True, color="#333333", linestyle="--")
        (self.line_pos,) = self.ax_pos.plot([], [], color="#ffffff", lw=1.8)
        (self.line_frc,) = self.ax_frc.plot([], [], color="#ff4d4d", lw=1.8)
        self.fig_wave.tight_layout()
        self.canvas_wave = FigureCanvasTkAgg(self.fig_wave, master=tab_wave)
        self.canvas_wave.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        self.fig_xy = Figure(figsize=(7, 6), dpi=100, facecolor="#1c1c1c")
        self.ax_xy = self.fig_xy.add_subplot(111, facecolor="#0d0d0d")
        self.ax_xy.set_title("Force vs. Displacement (Reverse Cycle X-Y)", color="white", fontsize=11)
        self.ax_xy.set_xlabel("Displacement from Home (mm)", color="white")
        self.ax_xy.set_ylabel("Force (g)", color="white")
        self.ax_xy.tick_params(colors="white")
        self.ax_xy.grid(True, color="#555500", linestyle=":")
        (self.line_xy,) = self.ax_xy.plot([], [], color="#2ecc71", lw=1.6)
        self.fig_xy.tight_layout()
        self.canvas_xy = FigureCanvasTkAgg(self.fig_xy, master=tab_xy)
        self.canvas_xy.get_tk_widget().pack(fill=tk.BOTH, expand=True)

    # =========================================================================
    # Helpers
    # =========================================================================
    def _enqueue_log(self, msg: str) -> None:
        ts = datetime.now().strftime("%H:%M:%S")
        self._ui_queue.put(("log", f"[{ts}] {msg}"))

    def _set_busy(self, busy: bool) -> None:
        self.state.is_busy = busy
        st = tk.DISABLED if busy else tk.NORMAL
        for w in self._busy_widgets:
            w.config(state=st)

    def _run_worker(self, title: str, fn: Callable[[], object],
                    on_result: Optional[Callable[[object], None]] = None) -> None:
        """Runs a hardware action off the Tk thread with the UI locked as busy."""
        self._stop_live_monitor_if_running()
        self._set_busy(True)

        def _worker() -> None:
            try:
                result = fn()
                if on_result is not None:
                    self._ui_queue.put(("call", on_result, result))
            except EmergencyStop as exc:
                self._enqueue_log(f"[{title}] {exc}")
            except Exception as exc:  # noqa: BLE001
                self._enqueue_log(f"[{title} Error] {exc}")
                self._ui_queue.put(("error", f"{title} Error", str(exc)))
            finally:
                self._ui_queue.put(("busy_done",))

        threading.Thread(target=_worker, daemon=True, name=title).start()

    def _stop_live_monitor_if_running(self) -> None:
        if self._live_monitor_running:
            self._live_monitor_running = False
            if self._live_thread and self._live_thread.is_alive():
                self._live_thread.join(timeout=1.5)
            self.daq.stop_stream()
            self.btn_live.config(text="Live Force: OFF", bg="#d6eaf8")

    def _apply_parameters_silently(self) -> bool:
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
            self.lbl_calc.config(text=(
                f"Farthest: {self.state.farthest_steps} | Stroke: {self.state.stroke_steps} steps | "
                f"Speed: {self.state.speed_steps_s} steps/s\n"
                f"Each move: {period:.2f} s total = travel {period - hold:.2f} s + hold {hold:.2f} s"
            ))
            return True
        except Exception as exc:  # noqa: BLE001
            messagebox.showerror("Parameter Error", str(exc))
            return False

    # =========================================================================
    # Button callbacks (all hardware I/O happens in workers)
    # =========================================================================
    def _on_tare(self) -> None:
        if self.state.is_busy:
            return
        st = self.state
        if st.live_pos_measured and st.live_pos_steps > st.home_steps + 50:
            if not messagebox.askyesno(
                    "Tare away from Home?",
                    f"The stage is at {st.live_pos_steps} steps, past Home ({st.home_steps}).\n"
                    "Taring while the tip touches the sample gives a wrong zero.\n\nTare anyway?"):
                return

        def _done(v_zero: object) -> None:
            self.state.live_force_g = 0.0
            self._enqueue_log(f"[Tare] Baseline locked at {v_zero:.5f} V (Force = 0.0 g).")
            if self.daq.tare_near_floor():
                messagebox.showwarning(
                    "Tare at 0 V floor",
                    f"The unloaded output is {v_zero:.4f} V, at the UAB-3000's 0 V floor.\n"
                    "Small forces (and any tension) will read as 0 g. Consider offsetting the "
                    "amplifier zero so the unloaded output is slightly positive.")

        self._run_worker("Tare", self.daq.tare_baseline, _done)

    def _on_toggle_live(self) -> None:
        if self.state.is_busy:
            return
        if self._live_monitor_running:
            self._stop_live_monitor_if_running()
            self._enqueue_log("[Live Monitor] Stopped.")
            return

        self._live_monitor_running = True
        self.btn_live.config(text="Live Force: ON", bg="#abebc6")
        self._enqueue_log("[Live Monitor] Started continuous force monitoring.")

        def _worker() -> None:
            try:
                self.daq.start_stream()
                while self._live_monitor_running:
                    v_now, f_now = self.daq.read_live(check_safety=False)
                    self.state.live_voltage_v = v_now
                    self.state.live_force_g = f_now
                    self.state.live_clamped = self.daq.last_clamped
                    time.sleep(0.10)
            except Exception as exc:  # noqa: BLE001
                self._ui_queue.put(("error", "Live Monitor Error", str(exc)))
            finally:
                self.daq.stop_stream()
                self._live_monitor_running = False
                self._ui_queue.put(("live_off",))

        self._live_thread = threading.Thread(target=_worker, daemon=True)
        self._live_thread.start()

    def _on_apply_params(self) -> None:
        if self.state.is_busy or not self._apply_parameters_silently():
            return

        def _fn() -> None:
            self.motor.check_connection()
            self.engine.ensure_speed(force=True)
            self._enqueue_log(
                f"[Params Applied] Home={self.state.home_steps}, Farthest={self.state.farthest_steps}, "
                f"Cycles={self.state.cycles}, Speed={self.state.speed_steps_s} steps/s.")

        self._run_worker("Motor Setup", _fn)

    def _on_read_pos(self) -> None:
        if self.state.is_busy:
            return

        def _fn() -> int:
            pos = self.motor.read_position()
            self.state.live_pos_steps = pos
            self.state.live_pos_measured = True
            self.state.ready_at_farthest = (
                abs(pos - self.state.farthest_steps) <= config.ARRIVAL_TOLERANCE_STEPS)
            self._enqueue_log(f"[Read Pos] {pos} steps ({pos / config.STEPS_PER_MM:.3f} mm).")
            return pos

        self._run_worker("Read Position", _fn)

    def _on_return_home(self) -> None:
        if self.state.is_busy or not self._apply_parameters_silently():
            return

        def _fn() -> None:
            pos = self.engine.return_home()
            self._enqueue_log(f"[Return Home] At {pos} steps.")

        self._run_worker("Return Home", _fn)

    def _on_jog(self, sign: int) -> None:
        if self.state.is_busy:
            return
        try:
            step_amt = int(self.var_jog.get()) * sign
        except ValueError:
            messagebox.showerror("Jog Error", "Jog amount must be a whole number of steps.")
            return
        if step_amt == 0:
            return

        def _fn() -> None:
            pos = self.engine.manual_move(step_amt, label="Jog")
            self._enqueue_log(f"[Manual Jog] @0U{step_amt:+d} -> now at {pos} steps.")

        self._run_worker("Jog", _fn)

    def _on_move_farthest(self) -> None:
        if self.state.is_busy or not self._apply_parameters_silently():
            return
        self._run_worker("Move to Farthest", self.engine.move_to_farthest_start)

    def _on_start_cycle(self) -> None:
        if self.state.is_busy or not self._apply_parameters_silently():
            return
        self._plotted_n = -1
        self._run_worker("Reverse Cycle", self.engine.run_reverse_cycles, self._show_summary)

    def _show_summary(self, m: object) -> None:
        fmt = ReverseCycleEngine._fmt
        self.lbl_summary.config(text=(
            f"Samples: {m['samples']} | Peak: {m['max_force_g']:.1f} g\n"
            f"k_load: {fmt(m['loading_stiffness_g_mm'])} | "
            f"k_unload: {fmt(m['unloading_stiffness_g_mm'])} g/mm"
            + (f"\n{m['clamped_fraction'] * 100:.0f}% samples at 0 V floor"
               if m["clamped_fraction"] > 0.01 else "")
        ))

    def _on_stop(self) -> None:
        self.state.stop_requested = True
        self._enqueue_log("[Operator] Stop requested: finishing the current move "
                          "(force monitoring stays on), then stopping.")

    def _on_estop(self) -> None:
        self._enqueue_log("[EMERGENCY STOP] Sending halt...")

        def _fn() -> None:
            ok = self.engine.emergency_stop()
            if ok:
                self._enqueue_log("[EMERGENCY STOP] Halt sent. E-Stop latched; press Reset E-Stop "
                                  "before moving again.")
            else:
                self._enqueue_log("[EMERGENCY STOP] FAILED to write halt to COM4. "
                                  "Use the controller's hardware stop!")
                self._ui_queue.put(("error", "E-STOP FAILED",
                                    "Could not send the halt command. Use the hardware stop."))

        threading.Thread(target=_fn, daemon=True, name="estop").start()

    def _on_reset_estop(self) -> None:
        try:
            self.engine.reset_emergency_stop()
            self._enqueue_log("[E-Stop] Reset. Motion commands are enabled again.")
        except Exception as exc:  # noqa: BLE001
            messagebox.showerror("Reset E-Stop", str(exc))

    def _on_export(self) -> None:
        if self.state.is_busy:
            return
        default_name = f"REV_SAMPLE_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
        chosen = filedialog.asksaveasfilename(
            parent=self.root, title="Save Reverse Indenter Data",
            initialfile=default_name,
            filetypes=[("CSV + MATLAB Raw File", "*"), ("CSV File", "*.csv")])
        if not chosen:
            return
        try:
            paths = self.engine.export_data(chosen)
            self._enqueue_log("[Exported] " + " | ".join(paths))
            messagebox.showinfo("Export Complete", "Saved:\n\n" + "\n".join(paths))
        except Exception as exc:  # noqa: BLE001
            self._enqueue_log(f"[Export Error] {exc}")
            messagebox.showerror("Export Error", str(exc))

    # =========================================================================
    # Periodic UI refresh (100 ms, main thread)
    # =========================================================================
    def _ui_tick(self) -> None:
        try:
            self._drain_queue()
            self._refresh_banner()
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
            elif kind == "busy_done":
                self._set_busy(False)
            elif kind == "live_off":
                self.btn_live.config(text="Live Force: OFF", bg="#d6eaf8")
            elif kind == "call":
                item[1](item[2])
            elif kind == "error":
                messagebox.showerror(item[1], item[2])

    def _refresh_banner(self) -> None:
        st = self.state
        f = st.live_force_g
        color = "#e74c3c" if f >= st.force_cutoff_g * 0.9 else "#2ecc71"
        floor = "  (0 V floor)" if st.live_clamped else ""
        self.lbl_force.config(text=f"Force: {f:.1f} g{floor}", fg=color)
        pos = st.live_pos_steps
        tag = "" if st.live_pos_measured else " est."
        self.lbl_pos.config(text=f"Pos: {pos} steps{tag} ({pos / config.STEPS_PER_MM:.3f} mm)")
        tare = f"{self.daq.v_tare:.5f} V" if self.daq.is_tared else "not set"
        self.lbl_daq_v.config(text=f"DAQ: {st.live_voltage_v:.5f} V | Tare: {tare}")

        if st.emergency_stop or self.motor.emergency_stopped:
            self.lbl_ready.config(text="STATUS: E-STOP LATCHED (press Reset E-Stop)", fg="#e74c3c")
        elif st.ready_at_farthest:
            self.lbl_ready.config(text=f"STATUS: READY AT FARTHEST ({st.farthest_steps} steps)",
                                  fg="#2ecc71")
        else:
            self.lbl_ready.config(text=f"STATUS: CLICK 'MOVE TO FARTHEST' ({st.farthest_steps} steps)",
                                  fg="#f4d03f")

    def _refresh_plots(self) -> None:
        t_arr, s_arr, d_arr, f_arr = self.state.snapshot_arrays()
        if len(t_arr) == self._plotted_n:
            return
        self._plotted_n = len(t_arr)
        self.line_pos.set_data(t_arr, s_arr)
        self.line_frc.set_data(t_arr, f_arr)
        self.line_xy.set_data(d_arr, f_arr)
        for ax in (self.ax_pos, self.ax_frc, self.ax_xy):
            ax.relim()
            ax.autoscale_view()
        self.canvas_wave.draw_idle()
        self.canvas_xy.draw_idle()

    def _on_close(self) -> None:
        if self.state.is_busy:
            if not messagebox.askyesno(
                    "Indenter is moving",
                    "An action is still running. Stop the motor and close?"):
                return
            self.engine.emergency_stop()
        self._stop_live_monitor_if_running()
        self.state.stop_requested = True
        self.daq.stop_stream()
        self.root.destroy()
