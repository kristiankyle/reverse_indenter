"""
dashboard.py
Focused Control & Real-Time Acquisition Dashboard for the Reverse Indenter System.
"""

from datetime import datetime
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

import config
from hardware import MotorDriver, ForceDAQ
from cycle_engine import ReverseSystemState, ReverseCycleEngine


class ReverseIndenterDashboard:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("Reverse Indenter Control & Acquisition System")
        self.root.geometry("1260x760")
        self.root.minsize(1100, 680)

        self.state = ReverseSystemState()
        self.motor = MotorDriver()
        self.daq = ForceDAQ()
        self.engine = ReverseCycleEngine(
            self.state, self.motor, self.daq, log_callback=self._enqueue_log
        )

        self._ui_queue: "queue.Queue[tuple]" = queue.Queue()
        self._live_monitor_running = False
        self._live_thread: threading.Thread = None

        self._build_ui()
        self._apply_parameters_silently()
        self._enqueue_log(
            "System ready. Step 1: Zero/Tare while unloaded -> "
            "Step 2: Click 'Move to Farthest Point' -> Step 3: Click 'START REVERSE CYCLE'."
        )

        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.after(100, self._ui_tick)

    # =========================================================================
    # UI Layout
    # =========================================================================
    def _build_ui(self) -> None:
        # --- Top Live Telemetry Banner ---
        banner = tk.Frame(self.root, bg="#1b2631", pady=8, padx=14)
        banner.pack(fill=tk.X)

        self.lbl_force = tk.Label(
            banner, text="Force: 0.0 g", font=("Segoe UI", 22, "bold"), fg="#2ecc71", bg="#1b2631"
        )
        self.lbl_force.pack(side=tk.LEFT, padx=(0, 28))

        self.lbl_pos = tk.Label(
            banner,
            text=f"Pos: {self.state.home_steps} steps ({self.state.home_steps / config.STEPS_PER_MM:.3f} mm)",
            font=("Segoe UI", 16, "bold"),
            fg="#5dade2",
            bg="#1b2631",
        )
        self.lbl_pos.pack(side=tk.LEFT, padx=(0, 28))

        self.lbl_ready = tk.Label(
            banner,
            text="STATUS: NOT AT FARTHEST START",
            font=("Segoe UI", 11, "bold"),
            fg="#f4d03f",
            bg="#1b2631",
        )
        self.lbl_ready.pack(side=tk.LEFT)

        self.lbl_daq_v = tk.Label(
            banner,
            text="DAQ: 0.00000 V | Tare: 0.00000 V",
            font=("Consolas", 10),
            fg="#d5dbdb",
            bg="#1b2631",
        )
        self.lbl_daq_v.pack(side=tk.RIGHT)

        # --- Main Two-Column Body ---
        body = tk.Frame(self.root, padx=8, pady=8)
        body.pack(fill=tk.BOTH, expand=True)

        left = tk.Frame(body, width=410)
        left.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 10))
        left.pack_propagate(False)

        right = tk.Frame(body)
        right.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)

        # ---------------------------------------------------------------------
        # Panel 1: Sensor Tare & Live Monitor
        # ---------------------------------------------------------------------
        f1 = ttk.LabelFrame(left, text="1. Load Cell & Live Monitor (Dev1/ai1 | 505.97 g/V)", padding=6)
        f1.pack(fill=tk.X, pady=(0, 6))

        row1 = tk.Frame(f1)
        row1.pack(fill=tk.X)
        self.btn_tare = ttk.Button(row1, text="Zero / Tare Baseline (Unloaded)", command=self._on_tare)
        self.btn_tare.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))

        self.btn_live = tk.Button(
            row1, text="Live Force: OFF", bg="#d6eaf8", command=self._on_toggle_live
        )
        self.btn_live.pack(side=tk.LEFT, fill=tk.X, expand=True)

        # ---------------------------------------------------------------------
        # Panel 2: Reverse Protocol Parameters
        # ---------------------------------------------------------------------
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
            ("Stroke Time (s):", self.var_stroke_time, "Hold / Dwell (s):", self.var_dwell_time),
            ("Cycles (count):", self.var_cycles, "Force Cutoff (g):", self.var_cutoff),
        ]
        for r, (l1, v1, l2, v2) in enumerate(fields):
            tk.Label(grid, text=l1).grid(row=r, column=0, sticky="w", pady=2)
            tk.Entry(grid, textvariable=v1, width=8).grid(row=r, column=1, padx=(2, 10), pady=2)
            tk.Label(grid, text=l2).grid(row=r, column=2, sticky="w", pady=2)
            tk.Entry(grid, textvariable=v2, width=8).grid(row=r, column=3, padx=2, pady=2)

        tk.Checkbutton(
            f2,
            text="Auto-return to Home after final cycle (unloads sample)",
            variable=self.var_auto_home,
        ).pack(anchor="w", pady=(4, 2))

        self.lbl_calc = tk.Label(
            f2,
            text="Farthest: 7400 steps | Stroke: 6400 steps | Speed: 1600 steps/s",
            fg="#1f618d",
            font=("Segoe UI", 9, "bold"),
        )
        self.lbl_calc.pack(pady=(2, 4))

        self.btn_apply = ttk.Button(f2, text="Apply Parameters & Set Speed (@0SI)", command=self._on_apply_params)
        self.btn_apply.pack(fill=tk.X)

        # ---------------------------------------------------------------------
        # Panel 3: Positioning (Move to Farthest Point + Manual Jog)
        # ---------------------------------------------------------------------
        f3 = ttk.LabelFrame(left, text="3. Pre-Positioning & Manual Motor Control (COM4)", padding=6)
        f3.pack(fill=tk.X, pady=(0, 6))

        self.btn_set_farthest = tk.Button(
            f3,
            text="MOVE TO FARTHEST POINT (SET START)",
            bg="#2e86c1",
            fg="white",
            font=("Segoe UI", 10, "bold"),
            pady=6,
            command=self._on_move_farthest,
        )
        self.btn_set_farthest.pack(fill=tk.X, pady=(0, 6))

        jog_row1 = tk.Frame(f3)
        jog_row1.pack(fill=tk.X, pady=(0, 4))
        ttk.Button(jog_row1, text="Read Pos ('a')", command=self._on_read_pos).pack(
            side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4)
        )
        ttk.Button(jog_row1, text="Return Home", command=self._on_return_home).pack(
            side=tk.LEFT, fill=tk.X, expand=True
        )

        jog_row2 = tk.Frame(f3)
        jog_row2.pack(fill=tk.X)
        tk.Label(jog_row2, text="Jog:").pack(side=tk.LEFT)
        self.var_jog = tk.StringVar(value="400")
        tk.Entry(jog_row2, textvariable=self.var_jog, width=6).pack(side=tk.LEFT, padx=4)
        ttk.Button(jog_row2, text="Pull - (@0U-)", command=lambda: self._on_jog(-1)).pack(
            side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4)
        )
        ttk.Button(jog_row2, text="Push + (@0U+)", command=lambda: self._on_jog(1)).pack(
            side=tk.LEFT, fill=tk.X, expand=True
        )

        # ---------------------------------------------------------------------
        # Panel 4: Reverse Cycle Execution & Export
        # ---------------------------------------------------------------------
        f4 = ttk.LabelFrame(left, text="4. Reverse Sequence Execution & Data Export", padding=6)
        f4.pack(fill=tk.X, pady=(0, 6))

        self.btn_start = tk.Button(
            f4,
            text="START REVERSE CYCLE (FAR -> HOME -> FAR)",
            bg="#27ae60",
            fg="white",
            font=("Segoe UI", 10, "bold"),
            pady=8,
            command=self._on_start_cycle,
        )
        self.btn_start.pack(fill=tk.X, pady=(0, 5))

        stop_row = tk.Frame(f4)
        stop_row.pack(fill=tk.X, pady=(0, 5))
        self.btn_stop = tk.Button(
            stop_row, text="Stop Sequence", bg="#f39c12", fg="black", font=("Segoe UI", 9, "bold"),
            command=self._on_stop,
        )
        self.btn_stop.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))

        self.btn_estop = tk.Button(
            stop_row, text="EMERGENCY STOP", bg="#c0392b", fg="white", font=("Segoe UI", 9, "bold"),
            command=self._on_estop,
        )
        self.btn_estop.pack(side=tk.LEFT, fill=tk.X, expand=True)

        self.btn_export = ttk.Button(
            f4, text="Export Recorded Data (.csv + MATLAB 'File')", command=self._on_export
        )
        self.btn_export.pack(fill=tk.X)

        self.lbl_summary = tk.Label(
            f4, text="Samples: 0 | Peak Force: 0.0 g | Stiffness: 0.00 g/mm", font=("Consolas", 9)
        )
        self.lbl_summary.pack(pady=(4, 0))

        # ---------------------------------------------------------------------
        # Panel 5: System Log
        # ---------------------------------------------------------------------
        f5 = ttk.LabelFrame(left, text="System Status & Hardware Log", padding=4)
        f5.pack(fill=tk.BOTH, expand=True)

        self.txt_log = tk.Text(f5, height=8, font=("Consolas", 8), state=tk.DISABLED, wrap=tk.WORD)
        self.txt_log.pack(fill=tk.BOTH, expand=True)

        # ---------------------------------------------------------------------
        # Right Column: Real-Time Matplotlib Tabs
        # ---------------------------------------------------------------------
        self.notebook = ttk.Notebook(right)
        self.notebook.pack(fill=tk.BOTH, expand=True)

        tab_wave = tk.Frame(self.notebook)
        tab_xy = tk.Frame(self.notebook)
        self.notebook.add(tab_wave, text="Real-Time Waveform (Displacement & Force)")
        self.notebook.add(tab_xy, text="X-Y Plot (Displacement vs. Force)")

        # Tab 1: Stacked Displacement & Force vs. Time
        self.fig_wave = Figure(figsize=(7, 6), dpi=100, facecolor="#1c1c1c")
        self.ax_pos = self.fig_wave.add_subplot(211, facecolor="#0d0d0d")
        self.ax_frc = self.fig_wave.add_subplot(212, facecolor="#0d0d0d", sharex=self.ax_pos)

        self.ax_pos.set_title("Reverse Cycle Real-Time Waveform", color="white", fontsize=11)
        self.ax_pos.set_ylabel("Position (steps)", color="white")
        self.ax_pos.tick_params(colors="white")
        self.ax_pos.grid(True, color="#333333", linestyle="--")
        (self.line_pos,) = self.ax_pos.plot([], [], color="#ffffff", lw=1.8)

        self.ax_frc.set_xlabel("Time (s)", color="white")
        self.ax_frc.set_ylabel("Force (g)", color="white")
        self.ax_frc.tick_params(colors="white")
        self.ax_frc.grid(True, color="#333333", linestyle="--")
        (self.line_frc,) = self.ax_frc.plot([], [], color="#ff4d4d", lw=1.8)

        self.fig_wave.tight_layout()
        self.canvas_wave = FigureCanvasTkAgg(self.fig_wave, master=tab_wave)
        self.canvas_wave.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        # Tab 2: X-Y Plot (Displacement mm vs. Force g)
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
    # Helpers & Thread-Safe UI Queue
    # =========================================================================
    def _enqueue_log(self, msg: str) -> None:
        ts = datetime.now().strftime("%H:%M:%S")
        self._ui_queue.put(("log", f"[{ts}] {msg}"))

    def _set_busy(self, busy: bool) -> None:
        self.state.is_busy = busy
        st = tk.DISABLED if busy else tk.NORMAL
        self.btn_tare.config(state=st)
        self.btn_apply.config(state=st)
        self.btn_set_farthest.config(state=st)
        self.btn_start.config(state=st)
        self.btn_export.config(state=st)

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
            self.lbl_calc.config(
                text=(
                    f"Farthest: {self.state.farthest_steps} steps | "
                    f"Stroke: {self.state.stroke_steps} steps | "
                    f"Speed: {self.state.speed_steps_s} steps/s"
                )
            )
            return True
        except Exception as exc:
            messagebox.showerror("Parameter Error", str(exc))
            return False

    # =========================================================================
    # Button Callbacks
    # =========================================================================
    def _on_tare(self) -> None:
        if self.state.is_busy:
            return
        self._stop_live_monitor_if_running()
        try:
            v_zero = self.daq.tare_baseline()
            self.state.live_voltage_v = v_zero
            self.state.live_force_g = 0.0
            self._enqueue_log(f"[Tare] Baseline locked at {v_zero:.5f} V (Force = 0.0 g).")
        except Exception as exc:
            self._enqueue_log(f"[Tare Error] {exc}")
            messagebox.showerror("Tare Error", str(exc))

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
                    time.sleep(0.10)
            except Exception as exc:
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
        try:
            self.motor.check_connection()
            self.motor.set_speed(self.state.speed_steps_s)
            self._enqueue_log(
                f"[Params Applied] Home={self.state.home_steps}, Farthest={self.state.farthest_steps}, "
                f"Cycles={self.state.cycles}, Speed={self.state.speed_steps_s} steps/s."
            )
        except Exception as exc:
            self._enqueue_log(f"[Motor Setup Error] {exc}")
            messagebox.showerror("Motor Setup Error", str(exc))

    def _on_read_pos(self) -> None:
        if self.state.is_busy:
            return
        try:
            pos = self.motor.read_position()
            self.state.live_pos_steps = pos
            self.state.ready_at_farthest = (
                abs(pos - self.state.farthest_steps) <= config.ARRIVAL_TOLERANCE_STEPS
            )
            self._enqueue_log(f"[Read Pos] Current position = {pos} steps ({pos / config.STEPS_PER_MM:.3f} mm).")
        except Exception as exc:
            self._enqueue_log(f"[Read Pos Error] {exc}")
            messagebox.showerror("Read Position Error", str(exc))

    def _on_return_home(self) -> None:
        if self.state.is_busy or not self._apply_parameters_silently():
            return
        self._stop_live_monitor_if_running()
        self._set_busy(True)

        def _worker() -> None:
            try:
                self.motor.emergency_stopped = False
                self.motor.set_speed(self.state.speed_steps_s)
                pos = self.motor.read_position()
                delta = self.state.home_steps - pos
                if abs(delta) > 5:
                    self._enqueue_log(
                        f"[Return Home] Moving {delta:+d} steps ({pos} -> {self.state.home_steps})..."
                    )
                    self.motor.move_relative(delta)
                    wait_s = (abs(delta) / max(100.0, float(self.state.speed_steps_s))) + 0.35
                    time.sleep(wait_s)
                    pos = self.motor.read_position()
                self.state.live_pos_steps = pos
                self.state.ready_at_farthest = False
                self._enqueue_log(f"[Return Home] At {pos} steps.")
            except Exception as exc:
                self._ui_queue.put(("error", "Return Home Error", str(exc)))
            finally:
                self._ui_queue.put(("busy_done",))

        threading.Thread(target=_worker, daemon=True).start()

    def _on_jog(self, sign: int) -> None:
        if self.state.is_busy:
            return
        try:
            step_amt = int(self.var_jog.get()) * sign
            self.motor.emergency_stopped = False
            self.motor.move_relative(step_amt)
            wait_s = (abs(step_amt) / max(400.0, float(self.state.speed_steps_s))) + 0.25
            time.sleep(min(2.0, wait_s))
            pos = self.motor.read_position()
            self.state.live_pos_steps = pos
            self.state.ready_at_farthest = (
                abs(pos - self.state.farthest_steps) <= config.ARRIVAL_TOLERANCE_STEPS
            )
            self._enqueue_log(f"[Manual Jog] Sent @0U{step_amt:+d} -> Now at {pos} steps.")
        except Exception as exc:
            self._enqueue_log(f"[Jog Error] {exc}")
            messagebox.showerror("Jog Error", str(exc))

    def _on_move_farthest(self) -> None:
        if self.state.is_busy or not self._apply_parameters_silently():
            return
        self._stop_live_monitor_if_running()
        self._set_busy(True)

        def _worker() -> None:
            try:
                self.engine.move_to_farthest_start()
            except Exception as exc:
                self._ui_queue.put(("error", "Move to Farthest Error", str(exc)))
            finally:
                self._ui_queue.put(("busy_done",))

        threading.Thread(target=_worker, daemon=True).start()

    def _on_start_cycle(self) -> None:
        if self.state.is_busy or not self._apply_parameters_silently():
            return
        self._stop_live_monitor_if_running()
        self._set_busy(True)

        def _worker() -> None:
            try:
                metrics = self.engine.run_reverse_cycles()
                self._ui_queue.put(("summary", metrics))
            except Exception as exc:
                self._ui_queue.put(("error", "Reverse Cycle Error", str(exc)))
            finally:
                self._ui_queue.put(("busy_done",))

        threading.Thread(target=_worker, daemon=True).start()

    def _on_stop(self) -> None:
        self.state.stop_requested = True
        self._enqueue_log("[Operator] Stop requested. Halting after current step...")

    def _on_estop(self) -> None:
        self.state.stop_requested = True
        self.state.emergency_stop = True
        self.state.ready_at_farthest = False
        self.motor.halt()
        self._enqueue_log("[EMERGENCY STOP] Motor halted immediately!")

    def _on_export(self) -> None:
        if self.state.is_busy:
            return
        default_name = f"REV_SAMPLE_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
        chosen = filedialog.asksaveasfilename(
            parent=self.root,
            title="Save Reverse Indenter Data (.csv + MATLAB 'File')",
            initialfile=default_name,
            filetypes=[("CSV + MATLAB Raw File", "*"), ("CSV File", "*.csv")],
        )
        if not chosen:
            return
        try:
            csv_path, raw_path = self.engine.export_data(chosen)
            self._enqueue_log(f"[Exported] CSV: {csv_path} | Raw File: {raw_path}")
            messagebox.showinfo(
                "Export Complete",
                f"Saved:\n\n1. Structured CSV:\n{csv_path}\n\n2. MATLAB 2-Col Raw File:\n{raw_path}",
            )
        except Exception as exc:
            self._enqueue_log(f"[Export Error] {exc}")
            messagebox.showerror("Export Error", str(exc))

    # =========================================================================
    # Periodic UI & Plot Refresh (100 ms on Main Thread)
    # =========================================================================
    def _ui_tick(self) -> None:
        # 1. Drain worker events safely
        while not self._ui_queue.empty():
            item = self._ui_queue.get_nowait()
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
            elif kind == "summary":
                m = item[1]
                self.lbl_summary.config(
                    text=(
                        f"Samples: {m['samples']} | Peak Force: {m['max_force_g']:.1f} g | "
                        f"Stiffness: {m['stiffness_g_mm']:.2f} g/mm"
                    )
                )
            elif kind == "error":
                messagebox.showerror(item[1], item[2])

        # 2. Update Top Telemetry Banner
        pos = self.state.live_pos_steps
        self.lbl_force.config(text=f"Force: {self.state.live_force_g:.1f} g")
        self.lbl_pos.config(text=f"Pos: {pos} steps ({pos / config.STEPS_PER_MM:.3f} mm)")
        self.lbl_daq_v.config(
            text=f"DAQ: {self.state.live_voltage_v:.5f} V | Tare: {self.daq.v_tare:.5f} V"
        )

        if self.state.ready_at_farthest:
            self.lbl_ready.config(
                text=f"STATUS: READY AT FARTHEST ({self.state.farthest_steps} steps)",
                fg="#2ecc71",
            )
        else:
            self.lbl_ready.config(
                text=f"STATUS: CLICK 'MOVE TO FARTHEST' ({self.state.farthest_steps} steps)",
                fg="#f4d03f",
            )

        # 3. Refresh Live Plots
        t_arr, s_arr, d_arr, f_arr = self.state.snapshot_arrays()
        if len(t_arr) > 0:
            self.line_pos.set_data(t_arr, s_arr)
            self.line_frc.set_data(t_arr, f_arr)
            self.ax_pos.relim()
            self.ax_pos.autoscale_view()
            self.ax_frc.relim()
            self.ax_frc.autoscale_view()
            self.canvas_wave.draw_idle()

            self.line_xy.set_data(d_arr, f_arr)
            self.ax_xy.relim()
            self.ax_xy.autoscale_view()
            self.canvas_xy.draw_idle()

        self.root.after(100, self._ui_tick)

    def _on_close(self) -> None:
        self._stop_live_monitor_if_running()
        self.state.stop_requested = True
        self.daq.stop_stream()
        self.root.destroy()