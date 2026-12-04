"""
cycle_engine.py
Core state container, Move-to-Farthest pre-positioning, Reversed Back-and-Forth
indentation engine (Farthest -> Home -> Farthest ...), and file exporter.
"""

import csv
import os
import threading
import time
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple
import numpy as np

import config
from hardware import MotorDriver, ForceDAQ, ForceOverloadError


@dataclass
class ReverseSystemState:
    # --- User-Configurable Protocol Parameters ---
    home_steps: int = config.DEFAULT_HOME_STEPS
    stroke_mm: float = config.DEFAULT_STROKE_MM
    stroke_time_s: float = config.DEFAULT_STROKE_TIME_S
    dwell_time_s: float = config.DEFAULT_DWELL_TIME_S
    cycles: int = config.DEFAULT_CYCLES
    force_cutoff_g: float = config.DEFAULT_FORCE_CUTOFF_G
    auto_return_home: bool = True

    # --- Derived Kinematics ---
    stroke_steps: int = int(round(config.DEFAULT_STROKE_MM * config.STEPS_PER_MM))
    farthest_steps: int = config.DEFAULT_HOME_STEPS + int(
        round(config.DEFAULT_STROKE_MM * config.STEPS_PER_MM)
    )
    speed_steps_s: int = int(
        (config.DEFAULT_STROKE_MM * config.STEPS_PER_MM) // config.DEFAULT_STROKE_TIME_S
    )

    # --- Live Telemetry & Readiness ---
    live_pos_steps: int = config.DEFAULT_HOME_STEPS
    live_voltage_v: float = 0.0
    live_force_g: float = 0.0
    ready_at_farthest: bool = False
    is_busy: bool = False
    stop_requested: bool = False
    emergency_stop: bool = False

    # --- Recorded Dataset (Only Captured During Active Reverse Cycles) ---
    time_s: List[float] = field(default_factory=list)
    cycle_num: List[int] = field(default_factory=list)
    phase: List[str] = field(default_factory=list)
    pos_steps: List[int] = field(default_factory=list)
    disp_mm: List[float] = field(default_factory=list)
    voltage_v: List[float] = field(default_factory=list)
    force_g: List[float] = field(default_factory=list)

    def __post_init__(self) -> None:
        self._lock = threading.Lock()

    def clear_recording(self) -> None:
        with self._lock:
            self.time_s.clear()
            self.cycle_num.clear()
            self.phase.clear()
            self.pos_steps.clear()
            self.disp_mm.clear()
            self.voltage_v.clear()
            self.force_g.clear()

    def append_sample(
        self,
        t_s: float,
        cyc: int,
        phase_label: str,
        steps: int,
        volt_v: float,
        force_val_g: float,
    ) -> None:
        rel_mm = (steps - self.home_steps) / config.STEPS_PER_MM
        with self._lock:
            self.live_pos_steps = steps
            self.live_voltage_v = volt_v
            self.live_force_g = force_val_g

            self.time_s.append(t_s)
            self.cycle_num.append(cyc)
            self.phase.append(phase_label)
            self.pos_steps.append(steps)
            self.disp_mm.append(rel_mm)
            self.voltage_v.append(volt_v)
            self.force_g.append(force_val_g)

    def snapshot_arrays(self) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        with self._lock:
            return (
                np.asarray(self.time_s, dtype=float),
                np.asarray(self.pos_steps, dtype=float),
                np.asarray(self.disp_mm, dtype=float),
                np.asarray(self.force_g, dtype=float),
            )


class ReverseCycleEngine:
    """
    Controls:
      1. Parameter validation & speed setup.
      2. Force-monitored positioning to the Farthest Start Point.
      3. Reversed Back-and-Forth sequence: Farthest -> Home -> Farthest (x N cycles).
      4. Safe overload retraction and structured file export.
    """

    def __init__(
        self,
        state: ReverseSystemState,
        motor: MotorDriver,
        daq: ForceDAQ,
        log_callback: Optional[Callable[[str], None]] = None,
    ):
        self.state = state
        self.motor = motor
        self.daq = daq
        self._log_cb = log_callback

    def _log(self, msg: str) -> None:
        if self._log_cb:
            self._log_cb(msg)
        else:
            print(msg)

    def apply_parameters(
        self,
        home_steps: int,
        stroke_mm: float,
        stroke_time_s: float,
        dwell_time_s: float,
        cycles: int,
        force_cutoff_g: float,
        auto_return_home: bool,
    ) -> None:
        if home_steps < config.MIN_SAFE_STEPS:
            raise ValueError(f"Home position must be >= {config.MIN_SAFE_STEPS} steps.")
        if stroke_mm <= 0:
            raise ValueError("Stroke distance (mm) must be > 0.")
        if stroke_time_s <= 0:
            raise ValueError("Stroke time (s) must be > 0.")
        if dwell_time_s < 0:
            raise ValueError("Dwell time (s) cannot be negative.")
        if cycles < 1:
            raise ValueError("Cycles must be at least 1.")
        if force_cutoff_g <= 0 or force_cutoff_g > config.ABSOLUTE_MAX_FORCE_G:
            raise ValueError(
                f"Force cutoff must be between 1 and {config.ABSOLUTE_MAX_FORCE_G:.0f} g."
            )

        stroke_steps = int(round(stroke_mm * config.STEPS_PER_MM))
        farthest_steps = home_steps + stroke_steps
        speed_steps_s = int(stroke_steps // stroke_time_s)

        if farthest_steps > config.MAX_SAFE_STEPS:
            raise ValueError(
                f"Farthest position ({farthest_steps} steps) exceeds mechanical limit "
                f"({config.MAX_SAFE_STEPS} steps)."
            )
        if speed_steps_s <= 0 or speed_steps_s > config.MAX_SAFE_SPEED_STEPS_S:
            raise ValueError(
                f"Calculated speed ({speed_steps_s} steps/s) outside safe range "
                f"[1, {config.MAX_SAFE_SPEED_STEPS_S}]."
            )

        self.state.home_steps = home_steps
        self.state.stroke_mm = stroke_mm
        self.state.stroke_time_s = stroke_time_s
        self.state.dwell_time_s = dwell_time_s
        self.state.cycles = cycles
        self.state.force_cutoff_g = force_cutoff_g
        self.state.auto_return_home = auto_return_home

        self.state.stroke_steps = stroke_steps
        self.state.farthest_steps = farthest_steps
        self.state.speed_steps_s = speed_steps_s
        self.daq.force_cutoff_g = force_cutoff_g

        # Re-check whether current position still matches new farthest target
        self.state.ready_at_farthest = (
            abs(self.state.live_pos_steps - farthest_steps) <= config.ARRIVAL_TOLERANCE_STEPS
        )

    def _safe_wait_with_daq(
        self,
        duration_s: float,
        start_pos: int,
        target_pos: int,
        record_to_history: bool,
        run_t0: float = 0.0,
        cyc: int = 0,
        phase_label: str = "",
    ) -> None:
        """
        Keeps COM4 completely quiet during physical stepper movement so @0U
        is never aborted, while polling DAQ every 100 ms for live force & safety.
        """
        t0 = time.time()
        end_t = t0 + duration_s
        delta_total = target_pos - start_pos
        direction = 1 if delta_total >= 0 else -1
        speed = max(1, self.state.speed_steps_s)

        while time.time() < end_t:
            if self.state.stop_requested or self.state.emergency_stop:
                break

            now = time.time()
            dt = now - t0
            moved = min(abs(delta_total), int(round(speed * dt)))
            est_pos = start_pos + (direction * moved)

            v_now, f_now = self.daq.read_live(check_safety=True)

            if record_to_history:
                self.state.append_sample(
                    t_s=now - run_t0,
                    cyc=cyc,
                    phase_label=phase_label,
                    steps=est_pos,
                    volt_v=v_now,
                    force_val_g=f_now,
                )
            else:
                self.state.live_pos_steps = est_pos
                self.state.live_voltage_v = v_now
                self.state.live_force_g = f_now

            rem = end_t - time.time()
            if rem > 0:
                time.sleep(min(0.100, rem))

    def _emergency_retract_to_home(self) -> None:
        """Safely retracts the indenter back to home_steps after an overload."""
        try:
            pos_now = self.motor.read_position()
            delta_home = self.state.home_steps - pos_now
            if delta_home < -5:
                self._log(
                    f"[SAFETY RETRACT] Pulling back {delta_home} steps to Home ({self.state.home_steps})..."
                )
                self.motor.move_relative(delta_home, allow_during_estop=True)
                wait_s = (abs(delta_home) / max(400.0, float(self.state.speed_steps_s))) + 0.4
                time.sleep(min(8.0, wait_s))
                self.state.live_pos_steps = self.motor.read_position()
        except Exception as exc:
            self._log(f"[SAFETY RETRACT WARNING] Could not confirm return: {exc}")

    # =========================================================================
    # Action 1: Click "Move to Farthest Point (Set Start)"
    # =========================================================================
    def move_to_farthest_start(self) -> int:
        """
        Moves the indenter to farthest_steps (Home + Stroke) under active DAQ
        force monitoring and verifies arrival before unlocking START.
        """
        self.state.stop_requested = False
        self.state.emergency_stop = False
        self.motor.emergency_stopped = False
        self.state.ready_at_farthest = False

        self.motor.check_connection()
        self.motor.set_speed(self.state.speed_steps_s)
        time.sleep(0.15)

        pos_now = self.motor.read_position()
        self.state.live_pos_steps = pos_now

        # Safety check: if not tared yet and currently unloaded near Home, tare first
        if not self.daq.is_tared:
            if pos_now <= self.state.home_steps + 50:
                v_zero = self.daq.tare_baseline()
                self._log(
                    f"[Pre-Position] Auto-tared unloaded baseline at {v_zero:.5f} V before advancing."
                )
            else:
                self._log(
                    "[WARNING] Sensor not tared yet. For best accuracy, return to Home and click Zero/Tare."
                )

        target = self.state.farthest_steps
        self.daq.start_stream()

        try:
            for attempt in range(1, 3):
                if self.state.stop_requested or self.state.emergency_stop:
                    break

                delta = target - pos_now
                if abs(delta) <= config.ARRIVAL_TOLERANCE_STEPS:
                    break

                self._log(
                    f"[Set Farthest] Attempt {attempt}: Moving {delta:+d} steps "
                    f"({pos_now} -> {target} steps)..."
                )
                self.motor.move_relative(delta)
                travel_s = (abs(delta) / max(100.0, float(self.state.speed_steps_s))) + 0.35
                self._safe_wait_with_daq(
                    duration_s=travel_s,
                    start_pos=pos_now,
                    target_pos=target,
                    record_to_history=False,
                )

                time.sleep(0.10)
                pos_now = self.motor.read_position()
                self.state.live_pos_steps = pos_now

            arrived = abs(pos_now - target) <= config.ARRIVAL_TOLERANCE_STEPS
            self.state.ready_at_farthest = arrived
            if arrived:
                v_now, f_now = self.daq.read_live(check_safety=False)
                self.state.live_voltage_v = v_now
                self.state.live_force_g = f_now
                self._log(
                    f"[READY] Indenter positioned at Farthest Start ({pos_now} steps | "
                    f"Force: {f_now:.1f} g). Ready to START REVERSE CYCLE."
                )
            else:
                self._log(
                    f"[Set Farthest] Stopped at {pos_now} steps (Target was {target})."
                )
            return pos_now

        except ForceOverloadError as exc:
            self.state.emergency_stop = True
            self.motor.halt()
            self._log(f"[OVERLOAD DURING PRE-POSITION] {exc}")
            self._emergency_retract_to_home()
            raise
        finally:
            self.daq.stop_stream()

    # =========================================================================
    # Action 2: Click "START REVERSE CYCLE"
    # =========================================================================
    def run_reverse_cycles(self) -> Dict[str, float]:
        """
        Executes N reversed cycles starting from Farthest Point:
          Half-Cycle 1 (Pull): Farthest -> Home (-stroke_steps)
          Half-Cycle 2 (Push): Home -> Farthest (+stroke_steps)
          ... repeated for state.cycles times.
        """
        self.state.stop_requested = False
        self.state.emergency_stop = False
        self.motor.emergency_stopped = False

        self.motor.check_connection()
        current_pos = self.motor.read_position()
        self.state.live_pos_steps = current_pos

        if abs(current_pos - self.state.farthest_steps) > 40:
            self.state.ready_at_farthest = False
            raise RuntimeError(
                f"Indenter is at {current_pos} steps, not at Farthest Start "
                f"({self.state.farthest_steps} steps).\n\n"
                "Please click 'Move to Farthest Point (Set Start)' first."
            )

        self.motor.set_speed(self.state.speed_steps_s)
        time.sleep(0.15)

        self.state.clear_recording()
        self.daq.start_stream()

        run_t0 = time.time()
        home_pos = self.state.home_steps
        far_pos = self.state.farthest_steps
        total_half_cycles = self.state.cycles * 2

        stroke_travel_s = (
            float(self.state.stroke_steps) / max(100.0, float(self.state.speed_steps_s))
        ) + 0.35
        effective_wait_s = max(float(self.state.dwell_time_s), stroke_travel_s)

        self._log(
            f"[START] Running {self.state.cycles} reversed cycles ({total_half_cycles} moves): "
            f"{far_pos} <-> {home_pos} steps (Speed={self.state.speed_steps_s} steps/s)..."
        )

        # Record initial resting sample at Farthest Start
        v_init, f_init = self.daq.read_live(check_safety=True)
        self.state.append_sample(0.0, 1, "Start_Farthest", current_pos, v_init, f_init)

        completed_normally = False

        try:
            for half_idx in range(1, total_half_cycles + 1):
                if self.state.stop_requested or self.state.emergency_stop:
                    break

                cyc_num = (half_idx + 1) // 2
                is_pull = (half_idx % 2 == 1)  # Odd = Pull back toward Home; Even = Push to Farthest

                if is_pull:
                    target_pos = home_pos
                    phase_label = "Pull_To_Home"
                    direction = -1
                else:
                    target_pos = far_pos
                    phase_label = "Push_To_Farthest"
                    direction = +1

                delta = target_pos - current_pos
                self._log(
                    f"[Cycle {cyc_num}/{self.state.cycles} | Cmd {half_idx}/{total_half_cycles}] "
                    f"{phase_label}: {delta:+d} steps ({current_pos} -> {target_pos})"
                )

                time.sleep(0.08)
                self.motor.move_relative(delta)

                # Wait full stroke + dwell with COM4 quiet while recording live DAQ
                self._safe_wait_with_daq(
                    duration_s=effective_wait_s,
                    start_pos=current_pos,
                    target_pos=target_pos,
                    record_to_history=True,
                    run_t0=run_t0,
                    cyc=cyc_num,
                    phase_label=phase_label,
                )

                if self.state.stop_requested or self.state.emergency_stop:
                    break

                # Verify physical arrival at endpoint and auto-correct any shortfall
                time.sleep(0.06)
                current_pos = self.motor.read_position()
                v_chk, f_chk = self.daq.read_live(check_safety=True)
                self.state.append_sample(
                    time.time() - run_t0, cyc_num, phase_label, current_pos, v_chk, f_chk
                )

                for retry in range(1, 3):
                    reached = (
                        (current_pos <= target_pos + config.ARRIVAL_TOLERANCE_STEPS)
                        if direction < 0
                        else (current_pos >= target_pos - config.ARRIVAL_TOLERANCE_STEPS)
                    )
                    if reached or self.state.stop_requested or self.state.emergency_stop:
                        break

                    rem_delta = target_pos - current_pos
                    self._log(
                        f"[Auto-Correct {retry}/2] At {current_pos} steps (Target {target_pos}). "
                        f"Sending @0U{rem_delta:+d}..."
                    )
                    time.sleep(0.10)
                    self.motor.move_relative(rem_delta)
                    retry_wait = (abs(rem_delta) / max(100.0, float(self.state.speed_steps_s))) + 0.35
                    self._safe_wait_with_daq(
                        duration_s=retry_wait,
                        start_pos=current_pos,
                        target_pos=target_pos,
                        record_to_history=True,
                        run_t0=run_t0,
                        cyc=cyc_num,
                        phase_label=phase_label,
                    )
                    current_pos = self.motor.read_position()
                    v_chk, f_chk = self.daq.read_live(check_safety=True)
                    self.state.append_sample(
                        time.time() - run_t0, cyc_num, phase_label, current_pos, v_chk, f_chk
                    )

            else:
                completed_normally = not (self.state.stop_requested or self.state.emergency_stop)

            metrics = self.compute_summary_metrics()

            if completed_normally:
                self._log(
                    f"[COMPLETE] Recorded {metrics['samples']} samples | "
                    f"Peak Force: {metrics['max_force_g']:.1f} g | "
                    f"Stiffness: {metrics['stiffness_g_mm']:.2f} g/mm"
                )
                # Optional safe unload back to Home after data recording stops
                if self.state.auto_return_home:
                    delta_home = home_pos - current_pos
                    if abs(delta_home) > config.ARRIVAL_TOLERANCE_STEPS:
                        self._log(
                            f"[Auto-Unload] Returning to Home ({home_pos} steps) to relieve load..."
                        )
                        time.sleep(0.15)
                        self.motor.move_relative(delta_home)
                        wait_s = (
                            abs(delta_home) / max(100.0, float(self.state.speed_steps_s))
                        ) + 0.35
                        self._safe_wait_with_daq(
                            duration_s=wait_s,
                            start_pos=current_pos,
                            target_pos=home_pos,
                            record_to_history=False,
                        )
                        final_home = self.motor.read_position()
                        self.state.live_pos_steps = final_home
                        self.state.ready_at_farthest = False
                        self._log(f"[Auto-Unload] Safely parked at {final_home} steps.")
                else:
                    self.state.ready_at_farthest = (
                        abs(current_pos - far_pos) <= config.ARRIVAL_TOLERANCE_STEPS
                    )
            else:
                self.state.ready_at_farthest = False
                self._log("[HALTED] Reverse cycle stopped by operator.")

            return metrics

        except ForceOverloadError as exc:
            self.state.emergency_stop = True
            self.state.ready_at_farthest = False
            self.motor.halt()
            self._log(f"[OVERLOAD ABORT] {exc}")
            self._emergency_retract_to_home()
            raise
        finally:
            self.daq.stop_stream()

    def compute_summary_metrics(self) -> Dict[str, float]:
        _, _, disp_mm, force_g = self.state.snapshot_arrays()
        n = len(force_g)
        if n < 2:
            return {"samples": n, "max_force_g": 0.0, "stiffness_g_mm": 0.0}

        stiffness = 0.0
        if float(np.ptp(disp_mm)) > 1e-4:
            slope, _ = np.polyfit(disp_mm, force_g, 1)
            stiffness = float(slope)

        return {
            "samples": n,
            "max_force_g": float(np.max(force_g)),
            "stiffness_g_mm": stiffness,
        }

    def export_data(self, chosen_path: str) -> Tuple[str, str]:
        """
        Saves two files from the operator's chosen filename:
          1. <name>.csv : Full structured dataset (Time, Cycle, Phase, Steps, mm, Volts, Force_g, Force_N)
          2. <name>     : Extensionless 2-column raw 'File' (Steps\tVoltage) for MATLAB compatibility
        """
        with self.state._lock:
            n = len(self.state.time_s)
            if n == 0:
                raise RuntimeError("No recorded data to export. Run a cycle first.")
            t_arr = list(self.state.time_s)
            c_arr = list(self.state.cycle_num)
            p_arr = list(self.state.phase)
            s_arr = list(self.state.pos_steps)
            d_arr = list(self.state.disp_mm)
            v_arr = list(self.state.voltage_v)
            f_arr = list(self.state.force_g)

        base, ext = os.path.splitext(chosen_path.strip())
        if ext.lower() not in (".csv", ".txt", ".mat", ".dat"):
            base = chosen_path.strip()

        csv_path = base + ".csv"
        raw_path = base

        with open(csv_path, "w", encoding="utf-8", newline="") as cf:
            writer = csv.writer(cf)
            writer.writerow([
                "Time_s",
                "Cycle",
                "Phase",
                "Position_steps",
                "Displacement_mm",
                "Voltage_Raw_V",
                "Voltage_Tared_V",
                "Force_g",
                "Force_N",
            ])
            for i in range(n):
                tared_v = v_arr[i] - self.daq.v_tare
                force_n = (f_arr[i] / 1000.0) * config.GRAVITY_M_S2
                writer.writerow([
                    f"{t_arr[i]:.4f}",
                    c_arr[i],
                    p_arr[i],
                    s_arr[i],
                    f"{d_arr[i]:.5f}",
                    f"{v_arr[i]:.6f}",
                    f"{tared_v:.6f}",
                    f"{f_arr[i]:.3f}",
                    f"{force_n:.5f}",
                ])

        with open(raw_path, "w", encoding="ascii", newline="\r\n") as rf:
            for i in range(n):
                rf.write(f"{float(s_arr[i]):.3f}\t{float(v_arr[i]):.3f}\n")

        return csv_path, raw_path