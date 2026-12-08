"""
cycle_engine.py
Core state container, Move-to-Farthest pre-positioning, Reversed Back-and-Forth
indentation engine (Farthest -> Home -> Farthest ...), metrics and file export.

Main changes from the previous version (see ANALYSIS.md for the reasons):
  * One monitored-move routine is used for every motion (approach, cycles,
    auto-correct, auto-unload, jog, return home). The force is checked during
    every move, including jogs and Return Home.
  * Position during a move is still estimated (COM4 must stay quiet), but the
    estimate now starts from the moment the command left the PC, is labelled
    "est" in the export, and every measured end point is labelled "meas".
  * The command period = max(dwell, travel) rule from LabVIEW is kept, but the
    hold part after arrival is now labelled as a separate "hold" segment.
  * Stop finishes the current move with force monitoring still on (it used to
    stop monitoring while the motor kept moving). E-Stop halts immediately and
    stays latched until Reset E-Stop.
  * Any unexpected error during motion (not just overload) halts and retracts.
  * Stiffness is fitted per cycle on loading and unloading separately, using
    only moving, in-contact samples, instead of one line through everything.
  * Timing uses time.monotonic(), which cannot jump when Windows syncs the clock.
"""

import csv
import os
import threading
import time
from dataclasses import dataclass, field
from datetime import datetime
from typing import Callable, Dict, List, Optional, Tuple

import numpy as np

import config
from hardware import DAQError, ForceDAQ, MotorDriver

PHASE_PULL = "Pull_To_Home"        # unloading (Farthest -> Home)
PHASE_PUSH = "Push_To_Farthest"    # loading   (Home -> Farthest)
PHASE_START = "Start_Farthest"

SEG_MOVE = "move"
SEG_HOLD = "hold"
SEG_END = "end"                    # measured endpoint after a move

SRC_EST = "est"
SRC_MEAS = "meas"

SOFTWARE_VERSION = "reverse-indenter 2.0"


class EmergencyStop(RuntimeError):
    """Raised inside the engine when the operator pressed E-Stop."""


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
    live_pos_measured: bool = False
    live_voltage_v: float = 0.0
    live_force_g: float = 0.0
    live_clamped: bool = False
    ready_at_farthest: bool = False
    is_busy: bool = False
    stop_requested: bool = False
    emergency_stop: bool = False

    # --- Recorded Dataset (Only Captured During Active Reverse Cycles) ---
    time_s: List[float] = field(default_factory=list)
    cycle_num: List[int] = field(default_factory=list)
    phase: List[str] = field(default_factory=list)
    segment: List[str] = field(default_factory=list)
    pos_source: List[str] = field(default_factory=list)
    pos_steps: List[int] = field(default_factory=list)
    disp_mm: List[float] = field(default_factory=list)
    voltage_v: List[float] = field(default_factory=list)
    force_g: List[float] = field(default_factory=list)
    clamped: List[bool] = field(default_factory=list)

    # --- Run metadata (frozen at START so a later re-tare can't change exports) ---
    run_meta: Dict[str, object] = field(default_factory=dict)
    run_t0_monotonic: float = 0.0
    fullrate_t: np.ndarray = field(default_factory=lambda: np.empty(0))
    fullrate_v: np.ndarray = field(default_factory=lambda: np.empty(0))

    def __post_init__(self) -> None:
        self._lock = threading.Lock()

    def clear_recording(self) -> None:
        with self._lock:
            for lst in (
                self.time_s, self.cycle_num, self.phase, self.segment, self.pos_source,
                self.pos_steps, self.disp_mm, self.voltage_v, self.force_g, self.clamped,
            ):
                lst.clear()
            self.run_meta = {}
            self.fullrate_t = np.empty(0)
            self.fullrate_v = np.empty(0)

    def set_live(self, steps: int, measured: bool, volt_v: float, force_val_g: float,
                 clamped: bool) -> None:
        with self._lock:
            self.live_pos_steps = int(steps)
            self.live_pos_measured = measured
            self.live_voltage_v = volt_v
            self.live_force_g = force_val_g
            self.live_clamped = clamped

    def append_sample(
        self,
        t_s: float,
        cyc: int,
        phase_label: str,
        segment: str,
        source: str,
        steps: int,
        volt_v: float,
        force_val_g: float,
        clamped: bool,
    ) -> None:
        rel_mm = (steps - self.home_steps) / config.STEPS_PER_MM
        self.set_live(steps, source == SRC_MEAS, volt_v, force_val_g, clamped)
        with self._lock:
            self.time_s.append(t_s)
            self.cycle_num.append(cyc)
            self.phase.append(phase_label)
            self.segment.append(segment)
            self.pos_source.append(source)
            self.pos_steps.append(int(steps))
            self.disp_mm.append(rel_mm)
            self.voltage_v.append(volt_v)
            self.force_g.append(force_val_g)
            self.clamped.append(clamped)

    def snapshot_arrays(self) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        with self._lock:
            return (
                np.asarray(self.time_s, dtype=float),
                np.asarray(self.pos_steps, dtype=float),
                np.asarray(self.disp_mm, dtype=float),
                np.asarray(self.force_g, dtype=float),
            )

    def snapshot_full(self) -> Dict[str, np.ndarray]:
        with self._lock:
            return {
                "time_s": np.asarray(self.time_s, dtype=float),
                "cycle": np.asarray(self.cycle_num, dtype=int),
                "phase": np.asarray(self.phase, dtype=object),
                "segment": np.asarray(self.segment, dtype=object),
                "source": np.asarray(self.pos_source, dtype=object),
                "pos_steps": np.asarray(self.pos_steps, dtype=float),
                "disp_mm": np.asarray(self.disp_mm, dtype=float),
                "voltage_v": np.asarray(self.voltage_v, dtype=float),
                "force_g": np.asarray(self.force_g, dtype=float),
                "clamped": np.asarray(self.clamped, dtype=bool),
            }


def fit_slope(x: np.ndarray, y: np.ndarray) -> Optional[float]:
    if x.size < 3 or float(np.ptp(x)) < 1e-4:
        return None
    slope, _ = np.polyfit(x, y, 1)
    return float(slope)


def compute_cycle_stiffness(data: Dict[str, np.ndarray]) -> List[Dict[str, object]]:
    """
    Per cycle: loading stiffness from Push_To_Farthest moving samples above
    FIT_MIN_FORCE_FRACTION of that cycle's peak; unloading stiffness from the
    top FIT_UNLOAD_UPPER_FRACTION of the Pull_To_Home curve. Clamped samples
    (0 V floor) are excluded.
    """
    out: List[Dict[str, object]] = []
    if data["force_g"].size == 0:
        return out
    usable = (data["segment"] == SEG_MOVE) & (~data["clamped"])
    for cyc in sorted(set(int(c) for c in data["cycle"])):
        in_cyc = data["cycle"] == cyc
        peak = float(np.max(data["force_g"][in_cyc])) if np.any(in_cyc) else 0.0
        row: Dict[str, object] = {"cycle": cyc, "peak_force_g": peak,
                                  "loading_g_mm": None, "unloading_g_mm": None}
        if peak > 0:
            m_load = in_cyc & usable & (data["phase"] == PHASE_PUSH) & (
                data["force_g"] >= config.FIT_MIN_FORCE_FRACTION * peak)
            m_unld = in_cyc & usable & (data["phase"] == PHASE_PULL) & (
                data["force_g"] >= (1.0 - config.FIT_UNLOAD_UPPER_FRACTION) * peak)
            row["loading_g_mm"] = fit_slope(data["disp_mm"][m_load], data["force_g"][m_load])
            row["unloading_g_mm"] = fit_slope(data["disp_mm"][m_unld], data["force_g"][m_unld])
        out.append(row)
    return out


class ReverseCycleEngine:
    """
    Controls:
      1. Parameter validation & speed setup.
      2. Force-monitored positioning to the Farthest Start Point.
      3. Reversed Back-and-Forth sequence: Farthest -> Home -> Farthest (x N cycles).
      4. Force-monitored manual jog / return home.
      5. Safe overload retraction and structured file export.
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
        self._speed_sent: Optional[int] = None   # last speed written to the controller

    def _log(self, msg: str) -> None:
        if self._log_cb:
            self._log_cb(msg)
        else:
            print(msg)

    # ------------------------------------------------------------ parameters
    @staticmethod
    def derive(home_steps: int, stroke_mm: float, stroke_time_s: float) -> Tuple[int, int, int]:
        stroke_steps = int(round(stroke_mm * config.STEPS_PER_MM))
        farthest_steps = home_steps + stroke_steps
        speed_steps_s = int(stroke_steps // stroke_time_s)
        return stroke_steps, farthest_steps, speed_steps_s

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
        if self.state.is_busy:
            raise RuntimeError("Cannot change parameters while the indenter is moving.")
        for name, val in (("Stroke distance", stroke_mm), ("Stroke time", stroke_time_s),
                          ("Dwell time", dwell_time_s), ("Force cutoff", force_cutoff_g)):
            if not np.isfinite(val):
                raise ValueError(f"{name} must be a number.")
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
                f"Force cutoff must be > 0 and <= {config.ABSOLUTE_MAX_FORCE_G:.0f} g."
            )

        stroke_steps, farthest_steps, speed_steps_s = self.derive(
            home_steps, stroke_mm, stroke_time_s)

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

        if speed_steps_s != self.state.speed_steps_s:
            self._speed_sent = None   # new speed must be written before the next move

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

        self.state.ready_at_farthest = (
            self.state.live_pos_measured
            and abs(self.state.live_pos_steps - farthest_steps) <= config.ARRIVAL_TOLERANCE_STEPS
        )

    def travel_time_s(self, steps: int) -> float:
        return abs(steps) / max(1.0, float(self.state.speed_steps_s)) + config.TRAVEL_BUFFER_S

    def command_period_s(self) -> Tuple[float, float]:
        """(period per half-cycle, hold after arrival). LabVIEW rule: period = max(dwell, travel)."""
        travel = self.travel_time_s(self.state.stroke_steps)
        period = max(float(self.state.dwell_time_s), travel)
        return period, period - travel

    def ensure_speed(self, force: bool = False) -> None:
        spd = int(self.state.speed_steps_s)
        if force or self._speed_sent != spd:
            self.motor.set_speed(spd)
            self._speed_sent = spd
            time.sleep(0.15)

    # ----------------------------------------------------------- E-stop API
    def emergency_stop(self) -> bool:
        """Called from the GUI thread. Latches E-stop and sends the halt command."""
        self.state.stop_requested = True
        self.state.emergency_stop = True
        self.state.ready_at_farthest = False
        return self.motor.halt()

    def reset_emergency_stop(self) -> None:
        if self.state.is_busy:
            raise RuntimeError("Wait for the current action to finish before resetting.")
        self.state.emergency_stop = False
        self.state.stop_requested = False
        self.motor.reset_estop()

    def _begin_action(self) -> None:
        if self.state.emergency_stop or self.motor.emergency_stopped:
            raise EmergencyStop("Emergency Stop is latched. Press 'Reset E-Stop' first.")
        self.state.stop_requested = False

    def _check_estop(self) -> None:
        if self.state.emergency_stop:
            raise EmergencyStop("Emergency Stop pressed.")

    # ------------------------------------------------------- monitored waits
    def _read_force(self, check_safety: bool = True) -> Tuple[float, float, bool]:
        v, f = self.daq.read_live(check_safety=check_safety)
        return v, f, self.daq.last_clamped

    def _monitored_wait(
        self,
        duration_s: float,
        t_start: float,
        start_pos: int,
        target_pos: int,
        record: bool,
        cyc: int = 0,
        phase_label: str = "",
        segment: str = SEG_MOVE,
        stop_breaks: bool = False,
        monitored: bool = True,
    ) -> None:
        """
        Keeps COM4 completely quiet (verified: any serial traffic mid-move
        interrupts the TL3T) while polling the DAQ for live force and safety.
        Position is estimated from t_start (time the command left the PC).

        Stop does not end a move early (stop_breaks=False), so force monitoring
        stays on until the motor has really finished. E-stop always breaks.
        """
        end_t = t_start + duration_s
        delta_total = target_pos - start_pos
        direction = 1 if delta_total >= 0 else -1
        speed = max(1, self.state.speed_steps_s)

        while True:
            self._check_estop()
            if stop_breaks and self.state.stop_requested:
                return
            now = time.monotonic()
            if now >= end_t:
                return
            if monitored:
                v_now, f_now, clamped = self._read_force(check_safety=True)
                t_ref = self.daq.last_block_t_mid or now
            else:
                v_now, f_now, clamped = self.state.live_voltage_v, self.state.live_force_g, False
                t_ref = now
            # position estimated at the centre of the force block, from the send time
            moved = min(abs(delta_total), int(round(speed * max(0.0, t_ref - t_start))))
            est_pos = start_pos + direction * moved

            if record:
                self.state.append_sample(
                    t_s=t_ref - self.state.run_t0_monotonic, cyc=cyc, phase_label=phase_label,
                    segment=segment, source=SRC_EST, steps=est_pos, volt_v=v_now,
                    force_val_g=f_now, clamped=clamped,
                )
            else:
                self.state.set_live(est_pos, False, v_now, f_now, clamped)

            rem = end_t - time.monotonic()
            if rem > 0:
                time.sleep(min(config.SAFETY_POLL_S, rem))

    def _measure_endpoint(self, record: bool, cyc: int = 0, phase_label: str = "",
                          monitored: bool = True) -> int:
        time.sleep(0.06)
        pos = self.motor.read_position()
        if monitored:
            v, f, clamped = self._read_force(check_safety=True)
        else:
            v, f, clamped = self.state.live_voltage_v, self.state.live_force_g, False
        if record:
            self.state.append_sample(
                time.monotonic() - self.state.run_t0_monotonic, cyc, phase_label, SEG_END,
                SRC_MEAS, pos, v, f, clamped)
        else:
            self.state.set_live(pos, True, v, f, clamped)
        return pos

    def _move_to(
        self,
        target: int,
        current: int,
        record: bool,
        cyc: int = 0,
        phase_label: str = "",
        hold_s: float = 0.0,
        retries: int = 2,
        monitored: bool = True,
        label: str = "Move",
    ) -> int:
        """
        Force-monitored relative move with measured-endpoint verification and
        up to `retries` auto-corrections. Returns the measured final position.
        """
        pos = current
        for attempt in range(retries + 1):
            delta = target - pos
            if abs(delta) <= config.ARRIVAL_TOLERANCE_STEPS:
                break
            self._check_estop()
            if attempt > 0:
                self._log(f"[Auto-Correct {attempt}/{retries}] At {pos} steps "
                          f"(Target {target}). Sending @0U{delta:+d}...")
                time.sleep(0.10)
            t_sent = self.motor.move_relative(delta, from_steps=pos)
            self._monitored_wait(self.travel_time_s(delta), t_sent, pos, target, record,
                                 cyc, phase_label, SEG_MOVE, monitored=monitored)
            if attempt == 0 and hold_s > 0:
                self._monitored_wait(hold_s, time.monotonic(), target, target, record,
                                     cyc, phase_label, SEG_HOLD, stop_breaks=True,
                                     monitored=monitored)
            pos = self._measure_endpoint(record, cyc, phase_label, monitored=monitored)
        if abs(target - pos) > config.ARRIVAL_TOLERANCE_STEPS:
            self._log(f"[{label}] WARNING: ended at {pos} steps, target was {target}.")
        return pos

    def _halt_and_retract(self, reason: str) -> None:
        self.state.emergency_stop = True
        self.state.ready_at_farthest = False
        sent = self.motor.halt()
        self._log(f"[SAFETY] {reason}")
        if not sent:
            self._log("[SAFETY] WARNING: halt command could not be written to COM4. "
                      "Use the controller's hardware stop!")
        self._emergency_retract_to_home()

    def _emergency_retract_to_home(self) -> None:
        """Retracts toward home_steps after a fault. Only ever moves away from the sample."""
        try:
            time.sleep(0.10)
            pos_now = self.motor.read_position()
            delta_home = self.state.home_steps - pos_now
            if delta_home < -5:
                self._log(f"[SAFETY RETRACT] Pulling back {delta_home} steps to Home "
                          f"({self.state.home_steps})...")
                self.motor.move_relative(delta_home, allow_during_estop=True)
                wait_s = abs(delta_home) / max(400.0, float(self.state.speed_steps_s)) \
                    + config.TRAVEL_BUFFER_S
                time.sleep(wait_s)   # no 8 s cap: reading early would abort the retract
                pos_now = self.motor.read_position()
            self.state.set_live(pos_now, True, self.state.live_voltage_v,
                                self.state.live_force_g, False)
            self._log(f"[SAFETY RETRACT] Now at {pos_now} steps. E-Stop is latched; "
                      "check the sample, then press Reset E-Stop.")
        except Exception as exc:  # noqa: BLE001
            self._log(f"[SAFETY RETRACT WARNING] Could not confirm return: {exc}")

    def _tare_checks(self, pos_now: int) -> None:
        if not self.daq.is_tared:
            if pos_now <= self.state.home_steps + 50:
                v_zero = self.daq.tare_baseline()
                self._log(f"[Pre-Position] Auto-tared at {v_zero:.5f} V (at {pos_now} steps, "
                          "assumed unloaded). Make sure the tip is not touching the sample.")
            else:
                self._log("[WARNING] Sensor not tared. Forces are relative to 0 V until you "
                          "return Home and Zero/Tare.")
        if self.daq.tare_near_floor():
            self._log(
                f"[WARNING] Tare voltage {self.daq.v_tare:.4f} V is at the UAB-3000's 0 V floor. "
                "Small forces and anything below zero will read as 0 g. Consider offsetting "
                "the amplifier zero so the unloaded output is slightly positive.")

    # =========================================================================
    # Action 1: "Move to Farthest Point (Set Start)"
    # =========================================================================
    def move_to_farthest_start(self) -> int:
        self._begin_action()
        self.state.ready_at_farthest = False

        self.motor.check_connection()
        self.ensure_speed(force=True)
        pos_now = self.motor.read_position()
        self.state.set_live(pos_now, True, self.state.live_voltage_v, self.state.live_force_g,
                            False)
        self._tare_checks(pos_now)

        target = self.state.farthest_steps
        self.daq.start_stream()
        try:
            self._log(f"[Set Farthest] Moving {target - pos_now:+d} steps ({pos_now} -> {target})...")
            pos_now = self._move_to(target, pos_now, record=False, label="Set Farthest")
            arrived = abs(pos_now - target) <= config.ARRIVAL_TOLERANCE_STEPS
            self.state.ready_at_farthest = arrived
            if arrived:
                self._log(f"[READY] At Farthest Start ({pos_now} steps | Force: "
                          f"{self.state.live_force_g:.1f} g). Ready to START REVERSE CYCLE.")
            return pos_now
        except EmergencyStop:
            self._log("[EMERGENCY STOP] Positioning aborted.")
            raise
        except Exception as exc:
            self._halt_and_retract(f"Fault during pre-position: {exc}")
            raise
        finally:
            self.daq.stop_stream()

    # =========================================================================
    # Action 2: "START REVERSE CYCLE"
    # =========================================================================
    def run_reverse_cycles(self, capture_full_rate: bool = True) -> Dict[str, object]:
        self._begin_action()
        self.motor.check_connection()
        current_pos = self.motor.read_position()
        self.state.set_live(current_pos, True, self.state.live_voltage_v,
                            self.state.live_force_g, False)

        if abs(current_pos - self.state.farthest_steps) > config.START_POSITION_TOLERANCE_STEPS:
            self.state.ready_at_farthest = False
            raise RuntimeError(
                f"Indenter is at {current_pos} steps, not at Farthest Start "
                f"({self.state.farthest_steps} steps).\n\n"
                "Please click 'Move to Farthest Point (Set Start)' first."
            )
        if not self.daq.is_tared:
            self._log("[WARNING] Running without a tare: forces are relative to 0 V.")

        self.ensure_speed(force=True)
        self.state.clear_recording()

        period, hold_s = self.command_period_s()
        home_pos, far_pos = self.state.home_steps, self.state.farthest_steps
        self.state.run_meta = {
            "software": SOFTWARE_VERSION,
            "started": datetime.now().isoformat(timespec="seconds"),
            "home_steps": home_pos, "farthest_steps": far_pos,
            "stroke_steps": self.state.stroke_steps, "stroke_mm": self.state.stroke_mm,
            "stroke_time_s": self.state.stroke_time_s, "dwell_time_s": self.state.dwell_time_s,
            "command_period_s": round(period, 4), "hold_after_arrival_s": round(hold_s, 4),
            "speed_steps_s": self.state.speed_steps_s, "cycles": self.state.cycles,
            "force_cutoff_g": self.state.force_cutoff_g,
            "tare_v": self.daq.v_tare, "tared": self.daq.is_tared,
            "grams_per_volt": self.daq.grams_per_volt,
            "steps_per_mm": config.STEPS_PER_MM,
            "daq_rate_hz": config.DAQ_SAMPLE_RATE_HZ,
            "position_note": "Position_steps during moves is estimated from commanded speed "
                             "(Position_Source=est); endpoints are read from the controller (meas).",
        }

        total_half = self.state.cycles * 2
        self._log(f"[START] {self.state.cycles} reversed cycles ({total_half} moves): "
                  f"{far_pos} <-> {home_pos} steps at {self.state.speed_steps_s} steps/s. "
                  f"Period {period:.2f} s per move, hold {hold_s:.2f} s after arrival.")
        if hold_s <= 0.0 and self.state.dwell_time_s > 0:
            self._log("[NOTE] Dwell is shorter than the stroke travel time, so there is no "
                      "hold at the end points (LabVIEW-compatible behaviour).")

        self.daq.start_stream(capture=capture_full_rate)
        self.state.run_t0_monotonic = time.monotonic()
        completed = False
        try:
            v0, f0, c0 = self._read_force(check_safety=True)
            self.state.append_sample(0.0, 1, PHASE_START, SEG_END, SRC_MEAS, current_pos,
                                     v0, f0, c0)

            for half_idx in range(1, total_half + 1):
                if self.state.stop_requested:
                    break
                cyc = (half_idx + 1) // 2
                is_pull = half_idx % 2 == 1
                target = home_pos if is_pull else far_pos
                phase = PHASE_PULL if is_pull else PHASE_PUSH
                self._log(f"[Cycle {cyc}/{self.state.cycles} | Cmd {half_idx}/{total_half}] "
                          f"{phase}: {target - current_pos:+d} steps ({current_pos} -> {target})")
                time.sleep(0.08)
                current_pos = self._move_to(target, current_pos, record=True, cyc=cyc,
                                            phase_label=phase, hold_s=hold_s, label=phase)
            else:
                completed = True

            metrics = self.compute_summary_metrics()
            if completed:
                self._log(f"[COMPLETE] {metrics['samples']} samples | Peak {metrics['max_force_g']:.1f} g | "
                          f"Loading k {self._fmt(metrics['loading_stiffness_g_mm'])} g/mm | "
                          f"Unloading k {self._fmt(metrics['unloading_stiffness_g_mm'])} g/mm")
            else:
                self._log("[STOPPED] Sequence stopped by operator after the current move.")

            if self.state.auto_return_home:
                if abs(home_pos - current_pos) > config.ARRIVAL_TOLERANCE_STEPS:
                    self._log(f"[Auto-Unload] Returning to Home ({home_pos} steps)...")
                    time.sleep(0.15)
                    current_pos = self._move_to(home_pos, current_pos, record=False,
                                                label="Auto-Unload")
                    self._log(f"[Auto-Unload] Parked at {current_pos} steps.")
            self.state.ready_at_farthest = (
                abs(current_pos - far_pos) <= config.ARRIVAL_TOLERANCE_STEPS)
            return metrics

        except EmergencyStop:
            self.state.ready_at_farthest = False
            self._log("[EMERGENCY STOP] Sequence aborted. Data recorded so far can still be exported.")
            raise
        except Exception as exc:
            self._halt_and_retract(f"Fault during cycle: {exc}")
            raise
        finally:
            self.daq.stop_stream()
            if self.daq.capture_enabled:
                t_cap, v_cap = self.daq.take_capture()
                self.state.fullrate_t = t_cap - self.state.run_t0_monotonic
                self.state.fullrate_v = v_cap

    # =========================================================================
    # Manual motion (jog / return home), force-monitored
    # =========================================================================
    def manual_move(self, delta_steps: int, label: str = "Jog") -> int:
        self._begin_action()
        self.ensure_speed()
        pos = self.motor.read_position()
        target = pos + int(delta_steps)
        MotorDriver._check_absolute(target, f"{label} target")
        monitored = True
        try:
            self.daq.start_stream()
        except Exception as exc:  # noqa: BLE001
            if delta_steps > 0:
                raise DAQError(f"Cannot push without force monitoring: {exc}") from exc
            monitored = False
            self._log(f"[{label}] DAQ unavailable ({exc}); retracting without force monitoring.")
        try:
            pos = self._move_to(target, pos, record=False, monitored=monitored, label=label)
            self.state.ready_at_farthest = (
                abs(pos - self.state.farthest_steps) <= config.ARRIVAL_TOLERANCE_STEPS)
            return pos
        except EmergencyStop:
            raise
        except Exception as exc:
            self._halt_and_retract(f"Fault during {label}: {exc}")
            raise
        finally:
            self.daq.stop_stream()

    def return_home(self) -> int:
        self._begin_action()
        self.ensure_speed()
        pos = self.motor.read_position()
        return self.manual_move(self.state.home_steps - pos, label="Return Home")

    # =========================================================================
    # Metrics & export
    # =========================================================================
    @staticmethod
    def _fmt(val: Optional[float]) -> str:
        return "n/a" if val is None else f"{val:.2f}"

    def compute_summary_metrics(self) -> Dict[str, object]:
        data = self.state.snapshot_full()
        n = int(data["force_g"].size)
        per_cycle = compute_cycle_stiffness(data)
        load = [r["loading_g_mm"] for r in per_cycle if r["loading_g_mm"] is not None]
        unld = [r["unloading_g_mm"] for r in per_cycle if r["unloading_g_mm"] is not None]
        legacy = fit_slope(data["disp_mm"], data["force_g"]) if n >= 2 else None
        return {
            "samples": n,
            "max_force_g": float(np.nanmax(data["force_g"])) if n else 0.0,
            "loading_stiffness_g_mm": float(np.mean(load)) if load else None,
            "unloading_stiffness_g_mm": float(np.mean(unld)) if unld else None,
            "legacy_all_data_slope_g_mm": legacy,
            "clamped_fraction": float(np.mean(data["clamped"])) if n else 0.0,
            "per_cycle": per_cycle,
        }

    def export_data(self, chosen_path: str) -> List[str]:
        """
        Writes, from the chosen base name:
          1. <name>.csv        full dataset (original 9 columns first, then
                               Position_Source, Segment, Clamped_0V)
          2. <name>            extensionless 2-column raw 'File' (Steps<TAB>Voltage),
                               unchanged for MATLAB compatibility
          3. <name>_meta.txt   run parameters, tare, and per-cycle stiffness
          4. <name>_1kHz.csv   every DAQ sample with interpolated position (if captured)
        Returns the list of paths written.
        """
        data = self.state.snapshot_full()
        n = int(data["time_s"].size)
        if n == 0:
            raise RuntimeError("No recorded data to export. Run a cycle first.")
        meta = dict(self.state.run_meta)
        v_tare = float(meta.get("tare_v", self.daq.v_tare))

        base, ext = os.path.splitext(chosen_path.strip())
        if ext.lower() not in (".csv", ".txt", ".mat", ".dat"):
            base = chosen_path.strip()
        csv_path, raw_path = base + ".csv", base
        meta_path, full_path = base + "_meta.txt", base + "_1kHz.csv"
        written = []

        with open(csv_path, "w", encoding="utf-8", newline="") as cf:
            w = csv.writer(cf)
            w.writerow(["Time_s", "Cycle", "Phase", "Position_steps", "Displacement_mm",
                        "Voltage_Raw_V", "Voltage_Tared_V", "Force_g", "Force_N",
                        "Position_Source", "Segment", "Clamped_0V"])
            for i in range(n):
                f_g = float(data["force_g"][i])
                w.writerow([
                    f"{data['time_s'][i]:.4f}", int(data["cycle"][i]), data["phase"][i],
                    int(data["pos_steps"][i]), f"{data['disp_mm'][i]:.5f}",
                    f"{data['voltage_v'][i]:.6f}", f"{data['voltage_v'][i] - v_tare:.6f}",
                    f"{f_g:.3f}", f"{(f_g / 1000.0) * config.GRAVITY_M_S2:.5f}",
                    data["source"][i], data["segment"][i], int(bool(data["clamped"][i])),
                ])
        written.append(csv_path)

        with open(raw_path, "w", encoding="ascii", newline="\r\n") as rf:
            for i in range(n):
                rf.write(f"{float(data['pos_steps'][i]):.3f}\t{float(data['voltage_v'][i]):.3f}\n")
        written.append(raw_path)

        metrics = self.compute_summary_metrics()
        with open(meta_path, "w", encoding="utf-8") as mf:
            mf.write("# Reverse indenter run metadata\n")
            for k, v in meta.items():
                mf.write(f"{k}: {v}\n")
            mf.write(f"samples: {metrics['samples']}\n")
            mf.write(f"max_force_g: {metrics['max_force_g']:.3f}\n")
            mf.write(f"clamped_fraction: {metrics['clamped_fraction']:.4f}\n")
            mf.write(f"loading_stiffness_mean_g_mm: {self._fmt(metrics['loading_stiffness_g_mm'])}\n")
            mf.write(f"unloading_stiffness_mean_g_mm: {self._fmt(metrics['unloading_stiffness_g_mm'])}\n")
            mf.write("legacy_all_data_slope_g_mm (old method, not a stiffness): "
                     f"{self._fmt(metrics['legacy_all_data_slope_g_mm'])}\n")
            mf.write("cycle,peak_force_g,loading_g_mm,unloading_g_mm\n")
            for r in metrics["per_cycle"]:
                mf.write(f"{r['cycle']},{r['peak_force_g']:.3f},{self._fmt(r['loading_g_mm'])},"
                         f"{self._fmt(r['unloading_g_mm'])}\n")
        written.append(meta_path)

        t_full, v_full = self.state.fullrate_t, self.state.fullrate_v
        if t_full.size:
            pos_full = np.interp(t_full, data["time_s"], data["pos_steps"])
            with open(full_path, "w", encoding="utf-8", newline="") as ff:
                w = csv.writer(ff)
                w.writerow(["Time_s", "Position_steps_interp", "Displacement_mm",
                            "Voltage_Raw_V", "Force_g"])
                gpv = float(meta.get("grams_per_volt", self.daq.grams_per_volt))
                for t, p, v in zip(t_full, pos_full, v_full):
                    w.writerow([f"{t:.4f}", f"{p:.1f}",
                                f"{(p - self.state.home_steps) / config.STEPS_PER_MM:.5f}",
                                f"{v:.6f}", f"{(v - v_tare) * gpv:.3f}"])
            written.append(full_path)
        return written
