"""
Mocked-hardware tests for the reverse indenter engine.
Run from the project folder:  python -m pytest -q tests
They use sim_hardware (no COM port, no NI-DAQmx needed).
"""

import csv
import os
import sys
import threading
import time

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import config  # noqa: E402
from cycle_engine import (  # noqa: E402
    EmergencyStop, ReverseCycleEngine, ReverseSystemState, SRC_EST, SRC_MEAS,
)
from hardware import DAQError, ForceOverloadError, MotorDriver, MotorError  # noqa: E402
from sim_hardware import SimDAQ, SimMotor, SimWorld  # noqa: E402


def make_rig(contact=1100, k=150.0, amp_zero_v=0.05, start=1000, cutoff=1500.0,
             stroke_mm=0.5, stroke_time=0.25, dwell=0.0, cycles=2, auto_home=True):
    world = SimWorld(start_steps=start, contact_steps=contact, stiffness_g_per_mm=k,
                     amp_zero_v=amp_zero_v)
    motor, daq = SimMotor(world, fast=True), SimDAQ(world)
    state = ReverseSystemState()
    logs = []
    eng = ReverseCycleEngine(state, motor, daq, log_callback=logs.append)
    eng.apply_parameters(home_steps=1000, stroke_mm=stroke_mm, stroke_time_s=stroke_time,
                         dwell_time_s=dwell, cycles=cycles, force_cutoff_g=cutoff,
                         auto_return_home=auto_home)
    return world, motor, daq, state, eng, logs


# ---------------------------------------------------------------- hardware layer
@pytest.mark.parametrize("raw,expected", [
    (b"0 7400\r\n", 7400), (b"0-120\r\n", -120), (b"\x0207400\r", 7400), (b"01000", 1000),
])
def test_parse_position_reply(raw, expected):
    assert MotorDriver.parse_position_reply(raw) == expected


def test_parse_position_reply_garbage():
    with pytest.raises(MotorError):
        MotorDriver.parse_position_reply(b"\r\n")


def test_relative_move_respects_absolute_limits():
    world = SimWorld()
    m = SimMotor(world, fast=True)
    with pytest.raises(MotorError):
        m.move_relative(+500, from_steps=config.MAX_SAFE_STEPS - 100)
    with pytest.raises(MotorError):
        m.move_relative(-1200, from_steps=1000)
    m.move_relative(-1000, from_steps=1000)   # exactly 0 is allowed


def test_halt_waits_for_port_held_by_other_thread():
    world = SimWorld()
    m = SimMotor(world, fast=True)
    started = threading.Event()

    def hold_port():
        with m._port_lock:
            started.set()
            time.sleep(0.4)

    threading.Thread(target=hold_port).start()
    started.wait()
    t0 = time.monotonic()
    assert m.halt() is True
    assert time.monotonic() - t0 >= 0.3
    assert world.commands[-1] == "@0U0"
    assert m.emergency_stopped


def _spiky_daq(n_spike: int):
    world = SimWorld()
    daq = SimDAQ(world, force_cutoff_g=100.0)
    daq.tare_baseline()
    daq.start_stream()
    orig = daq._read_new_samples

    def spiky():
        b = orig()
        if b.size:
            b = b.copy()
            b[:n_spike] += 300.0 / config.GRAMS_PER_VOLT
        return b

    daq._read_new_samples = spiky
    time.sleep(0.05)
    return daq


def test_daq_safety_ignores_short_noise_spike():
    # a 2 ms spike (shorter than SAFETY_MIN_SAMPLES) in an unloaded block is noise
    daq = _spiky_daq(2)
    v, f = daq.read_live(check_safety=True)
    assert f < 100.0


def test_daq_safety_trips_on_sustained_force_not_mean():
    # a 6 ms rise trips even though the 50 ms block mean stays far below the cutoff
    daq = _spiky_daq(config.SAFETY_MIN_SAMPLES + 1)
    with pytest.raises(ForceOverloadError):
        daq.read_live(check_safety=True)


# ------------------------------------------------------------------ engine runs
def test_full_run_quiet_com_and_stiffness():
    world, motor, daq, state, eng, logs = make_rig(stroke_mm=1.0, stroke_time=0.5)
    eng.move_to_farthest_start()
    assert state.ready_at_farthest
    assert daq.is_tared   # auto-tared at home
    m = eng.run_reverse_cycles()

    assert world.interrupted_moves == 0, "serial traffic during a move"
    assert abs(world.read_pos() - 1000) <= config.ARRIVAL_TOLERANCE_STEPS  # auto-unloaded
    data = state.snapshot_full()
    assert set(data["source"]) == {SRC_EST, SRC_MEAS}
    assert set(data["cycle"]) == {1, 2}
    # true loading stiffness 150 g/mm, unloading 135 g/mm (10 % hysteresis)
    assert m["loading_stiffness_g_mm"] == pytest.approx(150.0, rel=0.08)
    assert m["unloading_stiffness_g_mm"] == pytest.approx(135.0, rel=0.08)
    # peak: depth (2600 - 1100) steps = 0.9375 mm -> 140.6 g
    assert m["max_force_g"] == pytest.approx(140.6, rel=0.08)


def test_legacy_fit_is_biased_by_non_contact_region():
    # tip touches halfway through the stroke: the old one-line fit mixes in the
    # zero-force part and the hysteresis loop; the per-phase fit does not.
    world, motor, daq, state, eng, logs = make_rig(contact=1800, stroke_mm=1.0, stroke_time=0.5)
    eng.move_to_farthest_start()
    m = eng.run_reverse_cycles()
    assert m["loading_stiffness_g_mm"] == pytest.approx(150.0, rel=0.08)
    assert m["legacy_all_data_slope_g_mm"] < 110


def test_estimated_position_tracks_true_position():
    world, motor, daq, state, eng, logs = make_rig(stroke_mm=1.0, stroke_time=0.5)
    eng.move_to_farthest_start()
    errs = []
    orig = state.append_sample

    def spy(t_s, cyc, phase_label, segment, source, steps, *a, **kw):
        if source == SRC_EST:
            errs.append(steps - world.pos_at(daq.last_block_t_mid or time.monotonic()))
        return orig(t_s, cyc, phase_label, segment, source, steps, *a, **kw)

    state.append_sample = spy
    eng.run_reverse_cycles()
    # old code started the estimate ~120 ms late (~190 steps at 1600 steps/s)
    assert max(abs(e) for e in errs) < 40


def test_overload_halts_retracts_and_latches():
    world, motor, daq, state, eng, logs = make_rig(cutoff=30.0)
    with pytest.raises(ForceOverloadError):
        eng.move_to_farthest_start()
    assert "@0U0" in world.commands
    assert abs(world.read_pos() - 1000) <= 10
    assert state.emergency_stop and motor.emergency_stopped
    with pytest.raises(EmergencyStop):
        eng.manual_move(100)
    eng.reset_emergency_stop()
    eng.manual_move(-100)   # retract away is allowed after reset
    assert abs(world.read_pos() - 900) <= config.ARRIVAL_TOLERANCE_STEPS


def test_operator_estop_mid_move():
    world, motor, daq, state, eng, logs = make_rig(stroke_mm=2.0, stroke_time=1.0)
    eng.move_to_farthest_start()
    threading.Timer(0.5, eng.emergency_stop).start()
    with pytest.raises(EmergencyStop):
        eng.run_reverse_cycles()
    p = world.read_pos()
    assert 1200 < p < 4000, f"motor should have stopped mid-stroke, at {p}"
    assert len(state.time_s) > 0   # partial data kept for export


def test_stop_finishes_current_move_then_unloads():
    world, motor, daq, state, eng, logs = make_rig(stroke_mm=1.0, stroke_time=0.5, cycles=3)
    eng.move_to_farthest_start()

    def press_stop():
        state.stop_requested = True

    threading.Timer(0.3, press_stop).start()
    eng.run_reverse_cycles()
    assert world.interrupted_moves == 0
    assert abs(world.read_pos() - 1000) <= config.ARRIVAL_TOLERANCE_STEPS
    assert max(state.cycle_num) == 1
    assert any("STOPPED" in l for l in logs)


def test_daq_failure_mid_run_halts_and_retracts():
    world, motor, daq, state, eng, logs = make_rig(stroke_mm=1.0, stroke_time=0.5)
    eng.move_to_farthest_start()
    daq.fail_after_reads = daq._reads + 5
    with pytest.raises(DAQError):
        eng.run_reverse_cycles()
    assert "@0U0" in world.commands
    assert abs(world.read_pos() - 1000) <= 10


def test_jog_rules():
    world, motor, daq, state, eng, logs = make_rig()
    with pytest.raises(MotorError):
        eng.manual_move(-5000)                 # would go below 0 steps
    pos = eng.manual_move(400)
    assert abs(pos - 1400) <= config.ARRIVAL_TOLERANCE_STEPS
    assert world.interrupted_moves == 0
    # long jog: old code capped the wait at 2 s and read position mid-move
    eng.apply_parameters(1000, 0.5, 0.25, 0.0, 1, 1500.0, True)   # speed 3200
    pos = eng.manual_move(-400)
    assert world.interrupted_moves == 0
    # pushing without a working DAQ is refused
    daq.start_stream = lambda capture=False: (_ for _ in ()).throw(DAQError("no DAQ"))
    with pytest.raises(DAQError):
        eng.manual_move(100)
    eng.manual_move(-100)                      # retracting is still allowed


def test_start_requires_farthest():
    world, motor, daq, state, eng, logs = make_rig()
    with pytest.raises(RuntimeError):
        eng.run_reverse_cycles()


def test_unipolar_floor_detection():
    world, motor, daq, state, eng, logs = make_rig(amp_zero_v=0.0)
    daq.tare_baseline()
    assert daq.tare_near_floor()
    eng.move_to_farthest_start()
    assert any("0 V floor" in l for l in logs)
    m = eng.run_reverse_cycles()
    assert m["clamped_fraction"] > 0.1


def test_dwell_hold_segment():
    world, motor, daq, state, eng, logs = make_rig(dwell=1.0, cycles=1)
    eng.move_to_farthest_start()
    period, hold = eng.command_period_s()
    assert hold == pytest.approx(1.0 - (800 / 3200 + config.TRAVEL_BUFFER_S))
    eng.run_reverse_cycles()
    assert "hold" in set(state.segment)


def test_export(tmp_path):
    world, motor, daq, state, eng, logs = make_rig()
    eng.move_to_farthest_start()
    eng.run_reverse_cycles()
    daq.tare_baseline()   # a later re-tare must not change the exported tared voltage
    paths = eng.export_data(str(tmp_path / "REV_TEST"))
    csv_path, raw_path, meta_path, full_path = paths
    rows = list(csv.reader(open(csv_path)))
    assert rows[0][:9] == ["Time_s", "Cycle", "Phase", "Position_steps", "Displacement_mm",
                           "Voltage_Raw_V", "Voltage_Tared_V", "Force_g", "Force_N"]
    tare = state.run_meta["tare_v"]
    r = rows[5]
    assert float(r[6]) == pytest.approx(float(r[5]) - tare, abs=2e-6)
    raw = open(raw_path, "rb").read().split(b"\r\n")
    assert len(raw[0].split(b"\t")) == 2
    assert "loading_stiffness_mean_g_mm" in open(meta_path).read()
    full = list(csv.reader(open(full_path)))
    assert len(full) > 10 * len(rows) / 2   # ~1 kHz vs ~20 Hz


# ------------------------------------------------------- 2x speed defaults (v3.1)
def test_default_speed_is_doubled_and_within_limits():
    stroke, far, speed = ReverseCycleEngine.derive(
        config.DEFAULT_HOME_STEPS, config.DEFAULT_STROKE_MM, config.DEFAULT_STROKE_TIME_S)
    assert speed == 3200                       # 2x the original 1600 steps/s
    assert speed <= config.MAX_SAFE_SPEED_STEPS_S
    # distance travelled between force checks stays at 0.05 mm
    assert speed * config.SAFETY_POLL_S / config.STEPS_PER_MM == pytest.approx(0.05)


def test_full_default_protocol_at_2x_speed():
    world = SimWorld(contact_steps=1600, stiffness_g_per_mm=150.0)
    motor, daq = SimMotor(world, fast=True), SimDAQ(world)
    state = ReverseSystemState()
    eng = ReverseCycleEngine(state, motor, daq, log_callback=lambda m: None)
    eng.apply_parameters(config.DEFAULT_HOME_STEPS, config.DEFAULT_STROKE_MM,
                         config.DEFAULT_STROKE_TIME_S, config.DEFAULT_DWELL_TIME_S, 1,
                         config.DEFAULT_FORCE_CUTOFF_G, True)
    eng.move_to_farthest_start()
    t0 = time.monotonic()
    m = eng.run_reverse_cycles()
    assert world.interrupted_moves == 0
    assert m["loading_stiffness_g_mm"] == pytest.approx(150.0, rel=0.08)
    # one cycle = 2 moves of (2.0 s travel + 0.35 s buffer) plus the auto-unload
    assert time.monotonic() - t0 < 2 * 2.35 + 3.5


def test_overload_overshoot_bounded_at_2x_speed():
    # stiff sample (1000 g/mm) at 2 mm/s: the stop must come within ~0.05 mm of the cutoff
    world = SimWorld(contact_steps=1600, stiffness_g_per_mm=1000.0)
    motor, daq = SimMotor(world, fast=True), SimDAQ(world)
    state = ReverseSystemState()
    eng = ReverseCycleEngine(state, motor, daq, log_callback=lambda m: None)
    eng.apply_parameters(1000, 4.0, 2.0, 2.0, 1, 500.0, True)
    stopped_at = []
    orig_halt = motor.halt

    def spy_halt():
        stopped_at.append(world.pos_at(time.monotonic()))
        return orig_halt()

    motor.halt = spy_halt
    with pytest.raises(ForceOverloadError):
        eng.move_to_farthest_start()
    force_at_stop = 1000.0 * (stopped_at[0] - 1600) / config.STEPS_PER_MM
    assert force_at_stop < 500.0 + 1000.0 * 0.08   # cutoff + <0.08 mm of travel


def test_settings_migration_applies_new_defaults(tmp_path):
    import json
    import types
    dashboard = pytest.importorskip("dashboard")
    p = tmp_path / "s.json"
    p.write_text(json.dumps({"stroke_time_s": "4.0", "dwell_time_s": "4.0",
                             "sample_name": "SAMPLE", "cycles": "7"}))
    data = dashboard.ReverseIndenterDashboard._load_settings(
        types.SimpleNamespace(settings_path=str(p)))
    assert "stroke_time_s" not in data and "dwell_time_s" not in data
    assert "sample_name" not in data and data["cycles"] == "7"
    p.write_text(json.dumps({"version": 2, "stroke_time_s": "3.0", "sample_name": "Mine"}))
    data = dashboard.ReverseIndenterDashboard._load_settings(
        types.SimpleNamespace(settings_path=str(p)))
    assert data["stroke_time_s"] == "3.0" and data["sample_name"] == "Mine"
