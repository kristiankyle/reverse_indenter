"""
sim_hardware.py
Simulated TL3T controller and NI DAQ for developing on the Mac and for the
automated tests. Run the GUI with:  python main.py --sim

The simulator reproduces the behaviours that matter for safety:
  * any serial traffic during a move interrupts it (verified TL3T behaviour),
    and the simulator counts these "interrupted moves" so tests can catch them;
  * the load cell only reports compression, through a unipolar 0-10 V output;
  * a linear-elastic sample with a little hysteresis, touching at contact_steps.
"""

import re
import threading
import time
from typing import List, Optional

import numpy as np

import config
from hardware import ForceDAQ, MotorDriver, MotorError


class SimWorld:
    """Shared physical state: stage position and the sample under the tip."""

    def __init__(self, start_steps: int = config.DEFAULT_HOME_STEPS,
                 contact_steps: int = 1800, stiffness_g_per_mm: float = 150.0,
                 hysteresis: float = 0.10, amp_zero_v: float = 0.050,
                 noise_v: float = 0.0005, seed: int = 1):
        self.lock = threading.Lock()
        self.speed = 1600.0
        self._pos0 = float(start_steps)
        self._target = float(start_steps)
        self._t0 = time.monotonic()
        self.contact_steps = contact_steps
        self.k = stiffness_g_per_mm
        self.hysteresis = hysteresis
        self.amp_zero_v = amp_zero_v       # unloaded amplifier output (0 => clamps at floor)
        self.noise_v = noise_v
        self.rng = np.random.default_rng(seed)
        self.interrupted_moves = 0
        self.commands: List[str] = []
        self.position_reads = 0

    # stage kinematics (constant speed, no ramps)
    def pos_at(self, t: float) -> float:
        d = self._target - self._pos0
        moved = min(abs(d), self.speed * max(0.0, t - self._t0))
        return self._pos0 + np.sign(d) * moved

    def moving(self, t: float) -> bool:
        return abs(self.pos_at(t) - self._target) > 0.5

    def _freeze(self, t: float) -> None:
        if self.moving(t):
            self.interrupted_moves += 1
        p = self.pos_at(t)
        self._pos0 = self._target = p
        self._t0 = t

    def serial_rx(self, cmd: str) -> None:
        with self.lock:
            t = time.monotonic()
            self.commands.append(cmd.strip())
            self._freeze(t)   # any bytes received mid-move interrupt the move
            c = cmd.strip()
            m = re.fullmatch(r"@0SI(\d+),(?:\d+,\d+)?", c)
            if m:
                self.speed = float(m.group(1))
                return
            m = re.fullmatch(r"@0U([-+]?\d+)", c)
            if m:
                self._target = self._pos0 + int(m.group(1))
                return
            m = re.fullmatch(r"@0X(\d+)", c)
            if m:
                self._target = float(m.group(1))
                return
            raise MotorError(f"Simulator: unknown command {c!r}")

    def read_pos(self) -> int:
        with self.lock:
            t = time.monotonic()
            self._freeze(t)
            self.position_reads += 1
            return int(round(self._pos0))

    def force_g_at(self, t: np.ndarray) -> np.ndarray:
        """Compression force from indentation depth; unloading slightly lower (hysteresis)."""
        p = np.array([self.pos_at(ti) for ti in np.atleast_1d(t)])
        depth_mm = np.clip((p - self.contact_steps) / config.STEPS_PER_MM, 0, None)
        f = self.k * depth_mm
        unloading = self._target < self._pos0
        if unloading:
            f = f * (1.0 - self.hysteresis)
        return f

    def volts_at(self, t: np.ndarray) -> np.ndarray:
        v = self.amp_zero_v + self.force_g_at(t) / config.GRAMS_PER_VOLT
        v = v + self.rng.normal(0.0, self.noise_v, size=v.shape)
        return np.clip(v, 0.0, 10.0)   # unipolar 0-10 V output


class SimMotor(MotorDriver):
    def __init__(self, world: SimWorld, fast: bool = False):
        super().__init__()
        self.world = world
        self.fast = fast   # shorter fixed serial delays for tests

    def check_connection(self) -> None:
        return None

    def _write_cmd(self, ascii_cmd: str, post_delay_s: float = 0.08) -> float:
        with self._port_lock:
            self.world.serial_rx(ascii_cmd)
            t_sent = time.monotonic()
            time.sleep(0.01 if self.fast else post_delay_s + 0.04)
            return t_sent

    def read_position(self) -> int:
        with self._port_lock:
            time.sleep(0.01 if self.fast else config.POS_READ_WAIT_S)
            return self.world.read_pos()


class SimDAQ(ForceDAQ):
    def __init__(self, world: SimWorld, **kw):
        super().__init__(**kw)
        self.world = world
        self.fail_after_reads: Optional[int] = None   # test hook: raise DAQError later
        self._reads = 0
        self._sim_task = False

    def read_static_voltage(self, num_samples: int = config.DAQ_STATIC_SAMPLES) -> float:
        now = time.monotonic()
        t = now - np.arange(num_samples)[::-1] / config.DAQ_SAMPLE_RATE_HZ
        v = float(np.mean(self.world.volts_at(t)))
        self._last_v = v
        return v

    def start_stream(self, capture: bool = False) -> None:
        with self._lock:
            self.stop_stream()
            self._task = object()   # marker: "streaming"
            self._begin_stream_bookkeeping(capture)

    def _read_new_samples(self) -> np.ndarray:
        from hardware import DAQError
        self._reads += 1
        if self.fail_after_reads is not None and self._reads > self.fail_after_reads:
            raise DAQError("Simulated DAQ failure")
        now = time.monotonic()
        n_total = int((now - self._stream_t0) * config.DAQ_SAMPLE_RATE_HZ)
        n_new = max(0, n_total - self._samples_read)
        if n_new == 0:
            return np.empty(0)
        idx = np.arange(self._samples_read, self._samples_read + n_new)
        t = self._stream_t0 + idx / config.DAQ_SAMPLE_RATE_HZ
        return self.world.volts_at(t)

    def stop_stream(self) -> None:
        with self._lock:
            self._task = None
