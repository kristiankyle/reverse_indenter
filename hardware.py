"""
hardware.py
Hardware drivers for:
  - MotorDriver: TL3T stepper controller on COM4 (9600 baud, no DTR/RTS pulsing)
  - ForceDAQ: NI USB-6218 (Dev1/ai1, RSE) + UAB-3000 unipolar 0-10V amplifier

The serial command syntax, timings and DAQ settings are unchanged from the
version verified on the bench. What changed:
  * One lock serializes every COM4 transaction, so an E-stop from the GUI thread
    can no longer collide with a position read in the worker thread (on Windows
    the second open of COM4 fails, and the old halt() swallowed that error).
  * halt() retries and reports whether the stop command actually went out.
  * Moves return the time the command left the PC, so position estimates during
    a move are measured from the real start instead of ~120 ms late.
  * Relative moves can be bounds-checked against the absolute travel limits.
  * The DAQ safety check uses the highest force in each block, not the mean,
    so short spikes between polls are not averaged away.
  * The DAQ keeps per-sample timestamps for an optional full-rate (1 kHz) log.
  * pyserial / nidaqmx are imported lazily so the engine, tests and simulator
    run on a Mac without NI drivers installed.
"""

import re
import threading
import time
from typing import List, Optional, Tuple

import numpy as np

import config

try:  # pyserial
    import serial  # type: ignore
except ImportError:  # pragma: no cover - only on machines without pyserial
    serial = None  # type: ignore

try:  # NI-DAQmx (Windows lab PC only)
    import nidaqmx  # type: ignore
    from nidaqmx.constants import (  # type: ignore
        AcquisitionType,
        READ_ALL_AVAILABLE,
        TerminalConfiguration,
    )
except Exception:  # pragma: no cover - ImportError or missing NI runtime
    nidaqmx = None  # type: ignore


class MotorError(RuntimeError):
    """Raised on serial communication or travel limit failures."""


class DAQError(RuntimeError):
    """Raised on NI-DAQmx acquisition failures."""


class SensorSignalError(RuntimeError):
    """The force input reads a voltage the amplifier cannot produce."""


class ForceOverloadError(RuntimeError):
    """Raised when live compression force exceeds the safety limit."""


def _require(module, name: str):
    if module is None:
        raise RuntimeError(
            f"{name} is not installed on this computer. Use 'python main.py --sim' "
            "to run with simulated hardware."
        )
    return module


class MotorDriver:
    """
    Isolated per-transaction serial driver for the TL3T stepper controller.
    Uses exact verified command syntax:
      - Speed:    @0SI<spd>,\\r\\n  &  @0SI<spd>,<spd>,<spd>\\r\\n
      - Absolute: @0X<steps>\\r\\n  (no comma)
      - Relative: @0U<+-steps>\\r\\n (no comma)
      - Position: a\\r\\n -> wait 100 ms -> read 10 bytes -> parse from index 1
      - Halt:     @0U0\\r\\n (any bytes received mid-move interrupt the move;
                  confirm on the bench that this reliably stops motion)

    IMPORTANT: never send anything on COM4 while a move is in progress unless
    you intend to interrupt it (verified behaviour of the TL3T).
    """

    def __init__(self, com_port: str = config.COM_PORT, baud_rate: int = config.BAUD_RATE):
        self.com_port = com_port
        self.baud_rate = baud_rate
        self.emergency_stopped = False
        # RLock so a holder can call another locked method; serializes COM4.
        self._port_lock = threading.RLock()

    # ------------------------------------------------------------------ port
    def _open_port(self):
        ser_mod = _require(serial, "pyserial")
        ser = ser_mod.Serial()
        ser.port = self.com_port
        ser.baudrate = self.baud_rate
        ser.bytesize = ser_mod.EIGHTBITS
        ser.parity = ser_mod.PARITY_NONE
        ser.stopbits = ser_mod.STOPBITS_ONE
        ser.timeout = config.SERIAL_TIMEOUT_S
        ser.write_timeout = config.SERIAL_TIMEOUT_S
        ser.xonxoff = False
        ser.rtscts = False
        ser.dsrdtr = False
        ser.open()
        return ser

    def _serial_exc(self):
        return serial.SerialException if serial is not None else OSError

    def check_connection(self) -> None:
        with self._port_lock:
            try:
                ser = self._open_port()
                ser.close()
            except (self._serial_exc(), OSError) as exc:
                raise MotorError(
                    f"Cannot open {self.com_port} at {self.baud_rate} baud.\n"
                    "Check cable, controller power, and make sure LabVIEW / old GUI is closed.\n"
                    f"Details: {exc}"
                ) from exc

    def _write_cmd(self, ascii_cmd: str, post_delay_s: float = 0.08) -> float:
        """Sends one command. Returns time.monotonic() right after the bytes were flushed."""
        with self._port_lock:
            try:
                ser = self._open_port()
                try:
                    ser.write(ascii_cmd.encode("ascii"))
                    ser.flush()
                    t_sent = time.monotonic()
                    time.sleep(post_delay_s)
                finally:
                    ser.close()
                time.sleep(0.04)
                return t_sent
            except (self._serial_exc(), OSError) as exc:
                raise MotorError(f"Serial write failed ({ascii_cmd!r}): {exc}") from exc

    # -------------------------------------------------------------- commands
    def set_speed(self, speed_steps_s: int) -> None:
        spd = int(speed_steps_s)
        if spd <= 0 or spd > config.MAX_SAFE_SPEED_STEPS_S:
            raise MotorError(
                f"Speed {spd} steps/s outside safe range [1, {config.MAX_SAFE_SPEED_STEPS_S}]."
            )
        self._write_cmd(f"@0SI{spd},\r\n", post_delay_s=0.06)
        self._write_cmd(f"@0SI{spd},{spd},{spd}\r\n", post_delay_s=0.06)

    @staticmethod
    def _check_absolute(target: int, what: str) -> None:
        if target < config.MIN_SAFE_STEPS or target > config.MAX_SAFE_STEPS:
            raise MotorError(
                f"{what} {target} steps outside [{config.MIN_SAFE_STEPS}, {config.MAX_SAFE_STEPS}]."
            )

    def move_absolute(self, target_steps: int) -> float:
        if self.emergency_stopped:
            raise MotorError("Blocked: Emergency Stop is active. Reset it first.")
        target = int(target_steps)
        self._check_absolute(target, "Absolute target")
        return self._write_cmd(f"@0X{target}\r\n", post_delay_s=0.08)

    def move_relative(
        self,
        delta_steps: int,
        from_steps: Optional[int] = None,
        allow_during_estop: bool = False,
    ) -> float:
        """
        Relative move. Pass from_steps (the measured current position) to also
        check that the end point stays inside the absolute travel limits; the
        old version only limited the size of the move, so jogs could leave the
        safe range. Returns the time the command left the PC.
        """
        if self.emergency_stopped and not allow_during_estop:
            raise MotorError("Blocked: Emergency Stop is active. Reset it first.")
        delta = int(delta_steps)
        if abs(delta) > config.MAX_SAFE_STEPS:
            raise MotorError(
                f"Relative move {delta} exceeds max travel {config.MAX_SAFE_STEPS} steps."
            )
        if from_steps is not None:
            self._check_absolute(int(from_steps) + delta, "Move end point")
        return self._write_cmd(f"@0U{delta}\r\n", post_delay_s=0.08)

    def read_position(self) -> int:
        last_exc: Optional[Exception] = None
        with self._port_lock:
            for _ in range(3):
                try:
                    ser = self._open_port()
                    try:
                        ser.reset_input_buffer()
                        ser.write(b"a\r\n")
                        ser.flush()
                        time.sleep(config.POS_READ_WAIT_S)
                        raw = ser.read(config.POS_READ_BYTES)
                    finally:
                        ser.close()
                    return self.parse_position_reply(raw)
                except Exception as exc:  # noqa: BLE001 - retried, then reported
                    last_exc = exc
                    time.sleep(0.06)
        raise MotorError(f"Position readout failed on {self.com_port}: {last_exc}")

    @staticmethod
    def parse_position_reply(raw: bytes) -> int:
        """Verified parse: strip, skip the first (status) character, take the first integer."""
        text = raw.decode("ascii", errors="ignore").strip()
        sub = text[1:] if len(text) > 1 else text
        match = re.search(r"[-+]?\d+", sub) or re.search(r"[-+]?\d+", text)
        if not match:
            raise MotorError(f"Invalid position reply from controller: {raw!r}")
        return int(match.group(0))

    def halt(self) -> bool:
        """
        Latches the E-stop and sends the stop command. Waits up to
        HALT_PORT_WAIT_S for another thread to release COM4, then retries.
        Returns True only if the command was written.
        """
        self.emergency_stopped = True
        deadline = time.monotonic() + config.HALT_PORT_WAIT_S
        got_lock = self._port_lock.acquire(timeout=config.HALT_PORT_WAIT_S)
        try:
            while True:
                try:
                    self._write_cmd("@0U0\r\n", post_delay_s=0.05)
                    return True
                except MotorError:
                    if time.monotonic() >= deadline:
                        return False
                    time.sleep(0.05)
        finally:
            if got_lock:
                self._port_lock.release()

    def reset_estop(self) -> None:
        self.emergency_stopped = False


class ForceDAQ:
    """
    NI USB-6218 acquisition driver with block-averaged tare and continuous
    zero-lag streaming (500k buffer + READ_ALL_AVAILABLE).

    The UAB-3000 output is unipolar (0-10 V): any force below the amplifier's
    zero (tension, adhesion, drift below tare) reads as 0 V. `last_clamped`
    tells you when the latest block touched that floor.
    """

    def __init__(
        self,
        channel: str = config.DAQ_CHANNEL,
        grams_per_volt: float = config.GRAMS_PER_VOLT,
        force_cutoff_g: float = config.DEFAULT_FORCE_CUTOFF_G,
    ):
        self.channel = channel
        self.grams_per_volt = grams_per_volt
        self.force_cutoff_g = force_cutoff_g
        self.v_tare: float = 0.0
        self.is_tared: bool = False
        self.last_clamped: bool = False
        self.last_block_t_mid: Optional[float] = None   # monotonic time of last block's centre
        self._task = None
        self._last_v: float = 0.0
        self.last_static_std: Optional[float] = None    # noise of the last static read (V)
        self._safety_tail: np.ndarray = np.empty(0)      # last raw samples, for the sustained check
        self._lock = threading.RLock()
        # Full-rate capture (optional): absolute sample timestamps (monotonic) + volts.
        self._stream_t0: float = 0.0
        self._samples_read: int = 0
        self.capture_enabled: bool = False
        self._cap_t: List[np.ndarray] = []
        self._cap_v: List[np.ndarray] = []

    # ----------------------------------------------------------- task helpers
    def _add_channel(self, task) -> None:
        task.ai_channels.add_ai_voltage_chan(
            self.channel,
            terminal_config=TerminalConfiguration.RSE,
            min_val=config.DAQ_MIN_V,
            max_val=config.DAQ_MAX_V,
        )

    def _daq_exc(self):
        return nidaqmx.DaqError if nidaqmx is not None else RuntimeError

    def read_static_voltage(self, num_samples: int = config.DAQ_STATIC_SAMPLES) -> float:
        ni = _require(nidaqmx, "nidaqmx (NI-DAQmx)")
        with self._lock:
            try:
                with ni.Task() as task:
                    self._add_channel(task)
                    task.timing.cfg_samp_clk_timing(
                        rate=config.DAQ_SAMPLE_RATE_HZ,
                        sample_mode=AcquisitionType.FINITE,
                        samps_per_chan=num_samples,
                    )
                    data = task.read(number_of_samples_per_channel=num_samples, timeout=5.0)
                    v_mean = float(np.mean(data))
                    self.last_static_std = float(np.std(data))
                    self._last_v = v_mean
                    return v_mean
            except self._daq_exc() as exc:
                raise DAQError(f"NI-DAQmx static read failed on {self.channel}: {exc}") from exc

    def tare_baseline(self) -> float:
        """Locks the unloaded 0.0 g reference voltage (must be called while unloaded)."""
        v_zero = self.read_static_voltage()
        if v_zero < config.TARE_MIN_PLAUSIBLE_V:
            raise DAQError(
                f"Zero refused: the sensor reads {v_zero:.4f} V on {self.channel}. The UAB-3000 "
                "output is 0-10 V, so a negative reading means the amplifier is off, unplugged, "
                "or wired to the wrong DAQ input/ground. Fix the wiring, then zero again.")
        self.v_tare = v_zero
        self.is_tared = True
        return v_zero

    def tare_near_floor(self) -> bool:
        """True if the tare voltage is so close to 0 V that small forces may be clamped."""
        return self.is_tared and self.v_tare < config.TARE_FLOOR_WARN_V

    def start_stream(self, capture: bool = False) -> None:
        ni = _require(nidaqmx, "nidaqmx (NI-DAQmx)")
        with self._lock:
            self.stop_stream()
            try:
                self._task = ni.Task()
                self._add_channel(self._task)
                self._task.timing.cfg_samp_clk_timing(
                    rate=config.DAQ_SAMPLE_RATE_HZ,
                    sample_mode=AcquisitionType.CONTINUOUS,
                    samps_per_chan=config.DAQ_CONT_BUFFER,
                )
                self._task.start()
                self._begin_stream_bookkeeping(capture)
            except self._daq_exc() as exc:
                self.stop_stream()
                raise DAQError(f"Failed to start DAQ stream on {self.channel}: {exc}") from exc

    def _begin_stream_bookkeeping(self, capture: bool) -> None:
        self._stream_t0 = time.monotonic()
        self._samples_read = 0
        self.capture_enabled = capture
        self._cap_t = []
        self._cap_v = []
        self._safety_tail = np.empty(0)

    def _read_new_samples(self) -> np.ndarray:
        """All samples acquired since the last call (may be empty)."""
        try:
            data = self._task.read(
                number_of_samples_per_channel=READ_ALL_AVAILABLE,
                timeout=2.0,
            )
        except self._daq_exc() as exc:
            raise DAQError(f"DAQ stream read error on {self.channel}: {exc}") from exc
        return np.asarray(data, dtype=float).ravel()

    @property
    def streaming(self) -> bool:
        return self._task is not None

    def read_live(self, check_safety: bool = True) -> Tuple[float, float]:
        """
        Returns (mean volts, mean force g) of the samples since the last call.
        The safety check uses the highest force held for SAFETY_MIN_SAMPLES
        consecutive samples, so a real rise between polls still trips the cutoff
        but a single noisy sample does not. last_block_t_mid gives the block's centre time,
        so the engine can pair the mean force with the position at that moment
        (the old code paired it with the position at the end of the block).
        """
        with self._lock:
            self.last_block_t_mid = None
            if self._task is None:
                block = np.asarray([self.read_static_voltage(num_samples=100)])
            else:
                block = self._read_new_samples()
                if block.size:
                    n0 = self._samples_read
                    self._samples_read += block.size
                    # timestamp of the block's middle sample, for pairing with position
                    self.last_block_t_mid = self._stream_t0 + (
                        n0 + (block.size - 1) / 2.0) / config.DAQ_SAMPLE_RATE_HZ
                    if self.capture_enabled:
                        idx = np.arange(n0, n0 + block.size, dtype=float)
                        self._cap_t.append(self._stream_t0 + idx / config.DAQ_SAMPLE_RATE_HZ)
                        self._cap_v.append(block.copy())

            if block.size:
                v_now = float(np.mean(block))
                v_spike = float(np.max(block))
                self.last_clamped = bool(np.min(block) <= config.UNIPOLAR_FLOOR_V)
                self._last_v = v_now
                if self._task is None:
                    v_held = v_low = v_now  # static read is already a 100-sample mean
                else:
                    v_held, v_low = self._sustained_extremes_v(block)
            else:
                v_now = v_spike = v_held = v_low = self._last_v

        force_g = (v_now - self.v_tare) * self.grams_per_volt
        held_g = (v_held - self.v_tare) * self.grams_per_volt
        spike_g = (v_spike - self.v_tare) * self.grams_per_volt

        if check_safety:
            detail = (f"held for {config.SAFETY_MIN_SAMPLES} ms; block mean {force_g:.1f} g, "
                      f"single-sample max {spike_g:.1f} g, raw {v_spike:.4f} V, "
                      f"zero {self.v_tare:.4f} V")
            if v_low < config.SIGNAL_LOST_BELOW_V:
                raise SensorSignalError(
                    f"Force sensor signal lost: raw input held at {v_low:.4f} V on "
                    f"{self.channel}. The UAB-3000 output is 0-10 V, so the input is "
                    "floating (loose wire, amplifier off or wrong terminal). The force "
                    "cutoff cannot protect the sample like this, so the move was stopped."
                )
            if held_g >= config.ABSOLUTE_MAX_FORCE_G:
                raise ForceOverloadError(
                    f"CRITICAL OVERLOAD: {held_g:.1f} g >= {config.ABSOLUTE_MAX_FORCE_G:.1f} g! "
                    f"({detail})"
                )
            if held_g >= self.force_cutoff_g:
                raise ForceOverloadError(
                    f"Force safety cutoff reached: {held_g:.1f} g >= {self.force_cutoff_g:.1f} g "
                    f"({detail})."
                )

        return v_now, force_g

    def _sustained_extremes_v(self, block: np.ndarray) -> Tuple[float, float]:
        """
        (highest, lowest) voltage held for SAFETY_MIN_SAMPLES consecutive samples,
        carried across block boundaries. A lone spike is ignored; a real change is
        caught at most SAFETY_MIN_SAMPLES ms late.
        """
        k = max(1, int(config.SAFETY_MIN_SAMPLES))
        seq = np.concatenate([self._safety_tail, block]) if self._safety_tail.size else block
        self._safety_tail = seq[-(k - 1):].copy() if k > 1 else np.empty(0)
        if seq.size < k:
            mid = float(np.median(seq))
            return mid, mid
        n = seq.size - k + 1
        lo = seq[:n].copy()    # rolling minimum
        hi = seq[:n].copy()    # rolling maximum
        for j in range(1, k):  # works on any numpy version
            np.minimum(lo, seq[j:j + n], out=lo)
            np.maximum(hi, seq[j:j + n], out=hi)
        return float(np.max(lo)), float(np.min(hi))

    def _sustained_peak_v(self, block: np.ndarray) -> float:
        return self._sustained_extremes_v(block)[0]

    def take_capture(self) -> Tuple[np.ndarray, np.ndarray]:
        """Returns and clears the full-rate capture: (monotonic times, volts)."""
        with self._lock:
            if not self._cap_t:
                return np.empty(0), np.empty(0)
            t = np.concatenate(self._cap_t)
            v = np.concatenate(self._cap_v)
            self._cap_t, self._cap_v = [], []
            return t, v

    def stop_stream(self) -> None:
        with self._lock:
            task, self._task = self._task, None
            if task is not None:
                try:
                    task.stop()
                except Exception:
                    pass
                try:
                    task.close()
                except Exception:
                    pass
