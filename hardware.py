"""
hardware.py
Clean hardware drivers for:
  - MotorDriver: TL3T stepper controller on COM4 (9600 baud, no DTR/RTS pulsing)
  - ForceDAQ: NI USB-6218 (Dev1/ai1, RSE) + UAB-3000 unipolar 0-10V amplifier
"""

import re
import time
from typing import Optional, Tuple
import numpy as np
import serial
import nidaqmx
from nidaqmx.constants import (
    AcquisitionType,
    READ_ALL_AVAILABLE,
    TerminalConfiguration,
)

import config


class MotorError(RuntimeError):
    """Raised on serial communication or travel limit failures."""
    pass


class DAQError(RuntimeError):
    """Raised on NI-DAQmx acquisition failures."""
    pass


class ForceOverloadError(RuntimeError):
    """Raised when live compression force exceeds the safety limit."""
    pass


class MotorDriver:
    """
    Isolated per-transaction serial driver for the TL3T stepper controller.
    Uses exact verified command syntax:
      - Speed:    @0SI<spd>,\r\n  &  @0SI<spd>,<spd>,<spd>\r\n
      - Absolute: @0X<steps>\r\n  (no comma)
      - Relative: @0U<±steps>\r\n (no comma)
      - Position: a\r\n -> wait 100 ms -> read 10 bytes -> parse from index 1
    """

    def __init__(self, com_port: str = config.COM_PORT, baud_rate: int = config.BAUD_RATE):
        self.com_port = com_port
        self.baud_rate = baud_rate
        self.emergency_stopped = False

    def _open_port(self) -> serial.Serial:
        ser = serial.Serial()
        ser.port = self.com_port
        ser.baudrate = self.baud_rate
        ser.bytesize = serial.EIGHTBITS
        ser.parity = serial.PARITY_NONE
        ser.stopbits = serial.STOPBITS_ONE
        ser.timeout = config.SERIAL_TIMEOUT_S
        ser.write_timeout = config.SERIAL_TIMEOUT_S
        ser.xonxoff = False
        ser.rtscts = False
        ser.dsrdtr = False
        ser.open()
        return ser

    def check_connection(self) -> None:
        try:
            ser = self._open_port()
            ser.close()
        except serial.SerialException as exc:
            raise MotorError(
                f"Cannot open {self.com_port} at {self.baud_rate} baud.\n"
                "Check cable, controller power, and make sure LabVIEW / old GUI is closed.\n"
                f"Details: {exc}"
            ) from exc

    def _write_cmd(self, ascii_cmd: str, post_delay_s: float = 0.08) -> None:
        try:
            ser = self._open_port()
            try:
                ser.write(ascii_cmd.encode("ascii"))
                ser.flush()
                time.sleep(post_delay_s)
            finally:
                ser.close()
            time.sleep(0.04)
        except serial.SerialException as exc:
            raise MotorError(f"Serial write failed ({ascii_cmd!r}): {exc}") from exc

    def set_speed(self, speed_steps_s: int) -> None:
        spd = int(speed_steps_s)
        if spd <= 0 or spd > config.MAX_SAFE_SPEED_STEPS_S:
            raise MotorError(
                f"Speed {spd} steps/s outside safe range [1, {config.MAX_SAFE_SPEED_STEPS_S}]."
            )
        self._write_cmd(f"@0SI{spd},\r\n", post_delay_s=0.06)
        self._write_cmd(f"@0SI{spd},{spd},{spd}\r\n", post_delay_s=0.06)

    def move_absolute(self, target_steps: int) -> None:
        if self.emergency_stopped:
            raise MotorError("Blocked: Emergency Stop is active.")
        target = int(target_steps)
        if target < config.MIN_SAFE_STEPS or target > config.MAX_SAFE_STEPS:
            raise MotorError(
                f"Absolute target {target} outside [{config.MIN_SAFE_STEPS}, {config.MAX_SAFE_STEPS}]."
            )
        self._write_cmd(f"@0X{target}\r\n", post_delay_s=0.08)

    def move_relative(self, delta_steps: int, allow_during_estop: bool = False) -> None:
        if self.emergency_stopped and not allow_during_estop:
            raise MotorError("Blocked: Emergency Stop is active.")
        delta = int(delta_steps)
        if abs(delta) > config.MAX_SAFE_STEPS:
            raise MotorError(
                f"Relative move {delta} exceeds max travel {config.MAX_SAFE_STEPS} steps."
            )
        self._write_cmd(f"@0U{delta}\r\n", post_delay_s=0.08)

    def read_position(self) -> int:
        last_exc = None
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

                text = raw.decode("ascii", errors="ignore").strip()
                sub = text[1:] if len(text) > 1 else text
                match = re.search(r"[-+]?\d+", sub) or re.search(r"[-+]?\d+", text)
                if not match:
                    raise MotorError(f"Invalid position reply from controller: {raw!r}")
                return int(match.group(0))
            except Exception as exc:
                last_exc = exc
                time.sleep(0.06)

        raise MotorError(f"Position readout failed on {self.com_port}: {last_exc}")

    def halt(self) -> None:
        self.emergency_stopped = True
        try:
            self._write_cmd("@0U0\r\n", post_delay_s=0.05)
        except Exception:
            pass


class ForceDAQ:
    """
    NI USB-6218 acquisition driver with block-averaged tare and continuous
    zero-lag streaming (500k buffer + READ_ALL_AVAILABLE).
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
        self._task: Optional[nidaqmx.Task] = None
        self._last_v: float = 0.0

    def read_static_voltage(self, num_samples: int = config.DAQ_STATIC_SAMPLES) -> float:
        try:
            with nidaqmx.Task() as task:
                task.ai_channels.add_ai_voltage_chan(
                    self.channel,
                    terminal_config=TerminalConfiguration.RSE,
                    min_val=config.DAQ_MIN_V,
                    max_val=config.DAQ_MAX_V,
                )
                task.timing.cfg_samp_clk_timing(
                    rate=config.DAQ_SAMPLE_RATE_HZ,
                    sample_mode=AcquisitionType.FINITE,
                    samps_per_chan=num_samples,
                )
                data = task.read(number_of_samples_per_channel=num_samples, timeout=5.0)
                v_mean = float(np.mean(data))
                self._last_v = v_mean
                return v_mean
        except nidaqmx.DaqError as exc:
            raise DAQError(f"NI-DAQmx static read failed on {self.channel}: {exc}") from exc

    def tare_baseline(self) -> float:
        """Locks the unloaded 0.0 g reference voltage (must be called while unloaded)."""
        v_zero = self.read_static_voltage()
        self.v_tare = v_zero
        self.is_tared = True
        return v_zero

    def start_stream(self) -> None:
        self.stop_stream()
        try:
            self._task = nidaqmx.Task()
            self._task.ai_channels.add_ai_voltage_chan(
                self.channel,
                terminal_config=TerminalConfiguration.RSE,
                min_val=config.DAQ_MIN_V,
                max_val=config.DAQ_MAX_V,
            )
            self._task.timing.cfg_samp_clk_timing(
                rate=config.DAQ_SAMPLE_RATE_HZ,
                sample_mode=AcquisitionType.CONTINUOUS,
                samps_per_chan=config.DAQ_CONT_BUFFER,
            )
            self._task.start()
        except nidaqmx.DaqError as exc:
            self.stop_stream()
            raise DAQError(f"Failed to start DAQ stream on {self.channel}: {exc}") from exc

    def read_live(self, check_safety: bool = True) -> Tuple[float, float]:
        if self._task is None:
            v_now = self.read_static_voltage(num_samples=100)
        else:
            try:
                samples = self._task.read(
                    number_of_samples_per_channel=READ_ALL_AVAILABLE,
                    timeout=2.0,
                )
                if samples and len(samples) > 0:
                    v_now = float(np.mean(samples))
                    self._last_v = v_now
                else:
                    v_now = self._last_v
            except nidaqmx.DaqError as exc:
                raise DAQError(f"DAQ stream read error on {self.channel}: {exc}") from exc

        force_g = (v_now - self.v_tare) * self.grams_per_volt

        if check_safety:
            if force_g >= config.ABSOLUTE_MAX_FORCE_G:
                raise ForceOverloadError(
                    f"CRITICAL OVERLOAD: {force_g:.1f} g >= {config.ABSOLUTE_MAX_FORCE_G:.1f} g!"
                )
            if force_g >= self.force_cutoff_g:
                raise ForceOverloadError(
                    f"Force safety cutoff reached: {force_g:.1f} g >= {self.force_cutoff_g:.1f} g."
                )

        return v_now, force_g

    def stop_stream(self) -> None:
        if self._task is not None:
            try:
                self._task.stop()
            except Exception:
                pass
            try:
                self._task.close()
            except Exception:
                pass
            finally:
                self._task = None