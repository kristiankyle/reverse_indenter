"""
Exercises the real MotorDriver / ForceDAQ code paths with pyserial and
nidaqmx replaced by fakes, to check the exact bytes and DAQ calls are unchanged.
"""

import os
import sys
import types

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import config  # noqa: E402
import hardware  # noqa: E402


class FakeSerial:
    log = []
    reply = b"0 7400\r\n"

    def __init__(self):
        self.is_open = False

    def open(self):
        FakeSerial.log.append(("open", self.port, self.baudrate, self.dsrdtr, self.rtscts))

    def close(self):
        pass

    def write(self, b):
        FakeSerial.log.append(("write", b))

    def flush(self):
        pass

    def reset_input_buffer(self):
        pass

    def read(self, n):
        FakeSerial.log.append(("read", n))
        return FakeSerial.reply


@pytest.fixture
def fake_serial(monkeypatch):
    mod = types.SimpleNamespace(Serial=FakeSerial, EIGHTBITS=8, PARITY_NONE="N",
                                STOPBITS_ONE=1, SerialException=IOError)
    monkeypatch.setattr(hardware, "serial", mod)
    FakeSerial.log = []
    return FakeSerial


def writes(log):
    return [e[1] for e in log if e[0] == "write"]


def test_verified_command_bytes(fake_serial):
    m = hardware.MotorDriver()
    m.set_speed(1600)
    m.move_absolute(1000)
    m.move_relative(-6400, from_steps=7400)
    assert m.read_position() == 7400
    m.halt()
    assert writes(fake_serial.log) == [
        b"@0SI1600,\r\n", b"@0SI1600,1600,1600\r\n", b"@0X1000\r\n",
        b"@0U-6400\r\n", b"a\r\n", b"@0U0\r\n",
    ]
    opens = [e for e in fake_serial.log if e[0] == "open"]
    assert all(o[1:] == ("COM4", 9600, False, False) for o in opens)
    assert ("read", config.POS_READ_BYTES) in fake_serial.log


class FakeTask:
    instances = []

    def __init__(self):
        self.ai_channels = types.SimpleNamespace(add_ai_voltage_chan=self._add)
        self.timing = types.SimpleNamespace(cfg_samp_clk_timing=self._timing)
        self.calls = []
        self.blocks = [[0.10] * 50, [0.10] * 49 + [8.0], [0.10] * 47 + [3.5] * 3,
                       [3.5] * 2 + [0.10] * 48, []]
        FakeTask.instances.append(self)

    def _add(self, ch, **kw):
        self.calls.append(("chan", ch, kw))

    def _timing(self, **kw):
        self.calls.append(("timing", kw))

    def start(self):
        pass

    def stop(self):
        pass

    def close(self):
        pass

    def read(self, number_of_samples_per_channel, timeout):
        if number_of_samples_per_channel == "ALL":
            return self.blocks.pop(0) if self.blocks else []
        return [0.10] * number_of_samples_per_channel

    def __enter__(self):
        return self

    def __exit__(self, *a):
        return False


def test_daq_stream_and_peak_safety(monkeypatch):
    fake_ni = types.SimpleNamespace(Task=FakeTask, DaqError=RuntimeError)
    monkeypatch.setattr(hardware, "nidaqmx", fake_ni)
    monkeypatch.setattr(hardware, "READ_ALL_AVAILABLE", "ALL", raising=False)
    monkeypatch.setattr(hardware, "AcquisitionType",
                        types.SimpleNamespace(FINITE="F", CONTINUOUS="C"), raising=False)
    monkeypatch.setattr(hardware, "TerminalConfiguration",
                        types.SimpleNamespace(RSE="RSE"), raising=False)

    daq = hardware.ForceDAQ(force_cutoff_g=1000.0)
    assert daq.tare_baseline() == pytest.approx(0.10)
    daq.start_stream(capture=True)
    task = FakeTask.instances[-1]
    assert ("chan", "Dev1/ai1", {"terminal_config": "RSE", "min_val": -10.0,
                                 "max_val": 10.0}) in task.calls
    assert ("timing", {"rate": 1000.0, "sample_mode": "C",
                       "samps_per_chan": 500000}) in task.calls
    v, f = daq.read_live()
    assert f == pytest.approx(0.0, abs=1e-9)
    # one 8 V sample (~4000 g) is noise, not force: must NOT trip
    daq.read_live()
    # 3.5 V (~1720 g) held for 3 + 2 = 5 samples across a block boundary: must trip
    daq.read_live()
    with pytest.raises(hardware.ForceOverloadError) as exc:
        daq.read_live()
    assert "single-sample max" in str(exc.value)
    v, f = daq.read_live()   # empty block -> last value
    t, vv = daq.take_capture()
    assert t.size == 200 and np.all(np.diff(t) > 0)
    daq.stop_stream()
    assert not daq.streaming


class NegTask(FakeTask):
    def read(self, number_of_samples_per_channel, timeout):
        return [-1.9994] * number_of_samples_per_channel


def test_tare_refuses_negative_voltage(monkeypatch):
    fake_ni = types.SimpleNamespace(Task=NegTask, DaqError=RuntimeError)
    monkeypatch.setattr(hardware, "nidaqmx", fake_ni)
    monkeypatch.setattr(hardware, "AcquisitionType",
                        types.SimpleNamespace(FINITE="F", CONTINUOUS="C"), raising=False)
    monkeypatch.setattr(hardware, "TerminalConfiguration",
                        types.SimpleNamespace(RSE="RSE"), raising=False)
    daq = hardware.ForceDAQ()
    with pytest.raises(hardware.DAQError, match="Zero refused"):
        daq.tare_baseline()
    assert not daq.is_tared


def test_sustained_peak_ignores_lone_spikes():
    daq = hardware.ForceDAQ()
    k = config.SAFETY_MIN_SAMPLES
    assert daq._sustained_peak_v(np.array([0.0, 9.0, 0.0, 9.0, 0.0])) == 0.0
    daq._safety_tail = np.empty(0)
    assert daq._sustained_peak_v(np.array([0.0] + [5.0] * k + [0.0])) == 5.0


def test_floating_input_stops_monitored_reads():
    daq = hardware.ForceDAQ()
    daq._task = object()          # pretend a stream is running
    daq.v_tare = 0.1687
    blocks = [np.full(50, 0.17), np.r_[np.full(48, 0.17), [-3.0] * 2], np.full(50, -2.3)]
    daq._read_new_samples = lambda: blocks.pop(0)
    daq.read_live()               # normal
    daq.read_live()               # 2-sample dip: noise, ignored
    with pytest.raises(hardware.SensorSignalError, match="signal lost"):
        daq.read_live()
    daq._task = None
