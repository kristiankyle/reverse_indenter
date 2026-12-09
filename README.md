# Reverse Indenter

Control and acquisition software for a reverse indenter. The cycle runs
Farthest → Home → Farthest, with a TL3T stepper controller (COM4), an NI USB-6218
DAQ, and a UAB-3000 load cell amplifier (0–10 V, 505.97 g/V).

![Guided dashboard](docs/screenshots/light_done.png)

## Run

```bash
python main.py                # real hardware (Windows lab PC)
python main.py --sim          # simulated stage, sample and DAQ (works on a Mac)
python main.py --theme dark   # dark color scheme
```

Default speed: 4 mm stroke in 2 s (3200 steps/s, 2 mm/s). See ANALYSIS.md before relying on it.

Requires Python 3.8+, numpy, matplotlib, pyserial, and nidaqmx (lab PC only).

## Using it

1. **Zero sensor:** with the tip at home and not touching the sample.
2. **Move to start point:** home + indent depth, with force monitored on the way.
3. **Start test:** runs the cycles, then shows peak force and loading and
   unloading stiffness. **Save results** writes the CSV, the MATLAB raw file,
   a metadata file and a 1 kHz file.

E-STOP is always visible, and the **Esc** key triggers it too. Jog, home
position, read position and live force are under **Advanced**.

## Files

| File | Purpose |
|---|---|
| `config.py` | Bench-verified hardware constants (do not change), plus software tuning |
| `hardware.py` | TL3T serial driver and NI-DAQmx force acquisition |
| `cycle_engine.py` | Monitored moves, reverse cycles, stiffness metrics, export |
| `dashboard.py`, `theme.py` | Guided tkinter GUI and color palettes |
| `sim_hardware.py` | Simulated hardware for development and tests |
| `tests/` | pytest suite (`python -m pytest -q tests`) and a GUI smoke test |
| `ANALYSIS.md` | Code review: findings, fixes, and the bench checks still to do |

**Important:** nothing may be sent on COM4 while the motor is moving, because the
TL3T interrupts the move. Position during a move is estimated, and endpoints are
measured.
