# Reverse indenter code: analysis and changes

Reviewed 2026-12-08. The original five files are kept in the project files folder (`originals/`), not in this repo.
I kept the serial command syntax, timings, COM settings, DAQ settings and every
constant in `config.py` exactly as they were verified on the bench. New
software-only settings are in a separate section at the bottom of `config.py`.

## Most important findings

### Safety

1. **E-STOP could fail silently.** `halt()` opens COM4 for each command. If the
   worker thread had COM4 open at that moment (for example, reading position),
   Windows refuses the second open, and `halt()` swallowed the error. The
   operator saw "Motor halted immediately!" while nothing was sent.
   *Fix:* one lock serializes all COM4 traffic. `halt()` waits up to 1.5 s for
   the port, retries, and returns whether it really sent the command. The GUI
   shows an error if it didn't.
2. **Stop turned force monitoring off while the motor kept moving.** Pressing
   Stop broke out of the wait loop at once, and then the DAQ stream was closed.
   But the TL3T keeps going to its target, which could be 4 mm into the sample,
   with no overload check.
   *Fix:* Stop now lets the current move finish, with monitoring still on, then
   stops and auto-unloads if that box is ticked. E-STOP still halts at once.
3. **Jogs had no force check and no travel limit.** A jog only checked that the
   move was at most 16000 steps, not that the end point stayed in 0..16000. So
   repeated jogs could leave the safe range, and a jog into the sample was not
   force-monitored.
   *Fix:* jogs and Return Home use the same monitored move as the cycle and are
   checked against the absolute limits. A push is refused if the DAQ can't start.
   A retract is still allowed without the DAQ.
4. **Long jogs read the position in the middle of the move.** The jog wait was
   capped at 2 s. A 4000-step jog at 1600 steps/s takes 2.5 s, so the `a` query
   arrived mid-move. That is exactly the traffic that interrupts the TL3T. The
   jog also assumed a speed that might never have been sent to the controller.
   *Fix:* no cap, and the speed is sent before the first manual move.
5. **The E-stop wasn't latched.** Any later click (Jog, Return Home, Move to
   Farthest, Start) cleared it silently. *Fix:* it stays latched until the new
   **Reset E-Stop** button is pressed. Overloads latch it too.
6. **Only an overload triggered the safety retract.** A DAQ error in the middle
   of a push left the motor finishing the push unmonitored. An overload on the
   very first reading at Farthest happened outside the `try`, so it skipped the
   retract. *Fix:* any error during motion now halts and retracts toward Home.
   The retract only ever moves away from the sample.
7. **Spikes could slip past the cutoff.** The cutoff compared the *mean* of
   each ~100 ms block. *Fix:* it now uses the block's highest force, and the
   poll interval is 50 ms (`SAFETY_POLL_S`).
8. **The GUI froze during Jog, Read Pos and Tare.** They ran on the Tk thread,
   with sleeps of up to 2 s, and E-STOP couldn't be clicked during that time.
   *Fix:* all hardware actions run in worker threads.
9. **Closing the window during a run** killed the worker threads, but the
   motor finished its last command with nothing watching the force. *Fix:*
   closing now asks first and sends the halt.

### Timing and accuracy

10. **Position during moves is estimated, not measured.** That can't change,
    because any byte on COM4 mid-move interrupts the TL3T (found in the Gemini
    chat, turn 342). But the estimate had two avoidable errors:
    * It started counting *after* `_write_cmd` returned. That is about 120 ms
      after the motor started (the 80 ms post-delay plus 40 ms), roughly
      **190 steps (0.12 mm) behind** at 1600 steps/s. Now `move_relative()`
      returns the moment the bytes were flushed, and the estimate starts there.
    * Each mean force over a block was paired with the position at the *end*
      of the block, about half a block late. Now it is paired with the position
      at the block's middle sample time.

    In the simulator, the estimate now stays within 40 steps of the true
    position (test `test_estimated_position_tracks_true_position`). It still
    assumes constant speed with no acceleration ramp. If the TL3T ramps, the
    estimate is off at the start and end of each stroke. The export now marks
    every row `est` or `meas`, so analysis can tell them apart.
11. **"Dwell" is not a hold.** As in the LabVIEW VI, each half-cycle waits
    `max(dwell, travel)`. With the defaults (4 s stroke, 4 s dwell), travel is
    4.35 s, so there is **no hold at all** at the end points. I kept that
    behaviour, because it matches the LabVIEW data (about 43 rows per stroke).
    But the field is now labelled "Period/Dwell", the GUI shows the travel and
    hold split, and hold samples are tagged `Segment=hold`. If you actually want
    a hold *after* arrival, that is a one-line change in `command_period_s()`.
12. **Timestamps used `time.time()`**, which jumps when Windows syncs its clock.
    They now use `time.monotonic()`.
13. **Only about 10 samples per second were kept** of the 1 kHz stream. The
    10 Hz (now 20 Hz) block-averaged record and the MATLAB file are kept as
    before. An extra `<name>_1kHz.csv` has every DAQ sample, with position
    interpolated from the record.

### Load cell: tare and the unipolar output

14. The UAB-3000 output is 0-10 V only, so anything below the amplifier's zero
    reads as 0 V. That includes adhesion or pull-off tension in the Pull phase,
    and drift below the tare. If the unloaded output is about 0 V, small forces
    near contact are also lost in a dead band. The old code had no way to know
    this was happening.
    *Now:* every sample has a `Clamped_0V` flag. The summary reports the
    fraction of clamped samples. Taring warns if the unloaded voltage is below
    10 mV, and clamped samples are left out of the stiffness fits.
    *Recommended on the bench:* offset the amplifier zero so the unloaded output
    sits slightly positive, for example 50-100 mV, then tare in software. That
    keeps the full 505.97 g/V scale and gives you headroom below zero. (The same
    zero-button idea as the reverse-tare calibration.)
15. Auto-tare happens at Home and assumes the tip isn't touching. That's fine if
    Home really is clear of the sample. Taring away from Home now asks for
    confirmation. The tare used for a run is frozen in the run metadata, so a
    re-tare after the run no longer changes the exported `Voltage_Tared_V`.

### Stiffness

16. **The old "Stiffness" was one straight line through every sample.** That
    mixed load and unload, the hysteresis loop, the zero-force part of the stroke
    before contact, and all cycles together. It isn't a stiffness. With the
    contact point halfway through the stroke, it read under 110 g/mm for a
    150 g/mm sample (test `test_legacy_fit_is_biased_by_non_contact_region`).
    *Now, for each cycle:*
    * **Loading stiffness:** fitted on Push_To_Farthest samples while moving,
      above 10 % of that cycle's peak force.
    * **Unloading stiffness:** fitted on the top 50 % of the Pull_To_Home curve
      (Oliver-Pharr style).

    The means are shown in the GUI. The per-cycle values and the old number
    (labelled legacy) are in `<name>_meta.txt`. Both thresholds are in
    `config.py`.

### Smaller fixes

* The START position tolerance was a hard-coded 40 steps. It's now
  `START_POSITION_TOLERANCE_STEPS`.
* Auto-correct accepted overshoot past the target. It now checks
  `|error| <= tolerance` in both directions.
* The safety retract waited at most 8 s, so a long retract would be cut short by
  the position read. The cap is gone.
* The DAQ stream is protected by a lock, so the live monitor and an action
  can't close the task at the same time.
* The UI tick can't stop forever on an exception, and plots only redraw when new
  data arrives.
* Parameters can't be changed while busy, and NaN inputs are rejected.

## Files

| File | What it is |
|---|---|
| `config.py` | Same verified constants, plus a new software-only tuning section |
| `hardware.py` | Same commands and DAQ setup, plus port lock, reliable halt, send timestamps, peak safety, full-rate capture, lazy imports |
| `cycle_engine.py` | One monitored-move routine for all motion, latched E-stop, per-phase stiffness, extra export columns and files |
| `dashboard.py` | Same layout. Workers for all I/O, Reset E-Stop, clearer status, tare checks |
| `main.py` | `python main.py` for real hardware, `python main.py --sim` for simulated hardware (runs on the Mac) |
| `sim_hardware.py` | Simulated TL3T (including "serial traffic interrupts a move"), sample, and unipolar DAQ |
| `tests/` | 22 pytest tests plus a GUI smoke test |

### Export format

`<name>.csv` keeps the original 9 columns in the same order. `Position_Source`,
`Segment` and `Clamped_0V` are added at the end, so scripts that read columns by
position still work. The extensionless MATLAB `File` (Steps TAB Voltage, CRLF)
is unchanged. New: `<name>_meta.txt` and `<name>_1kHz.csv`.

## What was tested, and what wasn't

Tested here, with no hardware:
* Every file compiles.
* 22 pytest tests pass (`python -m pytest -q tests`). They use the simulator for
  full runs, overloads, operator E-stop mid-move, Stop, DAQ failure mid-run, jog
  limits, the unipolar floor, hold segments and export. A check confirms no
  serial command is ever sent during a move. Fake pyserial and nidaqmx objects
  confirm the exact bytes (`@0SI1600,` / `@0SI1600,1600,1600` / `@0X` / `@0U` /
  `a` / `@0U0`), COM4 at 9600 with no DTR/RTS flow control, and the DAQ settings
  (Dev1/ai1, RSE, ±10 V, 1 kHz, 500k buffer).
* The real tkinter dashboard ran under a virtual display with simulated
  hardware: tare, live monitor, jog, return home, move to farthest, a 2-cycle
  run, auto-unload and export, with no errors.

**Not tested: anything on the real TL3T, USB-6218 or UAB-3000.** Before using it
with a sample, please check these on the bench:
1. **E-STOP during a long move in free air**, for example a 6400-step jog.
   Confirm that `@0U0` really stops the motor, and that it doesn't instead
   finish the move or start a new one.
2. **A move with Live Force on**, to confirm nothing is sent on COM4 during
   motion and the moves complete (same as before).
3. **Overload trip:** set the cutoff low (for example 50 g), press the tip by
   hand or with a soft sample, and check that it halts, retracts to Home, and
   shows E-STOP LATCHED.
4. **Estimate vs reality:** compare the `est` positions just before each `meas`
   endpoint. A consistent gap points to an acceleration ramp in the TL3T.
5. **Position-read timing:** if the controller's reply is shorter than 10 bytes,
   each `a` read waits the full 1 s serial timeout. The code behaves the same as
   before. If position reads feel slow, that is why.

## Update 2026-12-09: simpler guided GUI (v3)

The previous v2 files are in this repo's git history. Only `dashboard.py` and
`main.py` changed, and `theme.py` is new. The engine, hardware layer and
constants are the same as v2.

* **Three numbered steps on one screen:** 1 Zero sensor, 2 Go to start point,
  3 Run the test. A step's button is only active when it's that step's turn,
  and finished steps show a ✓.
* **Plain-unit settings:** indent depth (mm), stroke time (s), time per move
  (s), cycles, force limit (g). They're checked as you type, with the error
  shown under the fields, and remembered between sessions in
  `~/.reverse_indenter_settings.json`. The "Apply" button is gone. The line
  under the settings shows the start point, speed, hold time and total run time.
* **Top bar:** big Force, Depth-from-home and Cycle readouts with a progress
  bar, a status pill, and an E-STOP button that is always visible. **The Esc
  key also triggers E-STOP.** While the E-stop is latched, a Reset E-Stop
  button appears.
* **"Advanced" is collapsed by default.** It holds home position, jog
  (Retract / Advance), Return home, Read position, Live force, and raw
  DAQ/zero voltages.
* **Results** (peak force, loading and unloading k) appear in step 3. Save
  results uses the sample name and remembers the last folder.
* The log moved to its own tab, and the newest line is shown in the status bar.
* **Colors:** Clinical Light (default) or `--theme dark`, defined in
  `theme.py`. Teal is for actions, green means done, amber is Stop, and red is
  only for E-STOP and near-limit force. Buttons are drawn as labels, so the
  colors also show on macOS.

Screenshots taken with simulated hardware are in `screenshots/`.

### Python 3.8 compatibility (lab PC)

All 22 tests also pass on Python 3.8.20 with numpy 1.24 and matplotlib 3.7.5,
and every file parses as Python 3.8. I couldn't run the GUI itself on 3.8 here,
because the sandbox's 3.8 build can't load matplotlib's Tk backend. That's an
environment limitation, not a code issue. The GUI was run on 3.12.

The ✓ ▶ ■ symbols depend on Windows 7 font fallback. If they show as boxes on
the lab PC, change them to plain text in `dashboard.py`.

## Update 2026-12-09: 2x motor speed (v3.1)

**Request:** run the indenter motor at twice its current speed.

**Feasibility:** yes, within the software limits, but not yet proven on the
bench.
* The old default was a 4 mm stroke in 4 s, which is 1600 steps/s (1.0 mm/s).
  Doubling it gives **3200 steps/s (2.0 mm/s)**. That is half of
  `MAX_SAFE_SPEED_STEPS_S` (6400). The 6400 cap was a software choice meant to
  avoid stalls. The Gemini chat only shows the motor running at 1600 steps/s or
  slower, so **3200 steps/s has never been run on the real TL3T and motor**.
* The serial commands and timing don't change. `@0SI3200,` and
  `@0SI3200,3200,3200` use the same verified syntax.
* **Safety:** at 2 mm/s the tip travels twice as far between force checks. To
  keep the same 0.05 mm of travel between checks, `SAFETY_POLL_S` went from
  50 ms to 25 ms. A simulated stiff sample (1000 g/mm, 500 g cutoff) stops
  within 0.08 mm of the cutoff.
* **Accuracy:** the position during a move is still estimated. Any acceleration
  ramp in the TL3T matters more at higher speed, so compare the `est` and
  `meas` rows after the first runs.
* **Science:** soft and biological samples are viscoelastic. Results at 2 mm/s
  can't be compared directly with data taken at 1 mm/s, so record the speed
  (it's in `_meta.txt`).

**Applied:**
* `DEFAULT_STROKE_TIME_S` changed from 4.0 to 2.0, and `DEFAULT_DWELL_TIME_S`
  from 4.0 to 2.0. Each move is now 2.35 s with no hold (the same shape as
  before, twice as fast). A 5-cycle test now takes about 24 s instead of 44 s.
  If you want to keep the 4 s per move with a hold at each end, set Time per
  move back to 4.
* `SAFETY_POLL_S` changed from 0.050 to 0.025.
* The default sample name is now **"BioDesign Sample"**. Saved files use
  `BioDesign_Sample_<date>_<time>`.
* Settings saved by the previous version are migrated, so the new speed and name
  defaults apply once. Any custom values you set from now on are still
  remembered.
* There are 4 new tests (26 in total). They cover the default speed and poll
  distance, a full default-protocol run at 2x speed with no serial traffic during
  moves, the overload overshoot at 2x speed, and the settings migration.

**Bench check before real samples:** run a 4 mm stroke at 3200 steps/s in free
air, then press Read position. If the controller reports the target within 20
steps every time, and you hear no stalling, the motor keeps up. If it misses
steps, the log will show `[Auto-Correct]` lines. In that case go back to 4 s.
