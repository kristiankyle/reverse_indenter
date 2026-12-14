"""
config.py
Verified hardware constants and safety bounds for the Reverse Indenter System.

Everything in the first three sections was confirmed on the real hardware
(TL3T on COM4, NI USB-6218 + UAB-3000). Do not change those values without
re-verifying on the bench. The last section holds software-only tuning.
"""

# --- Stepper Motor (TL3T Controller) ---
COM_PORT = "COM4"
BAUD_RATE = 9600
SERIAL_TIMEOUT_S = 1.0
POS_READ_WAIT_S = 0.100         # 100 ms controller reply wait
POS_READ_BYTES = 10
STEPS_PER_MM = 1600.0           # 1600 steps = 1.000 mm

# --- Travel & Speed Safety Limits ---
MIN_SAFE_STEPS = 0
MAX_SAFE_STEPS = 16000          # 10.0 mm max absolute travel
MAX_SAFE_SPEED_STEPS_S = 6400   # 4.0 mm/s max speed
ARRIVAL_TOLERANCE_STEPS = 20    # Position verification tolerance

# --- NI USB-6218 DAQ & UAB-3000 Load Cell ---
DAQ_CHANNEL = "Dev1/ai1"
DAQ_MIN_V = -10.0
DAQ_MAX_V = 10.0
DAQ_SAMPLE_RATE_HZ = 1000.0
DAQ_STATIC_SAMPLES = 500        # 0.5 s block average for tare
DAQ_CONT_BUFFER = 500000        # Prevents -200279 buffer overflow
GRAMS_PER_VOLT = 505.97         # Verified load-cell calibration factor
GRAVITY_M_S2 = 9.80665

# --- Force Safety Limits ---
DEFAULT_FORCE_CUTOFF_G = 1500.0
ABSOLUTE_MAX_FORCE_G = 4000.0

# --- Default Reverse Protocol Parameters ---
DEFAULT_HOME_STEPS = 1000       # 0.625 mm unloaded baseline
DEFAULT_STROKE_MM = 4.0         # 6400 steps -> Farthest = 7400 steps
DEFAULT_STROKE_TIME_S = 2.0     # 3200 steps/s = 2.0 mm/s (2x the original 1600 steps/s)
DEFAULT_DWELL_TIME_S = 2.0      # time per move; <= travel time, so no hold (same shape as before)
DEFAULT_CYCLES = 5

# --- Software-only tuning (new; safe to adjust, no hardware re-verification) ---
# How often the force is checked while COM4 is kept quiet during a move.
# 25 ms = 0.05 mm of travel at the default 3200 steps/s (2.0 mm/s), i.e. the
# same distance between checks as 50 ms at the old 1600 steps/s.
SAFETY_POLL_S = 0.025
# Extra settle time added to every computed travel time (same as before).
TRAVEL_BUFFER_S = 0.35
# Tolerance used before START to decide "at Farthest". Was a hard-coded 40.
START_POSITION_TOLERANCE_STEPS = 40
# The UAB-3000 output is unipolar (0-10 V). Raw readings at or below this
# voltage may be clamped at the 0 V floor, so the true force could be lower.
UNIPOLAR_FLOOR_V = 0.002
# Warn when the tare voltage itself sits this close to the 0 V floor.
TARE_FLOOR_WARN_V = 0.010
# A unipolar 0-10 V amplifier cannot output a clearly negative voltage. A tare
# below this means the amplifier is off, unplugged or wired to the wrong
# channel / ground, so zeroing is refused (bench tares were 0.000-0.007 V).
TARE_MIN_PLAUSIBLE_V = -0.100
# While force is monitored, a raw voltage held below this for SAFETY_MIN_SAMPLES
# means the input is floating, so the force cutoff cannot work: stop the move.
SIGNAL_LOST_BELOW_V = -0.100
# The force cutoff trips only when the force stays above the limit for this
# many consecutive raw samples (5 = 5 ms at 1 kHz = 16 steps at 3200 steps/s).
# One noisy sample (e.g. stepper-driver interference) no longer trips it.
SAFETY_MIN_SAMPLES = 5
# Stiffness fit: only use samples above this fraction of the cycle's peak
# force (ignores the non-contact / toe region).
FIT_MIN_FORCE_FRACTION = 0.10
# Unloading stiffness uses the top part of each unload curve (Oliver-Pharr style).
FIT_UNLOAD_UPPER_FRACTION = 0.50
# How long halt() waits for another thread to release COM4.
HALT_PORT_WAIT_S = 1.5
