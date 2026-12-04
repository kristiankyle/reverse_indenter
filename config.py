"""
config.py
Verified hardware constants and safety bounds for the Reverse Indenter System.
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
DEFAULT_STROKE_TIME_S = 4.0     # 1600 steps/s
DEFAULT_DWELL_TIME_S = 4.0
DEFAULT_CYCLES = 5