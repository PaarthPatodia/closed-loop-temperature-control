# =============================================================================
# config.py
# Configuration file for the Closed-Loop Temperature Control Simulation.
#
# All tunable parameters are defined here. Edit these values to explore
# different system behaviors without touching any other file.
# =============================================================================

# -----------------------------------------------------------------------------
# Simulation timing
# -----------------------------------------------------------------------------
TOTAL_TIME: float = 200.0   # Total simulation duration (seconds)
DT: float = 0.1             # Timestep size (seconds). Smaller = more accurate.

# -----------------------------------------------------------------------------
# Temperature settings
# -----------------------------------------------------------------------------
INITIAL_TEMP: float = 20.0  # Starting temperature of the system (°C)
AMBIENT_TEMP: float = 20.0  # Room / environment temperature (°C)
SETPOINT: float = 75.0      # Desired target temperature (°C)

# -----------------------------------------------------------------------------
# PID controller gains
# Increasing Kp speeds up response but can cause overshoot.
# Ki eliminates steady-state error but can cause integral windup.
# Kd dampens oscillation but amplifies noise.
# -----------------------------------------------------------------------------
KP: float = 5.0     # Proportional gain
KI: float = 0.1     # Integral gain
KD: float = 1.0     # Derivative gain

# Output power limits (0 = heater off, 100 = full power)
OUTPUT_MIN: float = 0.0
OUTPUT_MAX: float = 100.0

# -----------------------------------------------------------------------------
# Thermal plant parameters
# -----------------------------------------------------------------------------
# heating_gain: how much each unit of heater power raises temperature per second
# cooling_coeff: how strongly the system loses heat to the environment per second
HEATING_GAIN: float = 0.5
COOLING_COEFF: float = 0.05

# -----------------------------------------------------------------------------
# Sensor noise
# noise_std: standard deviation of Gaussian noise added to sensor readings (°C)
# Set ENABLE_NOISE to False for a perfect (noiseless) sensor.
# -----------------------------------------------------------------------------
NOISE_STD: float = 0.5
ENABLE_NOISE: bool = True

# -----------------------------------------------------------------------------
# Optional: Step change in setpoint mid-simulation
# After STEP_TIME seconds, the setpoint switches to STEP_SETPOINT.
# Set ENABLE_STEP_CHANGE to False to run with a constant setpoint.
# -----------------------------------------------------------------------------
ENABLE_STEP_CHANGE: bool = True
STEP_TIME: float = 120.0        # Time at which setpoint changes (seconds)
STEP_SETPOINT: float = 55.0     # New setpoint after the step change (°C)

# -----------------------------------------------------------------------------
# Optional: External disturbance event
# At DISTURBANCE_TIME, a sudden temperature change is applied to the plant
# (e.g. simulating a cold draft or external heat source).
# Positive = heating disturbance, Negative = cooling disturbance.
# Set ENABLE_DISTURBANCE to False to disable.
# -----------------------------------------------------------------------------
ENABLE_DISTURBANCE: bool = True
DISTURBANCE_TIME: float = 60.0          # Time of disturbance (seconds)
DISTURBANCE_MAGNITUDE: float = -10.0    # Temperature kick applied (°C)

# -----------------------------------------------------------------------------
# Optional: CSV export
# If enabled, all logged simulation data is saved to a CSV file.
# -----------------------------------------------------------------------------
EXPORT_CSV: bool = True
CSV_FILENAME: str = "simulation_log.csv"
