# Closed-Loop Temperature Control Simulation

A software simulation of a PID-controlled heater system, written in Python.
This project demonstrates closed-loop feedback control, system modeling, and
simulation engineering — built for an electrical engineering portfolio.

---

## Overview

This project simulates a heater warming an object or chamber to a desired
temperature. A **PID controller** continuously reads the current temperature
from a **sensor**, computes the required heater power, and feeds it back into
the **thermal plant** — all without any hardware.

The simulation captures realistic behavior including:
- Temperature rise and decay dynamics
- Sensor measurement noise
- Integral windup and anti-windup
- Mid-simulation setpoint step changes
- External disturbance events (e.g., a cold draft)

---

## Why Closed-Loop Control Matters

An **open-loop** system applies a fixed heater power and hopes for the best.
If the room temperature changes, or heat loss varies, the final temperature
will be wrong — with no way to correct it.

A **closed-loop** system measures the actual temperature and compares it to
the desired target. The difference (called the **error**) is used to
continuously adjust the heater power. This feedback loop makes the system
self-correcting and robust to disturbances.

This principle is used everywhere: thermostats, motor drives, aircraft autopilots,
chemical reactors, and audio amplifiers.

---

## System Architecture

```
                  ┌─────────────────────────────────────────────┐
                  │              CLOSED-LOOP SYSTEM             │
                  │                                             │
  Setpoint  ──►  PID Controller  ──►  Heater Power  ──►  Thermal Plant
      ▲                │                                     │
      │                │                                     ▼
      │          (error signal)                       True Temperature
      │                                                     │
      └──────────────────── Temperature Sensor ◄────────────┘
                                 (+ noise)
```

**Signal flow:**
1. The setpoint (desired temperature) is compared to the sensor measurement.
2. The **error** = setpoint − measured temperature is fed to the PID controller.
3. The controller computes a **heater power** command (0–100%).
4. The **thermal plant** receives that power and updates its temperature.
5. The **sensor** reads the new temperature (with optional noise).
6. The loop repeats every `dt` seconds.

---

## Mathematical Model

### Thermal Plant (first-order discrete system)

The plant models how temperature evolves under heating and heat loss:

```
T[k+1] = T[k] + dt * (heating_gain * P[k] - cooling_coeff * (T[k] - T_ambient))
```

| Symbol          | Meaning                                      |
|-----------------|----------------------------------------------|
| `T[k]`          | Temperature at timestep k (°C)               |
| `dt`            | Timestep size (s)                            |
| `heating_gain`  | How much power raises temperature per second |
| `P[k]`          | Heater power at step k (0–100%)              |
| `cooling_coeff` | Rate of heat loss to environment (1/s)       |
| `T_ambient`     | Room temperature (°C)                        |

The cooling term follows **Newton's Law of Cooling**: heat loss is proportional
to how much warmer the object is than its surroundings.

### PID Controller

```
error[k]   = setpoint - measurement[k]

P = Kp * error[k]
I = Ki * Σ(error[k] * dt)
D = Kd * (error[k] - error[k-1]) / dt

output[k] = clamp(P + I + D, output_min, output_max)
```

| Term | Role                                                     |
|------|----------------------------------------------------------|
| P    | Proportional: reacts to current error magnitude          |
| I    | Integral: eliminates residual steady-state offset        |
| D    | Derivative: dampens overshoot, improves stability        |

---

## File Structure

```
closed_loop_temperature_control/
│
├── main.py           Entry point. Runs simulation and generates all outputs.
├── config.py         All tunable parameters in one place.
├── plant.py          ThermalPlant class — discrete first-order heating model.
├── sensor.py         TemperatureSensor class — reads temperature with noise.
├── controller.py     PIDController class — computes heater power command.
├── simulation.py     Simulation class — runs the closed-loop time loop.
├── visualization.py  Plotting functions for temperature, power, error, comparison.
├── utils.py          Performance metrics, CSV export, terminal summary.
├── requirements.txt  Python package dependencies.
├── .gitignore        Git ignore rules.
└── plots/            Output directory for generated PNG figures.
```

---

## How to Install and Run

### 1. Clone or download the project

```bash
cd closed_loop_temperature_control
```

### 2. (Optional) Create a virtual environment

```bash
python3 -m venv venv
source venv/bin/activate        # macOS / Linux
venv\Scripts\activate           # Windows
```

### 3. Install dependencies

```bash
pip install -r requirements.txt
```

### 4. Run the simulation

```bash
python main.py
```

This will:
- Print a performance summary to the terminal
- Generate 4 plots saved to `plots/`
- Save a `simulation_log.csv` file (if `EXPORT_CSV = True` in config.py)

---

## Tuning the Simulation

All parameters are in `config.py`. No other file needs to be edited.

| Parameter            | Effect                                                       |
|----------------------|--------------------------------------------------------------|
| `SETPOINT`           | Target temperature (°C)                                      |
| `KP`, `KI`, `KD`     | PID gains — controls speed, error, and stability             |
| `HEATING_GAIN`       | How fast the heater raises temperature                       |
| `COOLING_COEFF`      | How fast heat is lost to the environment                     |
| `NOISE_STD`          | Sensor noise level; set `ENABLE_NOISE = False` to disable    |
| `ENABLE_STEP_CHANGE` | Switch setpoint mid-simulation                               |
| `ENABLE_DISTURBANCE` | Inject a temperature kick at a chosen time                   |

---

## Example Output

**Terminal:**
```
=======================================================
   SIMULATION PERFORMANCE SUMMARY
=======================================================
  Final setpoint        : 55.0 °C
  Final temperature     : 54.98 °C
  Maximum temperature   : 76.3 °C
  Steady-state error    : +0.021 °C
  Overshoot             : 1.3 °C
  Rise time (90%)       : 23.4 s
  Settling time (±2°C)  : 41.7 s
=======================================================
```

**Plots saved to `plots/`:**
- `temperature.png` — True temp, measured temp, and setpoint vs time
- `power.png` — Heater power command vs time
- `error.png` — Control error over time with ±2°C tolerance band
- `pid_comparison.png` — Three PID tunings overlaid for comparison

---

## Performance Metrics

| Metric              | Definition                                                      |
|---------------------|-----------------------------------------------------------------|
| **Rise time**       | Time to reach 90% of the setpoint change                        |
| **Overshoot**       | How far above the setpoint temperature peaks (°C)               |
| **Settling time**   | Time after which temperature stays within ±2°C of setpoint      |
| **Steady-state error** | Average offset between setpoint and temperature at the end   |

---

## Possible Extensions

This project is structured to be extended easily:

1. **Animation** — Animate the temperature rising in real time using `FuncAnimation`
2. **GUI / Dashboard** — Build a Tkinter or PyQt slider interface to tune PID live
3. **Nonlinear plant** — Add temperature-dependent thermal properties
4. **Multiple zones** — Simulate a multi-room heating system
5. **Better anti-windup** — Implement back-calculation anti-windup
6. **Noise filtering** — Add a low-pass filter before the derivative term
7. **Auto-tuning** — Implement Ziegler-Nichols step-response PID tuning
8. **Setpoint ramp** — Ramp setpoint gradually instead of a step change

---

*Author: Paarth Patodia — Electrical Engineering, University of Massachusetts Amherst*
