# =============================================================================
# utils.py
# Performance metrics, CSV export, and summary printing utilities.
#
# These functions analyze simulation results and quantify how well the PID
# controller performed. The metrics are standard control-system benchmarks
# used in textbooks, data sheets, and engineering interviews.
# =============================================================================

import csv
import os
from typing import Optional

import numpy as np

from simulation import SimulationResult


# =============================================================================
# Performance Metrics
# =============================================================================

def compute_overshoot(true_temp: np.ndarray, setpoint_arr: np.ndarray) -> float:
    """
    Compute the maximum overshoot above the setpoint.

    Overshoot occurs when the system temperature exceeds the target. It is
    expressed here in absolute degrees (°C), not as a percentage.

    A value of 0.0 means the temperature never exceeded the setpoint.

    Args:
        true_temp    : Array of actual plant temperatures.
        setpoint_arr : Array of setpoint values (may change over time).

    Returns:
        float: Maximum temperature above setpoint in °C. 0.0 if no overshoot.
    """
    # Compare against the peak setpoint, not the instantaneous one.
    # This avoids falsely reporting "overshoot" when the setpoint steps downward
    # and the temperature is still tracking to the new lower target.
    peak_setpoint = float(np.max(setpoint_arr))
    max_overshoot = float(np.max(true_temp)) - peak_setpoint
    return max(0.0, max_overshoot)


def compute_steady_state_error(
    true_temp: np.ndarray,
    setpoint_arr: np.ndarray,
    window: int = 100,
) -> float:
    """
    Estimate the steady-state error as the mean error over the final window.

    Steady-state error is the persistent offset between setpoint and actual
    temperature after the system has settled. A well-tuned integral term should
    drive this toward zero.

    Args:
        true_temp    : Array of actual plant temperatures.
        setpoint_arr : Array of setpoint values.
        window       : Number of final timesteps to average over.

    Returns:
        float: Mean (setpoint - temperature) over the last `window` steps (°C).
    """
    n = min(window, len(true_temp))
    final_error = setpoint_arr[-n:] - true_temp[-n:]
    return float(np.mean(final_error))


def compute_settling_time(
    time: np.ndarray,
    true_temp: np.ndarray,
    setpoint_arr: np.ndarray,
    tolerance: float = 2.0,
) -> Optional[float]:
    """
    Find the time after which temperature stays within ±tolerance of the setpoint.

    The settling time is defined as the last time the temperature exits the
    tolerance band. After that point, the system is considered "settled."

    The search is performed from the end of the simulation backward, so it finds
    the last exit from the band, which is the true settling time.

    Args:
        time         : Array of simulation time values.
        true_temp    : Array of actual plant temperatures.
        setpoint_arr : Array of setpoint values.
        tolerance    : Acceptable band around setpoint (±°C). Default ±2 °C.

    Returns:
        float: Settling time in seconds, or None if the system never settled.
    """
    within_band = np.abs(true_temp - setpoint_arr) <= tolerance

    # Search from the end backward to find the last time the band was exited
    for i in range(len(within_band) - 1, -1, -1):
        if not within_band[i]:
            # i is the last timestep outside the band; settling happens at i+1
            if i + 1 < len(time):
                return float(time[i + 1])
            return None  # Never fully settled

    # If the whole array is within band, settling time is the start
    return float(time[0])


def compute_rise_time(
    time: np.ndarray,
    true_temp: np.ndarray,
    initial_temp: float,
    setpoint: float,
    threshold: float = 0.9,
) -> Optional[float]:
    """
    Find the time at which the temperature first reaches a given fraction of the
    setpoint change (default: 90% of the total expected change).

    Rise time measures how quickly the system initially responds. A faster rise
    time means the system reacts more aggressively to the command.

    Args:
        time         : Array of simulation time values.
        true_temp    : Array of actual plant temperatures.
        initial_temp : Temperature at the start of the simulation (°C).
        setpoint     : Target temperature (°C). Uses the first setpoint value.
        threshold    : Fraction of total change to reach (e.g. 0.9 = 90%).

    Returns:
        float: Rise time in seconds, or None if the threshold was never reached.
    """
    total_change = setpoint - initial_temp
    if total_change <= 0:
        return None  # Setpoint is at or below initial temperature

    target_temp = initial_temp + threshold * total_change

    for i, temp in enumerate(true_temp):
        if temp >= target_temp:
            return float(time[i])

    return None  # Never reached threshold


# =============================================================================
# CSV Export
# =============================================================================

def export_csv(result: SimulationResult, filename: str) -> None:
    """
    Save all simulation data to a CSV file.

    The CSV has one row per timestep with columns:
        time, true_temp, measured_temp, setpoint, power, error

    Args:
        result   (SimulationResult): The logged simulation data.
        filename (str):              Output file path (e.g. "simulation_log.csv").
    """
    with open(filename, mode="w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["time_s", "true_temp_C", "measured_temp_C", "setpoint_C",
                         "power_pct", "error_C"])
        for i in range(len(result.time)):
            writer.writerow([
                f"{result.time[i]:.3f}",
                f"{result.true_temp[i]:.4f}",
                f"{result.measured_temp[i]:.4f}",
                f"{result.setpoint[i]:.4f}",
                f"{result.power[i]:.4f}",
                f"{result.error[i]:.4f}",
            ])
    print(f"[CSV] Simulation log saved to: {os.path.abspath(filename)}")


# =============================================================================
# Terminal Summary
# =============================================================================

def print_summary(result: SimulationResult, metrics: dict) -> None:
    """
    Print a formatted performance summary to the terminal.

    Args:
        result  (SimulationResult): Logged simulation data.
        metrics (dict):             Dictionary of computed performance metrics.
                                    Keys: overshoot, steady_state_error,
                                          settling_time, rise_time
    """
    final_temp = result.true_temp[-1]
    max_temp = float(np.max(result.true_temp))
    final_setpoint = result.setpoint[-1]

    overshoot = metrics.get("overshoot", 0.0)
    sse = metrics.get("steady_state_error", 0.0)
    settling_time = metrics.get("settling_time", None)
    rise_time = metrics.get("rise_time", None)

    print()
    print("=" * 55)
    print("   SIMULATION PERFORMANCE SUMMARY")
    print("=" * 55)
    print(f"  Final setpoint        : {final_setpoint:.1f} °C")
    print(f"  Final temperature     : {final_temp:.2f} °C")
    print(f"  Maximum temperature   : {max_temp:.2f} °C")
    print(f"  Steady-state error    : {sse:+.3f} °C")
    print(f"  Overshoot             : {overshoot:.2f} °C", end="")
    print(" (none)" if overshoot == 0.0 else "")
    if rise_time is not None:
        print(f"  Rise time (90%)       : {rise_time:.1f} s")
    else:
        print("  Rise time (90%)       : N/A")
    if settling_time is not None:
        print(f"  Settling time (±2°C)  : {settling_time:.1f} s")
    else:
        print("  Settling time (±2°C)  : Did not settle within simulation")
    print("=" * 55)
    print()
