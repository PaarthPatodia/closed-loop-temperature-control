# =============================================================================
# visualization.py
# Plotting functions for the Closed-Loop Temperature Control Simulation.
#
# Generates clean, labeled matplotlib figures for temperature response,
# heater power, control error, and multi-run PID gain comparison.
# All figures are saved to the plots/ directory and optionally displayed.
# =============================================================================

import os
from typing import List

import matplotlib.pyplot as plt
import numpy as np

from simulation import SimulationResult


def plot_temperature(
    result: SimulationResult,
    save_path: str,
    show: bool = True,
) -> None:
    """
    Plot Figure 1: Temperature response over time.

    Shows three curves on the same axes:
        - True plant temperature (what physically happened)
        - Measured sensor temperature (what the controller saw, with noise)
        - Target setpoint (the desired value)

    The gap between true and measured shows sensor noise.
    The gap between setpoint and true shows tracking error.

    Args:
        result    (SimulationResult): Logged simulation data.
        save_path (str):              File path to save the figure (PNG).
        show      (bool):             If True, also display the figure on screen.
    """
    fig, ax = plt.subplots(figsize=(10, 5))

    ax.plot(result.time, result.setpoint,
            label="Setpoint", linestyle="--", linewidth=1.5, color="gray")
    ax.plot(result.time, result.true_temp,
            label="True Temperature", linewidth=2.0)
    ax.plot(result.time, result.measured_temp,
            label="Measured Temperature", linewidth=1.0, alpha=0.6)

    ax.set_title("Temperature Response — Closed-Loop PID Control", fontsize=13)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Temperature (°C)")
    ax.legend()
    ax.grid(True, linestyle="--", alpha=0.5)
    fig.tight_layout()

    _save_figure(fig, save_path)
    if show:
        plt.show()
    plt.close(fig)


def plot_power(
    result: SimulationResult,
    save_path: str,
    show: bool = True,
) -> None:
    """
    Plot Figure 2: Heater power command over time.

    The heater power (0–100%) is the control signal output by the PID
    controller. High power at the start shows the controller aggressively
    driving toward the setpoint. Power settles to a steady maintenance
    value once the setpoint is reached.

    Args:
        result    (SimulationResult): Logged simulation data.
        save_path (str):              File path to save the figure (PNG).
        show      (bool):             If True, also display the figure on screen.
    """
    fig, ax = plt.subplots(figsize=(10, 4))

    ax.plot(result.time, result.power, label="Heater Power (%)", linewidth=2.0)
    ax.axhline(y=100, color="red", linestyle=":", linewidth=1.0, alpha=0.6,
               label="Max Power (100%)")
    ax.axhline(y=0, color="blue", linestyle=":", linewidth=1.0, alpha=0.4,
               label="Min Power (0%)")

    ax.set_title("Heater Power Output — PID Controller Command", fontsize=13)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Power (%)")
    ax.set_ylim(-5, 110)
    ax.legend()
    ax.grid(True, linestyle="--", alpha=0.5)
    fig.tight_layout()

    _save_figure(fig, save_path)
    if show:
        plt.show()
    plt.close(fig)


def plot_error(
    result: SimulationResult,
    save_path: str,
    show: bool = True,
) -> None:
    """
    Plot Figure 3: Control error over time.

    Error = setpoint - measured_temperature.
    Positive error → temperature below target.
    Negative error → temperature above target (overshoot).

    A well-tuned PID drives this to zero and keeps it there.

    Args:
        result    (SimulationResult): Logged simulation data.
        save_path (str):              File path to save the figure (PNG).
        show      (bool):             If True, also display the figure on screen.
    """
    fig, ax = plt.subplots(figsize=(10, 4))

    ax.plot(result.time, result.error, label="Control Error (°C)", linewidth=1.5)
    ax.axhline(y=0, color="black", linestyle="-", linewidth=0.8, alpha=0.5)
    ax.axhline(y=2, color="green", linestyle="--", linewidth=1.0, alpha=0.6,
               label="±2°C Tolerance Band")
    ax.axhline(y=-2, color="green", linestyle="--", linewidth=1.0, alpha=0.6)

    ax.set_title("Control Error Over Time (Setpoint − Measured Temperature)", fontsize=13)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Error (°C)")
    ax.legend()
    ax.grid(True, linestyle="--", alpha=0.5)
    fig.tight_layout()

    _save_figure(fig, save_path)
    if show:
        plt.show()
    plt.close(fig)


def plot_pid_comparison(
    results: List[SimulationResult],
    labels: List[str],
    save_path: str,
    show: bool = True,
) -> None:
    """
    Plot Figure 4: Side-by-side comparison of multiple PID tunings.

    Running the same plant with different PID gain sets and overlaying the
    responses shows the trade-offs between speed, overshoot, and stability.
    This is a standard diagnostic plot in control system design.

    Args:
        results   (list of SimulationResult): One result per PID tuning.
        labels    (list of str):              Label for each tuning (e.g. "Kp=2").
        save_path (str):                      File path to save the figure (PNG).
        show      (bool):                     If True, display the figure.
    """
    fig, axes = plt.subplots(2, 1, figsize=(11, 8), sharex=True)

    ax_temp, ax_power = axes

    # Reference setpoint from first result (all share the same setpoint profile)
    ax_temp.plot(results[0].time, results[0].setpoint,
                 label="Setpoint", linestyle="--", linewidth=1.5, color="black")

    for result, label in zip(results, labels):
        ax_temp.plot(result.time, result.true_temp, label=label, linewidth=2.0)
        ax_power.plot(result.time, result.power, label=label, linewidth=1.5)

    ax_temp.set_title("PID Gain Comparison — Temperature Response", fontsize=13)
    ax_temp.set_ylabel("Temperature (°C)")
    ax_temp.legend()
    ax_temp.grid(True, linestyle="--", alpha=0.5)

    ax_power.set_title("PID Gain Comparison — Heater Power", fontsize=12)
    ax_power.set_xlabel("Time (s)")
    ax_power.set_ylabel("Power (%)")
    ax_power.set_ylim(-5, 110)
    ax_power.legend()
    ax_power.grid(True, linestyle="--", alpha=0.5)

    fig.tight_layout()

    _save_figure(fig, save_path)
    if show:
        plt.show()
    plt.close(fig)


# =============================================================================
# Internal helpers
# =============================================================================

def _save_figure(fig: plt.Figure, save_path: str) -> None:
    """
    Save a figure to disk, creating parent directories if needed.

    Args:
        fig       (plt.Figure): Matplotlib figure to save.
        save_path (str):        Destination file path.
    """
    os.makedirs(os.path.dirname(save_path), exist_ok=True)
    fig.savefig(save_path, dpi=150, bbox_inches="tight")
    print(f"[Plot] Saved: {os.path.abspath(save_path)}")
