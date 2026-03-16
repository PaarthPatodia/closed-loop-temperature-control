# =============================================================================
# simulation.py
# Simulation engine for the Closed-Loop Temperature Control Simulation.
#
# This module orchestrates the closed-loop feedback cycle. At each timestep
# it connects the sensor, controller, and plant in the correct causal order:
#   Sensor reads → Controller computes → Plant updates → repeat
# =============================================================================

from dataclasses import dataclass, field
from typing import Optional

import numpy as np

from plant import ThermalPlant
from sensor import TemperatureSensor
from controller import PIDController


@dataclass
class SimulationResult:
    """
    Container for all logged data from one simulation run.

    Each array has length equal to the number of simulation timesteps.
    All arrays are aligned: index i corresponds to time[i].

    Attributes:
        time         : Simulation time at each step (seconds).
        true_temp    : Actual plant temperature (°C) — the ground truth.
        measured_temp: Sensor reading (°C) — what the controller sees.
        setpoint     : Target temperature at each step (°C).
                       Changes if a step-change is configured.
        power        : Heater power applied by controller (0–100).
        error        : Control error = setpoint - measured_temp (°C).
    """
    time: np.ndarray = field(default_factory=lambda: np.array([]))
    true_temp: np.ndarray = field(default_factory=lambda: np.array([]))
    measured_temp: np.ndarray = field(default_factory=lambda: np.array([]))
    setpoint: np.ndarray = field(default_factory=lambda: np.array([]))
    power: np.ndarray = field(default_factory=lambda: np.array([]))
    error: np.ndarray = field(default_factory=lambda: np.array([]))


class Simulation:
    """
    Closed-loop simulation engine.

    Runs the plant, sensor, and controller in a discrete time loop.
    Supports optional mid-simulation setpoint step changes and disturbance
    injection events (see config.py for how to enable these).

    Args:
        plant      (ThermalPlant):      The physical system being controlled.
        sensor     (TemperatureSensor): Sensor that reads plant temperature.
        controller (PIDController):     Feedback controller that computes power.
        total_time (float):             Total simulation duration (seconds).
        dt         (float):             Timestep size (seconds).
        setpoint   (float):             Initial target temperature (°C).

    Optional keyword args (all default to disabled):
        enable_step_change   (bool):  Switch setpoint partway through.
        step_time            (float): When to switch setpoint (seconds).
        step_setpoint        (float): New setpoint value (°C).
        enable_disturbance   (bool):  Apply a one-time temperature kick.
        disturbance_time     (float): When to apply disturbance (seconds).
        disturbance_magnitude(float): Temperature change for disturbance (°C).
    """

    def __init__(
        self,
        plant: ThermalPlant,
        sensor: TemperatureSensor,
        controller: PIDController,
        total_time: float,
        dt: float,
        setpoint: float,
        enable_step_change: bool = False,
        step_time: float = 0.0,
        step_setpoint: float = 0.0,
        enable_disturbance: bool = False,
        disturbance_time: float = 0.0,
        disturbance_magnitude: float = 0.0,
    ) -> None:
        self._plant = plant
        self._sensor = sensor
        self._controller = controller
        self._total_time = total_time
        self._dt = dt
        self._initial_setpoint = setpoint

        # Step-change options
        self._enable_step_change = enable_step_change
        self._step_time = step_time
        self._step_setpoint = step_setpoint

        # Disturbance options
        self._enable_disturbance = enable_disturbance
        self._disturbance_time = disturbance_time
        self._disturbance_magnitude = disturbance_magnitude

    def run(self) -> SimulationResult:
        """
        Execute the closed-loop simulation over time.

        The loop follows the standard closed-loop feedback sequence:
            1. (Optional) Apply disturbance / step-change if time has arrived.
            2. Read sensor — get measured temperature.
            3. Compute PID output — determine heater power.
            4. Update plant — advance temperature by one timestep.
            5. Log all values.

        Returns:
            SimulationResult: Structured object with all logged time-series data.
        """
        # Number of steps
        n_steps = int(self._total_time / self._dt) + 1

        # Pre-allocate arrays for efficiency (much faster than list.append in a loop)
        time_log = np.zeros(n_steps)
        true_temp_log = np.zeros(n_steps)
        measured_temp_log = np.zeros(n_steps)
        setpoint_log = np.zeros(n_steps)
        power_log = np.zeros(n_steps)
        error_log = np.zeros(n_steps)

        # Reset controller state before starting (important for repeated runs)
        self._controller.reset()

        current_setpoint = self._initial_setpoint
        disturbance_applied = False  # Track so it is only applied once

        for i in range(n_steps):
            t = i * self._dt

            # ------------------------------------------------------------------
            # 1. Check for scheduled events
            # ------------------------------------------------------------------

            # Setpoint step change
            if self._enable_step_change and t >= self._step_time:
                current_setpoint = self._step_setpoint

            # One-shot disturbance event
            if (
                self._enable_disturbance
                and not disturbance_applied
                and t >= self._disturbance_time
            ):
                self._plant.apply_disturbance(self._disturbance_magnitude)
                disturbance_applied = True

            # ------------------------------------------------------------------
            # 2. Sensor reads the true plant temperature (with optional noise)
            # ------------------------------------------------------------------
            true_temp = self._plant.temperature
            measured_temp = self._sensor.read(true_temp)

            # ------------------------------------------------------------------
            # 3. Controller computes heater power from setpoint and measurement
            # ------------------------------------------------------------------
            power = self._controller.compute(current_setpoint, measured_temp)

            # ------------------------------------------------------------------
            # 4. Plant advances one timestep with the commanded power
            # ------------------------------------------------------------------
            self._plant.update(power)

            # ------------------------------------------------------------------
            # 5. Log all values for this timestep
            # ------------------------------------------------------------------
            time_log[i] = t
            true_temp_log[i] = true_temp
            measured_temp_log[i] = measured_temp
            setpoint_log[i] = current_setpoint
            power_log[i] = power
            error_log[i] = current_setpoint - measured_temp

        return SimulationResult(
            time=time_log,
            true_temp=true_temp_log,
            measured_temp=measured_temp_log,
            setpoint=setpoint_log,
            power=power_log,
            error=error_log,
        )
