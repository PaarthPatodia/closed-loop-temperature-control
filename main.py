#!/usr/bin/env python3
# =============================================================================
# main.py
# Entry point for the Closed-Loop Temperature Control Simulation.
#
# This script ties together all components:
#   1. Load configuration from config.py
#   2. Build the plant, sensor, and controller
#   3. Run the closed-loop simulation
#   4. Compute and print performance metrics
#   5. Generate and save all plots
#   6. Optionally export data to CSV
#   7. Run a PID gain comparison (bonus)
# =============================================================================

import os

import config
from plant import ThermalPlant
from sensor import TemperatureSensor
from controller import PIDController
from simulation import Simulation
from visualization import plot_temperature, plot_power, plot_error, plot_pid_comparison
from utils import (
    compute_overshoot,
    compute_steady_state_error,
    compute_settling_time,
    compute_rise_time,
    export_csv,
    print_summary,
)


def build_components(
    kp: float = config.KP,
    ki: float = config.KI,
    kd: float = config.KD,
) -> tuple:
    """
    Instantiate a fresh set of plant, sensor, and controller.

    This helper is used both for the main run and for the PID comparison,
    where independent instances with different gain values are needed.

    Args:
        kp, ki, kd (float): PID gains to use. Defaults to config values.

    Returns:
        tuple: (ThermalPlant, TemperatureSensor, PIDController)
    """
    plant = ThermalPlant(
        initial_temp=config.INITIAL_TEMP,
        ambient_temp=config.AMBIENT_TEMP,
        heating_gain=config.HEATING_GAIN,
        cooling_coeff=config.COOLING_COEFF,
        dt=config.DT,
    )
    sensor = TemperatureSensor(
        noise_std=config.NOISE_STD,
        enable_noise=config.ENABLE_NOISE,
    )
    controller = PIDController(
        kp=kp,
        ki=ki,
        kd=kd,
        dt=config.DT,
        output_min=config.OUTPUT_MIN,
        output_max=config.OUTPUT_MAX,
    )
    return plant, sensor, controller


def build_simulation(plant, sensor, controller) -> Simulation:
    """
    Build a Simulation object wired with the full config settings.

    Args:
        plant      (ThermalPlant):      The physical system.
        sensor     (TemperatureSensor): The sensor model.
        controller (PIDController):     The PID controller.

    Returns:
        Simulation: Ready-to-run simulation engine.
    """
    return Simulation(
        plant=plant,
        sensor=sensor,
        controller=controller,
        total_time=config.TOTAL_TIME,
        dt=config.DT,
        setpoint=config.SETPOINT,
        enable_step_change=config.ENABLE_STEP_CHANGE,
        step_time=config.STEP_TIME,
        step_setpoint=config.STEP_SETPOINT,
        enable_disturbance=config.ENABLE_DISTURBANCE,
        disturbance_time=config.DISTURBANCE_TIME,
        disturbance_magnitude=config.DISTURBANCE_MAGNITUDE,
    )


def run_main_simulation(plots_dir: str) -> None:
    """
    Run the primary simulation using config.py settings and generate all plots.

    Args:
        plots_dir (str): Directory where plot images will be saved.
    """
    print("\n[Simulation] Running main simulation...")

    plant, sensor, controller = build_components()
    sim = build_simulation(plant, sensor, controller)
    result = sim.run()

    print("[Simulation] Done.")

    # --- Compute performance metrics ---
    overshoot = compute_overshoot(result.true_temp, result.setpoint)
    sse = compute_steady_state_error(result.true_temp, result.setpoint)
    settling_time = compute_settling_time(result.time, result.true_temp, result.setpoint)
    rise_time = compute_rise_time(
        result.time,
        result.true_temp,
        initial_temp=config.INITIAL_TEMP,
        setpoint=config.SETPOINT,
    )

    metrics = {
        "overshoot": overshoot,
        "steady_state_error": sse,
        "settling_time": settling_time,
        "rise_time": rise_time,
    }

    # --- Print summary to terminal ---
    print_summary(result, metrics)

    # --- Generate plots ---
    # show=False saves to file without blocking. Change to show=True to display interactively.
    plot_temperature(result, save_path=os.path.join(plots_dir, "temperature.png"), show=False)
    plot_power(result, save_path=os.path.join(plots_dir, "power.png"), show=False)
    plot_error(result, save_path=os.path.join(plots_dir, "error.png"), show=False)

    # --- CSV export ---
    if config.EXPORT_CSV:
        export_csv(result, filename=config.CSV_FILENAME)


def run_pid_comparison(plots_dir: str) -> None:
    """
    Run three simulations with different PID gain sets and compare them.

    This is a standard control systems exercise. The three tunings show:
        - Underdamped (aggressive): Fast rise, significant overshoot.
        - Balanced (default):      Good compromise.
        - Overdamped (conservative): Slow, sluggish, no overshoot.

    The PID comparison simulation uses a fixed setpoint (no step change, no
    disturbance) so the comparison is clean and fair.

    Args:
        plots_dir (str): Directory where the comparison plot will be saved.
    """
    print("\n[PID Comparison] Running 3 simulations with different gain sets...")

    # Three tunings to compare: (label, kp, ki, kd)
    tunings = [
        ("Underdamped  (Kp=10, Ki=0.5, Kd=0.2)",  10.0, 0.5, 0.2),
        ("Balanced     (Kp=5,  Ki=0.1, Kd=1.0)",    5.0, 0.1, 1.0),
        ("Overdamped   (Kp=1,  Ki=0.05, Kd=2.0)",   1.0, 0.05, 2.0),
    ]

    comparison_results = []
    comparison_labels = []

    for label, kp, ki, kd in tunings:
        plant, sensor, controller = build_components(kp=kp, ki=ki, kd=kd)
        # Run comparison without disturbance or step change for clean comparison
        sim = Simulation(
            plant=plant,
            sensor=sensor,
            controller=controller,
            total_time=config.TOTAL_TIME,
            dt=config.DT,
            setpoint=config.SETPOINT,
            enable_step_change=False,
            enable_disturbance=False,
        )
        result = sim.run()
        comparison_results.append(result)
        comparison_labels.append(label)
        print(f"  Completed: {label.strip()}")

    plot_pid_comparison(
        comparison_results,
        comparison_labels,
        save_path=os.path.join(plots_dir, "pid_comparison.png"),
        show=False,
    )
    print("[PID Comparison] Done.")


def main() -> None:
    """
    Main entry point. Runs the full simulation pipeline.
    """
    # Ensure the plots output directory exists
    plots_dir = os.path.join(os.path.dirname(__file__), "plots")
    os.makedirs(plots_dir, exist_ok=True)

    print("=" * 55)
    print("  CLOSED-LOOP TEMPERATURE CONTROL SIMULATION")
    print("=" * 55)
    print(f"  Setpoint      : {config.SETPOINT} °C")
    print(f"  Ambient temp  : {config.AMBIENT_TEMP} °C")
    print(f"  PID gains     : Kp={config.KP}, Ki={config.KI}, Kd={config.KD}")
    print(f"  Duration      : {config.TOTAL_TIME} s  |  dt = {config.DT} s")
    print(f"  Noise         : {'ON' if config.ENABLE_NOISE else 'OFF'} "
          f"(std = {config.NOISE_STD} °C)")
    print(f"  Step change   : {'ON' if config.ENABLE_STEP_CHANGE else 'OFF'}")
    print(f"  Disturbance   : {'ON' if config.ENABLE_DISTURBANCE else 'OFF'}")
    print("=" * 55)

    # --- Run main simulation ---
    run_main_simulation(plots_dir)

    # --- Run PID gain comparison ---
    run_pid_comparison(plots_dir)

    print("\n[Done] All plots saved to:", os.path.abspath(plots_dir))


if __name__ == "__main__":
    main()
