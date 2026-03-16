# =============================================================================
# sensor.py
# Temperature Sensor model for the Closed-Loop Temperature Control Simulation.
#
# In real hardware, sensors never read the exact true value. They introduce
# small measurement errors due to thermal noise, quantization, and placement.
# This module simulates that imperfection using optional Gaussian noise.
# =============================================================================

import numpy as np


class TemperatureSensor:
    """
    Simulated temperature sensor with optional Gaussian measurement noise.

    The sensor reads the true temperature from the plant and optionally
    corrupts it with normally distributed noise. The controller only sees
    this measured (possibly noisy) value — not the true temperature.

    This models the real-world situation where sensors have limited accuracy.
    Gaussian noise is a standard assumption in control systems because it
    represents the aggregate effect of many small, independent error sources
    (thermal fluctuations, ADC quantization, EMI, etc.).

    Args:
        noise_std    (float): Standard deviation of measurement noise in °C.
                              A value of 0.5 means ~68% of readings are within
                              ±0.5 °C of the true value.
        enable_noise (bool):  If False, the sensor returns the exact true
                              temperature. Useful for testing or comparison.
    """

    def __init__(self, noise_std: float = 0.5, enable_noise: bool = True) -> None:
        self._noise_std = noise_std
        self._enable_noise = enable_noise

    def read(self, true_temperature: float) -> float:
        """
        Read the sensor and return a (possibly noisy) temperature measurement.

        If noise is enabled, a random sample drawn from N(0, noise_std²) is
        added to the true temperature. Each call produces an independent sample,
        simulating independent measurement errors at each timestep.

        Args:
            true_temperature (float): The actual plant temperature in °C.

        Returns:
            float: Measured temperature in °C (true value + noise if enabled).
        """
        if self._enable_noise and self._noise_std > 0.0:
            # Draw a sample from a zero-mean Gaussian distribution
            noise = np.random.normal(loc=0.0, scale=self._noise_std)
            return true_temperature + noise

        # Noiseless mode — perfect measurement
        return true_temperature
