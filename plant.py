# =============================================================================
# plant.py
# Thermal Plant model for the Closed-Loop Temperature Control Simulation.
#
# This module models the physical system being controlled — a heater warming
# an object or enclosed chamber. The plant receives a power input from the
# controller and updates its internal temperature each timestep.
# =============================================================================


class ThermalPlant:
    """
    First-order discrete-time thermal system model.

    The system temperature evolves according to an energy balance equation:
    - The heater adds energy proportional to applied power.
    - The system loses heat to the environment proportional to the temperature
      difference between the object and ambient air (Newton's law of cooling).

    Discrete-time update equation:
        T_next = T + dt * (heating_gain * power - cooling_coeff * (T - T_ambient))

    Where:
        T             : current temperature (°C)
        dt            : timestep (seconds)
        heating_gain  : how much 1 unit of power raises temperature per second
        power         : heater power input (0 to 100, normalized %)
        cooling_coeff : rate at which the system loses heat to the environment
        T_ambient     : ambient (room) temperature (°C)

    Args:
        initial_temp  (float): Starting temperature in °C.
        ambient_temp  (float): Environment/room temperature in °C.
        heating_gain  (float): Power-to-temperature gain (°C / (% · s)).
        cooling_coeff (float): Heat loss rate coefficient (1/s).
        dt            (float): Simulation timestep in seconds.
    """

    def __init__(
        self,
        initial_temp: float,
        ambient_temp: float,
        heating_gain: float,
        cooling_coeff: float,
        dt: float,
    ) -> None:
        self._initial_temp = initial_temp
        self._temperature = initial_temp
        self._ambient_temp = ambient_temp
        self._heating_gain = heating_gain
        self._cooling_coeff = cooling_coeff
        self._dt = dt

    # ------------------------------------------------------------------
    # Properties
    # ------------------------------------------------------------------

    @property
    def temperature(self) -> float:
        """Current system temperature in °C."""
        return self._temperature

    # ------------------------------------------------------------------
    # Public methods
    # ------------------------------------------------------------------

    def update(self, power: float) -> float:
        """
        Advance the plant by one timestep given an applied heater power.

        The update applies the discrete energy balance:
            - Heating term: power raises temperature proportional to heating_gain
            - Cooling term: heat escapes to the environment at a rate proportional
              to how much warmer the system is than ambient air

        Args:
            power (float): Heater power input, typically in range [0, 100].

        Returns:
            float: New system temperature after the timestep (°C).
        """
        # Heating: power input warms the system
        heating = self._heating_gain * power

        # Cooling: heat loss to environment (Newton's law of cooling)
        # If T == ambient, there is no heat loss.
        cooling = self._cooling_coeff * (self._temperature - self._ambient_temp)

        # Euler integration: T_next = T + dt * (net_heat_flow)
        self._temperature += self._dt * (heating - cooling)

        return self._temperature

    def apply_disturbance(self, delta_temp: float) -> None:
        """
        Instantly shift the system temperature to simulate an external event,
        such as opening a window (cooling) or an unexpected heat source.

        Args:
            delta_temp (float): Temperature change in °C.
                                Positive = heating event, Negative = cooling event.
        """
        self._temperature += delta_temp

    def reset(self) -> None:
        """Reset the plant temperature back to the initial value."""
        self._temperature = self._initial_temp
