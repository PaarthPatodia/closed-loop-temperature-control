# =============================================================================
# controller.py
# PID Controller for the Closed-Loop Temperature Control Simulation.
#
# A PID (Proportional-Integral-Derivative) controller is the most widely used
# feedback control algorithm in industrial systems. It computes a corrective
# action based on the error between a desired setpoint and the measured value.
# =============================================================================


class PIDController:
    """
    Discrete-time PID controller with output clamping and anti-windup.

    The PID controller computes a heater power command at each timestep:

        error        = setpoint - measurement
        proportional = Kp * error
        integral    += Ki * error * dt
        derivative   = Kd * (error - previous_error) / dt

        output = proportional + integral + derivative
        output = clamp(output, output_min, output_max)

    Each term serves a distinct role:
        - P (proportional): Reacts to the current error magnitude.
                             Large error → large correction. Fast but can overshoot.
        - I (integral):     Accumulates past errors to eliminate steady-state offset.
                             Drives the error to exactly zero over time.
        - D (derivative):   Anticipates future error by looking at the rate of change.
                             Dampens overshoot and oscillation.

    Anti-windup:
        When the output is saturated (at min or max), the integral is conditionally
        clamped so it does not grow further in the saturating direction. This prevents
        the integral term from accumulating to a huge value during a long period of
        full-power operation, which would cause a delayed, sluggish response once the
        setpoint is reached.

    Args:
        kp         (float): Proportional gain.
        ki         (float): Integral gain.
        kd         (float): Derivative gain.
        dt         (float): Timestep duration in seconds.
        output_min (float): Lower bound on controller output (e.g. 0 = heater off).
        output_max (float): Upper bound on controller output (e.g. 100 = full power).
    """

    def __init__(
        self,
        kp: float,
        ki: float,
        kd: float,
        dt: float,
        output_min: float = 0.0,
        output_max: float = 100.0,
    ) -> None:
        self._kp = kp
        self._ki = ki
        self._kd = kd
        self._dt = dt
        self._output_min = output_min
        self._output_max = output_max

        # Internal state — reset between simulations
        self._integral: float = 0.0
        self._previous_error: float = 0.0
        self._first_iteration: bool = True

    # ------------------------------------------------------------------
    # Public methods
    # ------------------------------------------------------------------

    def compute(self, setpoint: float, measurement: float) -> float:
        """
        Compute the heater power command for the current timestep.

        Args:
            setpoint    (float): Desired temperature (°C).
            measurement (float): Measured temperature from sensor (°C).

        Returns:
            float: Heater power command, clamped to [output_min, output_max].
        """
        # --- Error ---
        # Positive error means temperature is below target → need more heat.
        error = setpoint - measurement

        # --- Proportional term ---
        # Immediate reaction proportional to current error size.
        proportional = self._kp * error

        # --- Integral term ---
        # Accumulate error over time. This eliminates any residual steady-state
        # offset that proportional control alone cannot eliminate.
        self._integral += error * self._dt
        integral = self._ki * self._integral

        # --- Derivative term ---
        # React to the rate of change of error. On the very first call there is
        # no previous error, so derivative is set to zero to avoid a large spike.
        if self._first_iteration:
            derivative = 0.0
            self._first_iteration = False
        else:
            derivative = self._kd * (error - self._previous_error) / self._dt

        # --- Raw output ---
        output = proportional + integral + derivative

        # --- Anti-windup: conditional integration ---
        # If the output is saturated AND the integral is making it worse
        # (pushing further into saturation), undo the last integral accumulation.
        # This prevents the integrator from "winding up" during long saturations.
        if output > self._output_max and error > 0:
            # Output is already maxed and error is still positive — stop integrating up
            self._integral -= error * self._dt
            integral = self._ki * self._integral
            output = proportional + integral + derivative
        elif output < self._output_min and error < 0:
            # Output is at minimum and error is still negative — stop integrating down
            self._integral -= error * self._dt
            integral = self._ki * self._integral
            output = proportional + integral + derivative

        # --- Clamp output to valid heater power range ---
        output = max(self._output_min, min(self._output_max, output))

        # --- Save error for next derivative calculation ---
        self._previous_error = error

        return output

    def reset(self) -> None:
        """
        Reset controller internal state.

        Call this before starting a new simulation run to clear any accumulated
        integral and derivative memory from a previous run.
        """
        self._integral = 0.0
        self._previous_error = 0.0
        self._first_iteration = True
