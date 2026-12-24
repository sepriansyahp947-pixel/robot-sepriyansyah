
class PIDController:
    def __init__(self, kp, ki, kd, integral_limit=10.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.integral_limit = integral_limit

        self.integral = 0.0
        self.previous_error = 0.0

    def compute(self, setpoint, actual, dt):
        if dt <= 0:
            raise ValueError("dt harus lebih besar dari 0")

        error = setpoint - actual
        self.integral += error * dt

        # Anti-Windup
        if self.integral_limit is not None:
            self.integral = max(
                -self.integral_limit,
                min(self.integral, self.integral_limit)
            )

        derivative = (
            error - self.previous_error
        ) / dt

        output = (
            self.kp * error
            + self.ki * self.integral
            + self.kd * derivative
        )

        self.previous_error = error
        return output


if __name__ == "__main__":
    pid = PIDController(2.0, 0.5, 0.1)

    setpoint = 100
    actual = 80
    dt = 0.1

    output = pid.compute(setpoint, actual, dt)

    print("=== PID CONTROLLER ROBOT ===")
    print("Kp         :", pid.kp)
    print("Ki         :", pid.ki)
    print("Kd         :", pid.kd)
    print("Setpoint   :", setpoint)
    print("Actual     :", actual)
    print("Error      :", setpoint - actual)
    print("Integral   :", pid.integral)
    print("PID Output :", output)
