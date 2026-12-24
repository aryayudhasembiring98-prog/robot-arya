class PID:
    def __init__(self, kp, ki, kd, limit):
        self.kp, self.ki, self.kd, self.limit = kp, ki, kd, limit
        self.integral = 0.0
        self.prev_error = None

    def update(self, setpoint, measured, dt):
        if dt <= 0:
            raise ValueError("dt harus positif")
        error = setpoint - measured
        d = 0.0 if self.prev_error is None else (error - self.prev_error) / dt
        self.prev_error = error
        integral = self.integral + error * dt
        out = self.kp * error + self.ki * integral + self.kd * d
        # Anti-windup: integrator tidak bertambah saat keluaran jenuh ke arah error
        if not (abs(out) > self.limit and out * error > 0):
            self.integral = integral
        else:
            out = self.kp * error + self.ki * self.integral + self.kd * d
        return max(-self.limit, min(self.limit, out))
