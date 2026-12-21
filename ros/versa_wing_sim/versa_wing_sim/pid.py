# """A simple PID controller"""
class PIDController:
    def __init__(self, Kp, Ki, Kd, Max_out, Min_out):
        self.KP = Kp
        self.KI = Ki
        self.KD = Kd
        self.MAX = Max_out
        self.MIN = Min_out
        self.reset()

    def update(self, error, dt):
        self.Int_error += (error * dt)
        p = self.KP * error
        i = self.KI * self.Int_error
        if self.Pre_error is None:
            d = 0
        else:
            d = self.KD * (error - self.Pre_error) / dt

        Command = p + i + d

        Command = min(max(Command, self.MIN), self.MAX)
        self.Pre_error = error

        return Command

    def reset(self):
        self.Int_error = 0
        self.Pre_error = None
