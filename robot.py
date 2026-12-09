import numpy as np


class Robot:
    """A 2D differential-drive robot. State = (x, y, theta)."""

    def __init__(self, x=0.0, y=0.0, theta=0.0):
        self.x = x          # position in metres
        self.y = y
        self.theta = theta  # heading in radians (0 = facing right/east)

    def step(self, v, omega, dt):
        """Move for a small time dt.
        v     = forward speed (m/s)
        omega = turning speed (rad/s), positive = turn left
        """
        self.x += v * np.cos(self.theta) * dt
        self.y += v * np.sin(self.theta) * dt
        self.theta += omega * dt
        # keep theta between -pi and +pi
        self.theta = (self.theta + np.pi) % (2 * np.pi) - np.pi