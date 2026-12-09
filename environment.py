import numpy as np


class Environment:
    """A rectangular room with circular obstacles."""

    def __init__(self, width=10.0, height=10.0, obstacles=None):
        self.width = width
        self.height = height
        # each obstacle is (centre_x, centre_y, radius)
        self.obstacles = obstacles if obstacles is not None else []

    def is_collision(self, x, y, robot_radius=0.3):
        """True if a robot of this radius at (x, y) hits a wall or obstacle."""
        # walls: robot body must stay fully inside the room
        if (x - robot_radius < 0 or x + robot_radius > self.width or
                y - robot_radius < 0 or y + robot_radius > self.height):
            return True
        # obstacles: distance between centres must be bigger than both radii added
        for cx, cy, r in self.obstacles:
            if np.hypot(x - cx, y - cy) < r + robot_radius:
                return True
        return False