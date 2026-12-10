import numpy as np


class Lidar:
    """Simulated 2D LiDAR. Casts rays from the robot and measures distances."""

    def __init__(self, num_beams=36, max_range=5.0, fov=2 * np.pi):
        self.num_beams = num_beams
        self.max_range = max_range
        self.fov = fov
        # beam angles relative to the robot's heading (0 = straight ahead)
        if abs(fov - 2 * np.pi) < 1e-9:
            self.rel_angles = np.linspace(-np.pi, np.pi, num_beams, endpoint=False)
        else:
            self.rel_angles = np.linspace(-fov / 2, fov / 2, num_beams)

    def scan(self, robot, env):
        """Return an array of distances, one per beam (max_range if nothing hit)."""
        ranges = np.full(self.num_beams, self.max_range)
        for i, rel in enumerate(self.rel_angles):
            angle = robot.theta + rel
            dx, dy = np.cos(angle), np.sin(angle)   # unit direction of the beam
            best = self.max_range

            # room walls (robot is inside, so the nearest wall in this direction)
            for t in self._wall_distances(robot.x, robot.y, dx, dy, env):
                best = min(best, t)

            # circular obstacles
            for cx, cy, r in env.obstacles:
                t = self._circle_distance(robot.x, robot.y, dx, dy, cx, cy, r)
                if t is not None:
                    best = min(best, t)

            ranges[i] = best
        return ranges

    def beam_endpoints(self, robot, ranges):
        """World (x, y) of where each beam ends. Used for drawing."""
        angles = robot.theta + self.rel_angles
        ex = robot.x + ranges * np.cos(angles)
        ey = robot.y + ranges * np.sin(angles)
        return np.column_stack([ex, ey])

    @staticmethod
    def _wall_distances(x, y, dx, dy, env):
        ts = []
        if dx > 1e-12:
            ts.append((env.width - x) / dx)
        elif dx < -1e-12:
            ts.append((0.0 - x) / dx)
        if dy > 1e-12:
            ts.append((env.height - y) / dy)
        elif dy < -1e-12:
            ts.append((0.0 - y) / dy)
        return ts

    @staticmethod
    def _circle_distance(x, y, dx, dy, cx, cy, r):
        """Distance along the ray to the circle, or None if the ray misses it."""
        fx, fy = x - cx, y - cy
        b = dx * fx + dy * fy
        c = fx * fx + fy * fy - r * r
        disc = b * b - c
        if disc < 0:
            return None          # ray misses the circle
        t = -b - np.sqrt(disc)   # nearer of the two intersections
        return t if t >= 0 else None