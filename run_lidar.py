import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.collections import LineCollection
from matplotlib.patches import Polygon, Circle
from robot import Robot
from environment import Environment
from lidar import Lidar

ROBOT_RADIUS = 0.3
dt = 0.05

env = Environment(
    width=10.0,
    height=10.0,
    obstacles=[(6.0, 5.0, 1.0), (4.0, 2.0, 0.8), (7.0, 8.0, 1.2)],
)
robot = Robot(x=1.0, y=5.0, theta=0.0)
lidar = Lidar(num_beams=36, max_range=5.0)

v, omega = 0.8, 0.0
collided = False

body = np.array([[0.3, 0.0], [-0.2, 0.15], [-0.2, -0.15]])


def body_points():
    c, s = np.cos(robot.theta), np.sin(robot.theta)
    rotation = np.array([[c, -s], [s, c]])
    return body @ rotation.T + np.array([robot.x, robot.y])


def beam_segments(ranges):
    ends = lidar.beam_endpoints(robot, ranges)
    return [[(robot.x, robot.y), tuple(e)] for e in ends]


def hit_points(ranges):
    ends = lidar.beam_endpoints(robot, ranges)
    hits = ends[ranges < lidar.max_range - 1e-9]
    return hits if len(hits) > 0 else np.empty((0, 2))


fig, ax = plt.subplots()
ax.set_xlim(0, env.width)
ax.set_ylim(0, env.height)
ax.set_aspect("equal")
ax.grid(True)

for cx, cy, r in env.obstacles:
    ax.add_patch(Circle((cx, cy), r, color="gray"))

ranges = lidar.scan(robot, env)
beams = LineCollection(beam_segments(ranges), colors="green", linewidths=0.6)
ax.add_collection(beams)
hits = ax.scatter(*hit_points(ranges).T, c="orange", s=15, zorder=3)
triangle = Polygon(body_points(), closed=True, color="red", zorder=4)
ax.add_patch(triangle)
ax.set_title(f"Closest obstacle: {ranges.min():.2f} m")


def init():
    return beams, hits, triangle


def update(frame):
    global collided
    if not collided:
        old = (robot.x, robot.y, robot.theta)
        robot.step(v, omega, dt)
        if env.is_collision(robot.x, robot.y, ROBOT_RADIUS):
            robot.x, robot.y, robot.theta = old
            collided = True
        rng = lidar.scan(robot, env)
        beams.set_segments(beam_segments(rng))
        hits.set_offsets(hit_points(rng))
        triangle.set_xy(body_points())
        if collided:
            ax.set_title("COLLISION! Robot stopped.", color="red")
        else:
            ax.set_title(f"Closest obstacle: {rng.min():.2f} m")
    return beams, hits, triangle


anim = FuncAnimation(fig, update, frames=250, init_func=init,
                     interval=dt * 1000, repeat=False, blit=False)
plt.show()