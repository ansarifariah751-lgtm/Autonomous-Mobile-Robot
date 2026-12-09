import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.patches import Polygon
from robot import Robot

robot = Robot(x=0.0, y=0.0, theta=0.0)
dt = 0.05  # 50 ms per step

# Motion script: (v, omega, duration in seconds)
script = [
    (1.0, 0.0, 4.0),            # drive straight 4 m
    (0.0, 2 * np.pi / 3, 1.0),  # turn in place: 2pi/3 rad/s for 1 s = 120 degrees
] * 3                           # repeat 3 times = a triangle

# Expand the script into one (v, omega) command per time step
commands = []
for v, omega, duration in script:
    commands += [(v, omega)] * int(round(duration / dt))

# Robot body: a triangle pointing along its heading
body = np.array([[0.3, 0.0], [-0.2, 0.15], [-0.2, -0.15]])


def body_points():
    c, s = np.cos(robot.theta), np.sin(robot.theta)
    rotation = np.array([[c, -s], [s, c]])
    return body @ rotation.T + np.array([robot.x, robot.y])


fig, ax = plt.subplots()
ax.set_xlim(-1, 5)
ax.set_ylim(-1, 5)
ax.set_aspect("equal")
ax.grid(True)
ax.set_title("Robot driving a triangle")

trail, = ax.plot([], [], "b-", linewidth=1)
triangle = Polygon(body_points(), closed=True, color="red")
ax.add_patch(triangle)
xs, ys = [robot.x], [robot.y]


def init():
    # Only returns the drawn objects. It does NOT move the robot.
    return trail, triangle


def update(frame):
    v, omega = commands[frame]
    robot.step(v, omega, dt)
    xs.append(robot.x)
    ys.append(robot.y)
    trail.set_data(xs, ys)
    triangle.set_xy(body_points())
    return trail, triangle


anim = FuncAnimation(fig, update, frames=len(commands), init_func=init,
                     interval=dt * 1000, repeat=False, blit=False)
plt.show()