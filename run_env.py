import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.patches import Polygon, Circle
from robot import Robot
from environment import Environment

ROBOT_RADIUS = 0.3
dt = 0.05

env = Environment(
    width=10.0,
    height=10.0,
    obstacles=[(6.0, 5.0, 1.0), (4.0, 2.0, 0.8), (7.0, 8.0, 1.2)],
)

robot = Robot(x=1.0, y=3.4, theta=0.0)
v, omega = 1.0, 0.3   # drive straight, no turning
collided = False

# Robot body: a triangle pointing along its heading
body = np.array([[0.3, 0.0], [-0.2, 0.15], [-0.2, -0.15]])


def body_points():
    c, s = np.cos(robot.theta), np.sin(robot.theta)
    rotation = np.array([[c, -s], [s, c]])
    return body @ rotation.T + np.array([robot.x, robot.y])


fig, ax = plt.subplots()
ax.set_xlim(0, env.width)
ax.set_ylim(0, env.height)
ax.set_aspect("equal")
ax.grid(True)
ax.set_title("Robot in a room with obstacles")

# draw the obstacles
for cx, cy, r in env.obstacles:
    ax.add_patch(Circle((cx, cy), r, color="gray"))

trail, = ax.plot([], [], "b-", linewidth=1)
triangle = Polygon(body_points(), closed=True, color="red")
ax.add_patch(triangle)
# thin circle showing the robot's collision size
safety = Circle((robot.x, robot.y), ROBOT_RADIUS, fill=False, color="red", linestyle="--")
ax.add_patch(safety)
xs, ys = [robot.x], [robot.y]


def init():
    return trail, triangle, safety


def update(frame):
    global collided
    if not collided:
        old = (robot.x, robot.y, robot.theta)
        robot.step(v, omega, dt)
        if env.is_collision(robot.x, robot.y, ROBOT_RADIUS):
            robot.x, robot.y, robot.theta = old   # undo the bad move
            collided = True
            ax.set_title("COLLISION! Robot stopped.", color="red")
        xs.append(robot.x)
        ys.append(robot.y)
        trail.set_data(xs, ys)
        triangle.set_xy(body_points())
        safety.center = (robot.x, robot.y)
    return trail, triangle, safety


anim = FuncAnimation(fig, update, frames=200, init_func=init,
                     interval=dt * 1000, repeat=False, blit=False)
plt.show()