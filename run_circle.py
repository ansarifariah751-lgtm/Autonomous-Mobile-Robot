import matplotlib.pyplot as plt
from robot import Robot

robot = Robot(x=0.0, y=0.0, theta=0.0)

v = 1.0        # 1 m/s forward
omega = -0.5    # 0.5 rad/s turning
dt = 0.1       # time step: 0.1 second
steps = 200    # total 20 seconds

xs, ys = [robot.x], [robot.y]

for _ in range(steps):
    robot.step(v, omega, dt)
    xs.append(robot.x)
    ys.append(robot.y)

plt.plot(xs, ys, label="path")
plt.scatter(xs[0], ys[0], c="green", label="start")
plt.scatter(xs[-1], ys[-1], c="red", label="end")
plt.axis("equal")
plt.grid(True)
plt.legend()
plt.title(f"Robot driving with v={v}, omega={omega}")
plt.show()