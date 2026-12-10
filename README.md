# Autonomous Mobile Robot: Obstacle Detection and Navigation

A 2D differential-drive robot simulator built from scratch in Python.
The goal is a robot that detects obstacles with simulated LiDAR and
navigates to a target location without human control.

## Progress

- [x] Stage 1: Robot kinematics, animated motion, obstacle environment, collision detection
- [x] Stage 2: Simulated LiDAR sensor
- [ ] Stage 3: Obstacle avoidance
- [ ] Stage 4: Goal-based navigation and path planning
- [ ] Stage 5: Evaluation (success rate, collisions, path length, time)
- [ ] Stage 6: ROS 2 integration

## Setup

    python -m venv venv
    venv\Scripts\activate
    pip install -r requirements.txt

## Run

    python run_circle.py     # drive in a circle
    python run_square.py     # animated square path
    python run_triangle.py   # animated triangle path
    python run_env.py        # robot in a room with obstacles and collision detection

## Robot model

State is (x, y, theta). Each time step dt:

    x     += v * cos(theta) * dt
    y     += v * sin(theta) * dt
    theta += omega * dt

where v is forward speed and omega is turning speed.