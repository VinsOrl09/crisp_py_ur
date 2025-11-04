"""Apply a small force and draw a circle with a UR robot using the Cartesian controller."""

import numpy as np
from crisp_py.robot import Robot, Pose
from crisp_py.robot_config import URConfig

# Initialize robot
robot = Robot(robot_config=URConfig())
robot.wait_until_ready()

print("Robot is at home position.")
print(robot.end_effector_pose)

# Switch to Cartesian impedance controller
robot.controller_switcher_client.switch_controller("joint_trajectory_controller")

# Circle parameters
radius = 0.1  # meters
center = [0.5, 0.0, 0.3]
ctrl_freq = 50.0
sin_freq = 0.25  # rotations per second
max_time = 10.0

# Move to starting pose on the circle
starting_pose = Pose(
    orientation=robot.end_effector_pose.orientation,
    position=np.array(center) + np.array([radius, 0.0, 0.0]),
)
robot.move_to(pose=starting_pose, speed=0.15)

# Draw a circle by publishing target poses
print("Starting to draw a circle...")
t = 0.0
target_pose = robot.end_effector_pose.copy()
rate = robot.node.create_rate(ctrl_freq)

while t < max_time:
    x = radius * np.cos(2 * np.pi * sin_freq * t) + center[0]
    y = radius * np.sin(2 * np.pi * sin_freq * t) + center[1]
    z = center[2]
    target_pose.position = np.array([x, y, z])

    robot.set_target(pose=target_pose)
    rate.sleep()
    t += 1.0 / ctrl_freq

print("Done drawing a circle!")

print("Going back home.")
robot.home()
robot.shutdown()
