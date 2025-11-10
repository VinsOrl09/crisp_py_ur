"""Apply a small force and draw a circle with a UR robot using the Cartesian controller."""

import numpy as np
from crisp_py.robot import Robot, Pose
from crisp_py.robot_config import URConfig
from scipy.spatial.transform import Rotation
import matplotlib.pyplot as plt
import yaml
from datetime import datetime

# Initialize robot
robot = Robot(robot_config=URConfig())
robot.wait_until_ready()
print("Robot is at home position.")
print(robot.end_effector_pose)

# Switch to Cartesian impedance controller
robot.controller_switcher_client.switch_controller("cartesian_impedance_controller")

params = [
    ("log.enabled", True),
    ("log.robot_state", True),
    ("log.control_values", True),
    ("task.k_pos_x", 1300.0),
    ("task.k_pos_y", 1300.0),
    ("task.k_pos_z", 1300.0),
    ("task.k_rot_x", 70.0),
    ("task.k_rot_y", 70.0),
    ("task.k_rot_z", 70.0),
    ("use_gravity_compensation", False),
]

# Save parameters to YAML file

param_names, _ = zip(*params)
robot.cartesian_controller_parameters_client.get_parameters(param_names)
robot.cartesian_controller_parameters_client.set_parameters(params)

# Circle parameters
radius = 0.2  # meters
center = np.array([0.5, 0.0, 0.3])
ctrl_freq = 50.0
sin_freq = 0.25  # rotations per second
sin_freq_y = 0.125
max_time = 10.0

# Move to starting pose on the circle
starting_pose = Pose(
    position=np.array(center)
    + np.array([radius * np.cos(0.0), radius * np.sin(0.0), 0]),
    orientation=Rotation.from_euler("xyz", [-180, 0, -180], degrees=True),
)

ee_poses = []
target_poses = []
ts = []

# robot.move_to(
#     pose=Pose(
#         center, orientation=Rotation.from_euler("xyz", [-180, 0, -180], degrees=True)
#     ),
#     speed=0.15,
# )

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
    ee_poses.append(robot.end_effector_pose.copy())
    target_poses.append(robot._target_pose.copy())
    ts.append(t)
    t += 1.0 / ctrl_freq

while t < max_time + 1.0:
    # Just wait a bit for the end effector to settle
    rate.sleep()
    ee_poses.append(robot.end_effector_pose.copy())
    target_poses.append(robot._target_pose.copy())
    ts.append(t)
    t += 1.0 / ctrl_freq

print("Done drawing a circle!")

# %%
y_t = [target_pose_sample.position[1] for target_pose_sample in target_poses]
x_t = [target_pose_sample.position[0] for target_pose_sample in target_poses]
# print(f"target y:{y_t}")

# %%
# === Normal params ===
y_ee = [ee_pose.position[1] for ee_pose in ee_poses]
x_ee = [ee_pose.position[0] for ee_pose in ee_poses]

# %%
fig, ax = plt.subplots(1, 2, figsize=(10, 5))
ax[0].plot(y_ee, x_ee, label="current")
ax[0].plot(y_t, x_t, label="target", linestyle="--")
ax[0].set_xlabel("$y$")
ax[0].set_ylabel("$x$")
ax[0].legend()

ax[1].plot(ts, x_ee, label="current")
ax[1].plot(ts, x_t, label="target", linestyle="--")
ax[1].set_xlabel("$t$")
ax[1].legend()

for a in ax:
    a.grid()

fig.tight_layout()
plt.show()

print("Going back home.")
# robot.home()
robot.shutdown()
