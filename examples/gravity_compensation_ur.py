"""Run gravity compensation with a UR robot using crisp-py."""

import time
from crisp_py.robot import Robot
from crisp_py.robot_config import URConfig

# Initialize robot
robot = Robot(robot_config=URConfig())
robot.wait_until_ready()

print("Robot is at home position.")
print(robot.end_effector_pose)

# Switch to Cartesian impedance controller

robot.cartesian_controller_parameters_client.list_parameters()

params = [
    ("log.enabled", True),
    ("log.robot_state", True),
    ("log.control_values", True),
    ("task.k_pos_x", 0.0),
    ("task.k_pos_y", 0.0),
    ("task.k_pos_z", 0.0),
    ("task.k_rot_x", 0.0),
    ("task.k_rot_y", 0.0),
    ("task.k_rot_z", 0.0),
    ("use_gravity_compensation", True),
]


robot.controller_switcher_client.switch_controller("cartesian_impedance_controller")
robot.cartesian_controller_parameters_client.set_parameters(params)


max_time = 20.0  # seconds
start_time = time.time()
while time.time() - start_time < max_time:
    time.sleep(0.1)

print("Shutting down the robot.")

# print("Going back home.")
# robot.home()

robot.shutdown()

# Possible logs:
# log:
# enabled:
# type: bool
# default_value: false
# description: "If set so to true, log some debugging statements."
# robot_state:
# type: bool
# default_value: false
# description: "If set so to true, log the robot state like the joint state and end effector position."
# control_values:
# type: bool
# default_value: false
# description: "If set so to true, log the control values like error to target."
# limits:
# type: bool
# default_value: false
# description: "If set so to true, log the limits of each joint."
# controller_parameters:
# type: bool
# default_value: false
# description: "If set so to true, log the controller parameters like the stiffness, damping..."
# computed_torques:
# type: bool
# default_value: false
# description: "If set so to true, log the individual computed torques."
# dynamic_params:
# type: bool
# default_value: false
# description: "If set so to true, log the dynamic_params like the mass matrix, operational mass matrix..."
# timing:
# type: bool
# default_value: false
# description: "If true, the time required by the loop will be displayed."
