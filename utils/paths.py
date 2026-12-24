"""Every file and folder location used by the scripts. Change a path here, nowhere else."""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))      # tearing_ws/
CONFIG_DIR = os.path.join(ROOT, "config")
URDF_DIR = os.path.join(ROOT, "urdf")

# robot models used for the checks before a move
FRANKA_URDF = os.path.join(URDF_DIR, "fr3.urdf")
HEAL_URDF = os.path.join(URDF_DIR, "heal.urdf")

# calibrations
CAM2_TO_FRANKA = os.path.join(CONFIG_DIR, "cam2_to_franka.yml")
CAM2_TO_HEAL = os.path.join(CONFIG_DIR, "cam2_to_heal.yml")
FRANKA_TO_HEAL = os.path.join(CONFIG_DIR, "franka_to_heal.yml")

# built ROS 2 workspaces with the robot drivers and gripper messages (the only things outside this folder)
FRANKA_ROS_WS = os.environ.get("FRANKA_ROS_WS", "/home/iitgn-robotics/Debojit_WS/franka_ros2_ws")
ADDVERB_ROS_WS = os.environ.get("ADDVERB_ROS_WS", "/home/iitgn-robotics/Debojit_WS/addverb_ws")

HEAL_GRIPPER_MODULE = os.path.join(ROOT, "utils", "gripper_commands", "heal_dynamixel_gripper.py")
