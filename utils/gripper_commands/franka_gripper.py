import os
import subprocess
import sys
import time
from typing import Optional, Sequence

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))   # tearing_ws/
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from utils.paths import FRANKA_ROS_WS  # noqa: E402


class FrankaGripperController:
    def __init__(
        self,
        workspace_path=FRANKA_ROS_WS,
        namespace="/NS_1",
        default_load_mass: Optional[float] = 0.2,
        default_load_center_of_mass: Optional[Sequence[float]] = None,
        default_load_inertia: Optional[Sequence[float]] = None,
        empty_load_mass: float = 0.0,
        empty_load_center_of_mass: Optional[Sequence[float]] = None,
        empty_load_inertia: Optional[Sequence[float]] = None,
    ):

        """
        Initializes the Franka Gripper Controller using Shell Commands.
        
        Args:
            workspace_path (str): Path to franka_ros2_ws
            namespace (str): The namespace of the robot (e.g. "/NS_1")
            default_load_mass (Optional[float]): Payload mass in kg applied after a
                successful grasp. Set to None to disable automatic payload updates.
            default_load_center_of_mass (Optional[Sequence[float]]): Default payload
                center of mass [x, y, z] in meters.
            default_load_inertia (Optional[Sequence[float]]): Default payload inertia
                matrix in column-major order.
            empty_load_mass (float): Payload mass in kg applied after a successful open.
            empty_load_center_of_mass (Optional[Sequence[float]]): Empty payload center
                of mass [x, y, z] in meters.
            empty_load_inertia (Optional[Sequence[float]]): Empty payload inertia
                matrix in column-major order.
        """
        self.ws_path = workspace_path
        self.setup_file = os.path.join(self.ws_path, "install/setup.bash")
        
        # Construct Action Names based on your 'ros2 action list'
        # We handle the trailing slash in namespace automatically
        ns = namespace.rstrip('/')
        self.move_action = f"{ns}/franka_gripper/move"     # For Opening
        self.grasp_action = f"{ns}/franka_gripper/grasp"   # For Closing/Grasping
        self.homing_action = f"{ns}/franka_gripper/homing" # For Calibration
        self.set_load_service = f"{ns}/service_server/set_load"
        
        # Action Types (Standard franka_msgs)
        self.move_type = "franka_msgs/action/Move"
        self.grasp_type = "franka_msgs/action/Grasp"
        self.homing_type = "franka_msgs/action/Homing"
        self.set_load_type = "franka_msgs/srv/SetLoad"

        self.default_load_mass = None if default_load_mass is None else float(default_load_mass)
        self.default_load_center_of_mass = self._normalize_vector(
            default_load_center_of_mass,
            expected_len=3,
            fallback=[0.0, 0.0, 0.0],
        )
        self.default_load_inertia = self._normalize_vector(
            default_load_inertia,
            expected_len=9,
            fallback=[0.0] * 9,
        )
        self.empty_load_mass = float(empty_load_mass)
        self.empty_load_center_of_mass = self._normalize_vector(
            empty_load_center_of_mass,
            expected_len=3,
            fallback=[0.0, 0.0, 0.0],
        )
        self.empty_load_inertia = self._normalize_vector(
            empty_load_inertia,
            expected_len=9,
            fallback=[0.0] * 9,
        )

    @staticmethod
    def _normalize_vector(
        values: Optional[Sequence[float]],
        *,
        expected_len: int,
        fallback: Sequence[float],
    ) -> list[float]:
        if values is None:
            values = fallback

        normalized = [float(v) for v in values]
        if len(normalized) != expected_len:
            raise ValueError(
                f"Expected {expected_len} values, got {len(normalized)}: {normalized}"
            )
        return normalized

    def _run_shell_command(self, command, success_message):
        print(f"[FrankaGripper] Executing: {command}")

        try:
            # executable='/bin/bash' is required for 'source' to work
            result = subprocess.run(
                command,
                shell=True,
                executable="/bin/bash",
                capture_output=True,
                text=True,
            )

            if result.returncode != 0:
                print("[FrankaGripper] Error executing command:")
                if result.stderr:
                    print(result.stderr)
                elif result.stdout:
                    print(result.stdout)
                return False

            stdout = (result.stdout or "").strip()
            if "success: false" in stdout.lower():
                print(f"[FrankaGripper] {success_message} reported failure:")
                if stdout:
                    print(stdout)
                if result.stderr:
                    print(result.stderr)
                return False

            print(f"[FrankaGripper] {success_message}")
            return True

        except Exception as e:
            print(f"[FrankaGripper] Exception occurred: {e}")
            return False

    def _send_action_goal(self, action_name, action_type, goal_args):
        """
        Internal function to construct the shell command for 'ros2 action send_goal'.
        """
        # Construct the full bash command
        # Syntax: ros2 action send_goal <action_name> <action_type> "<yaml_data>"
        command = (
            f"source {self.setup_file} && "
            f"ros2 action send_goal {action_name} {action_type} \"{goal_args}\""
        )

        return self._run_shell_command(command, "Action sent successfully.")

    def _resolve_load_request(
        self,
        *,
        mass: Optional[float],
        center_of_mass: Optional[Sequence[float]],
        load_inertia: Optional[Sequence[float]],
        fallback_mass: Optional[float],
        fallback_center_of_mass: Sequence[float],
        fallback_load_inertia: Sequence[float],
    ):
        resolved_mass = fallback_mass if mass is None else float(mass)
        if resolved_mass is None:
            return None

        resolved_center_of_mass = self._normalize_vector(
            center_of_mass,
            expected_len=3,
            fallback=fallback_center_of_mass,
        )
        resolved_load_inertia = self._normalize_vector(
            load_inertia,
            expected_len=9,
            fallback=fallback_load_inertia,
        )
        return resolved_mass, resolved_center_of_mass, resolved_load_inertia

    def set_load(
        self,
        mass: float,
        center_of_mass: Optional[Sequence[float]] = None,
        load_inertia: Optional[Sequence[float]] = None,
    ):
        """
        Updates the Franka payload compensation via the SetLoad service.
        """
        center_of_mass = self._normalize_vector(
            center_of_mass,
            expected_len=3,
            fallback=[0.0, 0.0, 0.0],
        )
        load_inertia = self._normalize_vector(
            load_inertia,
            expected_len=9,
            fallback=[0.0] * 9,
        )

        args = (
            f"{{mass: {float(mass)}, "
            f"center_of_mass: {center_of_mass}, "
            f"load_inertia: {load_inertia}}}"
        )
        command = (
            f"source {self.setup_file} && "
            f"ros2 service call {self.set_load_service} {self.set_load_type} \"{args}\""
        )

        print(
            f"[FrankaGripper] Updating load compensation: "
            f"mass={float(mass)} kg, center_of_mass={center_of_mass}"
        )
        return self._run_shell_command(command, "Load compensation updated.")

    def open_gripper(
        self,
        width=0.08,
        speed=0.1,
        reset_load: bool = True,
        load_mass: Optional[float] = None,
        load_center_of_mass: Optional[Sequence[float]] = None,
        load_inertia: Optional[Sequence[float]] = None,
    ):
        """
        Opens the gripper using the 'Move' action.
        """
        print(f"Opening Gripper (width={width}, speed={speed})...")
        # Construct YAML for Move action
        args = f"{{width: {width}, speed: {speed}}}"
        success = self._send_action_goal(self.move_action, self.move_type, args)
        if not success or not reset_load:
            return success

        resolved_load = self._resolve_load_request(
            mass=load_mass,
            center_of_mass=load_center_of_mass,
            load_inertia=load_inertia,
            fallback_mass=self.empty_load_mass,
            fallback_center_of_mass=self.empty_load_center_of_mass,
            fallback_load_inertia=self.empty_load_inertia,
        )
        if resolved_load is None:
            return True

        return self.set_load(*resolved_load)

    def close_gripper(
        self,
        width=0.04,
        speed=0.1,
        force=60.0,
        epsilon_inner=0.05,
        epsilon_outer=0.05,
        apply_load: bool = True,
        load_mass: Optional[float] = None,
        load_center_of_mass: Optional[Sequence[float]] = None,
        load_inertia: Optional[Sequence[float]] = None,
    ):
        """
        Closes/Grasps using the 'Grasp' action.
        Requires epsilon (tolerance) for inner/outer grasp.
        """
        print(f"Closing Gripper (width={width}, force={force})...")
        # Construct YAML for Grasp action (Note the nested epsilon object)
        args = (
            f"{{width: {width}, "
            f"speed: {speed}, "
            f"force: {force}, "
            f"epsilon: {{inner: {epsilon_inner}, outer: {epsilon_outer}}}}}"
        )
        success = self._send_action_goal(self.grasp_action, self.grasp_type, args)
        if not success or not apply_load:
            return success

        resolved_load = self._resolve_load_request(
            mass=load_mass,
            center_of_mass=load_center_of_mass,
            load_inertia=load_inertia,
            fallback_mass=self.default_load_mass,
            fallback_center_of_mass=self.default_load_center_of_mass,
            fallback_load_inertia=self.default_load_inertia,
        )
        if resolved_load is None:
            return True

        return self.set_load(*resolved_load)

    def homing_gripper(self):
        """
        Performs homing (calibration).
        """
        print("Homing Gripper...")
        # Homing usually takes an empty goal
        args = "{}"
        return self._send_action_goal(self.homing_action, self.homing_type, args)

# --- Usage Example ---
if __name__ == "__main__":
    # 1. Point to your Franka Workspace
    WS_PATH = FRANKA_ROS_WS
    
    # 2. Initialize (Make sure namespace matches your 'ros2 action list' output)
    franka = FrankaGripperController(workspace_path=WS_PATH, namespace="/NS_1")
    
    # --- TEST SEQUENCE ---
    
    #1. Homing (Good practice to do once at start)
    franka.homing_gripper()
    # time.sleep(2) # Homing takes time
    
    
    # 2. Open Gripper
    # franka.open_gripper(width=0.08)
    # time.sleep(2)
    
    # 3. Close Gripper (Grasp)
    franka.close_gripper(width=0.04, force=40.0)
    time.sleep(2)
    
