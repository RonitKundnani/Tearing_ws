"""Settings of the two arms (topics, frames, joint limits, safety limits)."""
import numpy as np

from utils import heal_common as H

FRANKA = dict(
    name="Franka", base="fr3_link0", tip="fr3_hand_tcp",
    js="/NS_1/franka/joint_states", cmd="/NS_1/joint_velocity_controller/commands",
    desc="/NS_1/robot_description", joints=[f"fr3_joint{i}" for i in range(1, 8)],
    limits={"fr3_joint1": (-2.9007, 2.9007), "fr3_joint2": (-1.8361, 1.8361), "fr3_joint3": (-2.9007, 2.9007),
            "fr3_joint4": (-3.0770, -0.1169), "fr3_joint5": (-2.8763, 2.8763), "fr3_joint6": (0.4398, 4.6216),
            "fr3_joint7": (-3.0508, 3.0508)},
    shoulder=np.array([0.0, 0.0, 0.333]), max_reach=0.78, min_z=0.05,
    track_min=0.01, track_lag_s=0.25, sing_stop=0.01, adaptive=False, damping=0.05,
)
HEAL = dict(
    name="HEAL", base=H.BASE_LINK, tip=H.TIP_LINK, js=H.JOINT_STATE_TOPIC, cmd=H.CMD_TOPIC,
    desc=H.DESC_TOPIC, joints=H.JOINT_NAMES, limits=H.JOINT_LIMITS,
    shoulder=H.SHOULDER, max_reach=H.MAX_REACH, min_z=H.MIN_Z,
    track_min=H.MAX_TRACK_ERR, track_lag_s=H.TRACK_LAG_S, sing_stop=H.SING_STOP, adaptive=True, damping=H.LAMBDA_MAX,
)
