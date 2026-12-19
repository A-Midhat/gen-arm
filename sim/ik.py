import math

import numpy as np
import mujoco as mj

from pi.arm_ik import ArmIK

ACTUATORS = ("base yaw", "shoulder pitch", "elbow pitch", "wrist pitch", "wrist roll")


class GenArmIK(ArmIK):
    def __init__(self, model):
        pose = mj.MjData(model)
        mj.mj_forward(model, pose)

        # xanchor -> (world-frame) Cartesian coordinates of the joints
        # (njnt, 3) & each row is [x,y,z]
        shoulder = pose.joint("shoulder_pitch").xanchor
        elbow = pose.joint("elbow_pitch").xanchor
        wrist = pose.joint("wrist_pitch").xanchor

        super().__init__(
            shoulder_x=shoulder[0],
            shoulder_z=shoulder[2],
            upper=np.linalg.norm(elbow - shoulder),
            forearm=np.linalg.norm(wrist - elbow),
            tool_length=pose.site("tool_center").xpos[0] - wrist[0],
            upper_init=math.atan2(elbow[2] - shoulder[2], elbow[0] - shoulder[0]),
            forearm_init=0.0,
            tool_init=0.0,
            limits=np.array([model.actuator(name).ctrlrange for name in ACTUATORS]),
        )

    def solve(self, xyz, pitch, roll):
        angles = super().solve(xyz, pitch, roll)
        return None if angles is None else np.array(angles)

