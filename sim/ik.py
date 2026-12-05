import math 
import numpy as np
import mujoco as mj

ACTUATORS = ("base yaw", "shoulder pitch", "elbow pitch", "wrist pitch", "wrist roll")

class GenArmIK:
    def __init__(self, model):
        pose = mj.MjData(model)
        mj.mj_forward(model, pose)

        # xanchor -> (world-frame) Cartesian coordinates of the joints
        # (njnt, 3) & each row is [x,y,z]
        shoulder = pose.joint("shoulder_pitch").xanchor
        elbow = pose.joint("elbow_pitch").xanchor
        wrist = pose.joint("wrist_pitch").xanchor

        self.shoulder_x = shoulder[0]
        self.shoulder_z = shoulder[2]
        # links' lengths
        self.upper = np.linalg.norm(elbow - shoulder)
        self.forearm = np.linalg.norm(wrist - elbow)
        # At ini the upper arm already leans at an angle.
        self.upper_init = math.atan2(elbow[2] - shoulder[2], elbow[0] - shoulder[0])
        # gripper's length
        self.tool_length = pose.site("tool_center").xpos[0] - wrist[0]
        
        self.limits = np.array([model.actuator(name).ctrlrange for name in ACTUATORS])

    def solve(self, xyz, pitch, roll):
        x, y, z = xyz 
        yaw = math.atan2(y, x)

        # we have the fingertips where should be and how they're tilted
        # Work backward along the gripper to find where the wrist should be
        # Measure that wrist point relative to the shoulder
        wrist_x = math.hypot(x, y) - self.tool_length * math.cos(pitch) - self.shoulder_x
        wrist_z = z + self.tool_length * math.sin(pitch) - self.shoulder_z 

        # The upper arm, forearm, and shoulder-to-wrist distance form a triangle.
        # This formula gets the elbow bend from the triangle's three sides.
        numerator = wrist_x**2 + wrist_z**2 - self.upper**2 - self.forearm**2
        denominator = 2 * self.upper * self.forearm
        elbow_cos = numerator / denominator
        if not -1 < elbow_cos < 1:
            # No usable tri was found
            return None

        bend = -math.acos(elbow_cos)
        upper_angle = math.atan2(wrist_z, wrist_x) - math.atan2(self.forearm * math.sin(bend), self.upper + self.forearm * math.cos(bend))

        # coverting tri angles into jnt angles measured from home (init)
        shoulder = self.upper_init - upper_angle 
        elbow = -self.upper_init - bend 

        wrist = pitch - shoulder - elbow 
        angles = np.array([yaw, shoulder, elbow, wrist, roll])

        if np.any(angles < self.limits[:, 0]) or np.any(angles > self.limits[:, 1]):
            return None

        return angles # all in rad
    



