import math


class ArmIK:
    """Solve this arm's five joints using positions in meters and angles in radians."""

    def __init__(
        self, shoulder_x, shoulder_z, upper, forearm, tool_length,
        upper_init, forearm_init, tool_init, limits,
    ):
        self.shoulder_x = shoulder_x
        self.shoulder_z = shoulder_z
        self.upper = upper
        self.forearm = forearm
        self.tool_length = tool_length
        self.upper_init = upper_init
        self.forearm_init = forearm_init
        self.tool_init = tool_init
        self.limits = limits

    def forward(self, angles):
        yaw, shoulder, elbow, wrist, roll = angles
        upper_angle = self.upper_init - shoulder
        forearm_angle = self.forearm_init - shoulder - elbow
        pitch = shoulder + elbow + wrist - self.tool_init
        reach = (
            self.shoulder_x + self.upper * math.cos(upper_angle)
            + self.forearm * math.cos(forearm_angle) + self.tool_length * math.cos(pitch)
        )
        z = (
            self.shoulder_z + self.upper * math.sin(upper_angle)
            + self.forearm * math.sin(forearm_angle) - self.tool_length * math.sin(pitch)
        )
        return (reach * math.cos(yaw), reach * math.sin(yaw), z), pitch, roll

    def solve(self, xyz, pitch, roll, *, lock_wrist=False):
        x, y, z = xyz
        yaw = math.atan2(y, x)

        reach = math.hypot(x, y) - self.shoulder_x
        height = z - self.shoulder_z
        forearm_length = self.forearm
        forearm_init = self.forearm_init
        if lock_wrist:
            # With the wrist joint fixed, the forearm and gripper rotate together.
            link_x = self.forearm * math.cos(forearm_init) + self.tool_length * math.cos(self.tool_init)
            link_z = self.forearm * math.sin(forearm_init) + self.tool_length * math.sin(self.tool_init)
            forearm_length = math.hypot(link_x, link_z)
            forearm_init = math.atan2(link_z, link_x)
        else:
            # Back up from the tip at the requested pitch to find the wrist.
            reach -= self.tool_length * math.cos(pitch)
            height += self.tool_length * math.sin(pitch)

        numerator = reach**2 + height**2 - self.upper**2 - forearm_length**2
        denominator = 2 * self.upper * forearm_length
        elbow_cos = numerator / denominator
        if not -1 < elbow_cos < 1:
            return None

        # Keep the elbow bending the same way as it does at the starting pose.
        init_bend = math.remainder(forearm_init - self.upper_init, 2 * math.pi)
        bend = math.copysign(math.acos(elbow_cos), init_bend)
        upper_angle = math.atan2(height, reach) - math.atan2(
            forearm_length * math.sin(bend), self.upper + forearm_length * math.cos(bend)
        )
        shoulder = self.upper_init - upper_angle
        elbow = init_bend - bend
        wrist = 0.0 if lock_wrist else pitch + self.tool_init - shoulder - elbow
        angles = (yaw, shoulder, elbow, wrist, roll)
        if any(angle < low or angle > high for angle, (low, high) in zip(angles, self.limits)):
            return None
        return angles
