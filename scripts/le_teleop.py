from lerobot.envs.configs import HubEnvConfig
from lerobot.robots.sim_robot import SimRobot, SimRobotConfig

from scripts.le_ctrl import GenArmGamepad, GenArmGamepadConfig

from time import sleep 

import mujoco as mj

from sim.env import JOINT_FIELDS 
from sim.ik import GenArmIK

scene = HubEnvConfig(
    hub_path="./sim",
    trust_remote_code=True,
    make_env_kwargs={"model_path": "assets/custom_arm_preview/arm.xml"})

robot = SimRobot(SimRobotConfig(env=scene))
pad = GenArmGamepad(GenArmGamepadConfig())

try:
    robot.connect()
    pad.connect()

    action = dict.fromkeys(robot.action_features, 0.0)
    grip = "gripper_left.pos"

    model = mj.MjModel.from_xml_path(scene.make_env_kwargs["model_path"])
    ik = GenArmIK(model)

    # FK to know where the fingers started
    home = mj.MjData(model)
    mj.mj_forward(model, home)
    x, y, home_z = home.site("tool_center").xpos
    z_goal = home_z

    for tick in range(250):
        request = pad.get_action()

        # Full stick requests 1 mm per update. Try 15 mm either way.
        next_z = z_goal + 0.001 * request["delta_z"]
        next_z = max(home_z - 0.015, min(home_z + 0.015, next_z))

        # X and Y stay fixed.
        angles = ik.solve([x, y, next_z], pitch=0.0, roll=0.0)
        if angles is not None:
            z_goal = next_z
            # Pair each of the first five joint names with its IK angle.
            for name, angle in zip(JOINT_FIELDS[:5], angles):
                action[name] = float(angle)

        # A & B (c/o)
        grip_delta = (request["gripper"] - 1) * 0.01
        action[grip] = max(-0.20, min(0.22, action[grip] + grip_delta))

        robot.send_action(action)

        if tick % 25 == 0:
            print("Requested Z offset (mm):",round((z_goal - home_z)* 1000, 1))

        sleep(0.02)
finally:
    pad.disconnect()
    robot.disconnect()