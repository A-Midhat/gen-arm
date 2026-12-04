from lerobot.envs.configs import HubEnvConfig
from lerobot.robots.sim_robot import SimRobot, SimRobotConfig

from scripts.le_ctrl import GenArmGamepad, GenArmGamepadConfig

from time import sleep 

scene = HubEnvConfig(
    hub_path="./sim",
    trust_remote_code=True,
    make_env_kwargs={"model_path": "assets/custom_arm_preview/arm.xml"}
)

robot = SimRobot(SimRobotConfig(env=scene))
pad = GenArmGamepad(GenArmGamepadConfig())

try:
    robot.connect()
    pad.connect()

    action = dict.fromkeys(robot.action_features, 0.0)
    grip = "gripper_left.pos"

    for button_name in ("A to close", "B to open"):
        input(f"Press Enter, then hold {button_name}.")

        for _ in range(69):
            button = pad.get_action()["gripper"]
            # 0, 1, 2 -> -1, 0, +1 <close, hold, open>
            delta = (button - 1) * 0.01
            action[grip] = max(-0.2, min(0.22, action[grip] + delta))

            robot.send_action(action)
            sleep(0.02)

        print("Target:", action[grip])
        print("Measured:", robot.get_observation()[grip])
finally:
    pad.disconnect()
    robot.disconnect()