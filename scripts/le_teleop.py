from time import perf_counter, sleep

import mujoco as mj
import numpy as np
from lerobot.envs.configs import HubEnvConfig
from lerobot.robots.sim_robot import SimRobot, SimRobotConfig

from scripts.le_ctrl import GenArmGamepad, GenArmGamepadConfig
from sim.env import JOINT_FIELDS, LEROBOT_SIM
from sim.ik import GenArmIK

scene = HubEnvConfig(
    hub_path="./sim",
    trust_remote_code=True,
    make_env_kwargs={
        "model_path": "assets/custom_arm_preview/arm.xml",
        "show_viewer": True,
        "capture_images": False,
        "max_episode_steps": 6000,
    },
)

robot = SimRobot(SimRobotConfig(env=scene))
pad = GenArmGamepad(GenArmGamepadConfig())

try:
    robot.connect()
    pad.connect()

    action = dict.fromkeys(robot.action_features, 0.0)
    grip = "gripper_left.pos"

    model = mj.MjModel.from_xml_path(scene.make_env_kwargs["model_path"])
    ik = GenArmIK(model)

    # Start above the cube with the fingers tilted toward the table.
    init_data = mj.MjData(model)
    mj.mj_forward(model, init_data)
    table_top = init_data.geom("task_platform").xpos[2] + model.geom("task_platform").size[2]
    init_xyz = init_data.site("cube_spawn").xpos.copy()
    init_xyz[2] = table_top + 0.065
    xyz_target = init_xyz.copy()
    xyz_min = [0.13, -0.09, table_top + 0.004]
    xyz_max = [0.31, 0.09, 0.29]
    pitch_target = np.deg2rad(46.0)
    pitch_min, pitch_max = np.deg2rad([-20.0, 70.0])
    roll_target = 0.0
    roll_min, roll_max = model.actuator("wrist roll").ctrlrange
    grip_min, grip_max = model.actuator("gripper").ctrlrange
    action[grip] = float(grip_max)

    update_dt = 1 / LEROBOT_SIM["fps"]
    xyz_speed_m_s = 0.065
    wrist_speed_rad_s = 0.8
    grip_speed_rad_s = 0.5

    angles = ik.solve(xyz_target, pitch_target, roll_target)
    if angles is None:
        raise ValueError("The starting pose above the cube is outside the arm's range.")
    for name, angle in zip(JOINT_FIELDS[:5], angles):
        action[name] = float(angle)

    tick = 0
    while not robot.episode_ended:
        start = perf_counter()
        request = pad.get_action()

        # A small stick movement gives a slower nudge around the cube.
        stick_xyz = np.array([request["delta_x"], request["delta_y"], request["delta_z"]])
        move_xyz = stick_xyz * np.abs(stick_xyz) * xyz_speed_m_s * update_dt
        next_xyz = np.clip(xyz_target + move_xyz, xyz_min, xyz_max)

        next_pitch = np.clip(
            pitch_target + request["delta_pitch"] * wrist_speed_rad_s * update_dt,
            pitch_min, pitch_max,
        )
        next_roll = np.clip(
            roll_target + request["delta_roll"] * wrist_speed_rad_s * update_dt,
            roll_min, roll_max,
        )

        # Hold the last target if IK can't reach the new one.
        angles = ik.solve(next_xyz, pitch=next_pitch, roll=next_roll)
        if angles is not None:
            xyz_target = next_xyz
            pitch_target = next_pitch
            roll_target = next_roll
            for name, angle in zip(JOINT_FIELDS[:5], angles):
                action[name] = float(angle)

        # A closes, B opens.
        grip_delta = (request["gripper"] - 1) * grip_speed_rad_s * update_dt
        action[grip] = float(np.clip(action[grip] + grip_delta, grip_min, grip_max))

        robot.send_action(action)

        if tick % 25 == 0:
            pitch_roll_deg = np.rad2deg([pitch_target, roll_target])
            print("Target XYZ (mm):", (xyz_target * 1000).round(1),
                  "| Pitch/roll (deg):", pitch_roll_deg.round(1))

        tick += 1
        sleep(max(0.0, update_dt - (perf_counter() - start)))
finally:
    pad.disconnect()
    robot.disconnect()
