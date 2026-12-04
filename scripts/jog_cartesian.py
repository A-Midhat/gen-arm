from time import perf_counter, sleep

import mujoco as mj
import mujoco.viewer as mjv
import numpy as np
import pygame as pg

pg.init()
if pg.joystick.get_count() == 0:
    raise SystemExit("Connect the controller first.")

ctrl = pg.joystick.Joystick(0)

model = mj.MjModel.from_xml_path("../assets/custom_arm_preview/arm.xml")
data = mj.MjData(model)

steps_per_update = 20
update_dt = steps_per_update * model.opt.timestep
xyz_speed_mm_s = 50.0
wrist_speed_rad_s = 0.8
gripper_speed_rad_s = 0.5

mj.mj_forward(model, data)

tool = data.site("tool_center")
start_xyz = tool.xpos.copy()

jnt_names = ("base_yaw", "shoulder_pitch", "elbow_pitch")
cols = [model.joint(name).dofadr[0] for name in jnt_names]
wrist_col = model.joint("wrist_pitch").dofadr[0]
wrist_pitch = data.joint("wrist_pitch").qpos
jac_xyz = np.zeros((3, model.nv))

# data is for IK, live is the one we see moving
live = mj.MjData(model)
mj.mj_step(model, live, nstep=1500)
mj.mj_forward(model, live)

live_tool = live.site("tool_center")
start_live_xyz = live_tool.xpos.copy()
goal_mm = np.zeros(3)
pitch_goal = 0.0
pitch_limit = np.deg2rad(25.0)
roll = live.actuator("wrist roll")
roll_min, roll_max = model.actuator("wrist roll").ctrlrange
gripper = live.actuator("gripper")
grip_min, grip_max = model.actuator("gripper").ctrlrange
next_log_time = live.time

with mjv.launch_passive(model, live) as viewer:
    while viewer.is_running():
        frame_start = perf_counter()
        pg.event.pump()

        stick_xyz = np.array([
            -ctrl.get_axis(4),  # right stick up/down for X
            -ctrl.get_axis(0),  # left stick sideways for Y
            -ctrl.get_axis(1),  # left stick up/down for Z
        ])
        stick_xyz[np.abs(stick_xyz) < 0.10] = 0.0

        # Stay close to the starting pose for now
        move_mm = stick_xyz * xyz_speed_mm_s * update_dt
        next_goal_mm = np.clip(goal_mm + move_mm, [-15, -15, 0], [15, 15, 30])
        pitch_input = ctrl.get_button(5) - ctrl.get_button(4)  # RB down, LB up
        next_pitch = np.clip(
            pitch_goal + pitch_input * wrist_speed_rad_s * update_dt,
            -pitch_limit,
            pitch_limit,
        )
        pitch_step = next_pitch - pitch_goal
        if pitch_step != 0.0 or np.any(next_goal_mm != goal_mm):
            goal_mm = next_goal_mm
            pitch_goal = next_pitch
            target_xyz = start_xyz + goal_mm / 1000

            # Tilt the wrist first, then solve for the tool point again
            wrist_pitch[0] += pitch_step
            mj.mj_forward(model, data)
            mj.mj_jacSite(model, data, jac_xyz, None, tool.id)
            arm_jac = jac_xyz[:, cols]
            # Include the wrist turning back when the shoulder or elbow turns
            arm_jac[:, 1] -= jac_xyz[:, wrist_col]
            arm_jac[:, 2] -= jac_xyz[:, wrist_col]
            turns = np.linalg.solve(arm_jac, target_xyz - tool.xpos)

            for name, turn in zip(jnt_names, turns):
                joint_angle = data.joint(name).qpos
                joint_angle[0] += turn
                live.actuator(name.replace("_", " ")).ctrl[0] = joint_angle[0]

            wrist_pitch[0] -= turns[1] + turns[2]
            live.actuator("wrist pitch").ctrl[0] = wrist_pitch[0]
            mj.mj_forward(model, data)

        # The tool point is on the roll axis
        roll_input = (ctrl.get_axis(2) - ctrl.get_axis(5)) / 2  # LT and RT
        roll_target = roll.ctrl[0] + roll_input * wrist_speed_rad_s * update_dt
        roll.ctrl[0] = np.clip(roll_target, roll_min, roll_max)

        close_held = ctrl.get_button(0)  # A
        open_held = ctrl.get_button(1)  # B
        grip_target = gripper.ctrl[0] + (open_held - close_held) * gripper_speed_rad_s * update_dt
        gripper.ctrl[0] = np.clip(grip_target, grip_min, grip_max)

        mj.mj_step(model, live, nstep=steps_per_update)
        mj.mj_forward(model, live)
        viewer.sync()

        if live.time >= next_log_time:
            actual_mm = (live_tool.xpos - start_live_xyz) * 1000
            angles_deg = np.rad2deg([pitch_goal, roll.ctrl[0]])
            print(
                "Target XYZ (mm):", goal_mm.round(1), "| Actual:", actual_mm.round(1),
                "| Target pitch/roll (deg):", angles_deg.round(1),
            )
            next_log_time = live.time + 0.1

        sleep(max(0.0, update_dt - (perf_counter() - frame_start)))

pg.quit()
