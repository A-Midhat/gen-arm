import mujoco as mj
import mujoco.viewer as mjv 
import numpy as np
import pygame as pg
from time import sleep 


pg.init()
if pg.joystick.get_count == 0: 
        raise SystemExit("Connect the controller!!!")

ctrl = pg.joystick.Joystick(0)

model = mj.MjModel.from_xml_path("../assets/custom_arm_preview/arm.xml")
data = mj.MjData(model)

mj.mj_forward(model, data)

# we will hold the gripper angle steady
wrist = data.body("wrist")
wrist_id = model.body("wrist").id 
start_wrist = wrist.xpos.copy()

jnt_names = ("base_yaw", "shoulder_pitch", "elbow_pitch")
cols = [model.joint(name).dofadr[0] for name in jnt_names]
jac_xyz = np.zeros((3, model.nv))


live = mj.MjData(model)
mj.mj_step(model, live, nstep=1500)
mj.mj_forward(model, live)
start_z = live.site("tool_center").xpos[2]
lift_mm = 0.0
with mjv.launch_passive(model, live) as viewer:
        while viewer.is_running():
                pg.event.pump()
                # flipping sign to lift with up
                stick = -ctrl.get_axis(1)
                if abs(stick) < 0.1: 
                        stick = 0.0 
                # Full stick requests 1 mm per loop, within the tested 0–30 mm range.
                next_lift_mm = max(0.0, min(30.0, lift_mm + stick))
                if next_lift_mm != lift_mm:
                        lift_mm = next_lift_mm
                        target = start_wrist + np.array([0.0, 0.0, lift_mm / 1000])

                        # Reuse the straight-line IK from the previous exercise.
                        mj.mj_jacBody(model, data, jac_xyz, None, wrist_id)
                        turns = np.linalg.solve(jac_xyz[:, cols], target - wrist.xpos)
                        for name, turn in zip(jnt_names, turns):
                                data.joint(name).qpos[0] += turn
                                live.actuator(name.replace("_", " ")).ctrl[0] = data.joint(name).qpos[0]

                        # Counter the shoulder and elbow tilt, then send the wrist target.
                        wrist_pitch = data.joint("wrist_pitch").qpos
                        wrist_pitch[0] -= turns[1] + turns[2]
                        live.actuator("wrist pitch").ctrl[0] = wrist_pitch[0]
                        mj.mj_forward(model, data)

                # The motors keep trying to reach their last targets between inputs.
                mj.mj_step(model, live, nstep=100)
                mj.mj_forward(model, live)
                viewer.sync()

                actual_mm = (live.site("tool_center").xpos[2] - start_z) * 1000
                print(f"Requested lift: {lift_mm:.1f} mm | Actual: {actual_mm:.1f} mm")
                sleep(0.1)

pg.quit()