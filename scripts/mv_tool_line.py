import mujoco as mj
import mujoco.viewer as mjv 
import numpy as np
from time import sleep 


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

with mjv.launch_passive(model, data) as viewer:
        for lift_mm in range(1, 1000): # with 1000 it glitches! (more than can it reach) 
                if not viewer.is_running():
                        break
                # the line will be in the z-direction
                target = start_wrist + np.array([0.0, 0.0, lift_mm / 1000])

                mj.mj_jacBody(model, data, jac_xyz, None, wrist_id)
                turns = np.linalg.solve(jac_xyz[:, cols], target - wrist.xpos)
                for name, turn in zip(jnt_names, turns):
                        data.joint(name).qpos[0] += turn

                # turn[11] is shoulder while turn[2] is the elbow
                data.joint("wrist_pitch").qpos[0] -= turns[1] + turns[2]

                mj.mj_forward(model, data)
                viewer.sync()
                sleep(0.08)

        while viewer.is_running():
                sleep(0.08)
