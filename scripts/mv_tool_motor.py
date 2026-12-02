import mujoco as mj
import numpy as np 

model = mj.MjModel.from_xml_path("../assets/custom_arm_preview/arm.xml")
data = mj.MjData(model)

mj.mj_forward(model, data)
tool = data.site("tool_center")

start_xyz = tool.xpos.copy()
# move it 1 (cm) in Z-direction 
target_xyz = start_xyz + np.array([0.0, 0.0, 0.01])

# with only three joints, the rest moving part are part of the EEF
joint_names = ("base_yaw", "shoulder_pitch", "elbow_pitch")
# this will return the J col for each jnt
cols = [model.joint(name).dofadr[0] for name in joint_names] 

jac_xyz = np.zeros((3, model.nv)) # nv = DoFs
site_id = model.site("tool_center").id 

for step in range(12):
    err = target_xyz - tool.xpos 
    # so we can get the straiight line disatnce
    if np.linalg.norm(err) < 0.0001:
        break
    # Recomputing how the jnts affects XYZ at this current pose
    mj.mj_jacSite(model, data, jac_xyz, None, site_id)
    arm_jac = jac_xyz[:, cols]

    # find which jnt turns that would move the remaining XYZ (arm_jac @ jnt_turns = err)
    joint_turns = np.linalg.solve(arm_jac, err)

    # pair each jnt with its turn
    for name, turn in zip(joint_names, joint_turns):
        # Take half of each turn so that straight line prediction stays local
        data.joint(name).qpos[0] += 0.5 * turn
    # we use FK to see where the tool ended up
    mj.mj_forward(model, data)

print("Tool moved (mm):", ((tool.xpos - start_xyz) * 1000).round(3))
print("Distance to goal (mm): ", round(np.linalg.norm(target_xyz - tool.xpos) * 1000, 3))

# holds the pose IK found
live = mj.MjData(model)

mj.mj_step(model, live, nstep=1500)
mj.mj_forward(model, live)
start_live = live.site("tool_center").xpos.copy()

# we will send the solved angles as motor targets
for name in joint_names:
        actuator_name = name.replace("_", " ") # jnt_name : elbow_pitch, actuator_name elbow pitch
        live.actuator(actuator_name).ctrl[0] = data.joint(name).qpos[0]

# we lag a bit to give the motor time to move
mj.mj_step(model, live, nstep=1500)
mj.mj_forward(model, live)

movement_mm = (live.site("tool_center").xpos - start_live) * 1000 
print("motor drived XYZ change (mm): ", movement_mm)
