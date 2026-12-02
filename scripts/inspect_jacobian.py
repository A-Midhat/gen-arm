import mujoco as mj
import numpy as np

model = mj.MjModel.from_xml_path("../assets/custom_arm_preview/arm.xml")
data = mj.MjData(model)

mj.mj_forward(model, data) 
start_xyz = data.site("tool_center").xpos.copy()

jac_xyz = np.zeros((3, model.nv))
site_id = model.site("tool_center").id 
mj.mj_jacSite(model, data, jac_xyz, None, site_id)

# predict the xyz displacement from test yaw
yaw_col = model.joint("base_yaw").dofadr[0]
delta_yaw = 0.5
 # rad 
pred = jac_xyz[:, yaw_col] * delta_yaw

# now check the real pos & recompute the acutal tool position 
data.joint("base_yaw").qpos[0] += delta_yaw 
mj.mj_forward(model, data)
actual = data.site("tool_center").xpos - start_xyz 
print("Yaw (rad): ", delta_yaw)
print("Predicted XYZ change (mm): ", (pred * 1000).round(3))
print("Real XYZ change (mm): ", (actual * 1000).round(3))


