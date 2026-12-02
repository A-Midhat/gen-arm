import mujoco 

# Loads the arm's parts
model = mujoco.MjModel.from_xml_path("../assets/custom_arm_preview/arm.xml") 

# holds the cmds & jnt readings
data = mujoco.MjData(model)

# qpos holds the jnt pos
print(f"Starting angle: {data.joint('base_yaw').qpos[0]}")

data.actuator("base yaw").ctrl[0] = -0.2  # 0.20 rad -> 11.5 deg

mujoco.mj_step(model, data, nstep=500) # 500stes, each one is 1ms 
print("Angle after half a simulated  second", data.joint("base_yaw").qpos[0])


