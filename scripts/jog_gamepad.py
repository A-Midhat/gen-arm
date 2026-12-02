import mujoco as mj 
import mujoco.viewer as mjv
import pygame as pg 
import math

from time import sleep 

pg.init()
if pg.joystick.get_count() == 0:
	raise RuntimeError("No Controller is detected")
ctrl = pg.joystick.Joystick(0)

model = mj.MjModel.from_xml_path("../assets/custom_arm_preview/arm.xml")

data = mj.MjData(model)


print(f"Using controller {ctrl.get_name()} to control the arm")
print(f"The base has contrl range of {model.actuator('base yaw').ctrlrange}")
# print("Actuators:", [model.actuator(i).name for i in range(model.nu)])
# print("Joints:", [model.joint(i).name for i in range(model.njnt)])
"""
Actuators: ['base yaw', 'shoulder pitch', 'elbow pitch', 'wrist pitch', 'wrist roll', 'gripper']
Joints: ['base_yaw', 'shoulder_pitch', 'elbow_pitch', 'wrist_pitch', 'wrist_roll', 'gripper_left', 'left_pad_pivot', 'left_link_pivot', 'gripper_right', 'right_pad_pivot', 'right_link_pivot']
"""

y_target = data.joint("base_yaw").qpos[0]
sh_target = data.joint("shoulder_pitch").qpos[0]
el_target = data.joint("elbow_pitch").qpos[0]
wrp_target = data.joint("wrist_pitch").qpos[0] 
wrr_target = data.joint("wrist_roll").qpos[0] 

gripper_target = data.joint("gripper_left").qpos[0]

 
with mjv.launch_passive(model, data) as viewer:
	while viewer.is_running():
		pg.event.pump()
		# negative sign so that moving the stick to the right gives me
		# yaw to the right
		y_ctrl = -ctrl.get_axis(0)
		
		sh_p_ctrl = ctrl.get_axis(1)
		
		el_ctrl = ctrl.get_axis(4)
		wrp_down_ctrl = ctrl.get_button(5)
		wrp_up_ctrl = ctrl.get_button(4)
		wrr_cw_ctrl = ctrl.get_axis(2)
		wrr_ccw_ctrl = ctrl.get_axis(5)
		
		# Ignore small readings around center (deadzone)
		if abs(y_ctrl) < 0.10:
			y_ctrl = 0.0
		if abs(sh_p_ctrl) < 0.10:
			sh_p_ctrl = 0.0
		
		# add a small motion
		# Could use better syntax
		# i.e. ctrlrng = model.actuator("<joint>").ctrlrange -> [min, max] 
		# then for *_target = max(ctrlrng[0], min(ctrlrng[1], *_target)
		# base yaw
		y_target += 0.04 * y_ctrl
		y_target = max(-0.50, min(0.50, y_target))
		data.actuator("base yaw").ctrl[0] = y_target

		# shoulder pitch
		sh_target += 0.04 * sh_p_ctrl 
		sh_target = max(-0.61, min(0.95, sh_target))
		data.actuator("shoulder pitch").ctrl[0] = sh_target

		# Elbow pitch from the right stick
		if abs(el_ctrl) < 0.10:
			el_ctrl = 0.0
		el_min, el_max = model.actuator("elbow pitch").ctrlrange
		el_target = max(el_min, min(el_max, el_target + 0.04 * el_ctrl))
		data.actuator("elbow pitch").ctrl[0] = el_target

		# Wrist pitch from the bumpers
		pitch_input = wrp_down_ctrl - wrp_up_ctrl
		pitch_min, pitch_max = model.actuator("wrist pitch").ctrlrange
		wrp_target = max(pitch_min, min(pitch_max, wrp_target + 0.04 * pitch_input))
		data.actuator("wrist pitch").ctrl[0] = wrp_target

		# Wrist roll from the triggers
		roll_input = (wrr_cw_ctrl - wrr_ccw_ctrl) / 2
		roll_min, roll_max = model.actuator("wrist roll").ctrlrange
		wrr_target = max(roll_min, min(roll_max, wrr_target + 0.04 * roll_input))
		data.actuator("wrist roll").ctrl[0] = wrr_target
		
		# gripper close/open
		close_held = ctrl.get_button(0) # A
		open_held = ctrl.get_button(1) # B
		
		gripper_target += 0.02 * (open_held - close_held)
		gripper_target = max(model.actuator("gripper").ctrlrange[0], min(model.actuator("gripper").ctrlrange[1], gripper_target))
		
		data.actuator("gripper").ctrl[0] = gripper_target
		
		mj.mj_step(model, data, nstep=100)
		# forward kinematics
		mj.mj_forward(model, data)
		#print("Gripper XYZ (m): ", data.body("gripper").xpos.round(3))
		print("Tool XYZ (m): ", data.site("tool_center").xpos.round(3))
		viewer.sync()		
		y_angle = data.joint("base_yaw").qpos[0]
		sh_angle = data.joint("shoulder_pitch").qpos[0]
		
		print("Stick (yaw): ", round(y_ctrl, 2), " | Target: ", round(y_target, 2), " | Angle (yaw): ", round(y_angle, 2))
		print("Stick (shoulder pitch): ", round(sh_p_ctrl, 2), " | Target: ", round(sh_target, 2), " | Angle (shoulder Pitch): ", round(sh_angle))
		sleep(0.1)

pg.quit()


