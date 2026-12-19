import pygame as pg

def apply_deadzone(val, d=0.1):
	sign = (val > 0) - (val < 0)
	u = sign * max(0, abs(val) - d)/(1 - d)
	return u

def read_sticks(pad):
	hat_x, hat_y = pad.get_hat(0)
	# -1,0,1 close, neither pressed, open
	gripper_val = pad.get_button(1) - pad.get_button(0)
	movs = {
		"base_yaw": apply_deadzone(pad.get_axis(0)),
		"shoulder_pitch": apply_deadzone(pad.get_axis(1)),
		"elbow_pitch": apply_deadzone(pad.get_axis(4)),
		"wrist_pitch": -hat_y,
		"wrist_roll": -hat_x,
		"gripper": gripper_val
	}
	return movs

if __name__ == "__main__":
	pg.init()
	pad = pg.joystick.Joystick(0)
	while True:
		pg.event.pump()
		print(read_sticks(pad))
		pg.time.wait(100)

