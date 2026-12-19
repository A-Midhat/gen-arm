import pygame as pg 
from time import sleep
import serial 

pg.init()
pad = pg.joystick.Joystick(0)

print("Connected:", pad.get_name())

target_us = 1500.0
min_us = 1000
max_us = 2000
step_us = 50 # Max change per iteration

def apply_deadzone(val, d=0.1):
	sign = (val > 0) - (val < 0)
	u = sign * max(0, abs(val) - d)/(1 - d)
	return u

def build_cmd(seq, pin, target_us):
	"""
	convert ctrl into microseconds
	return encoded bytes
	"""
	pulse = round(target_us)
	cmd = f"P,{seq},{pin},{pulse}\n"
	return cmd.encode("ascii")

state = "LOCKED"
seq = 0

with serial.Serial("/dev/ttyUSB0", 115200, timeout=1) as mega:
	sleep(5) 
	mega.write(b"HELLO\n")
	reply = mega.readline().strip()
	if reply != b"READY,1":
		raise RuntimeError("Mega handshake failed!")
	print("Mega connected!")

	while True:
		# refresh the ctrl
		pg.event.pump()
		stick = pad.get_axis(0) # left stick (horiz)
		lb = pad.get_button(4)
		mov = apply_deadzone(stick)
		# basically I have to let go fo the stick while still starting
		# and press lb when Im ready
		if not lb:
			state = "READY"
		elif state == "READY":
			if mov == 0:
				state = "ACTIVE"
			else:
				state = "LOCKED"
		if state == "ACTIVE":
			seq = (seq + 1) % 65536
			target_us =max(min_us, min(max_us, target_us + mov * step_us))
			cmd = build_cmd(seq, 22, target_us)
			mega.write(cmd)
			# print("CMD(pwm):", cmd)

			reply = mega.readline().strip()
			expected = f"OK,{seq}".encode("ascii")
			if reply != expected:
				raise RuntimeError(f"Expected {expected}, recieved {reply}")
			print(cmd, reply)
		print("State:", state, "Movement:", round(mov, 2))
		sleep(0.1)

