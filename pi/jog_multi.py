import json 
import pygame as pg
import serial

from time import sleep
from gamepad import read_sticks
from mega import send_cmd, handshake

pg.init()
pad = pg.joystick.Joystick(0)

with open("calib.json", "r") as file:
	joints = json.load(file)
targets = {}
step_us = 50
state = "LOCKED"
seq = 0
with serial.Serial("/dev/ttyUSB0", 115200, timeout=1) as mega:
	handshake(mega)

	while True:
		pg.event.pump()
		movs = read_sticks(pad)
		lb = pad.get_button(4)
		if not lb:
			state = "READY"
		elif state == "READY":
			if not any(movs.values()):
				state = "ACTIVE"
			else:
				state = "LOCKED"
		if state == "ACTIVE":
			for name, cfg in joints.items():
				pin = cfg["pin"]
				low = cfg["min_us"]
				high = cfg["max_us"]
				if low is None or high is None:
					continue
				current = targets.get(pin, cfg["center_us"])
				change = movs[name] * cfg["direction"] * step_us
				targets[pin] = max(low, min(high, current + change))
			seq = (seq + 1) % 65536
			send_cmd(mega, seq, targets)
		sleep(0.1)


