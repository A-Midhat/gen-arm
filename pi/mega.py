import json
from time import sleep

def build_cmd(seq, targets):
	cmd = f"P,{seq}"
	for pin, pulse in targets.items():
		cmd += f",{pin},{round(pulse)}"
	return (cmd + "\n").encode("ascii")

def handshake(mega):
	sleep(5)
	mega.write(b"HELLO\n")
	reply = mega.readline().strip()
	if reply != b"READY,1":
		raise RuntimeError(f"Mega handshake failed: {reply}")
	print("Mega connected!")

def send_cmd(mega, seq, targets):
	cmd = build_cmd(seq, targets)
	mega.write(cmd)
	reply = mega.readline().strip()
	expected = f"OK,{seq}".encode("ascii")
	if reply != expected:
		raise RuntimeError(f"Expected {expected}, recieved {reply}")
	print(cmd, reply)

if __name__ == "__main__":
	with open("calib.json", "r") as calib:
		jnts_info = json.load(calib)
	targets = {}
	for name, cfg in jnts_info.items():
		pin = cfg["pin"]
		pulse = cfg["center_us"]
		targets[pin] = pulse
	print(build_cmd(1, targets))
