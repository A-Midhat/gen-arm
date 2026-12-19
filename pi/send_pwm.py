import serial 
from time import sleep 

p_num = input("Enter the port needed\nBase(22)\n, shoulder(23)\n, elbow(24)\n, wrist_pitch(25)\n, wrist_roll(26)\n, gripper(27)\n...:")
pwm = input("\nEnter the intended PWM:")
with serial.Serial("/dev/ttyUSB0", 115200, timeout=1) as mega:
	sleep(5) # to let it restart 
	mega.write(b"HELLO\n") 
	
	if mega.readline().strip() == b"READY,1":
		mega.write(f"P,1,{p_num},{pwm}\n".encode())
		print(mega.readline().strip())
		second_num = input("Press Enter for the second pulse") 
		mega.write(f"P,1,{p_num},{second_num}\n".encode())
		print(mega.readline().strip())


