# Xbox control for the printed arm

A Raspberry Pi 5 Model B reads an Xbox 360 controller and sends joint targets over USB to a [Mega 2560 Pro](https://robotdyn.com/mega-2560-pro-embed-ch340g-atmega2560-16au) (ATmega2560). The Mega uses the [Arduino Servo library](https://github.com/arduino-libraries/Servo/blob/master/src/Servo.h) to maintain pulse timing for all six servos between updates. The external servo supply shares a ground with the Mega.

| Mega pin | Joint | Xbox control |
| --- | --- | --- |
| D22 | Base yaw | Left stick horizontally |
| D23 | Shoulder pitch | Left stick vertically |
| D24 | Elbow pitch | Right stick vertically |
| D25 | Wrist pitch | D-pad up/down |
| D26 | Wrist roll | D-pad left/right |
| D27 | Gripper | A closes, B opens |

## Run on the Pi

Upload [servo_control.ino](arduino/servo_control/servo_control.ino) to the Mega. Connect it to the Pi with a USB data cable. Both ends use **115200 baud**. The Pi waits five seconds after opening `/dev/ttyUSB0` to allow the Mega to [restart](https://support.arduino.cc/hc/en-us/articles/4839084114460-If-your-board-runs-the-sketch-twice).

**Check [calib.json](calib.json) before enabling motion.** The firmware accepts 1000–2000 µs. The shoulder (D23) previously moved too low at 1200 µs, and the saved minimum is 1000 µs. Verify each joint's limits and support the arm. The first enable commands 1500 µs on all six pins.

Run from this directory with `uv`. The demo used Python 3.13.5, Pygame 2.6.1 and pySerial 3.5.

```bash
uv run --locked python jog_multi.py
```

Release LB, center the controls, then hold LB to move. A 10% stick deadzone filters drift. Each update changes a target by at most 50 µs, followed by a 100 ms pause. Release LB to hold the last target. Each `OK` confirms command acceptance only. The Pi receives no measured joint angles.
