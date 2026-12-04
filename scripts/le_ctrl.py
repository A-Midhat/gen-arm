from dataclasses import dataclass 

from lerobot.teleoperators.config import TeleoperatorConfig 
from lerobot.teleoperators.gamepad import GamepadTeleop, GamepadTeleopConfig 

@TeleoperatorConfig.register_subclass("gen_arm_gamepad")
@dataclass
class GenArmGamepadConfig(GamepadTeleopConfig):
    use_gripper: bool = False # we will use our own A(close)/B(open) 

class GenArmGamepad(GamepadTeleop):
    config_class = GenArmGamepadConfig 
    name = "gen_arm_gamepad"

    @property
    def action_features(self):
        names = ("delta_x", "delta_y", "delta_z", "delta_pitch", "delta_roll", "gripper")
        return {
            "dtype": "float32", 
            "shape": (len(names),),
            "names": {name: i for i, name in enumerate(names)}
        }

    def get_action(self):
        # we will use the same (default) XY controlling feat, & change the other (Z)
        action = super().get_action()
        joystick = self.gamepad.joystick 
        z = joystick.get_axis(4) # up/down right joystick 
        action["delta_z"] = -z if abs(z) >= 0.10 else 0.0 # deadzone 

        # D-pad ctrl
        # up/down arrows tilts (wrist_pitch)
        # left/right arrows rolls (wrist_roll)
        sideways, vertical = joystick.get_hat(0)
        action["delta_pitch"] = -vertical 
        action["delta_roll"] = -sideways 

        # A=0 (closes gripper)/B=2(open gripper)/Neiter=1 (holds state)
        action["gripper"] = 1 + joystick.get_button(1) - joystick.get_button(0)
        return action 

