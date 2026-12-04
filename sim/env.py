import gymnasium as gym 
import mujoco as mj 
import numpy as np 


class GenArmEnv(gym.Env):
    def __init__(self, model_path):
        self.model = mj.MjModel.from_xml_path(model_path)
        self.data = mj.MjData(self.model)
        height, width = 120, 160 
        self.renderer = mj.Renderer(self.model, height=height, width=width)
        limits = self.model.actuator_ctrlrange.astype("float32")
        self.action_space = gym.spaces.Box(
            low=limits[:, 0], 
            high=limits[:, 1],
            dtype="float32",
        )
        self.observation_space = gym.spaces.Dict({
            "agent_pos": gym.spaces.Box(
                low=-np.inf, high=np.inf, shape=(6,), dtype=np.float32
            ),
            "pixels": gym.spaces.Dict({
                # Mj By looking at overview in the arm.xml, where pos & xyaxes to know the front
                "front": gym.spaces.Box(
                    low=0, high=255, shape=(height, width, 3), dtype=np.uint8,
                )
            }),
        })
    def step(self, action):
        self.data.ctrl[:] = action
        mj.mj_step(self.model, self.data, nstep=20)

        return self._observation(), 0.0, False, False, {}

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)

        # restoring the inintial poses 
        mj.mj_resetData(self.model, self.data)
        mj.mj_forward(self.model, self.data)

        return self._observation(), {}

    def _observation(self):
        positions = []
        for name in JOINT_NAMES: 
            positions.append(self.data.joint(name).qpos[0])
        
        self.renderer.update_scene(self.data, camera="overview")
        return {
            "agent_pos": np.array(positions, dtype=np.float32),
            "pixels": {
                "front":self.renderer.render()
                },
            }
    def close(self):
        self.renderer.close()


JOINT_NAMES = (
    "base_yaw", "shoulder_pitch", "elbow_pitch",
    "wrist_pitch", "wrist_roll", "gripper_left",
)
JOINT_FIELDS = [f"{name}.pos" for name in JOINT_NAMES]
LEROBOT_SIM = {
    "fps": 50, 
    "state_names": JOINT_FIELDS, 
    "action_names": JOINT_FIELDS
}
# this factory will be used later on with lerobot make_env_kwargs in the HubENvConfig
def make_env(n_envs=1, use_async_envs=False, *, model_path):
    return GenArmEnv(model_path)
