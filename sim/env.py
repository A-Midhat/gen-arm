import gymnasium as gym 
import mujoco as mj 
import mujoco.viewer as mjv
import numpy as np 


class GenArmEnv(gym.Env):
    def __init__(self, model_path, *, show_viewer=False, capture_images=True):
        self.model = mj.MjModel.from_xml_path(model_path)
        self.data = mj.MjData(self.model)
        self.show_viewer = show_viewer
        self.viewer = None
        self.renderer = None
        limits = self.model.actuator_ctrlrange.astype("float32")
        self.action_space = gym.spaces.Box(
            low=limits[:, 0], 
            high=limits[:, 1],
            dtype="float32",
        )
        observation_space = {
            "agent_pos": gym.spaces.Box(
                low=-np.inf, high=np.inf, shape=(6,), dtype=np.float32
            ),
        }
        if capture_images:
            height, width = 120, 160
            self.renderer = mj.Renderer(self.model, height=height, width=width)
            observation_space["pixels"] = gym.spaces.Dict({
                "front": gym.spaces.Box(
                    low=0, high=255, shape=(height, width, 3), dtype=np.uint8,
                )
            })
        self.observation_space = gym.spaces.Dict(observation_space)

    def step(self, action):
        self.data.ctrl[:] = action
        mj.mj_step(self.model, self.data, nstep=20)

        viewer_closed = False
        if self.viewer is not None:
            self.viewer.sync()
            viewer_closed = not self.viewer.is_running()

        return self._observation(), 0.0, False, viewer_closed, {}

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)

        # restoring the inintial poses 
        mj.mj_resetData(self.model, self.data)
        mj.mj_forward(self.model, self.data)
        spawn_id = mj.mj_name2id(self.model, mj.mjtObj.mjOBJ_SITE, "cube_spawn")
        if spawn_id >= 0:
            # The spawn site moves with the table. The cube is free to move after reset.
            self.data.joint("cube_free").qpos[:3] = self.data.site(spawn_id).xpos
            mj.mj_forward(self.model, self.data)

        if self.show_viewer:
            if self.viewer is None or not self.viewer.is_running():
                # The viewer shows the same data that LeRobot steps.
                self.viewer = mjv.launch_passive(self.model, self.data)
                with self.viewer.lock():
                    self.viewer.cam.lookat[:] = (0.13, 0.0, 0.14)
                    self.viewer.cam.distance = 0.54
                    self.viewer.cam.azimuth = 130
                    self.viewer.cam.elevation = -25
            self.viewer.sync()

        return self._observation(), {}

    def _observation(self):
        positions = []
        for name in JOINT_NAMES: 
            positions.append(self.data.joint(name).qpos[0])
        observation = {"agent_pos": np.array(positions, dtype=np.float32)}
        if self.renderer is not None:
            self.renderer.update_scene(self.data, camera="overview")
            observation["pixels"] = {"front": self.renderer.render()}
        return observation

    def close(self):
        if self.viewer is not None:
            self.viewer.close()
            self.viewer = None
        if self.renderer is not None:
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
def make_env(
    n_envs=1, use_async_envs=False, *, model_path, show_viewer=False,
    capture_images=True, max_episode_steps=None,
):
    env = GenArmEnv(model_path, show_viewer=show_viewer, capture_images=capture_images)
    if max_episode_steps is not None:
        return gym.wrappers.TimeLimit(env, max_episode_steps)
    return env
