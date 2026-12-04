from pathlib import Path
import time
import numpy as np
import mujoco

ROOT = Path(__file__).resolve().parents[1]
SCENE = ROOT / 'models/robotstudio_so101/scene_task.xml'

class SO101PickPlaceEnv:
    """Small MuJoCo pick/place task with six absolute joint-position actions."""
    JOINTS = ('shoulder_pan','shoulder_lift','elbow_flex','wrist_flex','wrist_roll','gripper')
    CAMERAS = ('overhead','wrist_cam')
    def __init__(self, fps=15, physics_substeps=13):
        self.model = mujoco.MjModel.from_xml_path(str(SCENE))
        self.data = mujoco.MjData(self.model)
        self.fps = fps
        self.physics_substeps = physics_substeps
        self.actuator_ids = [mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, n) for n in self.JOINTS]
        self.qpos_ids = [self.model.jnt_qposadr[self.model.actuator_trnid[i,0]] for i in self.actuator_ids]
        self.body_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, 'target_object')
        self.bin_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, 'target_bin')
        self.renderer = None
        self.reset()
    def reset(self, seed=None):
        if seed is not None: np.random.seed(seed)
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[self.qpos_ids] = np.array([0.0, -0.65, 1.25, 0.95, 0.0, 0.0])
        self.data.ctrl[self.actuator_ids] = self.data.qpos[self.qpos_ids]
        self.data.qpos[self.model.jnt_qposadr[self.model.body_jntadr[self.body_id]]] if False else None
        mujoco.mj_forward(self.model, self.data)
        self.steps = 0
        return self.observe()
    def step(self, action):
        action = np.asarray(action, dtype=np.float64)
        if action.shape != (6,): raise ValueError(f'action must be shape (6,), got {action.shape}')
        for i, aid in enumerate(self.actuator_ids):
            self.data.ctrl[aid] = np.clip(action[i], *self.model.actuator_ctrlrange[aid])
        for _ in range(self.physics_substeps): mujoco.mj_step(self.model, self.data)
        self.steps += 1
        obs = self.observe()
        return obs, float(self.success()), bool(self.success()), {'steps': self.steps}
    def observe(self):
        return {'observation.state': self.data.qpos[self.qpos_ids].astype(np.float32).copy(),
                'object_pos': self.data.xpos[self.body_id].astype(np.float32).copy(),
                'bin_pos': self.data.xpos[self.bin_id].astype(np.float32).copy()}
    def success(self):
        p = self.data.xpos[self.body_id]; b = self.data.xpos[self.bin_id]
        return bool(np.linalg.norm(p[:2]-b[:2]) < 0.055 and p[2] < b[2] + 0.10)
    def render(self, camera, width=640, height=480):
        if self.renderer is None or self.renderer.width != width or self.renderer.height != height:
            if self.renderer is not None: self.renderer.close()
            self.renderer = mujoco.Renderer(self.model, height=height, width=width)
        self.renderer.update_scene(self.data, camera=camera)
        return self.renderer.render().copy()
    def close(self):
        if self.renderer is not None: self.renderer.close()
