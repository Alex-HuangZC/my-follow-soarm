from pathlib import Path
import mujoco
import numpy as np
from PIL import Image

root = Path(__file__).resolve().parents[1]
scene = root / 'models/robotstudio_so101/scene_so101_act.xml'
out = root / 'outputs'
out.mkdir(exist_ok=True)
model = mujoco.MjModel.from_xml_path(str(scene))
data = mujoco.MjData(model)
mujoco.mj_forward(model, data)
with mujoco.Renderer(model, height=480, width=640) as renderer:
    for source_name, output_name in [('overhead', 'overhead'), ('wrist_cam', 'wrist')]:
        renderer.update_scene(data, camera=source_name)
        rgb = renderer.render().copy()
        assert rgb.shape == (480, 640, 3), rgb.shape
        assert rgb.dtype == np.uint8
        Image.fromarray(rgb).save(out / f'{output_name}.png')
        print('IMAGE_OK', output_name, rgb.shape,
              'pixel_std=', round(float(rgb.std()), 2))
print('RENDER_OK', out)
