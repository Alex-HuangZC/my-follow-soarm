# SO101 仿真遥操作

项目目标是在 MuJoCo 中控制虚拟 SO101，并让真实 SO101 从臂跟随。当前版本包含可运行的纯仿真场景和双相机渲染，实机控制桥接待实现。

## 迁移和运行

在目标设备用 Python 3.12 创建独立环境，进入本项目根目录后运行以下命令。Thor 可直接使用现有的 `so101-mujoco` Conda 环境。

```bash
python -m pip install -r requirements.txt
MUJOCO_GL=egl python scripts/check_render.py
```

Linux 无桌面时可用 EGL 离屏渲染。图形桌面上可省略 `MUJOCO_GL=egl`，并用下面的命令查看抓放场景。macOS 上将命令开头的 `python` 换成 `mjpython`。

```bash
python -m mujoco.viewer --mjcf=models/robotstudio_so101/scene_task.xml
```

`models/robotstudio_so101/` 包含 MJCF、网格及上游许可证。`scripts/so101_pick_place_env.py` 提供关节位置控制和观测接口。`scripts/check_render.py` 将俯视和腕部画面写入 `outputs/`。

## 实机对接

后续先核对六个关节的顺序、方向、零位、单位、范围和夹爪映射，再实现目标预览、真机反馈、限速和断连停止。这里的 MuJoCo 关节目标使用弧度，实机目标需要根据 LeRobot 接口和本机校准转换。

## Git

项目已初始化本地 Git。创建自己的空远端仓库后，添加对应的 `origin` 再推送 `main`。提交前可以用 `git status --short` 查看范围。

模型来源为 MuJoCo Menagerie 的 `robotstudio_so101`。本项目保留 Thor 当前场景及模型文件和上游许可证。
