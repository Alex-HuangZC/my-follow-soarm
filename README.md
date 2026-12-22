# SO101 仿真遥操作

项目目标是在 MuJoCo 中控制虚拟 SO101，并让真实 SO101 从臂跟随。当前支持六关节映射、纯仿真预览和从臂只读反馈。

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

## 阶段 1：关节目标预览

在 Thor 图形桌面的终端中运行：

```bash
cd /home/thor/Desktop/SO101-SimToReal
/home/thor/miniconda3/envs/so101-mujoco/bin/python scripts/preview_joints.py
```

在 MuJoCo 窗口右侧展开 **Control**，拖动六个执行器滑块。终端会显示对应电机 ID、仿真目标角、映射角和限幅后的预览角。出现 `CLAMPED` 时，目标触及映射端点或被预览范围限制。关闭 viewer 即结束预览。

`config/joints.preview.json` 里的角度、方向和限幅是预览用初值，夹爪三组对应角也是示例。旋转关节使用「仿真角度 × 方向 × 比例 + 偏移」；夹爪按输入角升序填写三组 `[仿真角, 映射角]`，两段分别插值。需要试另一套映射时，可用 `--config /绝对路径/映射.json`。这套程序只计算和显示映射结果，关掉或拔下机械臂也能完整运行。

## 阶段 2：只读真机反馈

使用同时具备 MuJoCo 3.3.5、LeRobot 0.6.2 和 Feetech SDK 1.0.0 的 Python 环境。Thor 上使用 `so101-act-sim`。迁移时从 `config/follower.feedback.example.json` 创建 `config/follower.feedback.local.json`，填写在目标设备上确认的从臂 by-id 串口和校准文件。先关闭其他访问该串口的程序。

```bash
cd /home/thor/Desktop/SO101-SimToReal
/home/thor/miniconda3/envs/so101-act-sim/bin/python scripts/preview_joints.py \
  --feedback-config config/follower.feedback.local.json
```

终端的 `Actual` 列是以校准范围中点为参考的角度读数，包含夹爪电机角。夹爪读数采用角度展示，后续 LeRobot 控制接口用的 0–100 值需要单独转换。启动时用反馈初始化虚拟姿态一次，超出仿真行程或映射范围的通道会标为 `Startup alignment at boundary`。拖动滑块只改变虚拟目标，真机反馈继续显示。反馈异常或检测到扭矩开启时，进程报错退出。

可在 SSH 中进行 20 秒、30 Hz 的只读验收。每帧同时核对位置和扭矩状态。

```bash
/home/thor/miniconda3/envs/so101-act-sim/bin/python scripts/preview_joints.py \
  --feedback-config config/follower.feedback.local.json --feedback-check 20
```

## 阶段 3：单关节联调

先关闭阶段 2 的 viewer 释放串口。以下命令只读取供电、状态、位置模式、扭矩和目标寄存器。

```bash
cd /home/thor/Desktop/SO101-SimToReal
/home/thor/miniconda3/envs/so101-act-sim/bin/python scripts/single_joint_trial.py --inspect
```

手臂关节逐轴测试。用 `--motor-id` 选择 1–5 号中的一轴，默认 1 号。使用工位支撑机械臂，清空运动范围并确保操作员可以立即切断电机电源。电压读数可通过 `--inspect` 查看，试验会检查电机自身的故障状态。

```bash
/home/thor/miniconda3/envs/so101-act-sim/bin/python scripts/single_joint_trial.py --trial --motor-id 2
```

1. 检查终端的 `READY`。此模式不要求当前位置处于 MuJoCo 单关节启动区间，只要求当前位置在从臂校准范围内。超出校准范围或电机状态异常时不会使能。按 **A** 后，程序先预载并核对当前位置，再只使能所选电机。
2. 在右侧 **Control** 轻拖对应滑块（2 号为 `shoulder_lift`），你可自行控制小范围动作。程序不限制目标起点；目标变化限制在该起点约 ±10°，并裁切在电机校准范围内。每帧最多变化 4 个位置刻度，约 10°/秒。按 **R** 可回到本次使能时的位置。
3. 按 **S**、关闭窗口，或等待 15 秒。程序尝试关闭该轴扭矩并核对读回。看到 `STOP: torque-off verified` 时，表示已验证扭矩关闭。若读回失败，现场立即切断电机电源。

验收记录包括使能时是否跳动、两个方向是否对应、跟随误差、其余五轴扭矩状态，以及 STOP 后能否确认扭矩关闭。1 号已由现场验收通过。夹爪需先复核全开、半开和全闭三点，再安排联调。

### 整机同步跟随测试（1–5 号）

逐轴验收通过后，可用同一个 MuJoCo viewer 同步控制五个臂关节。夹爪三点映射尚未验证，因此 6 号保持原位且扭矩关闭。启动前让从臂回到 MuJoCo 默认姿态，支撑底座和机械臂、清空运动范围，并确保现场可立即切断电机电源。

```bash
cd /home/thor/Desktop/SO101-SimToReal
/home/thor/miniconda3/envs/so101-act-sim/bin/python scripts/single_joint_trial.py --global-trial
```

终端显示 `READY` 且 MuJoCo viewer 打开后，在 viewer 中按 `A`。本从臂写目标位置可能自动打开扭矩，因此全臂模式先只读核对 1–5 号已存目标与当前位置（相差不超过 17 个位置刻度，约 1.5°），全部通过才显式使能。滑块在本轮起点时沿用已存目标，不写新的目标来纠正小偏差；使能瞬间舵机仍可能轻微回弹。显示 `ARM BLOCKED` 时不会写目标以绕过检查；断电清空目标后需要单独验证冷启动流程。可拖动五个关节滑块；每轴目标限于起点约 ±10°，变化速度约 10°/秒。程序每秒记录各轴发出的目标角与反馈角，均相对本轮起点。全臂模式不再按 15 秒计时结束；`R` 复位滑块目标，`S`、关闭窗口或反馈异常会结束。结束时程序逐轴关闭并确认 1–5 号扭矩，6 号不参与控制。若无法确认扭矩关闭，现场立即切断电机电源。

### 回到 MuJoCo 默认姿态

`scripts/manual_reset_guide.py` 是持续刷新的手动复位状态界面。它显示 1–5 号关节的当前位置和可启动区间；数值在范围内时显示 `READY`。夹爪显示当前位置及已记录的 MuJoCo 默认开合度。向导只读电机，不写关节目标，也不使能扭矩。手动移动时请支撑机械臂。

```bash
cd /home/thor/Desktop/SO101-SimToReal
/home/thor/miniconda3/envs/so101-act-sim/bin/python scripts/manual_reset_guide.py
```

`--home-check` 只读显示实测角度、MuJoCo 默认姿态对应的真机目标，以及单轴联调启动区间。1–5 号目标由仿真复位值和当前映射算出。6 号使用现场记录的默认开合度。

```bash
cd /home/thor/Desktop/SO101-SimToReal
python_bin=/home/thor/miniconda3/envs/so101-act-sim/bin/python
"$python_bin" scripts/single_joint_trial.py --home-check
```

关闭其他占用串口的程序，支撑好从臂并清空行程内的障碍物。在 Thor 终端运行以下命令，选定关节会开始移动。每次最多发出一个位置刻度，约 2.6°/秒，按 **Ctrl+C** 可停止。

```bash
"$python_bin" scripts/single_joint_trial.py --home --motor-id 2
```

如果实测位置超出校准范围（`OUTSIDE CALIBRATION`），先支撑从臂并手动摆回校准范围。归位结束后程序关闭该轴扭矩，重新读取位置，确认在联调启动区间内且距目标约 2.5° 以内才显示 `AT HOME`。

整机归位前，打开纯仿真预览 `scripts/preview_joints.py`，对照初始姿态下的夹爪开合度。真机扭矩关闭时，把空夹爪摆到相同开合度，保持静止并记录当前位置。此命令只读电机，记录保存在当前项目的本地配置中。该记录用于这一固定姿态，夹爪遥操作的三点映射另行标定。

```bash
"$python_bin" scripts/single_joint_trial.py --capture-gripper-home
"$python_bin" scripts/single_joint_trial.py --home-check
```

工位支撑到位且运动范围清空后，在 Thor 终端启动整机归位。程序先核对六轴位置，再预载当前位置、依次使能并逐轴限速移动。已经归位的轴会保持位置，直到六轴读数同时达到目标。按 **Ctrl+C** 可停止。

```bash
"$python_bin" scripts/single_joint_trial.py --home-all
```

六轴同时到位时会显示 `AT HOME WITH TORQUE`。程序随后关闭扭矩并复测。支撑件稳定托住姿态、六轴读数仍在目标约 2.5° 以内时，终端会显示 `AT HOME: all six joints, torque off verified`。

## Git

项目已初始化本地 Git。创建自己的空远端仓库后，添加对应的 `origin` 再推送 `main`。提交前可以用 `git status --short` 查看范围。

模型来源为 MuJoCo Menagerie 的 `robotstudio_so101`。本项目保留 Thor 当前场景及模型文件和上游许可证。
