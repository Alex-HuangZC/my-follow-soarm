# SO101 Sim-to-Real

本项目由两个相对独立的部分组成：

1. **输入源 → MuJoCo**：采集操作输入并生成六轴仿真目标。当前输入适配器是 DualSense；其他输入源应遵循同一目标接口。
2. **MuJoCo → 真机**：将六轴 MuJoCo 目标经关节映射和从臂校准转换为电机目标，统一负责限位、速度、反馈跟随和停止。

数据约定是六个绝对关节目标、单位 radians，顺序以 SO101PickPlaceEnv.JOINTS 为准。输入适配器不得连接或写入电机；硬件层不得依赖具体手柄轴码。

## 文档

- 整体操作手册：docs/SO101整体操作手册.md，记录当前完整流程和现场操作要求。
- 架构与模块边界：docs/架构与模块边界.md，记录模块职责、数据接口和替换输入源的方法。
- 手柄映射与仿真测试：docs/SO101手柄映射仿真测试.md，记录 DualSense 映射、仿真运行和真机入口。
- 六轴联动测试：docs/SO101六轴联动测试.md，记录从臂只读镜像、READY/预载检查和验收。

## Thor 快速入口

Thor 项目目录为 /home/thor/Desktop/SO101-SimToReal，当前环境为 so101-act-sim：

~~~bash
cd /home/thor/Desktop/SO101-SimToReal
py=/home/thor/miniconda3/envs/so101-act-sim/bin/python
~~~

纯仿真输入测试不访问机械臂：

~~~bash
"$py" scripts/gamepad_sim.py --inspect 15
"$py" scripts/gamepad_sim.py
~~~

从臂联动需先看整体操作手册，确认串口、校准、支撑、清场和断电条件。主入口：

~~~bash
"$py" scripts/single_joint_trial.py --inspect
"$py" -u scripts/single_joint_trial.py --six-axis-trial --from-current --gamepad
~~~

第二条会打开实时镜像并等待 Thor 本机操作员确认。它不会由启动命令自动按键使能；A 可能执行预载或使能，必须遵从 viewer 当前提示。

## 模块地图

| 层 | 主要模块 |
| --- | --- |
| 输入 | scripts/inputs/ |
| MuJoCo 与 viewer | scripts/so101_pick_place_env.py, scripts/gamepad_sim.py, scripts/preview_joints.py |
| 真机 bridge | scripts/readonly_feedback.py, scripts/single_joint_trial.py, scripts/simtoreal.py |
| 场景/映射配置 | models/, config/ |
| 自动测试 | tests/ |

MuJoCo 场景和模型资产位于 models/robotstudio_so101/，保留上游许可证。实际设备 by-id、校准文件和 *.local.json 属于 Thor 本机配置，不能用示例文件覆盖。
