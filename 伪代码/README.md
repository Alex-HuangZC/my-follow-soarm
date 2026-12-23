# SO101-SimToReal 中文伪代码

这份目录是对已验证基线工程 `SO101-SimToReal` 的中文阅读版伪代码。它的目标是帮助理解模块职责、数据流和安全状态机，不是可以直接运行的程序。

## 对应源码

伪代码对应桌面备份：`SO101-Baseline-Backup.Nbwvb2/SO101-SimToReal-verified-2026-12-23.bundle`

基线提交：`e3cf0025a204b0fc579fdbc04fb47be2439c1965`

| 伪代码文件 | 对应源码 |
|---|---|
| `scripts/so101_pick_place_env.md` | `scripts/so101_pick_place_env.py` |
| `scripts/preview_joints.md` | `scripts/preview_joints.py` |
| `scripts/readonly_feedback.md` | `scripts/readonly_feedback.py` |
| `scripts/simtoreal.md` | `scripts/simtoreal.py` |
| `scripts/single_joint_trial.md` | `scripts/single_joint_trial.py` |
| `scripts/manual_reset_guide.md` | `scripts/manual_reset_guide.py` |
| `scripts/round3_check.md` | `scripts/round3_check.py` |
| `scripts/arm_start_trace.md` | `scripts/arm_start_trace.py` |
| `scripts/diagnose_arm_start.md` | `scripts/diagnose_arm_start.py` |
| `scripts/check_gripper_preload.md` | `scripts/check_gripper_preload.py` |
| `scripts/capture_gripper_points.md` | `scripts/capture_gripper_points.py` |
| `scripts/check_render.md` | `scripts/check_render.py` |
| `tests/test_auto_init.md` | `tests/test_auto_init.py` |
| `tests/test_wrist_pair.md` | `tests/test_wrist_pair.py` |

## 推荐阅读顺序

1. `so101_pick_place_env.md`：MuJoCo 环境、关节名和动作格式。
2. `preview_joints.md`：仿真角度如何映射成真实电机角度。
3. `readonly_feedback.md`：如何只读连接从臂而不打开扭矩。
4. `simtoreal.md`：只读仿真镜像入口。
5. `single_joint_trial.md`：归位、单关节测试、预载、保护器和全局测试。
6. `manual_reset_guide.md`、`round3_check.md`：操作前对齐与验收入口。
7. `tests/`：用假总线验证危险状态机不会误写或误使能。

## 总体数据流

```text
MuJoCo scene.xml
    -> SO101PickPlaceEnv 维护仿真状态
    -> preview_joints 读取映射并做角度转换
    -> readonly_feedback 只读真实从臂位置
    -> simtoreal / single_joint_trial 显示、计算目标、执行受控写入
    -> Feetech 总线 -> 1~6 号 STS3215
```

重要边界：`preview_joints.py`、`simtoreal.py` 默认只读；真正写入 `Goal_Position` 或 `Torque_Enable` 的路径集中在 `single_joint_trial.py` 以及夹爪专项检查中。

## 安全状态机

```text
连接
  -> 读取校准、ID、模式、故障和扭矩
  -> 扭矩关闭且反馈稳定
  -> 必要时把当前刻度预载进目标寄存器
  -> 再次确认扭矩关闭
  -> 操作者确认 ARM
  -> 逐轴打开扭矩并读回确认
  -> 运行期间持续检查反馈、故障、范围和延迟
  -> HOLD 时冻结全部目标
  -> 超限或超时 -> 关闭扭矩并退出
```

## 文件范围说明

`config/` 中的映射、校准和夹爪默认位置是数据，不是 Python 模块；`models/` 中的 XML 是 MuJoCo 模型和场景，`assets/` 是网格资源。它们的作用、输入输出和安全约束见 `项目资源与配置对应说明.md`。
