# `scripts/simtoreal.py`

## 模块职责

提供“当前真机姿态镜像到 MuJoCo”的六轴只读预览入口。它用于确认映射和启动姿态，不是实机控制器。

### `validate_follower(bus)`

```text
验证关节名到电机 ID 必须是 1~6
读取 Model_Number 和 Operating_Mode
要求所有电机型号是 777，且全部处于位置模式 0
```

### `snapshot(bus)`

```text
读取所有 Goal_Position
调用 read_pose 读取并检查所有 Present_Position
检查每个位置仍在校准范围
用校准范围中点把 ticks 转为角度
返回 actual ticks、stored goals、angles
```

### `show_snapshot(actual, stored, boundary)`

打印实际位置、旧目标、仿真起点、差值，并指出旧目标偏差过大或映射发生裁剪。

### `set_controls(env, controls)`

```text
写入仿真控制目标
直接把 qpos 对齐到控制目标，清零速度
执行 mj_forward
```

### `run_viewer(env, rows, bus, home)`

```text
启动 viewer，默认开启 LIVE MIRROR
每轮读取真机反馈
M：继续真实姿态镜像
A：停止镜像，仅操作仿真 slider
H：恢复仿真默认姿态
R：恢复进入 viewer 时的姿态
S：退出
每轮在 viewer 左侧显示实际 ticks、存储目标和仿真角度
全程不写 Goal_Position，不写 Torque_Enable
```

### `main()`

```text
解析 --check
创建环境并加载本地夹爪映射
只读连接从臂并执行 validate_follower、snapshot、初始对齐
打印快照
--check 直接结束，否则启动 viewer
```
