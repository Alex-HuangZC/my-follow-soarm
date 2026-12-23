# `scripts/manual_reset_guide.py`

## 模块职责

给操作者一个只读的终端复位向导：电机扭矩关闭时手动调整机械臂，直到所有关节都位于启动区间或 MuJoCo 默认位置附近。

### `read_positions(bus)`

```text
同步读取 Torque_Enable，要求六轴全部为 0
同步读取 Status，要求无故障
同步读取 Present_Position，要求六轴完整
返回 ticks
```

### `snapshot(bus, homes, gripper)`

```text
对五个臂关节：
  用校准中点换算角度
  检查校准范围
  检查是否落入启动区间
对夹爪：
  没有记录默认位置 -> 显示尚未记录
  有默认位置 -> 比较目标与当前 ticks
返回每轴显示行、臂是否就绪、夹爪是否就绪
```

### `print_screen(rows, arm_ready, gripper_ready, interval)`

清屏并打印 ID、关节、当前位置、启动区间/默认目标和 READY 状态；全部满足时显示 `FULL HOME READY`。

### `print_stored_goal_screen(bus, wrist_pair=False, auto_continue=False, six_axis=False)`

```text
读取当前、存储目标和工作模式
显示每个选定关节的差值
要求位置、目标都在启动范围，且差值不超过允许误差
如果不满足，显示不能 ARM
若满足，返回 True
```

### `main()`

```text
解析刷新间隔、--stored-goal、--wrist-pair、--six-axis 等模式
加载仿真环境和映射
创建只读反馈连接
若是普通模式，循环显示手动复位向导
若是目标对照模式，持续显示当前/存储目标，直到满足或退出
全程禁止任何写入
```
