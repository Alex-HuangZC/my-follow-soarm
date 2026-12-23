# `scripts/single_joint_trial.py`

## 模块职责

这是工程的核心控制与验收模块，包含：

- 只读寄存器检查
- 单关节小范围测试
- MuJoCo 默认姿态归位
- 五轴/六轴滑块测试
- 当前位置预载
- 扭矩使能与释放
- 跟随滞后保护
- `P -> A` 的现场确认流程

代码里所有位置值默认使用舵机原始 ticks；MuJoCo 控制值使用弧度；界面展示常转换为角度。

## 1. 常量和基础检查

```text
定义五个臂关节、腕部二轴、全部六轴的固定顺序
定义 4095 ticks = 360 度
定义目标误差、姿态稳定、测试行程、60 Hz、HOLD/RESUME/HARD 阈值
定义反馈配置和夹爪默认位置配置路径
```

### `inspect_registers(bus)`

```text
同步读取电压、故障状态、工作模式、扭矩、目标位置、当前位置
返回寄存器名 -> 关节值的字典
```

### `check_motion_state(bus, enabled, startup_stop=None, deadline=None)`

```text
读取六轴扭矩状态
如果是启动后的第一次读失败，只允许在很短窗口内重试一次
构造期望状态：enabled 集合内为 1，其余为 0
不一致则报错
读取 Status，要求六轴齐全且全部为 0
```

### `check_sample(bus, joint, active)`

```text
调用 check_motion_state，active 时只允许指定关节扭矩为 1
读取并返回指定关节的 Present_Position
```

## 2. 单关节使能和跟随保护

### `armed_joint(bus, joint, origin, stop, position_bounds=None)`

这是单关节上下文管理器。

```text
先把 Goal_Position 写成当前 origin
立即读回目标，确认写入成功
确认当前位置没有因为预载而移动
确认位置仍在允许范围
如果 stop 已触发则拒绝使能
写 Torque_Enable=1
把控制权交给 with 代码块
退出时无论正常或异常都写 Torque_Enable=0
读回确认关闭；确认失败就要求现场断电
```

### `follow_step(joint, gap)`

```text
根据实际位置和目标的 ticks 差值决定本周期最多允许走几格
夹爪最大步长较小
误差越大，步长越小，防止继续追赶造成更大失步
不能超过 HOLD 阈值
```

### `half_rate_step(allowance, remainder)`

把允许步长的一半分摊到当前周期和余数中，不积累危险的历史欠账；允许值为 0 时清空余数。

### `FollowGuard`

#### `__init__()`

把 HOLD 起始时间设为空。

#### `update(goals, positions, now)`

```text
计算每个关节的绝对跟随误差，找到最大误差关节
如果超过硬阈值，立即抛错
如果已经 HOLD 超过时间且没有回到 RESUME 阈值，抛错
误差首次达到 HOLD 阈值：记录时间并打印 HOLD，冻结所有目标
误差回到 RESUME 阈值：清除 HOLD，打印 RESUME
HOLD 状态返回所有关节步长 0
正常状态返回每个关节的 follow_step
```

## 3. 目标和默认姿态计算

### `next_goal(previous, origin, delta_deg, calibration, travel, step, goal_bounds)`

```text
把角度增量转换为 ticks
以 origin 为中心限制最大测试行程
与舵机校准范围求交集
如有 goal_bounds，再与当前测试窗口求交集
从 previous 向 bounded 目标最多走 step ticks
返回下一目标
```

### `trial_limits(model, row, calibration)`

```text
以校准范围中点作为真实角度 0
把 MuJoCo actuator 两端映射到真实角度
将映射限位、MuJoCo 限位和校准安全行程取交集
要求交集非空，否则禁止测试
返回中点、可用低角度、高角度
```

### `home_targets(env, rows, bus)`

```text
读取刚 reset 的 MuJoCo 默认 controls
把每个臂 actuator 的默认仿真角度转换成真实 ticks
计算每轴允许的测试起始区间
要求默认位置没有碰到限位并留出容差
返回 joint -> (目标 ticks, 中点, 低角度, 高角度)
```

### `gripper_home(env, bus, feedback_config, capture=False)`

```text
计算 MuJoCo 默认夹爪角度和夹爪校准信息
capture=True：只读当前夹爪位置，检查在校准范围内，保存为默认位置 JSON
capture=False：读取已有 JSON，验证端口、仿真角度、校准参数都一致
返回夹爪目标和范围；没有记录则返回 None
```

### `report_home(bus, homes)`

读取当前姿态，逐轴打印实际角度、默认目标、测试区间和状态：校准范围外、AT HOME、READY 或 OUTSIDE TRIAL START RANGE。

### `read_pose(bus, enabled)`

```text
先检查当前扭矩状态和故障状态
再读取六轴 Present_Position
要求反馈完整，否则报错
```

### `check_homing_path(bus, positions, goals, paths)`

对归位过程中每个已激活关节检查：仍在校准范围、仍在起点和目标之间、没有明显落后目标；任一失败立即停止。

### `verify_home_pose(bus, homes, enabled)`

读取当前姿态，返回不在测试区间或没有落在默认目标容差内的关节。

## 4. MuJoCo 默认归位

### `move_all_home(bus, homes)`

```text
读取初始位置、工作模式，检查所有轴在校准范围且是位置模式
要求已经记录夹爪默认位置
如果已经在 HOME，直接返回
安装停止信号
逐轴处理：
  读取当前姿态并检查已走关节的路径
  以当前位置作为第一次预载目标
  通过 armed_joint 只打开当前关节
  记录从当前位置到默认目标的路径
按 30 Hz 逐 tick 把目标向默认目标推进
每轮检查反馈、超时、反馈读取耗时和路径
目标到达后连续多次稳定才算该轴完成
全部轴完成后验证 AT HOME WITH TORQUE
退出上下文关闭所有扭矩
再等待并验证扭矩关闭后姿态没有漂移
```

### `move_home(bus, joint, home)`

单关节版本：验证位置模式和当前范围，以当前位置预载，只打开一个关节，按 1 tick 逼近目标，连续稳定后释放扭矩并再次验证位置。

## 5. 单关节 viewer

### `trial_viewer(env, rows, bus, motor_id)`

```text
根据 motor_id 找到一个臂关节
要求已是位置模式且反馈正常
把 MuJoCo 先对齐到当前真机
启动 viewer，A=ARM，R=回测试起点，S=停止
ARM 前持续显示 READY/ARM BLOCKED
按 A 后再次把当前真机位置写为目标并验证，再打开该关节扭矩
运行期间：
  按反馈频率读当前位置
  检查离起点的最大漂移
  把 slider 相对起点的角度转换成真实目标
  用 next_goal 限制速度、行程和校准范围
  只在目标变化时写 Goal_Position
  定期打印 goal 与 feedback
退出上下文自动关闭扭矩并确认
```

## 6. 启动门禁和预载

### `ArmBlocked`

表示只读阶段拒绝 ARM；设计上它发生在任何扭矩写入之前。

### `startup_bounds(joint, cal)`

返回启动允许范围。夹爪使用更窄的 1850~2100 ticks 半开范围，其他轴使用完整校准范围。

### `check_stored_goals(bus, joints, origins, tolerance)`

```text
读取存储目标和实际反馈
逐轴检查目标、实际、参考起点都在启动范围
检查当前姿态没有离开 origins
检查目标和实际、目标和起点的差值都在容差内
失败抛 ArmBlocked，且不写任何寄存器
成功返回已验证目标
```

### `release_joints(bus, joints)`

倒序把指定关节扭矩写 0，逐一读回；失败收集后抛错，并要求现场断电；成功后再次检查全部扭矩状态。

### `PreloadStopped`

表示预载过程中失败，但后续六轴扭矩关闭检查成功。

### `preload_plan(bus, stored, actual, bounds)`

```text
要求目标和实际反馈完整
按每轴启动范围和可选镜像范围检查当前姿态
只有存储目标与实际偏差超过稳定阈值的关节才加入 updates
返回 joint -> 当前实际 ticks 的更新计划
```

### `verify_quiet_off(bus, cancelled)`

在 0、5、25 ms 三个时刻检查整组和逐轴扭矩都为 0；检查取消和总耗时，确认没有短暂恢复供电。

### `abort_preload(bus)`

尝试释放全部六轴，再做 `verify_quiet_off`；任何失败都升级成必须马上断电的错误。

### `preload_current(bus, current, cancelled, bounds, confirmed)`

```text
同时读取旧目标和当前位置，计算预载计划
验证期间姿态没有变化、没有取消、读取很新
如果调用者已经审核过计划，要求计划集合完全相同
没有更新 -> 跳过写入
有更新 -> 一次同步写入 Goal_Position
finally 立即同步写 Torque_Enable=0，即使目标写 ACK 丢失也不能跳过
做多次扭矩关闭检查
验证目标寄存器等于预期、姿态没有移动
失败时调用 abort_preload 并抛 PreloadStopped
成功只返回“已预载且扭矩关闭”，绝不在同一次按键中自动进入 ARM
```

### `armed_joints(bus, joints, origins, stop, viewer_start, expected_goals, tolerance)`

```text
先用 check_stored_goals 验证所有目标
检查目标没有在预载后变化
在极短时间窗内逐轴写 Torque_Enable=1
读回并确认期望扭矩状态和 Status
把已验证 goals 交给 with 代码
退出时调用 release_joints
```

## 7. 映射和滑块辅助函数

### `verify_wrist_pair(bus, rows, joints)`

验证固定从臂串口、ID、型号、固件、夹爪校准、扭矩上限、腕部线性映射和夹爪三点标定值。

### `bounded_slider(joint, value, limits)`

允许 slider 值在区间内；只容忍 MuJoCo 4 位有效数字造成的端点浮点误差，其他越界直接报错。

### `relative_target(joint, value, center, limits)`

把 [-1,1] 的相对 slider 值插值到以当前姿态为中心的真实范围，确保中心姿态不变。

### `extended_slider_range(row, cal, origin, model_limits)`

计算 +/-15 度测试的真实 ticks 端点，依次验证校准、映射和 MuJoCo 限位，然后反解成 viewer slider 范围。

### `wide_trial_limits(row, cal, origin, goal, model_limits, travel)`

```text
把 MuJoCo 和真实映射限位转换到 ticks
在校准限位、映射限位、起点 +/- travel 之间取交集
额外留出 FOLLOW_HARD_TICKS 的跟随误差余量
要求 origin 和 goal 都在安全区间
把 ticks 区间反解成 MuJoCo slider 区间
返回 slider 区间和真实目标边界
```

### `mirror_pose(env, rows, bus, positions, travel, goals)`

```text
把真实 ticks 转成角度并对齐 MuJoCo
如果仿真角度被裁剪则拒绝
检查每轴当前位置在启动范围
为每轴计算 wide_trial_limits
返回真实测试限位
```

## 8. 全局测试 viewer

### `global_trial_viewer(...)`

这是最大的状态机。

```text
根据参数选择：
  wrist_pair：只测试 5、6 号
  six_axis：测试 1~6
  wide/extended：选择 +/-30、+/-60 或扩展范围
  from_current：从当前真机姿态开始镜像
  hold_motor_3 / only_motor_3：专门比较 3 号问题

检查参数不能互相冲突
检查硬件 ID、工作模式、校准和映射
读取初始姿态，把 MuJoCo 对齐到真机
计算每轴 slider、目标和安全范围
启动 viewer：A=ARM，P=审核预载，R=回到起点，S=停止

非 from_current 模式：
  目标和反馈已经匹配时显示 READY
  按 A 后直接进入 armed_joints

from_current 模式：
  真实姿态变化时持续更新 origin，必须稳定一段时间
  P 只审核当前预载计划，显示哪些轴可能被写入
  在审核窗口内按 A，只执行 preload_current
  预载完成后保持扭矩关闭，等待重新稳定并再次按 P、A
  重新审核通过后才进入 armed_joints

运行状态：
  按反馈频率读取位置
  检查 unpowered 轴漂移、校准范围、相对起点行程
  六轴模式调用 FollowGuard，必要时 HOLD 冻结所有目标
  根据 slider 相对值计算每轴 delta
  用 next_goal 生成小步目标并写入 Goal_Position
  不重复写相同目标，不对固定轴写目标
  周期性打印目标角度、反馈角度、ticks、步长和峰值误差

停止或异常：
  退出上下文关闭所有扭矩
  打印每轴 ticks 汇总和峰值跟随误差
  要求下一轮重新启动命令，避免复用旧状态
```

## 9. `main()` 命令分发

```text
解析反馈配置、--from-current、--motor-id、保护比较选项
要求且只允许一个模式：inspect、trial、global-trial、wrist-gripper-trial、六轴测试、home-check、home、home-all、capture-gripper-home
根据模式决定使用通用映射还是夹爪本地映射
打开仿真环境和只读总线

--inspect：读取并打印寄存器，电压换成伏特
--trial：进入单关节 viewer
--global-trial / wrist / six-axis：进入全局状态机
--capture-gripper-home：记录夹爪默认位置
--home / --home-all：把真实机械臂移动到 MuJoCo 默认目标
--home-check：只报告当前归位状态
最后关闭环境
```

## 一句话理解

`single_joint_trial.py` 的核心不是“把滑块值直接发给电机”，而是：先只读验证，再预载当前姿态，再单独确认扭矩状态，运行中限制目标增量并持续读回反馈，最后无论如何都关闭扭矩。
