# `scripts/readonly_feedback.py`

## 模块职责

以扭矩关闭的方式连接真实从臂，只读位置反馈。这个模块本身不写目标、不使能扭矩。

## `open_feedback(config_path, rows)`

```text
从 JSON 读取 follower_port 和 calibration_file
要求串口是 /dev/serial/by-id 下的可用字符设备
用 fuser 检查串口是否已经被其他进程占用
读取校准 JSON
验证校准关节名和电机 ID 与 rows 完全一致
为每个关节创建 STS3215、角度归一化模式的 Motor 描述
创建 FeetechMotorsBus
以 handshake=False 连接，避免连接时自动改变扭矩状态
设置 1,000,000 波特率和较短写超时
先读一次角度，验证校准与设备寄存器一致
把总线交给调用者
退出时只断开连接，不自动关闭或打开扭矩
```

### `read_angles(bus)`

```text
同步读取 Torque_Enable
要求六个关节都存在且全部为 0
同步读取 Present_Position，并要求完整且都是有限数
返回按角度模式归一化后的角度字典
```

### `verify_rate(bus, seconds)`

```text
按 30 Hz 安排指定数量的读取
记录每次读取时间和时间戳
计算读取耗时 p95 与采样间隔抖动 p95
输出帧数、扭矩状态、最后一帧角度和统计值
```
