# `scripts/check_gripper_preload.py`

## 模块职责

对 6 号夹爪做一次操作者确认的“当前位置写入目标”实验。因为某些总线舵机写 `Goal_Position` 可能瞬间带来扭矩，所以写完立刻关闭并验证。

### `verify_hardware(bus)`

```text
验证完整从臂和固定 by-id 串口
验证夹爪是 ID 6
验证型号、固件版本、位置范围和扭矩上限
```

### `probe(bus, stop)`

```text
验证硬件
连续采样夹爪位置
要求位置稳定、处于 1850~2100 ticks 的半开区间
要求原目标寄存器为 0
再次立即读取当前位置，确认仍稳定
写入 Goal_Position = 当前 Present_Position
读回首次 Torque_Enable
finally：无论写入是否返回异常，都写 Torque_Enable=0 并读回确认
再次读取实际位置和目标，验证写入结果
```

### `main()`

```text
要求在本地交互终端运行且使用指定从臂
打印危险提示
只有输入 TEST6 才继续
安装 Ctrl+C/终止信号
打开环境和只读总线，执行 probe
```
