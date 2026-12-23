# `scripts/arm_start_trace.py`

## 模块职责

记录一次 ARM 过程中的串口读写时序，用于定位“按 A 后闪退、读不到扭矩、使能延迟”等问题。

### `trace_arm_start(bus, joints)`

这是一个上下文管理器。

```text
保存原始 packet.readRx、bus.sync_read、bus.write
记录整体开始时间和事件列表
替换 readRx：如果 SDK 返回非零通信错误，记录电机 ID、寄存器和错误文本
替换 sync_read：记录开始时间、耗时、寄存器名和结果；异常也记录后继续抛出
替换 write：只允许写 Torque_Enable 且关节属于本次测试；其他写入直接拒绝
进入 with 时开始记录
退出 with 时恢复所有原始函数
把事件列表交给调用者
```

### `print_arm_trace(events)`

逐条输出相对整体开始时间、事件耗时、操作名称和返回详情。
