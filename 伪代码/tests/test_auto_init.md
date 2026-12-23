# `tests/test_auto_init.py`

## 模块职责

用 `FakeFollower` 替代真实总线，验证夹爪预载流程的关键安全约束；不会打开串口。

### `FakeFollower`

```text
构造六个虚拟电机、校准范围和寄存器字典
sync_read/read 返回虚拟寄存器
write 记录写入并更新寄存器
模拟 Goal_Position 写入可能打开 Torque_Enable
```

### `InitializationTest.test_preview_ignores_zero_goal_and_never_writes`

验证只读快照可以接受目标寄存器为 0，但不产生任何写入。

### `test_preload_uses_live_position_and_disables`

改变当前位置，要求预载写入最新位置，然后关闭扭矩。

### `test_lost_write_ack_still_disables`

模拟目标写入后 ACK 丢失，要求仍执行扭矩关闭。

### `test_invalid_start_never_writes`

逐项模拟扭矩已开、故障、位置越界、目标非零、模式错误、扭矩上限异常，要求全部在写入前拒绝。

### `test_interrupted_or_moving_never_writes`

模拟操作者取消或位置在确认前变化，要求不写任何目标。
