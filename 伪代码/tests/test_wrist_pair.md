# `tests/test_wrist_pair.py`

## 模块职责

使用 `PairBus` 假总线测试腕部/夹爪及六轴跟随状态机。测试不打开真实串口；MuJoCo 只加载本地模型。

### `PairBus`

```text
构造六个虚拟电机、位置、目标、扭矩和校准
sync_read 模拟归一化/原始寄存器读取
write 只允许测试中应当出现的写入
sync_write 模拟：
  Goal_Position 预载
  六轴 Torque_Enable 全关
并把每次写入记录在 writes
```

## `FollowGuardTest`

### `test_60hz_slew_preserves_average_speed`

验证半速分摊函数 60 个周期的累计步长等于允许值的一半，且单周期不超过两格。

### `test_slew_tapers_before_hold`

验证跟随误差越接近 HOLD 阈值，步长逐步变小；夹爪使用专门步长。

### `test_motor_3_transient_freezes_all_then_recovers`

模拟 3 号短暂落后，要求先冻结所有轴，误差恢复后再以受限步长恢复，且其他轴可以继续得到正常步长。

### `test_hold_timeout_not_reset_by_noise`

模拟误差在 HOLD 附近抖动，确认微小噪声不会重置 HOLD 超时；超时后必须报错。

### `test_hard_error_without_delay`

确认一开始就超过硬阈值时立即报错，不等待恢复。

### `test_expanded_follow_band_applies_to_all_six_axes`

确认扩大后的跟随带对六个轴都生效。

## `PairTest`

### `setUp`

创建假总线、MuJoCo 环境和本地夹爪映射。

### `test_guide_matches_preload_check`

验证终端对照画面与预载门禁使用相同的容差：在容差内允许，超出则抛 `ArmBlocked`，且不写寄存器。

### `test_moving_jaw_still_blocked`

夹爪在确认期间移动，必须阻止 ARM。

### `test_mirror_follows_moved_pose_without_writes`

测试镜像阶段只更新仿真参考，不写真机。

### `test_motion_cancels_confirmation`

审核或确认过程中姿态变化，确认必须失效。

### `test_preload_only_never_auto_arms`

按 P、A 后只允许写当前目标并关闭扭矩，不能自动打开六轴扭矩。

### `test_mirror_requires_fresh_confirmation_after_preload`

预载之后必须重新 P、A，旧确认不能直接进入 ARM。

### `test_late_power_after_quiet_period_disables_and_locks`

模拟预载后延迟出现扭矩，系统应进入 `PRELOAD FAULT - READ ONLY`，禁止再次 ARM。

### `test_bad_preload_readback_releases_all`

目标读回不一致时必须释放全部扭矩并抛错。

### `test_unexpected_preload_torque_aborts`

预载同步写入期间出现意外扭矩，必须中止并确保全部关闭。

### `test_transient_power_during_goal_write_is_immediately_disabled`

模拟 Goal_Position 写入瞬间开扭矩，要求 finally 立即全轴关闭。

### `test_sync_zero_followed_by_direct_one_is_latched`

模拟某轴在全局关闭后又自行变为 1，必须锁定为 PRELOAD STOPPED，不能主动写 1 再尝试恢复。

### `test_no_retry_after_lost_goal_write_ack`

目标写 ACK 丢失时只执行一次预载，不重试危险写入，随后关闭所有扭矩。

### `test_confirmation_cannot_change_from_preload_to_arm_or_back`

预载计划变化或确认集合不一致时，拒绝执行，要求重新审核。

### `test_stop_after_goal_write_does_not_skip_off`

目标写入后立即取消，仍必须执行全轴扭矩关闭。

### `test_matched_goals_skip_preload`

目标和当前位置已经匹配时跳过目标写入，只保留扭矩关闭检查。

### `test_60_live_uses_clamped_ranges_and_all_axes`

验证当前姿态启动时六轴 +/-60 度范围会受校准、映射、硬跟随余量共同裁剪，并且有效时可以产生目标写入。

### `test_unexpected_motor_1_torque_latches_read_only`

任意轴意外上扭矩都应把状态锁成只读，不能继续测试。

其余测试方法继续覆盖：停止清理、目标重读、异常释放、3 号固定/单独比较、实际/目标 ticks 输出，以及不应对固定关节重复写目标的行为。

## 这组测试的意义

它们不是在验证机械臂能否完成任务，而是在验证“任何异常都优先失能并给出可诊断状态”，尤其覆盖之前出现过的按 A 闪退、目标寄存器为 0、写入 ACK 丢失和电机瞬时失能问题。
