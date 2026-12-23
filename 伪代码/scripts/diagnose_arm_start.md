# `scripts/diagnose_arm_start.py`

## 模块职责

在真正全局 ARM 前做一次极短的五轴扭矩验证，配合 `arm_start_trace` 判断问题发生在哪个读写阶段。

### `diagnose(bus, origins, stop)`

```text
在 trace_arm_start 中进入 armed_joints
armed_joints 只打开五个臂关节的扭矩，不发送运动目标
未停止时读取一次电压
捕获连接或运行异常并打印
无论成功失败，逐电机读取 Torque_Enable
只有六轴都读到 0 才认为安全退出
打印完整 trace
成功且全部关闭 -> 返回 0，否则返回 1
```

### `main()`

```text
加载 MuJoCo 映射和反馈配置
只读读取起始姿态、工作模式和存储目标
要求五个臂关节已经是位置模式，且目标和反馈匹配
关闭总线后等待操作者输入 ARM
重新打开总线执行 diagnose
恢复信号处理器并关闭仿真环境
```
