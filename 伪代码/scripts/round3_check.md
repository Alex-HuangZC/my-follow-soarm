# `scripts/round3_check.py`

## 模块职责

对腕部和夹爪两轴做只读对齐检查，确认位置稳定、存储目标和实际反馈一致后，才允许进入 MuJoCo 等待 ARM。

## `main()`

```text
解析 --six-axis
默认检查 wrist_roll + gripper；带 --six-axis 时检查全部六轴
创建环境、加载本地映射、只读连接从臂
验证电机型号、固件、夹爪校准和映射
循环：
  读取姿态
  第一次记录 reference
  用 check_stored_goals 检查实际/目标/参考姿态差异
  如果失败，稳定计数清零
  如果通过且六次采样变化很小，稳定计数加一
  显示当前寄存器状态
  连续达到 6 次后返回，表示可以启动 MuJoCo
  每 0.2 秒重复
Ctrl+C 时由外层清理环境
```
