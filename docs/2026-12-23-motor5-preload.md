# SO101 从臂 5 号：目标写入后提前使能验证
日期：2026-12-23。Thor，STS3215，电机 5（wrist_roll）。只进行一次同值写入，未主动写入 Torque_Enable=1。

**结果：5 号在目标写入后报告扭矩状态 0 → 1，主动关闭后回到 0。** 初次同步读为 0 并不足以证明目标预载一直不使能。把目标写入视为可能立即出力的操作。不要取消保护或自动重试。没有测量实际输出力矩。

基线：24 组采样六轴位置不变，扭矩与故障状态均为 0。5 号实际和旧目标都是 2101 格。只写了一次 5 号 Goal_Position（地址 42），值 2101。同步读和单独读均为 Torque_Enable（地址 40）。

| 从本次操作开始的毫秒数 | 操作和结果 |
| --- | --- |
| 0.152 | 同步写入 5 号目标返回 |
| 1.032 | 同步读返回，六轴均为 0 |
| 1.310 | 单独读 5 号返回 1 |
| 1.594 | 5 号关闭扭矩写入收到应答 |
| 2.442 | 同步读六轴均为 0 |

以上为主机计时，不能推断内部切换的确切时刻。全部 19 个收发帧的长度、校验和一致。5 号回包依次为 FF FF 05 03 00 00 F7、FF FF 05 03 00 01 F6、关断后 FF FF 05 03 00 00 F7。这说明状态变化来自设备回包，不是界面或 LeRobot 把 0 显示成 1。单次试验不能区分固件内部触发条件与两种读取方式的时序差异，不能外推到所有电机。

100 ms 后与独立只读复查均确认扭矩和故障状态为 0，5 号位置仍为 2101。未修改控制代码，没有重启实机控制。

## 原始记录

时间单位 ms。TX 时间为主机开始调用写入，RX 为读到数据的时间。一个回包可能分两次读出。

```text
BASELINE {'shoulder_pan': 2118, 'shoulder_lift': 1461, 'elbow_flex': 2840, 'wrist_flex': 2841, 'wrist_roll': 2101, 'gripper': 1955} {'shoulder_pan': 2117, 'shoulder_lift': 1463, 'elbow_flex': 2840, 'wrist_flex': 2841, 'wrist_roll': 2101, 'gripper': 1955} spread {'shoulder_pan': 0, 'shoulder_lift': 0, 'elbow_flex': 0, 'wrist_flex': 0, 'wrist_roll': 0, 'gripper': 0}
0.152 goal sent once 2101
1.032 sync {'shoulder_pan': 0, 'shoulder_lift': 0, 'elbow_flex': 0, 'wrist_flex': 0, 'wrist_roll': 0, 'gripper': 0}
1.31 direct 1
1.594 off write acknowledged 0
2.442 off verify {'shoulder_pan': 0, 'shoulder_lift': 0, 'elbow_flex': 0, 'wrist_flex': 0, 'wrist_roll': 0, 'gripper': 0}
0.078 TX fffffe07832a0205350809
0.167 TX fffffe0a82280101020304050637
0.531 RX ffff01030000
0.537 RX fb
0.624 RX ffff02030000
0.628 RX fa
0.727 RX ffff03030000
0.732 RX f9
0.832 RX ffff04030000
0.836 RX f8
0.925 RX ffff05030000
0.929 RX f7
1.02 RX ffff06030000
1.024 RX f6
1.041 TX ffff0504022801cb
1.302 RX ffff05030001
1.306 RX f6
1.326 TX ffff0504032800cb
1.591 RX ffff050200f8
1.602 TX fffffe0a82280101020304050637
1.935 RX ffff01030000
1.939 RX fb
2.03 RX ffff02030000
2.043 RX fa
2.139 RX ffff03030000
2.142 RX f9
2.237 RX ffff04030000
2.24 RX f8
2.394 RX ffff05030000
2.397 RX f7
2.429 RX ffff06030000
2.432 RX f6
AFTER {'shoulder_pan': 2118, 'shoulder_lift': 1461, 'elbow_flex': 2840, 'wrist_flex': 2841, 'wrist_roll': 2101, 'gripper': 1955} goals {'shoulder_pan': 2117, 'shoulder_lift': 1463, 'elbow_flex': 2840, 'wrist_flex': 2841, 'wrist_roll': 2101, 'gripper': 1955} all torque/status verified 0
```
