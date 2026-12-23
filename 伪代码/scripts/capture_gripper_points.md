# `scripts/capture_gripper_points.py`

## 模块职责

在扭矩关闭时采集夹爪全闭、半开、全开和半开复测的原始 ticks，建立夹爪三点映射的原始依据。不写任何寄存器。

### `sample(bus)`

```text
连续读取 10 次夹爪位置，每次间隔约 35 ms
如果最大最小差超过 5，认为姿态不稳定
否则返回中位数并四舍五入
```

### `capture(bus, measure_mm=False)`

```text
确认夹爪电机 ID 是 6
打印校准范围和现场安全提示
依次要求操作者摆到 closed、half、open、half_repeat
每次回车后采样稳定 ticks
可选地要求输入闭合/打开的毫米间距
检查四个点在校准范围内，半开点位于两端之间
生成报告：端口、偏移、范围、原始 ticks、重复点差值和是否可用于运动
写入 outputs/gripper-points-时间.json
明确提示：当前只记录，尚未写入控制映射
```

### `main()`

解析 `--measure-mm`，创建仿真环境，以只读方式连接总线，执行采集，最后关闭环境。
