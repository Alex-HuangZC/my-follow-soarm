# `scripts/preview_joints.py`

## 模块职责

加载“MuJoCo 角度 -> 真实机械臂角度”的映射，并在 MuJoCo viewer 中预览目标。连接从臂时只读反馈，绝不写电机寄存器。

### `Target`

保存 actuator 名称、电机 ID、仿真角度、映射后的真实角度、裁剪后的预览角度以及是否触及边界。

### `load_mapping(model, path)`

```text
读取 JSON
获取模型中的 actuator 名称
要求单位为 deg，且配置正好覆盖所有 actuator
要求 motor_id 恰好是 1~6
检查每个关节的限位有效
臂关节检查 direction、scale、offset
夹爪检查三组标定点、仿真输入单调、真实输出单调
按 motor_id 排序并返回
```

### `convert_targets(model, controls, rows)`

```text
对每一行映射：
  从 controls 读取弧度并转成仿真角度
  五个臂关节：真实角度 = direction * scale * 仿真角度 + offset
  夹爪：在三点标定曲线上插值
  将真实角度裁剪到预览限位
  标记插值端点外或发生裁剪的目标
返回 Target 列表
```

### `align_virtual_pose(env, rows, angles)`

```text
把真实反馈角度反解成仿真角度
夹爪用标定曲线反向插值，臂关节用线性反解
将反解角度裁剪到 MuJoCo 控制范围
把 data.ctrl 和对应 qpos 都设置成该姿态
执行 mj_forward
返回发生裁剪的关节名
```

### `print_targets(targets, angles=None, boundary=())`

```text
打印每个 ID、关节、仿真角度、映射角度、预览角度和 CLAMPED 状态
如果有真实反馈，再打印真实角度和启动对齐边界
```

### `run_viewer(env, rows, bus)`

```text
如果有 bus，先读取真实角度并把虚拟模型对齐到真实姿态
启动被动 MuJoCo viewer
循环：
  同步 viewer
  按 30 Hz 读取真实角度（如果连接了从臂）
  每 0.1 秒把 slider 控制转换成目标并打印
  推进一步物理
  按模型时间步休眠
viewer 关闭后返回
```

### `main()`

```text
解析映射文件、反馈配置、反馈速率检查参数
创建仿真环境并加载映射
没有反馈配置：只仿真预览
有反馈配置：用 open_feedback 只读连接
若指定 --feedback-check，运行速率测试；否则打开 viewer
最后释放环境
```
