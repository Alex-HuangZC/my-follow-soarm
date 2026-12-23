# `scripts/so101_pick_place_env.py`

## 模块职责

建立一个六关节 SO101 MuJoCo 任务环境。它只维护仿真数据，不连接串口，也不直接控制真机。

## 常量与初始化

```text
ROOT = 当前项目根目录
SCENE = models/robotstudio_so101/scene_task.xml
关节顺序 = shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper
摄像头 = overhead, wrist_cam
```

### `SO101PickPlaceEnv.__init__(fps=15, physics_substeps=13)`

```text
从 SCENE 加载 MjModel，并创建 MjData
保存帧率和每次动作要推进的物理子步数
通过 actuator 名称找到六个 actuator ID
通过 actuator 绑定的 joint 找到 qpos 地址
找到 target_object 和 target_bin 的 body ID
延迟创建渲染器
调用 reset()
```

### `reset(seed=None)`

```text
如果传入 seed，设置 NumPy 随机种子
重置 MuJoCo 数据
把六个关节放到项目默认启动姿态
把 actuator 目标同步到这组六个 qpos
执行 mj_forward，让派生状态生效
清零步数
返回 observe() 的观测
```

### `step(action)`

```text
把 action 转为浮点数组
要求形状必须是六维
逐轴把目标角度裁剪到 actuator 的 ctrlrange
重复 physics_substeps 次调用 mj_step
步数加一
生成观测
计算成功分数和成功布尔值
返回 (观测, 分数, 成功标志, 步数信息)
```

### `observe()`

```text
返回六关节 qpos 的 float32 拷贝
返回目标物体位置
返回目标盒子位置
```

### `success()`

```text
计算物体和盒子在 XY 平面的距离
要求距离小于阈值且物体高度低于盒子上方阈值
满足则返回 True，否则 False
```

### `render(camera, width=640, height=480)`

```text
如果渲染器不存在或尺寸变化，重新创建 Renderer
切换到指定摄像头
渲染并复制 RGB 图像
返回图像数组
```

### `close()`

```text
如果渲染器存在，释放渲染器
```
