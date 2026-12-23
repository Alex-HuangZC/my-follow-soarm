# `scripts/check_render.py`

## 模块职责

做最小化离屏渲染检查，确认 MuJoCo 模型和两个摄像头都能产出有效 RGB 图像。

## 伪代码

```text
定位 scene_so101_act.xml
创建 outputs 目录
从 XML 加载模型和数据，执行一次 mj_forward
创建 640x480 Renderer
依次渲染 overhead 和 wrist_cam
要求图像形状为 480x640x3 且类型为 uint8
保存 overhead.png 和 wrist.png
打印每张图像的像素标准差
关闭渲染器并打印 RENDER_OK
```
