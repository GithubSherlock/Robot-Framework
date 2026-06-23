# 二维码追踪器（QR Tracker）

## 概述

本包提供二维码检测与定位功能，基于 [vision_visp](http://wiki.ros.org/vision_visp) 库中的 [visp_auto_tracker](http://wiki.ros.org/visp_auto_tracker) 实现。包内包含启动文件与参数配置文件，可同时启动追踪节点与相机驱动。

## 依赖

使用前需安装以下依赖：

- [visp_auto_tracker](http://wiki.ros.org/visp_auto_tracker) — 二维码视觉追踪
- [realsense_ros](https://github.com/IntelRealSense/realsense-ros) — Intel RealSense 相机驱动

## 启动方式

在 catkin 工作空间中编译本包后执行：

```bash
roslaunch qr_tracker camera_and_tracker.launch
```

## 参数配置

- 相机参数：在 launch 文件中修改
- 二维码追踪参数：在 `tracker_models/pattern.cfg` 中调整
