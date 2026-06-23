# 无 Docker 环境下的额外安装步骤

### ROS
根据你的 Ubuntu 版本安装 [ROS](https://wiki.ros.org/ROS/Installation)。

### 安装依赖包

使用 apt 安装 `franka_ros` 和 `libfranka`：

```
sudo apt install ros-noetic-franka-ros ros-noetic-libfranka
```

为使笛卡尔运动生成器正常工作，需要使用一个 Simulink 插件。对应的库文件已包含在本仓库中，需按以下方式安装：

```
cd rf_cartesian_motion_generator/plugins/mogen_p2p
sudo cp libmogen_p2p.so /usr/local/lib/libmogen_p2p.so
ldconfig -n -v /usr/local/lib
```
