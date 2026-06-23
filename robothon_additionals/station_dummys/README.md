# 工站模拟器（Station Dummys）

## 概述

本包提供两个 Action Server 节点，用于在 wabco 实验室环境中模拟工作站的运行行为，便于在无实际硬件的情况下进行机器人程序的开发与测试。

## 模拟工站

### 激光打标站（Laser Station）
- 模拟对 ESC（电子稳定控制器）进行激光打标操作
- 始终返回操作成功
- 操作耗时约 10 秒

### EOL 测试站（EOL Test Station）
- 模拟 ESC 终检测试流程
- 约 20% 概率返回测试不通过
- 操作耗时约 14 秒

## Action 返回值说明

| 返回值 | 含义 |
|--------|------|
| 1 | Action 执行成功，但操作本身未成功 |
| 2 | Action 执行成功，且操作本身成功 |

## 反馈主题

节点通过 `feedback` 主题实时发布剩余操作时间，可用于调度优化。

## 启动方式

编译包后执行：

```bash
roslaunch station_dummys stations.launch
```

该命令将同时启动两个 Action Server，并通过 ROS 接口对外提供服务。可使用 `rqt_graph` 查看节点拓扑结构。

## 在代码中使用

参考 `src/template.cpp` 中的 Action Client 示例，将其复制到机器人程序中并根据需求修改回调函数。

> **注意**：使用前需在机器人程序的 `CMakeLists.txt` 和 `package.xml` 中添加对 `actionlib` 的依赖。

## 参考资料

- [actionlib::SimpleActionClient API](https://docs.ros.org/en/diamondback/api/actionlib/html/classactionlib_1_1SimpleActionClient.html)
- [ROS actionlib 教程](http://wiki.ros.org/actionlib_tutorials)
