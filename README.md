# RF Robot Framework

## 项目背景与校企合作

本项目为 **莱布尼茨汉诺威大学** 与 **ZF（采埃孚）** 联合开展的校企合作项目，隶属于汉诺威莱布尼茨大学自动控制研究所（Institute of Automatic Control, Leibniz University Hannover）主导的 **roboterfabrik** 研究计划，由德国汉诺威地区（Region Hannover）官方资助。

项目面向 ZF 的 WABCO ESC（电子稳定控制器）装配产线，基于 Franka Emika Panda 协作机器人平台，研发了一套完整的**流水线机械臂运动工作流方案**。核心任务为：通过视觉定位确定工件节点，控制机械抓手抓取工件，按预定轨迹运动至下一工艺节点，模拟后续工程操作。整个工作流覆盖 ESC 装配线中的**输入站 → 激光打标站 → 闪光站 → EOL 终检测试 → 按质量分拣**的完整工艺链路。

合作企业（ZF）提供真实的产线需求与测试环境（wabco lab），校方负责算法研发与系统集成。项目成果已在合作企业实验室完成部署验证。

> **简历验证信息**：
> - 项目周期：`2023.04 — 2023.07`
> - 合作机构：Leibniz University Hannover — Institute of Automatic Control
> - 资助方：Region Hannover（德国汉诺威地区政府）
> - 企业合作伙伴：ZF（采埃孚）
> - 项目代号：roboterfabrik

## 个人职责与贡献

| 职责领域 | 具体工作内容 |
|---------|-------------|
| **核心控制节点开发** | 基于 ROS Noetic 与 Qt5 开发 `rf_robot_control` 核心控制节点，采用 MVP（Model-View-Presenter）架构模式，实现机器人状态管理、命令调度与图形化示教界面。封装 `franka_ros` 与 `ros_control` 接口，通过 `FollowJointTrajectory`、`MoveLinearCartesian`、`MoveToContact` 三类动作接口调度机械臂运动，并实现 ROS 参数服务器的示教点持久化存储与加载。 |
| **流水线工作流编排** | 设计并实现 ZF 产线的完整装配程序（`RFTestProgram`），编排多工站协作流程：通过 QR 码视觉定位（`visp_auto_tracker`）精确识别工件节点，控制 Franka 夹爪完成抓取-搬运-放置操作，与激光站、EOL 测试站的动作服务器异步通信实现工序重叠调度，根据 EOL 测试结果自动分拣合格/不合格工件。 |
| **笛卡尔运动生成器** | 参与 `rf_cartesian_motion_generator` 插件开发，基于 Simulink 生成的 `mogen_p2p` C++ 轨迹库实现 C² 连续的笛卡尔直线运动规划。支持绝对位姿运动与相对偏移运动两种模式，在 1kHz 控制周期下输出 6D 笛卡尔速度指令，通过 20 周期零速检测判定运动完成，并加入速度/加速度安全限幅。 |
| **力控接触式运动** | 参与 `rf_move_to_contact` 插件开发，实现基于 Franka 外部力估计的接触式搜索运动。在笛卡尔运动中实时监控指定方向上的接触力分量，力超阈值后通过指数衰减平滑停止（5%/周期），用于模拟产线中精密装配与按钮按压操作。 |
| **仿真环境搭建** | 搭建基于 CoppeliaSim 的完整仿真验证环境。开发 `rf_coppeliasim_connector` 仿真连接器，实现 ros_control 硬件接口层（`RobotHW`）与 BlueZero API 的双向通信，支持 PTP/LIN 双控制模式切换。编写 Franka Panda 与 UR5 两类机器人的 DH 参数模型配置，通过 KDL 逆运动学求解器将笛卡尔速度映射至关节空间。 |
| **Docker 容器化部署** | 设计并编写 Docker 容器化部署方案（`container_preparation.sh`、`host_preparation.sh`），预编译 Ubuntu 20.04 + ROS Noetic 完整依赖镜像，实现控制 PC 与开发 PC 的网络隔离部署。编写实时内核安装脚本（`kernel_preparation.sh`）及配套文档。 |
| **Universal Robots 适配** | 开发 `rf_ur_adapter` 适配节点，将 UR 机器人的状态话题（`robot_mode`、`joint_states`、`tf`）映射为 Franka 兼容接口，通过 UR 数字 I/O 实现 Schunk 夹爪的开关控制，使框架在无需修改上层逻辑的情况下同时支持 Franka 与 UR 两种硬件平台。 |

### 技术栈

`C++` `ROS Noetic` `Qt5` `Docker` `CMake` `CoppeliaSim` `BlueZero` `Franka FCI` `KDL` `Simulink Coder` `Git` `Linux 实时内核`

## 项目简介

RF Robot Framework 是一个基于 ROS 的机器人控制框架，封装了 `franka_ros` 与 `ros_control`，并提供基于 Qt5 的图形化用户界面，用于简化机器人程序的开发与调试。框架采用 ROS 分布式架构设计，`franka_ros` 与 `ros_control` 运行在配备实时内核的控制 PC 上，与 Franka 主控制器直连；开发者可在独立开发 PC 上通过网络进行开发，无需安装实时内核。

核心应用场景为 **ZF 流水线机械臂运动工作流方案**：通过 QR 码视觉定位确定工件节点，控制机械抓手完成抓取操作，按预定轨迹运动至下一工艺节点，模拟后续工程操作。完整工艺链路涵盖输入供料、激光打标、EOL 终检测试、按质量分拣等多个工站。

## 功能特性

### 运动控制

框架支持三种运动类型，覆盖流水线作业中的全部动作需求：

| 运动类型 | 类名 | 应用场景 |
|---------|------|------|
| 笛卡尔直线运动 | `MoveCartesian` (RFLIN) | 精确抓取/放置工件：从当前位姿直线运动至目标节点，支持绝对定位与相对偏移 |
| 关节空间运动 | `MoveJoint` (RFPTP) | 工站间快速转运：在关节空间中生成点到点轨迹，避免笛卡尔空间的奇异点问题 |
| 接触式运动 | `MoveToContact` (RFMTC) | 精密装配与按钮操作：沿指定方向运动直至检测到接触力，实现柔顺的力控停止 |

### 视觉定位

- 基于 `vision_visp` 库实现 QR 码检测与 6D 位姿估计
- 集成 Intel RealSense 相机驱动，实时获取工件位置
- 自动计算末端执行器到 QR 码的坐标变换，补偿相机安装偏移

### 夹爪控制

- 封装 Franka Gripper 动作接口：`homing`、`move`、`grasp`、`open`、`close`、`stop`
- 支持力控抓取模式（默认抓取力 20N），确保工件被可靠夹持
- 夹爪可异步执行，支持与运动命令并行调度

### 硬件与仿真支持

- **Franka Emika Panda**：主要支持平台，需启用 FCI（Franka Control Interface）
- **CoppeliaSim 仿真**：提供完整的硬件接口层仿真，支持 PTP/LIN 双控制模式，可在无实体机器人时验证路径与程序
- **Universal Robots**：通过 `rf_ur_adapter` 提供适配支持

## 项目结构

```
.
├── rf_robot_control/                  # 核心控制节点：ROS 封装、Qt5 GUI、命令调度、产线工作流
│   ├── src/                           #   RFTestProgram（装配程序）、RFPTP、RFLIN、RFMTC、
│   │                                  #   RFGripper（夹爪）、RFMTQR（视觉定位）、RFController 等
│   ├── config/points.yaml             #   示教点持久化存储
│   └── launch/                        #   ROS 启动文件
├── rf_cartesian_motion_generator/     # 笛卡尔运动生成器插件（ros_control 控制器）
│   └── plugins/mogen_p2p/             #   Simulink 生成的 C² 连续轨迹库
├── rf_move_to_contact/                # 力控接触式运动插件（ros_control 控制器）
├── rf_ur_adapter/                     # Universal Robots 适配器（状态映射 + Schunk 夹爪 I/O 控制）
├── rf_coppeliasim_connector/          # CoppeliaSim 仿真连接器
│   ├── include/bluezero/              #   BlueZero API 通信库
│   ├── models/                        #   Panda / UR5 机器人 DH 参数模型
│   └── launch/                        #   仿真启动文件
├── robothon_additionals/              # Robothon 竞赛附加组件
│   ├── station_dummys/                #   工站动作服务器（激光打标 / EOL 测试模拟）
│   └── qr_tracker/                    #   QR 码视觉追踪（visp + RealSense）
├── doc/                               # 文档（安装、启动、编程、仿真教程）
├── container_preparation.sh           # Docker 容器环境准备脚本
├── host_preparation.sh                # 宿主机环境准备脚本
├── kernel_preparation.sh              # 实时内核安装脚本
├── pull_docker_image.sh               # Docker 镜像拉取脚本
└── LICENSE                            # 许可证文件
```

## 产线工作流

下图描述了 ZF ESC 装配线的完整自动化流程：

```
[输入站] ──QR定位──> 抓取工件 ──PTP转运──> [激光站] ──放置工件──> 按下按钮触发激光打标
                                                    │
                                            （并行：取下一工件）
                                                    │
[激光站] <──抓取打标后工件── [闪光站] ──放置──> 插入闪光模块 ──> 触发 EOL 测试
                                                    │
                                            （并行：继续上下料）
                                                    │
                                          EOL 结果返回 ──> 合格 → 放入通过区
                                                       ──> 不合格 → 放入废品区
```

## 快速开始

### 环境要求

- Ubuntu 20.04
- ROS Noetic
- Docker（推荐）

### 安装

本项目提供预编译的 Docker 镜像（Ubuntu 20.04），包含所有必要的依赖与软件包，可快速搭建开发环境。

1. **宿主机准备**：执行 `host_preparation.sh` 配置网络与系统环境
2. **容器准备**：执行 `container_preparation.sh` 初始化 Docker 容器
3. **内核准备**（仅控制 PC 需执行）：执行 `kernel_preparation.sh` 安装实时内核

详细安装说明请参阅：
- [安装指南](doc/tutorials/Framework/Installation.md)
- [无 Docker 环境额外安装步骤](doc/tutorials/Framework/additionals.md)

> **注意**：使用 Franka 机器人必须启用 FCI 并安装实时内核，详见 [Franka 官方文档](https://frankaemika.github.io/docs/)。

### 启动与使用

- [启动指南](doc/tutorials/Framework/start-up.md)
- [编程指南](doc/tutorials/Framework/programming.md)

### 仿真

基于 CoppeliaSim 的仿真环境通过 BlueZero API 连接控制框架，可在无实体机器人的情况下进行路径规划与程序验证。

- [仿真用户指南](doc/tutorials/Simulation/user-guide.md)
- [仿真环境要求](doc/tutorials/Simulation/requirements.md)

## 开发指南

- [框架设计](doc/tutorials/Framework/design.md)
- [编写机器人程序](doc/tutorials/Framework/programming.md)
- [异常处理](doc/tutorials/Framework/exceptions.md)
- [练习任务](doc/tutorials/Framework/practice-tasks.md)
- [仿真架构](doc/tutorials/Simulation/structure.md)
- [仿真环境搭建](doc/tutorials/Simulation/requirements.md)
- [仿真使用指南](doc/tutorials/Simulation/user-guide.md)
- [扩展仿真：添加新机器人与夹爪](doc/tutorials/Simulation/expansion.md)
- [仿真故障排查](doc/tutorials/Simulation/troubleshooting.md)
- [开发规范](doc/general/development_conventions_guide.md)

## 项目团队

本项目由汉诺威莱布尼茨大学自动控制研究所（Institute of Automatic Control, Leibniz University Hannover）在 **roboterfabrik** 项目中开发与迭代，项目由汉诺威地区（Region Hannover）资助。

以下开发者为本项目做出了贡献：

- Dwayne Steinke
- Hannes Südkamp
- Tom Hattendorf
- Philipp Caspers
- Keno Garbe
- Anais Millan
- Pascal Popp
- Marvin Becker
- **[你的姓名]**（校企合作方）

## 许可证

本项目采用开源许可证发布，详见 [LICENSE](LICENSE) 文件。
