# 使用仿真环境

## 前提条件

使用仿真环境仅需少量准备工作。每种机器人需要一个配置文件、一个启动文件以及一个可正常工作的 CoppeliaSim 模型和 URDF 文件。目前支持 Franka Emika Panda 和 Universal Robots。

验证配置文件位于正确的文件夹中，并包含以下必要字段：`ptp_motion_generator`、`lin_motion_generator`、`joint_names`、`arm_id`、`gripper_names` 和 `tcp_name`。此处使用的关节名称必须与 URDF 文件和 CoppeliaSim 模型中的名称完全一致。

### 添加新机器人

添加新机器人时需考虑以下方面：

**配置文件**
- 使用正确的关节名称定义运动生成器
- 夹爪关节名称必须与 CoppeliaSim 模型匹配

**启动文件**
- `robot_description` 指向机器人的 URDF 模型
- 加载对应的配置文件
- 启动硬件接口节点（以及夹爪节点，按需）
- 使用指定的控制器启动控制器管理器

**URDF 文件**
- `ros_control` 和用于笛卡尔运动的逆运动学求解器均需要 URDF 文件

> 使用新机器人的仿真**不保证稳定或功能完整**。

## 启动流程

仿真使用 CoppeliaSim 软件。操作顺序至关重要，**CoppeliaSim 必须在控制框架之前准备好**。

1. 在 PC 上执行：

   ```
   cont
   ```

   启动开发容器。打开 VS Code，选择左侧边栏的 Docker 扩展，右键点击正在运行的容器（simrosframework:latest），选择 "Attach Visual Studio Code"。现在可以开始开发代码。构建项目可使用：

   ```
   catkin build
   ```

   如需重新构建容器镜像（用于更新），可使用：

   ```
   contbuild
   ```

2. 打开终端，切换到 CoppeliaSim 文件夹：

   ```
   cd ~/coppelia_sim
   ```

   启动软件：

   ```
   ./coppeliaSim.sh
   ```

3. 启动 BlueZero 服务端：点击 Modules > Connectivity > b0 remote API server。（如需启用自动启动，在 CoppeliaSim 文件夹中打开 `lua/b0RemoteApiServer.lua`，编辑 `sysCall_info()` 函数，将 `autoStart` 设为 `true`）

4. 从本框架的 model 文件夹中选择机器人（**不要使用 CoppeliaSim 自带的模型浏览器中的模型！这些模型不能保证正常工作**）。目前可在 Franka Emika Panda 和 Universal Robot（UR3、UR5）模型之间选择，只需确保配置文件与所选机器人匹配。

5. 运行以下命令：

   ```
   rosrun rf_robot_control node
   ```

   启动控制 GUI，以及：

   ```
   roslaunch rf_coppelia_interface YOUR_ROBOT.launch
   ```

   启动硬件接口和控制器管理器。可指定是否使用夹爪，默认为 Panda 时 `gripper:=true`，Universal 时 `false`。

6. 当 GUI 显示机器人模式为 **other**（黄色）时，即可对仿真进行控制。建议将模式切换为 `Simulation` 以获得额外功能。
