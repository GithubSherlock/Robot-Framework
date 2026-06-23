# Franka Emika 启动指南

本教程将引导你完成机器人及 RFRobotControl 的启动流程。开发 PC 应已直连机器人，且实时内核应已在运行。

1. 启动 PC 和 Franka 控制器。

2. 在 PC 上：

   使用以下命令打开浏览器：

   ```
   chromium-browser
   ```

   在搜索栏中输入机器人 IP 地址，将打开 Franka Desk 界面，用于解锁/锁定关节及关闭控制器。

3. 在 Desk 界面中：解锁关节。

   机器人会轻微移动。关节解锁后界面颜色将从黄色变为白色。通过右侧菜单进入并点击 `Activate FCI` 激活 Franka Control Interface（FCI）。

4. 在终端中执行：

   ```
   contk
   ```

   此步骤在具备实时能力的 PC 上启动 Docker 容器。

5. 打开新终端并运行：

   ```
   cont
   ```

   此步骤在 PC 上启动 Docker 容器，并构建整个工作空间，包括 `qr_tracker` 和 `station-dummys` 包。

6. 可将文件挂载到 Visual Studio Code 中。

   打开 VS Code，点击左侧菜单的 Docker 扩展。PC 容器启动后，可在左上角的 containers 分类下看到它。左键点击 `[container] rf_robot_framework`，选择 "Attach Visual Studio Code"，将在新窗口中打开工作空间。

   [建议] 通过 Terminal > New Terminal 在 VS Code 中挂载终端，可在容器内打开多个终端标签页。

7. 在运行具备实时能力容器的第一个终端中启动：

   ```
   roslaunch rf_robot_control Panda.launch robot_ip:=<your_robot_ip> load_gripper:=true
   ```

   确保填写正确的机器人 IP。为使此脚本正常工作，启动前机器人关节必须已解锁。

8. 现在已准备就绪，可在 RFRobotControl 中开始开发。在第二个终端中构建项目：

   ```
   catkin build
   ```

   如需重新构建容器镜像（用于更新），可使用：

   ```
   contbuild
   ```

9. 在第二个终端中启动 GUI：

   ```
   rosrun rf_robot_control node
   ```

   RFRobotControl 的 GUI 将打开。你可示教点位或执行已开发的程序。对程序做出修改后，关闭 GUI 并重新执行步骤 7 和 8。如果程序行为不符合预期，很可能是因为未重新构建包。

# UR 启动指南

尽管本框架是为 Franka Emika Panda 机器人开发设计的，但通过适配器的方式可支持其他机器人。这一方法已应用于 Universal Robot UR3。对于 UR，不需要使用第二台 PC，但 PC 需要与 UR 直连。

1. 按下 UR 上的电源按钮。

2. 确保 PC 的 IP 已在 UR 的 External Control URCap 中正确注册（如 192.168.1.47）。

3. 初始化机器人（解锁制动器等）。

4. 在宿主机 PC 上执行：

   ```
   contk
   ```

   启动开发容器。

5. 打开 VS Code，点击左侧菜单的 Docker 扩展。PC 容器启动后，可在左上角的 containers 分类下看到它。左键点击 `[container] rf_robot_framework`，选择 "Attach Visual Studio Code"，将在新窗口中打开工作空间。[建议] 通过 Terminal > New Terminal 挂载终端。

6. 现在可以开始开发代码。构建项目可使用：

   ```
   catkin build
   ```

   如需重新构建容器镜像（用于更新），可使用：

   ```
   contbuild
   ```

7. 运行：

   ```
   roslaunch rf_robot_control UR.launch
   ```

8. 在 UR 上启动 External Control 程序。

9. 运行：

   ```
   rosrun rf_robot_control node
   ```
