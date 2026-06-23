# RF Robot Framework

## 关于 RFRobotFramework

RFRobotFramework 是一个单一的 ROS 节点，封装了 `franka_ros` 和 `ros_control`，并提供图形化用户界面以提供额外的实用功能，如任务点和关节构型的示教、程序的快速启动、错误复位等。与典型的 ROS 架构一致，各组件可分布在多台机器上运行。按照汉诺威莱布尼茨大学自动控制研究所的典型实验室配置，`franka_ros` 和 `ros_control` 部分运行在直连 Franka 主控制器的 Intel NUC 上。

## Franka 机器人准备

### 实时内核
为使用 `libfranka` 控制机器人，工作站 PC 上的控制程序必须在 `PREEMPT_RT` 内核下以实时优先级运行。本节描述如何为内核打补丁以支持 `PREEMPT_RT` 并创建安装包。内核编译可能需要数小时。更多详情请参见 [Linux 内核文档](https://www.kernel.org/signature.html)。

1. 安装实时内核所需的依赖：

   ```
   sudo apt-get install build-essential bc curl ca-certificates gnupg2 libssl-dev lsb-release libelf-dev bison flex dwarves zstd libncurses-dev
   ```

2. 根据你的 Ubuntu 版本，使用 curl 下载源文件：

   对于 `Ubuntu 18.04`（已测试内核版本 5.4.19）：

   ```
   curl -SLO https://www.kernel.org/pub/linux/kernel/v4.x/linux-4.14.12.tar.xz
   curl -SLO https://www.kernel.org/pub/linux/kernel/v4.x/linux-4.14.12.tar.sign
   curl -SLO https://www.kernel.org/pub/linux/kernel/projects/rt/4.14/older/patch-4.14.12-rt10.patch.xz
   curl -SLO https://www.kernel.org/pub/linux/kernel/projects/rt/4.14/older/patch-4.14.12-rt10.patch.sign
   ```

   对于 `Ubuntu 20.04`（已测试内核版本 5.9.1）：

   ```
   curl -SLO https://www.kernel.org/pub/linux/kernel/v5.x/linux-5.9.1.tar.xz
   curl -SLO https://www.kernel.org/pub/linux/kernel/v5.x/linux-5.9.1.tar.sign
   curl -SLO https://www.kernel.org/pub/linux/kernel/projects/rt/5.9/patch-5.9.1-rt20.patch.xz
   curl -SLO https://www.kernel.org/pub/linux/kernel/projects/rt/5.9/patch-5.9.1-rt20.patch.sign
   ```

3. 解压文件：

   ```
   xz -d *.xz
   ```

4. 验证文件完整性（可选但推荐）

   `.sign` 文件可用于验证下载文件是否损坏或被篡改。可使用 `gpg2` 验证 `.tar` 压缩包：

   ```
   gpg2 --verify linux-*.tar.sign
   gpg2 --verify patch-*.patch.sign
   ```

   若输出类似以下内容：

   ```
   $ gpg2 --verify linux-*.tar.sign
   gpg: assuming signed data in 'linux-4.14.12.tar'
   gpg: Signature made Fr 05 Jan 2018 06:49:11 PST using RSA key ID 6092693E
   gpg: Can't check signature: No public key
   ```

   需先下载签名者的公钥。如上所示密钥 ID 为 `6092693E`，可从密钥服务器获取：

   ```
   gpg2 --keyserver hkp://keyserver.ubuntu.com:80 --recv-keys 6092693E
   ```

   类似地获取补丁的密钥：

   ```
   gpg2 --keyserver hkp://keyserver.ubuntu.com:80 --recv-keys 2872E4CC
   ```

   下载密钥后即可验证源文件。以下是正确输出的示例：

   ```
   $ gpg2 --verify linux-*.tar.sign
   gpg: assuming signed data in 'linux-4.14.12.tar'
   gpg: Signature made Fr 05 Jan 2018 06:49:11 PST using RSA key ID 6092693E
   gpg: Good signature from "Greg Kroah-Hartman <gregkh@linuxfoundation.org>" [unknown]
   ...
   ```

5. 编译内核

   确认文件下载无误后，解压源代码并应用补丁：

   ```
   tar xf linux-*.tar
   cd linux-*/
   patch -p1 < ../patch-*.patch
   ```

   将当前引导的内核配置复制为新的实时内核默认配置：

   ```
   cp -v /boot/config-$(uname -r) .config
   ```

   使用该配置进行构建配置：

   ```
   make olddefconfig
   make menuconfig
   ```

   第二条命令将打开终端配置界面，用于配置抢占模型。使用方向键导航至 `General Setup > Preemption Model`，选择 `Fully Preemptible Kernel (Real-Time)`。

   然后导航至 `Cryptographic API > Certificates for signature checking`（列表最底部）> `Provide system-wide ring of trusted keys > Additional X.509 keys for default system keyring`。从提示中移除 `debian/canonical-certs.pem`，点击 OK。将此配置保存到 `.config` 并退出 TUI。

   之后即可编译内核：

   ```
   make -j$(nproc) deb-pkg
   ```

   最后安装新生成的安装包。具体名称取决于你的环境，需找到不带 `dbg` 后缀的 headers 和 images 包进行安装：

   ```
   sudo dpkg -i ../linux-headers-*.deb ../linux-image-*.deb
   ```

6. 验证新内核

   重启系统。Grub 引导菜单现在应允许选择新安装的内核。使用 `uname -a` 命令查看当前运行的内核，其输出应包含字符串 `PREEMPT RT` 及所选的版本号。此外，`/sys/kernel/realtime` 应存在且包含数字 `1`。

7. 允许用户为进程设置实时权限

   `PREEMPT_RT` 内核安装并运行后，创建一个名为 `realtime` 的组，并将控制机器人的用户添加到该组：

   ```
   sudo addgroup realtime
   sudo usermod -a -G realtime $(whoami)
   ```

   然后在 `/etc/security/limits.conf` 中为 `realtime` 组添加以下限制：

   ```
   @realtime soft rtprio 99
   @realtime soft priority 99
   @realtime soft memlock 102400
   @realtime hard rtprio 99
   @realtime hard priority 99
   @realtime hard memlock 102400
   ```

### Docker 容器
本仓库包含一个预装所有必要依赖的 Docker 镜像的 Dockerfile。它将仓库从宿主机直接挂载，因此编辑操作不会在容器终止后被重置。

按照[此教程](https://docs.docker.com/desktop/install/ubuntu/)安装 Docker 容器。

本框架也可不使用 Docker 容器运行。如选择这种方式，请按照[此处](@ref tutorials/Framework/docker.md)的额外安装说明操作。

## UR 机器人准备

##### 已测试版本 5.7.0.90932

首先从[此处](https://www.universal-robots.com/download/?option=66136#section41511)下载 UR 软件并保存到 home 目录。切换到 home 目录并解压到 home 根目录：

```console
cd ~
tar xvzf [FILE NAME]
cd ursim-5.X.X.XXXXX
./install.sh
```

现在可通过终端直接启动软件：

```console
cd ..
sudo ursim-5.X.X.XXXXX/start-ursim.sh
```

### 在 URSim 中启用 Modbus 服务器

默认情况下 Modbus 服务器已激活。如果未激活，使用文本编辑器打开安装文件夹中的 `starturcontrol.sh` 文件。

将以下行：

```console
HOME=$SCRIPT_DIR $SCRIPT_DIR/URControl &>$SCRIPT_DIR/URControl.log &
```

修改为：

```console
echo <linux_password> | sudo -S HOME=$SCRIPT_DIR $SCRIPT_DIR/URControl &>$SCRIPT_DIR/URControl.log &
```

其中 `<linux_password>` 为 Linux 的登录密码。

### 安装 URCaps "externalcontrol"

按以下步骤操作：

1. 启动 URSim 后，点击右上角的汉堡菜单
2. 选择 "Settings"
3. 在左侧菜单中点击 "System"
4. 选择 "URCaps"
5. 在此可查看所有已安装和激活的 URCaps。点击窗口中的加号添加 URCaps
6. 系统将导航至 `cd /`。选择你的 URCaps 文件并点击打开
7. 重启 URSim

### 仿真完整启动指南

```console
cd ursim-X.X.X.XXXXX/
sudo ./start-ursim.sh
```

在 URSim 的程序窗口中选择 "Installation" > "URCaps" > "External Control"，将 IP 改为 `192.168.0.XX`（应为你本机的 IP 地址）。

点击左下角红色按钮启动机器人。在新窗口中选择 ON，等待启动完成后点击 start。

回到终端：

```console
roslaunch ur_calibration calibration_correction.launch \
robot_ip:=<robot_ip> kinematics_config:="${HOME}/robot_calibration.yaml"

rosrun rf_robot_control ur_adapter
```

现在仿真可由 franka-ros-framework 控制。

## PC 准备

1. 创建新工作空间：

   ```
   mkdir -p ~/catkin_ws/src
   ```

2. 切换目录：

   ```
   cd ~/catkin_ws/src
   ```

3. 克隆仓库：

   ```
   git clone -b master https://gitlab.uni-hannover.de/roboterfabrik/rf_robot_framework.git .
   ```

4. 在宿主机上，将 `ros_ips.txt` 中的 IP 修改为正确的 `ROS_MASTER_URI`（如使用 NUC 则为 NUC 的 IP，否则选择一台 PC 作为 ROS master）和宿主机的 `ROS_IP`。（注意 `ros_ips.txt` 末尾必须有一行空行）

5. 在 `container_preparation.sh` 第 6 行将 `PATH` 改为你的 home 目录路径，同样在 `kernel_preparation.sh` 第 12 行做相应修改。

6. 确保仓库已克隆到 `~/catkin_ws/src`（宿主机上），然后执行脚本：

   ```
   ./host_preparation.sh
   ./kernel_preparation
   ```

   重启系统：

   ```
   sudo reboot
   ```

   之后执行：

   ```
   ./pull_docker_image.sh
   ```

   如果你无法访问 GitLab Docker 仓库或希望自行构建容器镜像，可运行 `contbuild` 替代 `./pull_docker_image.sh`。
