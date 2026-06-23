## 环境要求

首先，下载并解压 [CoppeliaSim](https://www.coppeliarobotics.com/downloads)。

本框架在 Ubuntu 18.04 下开发，建议下载对应版本。

框架与 CoppeliaSim 之间的通信通过 [BlueZero 连接](https://github.com/CoppeliaRobotics/bluezero) 实现。它是一个轻量级的服务端/客户端方案，用于节点间快速消息传输。在此架构中，CoppeliaSim 充当**服务端**，框架建立**客户端**。首先需在服务端和客户端两侧启用 BlueZero API。

**服务端**

确保 `libsimExtB0.so` 文件位于 CoppeliaSim 文件夹中并在启动时成功加载。可通过以下两种方式之一实现：

- 手动启动：通过 Add-Ons > B0RemoteApiServer

  **或**

- 自动启动：在 CoppeliaSim 文件夹中打开 `lua/b0RemoteApiServer.lua`，编辑 `sysCall_info()` 函数，将 `autoStart` 设为 `true`，然后重启 CoppeliaSim

**客户端**

**以下步骤仅在不使用 rf_robot_control 框架时需要执行**

- 从 CoppeliaSim 文件夹中，将以下文件和文件夹复制到你的项目中：

  - `programming/b0remoteApiBindings/cpp/b0RemoteApi.h`
  - `programming/b0remoteApiBindings/cpp/b0RemoteApi.cpp`
  - `programming/b0remoteApiBindings/cpp/msgpack-c/include`
  - `programming/blueZero/include/b0/bindings`

  或在 `CMakeLists.txt` 中相应地链接这些文件夹。

- 在 `CMakeLists.txt` 中链接 `libb0.so` 库：

  ```cmake
  find_library(b0lib b0)
  target_link_libraries(NAME_OF_PROJECT ${b0lib})
  ```

在 CoppeliaSim 主文件夹的终端中执行以下命令，以复制并链接 BlueZero API 库：

```
sudo cp libb0.so /usr/local/lib/libb0.so
ldconfig -n -v /usr/local/lib
```

如果你克隆了本项目，以上所有步骤均已完成。但如果在新版 CoppeliaSim 中遇到问题，重新执行上述步骤可能有助于解决。本框架已在 CoppeliaSim 4.2.0 版本、Ubuntu 18.04 和 20.04 上完成测试。
