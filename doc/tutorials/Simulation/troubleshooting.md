### 常见错误及解决方法

以下列表可能未涵盖所有错误，将持续更新。

#### 1. 无法通过 GUI 控制模型

**可能原因：**
- CoppeliaSim 接口节点未运行，或被单独启动 → 使用对应机器人的启动文件来启动
- b0remoteApi 插件未运行 → 在 CoppeliaSim 的 `AddOns` 选项卡中启动，或启用自动启动并重启 CoppeliaSim
- 加载了错误的模型 → 确保使用本框架提供的模型，或验证自定义模型的参数配置是否正确

#### 2. 无法建立 BlueZero 连接

**可能原因：**
- b0remoteApi 插件未运行 → 在 CoppeliaSim 的 `AddOns` 选项卡中启动，或启用自动启动并重启 CoppeliaSim
- CoppeliaSim 在框架之后启动 → 操作顺序至关重要，在 CoppeliaSim 和 b0RemoteApi 服务端运行后重新启动框架节点

#### 3. 连接已成功建立，但仿真运行时机器人不运动

**可能原因：**
- 机器人关节的控制回路未启用 → 选中关节，在 Scene Object Properties 中打开 Joint Dynamics Properties，确认所有关节的控制回路已启用
- 之前的错误未被确认 → 从 GUI 中确认错误

#### 4. 夹爪不运动

**可能原因：**
- 夹爪关节的控制回路未启用 → 参见*错误 3*

#### 5. 机器人执行错误的直线运动

**可能原因：**
- DH 参数不正确 → 验证参数
- DH 约定不正确 → 确认使用的是 `DH` 还是 `Craig` 约定
