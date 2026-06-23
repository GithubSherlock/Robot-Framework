# 编写自己的机器人程序

编写自定义程序非常简单。声明一个任意命名的类并继承 `RFCommand`。将类的头文件放入 `include/rf_robot_control` 文件夹，将源文件放入 `src` 文件夹。不要忘记将创建的文件添加到 `CMakeLists.txt` 中（添加到 `project_sources` 和 `project_headers`）。

```cpp
#ifndef rf_testprogram_hpp
#define rf_testprogram_hpp

#include "rf_command.h"
#include <ros/ros.h>

namespace rf {

class RFTestProgram : public RFCommand {

public:
    RFTestProgram(ros::NodeHandle &nodeHandle);
    virtual ~RFTestProgram();

    void execute() override;
};

} // namespace rf

#endif // rf_testprogram_hpp
```

重写 `execute` 方法，编排你的命令序列：

```cpp
void RFTestProgram::execute(){
    RFPTP ptp(*m_pNodeHandle);
    RFController ptpController(*m_pNodeHandle, RF_PTP_MOTION_GENERATOR_NAME);
    RFGripper gripper(*m_pNodeHandle);

    ptpController.startController();
    try {
        ptp.moveToPoint("P1", 2);
    } catch (const std::runtime_error& e) {
        ROS_ERROR_STREAM(e.what());
        throw;
    }

    try {
        gripper.grasp(0.015, 0.05, 20);
    } catch(const std::runtime_error& e) {
        ROS_ERROR_STREAM(e.what());
        gripper.open();
        ptp.moveToPoint("Home", 2);
        ptpController.stopController();
        throw;
    }
    for (size_t i = 2; i <= 3; i++) {
        ptp.moveToPoint("P", i, 2);
    }
    ptp.moveToPoint("P1", 2);
    gripper.open();
    ptp.moveToPoint("Home", 2);

    ptpController.stopController();
}
```

在 `RFRobotControl::RFRobotControl()` 中构造你的程序对象并将其添加到 `m_commands` 数组中：

```cpp
m_commands.push_back(new RFTestProgram(m_nodeHandle));
```

请阅读各个命令类的描述以了解如何使用已实现的命令。编写自定义程序时，**不要修改框架的任何现有文件**。始终创建一个新的专用类并继承 `RFCommand`。
