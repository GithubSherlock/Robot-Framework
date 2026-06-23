# 异常处理

在使用真实机器人时，许多不可预测的情况可能发生。因此框架中的大多数命令在未成功执行时会抛出异常。

假设你想从平台上抓取一个方块并将其放在另一个方块上，你会使用 `RFGripper::grasp()` 命令。其参数之一是期望的物体宽度。正常情况下可以完美地抓取物体，然而如果忘记在指定抓取位置放置方块，会发生什么？

此时 `grasp()` 会抛出异常，因为夹爪闭合的距离远超期望的物体宽度。这实际上是一件好事，因为确实出现了异常情况。你可以选择使用 try-catch 块来处理此异常。

try-catch 是 C++ 处理异常的机制。所有可能出错的操作放在 try 块中，如果某处抛出了异常，catch 块可以捕获异常对象并做出相应的反应；如果未抛出异常，则 catch 块中的代码永远不会执行。框架中的大多数异常类型为 `std::runtime_error`。

如果异常在某处被抛出，程序会沿调用栈向上查找合适的 catch 块。若未找到任何 catch 块，程序将终止。换句话说：如果不捕获异常，程序将不会继续执行。出于安全考虑，这实际上是有益的设计。

参考以下示例。以下代码片段是抓取方块的基本流程：

```cpp
void RFTestProgram::execute(){
    RFPTP ptp(*m_pNodeHandle);
    RFGripper gripper(*m_pNodeHandle);

    ptp.moveToPoint("Pickup");

    gripper.grasp(0.015, 0.05, 20);

    ptp.moveToPoint("Place");
    gripper.open();
    ptp.moveToPoint("Home");
}
```

若抓取点没有方块，`grasp()` 会抛出一个未捕获的异常。机器人将停在抓取点，夹爪闭合。后续的放置和回 Home 点的运动不会执行。

```cpp
void RFTestProgram::execute(){
    RFPTP ptp(*m_pNodeHandle);
    RFGripper gripper(*m_pNodeHandle);

    ptp.moveToPoint("Pickup");

    try {
        gripper.grasp(0.015, 0.05, 20);
    } catch(const std::runtime_error& e) {
        ROS_ERROR_STREAM("夹爪抓取失败，中止操作并返回 Home 点：" <<  e.what());
        gripper.open();
        ptp.moveToPoint("Home");
        throw;
    }

    ptp.moveToPoint("Place");
    gripper.open();
    ptp.moveToPoint("Home");
}
```

若抓取点没有方块，`grasp()` 会抛出异常，该异常在 catch 块中被捕获。作为响应，用户会收到失败通知，机器人重新打开夹爪并返回 Home 点。请注意异常在 catch 块末尾被重新抛出（`throw`），这是因为 `execute()` 函数未能完成其任务，因此同样属于失败。但此时机器人已处于一个确定的状态（Home 点，夹爪已打开）。
