# 自学练习任务（参考答案）

## Git

1. 列举 4 个 Git 命令并解释其功能。

```
status   // 获取文件与分支状态
add      // 暂存指定的文件
commit   // 提交暂存的文件（可选参数：--all -m "提交信息"）
push     // 将当前分支推送到远程分支（origin）
pull     // 从远程分支拉取更改到本地分支
...      // 更多命令
```

2. 你在最新分支上修改了 `test.txt` 文件，需要使用哪些命令来提交这些更改？

```
git status                          // ... 可选，确认文件确实发生了变化
git add test.txt                    // ... 将文件添加到暂存区
git commit -m "添加有趣的测试信息"    // ... 提交暂存文件并附简短提交信息
```

替代方案：

```
git commit --all -m "添加有趣的测试信息"  // ... 暂存所有变更文件并提交
```

## 框架

请为以下任务编写简单的程序执行代码。点 P1、P2、Home 已在之前步骤中完成示教。

1. 以最快速度运动到点 P1。
2. 从 P1 沿直线向下运动 5cm，最大速度 0.1 m/s。
3. 抓取一个棱长为 1cm 的立方体。
4. 以默认速度沿直线运动到点 P2。
5. 将物体放置在 P2 处。
6. 以最快速度返回 Home 点。

简化起见，只需重写现有测试程序类 `RFTestProgram` 的空模板。

```cpp
void RFTestProgram::execute(){

    // 构造所需命令
    RFPTP ptp(*m_pNodeHandle);
    RFLIN lin(*m_pNodeHandle);
    RFGripper gripper(*m_pNodeHandle);
    RFController linController(*m_pNodeHandle, RF_LIN_MOTION_GENERATOR_NAME, true);

    // 1：
    // PTP 运动通常比直线运动更快
    ptp.moveToPoint("P1", 2);

    // 2：
    // 设置期望的平移速度，旋转速度使用默认值
    // 执行相对运动
    lin.setSpeed(0.1, 0.5);
    lin.moveRelativeToPoint(0, 0, -0.05);

    // 3：
    // 抓取物体
    // close() 也可以实现，但我们已知确切物体尺寸
    gripper.grasp(0.01, 0.05, 20);

    // 4：
    // 第 2 步设置的速度仍然有效，需要重置
    lin.resetToDefaultValues();
    lin.moveToPoint("P2");

    // 5：
    // 以默认速度打开夹爪即可
    gripper.open();

    // 6：
    ptp.moveToPoint("Home", 2);
}
```

---

完成后，请思考你的命令序列中可能出现哪些异常，以及如何相应地处理它们。

```cpp
void RFTestProgram::execute(){

    // 构造所需命令
    RFPTP ptp(*m_pNodeHandle);
    RFLIN lin(*m_pNodeHandle);
    RFGripper gripper(*m_pNodeHandle);
    RFController linController(*m_pNodeHandle, RF_LIN_MOTION_GENERATOR_NAME, true);

    ptp.moveToPoint("P1", 2);

    lin.setSpeed(0.1, 0.5);
    lin.moveRelativeToPoint(0, 0, -0.05);

    // 夹爪可能未能抓取到目标立方体，或抓取到空无一物
    // 因此打开夹爪并返回 Home 点
    try {
        gripper.grasp(0.01, 0.05, 20);
    } catch(const std::runtime_error& e) {
        gripper.open();
        ptp.moveToPoint("Home", 5);
        throw;
    }

    lin.resetToDefaultValues();
    lin.moveToPoint("P2");

    gripper.open();

    ptp.moveToPoint("Home", 2);
}
```
