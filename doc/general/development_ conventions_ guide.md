# 开发规范指南

以下代码规范融合了 [ROS C++ 风格指南](https://wiki.ros.org/action/fullsearch/CppStyleGuide?action=fullsearch&context=180&value=linkto%3A%22CppStyleGuide%22)、[匈牙利命名法](https://en.wikipedia.org/wiki/Hungarian_notation) 以及个人偏好。部分章节直接引自 ROS C++ 风格指南。

本文仅为建议，各项内容可讨论调整。

## 命名规范

以下缩写用于表示命名风格：

* `CamelCased`：首字母大写，每个新单词首字母大写，无下划线。
* `camelCased`：与 `CamelCase` 类似，但首字母小写。
* `under_scored`：全小写字母，以下划线分隔单词。
* `ALL_CAPITALS`：全大写字母，以下划线分隔单词。

### 包（Packages）
ROS 包采用 `under_scored` 命名。

### 话题 / 服务（Topics / Services）
ROS 话题和服务名称采用 `under_scored` 命名。

### 文件（Files）
所有文件采用 `under_scored` 命名。

源文件扩展名为 `.cpp`。

头文件扩展名为 `.h`。

若文件主要实现某个类，则以该类名命名文件。例如，类 `ActionServer` 应对应文件 `action_server.h`。

### 类 / 类型（Classes / Types）
类名（及其他类型名）采用 `CamelCased` 命名。

例如：
```
class ExampleClass;
```

以类的本质命名。若无法想出合适的名称，可能说明设计思考尚不充分。复合名称超过三个单词通常暗示设计过于复杂。

### 函数 / 方法（Functions / Methods）
通常函数和类方法名采用 `camelCased`，参数同样采用 `camelCased`，例如：

```
int exampleMethod(int exampleArg);
```

函数和方法通常执行某个动作，因此名称应清晰地表达其行为：使用 `checkForErrors()` 而非 `errorCheck()`，使用 `dumpDataToFile()` 而非 `dataFile()`。类名通常是名词。通过将函数名设为动词并遵循其他命名规范，程序的阅读体验将更加自然。

### 变量（Variables）
通常变量名采用 `camelCased`。

应具有合理的描述性，避免过于晦涩。较长的变量名并不会占用更多内存。

整型迭代变量可以非常简短，如 `i`、`j`。保持迭代器使用的一致性（例如外层循环用 `i`，内层循环用 `j`）。

### 常量（Constants）
常量在任何位置均采用 `ALL_CAPITALS` 命名。

### 成员变量（Member Variables）
类的成员变量采用 `camelCased`，并添加前缀 `m_`。

例如：
```
int m_example;
```

### 全局变量（Global Variables）
**严禁使用全局变量！**

### 命名空间（Namespaces）
命名空间采用 `under_scored` 命名。

## 格式化

### 缩进
使用制表符（Tab）进行缩进，以便每位开发者配置自己偏好的缩进宽度。

### 大括号与空格

> C 风格中另一个常见争议是大括号的位置。[...] 将左大括号置于行尾，右大括号置于行首。[Linux 内核编码风格](https://www.kernel.org/doc/Documentation/process/coding-style.rst)

```cpp
void MobilePlatform::stop(bool resetSpeed, bool writeToOutput){
    if (resetSpeed){
        m_nSpeed = 0;
    }
    m_nDirection = 0;
    if (writeToOutput){
        delegateMotorControlValues();
    }
}
```

### 注释

> **切勿**在注释中解释代码**如何**工作：更好的做法是将代码写得让**工作方式**一目了然，为糟糕的代码写注释纯属浪费时间。
> 通常应让注释说明代码做了**什么**以及**为什么**这样做，而非如何做。
> [Linux 内核编码风格](https://www.kernel.org/doc/Documentation/process/coding-style.rst)

仅使用 `//` 进行注释，不使用 `/* */`。
使用 `///` 进行 Doxygen 注释。

对编写的每个文件、类和函数使用 [Doxygen](https://en.wikipedia.org/wiki/Doxygen) 注释。
使用 `@` 而非 `\` 作为 doxygen 命令触发符。
每个函数至少应提供以下命令：`@brief`、`@param`、`@return`。

```cpp
/// @brief 停止电机
///
/// @param resetSpeed 是否将速度值重置为 0？
/// @param writeToOutput 是否将设定值写入电机？
///
void stop(bool resetSpeed = true, bool writeToOutput = true);
```

## Git 工作流

我们使用 [gitflow](https://nvie.com/posts/a-successful-git-branching-model/) 工作流，但有以下例外与补充：
* 不设 release 分支
* Feature 分支可以且应当推送到 origin 作为备份（合并后可删除）
* 为提升代码审查质量，**切勿**将自己的 feature 分支自行合并回 develop 分支。应由其他团队成员审查代码后代为合并（Merge Request）

请频繁提交。经验法则：至少每小时提交一次。

另请参阅[这篇关于编写提交信息的指南](https://chris.beams.io/posts/git-commit/)。
