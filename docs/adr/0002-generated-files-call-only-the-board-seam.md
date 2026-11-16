# ADR-0002 生成代码只经板级接缝

- 状态：已接受
- 日期：2026-11-16

## 背景

`main.c`、`freertos.c`、`stm32f4xx_*.c`、`cmake/stm32cubemx/` 由 CubeMX 依据
`Fusai.ioc` 生成。项目约定这些文件不手改，目的不是洁癖，而是保证 `Fusai.ioc`
重新生成后不会覆盖掉应用代码。

原来的接触点是隐式的：`main.c` 的 USER CODE Includes 里 `#include "motor.h"`，
TIM10 回调里调 `Motor_10ms_Tick()`。没有任何东西阻止下一次硬件改动再往
`main.c` 里加一行。

## 决定

**生成代码只允许调用 `Core/Inc/board/board.h` 暴露的入口。**

当前接触点恰有两个：

- `Board_10msTick()`：TIM10 更新中断，内部再分发到电机采样（将来还有舵机斜坡、
  机械臂采样）。
- `StartDefaultTask`：`main.c` 里的弱符号，被 `tasks/default_task.c` 覆盖。

为此允许**一次性**修改 `main.c` 的两个 USER CODE 区段（Includes 与 Callback 0），
以及 `CMakeLists.txt` 里的一行源码。此后 `main.c` 不再变动。

## 后果

- 往 10 ms 节拍里加工作，加在 `Board_10msTick` 内部，不是加在 `main.c` 里。
- `board/` 之外任何模块都不应被生成代码直接引用；`main.c` 的 include 列表就是
  这条规则的检查点。
- 移动 `driver/motor.h` 之类的头文件不再需要碰生成代码。
