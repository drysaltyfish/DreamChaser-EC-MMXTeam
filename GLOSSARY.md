# GLOSSARY

本仓库的领域术语。新增或改名时先改这里，再改代码注释与文档。

## 运动

**云台（gimbal）**
两轴指向机构，pan 与 tilt 各一个自由度，角度单位 0.01°。当前是模型积分值，
没有编码器反馈。代码位置：`motion/gimbal.c`。

**底盘（chassis）**
四轮全向移动平台，输入是归一化的 `vx / vy / omega`（-1..1），输出经全向轮运动学
解算成四轮 RPM。模型在 `motion/chassis.c`，轮径/轮距与"轮位 → 电机 id"的轮位表在
`control/vehicle.c`，电机的接线事实在 `driver/motor.c` 的通道表。

**电机通道表（motor channel table）**
`driver/motor.c` 中一行一个轮电机的配置表：PWM 定时器/通道、IN2 方向脚、编码器
定时器与计数方向、每转计数、PID 增益。**加一个轮电机就是加一行加一个 id**。

**电机 id（motor id）**
`motor_id_t` 的取值，是电机通道表的下标，也是轮速遥测在协议里的顺序（A/B/C/D）。

**执行器（actuator）**
占用同一份运动权的一个可动对象。当前有云台、底盘、机械臂三个。
互斥规则由 `motion/motion_arbiter.c` 维护。**不要**用"设备""模块"来指代它。

**机械臂（arm）**
五个舵机的串联机构：一个转盘（yaw，带动整条臂旋转）、三个自下而上的水平轴关节、
一个夹爪。归 BT 链路独占，用 `SET_MODE(4)` 进入。模型在 `motion/arm.c`，
绑定在 `app/arm_port.c`。

**关节（joint）**
机械臂的一个自由度，顺序固定为 `yaw → joint_1 → joint_2 → joint_3 → gripper`
（自下而上），单位 0.01°。是 `proto_arm_joint_t` 的取值，也是 `SET_ARM_ANGLES`
里五个 int16 的顺序。

**绑定（binding）**
"关节 → 舵机 id"的映射表（`app/arm_port.c`）。换线、换舵机、调换两个关节只改这张
表；模型与协议只认关节序号，不认定时器和引脚。

**运动权（owner）**
在任一时刻唯一持有运动资源的执行器，取值 NONE / GIMBAL / CHASSIS / ARM /
ESTOP_FAULT。是协议字段 `owner` 的领域含义。

**急停（emergency stop）**
暂停运动，不是复位。底盘按最大减速度停车；云台与机械臂**冻结在原地**并保持出力，
不释放舵机。急停只接受 `SET_MODE(0)` 退出。

**准入（admission）**
对一条运动命令"能不能执行、为什么不能"的判定，包含急停、占用、序号三个检查。
**判定只有一处**：`app/motion_runtime.c`。应答格式属于调用方，判定属于这里。

**运动运行时（motion runtime）**
运动子系统的组合根：持有互斥锁、按 20 ms 推进模型、把结果写进硬件端口、生成状态
快照。代码位置：`app/motion_runtime.c`。它只依赖模型和端口，模型不反向依赖它。

**纯模型（pure model）**
`motion/` 下的模块：只有数据与算法，不含 FreeRTOS、HAL，也不 include 任何 `app/`
头文件，因此可以脱离目标板编译。目前有云台、底盘、仲裁三个。

## 舵机

**舵机（servo）**
50 Hz、500..2500 µs 脉宽控制的舵机。云台用 2 个（TIM9），机械臂用 5 个（TIM5
CH1..CH3 + TIM12 CH1/CH2）。

**舵机通道表（servo channel table）**
`driver/servo.c` 中一行一个舵机的配置表：定时器、通道、初始脉宽、标定端点、
机构窗口、方向取反。**加一个舵机就是加一行**，不需要改模块本身。

**初始脉宽（initial pulse）**
每一行在上电时写入并保持的脉宽（`initial_pulse_us`，当前七个舵机都是
`SERVO_INITIAL_PULSE_US` = 500 µs）。`Servo_Init` 把它钳到机构窗口后写进比较值，
舵机从第一个 PWM 周期起就在出力，机构停在一个确定的起点。改停靠位只改这一行，
不改变“写过的脉宽一直保持”的规则；见 ADR-0005。

**标定（calibration）**
舵机自己满行程的角度端点与脉宽端点（`angle_min/angle_max` +
`pulse_min_us/pulse_max_us`），写在通道表里。它决定角度刻度（µs/0.01°），
改它等于改这个通道所有角度命令的物理含义。

**机构窗口（travel window）**
一条连杆实际能走到的脉宽区间，是撞到其它构件之前的硬限位，写在 `app_config.h`
的 `APP_SERVO_*_PULSE_MIN/MAX_US` 里。标定决定角度刻度，窗口决定这段刻度里哪
一截能用；驱动层对每次写入都钳到窗口，所以模型限位写错也顶不到死点。

**舵机 id（servo id）**
`servo_id_t` 的取值，是通道表的下标，也是调用方唯一需要知道的舵机身份。
顺序属于接口：新舵机追加在末尾。机械臂的五个 id 是 `SERVO_ARM_YAW` /
`SERVO_ARM_JOINT_1..3` / `SERVO_ARM_GRIPPER`。

**未绑定行（unbound row）**
通道表里 `htim == NULL` 的一行：id 存在、绑定可以引用它，但 `Servo_Init` 与每次
写入都跳过。用来先声明接口、后接硬件：机械臂的五行曾经是这种状态，现已绑定到
TIM5/TIM12；以后再加舵机仍可先加一行空行，接好再填定时器与端点。

**暂停（hold）**
让模型停止移动（取消路点、目标置为当前实际位置），但不碰舵机输出：通道保持
最后脉宽继续出力。急停、掉线、`SET_MODE(0)` 都是暂停。

**释放（release）**
把通道比较值清零、舵机失去保持力矩的动作。**固件里不存在这个动作**——只有断电
才会发生。上电时通道写的是初始脉宽，不是 0；想让机构回某个位置，由上位机发正常
角度命令，或改那一行的初始脉宽后重新上电。

**通道（channel）**
仲裁器里一个执行器的序号流：序号基线、上次接受的序号、缓存的应答标志。
以 `arbiter_actuator_t` 为下标。新增一个执行器就是加一个枚举值和一条策略，
不是加六个字段。

**板级接缝（board seam）**
生成代码唯一被允许调用的入口，目前只有 `Board_10msTick()`（TIM10 中断）和
`StartDefaultTask`（弱符号覆盖）。`board/` 之外的模块不得被 `main.c` 直接引用，
往 10 ms 节拍里加活儿也是加在接缝里面，不是加在 `main.c` 里。

## 端口（port）

**端口（port）**
`app/*_port.c` 中把模型接到底层驱动的适配器，例如 `GimbalPort`、`ChassisPort`、
`ArmPort`。它负责"模型的量 → 驱动的量"的命名映射与单位换算，不负责调度与加锁。

## 链路与协议

**链路（link）**
一条物理串口及其协议端点，取值 PI（树莓派，USART3）或 BT（蓝牙，UART5）。
两条链路共用帧格式和仲裁器，但命令集互不重叠。

**帧（frame）**
`AA 55 | LEN | CMD | DATA | CRC16 | 0D`，详见 `docs/protocol.md`。

**序号（seq）**
客户端对同一类运动命令递增的计数，用于去重与丢包检测。云台和底盘各有一套基线。

## 生成代码

**生成代码（generated code）**
`CubeMX` 依据 `Fusai.ioc` 产出的文件（`main.c`、`freertos.c`、`stm32f4xx_*.c`、
`cmake/stm32cubemx/`）。**不手改**。应用代码只能通过 USER CODE 区段与它们接触，
当前唯一接触点是 `main.c` 里的 `#include "motor.h"` 与 `Motor_10ms_Tick()`。
