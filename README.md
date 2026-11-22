# Fusai

STM32F407 机器人主控固件：FreeRTOS + STM32 HAL + CMake/Ninja，实现 **v2.2 双链路
互斥运动协议**。树莓派通过 USART3 只控制云台，BLE 4.0 蓝牙模块（`hc05V2.3_le`）
通过 UART5 只控制四轮全向底盘与五自由度机械臂；
两条链路共用同一个运动仲裁器，云台、底盘、机械臂不能同时运动。仓库同时提供 Python
SDK（[sdk/](sdk/README.md)）和完整的协议说明（[docs/protocol.md](docs/protocol.md)）。

- MCU：STM32F407VETx，167.936 MHz（12.288 MHz HSE），512 KB Flash / 128 KB SRAM
- 云台链路：USART3（PB10 TX / PB11 RX），115200 8N1，DMA Circular
- 底盘链路：UART5（PC12 TX / PD2 RX），115200 8N1，DMA Circular
- 控制周期：云台、机械臂、底盘各 50 Hz；四轮电机编码器闭环 100 Hz（10 ms）
- 底盘执行：TIM8 四路 PWM（约 20 kHz）+ IN2 方向，TIM1–TIM4 正交编码器
- 云台执行：TIM9 CH1/CH2（PE5/PE6），50 Hz，500–2500 µs 舵机脉冲；YAW 机构窗口 500–2100 µs
- 协议：帧格式、命令、状态机与对接说明见 [docs/protocol.md](docs/protocol.md)

## 功能概览

- **帧层**：`AA 55 | LEN | CMD | DATA | CRC16 | 0D`，CRC-16/MODBUS，0xAA 转义，
  支持 `AA 55` 重同步。
- **双链路**：云台命令只接受来自 PI 链路，底盘与机械臂命令只接受来自 BT 链路；
  走错链路回 `ERROR(WRONG_LINK)`，不会执行。
- **自定义消息**：PI 与 BT 都可发 `CUSTOM_MESSAGE(0x06)`（DATA = flag + 最多
  240 字节 body），固件原样转发到另一条链路；flag 为 LOG / PUZZLE_DETAIL。没有
  ACK/重传，目标链路发送队列满时丢弃。
- **互斥仲裁**：owner 取值为 NONE / GIMBAL / CHASSIS / ARM / ESTOP_FAULT；云台
  运动期间底盘非零速度被拒绝，底盘运动或未完全停止期间云台命令被拒绝，机械臂模式
  只在底盘停稳、云台空闲时才能进入。
- **四轮底盘**：`SET_VELOCITY` 的 vx/vy/omega 经斜坡与准入后交给 `ChassisPort`，
  `Vehicle_SetVelocity` 完成全向轮运动学解算和四轮统一限幅，输出 A/B/C/D 的
  RPM 目标；每轮 10 ms 编码器测速 + PID 闭环，经 TIM8 PWM 与 IN2 方向脚驱动。
- **云台舵机**：舵机通道表把 pan/tilt 按行程映射到 TIM9 CH1/CH2 的 500–2500 µs
  脉冲，50 Hz。**固件在任何情况下都不释放舵机**（释放等于失去保持力矩），
  急停、掉线、`SET_MODE(0)` 都只是停住模型，舵机保持最后脉宽把机构顶在原地；
  唯一真正松开舵机的方式是断电。
- **安全**：`SET_MODE(3)` 在解析层立即急停，不进入命令队列；速度 300 ms 超时；
  每条链路独立心跳（500 ms），PI 掉线只停住云台（保持位置），BT 掉线按最大减速度停车。
- **机械臂**：`SET_MODE(4)` 进入机械臂模式，`SET_ARM_ANGLES(0x07)` 一次写五个
  关节（转盘 + 3 个水平关节 + 夹爪，单位 0.01°），`GET_ARM_POSITIONS(0x08)` 请求
  一帧 `ARM_STATUS(0x89)`。没有插值、没有到位判定；退出、急停、掉线都只冻结，
  角度保存在模型里，再次进入不会从 0 开始。
- **遥测**：PI 收 `GIMBAL_STATUS`（1 Hz/变化），BT 收 `CHASSIS_STATUS`
  （10 Hz/变化）、`MOTOR_STATUS`（10 Hz，四轮 `present_mask = 0x0F`）和按需的
  `ARM_STATUS`。
- **可配置**：串口绑定、DMA/环形缓冲、任务优先级/栈、队列深度、控制周期、超时、
  云台限位、舵机机构窗口和底盘加速度集中在 `Core/Inc/app/app_config.h`；舵机通道表
  （定时器、通道、标定端点、方向）在 `Core/Src/driver/servo.c`，电机通道表（PWM 通道、
  IN2 引脚、编码器、计数方向、PID 增益）在 `Core/Src/driver/motor.c`，轮径/轮距与轮位
  映射在 `vehicle.h` / `vehicle.c`。

## 构建

依赖 arm-none-eabi-gcc、CMake ≥ 3.22、Ninja。

~~~bash
cmake --preset Debug
cmake --build --preset Debug
~~~

产物：`build/Debug/Fusai.elf`。Release 构建把 preset 换成 `Release`。
最近一次 Debug 构建（2026-11-15，arm-none-eabi-gcc 13.3.1）占用 RAM 47304 B、
Flash 56860 B（分别约 36.1% / 10.8%，具体数值以构建输出为准）。

## 树莓派 Python SDK

`sdk/` 是用 uv 管理的 Python 包 `fusai-sdk`，实现同一套 2.1 帧、命令、序号与
错误语义。SDK 是独立仓库（[DreamChaser-EC-SDK-MMXTeam](https://github.com/drysaltyfish/DreamChaser-EC-SDK-MMXTeam)），
在本仓库中以 git submodule 固定版本；克隆父仓库后先执行：

~~~bash
git submodule update --init sdk
~~~

客户端按链路角色工作：

~~~python
from fusai_sdk import BleTransport, FusaiClient, Link

gimbal = FusaiClient(port="/dev/ttyAMA0", link=Link.PI)   # 云台（树莓派串口）
chassis = FusaiClient(
    transport=BleTransport("F0:72:D1:80:FB:EB"), link=Link.BT
)                                                         # BLE 底盘
~~~

在错误链路上调用云台/底盘/机械臂方法会抛出 `WrongLinkError`，不会发出帧。每条链路
各有独立的 `GIMBAL_STATUS` / `CHASSIS_STATUS` 回调与等待方法；机械臂状态用
`GET_ARM_POSITIONS` 按需读取（`get_arm_positions()` / `wait_arm_status()`），
没有周期推送。SDK 0.7.0 已封装 `CUSTOM_MESSAGE(0x06)`：LOG 用 `send_log()` /
`on_custom_message`，PUZZLE_DETAIL 用 `request_puzzle_detail()` /
`on_puzzle_request` / `wait_puzzle_detail()`，一棵完整迷宫走一帧、不分片。SDK
还保留十字路点、最小二乘雅可比估计等标定辅助工具，但固件当前不提供标定命令，也不写
Flash。

~~~bash
cd sdk
uv sync
uv run pytest
~~~

用法、心跳/序号恢复规则与示例见 [sdk/README.md](sdk/README.md)。

## 目录结构

~~~text
Core/
  Inc/                     每个目录在 Src/ 下都有同名实现目录
    app/         应用层：任务、命令路由、遥测、硬件端口、运动运行时、双链路表、配置
    board/       板级接缝：生成代码唯一允许调用的入口
    control/     PID 与全向轮运动学接口
    driver/      电机、舵机通道表、串口传输层接口
    motion/      纯模型（云台、底盘、仲裁），不含 HAL/FreeRTOS
    protocol/    常量、编解码、解析状态机、消息结构
    tasks/       FreeRTOS 启动任务接口
    utils/       CRC、单生产者/单消费者环形缓冲
  Src/
    app/         对应 app/ 实现
    board/       对应 board/ 实现（TIM10 节拍分发）
    control/     对应 control/ 实现
    driver/      对应 driver/ 实现
    motion/      对应 motion/ 实现
    protocol/    对应 protocol/ 实现
    tasks/       对应 tasks/ 实现
    utils/       对应 utils/ 实现
    main.c       CubeMX 外设初始化、时钟、TIM10 10 ms 中断（生成代码，不再手改）
  main.h / stm32f4xx_*.h   CubeMX 生成的配置头，留在 Inc/ 根部
docs/
  protocol.md    协议与上位机对接说明
sdk/             上位机 Python SDK（独立仓库，git submodule）
~~~

分层依赖方向是单向的：`app → motion → protocol/utils`，`app → control`（运动学与 PID），
`app → driver`（串口、舵机、电机）。`motion/` 只有纯模型（云台、底盘、仲裁），不含
FreeRTOS 和 HAL，也不 include 任何 `app/` 头文件，可以脱离目标板单独编译；互斥锁、
20 ms 步进、端口写入和状态快照全部集中在 `app/motion_runtime.c`。

生成代码是唯一的例外：`main.c` 只认识 `board/board.h` 里的 `Board_10msTick()`，
以及 `tasks/default_task.c` 对 `StartDefaultTask` 的弱符号覆盖。往 10 ms 节拍里加
工作要加在 `Board_10msTick` 内部，不要再往 `main.c` 里写。

## 串口配置

串口绑定只在 `Core/Inc/app/app_config.h`：

~~~c
extern UART_HandleTypeDef huart3;
extern UART_HandleTypeDef huart5;

#define APP_PI_UART (&huart3)
#define APP_BT_UART (&huart5)
~~~

换 UART 时：

1. 在 CubeMX（`Fusai.ioc`）中配置目标 UART 和对应 DMA（外设→内存、Circular、
   字节对齐），重新生成代码。
2. 修改 `APP_PI_UART` 或 `APP_BT_UART` 以及对应的 `extern`。
3. 确认 `APP_LINK_DMA_RX_SIZE` 与 DMA 缓冲一致；`APP_LINK_RX_RING_SIZE` 必须是
   2 的幂。

DMA 尺寸、任务优先级/栈、队列深度、控制周期、超时、云台限位、底盘加速度都在同一个
头文件中。两条链路的 UART 传输层是两个独立实例，HAL 回调按 `huart` 指针分发。

## 电机与底盘驱动

`ChassisPort` 把运动层输出的归一化 `vx/vy/omega` 接到四轮底盘：
`MotionRuntime_TickChassis` 每 20 ms 给出斜坡后的三轴输出，
`ChassisPort_Apply` 调用 `Vehicle_SetVelocity` 做全向轮运动学解算和四轮统一
限幅，再按轮位表把四个 RPM 目标交给 `Motor_SetTargetRpm(id, rpm)`；
`Motor_Init` 创建的 `MotorCtrlTask` 每 10 ms 采样编码器、滤波并跑 PID，最后写
TIM8 PWM。

### 硬件映射

| 轮位 | 位置 | PWM（IN1） | 方向（IN2） | 编码器 | 计数取反 |
| --- | --- | --- | --- | --- | --- |
| A | 右后（RR） | TIM8_CH4 / PC9 | PA9 | TIM1（PE9/PE11） | 是 |
| B | 右前（RF） | TIM8_CH3 / PC8 | PA8 | TIM2（PA5/PB3） | 是 |
| C | 左前（LF） | TIM8_CH2 / PC7 | PD15 | TIM3（PA6/PA7） | 否 |
| D | 左后（LR） | TIM8_CH1 / PC6 | PD14 | TIM4（PD12/PD13） | 是 |

- 电机为 11 线编码器 + 90:1 减速箱，TI12 模式对两相上下沿都计数，因此
  `CPR = 11 × 90 × 4 = 3960`；每个 10 ms 周期的计数差换算成 RPM。
- TIM8 计数时钟 167.936 MHz、ARR 8400，PWM 约 20 kHz；IN2 与 PWM 组合决定
  正反转，非零输出至少保留 100/8400 的比较值。
- TIM10 每 10 ms 触发中断，`Motor_10ms_Tick()` 在中断中读走四路计数并用任务
  通知唤醒 `MotorCtrlTask`（优先级 4、栈 512 words）；任务中完成 RPM 换算、
  一阶低通、PID（Kp 0.75 / Ki 8.5 / Kd 0）并写回 PWM，输出限幅 ±100 RPM。
- 运动学常量在 `Core/Inc/control/vehicle.h`：轮半径 45 mm，`LX = 135.71 mm`、
  `LY = 159.0 mm`；归一化三轴映射到约 ±0.47 m/s 平移和 ±1.62 rad/s 旋转，
  某轮超限时四轮等比例缩放。
- 电机和舵机一样是一张通道表（`Core/Src/driver/motor.c`），一行一个轮电机：PWM
  定时器/通道、IN2 方向脚、编码器定时器、计数方向、每转计数、PID 增益。**加一个
  轮电机 = 加一行表项加一个 id**（`motor_id_t`，同时是 A/B/C/D 的遥测顺序）。
- 轮位到电机 id 的映射（`WheelMap`：LF/RF/LR/RR → MOTOR_C/B/D/A）与左侧轮的符号
  在 `Core/Src/control/vehicle.c`，编码器方向在 motor.c 对应那一行；换车或改接线
  后先核对这两处以及实车转向。

## 舵机与云台（TIM9）

舵机不再是一对写死的通道，而是 `Core/Src/driver/servo.c` 里的一张通道表：每个舵机
一行，写清定时器、通道、角度行程、脉宽端点和方向取反。**加一个舵机 = 加一行表项
加一个 id**，换定时器也只是改数据而不是改模块。

- 云台两行：`SERVO_GIMBAL_YAW` = TIM9_CH1 / PE5（pan），
  `SERVO_GIMBAL_PITCH` = TIM9_CH2 / PE6（tilt）
- 机械臂五行：`SERVO_ARM_JOINT_1..3` = TIM5_CH1..CH3 / PA0..PA2（自下而上 1..3 号
  关节），`SERVO_ARM_YAW` = TIM12_CH1 / PB14（转盘），`SERVO_ARM_GRIPPER` =
  TIM12_CH2 / PB15（夹爪）
- 50 Hz：TIM9 在 APB2（167.936 MHz，PSC = 168-1），TIM5/TIM12 在 APB1（83.968 MHz，
  PSC = 84-1），三个定时器都是 ARR = 20000-1，比较值 1 个计数约 1.0004 µs，
  刷新约 49.98 Hz。**APB1 定时器不能照抄 TIM9 的 168-1，否则只有 25 Hz。**
- 比较值就是脉宽微秒数。每个通道有两组数，互不混用：
  - **标定**（表里的 `pulse_min_us` / `pulse_max_us`）：舵机自己 500..2500 µs 满行程
    对应哪段角度（`angle_min` / `angle_max`），角度刻度由它推出；
  - **机构窗口**（`app_config.h` 的 `APP_SERVO_*_PULSE_MIN/MAX_US`）：这条连杆实际
    能走到哪，撞机件之前的硬限位。任何一次写入（角度命令或试脉宽）都钳到这里。
- 现在只有 YAW 被机构窗口限制：相机头超过 2100 µs 会撞到其它构件，所以窗口是
  500..2100 µs，模型限位 `APP_GIMBAL_PAN_MAX` 也相应收到 +54°（2000 µs / 180°
  → 2100 µs 就是 +54°）。这样 STATUS 上报的 pan 一定是真实可达的，越界命令回
  `ACK_CLAMPED`，而不是被驱动层悄悄切一刀
- `Servo_Init()` 把每行的 `initial_pulse_us`（当前七行都是 500 µs）钳到机构窗口后
  写进比较值，再起动 PWM。上电第一个周期起舵机就出力，机构停在一个确定的初始位置；
  要换停靠位就改那一行的 `initial_pulse_us`，不要改窗口
- `Servo_SetAngle(id, angle)` 把 0.01° 角度按该行标定线性映射成脉宽，再钳到机构
  窗口：pan -90..90° → 500..2500 µs（窗口 500..2100 µs，可用到 +54°），
  tilt 0..90° → 500..2500 µs
- 舵机模块**没有** release 接口：写入过一次脉宽之后，通道就一直保持那个比较值，
  舵机持续出力。要“回初始位置”就发一条正常的角度命令，不需要也不允许先松开
- 改限位分两类，都是数据：撞机件 → 改 `APP_SERVO_*_PULSE_*_US`，并把对应的
  `APP_GIMBAL_*_MIN/MAX` 收到窗口端点算出的角度；换舵机或装反 → 改通道表那一行的
  标定端点或 `inverted`；`Servo_SetPulse(id, us)` 用于直接试单个舵机（同样受窗口限制）
- `GimbalPort` 现在只剩“云台两轴 → 两个舵机 id”的映射，脉宽运算全部下沉到舵机模块

### 机械臂（已接线，限位待标定）

机械臂有五个舵机：转盘（yaw，带动整条臂旋转）、自下而上的三个水平轴关节、
夹爪。协议 **2.2** 定义了 `SET_ARM_ANGLES(0x07)` / `GET_ARM_POSITIONS(0x08)` /
`ARM_STATUS(0x89)` 与 `SET_MODE(4)`；模型在 `motion/arm.c`，绑定在
`app/arm_port.c`，舵机 id 在 `servo.h`，五行的脉宽窗口与关节限位在
`app_config.h`。

通道表的五行已经绑定：TIM5_CH1..CH3 → `joint_1..3`，TIM12_CH1 → `yaw`，
TIM12_CH2 → `gripper`。TIM5/TIM12 在 `Fusai.ioc` 里按 50 Hz 配置（APB1，
PSC = 84-1、ARR = 20000-1），`main.c` 的 `MX_TIM5_Init` / `MX_TIM12_Init`
是同一份配置的生成结果；`htim5`/`htim12` 的 extern 在 `main.h` 的 USER CODE 区。

接实车还需要标定：`APP_SERVO_ARM_*_PULSE_*_US`（机构窗口）、
`APP_ARM_*_MIN/MAX`（关节限位），以及每行的 `angle_min/max` 与 `inverted`。
协议、仲裁、模型和 SDK 不需要再改。

上电初始脉宽由舵机层统一处理：五个关节（以及云台两轴）在 `Servo_Init` 里直接停在
`initial_pulse_us`（当前 500 µs），不需要等 `SET_MODE(4)` 或第一条命令。500 µs 对
关节行是行程下端，也就是说上电后机械臂会先收到那个端点；实机标定时把每行的初始值
改成你想要的停靠姿态即可。

## 运行概览

上电后 `StartDefaultTask` 调用 `App_Init()` 并自删除。`App_Init()` 初始化运动运行时
（`MotionRuntime`）、`GimbalPort`/`ChassisPort`（后者经 `Motor_Init()` 创建电机任务）、
两个 `UartConnection`、发送队列和命令队列，然后创建：

| 任务 | 优先级 | 栈（words） | 职责 |
| --- | ---: | ---: | --- |
| link_pi / link_bt | 5 | 512 | 各自的 UART 接收、协议解析、心跳直通、急停优先处理 |
| command | 4 | 512 | 共享命令队列分发、心跳超时检查 |
| pose | 3 | 256 | 云台 50 Hz 步进 + 机械臂角度写回 |
| chassis | 3 | 256 | 底盘 50 Hz 步进、速度超时、减速 |
| tx_pi / tx_bt | 2 | 512 | 各自的发送队列编码与串口发送 |
| telemetry | 1 | 384 | 两链路 READY/状态、10 Hz 电机遥测 |
| motor | 4 | 512 | 10 ms 四轮编码器采样、滤波与 PID，由 `Motor_Init()` 创建，TIM10 中断唤醒 |

上电后两条链路各发送一次 3 字节 `READY`：PI 的 flags 为 `HAS_GIMBAL`，BT 的
flags 为 `HAS_CHASSIS | HAS_MOTOR_TELEMETRY | HAS_ARM`。客户端晚连接时，固件在该链路收到
首个 `HEARTBEAT` 时补发一次 `READY`。两条链路的心跳分别计时；从未收到过心跳的
链路不会超时，因此只接树莓派或只接蓝牙都能独立工作。

## 安全行为

- `SET_MODE(3)` 在解析层立即急停，不进入命令队列。急停的语义是**暂停运动**，
  不是恢复初始状态：
  - 底盘：四轮按最大减速度停车；
  - 云台与机械臂：**冻结在原地**——云台取消路点、目标置为当前位置，机械臂停止
    写舵机，两者的通道都保持最后脉宽；
  - owner 进入 `ESTOP_FAULT`，只接受 `SET_MODE(0)` 退出。
- **舵机在任何情况下都不会被释放**。固件里没有 release 调用：不写比较值就等于
  保持，因此急停、掉线、`SET_MODE(0)` 之后舵机仍然按最后脉宽出力，机构被顶在
  原地。唯一让舵机松开的办法是断电；要让机构回初始位置，由上位机发一条正常的
  角度命令走过去。
- `SET_MODE(0)` 按链路停止跟随并交还运动权：PI 只处理云台，BT 同时释放底盘与
  机械臂；急停锁存时任一链路都可全局解除。机械臂退出时五个角度保留，不从 0 开始。
- 300 ms 没有新的非零速度命令，底盘按正常减速度停车。
- PI 心跳超时只交还 `GIMBAL` 并让云台停住（保持位置），不影响底盘与机械臂；
  BT 心跳超时让底盘按最大减速度停车、冻结机械臂并交还 `ARM`（角度保留），
  不影响云台。
- 连续 5 帧 CRC 错误上报一次 `ERROR 0x01`；帧格式错误上报 `ERROR 0x02`。
- 云台运动命令、底盘速度命令与机械臂命令共享互斥仲裁：云台运动期间底盘非零
  速度与机械臂模式被拒绝；底盘运动/未完全停止期间云台命令与机械臂模式被拒绝；
  机械臂模式下云台命令与非零速度命令被拒绝。云台正在跟踪时 BT 进不了机械臂模式
  （云台优先），反之亦然。

## 已知限制

- 机械臂五个舵机已接线（TIM5/TIM12），但关节限位、五段脉宽窗口与舵机标定端点
  仍是占位值（±90°、500..2500 µs），需要按实车机构标定；位置仍是最后命令值。
- 云台舵机使用 500..2500 µs 标定映射；YAW 的机构窗口是 500..2100 µs，对应 +54°。
  窗口在 `app_config.h` 的 `APP_SERVO_YAW_PULSE_*_US`，模型限位在
  `APP_GIMBAL_PAN_MAX`，两者要一起改（没有编译期校验）。
  `actual_pan/actual_tilt` 仍是模型积分值，没有编码器反馈。
- 底盘的轮径、轮距、轮位映射、编码器方向和左侧轮符号都是实车标定常量
  （`vehicle.h`、`vehicle.c` 与 `driver/motor.c`），换车或改接线后必须重新核对；
  底盘只有四轮编码器测速，没有里程计、IMU 或电流反馈。
- 电机没有电流采样和堵转/过热保护；速度上限由 `MOTOR_MAX_RPM`（100 RPM，约
  0.47 m/s）限制。
- `CUSTOM_MESSAGE` 是 best-effort 双向透传：DATA 上限 241 字节（flag + 240 body），
  没有序号、ACK、重传或分片，固件不校验 UTF-8，目标链路发送队列满时静默丢弃。
- 急停中的“激光关闭”未实现：仓库没有激光驱动。
- 云台到达目标不会额外发送异步 ACK，上位机通过 `GIMBAL_STATUS` 中的实际角度判断。
- 2.2 不包含标定、零点和 Flash 持久化；云台使用 `APP_GIMBAL_*` 固定限位，
  机械臂使用 `APP_ARM_*` 占位限位。机械臂没有位置回读，`ARM_STATUS` 报的是最后
  命令值；断电后状态丢失。后续工作见 [docs/protocol.md](docs/protocol.md) 的 TODO 一节。
- 未启用独立看门狗（IWDG）。
- 没有宿主机单元测试环境（开发机无 host gcc/clang），当前以目标板编译和 SDK 单测
  验证为主。

## 版本

协议版本 2.2（在 2.1 的 242 字节帧上限之上增加机械臂模式、五关节角度命令与
`ARM_STATUS`）。
版本号在 `Core/Inc/protocol/protocol_defs.h` 的 `PROTO_VERSION_MAJOR` /
`PROTO_VERSION_MINOR` 中维护，并通过 `READY` 上报。
