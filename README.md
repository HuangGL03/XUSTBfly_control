# XUSTBfly_control

基于 **STM32H743VIH6** 和 **FreeRTOS** 的双电机扑翼飞行器控制固件。上电时按 **BMI088 → ICM45686 → ICM42688P** 的顺序选择第一颗初始化成功的 IMU。飞控通过下视光流与测距模块估计水平速度和离地高度，通过 MAVLink 接收遥控器及上位机指令，并回传航向角和心跳。

[编译与上电检查](#编译与上电检查) · [遥控开关](#飞行模式与控制) · [IMU 固定零偏校准](#imu-固定零偏校准) · [静止学习](#静止学习) · [自适应 Madgwick](docs/imu-migration.md#自适应-madgwick) · [IMU 接线与标定](docs/imu-migration.md) · [调试参数](#主要调试参数) · [主机测试](#主机测试)

> **首次上电请断开电机动力，遥控器置于 B=0、C=0。** 进入静止学习档会停机。若当前已在光流模式，B=2、C=1 会保持光流，必须先切回停机才能按下文步骤开始学习。

## 工程目录

| 路径 | 内容 |
| --- | --- |
| [Core/](Core/) | 时钟、GPIO、串口、DMA、SPI、I²C、PWM、RTOS 任务创建及中断入口 |
| [application/](application/) | 姿态解算任务、飞行模式和混控、ADRC、MAVLink 收发、光流接收与快照 |
| [algorithm/](algorithm/) | 通用 PID、滤波、光流解算和光流模式参数 |
| [bsp/](bsp/) | 三款 IMU 的统一接口与驱动、SPL06、微秒时钟、板级 SPI 访问和软件环形缓冲区 |
| [Drivers/](Drivers/) | STM32H7 HAL、CMSIS 及其依赖 |
| [Middlewares/Third_Party/](Middlewares/Third_Party/) | FreeRTOS 10.3.1 和 MAVLink C 头文件 |
| [MDK-ARM/](MDK-ARM/) | Keil 工程、启动汇编与设备调试配置 |
| [docs/](docs/) | 三款 IMU 的引脚、坐标系、标定方法及 Keil Watch 变量 |
| [tests/](tests/) | 在电脑上运行的驱动、姿态解算和模式切换测试 |
| [fly_control_stm.ioc](fly_control_stm.ioc) | STM32CubeMX 外设及引脚配置 |

## 运行架构

```mermaid
flowchart LR
    IMU["BMI088 · SPI1 / ICM45686、ICM42688P · SPI4"] --> ACQ["自动选用一颗 · 统一 IMU 采集"]
    ACQ --> INS["INS · 姿态解算"]
    BARO["可选 SPL06 · I²C2"] -.-> INS
    SENSOR["下视光流与测距 · USART2"] --> RX["FLOW_RX · DMA 环形接收"]
    RX --> EST["光流与离地高度估计"]
    INS --> EST
    GCS["遥控器 / 上位机 · USART3"] --> MAV["MAV_LINK · 指令解析与遥测"]
    MAV --> CTRL["FLY_CTRL · 模式、闭环与混控"]
    INS --> CTRL
    EST --> CTRL
    CTRL --> PWM["TIM3 电机 / TIM5 舵机"]
    INS --> MAV
    MAV --> GCS
```

[main.c](Core/Src/main.c) 初始化时钟与外设，启动 MAVLink 接收与 PWM，再创建任务并启动调度器。FreeRTOS 的节拍频率为 1 kHz。下表的延时是任务循环中的等待时间，实际执行间隔还包含本轮处理时间和调度延迟。

| 任务 | 优先级 | 栈大小（32 位字） | 调度与职责 |
| --- | --- | ---: | --- |
| `bmi_acq` / `icm_parse` | 最高（6） | 512 / 384 | 仅创建所选型号的采集任务；BMI088 每 1 ms 轮询，ICM 由 DRDY + DMA 唤醒解析 |
| `INS` | High | 512 | 按 1 ms 节拍读取 IMU 快照，仅对新时间戳解算姿态；启用 SPL06 时每 20 ms 读取气压数据 |
| `FLY_CTRL` | Normal | 256 | 每轮延时 1 tick。复制光流快照、选择模式、计算控制量、写入 PWM |
| `FLOW_RX` | Normal | 512 | 接收期间每轮延时 2 tick。读取 USART2 循环 DMA 中的新字节并派发整帧 |
| `MAV_LINK` | Normal | 768 | 每轮延时 10 ms。排空 USART3 软件环形缓冲区，解析指令并按周期发送遥测 |
| `defaultTask` | Normal | 128 | CubeMX 默认任务 |

任务定义见 [freertos.c](Core/Src/freertos.c)，节拍及堆配置见 [FreeRTOSConfig.h](Core/Inc/FreeRTOSConfig.h)。USART2 使用 `MAVLINK_COMM_1` 和 512 字节循环 DMA 缓冲区，接收任务通过 DMA 回绕计数及 NDTR 定位新增字节。USART3 使用 `MAVLINK_COMM_0`，实际接收入口是 `HAL_UART_Receive_IT`，逐字节放入软件环形缓冲区。USART3 当前采用阻塞式串口发送。 [光流接收](application/flow_rx.c) · [DMA 接收实现](application/mavlink_port.c) · [USART3 收发](application/mavlink.c)

## 硬件与接口

| 外设 | 引脚及配置 | 用途 |
| --- | --- | --- |
| MCU | STM32H743VIH6，系统时钟 480 MHz | Cortex-M7 飞控主控 |
| SPI1 | PA5 SCK、PA6 MISO、PD7 MOSI；加速度片选 PC15、陀螺片选 PB2 | BMI088 角速度和加速度采集 |
| SPI4 | PE12 SCK、PE13 MISO、PE14 MOSI、PE11 CS、PE15 DRDY；Mode 0，15 MHz | ICM45686 / ICM42688P，DMA2 Stream1 RX、Stream2 TX |
| I²C2 | PB10 SCL、PB11 SDA | 可选 SPL06 气压计，默认关闭 |
| USART2 | PD5 TX、PD6 RX，115200 baud，8N1 | 接收下视光流与测距模块的 MAVLink 数据 |
| USART3 | PD8 TX、PD9 RX，460800 baud，8N1 | 接收遥控及上位机指令，发送飞控遥测 |
| TIM3 | CH4 / PB1 左电机，CH3 / PB0 右电机 | 电调 PWM |
| TIM5 | CH2 / PA1 左舵机，CH1 / PA0 右舵机 | 舵机 PWM |

TIM3 和 TIM5 的 PWM 周期均为 20 ms。正常控制时，代码将电机指令映射为 1000–1900 μs 脉宽，将左右舵机指令限制在 500–1300 μs。停机分支写入双电机 1000 μs、双舵机 900 μs。 [外设配置](fly_control_stm.ioc) · [定时器初始化](Core/Src/tim.c) · [执行器输出](application/Aircraft_ctrl_task.c)

## IMU 固定零偏校准

本流程用一次水平静止采样取得零偏，再手动写入源码。完成后关闭上电采样，每次启动加载固定表。三款 IMU 使用同一流程，各有独立零偏表。

### 1. 准备台架

![机体水平固定、飞控保持原安装方向并断开电机动力的台架示意](docs/images/imu-calibration-bench.svg)

断开电机动力，仅给飞控和调试设备供电。将**飞行器机体**调平并固定，飞控板保持实际安装方向。本工程的 [BOARD_ORIENT_VERTICAL](bsp/bsp_config.h) 表示板子竖装。采样期间不要触碰机体，尽量在传感器温度稳定后复位采样。

### 2. 临时采样并记录

![临时开启采样、记录零偏、写入源码、关闭开关的四步流程](docs/images/imu-calibration-flow.svg)

1. 在 [bsp/bsp_config.h](bsp/bsp_config.h) 中，将目标型号对应的启动开关设为 `1`。BMI088 使用 `IMU_CALIB_BMI088_ON_BOOT`，两款 ICM 共用 `IMU_CALIB_ICM_ON_BOOT`。另一个开关保持 `0`。
2. 用 Keil 编译、烧录并运行。在 Watch 中查看 `g_imu_active_type`，确认选中目标型号。当前选择顺序为 BMI088、ICM45686、ICM42688P。
3. 在采样完成后确认 `g_imu_bias.valid = 1`，记录 `g_imu_bias.gyro[0..2]` 和 `g_imu_bias.accel[0..2]`。若 `valid = 0`，先检查采样。若启动开关仍为 `0`，`valid = 1` 也可能表示已加载旧表。
4. 确认采样期间机体水平静止。程序按默认 500 个新样本求均值，水平时从机体系加速度 Z 轴均值中减去 9.80665 m/s²，再转回板子系。程序检查样本数量，机体是否水平静止需要人工确认。

### 3. 手动保存并恢复固定零偏

将 Watch 中的六个值填入 [bsp/imu/imu_calib.c](bsp/imu/imu_calib.c) 对应的 `s_stored_bias_bmi088`、`s_stored_bias_icm45686` 或 `s_stored_bias_icm42688`。直接复制 `g_imu_bias` 的数组顺序即可，单位分别为 rad/s 和 m/s²。以下数值仅为格式示例，请换成实测值。

```c
static const imu_bias_t s_stored_bias_bmi088 = {
    {0.0010f, -0.0020f, 0.0005f},  /* gyro，板子系 rad/s */
    {0.0200f, -0.0300f, 0.0400f},  /* accel，板子系 m/s² */
    1U
};
```

将两个启动开关都改回 `0`，重新编译并烧录。复位后固件会加载对应型号的固定表。Watch 中临时修改的 RAM 值不会自动写回源码。

保持机体水平静止，在 Watch 中检查 `g_imu_live.gyro` 的均值是否接近零，`g_imu_live.accel` 的均值是否接近机体系 `[0, 0, 9.80665]` m/s²。若偏差明显，先核对安装方向、目标型号和采样时的水平状态。单一姿态只能估计零偏，不能完成加速度计的比例因子和轴间误差标定。

### 4. BMI088 兼容调试字段的换算

优先记录 `g_imu_bias`。若手头只有 `imu_data.gyro_offset` 和 `imu_data.accel_offset`，这两个字段是为旧版调试界面保留的缩放值，来源于 `g_imu_bias`。它们不能按原顺序直接填进零偏表。若采样开关关闭，它们通常只反映已加载的表。

![BMI088 兼容调试字段到板子系零偏表的轴序和符号换算示例](docs/images/imu-bmi088-offset-map.svg)

| 零偏表中的三轴 | 从兼容字段恢复 |
| --- | --- |
| `gyro[0..2]` | `[gyro_offset[0], -gyro_offset[1], -gyro_offset[2]] × BMI_GYRO_UNIT` |
| `accel[0..2]` | `[-accel_offset[1], -accel_offset[2], accel_offset[0]] × BMI_ACCEL_UNIT` |

图中数值仅为演示。这里的换算只适用于本工程的 BMI088 兼容字段，映射见 [INS_task.c](application/INS_task.c)。若已记录 `g_imu_bias`，无需再做这一步。运行中的[静止学习](#静止学习)单独估计剩余陀螺零偏，重启后丢失，不能直接当作板子系固定表填写。

## 飞行模式与控制

串口遥控输入取自 `RC_CHANNELS_OVERRIDE`。CH1–CH4 分别控制横滚、俯仰、油门和偏航。B、C、E、F 分别取自 CH6、CH7、CH5、CH8。下表的 0、1、2 对应固件解码后的开关状态。

**先看当前模式，再看拨杆组合。** 若上一个控制周期处于 `Aircraft_FLOW_RUN`，只有 **B=0、C=0** 切到停机，或 **B=2、C=0** 切到普通 RUN。其余组合均保持光流模式。此时 C=1 允许右杆接管水平控制，右杆回中后交回上位机。退出光流后按下表选档。

| 遥控组合 | 模式 | 控制行为 |
| --- | --- | --- |
| B=0，C=0 | 停机 `Aircraft_ZERO_FORCE` | 电机输出最小脉宽，舵机回中 |
| B=1，C=0 | 光流模式 `Aircraft_FLOW_RUN` | 默认由上位机直接给定俯仰与横滚，进入后可拨到 C=1 允许右杆接管。左横杆调整航向，测距有效且定高开启时跟踪固定离地高度 |
| B=2，C=0 | 手动飞行 `Aircraft_RUN` | 右杆给定姿态，油门杆给定基础推力。E=2 时使用高速操纵参数 |
| B=0，C=2 | `Aircraft_RUN_ADRC` | 保留姿态外环，使用 ADRC 计算三个轴的角速度控制输出 |
| B=2，C=2，E≠2 | 上位机辅助 `Aircraft_Auto` | 上位机提供滚转、俯仰目标及附加推力。遥控器保留基础油门和航向调整 |
| B=2，C=2，E=2 | 俯仰内环调试 | 进入内环调试分支，优先于 Auto |
| B=2，C=1 | 静止学习 `Aircraft_IMU_LEARN` | 取代原横滚外环调试档。双电机 1000 μs、双舵机 900 μs，学习三轴陀螺剩余零偏 |
| 其余组合 | 停机 | 落入停机分支 |

姿态外环根据角度误差给出目标角速度，角速度内环产生控制量。普通飞行、上位机辅助和光流模式使用 PID 内环。混控用左右电机差动实现横滚，左右舵机差动实现俯仰，同向偏转实现偏航。手动飞行分支还包含横滚配平与试验性翻滚逻辑。 [遥控解码](application/mavlink.c) · [模式与混控](application/Aircraft_ctrl_task.c) · [ADRC](application/adrc.c)

### 静止学习

1. **进入**　断开电机动力，将机体放稳，油门归低。从 B=0、C=0 开始，先拨 C=1，再拨 B=2。Keil 中确认 `aircraft_control.aircraft_behaviour` 为 `Aircraft_IMU_LEARN`（编号 3）。
2. **学习**　连续静止 3 秒后开始更新。看到 `g_imu_learning.stationary=1` 后再静置约 40 秒。若搬动机体、加速度异常或采样不连续，程序保留已学零偏，重新计算连续静止时间。
3. **退出**　先将 B 拨回 0，再将 C 拨回 0。**B=2 时直接把 C 拨回 0 会进入 RUN。** 退出后零偏固定，继续用于姿态解算、角速度环和光流旋转补偿。再次进入可以继续学习，重启后清除 RAM 中的学习值。

| Keil Watch | 检查内容 |
| --- | --- |
| `g_imu_active_type` | 0 未选中，1 ICM45686，2 ICM42688P，3 BMI088 |
| `g_imu_learning.enabled` / `stationary` | 前者为 1 表示已进入学习档，后者为 1 表示正在更新 |
| `g_imu_learning.still_ms` / `reject` | 连续静止时间及本帧未通过判定的原因，见[判定条件与原因码](docs/imu-migration.md#静止学习模式) |
| `g_imu_learning.bias_dps` | 机体系 X、Y、Z 轴学到的剩余零偏，单位 °/s。手填表采用板子坐标系和 rad/s，不能直接照抄 |
| `imu_data.INS_gyro[1]` / `g_yaw` | 观察静止时偏航轴角速度的均值和连续一分钟的航向变化 |

[静止学习模块](application/imu_learning.c)仅在学习档使用角速度、加速度模长和方向变化判断机体是否静止。学习不会清零当前航向，缓慢匀速偏航可能被当作零偏，学习时请将机体固定。

### 姿态解算

三款 IMU 默认关闭上电自动标定，统一输出带微秒时间戳的加速度和角速度。BMI088 沿用原工程的手填零偏，两款 ICM 的表目前为零，需按样机填写实测值。[零偏表](bsp/imu/imu_calib.c) · [标定开关](bsp/bsp_config.h)

BMI088 的固定偏航补偿已关闭。[INS_task.c](application/INS_task.c) 中的 `INS_BMI_YAW_STEP_DEG=0.0f` 会跳过原来每 115 ms 增加 0.005° 的修正。这个开关独立于手动标定和静止学习。

INS 将统一输出转换到原控制器使用的轴序和单位，通过 10 Hz 二阶低通后调用原 Madgwick 算法。ICM45686 按 800 Hz 配置滤波，其他型号按 1000 Hz。积分步长取实际采样时间差，重复帧不重复积分。飞控姿态和角速度分别使用 °、°/s，光流与航向遥测使用 rad、rad/s，通过临界区复制完整快照。

**自适应 Madgwick 默认关闭。** 三款 IMU 共用 [madgwick_gain.c](application/madgwick_gain.c) 中的 `g_madgwick_adaptive_enable`。保持 `0` 使用原固定增益 `beta = 0.1f`。在断开电机动力的台架上，可用 Keil Watch 写入 `1`，观察 `g_madgwick_debug.confidence` 和 `g_madgwick_debug.beta_used`。写回 `0` 后下一帧恢复固定增益，复位后恢复源码初始值。

开启后，各模式按加速度模长、重力方向误差和振动量调整加速度修正力度。该开关独立于静止学习，不能提供绝对航向参考。参数尚未实机整定，详见[阈值、恢复条件和 Watch 变量](docs/imu-migration.md#自适应-madgwick)。

| Keil Watch 变量 | 用途 |
| --- | --- |
| `g_madgwick_adaptive_enable` | `0` 关闭，`1` 开启 |
| `g_madgwick_debug.beta_used` / `confidence` | 当前修正增益和权重 |
| `g_madgwick_debug.direction_error_deg` / `vibration_rms_g` | 重力方向误差和加速度波动量 |

每台样机可手填悬停姿态零点。记录平稳悬停时的 `g_pitch` 和 `g_roll`（°），落地停机后在 Keil Watch 分别填入 `g_hover_pitch_zero_deg` 和 `g_hover_roll_zero_deg`。控制姿态用解算角减去对应零点，光流测距投影采用原安装基准。Watch 修改只在本次运行有效，将实测值填入源码中的变量初始值可在重新编译烧录后保留。 [悬停零点变量](application/INS_task.c)

飞控等到首帧有效姿态后才按遥控开关选择飞行模式。启动失败、标定失败或姿态无效时进入停机分支。已经有有效姿态时，采样暂停期间控制器继续使用最近一次有效姿态。型号识别、硬件连接、标定和测试说明见 [三款 IMU 迁移说明](docs/imu-migration.md)。 [INS 实现](application/INS_task.c) · [坐标示意图](Diagram%20of%20the%20coordinate%20system.jpg)

### 光流水平控制与定高

1. 光流估计将 `OPTICAL_FLOW_RAD` 的积分角位移按时间换算为角速度，用机载 IMU 消除镜头旋转造成的视野运动。换算成探头的平移速度后，再扣除探头绕旋转中心运动的速度，结合倾角和旋转中心升降速度，求得沿当前航向的前向、右向速度。
2. 高度估计可由 `OPTICAL_FLOW_RAD.distance` 或 `DISTANCE_SENSOR.current_distance` 更新。探头在旋转中心正下方 5.5 cm，定高使用旋转中心高度，按 `(斜距 + 0.055 m) × cos(roll) × cos(pitch)` 计算。光流速度解算使用 106 帧旋转中心高度的差分补偿升降分量。速度和高度分别低通，并使用独立的有效标志。
3. `FLOW_RUN_XY_VELOCITY_ENABLE=0` 时，上位机直接给定俯仰和横滚，两轴分别限幅到 ±30° 后送入姿态环。C=1 时，右杆超出死区即可接管，沿用普通 RUN 的摇杆到角度映射，回中后交回上位机。上位机指令缺失、停用或超过 1500 ms 时，目标角为 0°。若重新启用水平速度环，低通后的 X、Y 速度分别按 3.5、4.0 缩放后送入速度 PID，再由速度 PID 产生目标角。
4. 从 RUN 切入定高时，锁存切换帧的油门杆值作为悬停基准。基础推力按 `Left_Y × 5.40` 计算，范围为 0–540。例如 80% 油门对应 432。首次测距有效时，高度环用该值初始化积分，随后通过 P、I、D 修正推力，仍跟踪 1.0 m 的目标高度。测距有效期间移动油门杆不会重新设定基准，退出到 RUN 再次切入时重新取值。
5. P 项修正高度偏差，D 项抑制实际升降，I 项缓慢修正维持高度所需的基础推力。积分增量设有速率上限，推力限幅或限速时只允许积分朝减轻受限的方向变化。
6. 测距失效时，基础推力仍按限速过渡到手动回退值（油门杆值 × 3.40）。首次建立高度跟踪后若发生测距中断，恢复时用当时的限速后推力重新初始化积分。将 `FLOW_RUN_HEIGHT_ENABLE` 设为 0 可用手动油门保留当前水平控制方式。

观测有效性受斜距、倾角、积分时间和 IMU 数据时效等条件约束。速度和高度过期或无效时，快照将相应字段置为 `NaN`。光流质量值会保留供调试，当前速度有效性判定依据几何、时间及数值范围。 [观测快照](application/mavlink_flow.c) · [速度与高度解算](algorithm/optical_flow.c) · [闭环实现](application/Aircraft_ctrl_task.c)

## MAVLink 通信

支持 MAVLink common 消息。飞控从 USART3 发送 MAVLink 2，系统 ID 和组件 ID 均为 1。

### 接收消息

| 端口 | 消息 | ID | 处理方式 |
| --- | --- | ---: | --- |
| USART3 | `HEARTBEAT` | 0 | 保存最近一帧的来源系统 ID、组件 ID、心跳载荷、本机接收时间及累计接收数 |
| USART3 | `RC_CHANNELS_OVERRIDE` | 70 | 解析遥控通道、摇杆和开关 |
| USART3 | `SET_ATTITUDE_TARGET` | 82 | 将四元数解算为工程姿态角并保存推力，供 Auto 使用 |
| USART3 | `V2_EXTENSION` | 248 | 光流模式水平控制指令。当前解码俯仰角、横滚角、使能和采样时间回显 |
| USART2 | `OPTICAL_FLOW_RAD` | 106 | 光流积分量、积分时间、质量及该帧斜距 |
| USART2 | `DISTANCE_SENSOR` | 132 | 读取 `current_distance`，将厘米换算为米后更新高度 |

### QGC 速度环调试

当前编译配置 `MAVLINK_QGC_FLOW_DEBUG_ENABLE=0`，发送下节所述的 yaw 遥测。将其设为 `1` 并重新编译后，飞控通过 USART3 发送两路 `DEBUG_VECT`（ID 250），各 10 Hz，心跳为 1 Hz。期望与实测速度取自同一个飞控周期，单位 m/s。

| 组件 ID | 名称 | `x`（前向） | `y`（右向） | `z` |
| --- | --- | --- | --- | --- |
| 25 | `FLOW_SP` | 期望速度 | 期望速度 | 1 表示水平速度环正在使用该给定 |
| 26 | `FLOW_EST` | 速度反馈 | 速度反馈 | 1 表示速度观测有效 |

速度环启用时，`FLOW_EST` 显示 PID 实际使用的反馈值。当前直接姿态控制下，`FLOW_SP` 的速度给定为 `NaN`，`FLOW_EST` 显示滤波后的速度观测。实际送入姿态环的目标角可在 Keil 查看 `aircraft_control.flow_data.control.pitch_target_deg` 和 `roll_target_deg`。

`z=0` 时，该路的 `x`、`y` 为 `NaN`。从 QGC 的 **Analyze Tools → MAVLink Inspector** 打开系统 1，显示全部组件。把组件 25 和 26 的 `x` 加到同一张图，两个 `y` 加到另一张图。用遥控器调试时，先拨 `B=1、C=0` 进入光流模式，再拨 `C=1` 允许右杆接管。调试完成后将 `MAVLINK_QGC_FLOW_DEBUG_ENABLE` 改为 `0` 并重新编译烧录，即可恢复 yaw 遥测。 [调试开关](algorithm/flow_config.h) · [QGC MAVLink Inspector](https://docs.qgroundcontrol.com/Stable_V5.0/en/qgc-user-guide/analyze_view/mavlink_inspector.html)

### 飞控与电脑的 MAVLink 2 消息

以下为 `MAVLINK_QGC_FLOW_DEBUG_ENABLE=0` 时的通信组合。

| 方向 | 消息 | 频率 | 无签名帧大小 | 内容 |
| --- | --- | ---: | ---: | --- |
| 飞控 → 电脑 | `DEBUG`（254） | 5 Hz | 21 字节 | `ind=1` 表示 yaw，`value` 为前右下坐标约定的航向角，单位 rad，范围约为 −π 到 π。 `time_boot_ms` 为该姿态快照在飞控上的采样时间 |
| 电脑 → 飞控 | `V2_EXTENSION`（248） | 10 Hz | 最多 27 字节 | 期望姿态指令与时间回显 |
| 双向 | `HEARTBEAT`（0） | 各 1 Hz | 各 21 字节 | 系统识别。飞控在启动时立即发一帧 |

上述三类消息的原始流量上限为 `5 × 21 + 10 × 27 + 2 × 21 = 417` 字节/秒。ELRS 封装、重传及其他 MAVLink 消息另计，实际转发需联调验证。姿态快照无效或超过 100 ms 时跳过本次 yaw 遥测。飞控的发送周期由 `MAVLINK_YAW_PERIOD_MS` 和 `MAVLINK_HEARTBEAT_PERIOD_MS` 配置。 [发送实现](application/mavlink.c) · [MAVLink 2 序列化](https://mavlink.io/en/guide/serialization.html)

### 光流水平控制指令载荷

电脑发送 `V2_EXTENSION` 时，将 `message_type` 设为本工程约定的 **`0x8002`**，`target_network=0`，`target_system=1`，`target_component=1`。飞控也接受目标系统或组件为 0 的广播。以下偏移相对于该消息的 `payload` 数组，所有多字节数值使用小端编码。

| 字节偏移 | 类型 | 含义 |
| --- | --- | --- |
| 0 | `uint8` | 载荷版本，固定为 1 |
| 1 | `uint8` | 使能，0 将目标角置零，1 采用姿态指令 |
| 2–3 | `int16` | 期望俯仰，前倾为正，单位 0.01° |
| 4–5 | `int16` | 期望横滚，左滚为正，单位 0.01° |
| 6–9 | `uint32` | 回显最近一次 `DEBUG.ind=1` 的 `time_boot_ms`。收到第一帧 yaw 前可填 0 |

电脑端可用 Python 的 `struct.pack("<BBhhI", 1, enabled, pitch_cdeg, roll_cdeg, echo_ms)` 序列化，再将数组尾部补零至 249 字节交给 MAVLink 2 库。MAVLink 2 打包会裁剪尾部零，飞控按固定布局补回。停用时发送 `enabled=0, pitch_cdeg=0, roll_cdeg=0`。飞控按本机接收时间判断 1500 ms 超时，回显值记录在 `pc_data.flow_target_echo_ms`。将 `FLOW_RUN_XY_VELOCITY_ENABLE` 改为 1 并重新构建后，飞控接收 `0x8001`，两个 `int16` 恢复为前向和右向速度，单位 mm/s。心跳接收可通过 `mavlink_get_heartbeat_snapshot()` 读取。 [指令与心跳解析](application/mavlink.c) · [V2_EXTENSION 消息](https://mavlink.io/en/messages/common.html#V2_EXTENSION)

## 主要调试参数

### 样机配平和陀螺零偏

| 参数 | 当前值 | 源文件 |
| --- | --- | --- |
| `LEFT_MOTOR_PWM_OFFSET` / `RIGHT_MOTOR_PWM_OFFSET` | 左 +50 μs，右 0 μs | [Aircraft_ctrl_task.c](application/Aircraft_ctrl_task.c) |
| `g_hover_pitch_zero_deg` / `g_hover_roll_zero_deg` | 俯仰 1.1°，横滚 2.1° | [INS_task.c](application/INS_task.c) |
| `LEARN_HOLD_US` / `LEARN_TIME_CONSTANT_S` | 连续静止 3 秒，学习时间常数 8 秒 | [imu_learning.c](application/imu_learning.c) |
| `g_madgwick_adaptive_enable` | 0 固定增益，1 自适应增益 | [madgwick_gain.c](application/madgwick_gain.c) |

两个电机的偏置在各自的 PWM 映射后相加，最终限幅到 1000–1900 μs。停机和静止学习档直接输出 1000 μs，绕过偏置。换机前请先核对左右电机偏置和悬停零点。

### 光流和定高

光流解算、水平控制和定高参数集中在 [flow_config.h](algorithm/flow_config.h)。以下是仓库当前默认值，推力指令沿用工程内部量纲。

| 参数 | 当前值 | 用途 |
| --- | ---: | --- |
| `FLOW_RUN_HEIGHT_ENABLE` | 1 | 启用光流定高 |
| `FLOW_RUN_TARGET_HEIGHT_M` | 1.0 m | 旋转中心离地高度目标 |
| `FLOW_RUN_HEIGHT_KP/KI/KD` | 68.0 / 3.0 / 20.0 | 高度 P、I、D 增益，I 按秒积分，D 使用垂直速度 |
| `FLOW_RUN_HEIGHT_I_SLEW` | 3.5 /s | 高度积分项最大变化速率 |
| `FLOW_RUN_THRUST_MAX` | 540 | 定高模式混控前的基础推力上限 |
| `FLOW_RUN_THRUST_SLEW` | 250 /s | 混控前基础推力的变化率限制 |
| `FLOW_RUN_XY_VELOCITY_ENABLE` | 0 | 光流模式使用直接姿态指令 |
| `FLOW_RUN_ATTITUDE_MAX_DEG` | 30.0° | 上位机目标角的单轴限幅 |
| `FLOW_RUN_XY_MAX_MPS` | 3.0 m/s | 启用速度环时的单轴速度给定限值 |
| `FLOW_XY_FILTER_TAU_S` / `FLOW_HEIGHT_FILTER_TAU_S` | 0.07 s / 0.05 s | 水平速度及离地高度的低通时间常数 |
| `FLOW_RUN_VZ_FILTER_TAU_S` | 0.08 s | 高度差分得出的升降速度低通时间常数 |
| `FLOW_MIN_DISTANCE_M` / `FLOW_MAX_DISTANCE_M` | 0.08–4.0 m | 光流估计接受的斜距范围 |
| `FLOW_SENSOR_OFFSET_Z_M` | 0.055 m | 探头沿机体正下方距旋转中心的距离 |
| `FLOW_MIN_TILT_COS` | 0.5 | 高度与光流速度共用的倾角投影系数下限，对应 60° 合成倾角 |
| `FLOW_TIMEOUT_MS` / `FLOW_IMU_TIMEOUT_MS` | 100 ms / 10 ms | 光流与测距有效期、光流解算允许的 IMU 数据年龄 |

Keil 调试器中可查看 `aircraft_control.flow_data` 的原始和滤波后速度、高度及有效位。其 `control` 子结构提供控制目标、PID 输出和执行器 CCR；`flow_run.run_hover_thrust` 记录从 RUN 切入时的悬停推力，`PID_flow_height.Iout` 是包含初值的当前积分项，`flow_run.thrust` 是限速后的混控前推力指令。比较这些量可以区分测量失效、控制输出饱和和基础推力偏差。

## 编译与上电检查

1. 克隆仓库。私有仓库需要先用有访问权限的 GitHub 账号完成认证。

   ```bash
   git clone https://github.com/HuangGL03/XUSTBfly_control.git
   cd XUSTBfly_control
   ```

2. 使用 Keil MDK-ARM 5 打开 [MDK-ARM/fly_control_stm.uvprojx](MDK-ARM/fly_control_stm.uvprojx)。工程配置使用 ARM Compiler 6.19 和 `Keil.STM32H7xx_DFP.3.0.0` 设备包。
3. 选择 `fly_control_stm` 目标并执行 **Rebuild**。构建输出位于 `MDK-ARM/fly_control_stm/`，其中 `fly_control_stm.axf` 用于调试，`fly_control_stm.hex` 用于烧录。
4. 连接与飞控板匹配的 SWD 调试器，在 Keil 中选择实际使用的调试器及 STM32H743 对应的 Flash 算法，再执行 **Download**。
5. 台架上将遥控置于停机组合并断开动力输出，保持飞行器水平静止，等待 `g_imu_init_ok=1`、`imu_data.IMU_init_flag=1`。检查 `HEARTBEAT`、航向角符号和 `V2_EXTENSION` 回显。通过 Keil 查看光流速度与高度，并核对电机与舵机通道及停机脉宽。

[CubeMX 配置](fly_control_stm.ioc) 可用于查阅引脚和外设。任务定义、串口回调和部分外设初始化包含手工修改，重新生成代码时应检查这些文件的差异。

## 主机测试

在仓库根目录运行以下命令。Windows 需要 Python 3 和 Visual Studio C++ Build Tools。脚本在临时目录编译并运行测试，不连接飞控。

```powershell
py -3 tests/imu/run_tests.py
py -3 tests/ins/run_tests.py
```

- [IMU 驱动测试](tests/imu/test_imu.c)覆盖芯片识别、初始化回退、数据解码、DMA、轮询与标定。
- [INS 测试](tests/ins/test_ins.c)覆盖三款芯片的轴序、采样时间、静止学习、中断与冻结，以及自适应开关、加速度干扰、振动和倾斜恢复。
- [模式切换测试](tests/ins/test_mode.c)检查学习档四路 PWM、退出后航向锁定、光流保持及俯仰调试等分支。

以上测试使用模拟输入。实机仍需核对传感器方向、静止漂移和执行器输出。

## 当前实现边界

- 光流模式默认接收俯仰、横滚目标，水平速度环默认关闭。定高以观测到的地面为参考，斜坡或地面高度突变会改变测距值。地面纹理和光照会影响光流速度的可用性。
- 光流定高使用下视测距。可选的 SPL06 默认关闭，将 `BSP_ENABLE_SPL06` 设为 1 可启用采集和参考气压高度计算。
- 当前模式选择没有独立的遥控断流超时停机判定。光流观测超时和上位机水平速度指令超时分别由各自逻辑处理。
- 高度与姿态增益、IMU 偏置和执行器中位与当前样机有关。更换板卡、机械结构或传感器安装方向后，需重新核对轴向、零偏和输出行程。
