# 三款 IMU 迁移说明

驱动移植自 [Enhe1988/stm32_mavlink 的 IMU 源码](https://github.com/Enhe1988/stm32_mavlink/tree/9ff04b2d29d1d561bb162fb2b527b37571483afd/bsp/imu)，上游提交为 `9ff04b2d29d1d561bb162fb2b527b37571483afd`。本工程的接线、选型和标定参数见下文，遥控开关与编译步骤见[工程说明](../README.md)。

## 如何选型

同一份固件包含三款驱动，启动时读取芯片 ID，按 **BMI088 → ICM45686 → ICM42688P** 顺序尝试初始化，使用第一颗初始化成功的器件。无需修改型号宏或重新选择编译目标。

| 芯片 | 身份寄存器期望值 | 接口与采集方式 | 当前量程、输出频率 |
| --- | --- | --- | --- |
| ICM45686 | `0xE9` | SPI4，DRDY + DMA | ±16 g、±2000 °/s，800 Hz |
| ICM42688P | `0x47` | SPI4，DRDY + DMA | ±16 g、±2000 °/s，1000 Hz |
| BMI088 | 加速度 `0x1E`、陀螺 `0x0F` | 原 SPI1，每 1 ms 轮询 | ±6 g、±1000 °/s；加速度 800 Hz、陀螺 1000 Hz |

“三款适配”指自动选择一颗工作。两款 ICM 共用 SPI4 片选和 DRDY，属于同一接口的替代器件。该实现没有三传感器融合，也没有运行中的故障换芯片功能。启动选定后的采集或标定失败会保持停机，重新初始化需要重启。

## 硬件连接

BMI088 保留原有连接：

| 信号 | STM32 引脚 |
| --- | --- |
| SPI1 SCK / MISO / MOSI | PA5 / PA6 / PD7 |
| 加速度片选 / 陀螺片选 | PC15 / PB2 |

ICM45686、ICM42688P 使用迁移后的 SPI4 配置：

| 信号 | STM32 引脚 |
| --- | --- |
| SCK | PE12 |
| MISO | PE13 |
| MOSI | PE14 |
| CS | PE11 |
| DRDY / INT1 | PE15，上升沿 EXTI15_10 |

SPI4 使用 Mode 0、8 位数据、软件片选，时钟为 APB2 120 MHz / 8 = 15 MHz。DMA2 Stream1 接收、Stream2 发送，均为 Normal 模式；SPI4、DMA 和 EXTI 中断优先级均为 5。

接线和芯片安装方向须与以上配置及驱动中的轴映射对应。`BOARD_ORIENT_VERTICAL` 沿用本机板卡竖装约定，含义是电路板竖装，标定时飞行器机体仍须水平。外接模块如果芯片朝向不同，需要修改 [imu_frame.c](../bsp/imu/imu_frame.c) 的型号轴映射，不能只接通 SPI 就假定姿态符号正确。

ICM45686 上板调试时，SPI 返回 `HAL_OK`，但 `INTF_CONFIG1_OVRD (0x2D)`、`INT1_CONFIG2 (0x18)` 和两项量程配置曾回读默认值。SPI4 打开 `MasterKeepIOState`（`CFG2.AFCNTR`），使主机外设关闭期间仍驱动 SPI 输出的默认电平。ICM45686 驱动保持 INT1 中断源关闭，等待传感器启动稳定后逐项写入并回读，校验通过才启用 DRDY。

## 上电与标定

默认 `BSP_ENABLE_SPL06=0`，上电跳过 I²C2 和 SPL06 气压计。启用 SPL06 时先完成 IMU 启动，再初始化气压计。

[参数文件](../bsp/bsp_config.h) 当前默认配置：

| 参数 | 值 | 行为 |
| --- | ---: | --- |
| `IMU_CALIB_BMI088_ON_BOOT` | 0 | 继续使用原 BMI088 固定零偏 |
| `IMU_CALIB_ICM_ON_BOOT` | 0 | 加载对应型号的 ICM 固定零偏 |
| `IMU_CALIB_SAMPLES` | 500 | 开启上电标定时使用 500 个不同时间戳的有效采样 |
| `IMU_CALIB_TIMEOUT_MS` | 3000 | 开启上电标定时的等待上限 |

默认在启动采集前加载固定零偏。`g_imu_init_ok=1` 且 `imu_data.IMU_init_flag=1` 表示 INS 已启动并发布首帧有效姿态。

BMI088 原始零偏转换为板子坐标系下的 SI 单位后保存于 [imu_calib.c](../bsp/imu/imu_calib.c)，统一发布时只扣除一次。[INS_task.c](../application/INS_task.c) 中的 `INS_BMI_YAW_STEP_DEG` 已设为 0，跳过原先每 115 ms 的固定航向修正。

两款 ICM 的表当前都是零值。使用对应型号时，在 `s_stored_bias_icm45686` 或 `s_stored_bias_icm42688` 填入板子坐标系 XYZ 零偏，陀螺仪用 `rad/s`，加速度计用 `m/s²`。

需要重新测量零偏时，可临时开启对应的上电标定开关，保持机体水平静止。标定每 2 ms 取样，超时后 `g_imu_bias.valid` 保持为 `0`。标定成功后，将 `g_imu_bias` 的值填入对应表，再关闭开关。

## 静止学习模式

三款 IMU 共用 [imu_learning.c](../application/imu_learning.c) 和 [imu_learning.h](../application/imu_learning.h)。控制任务通过 `imu_learning_set_enabled()` 切换学习状态，INS 对每个新样本调用 `imu_learning_correct()`。采样异常时 `imu_learning_interrupt()` 中断连续静止计时，保留上次估计。

1. 在地面断开电机动力，油门归低，先回 B=0、C=0 停机。若已进入光流模式，直接切到 B=2、C=1 仍然保持光流，必须先退出光流。
2. 保持 B=0，将 C 拨到 1，再将 B 拨到 2。确认 `aircraft_control.aircraft_behaviour == Aircraft_IMU_LEARN`（编号 3）。该档代替横滚外环调试，E、F 和油门均不参与。电机保持 1000 μs，舵机保持 900 μs。飞行中切入学习档会停机。
3. 机体放稳后观察 `g_imu_learning`。连续静止 3 秒后开始更新，建议再静置约 40 秒。移动、振动超限、无效采样或超过 10 ms 的采样间隔都会重新计时。这里的时间判断仅用于学习，未增加电机停机条件。
4. 先将 B 拨回 0，再将 C 拨回 0。B=2 时直接将 C 拨到 0 会进入 RUN。退出即冻结并继续扣除已学零偏，重新进入时从已有估计继续，重新计时。复位后 RAM 学习值归零，手动标定表和悬停配平保持原值。

| Keil Watch | 含义 |
| --- | --- |
| `g_imu_learning.enabled` | 1 表示当前模式允许学习 |
| `g_imu_learning.stationary` | 1 表示已通过连续静止判定，正在更新 |
| `g_imu_learning.still_ms` | 当前这一段连续静止的毫秒数，包含最初的 3 秒 |
| `g_imu_learning.bias_dps[0..2]` | 机体系 X、Y、Z 轴剩余零偏，单位 °/s，顺序与 `g_imu_live.gyro` 一致。手动表使用板子系 rad/s，不能直接照抄 |
| `g_imu_learning.reject` | 0 无异常，1 采样不连续，2 角速度过大，3 加速度模长异常，4 重力方向不符，5 加速度矢量变化过大 |
| `imu_data.INS_gyro[1]` | 扣除手填值和学习值并低通后的偏航轴角速度，单位 °/s。静止时看一段时间的均值 |

静止判定借鉴 [x-io Fusion 的零偏估计](https://github.com/xioTechnologies/Fusion/blob/main/Fusion/FusionBias.c)和[加速度方向判定](https://github.com/xioTechnologies/Fusion#acceleration-rejection)。本工程按实际采样间隔更新一阶低通估计，时间常数为 8 秒。每轴的手动校正后角速度及剩余角速度均须在 ±2°/s 内，加速度模长须在 0.94–1.06 g 内，实测与四元数预测的重力方向夹角须在 4° 内，加速度矢量相对该段起点变化不超过 0.04 g。参数集中在 [imu_learning.c](../application/imu_learning.c) 顶部。

上述判定只控制零偏学习。学习不会将当前姿态清零。绕重力方向的匀速慢转可能被六轴 IMU 当作零偏，应在固定台面上学习。噪声、温度变化和传感器自身零偏都会影响实测结果。

## 自适应 Madgwick

三款 IMU 共用 [madgwick_gain.c](../application/madgwick_gain.c)。`g_madgwick_adaptive_enable` 默认是 `0U`，直接使用 [INS_task.c](../application/INS_task.c) 中的 `beta`，初值为 `0.1f`。只有写入 `1` 才启用自适应，所有模式均生效。该开关只调整加速度修正项，保留陀螺积分、手动标定、静止学习和悬停配平。六轴 IMU 仍没有绝对航向参考。

首次测试请断开电机动力，固定机体，在 Keil Watch 添加 `g_madgwick_adaptive_enable` 和 `g_madgwick_debug`。写入 `1` 后从下一个有效样本开始计算，写回 `0` 后下一帧恢复固定增益，保留当前姿态。Watch 改动仅对本次运行有效。要更改上电默认值，修改开关的源码初始值并重新编译烧录。

| `g_madgwick_debug` 成员 | 含义 |
| --- | --- |
| `beta_used` / `confidence` | 本帧修正增益和权重，`beta_used = beta × confidence`。关闭时正常采样的权重为 1，其余诊断量清零 |
| `accel_norm_g` | 10 Hz 低通后的加速度模长。偏离 1 g 超过 0.05 g 开始降权，达到 0.20 g 时权重为零 |
| `direction_error_deg` | 低通后加速度与上一帧四元数预测重力的夹角。超过 3° 开始降权，达到 15° 时方向权重为零 |
| `vibration_rms_g` | 低通前三轴加速度相对滑动均值的均方根波动，时间常数 50 ms。超过 0.03 g 开始降权，达到 0.15 g 时权重为零 |
| `mismatch_s` | 模长和振动均在全权重范围内、方向误差仍大于 3° 的连续时长。达到 3 秒时放宽方向限制，使倾斜放置时的姿态可以重新收敛 |

各区间线性降权，取三项最小值。权重下降立即生效，恢复采用时间常数 0.25 秒的一阶低通。新启用或采样中断后从零逐步恢复。持续强振动可能使解算长时间仅依赖陀螺，持续平稳的线加速度也可能触发方向恢复。以上阈值是台架测试初值，尚未用实机扑翼数据整定。

## 姿态与原控制器的兼容

数据链为“芯片原始计数 → 型号轴映射 → 板子系零偏扣除 → 安装方向旋转 → 机体系陀螺剩余零偏扣除 → 原控制器轴序适配 → 低通 → Madgwick”。

- `ImuData` / `g_imu_live` 保留扣除板子系零偏后、扣除学习值前的机体系数据，加速度为 m/s²，角速度为 rad/s，时间戳为微秒。另保留未映射、未扣偏置的原始计数。
- `imu_data`：保留原飞控结构和轴序，`INS_gyro` 为 °/s，`INS_angle` 顺序为 yaw、pitch、roll，单位 °。
- `FlowAttitude_t`：延续原光流接口，角度 rad、角速度 rad/s，保留原坐标符号。
- 原 Madgwick 算法、俯仰 -1.1° 和横滚 -2.1° 配平保留。低通截止频率仍为 10 Hz，滤波采样率根据所选型号设置。
- 积分步长采用相邻采样的时间差。同一采样不会重复积分；时间戳自然回绕按无符号差值处理。
- 控制任务每轮通过 `ins_get_snapshot()` 复制完整姿态，不混用不同采样的字段。光流也获取完整快照。

BMI088 的 Bosch 驱动原先对加速度先做 `(Z, X, -Y)` 重排，统一驱动在初始化后将底层重排置为恒等，再由统一链路完成转换，避免重复旋转。原调试结构中的 BMI088 原始数据字段仍按旧轴序提供。零偏现在以浮点数扣除，避免旧实现将结果写回整型时的小数截断。

原 PID/ADRC、混控、MAVLink、光流与定高逻辑保留，包括从 RUN 切入定高时锁存当前油门、定高推力上限 540，以及 C=1 时允许右杆接管光流水平姿态。

## 姿态未就绪时的停机

控制任务在以下情况下进入 `Aircraft_ZERO_FORCE`。

1. 启动阶段尚无有效姿态，包括检测、初始化、标定期间。
2. 没有检测到可用器件，初始化或采集任务创建失败，或者标定失败。
3. 运行中姿态已失效，例如采集到非有限的加速度或角速度。

停机时左右电机均输出 **1000 μs**，左右舵机均输出 **900 μs**。启动初始化或标定失败时 INS 会挂起，排除原因后需重启。

已经有有效姿态时，采样暂停期间飞控继续使用最近一帧姿态，跟随当前遥控模式。光流旋转补偿和航向遥测使用各自的快照时效判定。

## Keil 调试变量

| 变量 | 观察内容 |
| --- | --- |
| `g_imu_active_type` | 0=未选中、1=ICM45686、2=ICM42688P、3=BMI088 |
| `g_imu_detected_mask` | 位 0/1/2 分别表示上述三款芯片身份命中 |
| `g_imu_selftest` | 每款芯片 ID、ICM 初始化返回码、最终选择和初始化结果 |
| `g_imu_status` | 样本、DRDY、丢失 DRDY、DMA 启动失败、SPI 错误、无效样本计数及采集启动状态 |
| `g_imu_bias` | 板子系零偏和 `valid` 标志 |
| `g_imu_init_ok` | 驱动启动与所需标定完成；运行中是否新鲜还须看姿态快照 |
| `g_imu_live` | 最近一次 INS 接受的统一采样 |
| `g_imu_loop_count` | INS 实际处理的新采样数量 |
| `imu_data.sample_us` / `update_ms` | 最近一次姿态所对应的采样时间 |
| `aircraft_control.aircraft_behaviour` | 当前控制模式；失效时进入停机 |
| `aircraft_control.IMU_data->IMU_init_flag` | 控制任务当前使用的姿态快照的有效标志 |

`imu_data.IMU_init_flag` 表示最近快照有效。判断 IMU 是否在实时更新时，观察 `g_imu_status.sample_count` 和 `g_imu_loop_count` 是否持续增长。

## Keil 与内存配置

打开 [fly_control_stm.uvprojx](../MDK-ARM/fly_control_stm.uvprojx)，选择 `fly_control_stm` 并执行 Rebuild。工程已加入 `bsp/imu` 头文件路径、7 个 IMU C 源文件和 `bsp_platform.c`，继续使用 ARM Compiler 6.19、原启动文件及自动生成的 scatter 布局。

FreeRTOS 堆调整为 24 KiB，INS 栈为 512 个 32 位字。仅创建所选芯片的采集任务：BMI088 栈 512 字，ICM 解析任务栈 384 字。新增微秒时钟基于 DWT，原延时接口保留。

SPI4 DMA 缓冲通过 Arm `__at` section 放到 DMA 可访问的 AXI SRAM：

| 区域 | 地址 | 长度 |
| --- | --- | ---: |
| 原 USART2 接收缓冲 | `0x24000000` | 512 字节 |
| SPI4 TX | `0x24000200` | 15 字节 |
| SPI4 RX 双缓冲 | `0x24000220` | 30 字节 |

本工程未启用 DCache，迁移没有引入上游的全局 MPU/Cache 改动。如果以后启用 DCache，必须同步处理这些 DMA 区域的缓存一致性。不能把 DMA 缓冲移动到 DMA1/2 无法访问的 DTCM。

[CubeMX 配置](../fly_control_stm.ioc) 已同步 SPI4、DMA、中断和 RTOS 参数。CubeMX 再生成后仍须检查手工 IMU 源文件组、头文件路径、回调与用户代码段。

## 验证记录

- 包含自适应增益开关的版本已按 Keil 工程的源文件清单使用 Arm Compiler 6.19 编译并链接 74 个 C 源文件和 1 个启动汇编。原工程的汇编器弃用、Bosch 驱动多余括号和 AHRS 头文件大小写警告仍存在。
- 链接映射已确认三个 DMA 区域互不重叠，并确认 SPI4 / DMA / EXTI 入口已链接到处理函数。
- 主机测试覆盖 56 组驱动场景：识别组合、初始化失败回退、任务失败、解码、DMA 双缓冲、BMI088 轮询、零偏与标定超时。
- 三款芯片的 INS 测试覆盖轴序、单位、800/1000 Hz、实际积分时间、重复帧、时间戳回绕、采样间隔、无效数据及恢复。另有静止学习、零偏冻结、模式切换、自适应开关、横向加速度脉冲、振动抑制和倾斜恢复测试。
- 另外用实际控制任务完成主机回归，检查 RUN / FLOW 姿态无效时的四路停机脉宽、恢复行为，以及定高悬停油门和摇杆接管规则。

驱动及 INS 自动测试可从工程根目录运行（需要 Python 3 和 MSVC C++ Build Tools 或原生 GCC）：

```powershell
py -3 tests/imu/run_tests.py
py -3 tests/ins/run_tests.py
```

本版本只做了编译、静态链接检查和模拟外设测试，尚未烧录验证。首次实物验证时断开动力，检查所选型号、姿态符号、学习档四路脉宽及退出后零偏是否冻结。
