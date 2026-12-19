/**
 * @file    imu_calib.h
 * @brief   IMU 零偏(零飘)校正,统一在【板子系】处理(轴映射之后、放置旋转之前)。
 *          放在板子系的好处:零偏 = map(芯片原始零偏),只跟芯片有关、
 *          【与平放/竖放无关】—— 一套写死的值平放竖放都通用。
 *
 *  位置:imu_publish 中 imu_axis_apply 之后、imu_orient_apply 之前调用 imu_calib_apply()。
 *  标定时保持机体水平静止，使用 bsp_config.h 中各型号的启动标定选项。
 *  关闭启动标定时，加载 imu_calib.c 内对应的板子系固定零偏。
 */
#ifndef IMU_CALIB_H
#define IMU_CALIB_H

#include <stdint.h>
#include "imu_api.h"   /* ImuData / imu_read */


typedef struct {
    float   gyro[3];    /* 板子系陀螺零偏 (rad/s) */
    float   accel[3];   /* 板子系加速度零偏 (m/s²) */
    uint8_t valid;      /* 1 = 已加载/已标定,apply 才生效 */
} imu_bias_t;

/** @brief 全局零偏(调试器可观测;板子系,与放置无关)。 */
extern volatile imu_bias_t g_imu_bias;

/** @brief 就地从板子系 gyro/accel 减去零偏(valid=0 时不动)。 */
static inline void imu_calib_apply(float gyro[3], float accel[3])
{
    if (!g_imu_bias.valid) {
        return;
    }
    for (int i = 0; i < 3; ++i) {
        gyro[i]  -= g_imu_bias.gyro[i];
        accel[i] -= g_imu_bias.accel[i];
    }
}

/** @brief 上电静止+水平采样标定。采 samples 帧均值算机体系零偏,转回板子系写入
 *         g_imu_bias 并置 valid。在 imu_start() 之后调用，采样时静止且水平。超时保持 valid=0。
 *         debug 时把 g_imu_bias 的值抄进 imu_calib.c 的写死表,即可下次用 stored。 */
void imu_calib_run(unsigned samples);

/** @brief 加载 imu_calib.c 里按芯片写死的零偏(板子系)到 g_imu_bias。
 *         不跑实测标定时用(对应开关设为 0)。 */
void imu_calib_load_stored(void);


#endif /* IMU_CALIB_H */
