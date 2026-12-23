/**
 * @file INS_task.c
 * @brief Unified IMU acquisition, legacy XUST attitude and flow interfaces.
 * Original Madgwick integration by 张兆博 (2025-10-16).
 * Driver source and hardware assumptions are documented in README.md.
 */
#include "INS_task.h"
#include "biquad_filter.h"
#include "bsp_config.h"
#include "bsp_platform.h"
#include "imu_api.h"
#include "imu_calib.h"
#include "imu_learning.h"
#include "madgwick_gain.h"
#include "cmsis_os.h"
#include "i2c.h"
#include "spl06.h"
#include <math.h>
#include <string.h>

#define INS_PI_F 3.14159265358979323846f
#define INS_MAX_INTEGRATION_GAP_US 10000U
#define INS_BMI_YAW_STEP_DEG 0.0f /* Legacy step per 115 ms, disabled. */
#define INS_PITCH_ALIGNMENT_DEG 1.1f
#define INS_ROLL_ALIGNMENT_DEG 2.1f

#if BSP_ENABLE_SPL06
SPL06_t spl06_inst;
#endif
IMU_data_t imu_data;
static FlowAttitude_t flow_attitude;
volatile ImuData g_imu_live;
volatile uint8_t g_imu_init_ok;
volatile uint32_t g_imu_loop_count;

volatile float beta = 0.1f; /* Base gain. Optional g_madgwick_adaptive_enable in madgwick_gain.c. */
volatile float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;
float g_roll, g_pitch, g_yaw;
/* In Keil Watch, enter the g_pitch and g_roll readings at steady hover. */
volatile float g_hover_pitch_zero_deg = INS_PITCH_ALIGNMENT_DEG;
volatile float g_hover_roll_zero_deg = INS_ROLL_ALIGNMENT_DEG;
static BiquadFilter_t gyro_filter[3], accel_filter[3];
static float nominal_dt;
static uint32_t previous_us;
static bool have_previous;
static uint32_t last_comp_ms;

static float InvSqrt(float x)
{
    /* Keep the two original Newton steps without aliasing float through long*. */
    uint32_t bits;
    float y;
    memcpy(&bits, &x, sizeof(bits));
    bits = 0x5f3759dfU - (bits >> 1);
    memcpy(&y, &bits, sizeof(y));
    const float halfx = 0.5f * x;
    y = y * (1.5f - halfx * y * y);
    return y * (1.5f - halfx * y * y);
}

static void MadgwickAHRSupdateIMU(float gx, float gy, float gz, float ax, float ay, float az,
                                  float deltat, float correction_gain)
{
    float recipNorm;
    float s0, s1, s2, s3;
    float qDot1, qDot2, qDot3, qDot4;
    float _2q0, _2q1, _2q2, _2q3, _4q0, _4q1, _4q2, _8q1, _8q2, q0q0, q1q1, q2q2, q3q3;

    // 四元数导数 (来自陀螺仪)
    qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
    qDot2 = 0.5f * (q0 * gx + q2 * gz - q3 * gy);
    qDot3 = 0.5f * (q0 * gy - q1 * gz + q3 * gx);
    qDot4 = 0.5f * (q0 * gz + q1 * gy - q2 * gx);

    // 仅在加速度有效时才进行修正 (防止除以0)
    if (correction_gain != 0.0f && (ax != 0.0f || ay != 0.0f || az != 0.0f)) {
        // 归一化加速度计读数
        recipNorm = InvSqrt(ax * ax + ay * ay + az * az);
        ax *= recipNorm;
        ay *= recipNorm;
        az *= recipNorm;

        // 辅助变量
        _2q0 = 2.0f * q0;
        _2q1 = 2.0f * q1;
        _2q2 = 2.0f * q2;
        _2q3 = 2.0f * q3;
        _4q0 = 4.0f * q0;
        _4q1 = 4.0f * q1;
        _4q2 = 4.0f * q2;
        _8q1 = 8.0f * q1;
        _8q2 = 8.0f * q2;
        q0q0 = q0 * q0;
        q1q1 = q1 * q1;
        q2q2 = q2 * q2;
        q3q3 = q3 * q3;

        // 梯度下降算法 (目标函数)，基于重力向量 [0, 0, 1]
        s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
        s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 +
             _4q1 * az;
        s2 = 4.0f * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 +
             _4q2 * az;
        s3 = 4.0f * q1q1 * q3 - _2q1 * ax + 4.0f * q2q2 * q3 - _2q2 * ay;

        // 归一化梯度
        recipNorm = InvSqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
        s0 *= recipNorm;
        s1 *= recipNorm;
        s2 *= recipNorm;
        s3 *= recipNorm;

        // 应用修正 (用梯度减去陀螺仪漂移)
        qDot1 -= correction_gain * s0;
        qDot2 -= correction_gain * s1;
        qDot3 -= correction_gain * s2;
        qDot4 -= correction_gain * s3;
    }

    // 积分四元数导数
    q0 += qDot1 * deltat;
    q1 += qDot2 * deltat;
    q2 += qDot3 * deltat;
    q3 += qDot4 * deltat;

    // 归一化四元数
    recipNorm = InvSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    q0 *= recipNorm;
    q1 *= recipNorm;
    q2 *= recipNorm;
    q3 *= recipNorm;
}

static void update_euler(void)
{
    // Roll (横滚角，绕 X 轴旋转)
    float sinr_cosp = 2.0f * (q0 * q1 + q2 * q3);
    float cosr_cosp = 1.0f - 2.0f * (q1 * q1 + q2 * q2);
    g_roll = atan2f(sinr_cosp, cosr_cosp) * (180.0f / INS_PI_F);

    // Pitch (俯仰角，绕 Y 轴旋转)
    float sinp = 2.0f * (q0 * q2 - q3 * q1);
    if (fabsf(sinp) >= 1.0f) {
        // 使用 copysign 处理 90 度死锁情况
        g_pitch = copysignf(INS_PI_F / 2.0f, sinp) * (180.0f / INS_PI_F);
    } else {
        g_pitch = asinf(sinp) * (180.0f / INS_PI_F);
    }

    // Yaw (偏航角，绕 Z 轴旋转)
    float siny_cosp = 2.0f * (q0 * q3 + q1 * q2);
    float cosy_cosp = 1.0f - 2.0f * (q2 * q2 + q3 * q3);
    g_yaw = atan2f(siny_cosp, cosy_cosp) * (180.0f / INS_PI_F);
}

/* This correction belongs to the original BMI088 and its stored calibration. */
static void compensate_bmi_yaw(uint32_t now)
{
    if (INS_BMI_YAW_STEP_DEG == 0.0f || imu_get_type() != IMU_TYPE_BMI088 || IMU_CALIB_BMI088_ON_BOOT ||
        (uint32_t)(now - last_comp_ms) < 115U) {
        return;
    }
    last_comp_ms = now;
    const float half = INS_BMI_YAW_STEP_DEG * (INS_PI_F / 180.0f) * 0.5f;
    const float w = cosf(half), z = sinf(half);
    float t0 = w * q0 - z * q3;
    float t1 = w * q1 - z * q2;
    float t2 = w * q2 + z * q1;
    float t3 = w * q3 + z * q0;
    float norm = InvSqrt(t0 * t0 + t1 * t1 + t2 * t2 + t3 * t3);
    q0 = t0 * norm;
    q1 = t1 * norm;
    q2 = t2 * norm;
    q3 = t3 * norm;
}

static void ins_filter_init(float sample_hz)
{
    nominal_dt = 1.0f / sample_hz;
    have_previous = false;
    madgwick_gain_reset();
    for (unsigned i = 0; i < 3; ++i) {
        BiquadFilter_Setup(&gyro_filter[i], sample_hz, 10.0f);
        BiquadFilter_Setup(&accel_filter[i], sample_hz, 10.0f);
    }
}

static void invalidate_attitude(void)
{
    imu_learning_interrupt();
    madgwick_gain_reset();
    taskENTER_CRITICAL();
    imu_data.IMU_init_flag = false;
    flow_attitude.valid = false;
    taskEXIT_CRITICAL();
}

const IMU_data_t *get_imu_data_point(void) { return &imu_data; }

bool ins_get_snapshot(IMU_data_t *out)
{
    if (out == NULL)
        return false;
    taskENTER_CRITICAL();
    *out = imu_data;
    taskEXIT_CRITICAL();
    return out->IMU_init_flag;
}

bool ins_get_flow_attitude(FlowAttitude_t *out)
{
    if (out == NULL)
        return false;
    taskENTER_CRITICAL();
    *out = flow_attitude;
    taskEXIT_CRITICAL();
    return out->valid;
}

/* ImuData is in SI body axes. The existing PID/ADRC loops index the original
 * gyro layout in deg/s. Madgwick and the optical flow model use (-Z,-X,+Y)
 * from that layout, not the unmodified ImuData gyro. */
static bool ins_process_sample(const ImuData *sample)
{
    uint32_t delta_us = sample->timestamp - previous_us;
    const uint32_t age_us = (uint32_t)bsp_time_us() - sample->timestamp;
    if (have_previous && delta_us == 0U) {
        if (age_us > INS_MAX_INTEGRATION_GAP_US) {
            imu_learning_interrupt();
            madgwick_gain_reset();
        }
        return false;
    }
    for (unsigned i = 0; i < 3; ++i) {
        if (!isfinite(sample->accel[i]) || !isfinite(sample->gyro[i])) {
            invalidate_attitude();
            return false;
        }
    }
    /* Integrate one nominal interval when the sensor resumes after a long gap. */
    float dt = nominal_dt;
    uint32_t continuous_us = 0U;
    if (have_previous && delta_us <= INS_MAX_INTEGRATION_GAP_US) {
        dt = delta_us * 1.0e-6f;
        if (age_us <= INS_MAX_INTEGRATION_GAP_US)
            continuous_us = delta_us;
    }
    previous_us = sample->timestamp;
    have_previous = true;
    const uint32_t now = HAL_GetTick();
    const float accel[3] = {-sample->accel[0], -sample->accel[1], sample->accel[2]};
    const float previous_quat[4] = {q0, q1, q2, q3};
    float body_dps[3];
    for (unsigned i = 0; i < 3; ++i)
        body_dps[i] = sample->gyro[i] * (180.0f / INS_PI_F);
    imu_learning_correct(body_dps, accel, previous_quat, continuous_us);
    const float gyro_dps[3] = {body_dps[1], body_dps[2], body_dps[0]};
    IMU_data_t next = {0};
    next.alpha = 0.98f;
    /* Retain the old BMI088 debug fields, including the Bosch (Z,X,-Y) layout.
     * PID inputs use calibrated SI readings above, never these raw counts. */
    if (imu_get_type() == IMU_TYPE_BMI088) {
        next.bmi08_accel_raw.x = sample->raw_accel[2];
        next.bmi08_accel_raw.y = sample->raw_accel[0];
        next.bmi08_accel_raw.z = (int16_t)-sample->raw_accel[1];
        next.bmi08_gyro_raw.x = sample->raw_gyro[0];
        next.bmi08_gyro_raw.y = sample->raw_gyro[1];
        next.bmi08_gyro_raw.z = sample->raw_gyro[2];
        const float counts_per_accel = 32768.0f / (9.80665f * 6.0f);
        const float counts_per_gyro = 32768.0f / (1000.0f * (INS_PI_F / 180.0f));
        next.accel_offset[0] = g_imu_bias.accel[2] * counts_per_accel;
        next.accel_offset[1] = -g_imu_bias.accel[0] * counts_per_accel;
        next.accel_offset[2] = -g_imu_bias.accel[1] * counts_per_accel;
        next.gyro_offset[0] = g_imu_bias.gyro[0] * counts_per_gyro;
        next.gyro_offset[1] = -g_imu_bias.gyro[1] * counts_per_gyro;
        next.gyro_offset[2] = -g_imu_bias.gyro[2] * counts_per_gyro;
    }
    for (unsigned i = 0; i < 3; ++i) {
        next.INS_gyro[i] = BiquadFilter_Apply(&gyro_filter[i], gyro_dps[i]);
        next.INS_accel[i] = BiquadFilter_Apply(&accel_filter[i], accel[i]);
    }

    const float to_rad = INS_PI_F / 180.0f;
    const float gx = -next.INS_gyro[2] * to_rad;
    const float gy = -next.INS_gyro[0] * to_rad;
    const float gz = next.INS_gyro[1] * to_rad;
    const float gain = madgwick_gain_update(beta, accel, next.INS_accel, previous_quat,
                                            continuous_us ? dt : 0.0f);
    MadgwickAHRSupdateIMU(gx, gy, gz, next.INS_accel[0], next.INS_accel[1], next.INS_accel[2],
                          dt, gain);
    compensate_bmi_yaw(now);
    update_euler();
    if (!isfinite(g_roll) || !isfinite(g_pitch) || !isfinite(g_yaw)) {
        invalidate_attitude();
        return false;
    }

    next.INS_angle[0] = -g_yaw;
    next.INS_angle[1] = g_pitch - g_hover_pitch_zero_deg;
    next.INS_angle[2] = g_roll - g_hover_roll_zero_deg;
    next.INS_quat[0] = q0;
    next.INS_quat[1] = q1;
    next.INS_quat[2] = q2;
    next.INS_quat[3] = q3;
    next.sample_us = sample->timestamp;
    next.update_ms = now - age_us / 1000U;
    next.IMU_init_flag = true;
    /* The hover reference is for control. Range projection uses sensor alignment. */
    FlowAttitude_t flow = {.roll_rad = (g_roll - INS_ROLL_ALIGNMENT_DEG) * (float)DEG_TO_RAD,
                           .pitch_rad = (g_pitch - INS_PITCH_ALIGNMENT_DEG) * (float)DEG_TO_RAD,
                           .gyro_rads = {gx, gy, gz},
                           .quat = {q0, q1, q2, q3},
                           .update_ms = next.update_ms,
                           .valid = true};
    taskENTER_CRITICAL();
    g_imu_live = *sample;
    imu_data = next;
    flow_attitude = flow;
    ++g_imu_loop_count;
    taskEXIT_CRITICAL();
    return true;
}

static bool start_imu(void)
{
    if (!imu_init())
        return false;
    bool calibrate =
        imu_get_type() == IMU_TYPE_BMI088 ? IMU_CALIB_BMI088_ON_BOOT : IMU_CALIB_ICM_ON_BOOT;
    if (!calibrate)
        imu_calib_load_stored();
    imu_start();
    if (!g_imu_status.running)
        return false;
    if (calibrate) {
        imu_calib_run(IMU_CALIB_SAMPLES);
        if (!g_imu_bias.valid)
            return false;
    }
    return true;
}

void INS_task(void const *pvParameters)
{
    (void)pvParameters;
    vTaskDelay(pdMS_TO_TICKS(1000U));
    g_imu_init_ok = start_imu();
    if (!g_imu_init_ok) {
        invalidate_attitude();
        for (;;)
            vTaskSuspend(NULL);
    }
#if BSP_ENABLE_SPL06
    const bool barometer_ready = SPL06_Init(&spl06_inst, &hi2c2) == 0U;
#endif
    /* Only ICM-45686 has an 800 Hz gyro. Process new timestamps exactly once. */
    ins_filter_init(imu_get_type() == IMU_TYPE_ICM45686 ? 800.0f : 1000.0f);
    /* Never pass a pre-calibration snapshot into the attitude controller. */
    ImuData sample;
    if (imu_read(&sample)) {
        previous_us = sample.timestamp;
        have_previous = true;
    }
    TickType_t wake = xTaskGetTickCount();
#if BSP_ENABLE_SPL06
    uint32_t last_baro_ms = HAL_GetTick();
#endif
    for (;;) {
#if BSP_ENABLE_SPL06
        uint32_t now = HAL_GetTick();
        if (barometer_ready && (uint32_t)(now - last_baro_ms) >= 20U) {
            last_baro_ms = now;
            if (spl06_inst.data_ready)
                SPL06_Process_Data(&spl06_inst);
            SPL06_Start_Read_DMA(&spl06_inst);
        }
#endif
        if (imu_read(&sample)) {
            (void)ins_process_sample(&sample);
        } else {
            invalidate_attitude();
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(1U));
    }
}
