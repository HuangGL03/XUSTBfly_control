/**
 * Residual gyro bias for the dedicated stationary mode.
 * Inspired by x-io Fusion bias estimation and acceleration rejection
 * https://github.com/xioTechnologies/Fusion
 * Acceleration gates learning only. The attitude filter is unchanged.
 */
#include "imu_learning.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>

#define LEARN_HOLD_US          3000000U
#define LEARN_TIME_CONSTANT_S  8.0f
#define LEARN_GYRO_MAX_DPS     2.0f
#define LEARN_GRAVITY          9.80665f
#define LEARN_NORM_TOLERANCE   (0.06f * LEARN_GRAVITY)
#define LEARN_MIN_COSINE       0.99756405f /* 4 degrees */
#define LEARN_ACCEL_CHANGE     (0.04f * LEARN_GRAVITY)

volatile ImuLearningStatus g_imu_learning;
static uint32_t still_us;
static bool have_reference;
static float reference_accel[3];

static void reset_interval(ImuLearningReject reason)
{
    have_reference = false;
    still_us = 0U;
    g_imu_learning.still_ms = 0U;
    g_imu_learning.stationary = false;
    g_imu_learning.reject = reason;
}

void imu_learning_set_enabled(bool enabled)
{
    if (enabled == g_imu_learning.enabled)
        return;

    /* The higher-priority INS task owns sample processing and the bias.
     * Make the lower-priority control task's mode transition indivisible. */
    taskENTER_CRITICAL();
    reset_interval(IMU_LEARN_OK);
    g_imu_learning.enabled = enabled;
    taskEXIT_CRITICAL();
}

void imu_learning_interrupt(void)
{
    if (g_imu_learning.enabled)
        reset_interval(IMU_LEARN_SAMPLE_GAP);
}

static ImuLearningReject check_stationary(const float gyro[3], const float a[3],
                                           const float q[4])
{
    /* Bound both the input to the estimator and the residual. A sustained
     * rotation must not progressively move the permitted bias range. */
    for (unsigned i = 0; i < 3; ++i) {
        if (!(fabsf(gyro[i]) <= LEARN_GYRO_MAX_DPS &&
              fabsf(gyro[i] - g_imu_learning.bias_dps[i]) <= LEARN_GYRO_MAX_DPS))
            return IMU_LEARN_GYRO_MOTION;
    }

    const float norm = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    if (!(fabsf(norm - LEARN_GRAVITY) <= LEARN_NORM_TOLERANCE))
        return IMU_LEARN_ACCEL_NORM;

    /* Expected gravity in the attitude filter's axes. Use a signed dot
     * product so an inverted acceleration cannot pass the direction check. */
    const float gx = 2.0f * (q[1] * q[3] - q[0] * q[2]);
    const float gy = 2.0f * (q[0] * q[1] + q[2] * q[3]);
    const float gz = 1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2]);
    if (!(gx * a[0] + gy * a[1] + gz * a[2] >= LEARN_MIN_COSINE * norm))
        return IMU_LEARN_ACCEL_DIRECTION;

    /* A slowly tilting board can pass the instantaneous angle test. */
    if (have_reference) {
        float change_sq = 0.0f;
        for (unsigned i = 0; i < 3; ++i) {
            const float change = a[i] - reference_accel[i];
            change_sq += change * change;
        }
        if (change_sq > LEARN_ACCEL_CHANGE * LEARN_ACCEL_CHANGE)
            return IMU_LEARN_ACCEL_MOTION;
    }
    return IMU_LEARN_OK;
}

static void learn_sample(const float gyro[3], const float accel[3],
                         const float quat[4], uint32_t interval_us)
{
    if (interval_us == 0U) {
        imu_learning_interrupt();
        return;
    }
    const ImuLearningReject reason = check_stationary(gyro, accel, quat);
    if (reason != IMU_LEARN_OK) {
        reset_interval(reason);
        return;
    }

    g_imu_learning.reject = IMU_LEARN_OK;
    if (!have_reference) {
        for (unsigned i = 0; i < 3; ++i)
            reference_accel[i] = accel[i];
        have_reference = true;
        return;
    }
    if (UINT32_MAX - still_us >= interval_us)
        still_us += interval_us;
    g_imu_learning.still_ms = still_us / 1000U;
    if (still_us < LEARN_HOLD_US)
        return;

    g_imu_learning.stationary = true;
    const float dt = (float)interval_us * 1.0e-6f;
    const float gain = dt / (LEARN_TIME_CONSTANT_S + dt);
    for (unsigned i = 0; i < 3; ++i) {
        const float bias = g_imu_learning.bias_dps[i];
        g_imu_learning.bias_dps[i] = bias + gain * (gyro[i] - bias);
    }
}

void imu_learning_correct(float gyro_dps[3], const float accel[3],
                          const float quat[4], uint32_t interval_us)
{
    if (g_imu_learning.enabled)
        learn_sample(gyro_dps, accel, quat, interval_us);

    /* Apply the last estimate in every mode, leaving the stored table intact. */
    for (unsigned i = 0; i < 3; ++i)
        gyro_dps[i] -= g_imu_learning.bias_dps[i];
}
