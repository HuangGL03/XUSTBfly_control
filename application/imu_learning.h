#ifndef IMU_LEARNING_H
#define IMU_LEARNING_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    IMU_LEARN_OK = 0,
    IMU_LEARN_SAMPLE_GAP,
    IMU_LEARN_GYRO_MOTION,
    IMU_LEARN_ACCEL_NORM,
    IMU_LEARN_ACCEL_DIRECTION,
    IMU_LEARN_ACCEL_MOTION
} ImuLearningReject;

/* Keil Watch. Bias follows g_imu_live.gyro XYZ, in degrees per second. */
typedef struct {
    bool enabled;
    bool stationary;
    ImuLearningReject reject;
    uint32_t still_ms;
    float bias_dps[3];
} ImuLearningStatus;

extern volatile ImuLearningStatus g_imu_learning;

/* Control task. Changing mode clears the dwell timer and retains the bias. */
void imu_learning_set_enabled(bool enabled);

/* INS task. Break the continuous still interval on missing/invalid samples. */
void imu_learning_interrupt(void);

/* INS task, once per new frame, before low-pass filtering. Correct the
 * manually calibrated body gyro in place. Acceleration (m/s^2) and the
 * previous quaternion use Madgwick axes. A zero interval breaks the dwell. */
void imu_learning_correct(float gyro_dps[3], const float accel[3],
                          const float quat[4], uint32_t interval_us);

#endif
