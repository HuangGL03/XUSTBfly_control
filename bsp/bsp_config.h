#ifndef BSP_CONFIG_H
#define BSP_CONFIG_H

/* The original XUST board is installed vertically. */
#define BOARD_ORIENT_VERTICAL

/* Use the per-sensor offsets in imu_calib.c. Set the matching option to 1
 * to measure offsets with the aircraft stationary and level at startup. */
#define IMU_CALIB_BMI088_ON_BOOT  0
#define IMU_CALIB_ICM_ON_BOOT     0
#define IMU_CALIB_SAMPLES         500U
#define IMU_CALIB_TIMEOUT_MS      3000U

/* Populate and enable the SPL06 before using barometric height. */
#ifndef BSP_ENABLE_SPL06
#define BSP_ENABLE_SPL06 0
#endif

#endif /* BSP_CONFIG_H */
