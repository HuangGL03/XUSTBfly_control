#ifndef __INS_TASK_H__
#define __INS_TASK_H__
#include <stdbool.h>
#include <stdint.h>
#include "bmi08_defs.h"
#define PI 3.14159265358979323846
#define DEG_TO_RAD 0.01745329 //角度转弧度常量
#define RAD_TO_DEG 57.29578

typedef struct {
    /*
	 BMI088-only legacy debug counts
	*/
    struct bmi08_sensor_data bmi08_accel_raw; //raw accel data
    struct bmi08_sensor_data bmi08_gyro_raw;  //raw gyro data
    float INS_gyro[3];                        //旧控制器轴序的角速度，单位 °/s
    float INS_accel[3];                       //旧解算轴序的加速度，单位 m/s²
    float gyro_offset[3];                     //gyro calibrated data zero shift
    float accel_offset[3];                    //accel calibrated data zero shift
    float INS_quat[4];                        //quaternion array
    float INS_angle_gyro[3];                  // gyro integral get euler angle
    float INS_angle_accel[3];                 // accel resolving get euler angle
    float INS_angle[3];                       //偏航、俯仰、横滚，单位 °
    float alpha;                              //scale factor
                                              /*
	Auxiliary initialization variable
	*/
    bool IMU_init_flag;                       //true only after first usable sample
    float pitch_setup_data;                   // pitch start angle
    float roll_setup_data;                    //roll start angle
    uint32_t sample_us;                       /* DWT timestamp of selected IMU sample */
    uint32_t update_ms;                       /* HAL time for control and optical flow */
} IMU_data_t;
typedef struct {
    float roll_rad, pitch_rad; /* 横滚角、俯仰角，单位 rad；用于将斜距投影成垂直高度 */
    float gyro_rads[3];        /* 姿态解算轴的角速度，rad/s，光流补偿使用前两轴 */
    float quat[4];             /* 同一采样周期的姿态四元数，按 w、x、y、z 排列 */
    uint32_t update_ms;        /* 本次姿态快照的系统时间戳，单位 ms */
    bool valid;                /* 本次加速度计和陀螺仪数据均读取成功 */
} FlowAttitude_t;

/* 任务上下文复制最近的姿态和角速度快照，返回快照的有效标志。 */
bool ins_get_snapshot(IMU_data_t *out);
bool ins_get_flow_attitude(FlowAttitude_t *out);
void INS_task(void const *pvParameters);
const IMU_data_t *get_imu_data_point(void);
#define INS_YAW_ADDRESS_OFFSET 0
#define INS_PITCH_ADDRESS_OFFSET 1
#define INS_ROLL_ADDRESS_OFFSET 2

#define BMI088_ACCEL_3G_SEN 0.0008974358974f
#define BMI088_ACCEL_6G_SEN 0.00179443359375f
#define BMI088_ACCEL_12G_SEN 0.0035888671875f
#define BMI088_ACCEL_24G_SEN 0.007177734375f

#define BMI088_GYRO_2000_SEN 0.00106526443603169529841533860381f
#define BMI088_GYRO_1000_SEN 0.00053263221801584764920766930190693f
#define BMI088_GYRO_500_SEN 0.00026631610900792382460383465095346f
#define BMI088_GYRO_250_SEN 0.00013315805450396191230191732547673f
#define BMI088_GYRO_125_SEN 0.000066579027251980956150958662738366f
#endif
