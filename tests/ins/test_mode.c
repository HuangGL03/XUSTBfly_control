/* Run the real flight control loop. The simulated scheduler advances the
 * switches at the end of each tick and inspects all four timer channels. */
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "Aircraft_ctrl_task.h"
#include "imu_learning.h"
#include "tim.h"
#include "pid.h"

extern aircraft_control_t aircraft_control;
extern pid_type_def PID_control_roll, PID_rate_pitch;
TIM_HandleTypeDef htim3, htim5;
static ELRS_Data rc = {.B = 2, .C = 1, .F = 2, .Left_Y = 100};
static PC_Data_t pc;
static IMU_data_t pose;
static uint32_t tick;
static float frozen, roll_gain;

uint32_t HAL_GetTick(void) { return tick; }
const ELRS_Data *get_remote_control_point(void) { return &rc; }
const PC_Data_t *get_pc_data_point(void) { return &pc; }
void PC_Data_Clear(void) { pc = (PC_Data_t){0}; }
const IMU_data_t *get_imu_data_point(void) { return &pose; }
bool ins_get_snapshot(IMU_data_t *out) { *out = pose; return pose.IMU_init_flag; }
bool mavlink_flow_get_snapshot(OpticalFlow_Data_t *out, uint32_t ms)
{
    (void)ms;
    *out = (OpticalFlow_Data_t){0};
    return false;
}
void mavlink_flow_publish_control(const OpticalFlow_Control_t *out) { (void)out; }

static void stopped(void)
{
    assert(htim3.ccr[TIM_CHANNEL_3] == 1000 && htim3.ccr[TIM_CHANNEL_4] == 1000);
    assert(htim5.ccr[TIM_CHANNEL_1] == 900 && htim5.ccr[TIM_CHANNEL_2] == 900);
}

void vTaskDelay(TickType_t ticks)
{
    const aircraft_behaviour_e mode = aircraft_control.aircraft_behaviour;
    assert(ticks == 1U);
    assert(g_imu_learning.enabled == (mode == Aircraft_IMU_LEARN));
    if (mode == Aircraft_ZERO_FORCE || mode == Aircraft_IMU_LEARN)
        stopped();
    const float a[3] = {0, 0, 9.80665f}, q[4] = {1, 0, 0, 0};
    float gyro[3] = {0, 0, 0.1f};
    imu_learning_correct(gyro, a, q, 1000U);
    if (tick == 0U) {
        assert(mode == Aircraft_ZERO_FORCE); /* No first IMU frame yet. */
        pose.IMU_init_flag = true;
        roll_gain = PID_control_roll.Kp;
    } else if (tick <= 4000U) {
        assert(mode == Aircraft_IMU_LEARN && PID_control_roll.Kp == roll_gain);
        if (tick == 4000U) {
            assert(g_imu_learning.stationary);
            frozen = g_imu_learning.bias_dps[2];
            assert(frozen > 0.0f);
            rc.C = 0;
            rc.F = 0;
            pose.INS_angle[0] = 32.0f;
        }
    } else {
        assert(g_imu_learning.bias_dps[2] == frozen);
        switch (tick) {
        case 4001:
            assert(mode == Aircraft_RUN && aircraft_control.yaw_set_angle == 32.0f);
            assert(htim3.ccr[TIM_CHANNEL_3] > 1000 && htim3.ccr[TIM_CHANNEL_4] > 1000);
            rc.C = 1;
            break;
        case 4002:
            assert(mode == Aircraft_IMU_LEARN && !g_imu_learning.stationary);
            pose.IMU_init_flag = false;
            break;
        case 4003:
            assert(mode == Aircraft_ZERO_FORCE);
            pose.IMU_init_flag = true;
            rc.B = 1; rc.C = 0;
            break;
        case 4004:
            assert(mode == Aircraft_FLOW_RUN);
            rc.B = 2; rc.C = 1;
            break;
        case 4005:
            assert(mode == Aircraft_FLOW_RUN); /* Preserve manual flow takeover. */
            rc.B = 0; rc.C = 0;
            break;
        case 4006:
            assert(mode == Aircraft_ZERO_FORCE);
            rc.B = 2; rc.C = 1;
            break;
        case 4007:
            assert(mode == Aircraft_IMU_LEARN);
            rc.C = 2; rc.E = 2; rc.F = 2;
            break;
        case 4008:
            assert(mode == Aircraft_InRing_R && fabsf(PID_rate_pitch.Kp - 5.0f) < 0.001f);
            rc.E = 0; rc.F = 0;
            break;
        case 4009:
            assert(mode == Aircraft_Auto);
            rc.B = 0;
            break;
        case 4010:
            assert(mode == Aircraft_RUN_ADRC);
            puts("PASS: learning mode, stopped PWM, freeze, RUN heading, FLOW, pitch debug, Auto, ADRC");
            exit(EXIT_SUCCESS);
        default:
            abort();
        }
    }
    ++tick;
}

int main(void)
{
    Aircraft_ctrl_task(NULL);
    return EXIT_FAILURE;
}
