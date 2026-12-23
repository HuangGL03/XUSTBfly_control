/* Exercise the real INS task, filters, fusion and snapshot readers on a host.
 * Only the scheduler, clocks and hardware-facing APIs are simulated. */
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <math.h>
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "task.h"
#include "imu_calib.h"
#include "bsp_config.h"
#include "spl06.h"

static uint64_t now_us;
static imu_type_t sensor;
static jmp_buf first_tick;
static unsigned barometer_init_calls;
volatile imu_status_t g_imu_status;
volatile imu_bias_t g_imu_bias;
I2C_HandleTypeDef hi2c2;

uint64_t bsp_time_us(void) { return now_us; }
uint32_t HAL_GetTick(void) { return (uint32_t)(now_us / 1000U); }
TickType_t xTaskGetTickCount(void) { return HAL_GetTick(); }
void vTaskDelay(TickType_t ticks) { now_us += ticks * 1000U; }
void vTaskSuspend(TaskHandle_t task) { (void)task; abort(); }
void vTaskDelayUntil(TickType_t *wake, TickType_t period)
{
    (void)wake;
    assert(period == 1U);
    longjmp(first_tick, 1);
}

uint8_t SPL06_Init(SPL06_t *dev, I2C_HandleTypeDef *bus)
{
    (void)dev;
    (void)bus;
    assert(g_imu_status.running && g_imu_bias.valid);
    ++barometer_init_calls;
    return 0;
}
void SPL06_Process_Data(SPL06_t *dev) { (void)dev; }
void SPL06_Start_Read_DMA(SPL06_t *dev) { (void)dev; }
bool imu_init(void) { return true; }
void imu_start(void) { g_imu_status.running = 1; }
imu_type_t imu_get_type(void) { return sensor; }
void imu_calib_load_stored(void) { g_imu_bias.valid = 1; }
void imu_calib_run(unsigned count) { assert(count > 0); g_imu_bias.valid = 1; }
bool imu_read(ImuData *out)
{
    /* This pre-calibration snapshot must never reach the attitude estimator. */
    memset(out, 0, sizeof(*out));
    out->timestamp = (uint32_t)now_us;
    return true;
}

/* Expose file-local sample processing to the test without adding a firmware API. */
#include "../../application/INS_task.c"

static void close_to(float actual, float expected, float tolerance)
{
    if (!(fabsf(actual - expected) <= tolerance)) {
        fprintf(stderr, "Expected %.7g +/- %.7g, got %.7g\n", expected, tolerance, actual);
        exit(EXIT_FAILURE);
    }
}

static void submit(ImuData *sample, uint32_t step)
{
    now_us += step;
    sample->timestamp = (uint32_t)now_us;
    assert(ins_process_sample(sample));
}

static void check_timing(unsigned hz, uint32_t period)
{
    IMU_data_t before, after;
    FlowAttitude_t flow;
    ImuData sample = {.gyro = {0, 0, 1}, .accel = {0, 0, 9.80665f}};
    /* First step of a 10 Hz Butterworth filter at the two possible rates. */
    submit(&sample, period);
    assert(ins_get_snapshot(&before) && ins_get_flow_attitude(&flow));
    const float b0 = hz == 800U ? 0.0014603163f : 0.0009446918f;
    close_to(flow.gyro_rads[2], b0, 1e-7f);
    close_to(before.INS_accel[2], b0 * 9.80665f, 1e-6f);

    /* Let the filters settle before measuring a known 1 rad/s yaw rate. */
    for (unsigned i = 1; i < hz / 4; ++i) submit(&sample, period);
    assert(ins_get_snapshot(&before));
    for (unsigned i = 0; i < hz / 4; ++i) submit(&sample, period);
    assert(ins_get_snapshot(&after));
    assert(after.sample_us < before.sample_us); /* Crossed the DWT timestamp wrap. */
    assert(after.sample_us - before.sample_us == 250000U);
    assert(after.update_ms < before.update_ms && after.update_ms - before.update_ms == 250U);
    close_to(after.INS_angle[0] - before.INS_angle[0], -14.323945f, 0.025f);
    close_to(after.INS_angle[1], -g_hover_pitch_zero_deg, 0.001f);
    close_to(after.INS_angle[2], -g_hover_roll_zero_deg, 0.001f);

    /* A second read must not integrate the same timestamp twice. */
    assert(!ins_process_sample(&sample));
    assert(ins_get_snapshot(&before));
    assert(memcmp(before.INS_quat, after.INS_quat, sizeof(after.INS_quat)) == 0);
    submit(&sample, 4U * period);
    assert(ins_get_snapshot(&after));
    close_to(after.INS_angle[0] - before.INS_angle[0], -4e-6f * period * 57.29578f, 0.008f);

    /* After a gap, the same sample remains usable without updating its timestamp. */
    now_us += 20000U;
    assert(!ins_process_sample(&sample));
    assert(ins_get_snapshot(&before) && ins_get_flow_attitude(&flow));
    assert(before.sample_us == after.sample_us);
    assert(before.update_ms == after.update_ms && flow.update_ms == after.update_ms);
    assert(memcmp(before.INS_quat, after.INS_quat, sizeof(after.INS_quat)) == 0);

    /* Accept the next sample even if it was delayed between acquisition and INS. */
    sample.timestamp += period;
    assert(ins_process_sample(&sample));
    assert(ins_get_snapshot(&after));
    assert(after.sample_us - before.sample_us == period);

    /* A long gap still advances the filter using one nominal integration step. */
    submit(&sample, period);
    assert(ins_get_snapshot(&before) && ins_get_flow_attitude(&flow));
    close_to(before.INS_angle[0] - after.INS_angle[0], -1e-6f * period * 57.29578f, 0.008f);
}

static void check_axes(unsigned hz, uint32_t period)
{
    IMU_data_t pid;
    FlowAttitude_t flow;
    ImuData sample = {.gyro = {0.15f, -0.23f, 0.37f}, .accel = {1, -2, 9.5f}};
    for (unsigned i = 0; i < hz / 3; ++i) submit(&sample, period);
    assert(ins_get_snapshot(&pid) && ins_get_flow_attitude(&flow));
    assert(pid.sample_us == sample.timestamp && pid.update_ms == flow.update_ms);
    assert(memcmp(pid.INS_quat, flow.quat, sizeof(flow.quat)) == 0);
    /* Legacy roll, pitch, yaw feedback is (-Z,-X,-Y) in degrees per second. */
    close_to(-pid.INS_gyro[2], -0.15f * 57.29578f, 0.01f);
    close_to(-pid.INS_gyro[0],  0.23f * 57.29578f, 0.01f);
    close_to(-pid.INS_gyro[1], -0.37f * 57.29578f, 0.01f);
    close_to(pid.INS_accel[0], -1.0f, 0.001f);
    close_to(pid.INS_accel[1],  2.0f, 0.001f);
    close_to(pid.INS_accel[2],  9.5f, 0.001f);
    close_to(flow.gyro_rads[0], -0.15f, 0.0001f);
    close_to(flow.gyro_rads[1],  0.23f, 0.0001f);
    close_to(flow.gyro_rads[2],  0.37f, 0.0001f);
    /* Manual hover zero affects controller angles while preserving range projection. */
    g_hover_pitch_zero_deg = -4.0f;
    g_hover_roll_zero_deg = 6.0f;
    submit(&sample, period);
    assert(ins_get_snapshot(&pid) && ins_get_flow_attitude(&flow));
    close_to(pid.INS_angle[1], g_pitch + 4.0f, 0.001f);
    close_to(pid.INS_angle[2], g_roll - 6.0f, 0.001f);
    close_to(flow.roll_rad * 57.29578f, g_roll - INS_ROLL_ALIGNMENT_DEG, 0.001f);
    close_to(flow.pitch_rad * 57.29578f, g_pitch - INS_PITCH_ALIGNMENT_DEG, 0.001f);

    now_us += period;
    sample.timestamp = (uint32_t)now_us;
    sample.gyro[0] = NAN;
    assert(!ins_process_sample(&sample));
    assert(!ins_get_snapshot(&pid) && !ins_get_flow_attitude(&flow));
    sample.gyro[0] = 0.15f;
    submit(&sample, period);
    assert(ins_get_snapshot(&pid) && ins_get_flow_attitude(&flow));
}

static void check_learning(unsigned hz, uint32_t period)
{
    const float g = 9.80665f;
    ImuData s = {.accel = {0, 0, g}};
    assert(!g_imu_learning.enabled);
    for (unsigned i = 0; i < 60U * hz; ++i)
        submit(&s, period);
    close_to(g_yaw, 0.0f, 0.0001f); /* No legacy BMI088 yaw step. */

    /* Input is already in body axes after stored calibration. */
    const float bias[3] = {0.08f, -0.07f, 0.05f};
    for (unsigned i = 0; i < 3; ++i)
        s.gyro[i] = bias[i] * INS_PI_F / 180.0f;
    for (unsigned i = 0; i < 4U * hz; ++i)
        submit(&s, period);
    for (unsigned i = 0; i < 3; ++i)
        assert(g_imu_learning.bias_dps[i] == 0.0f);
    close_to(imu_data.INS_gyro[1], 0.05f, 0.0001f);

    imu_learning_set_enabled(true);
    for (unsigned i = 0; i < 3U * hz; ++i) {
        imu_learning_set_enabled(true); /* Repeated control ticks preserve dwell. */
        submit(&s, period);
        assert(!g_imu_learning.stationary);
    }
    assert(g_imu_learning.still_ms >= 2998U);
    assert(!ins_process_sample(&s)); /* Duplicate frame. */
    assert(!g_imu_learning.stationary);
    ImuData disturbance = s;
    disturbance.gyro[2] = 0.2f;
    submit(&disturbance, period);
    assert(g_imu_learning.reject == IMU_LEARN_GYRO_MOTION);
    assert(g_imu_learning.still_ms == 0U);

    disturbance = s;
    disturbance.accel[2] = 1.2f * g;
    submit(&disturbance, period);
    assert(g_imu_learning.reject == IMU_LEARN_ACCEL_NORM);
    disturbance.accel[2] = 0.8f * g;
    disturbance.accel[0] = 0.6f * g; /* Exactly 1 g, wrong direction. */
    submit(&disturbance, period);
    assert(g_imu_learning.reject == IMU_LEARN_ACCEL_DIRECTION);
    submit(&s, period);
    disturbance = s;
    disturbance.accel[1] = 0.05f * g; /* Below angle limit, above change limit. */
    submit(&disturbance, period);
    assert(g_imu_learning.reject == IMU_LEARN_ACCEL_MOTION);

    for (unsigned i = 0; i < 2U * hz; ++i)
        submit(&s, period);
    now_us += 20000U;
    assert(!ins_process_sample(&s));
    assert(g_imu_learning.reject == IMU_LEARN_SAMPLE_GAP);
    assert(!g_imu_learning.stationary && g_imu_learning.still_ms == 0U);
    submit(&s, period);
    assert(g_imu_learning.still_ms == 0U);
    for (unsigned i = 0; i < 3U * hz; ++i)
        submit(&s, period);
    assert(!g_imu_learning.stationary && g_imu_learning.bias_dps[2] == 0.0f);
    submit(&s, period);
    assert(g_imu_learning.stationary && g_imu_learning.bias_dps[2] > 0.0f);
    for (unsigned i = 0; i < 8U * hz; ++i)
        submit(&s, period);
    close_to(g_imu_learning.bias_dps[2] / bias[2], 0.6321f, 0.002f);
    for (unsigned i = 0; i < 32U * hz; ++i)
        submit(&s, period);
    assert(g_imu_learning.stationary);
    float frozen[3];
    for (unsigned i = 0; i < 3; ++i) {
        frozen[i] = g_imu_learning.bias_dps[i];
        close_to(frozen[i], bias[i], 0.0007f);
        assert(g_imu_live.gyro[i] == s.gyro[i] && g_imu_bias.gyro[i] == 0.0f);
        close_to(imu_data.INS_gyro[i], 0.0f, 0.0007f);
        close_to(flow_attitude.gyro_rads[i], 0.0f, 0.000013f);
    }
    const float yaw_start = g_yaw;
    imu_learning_set_enabled(false);
    assert(!g_imu_learning.enabled && !g_imu_learning.stationary);
    for (unsigned i = 0; i < 60U * hz; ++i)
        submit(&s, period);
    const float drift = g_yaw - yaw_start;
    close_to(drift, 0.0f, 0.03f);
    s.gyro[2] += 0.25f * INS_PI_F / 180.0f;
    for (unsigned i = 0; i < 10U * hz; ++i)
        submit(&s, period);
    close_to(imu_data.INS_gyro[1], 0.25f, 0.0007f);
    close_to(flow_attitude.gyro_rads[2], 0.25f * INS_PI_F / 180.0f, 0.000013f);

    /* Require fresh dwell on re-entry. Motion and invalid data retain bias. */
    imu_learning_set_enabled(true);
    for (unsigned i = 0; i < 2U * hz; ++i)
        submit(&s, period);
    assert(!g_imu_learning.stationary);
    s.accel[0] = NAN;
    s.timestamp = (uint32_t)(now_us += period);
    assert(!ins_process_sample(&s));
    assert(g_imu_learning.reject == IMU_LEARN_SAMPLE_GAP);
    for (unsigned i = 0; i < 3; ++i)
        assert(g_imu_learning.bias_dps[i] == frozen[i]);

    /* A tilted, stationary stand is valid once the attitude has settled.
     * Motion during active learning must break dwell on that same frame. */
    s.accel[0] = 0.0f;
    s.accel[1] = -0.6f * g;
    s.accel[2] = 0.8f * g;
    for (unsigned i = 0; i < 9U * hz; ++i) {
        s.accel[0] = (i & 1U ? 0.003f : -0.003f) * g;
        submit(&s, period);
    }
    assert(g_imu_learning.stationary);
    close_to(g_roll, 36.87f, 0.10f);
    const float learned = g_imu_learning.bias_dps[2];
    assert(learned > frozen[2]);
    s.gyro[2] = 0.25f;
    submit(&s, period);
    assert(!g_imu_learning.stationary && g_imu_learning.still_ms == 0U);
    assert(g_imu_learning.reject == IMU_LEARN_GYRO_MOTION);
    assert(g_imu_learning.bias_dps[2] == learned);
    printf("PASS: %u Hz, motion rejection, dwell, frozen bias, yaw drift %.5f deg/min\n",
           hz, drift);
}

static void repeat_sample(ImuData *sample, uint32_t period, unsigned count)
{
    for (unsigned i = 0; i < count; ++i)
        submit(sample, period);
}

static void check_adaptive(unsigned hz, uint32_t period)
{
    const float g = 9.80665f;
    ImuData s = {.accel = {0, 0, g}};
    assert(g_madgwick_adaptive_enable == 0U && beta == 0.1f);
    repeat_sample(&s, period, 2U * hz);
    s.accel[0] = 0.2f * g;
    repeat_sample(&s, period, hz / 2U);
    const float fixed_error = fabsf(g_pitch);
    assert(fixed_error > 5.0f && g_madgwick_debug.beta_used == beta);
    s.accel[0] = 0.0f;
    repeat_sample(&s, period, 2U * hz);
    close_to(g_pitch, 0.0f, 0.02f);

    /* Repeat a horizontal pulse whose magnitude alone looks like gravity. */
    g_madgwick_adaptive_enable = 1U;
    repeat_sample(&s, period, 2U * hz);
    close_to(g_madgwick_debug.confidence, 1.0f, 0.001f);
    s.accel[0] = 0.2f * g;
    repeat_sample(&s, period, hz / 2U);
    const float adaptive_error = fabsf(g_pitch);
    close_to(g_madgwick_debug.accel_norm_g, 1.0198f, 0.001f);
    assert(g_madgwick_debug.direction_error_deg > 8.0f);
    assert(g_madgwick_debug.vibration_rms_g < 0.03f);
    assert(adaptive_error < 0.55f * fixed_error);
    assert(g_madgwick_debug.beta_used == beta * g_madgwick_debug.confidence);
    s.accel[0] = 0.0f;
    repeat_sample(&s, period, 2U * hz);
    close_to(g_pitch, 0.0f, 0.02f);

    /* Magnitude rejection, then a Watch change back to the current base gain. */
    s.accel[2] = 1.3f * g;
    repeat_sample(&s, period, hz);
    assert(g_madgwick_debug.vibration_rms_g < 0.03f);
    assert(g_madgwick_debug.beta_used == 0.0f && beta == 0.1f);
    beta = 0.07f;
    g_madgwick_adaptive_enable = 0U;
    submit(&s, period);
    assert(g_madgwick_debug.beta_used == beta && g_madgwick_debug.confidence == 1.0f);
    beta = 0.1f;
    s.accel[2] = g;
    repeat_sample(&s, period, hz);
    g_madgwick_adaptive_enable = 1U;
    submit(&s, period);
    assert(g_madgwick_debug.confidence > 0.0f && g_madgwick_debug.confidence < 0.01f);
    repeat_sample(&s, period, 2U * hz);

    /* Alternating vibration cancels in the low-pass. Gyro integration continues. */
    const float yaw_before = g_yaw;
    s.gyro[2] = 0.1f;
    for (unsigned i = 0; i < hz; ++i) {
        s.accel[1] = (i & 1U ? 0.25f : -0.25f) * g;
        submit(&s, period);
    }
    close_to(g_madgwick_debug.accel_norm_g, 1.0f, 0.001f);
    assert(g_madgwick_debug.direction_error_deg < 1.0f);
    assert(g_madgwick_debug.vibration_rms_g > 0.24f && g_madgwick_debug.beta_used == 0.0f);
    close_to(g_yaw - yaw_before, 5.6f, 0.05f);
    close_to(flow_attitude.gyro_rads[2], 0.1f, 0.0001f);
    s = (ImuData){0};
    repeat_sample(&s, period, hz);
    assert(g_madgwick_debug.beta_used == 0.0f && isfinite(g_madgwick_debug.direction_error_deg));
    s.accel[2] = g;
    repeat_sample(&s, period, hz / 3U);
    assert(g_madgwick_debug.confidence > 0.0f && g_madgwick_debug.confidence < 0.8f);
    repeat_sample(&s, period, 2U * hz);
    close_to(g_madgwick_debug.confidence, 1.0f, 0.001f);

    /* Large tilt must be able to converge again after a sustained quiet interval.
     * No credit for duplicate frames or samples missing across a gap. */
    s.accel[1] = -0.6f * g;
    s.accel[2] = 0.8f * g;
    repeat_sample(&s, period, 2U * hz);
    const float mismatch = g_madgwick_debug.mismatch_s;
    assert(mismatch > 1.0f && g_madgwick_debug.beta_used == 0.0f);
    assert(!ins_process_sample(&s) && g_madgwick_debug.mismatch_s == mismatch);
    submit(&s, 20000U);
    assert(g_madgwick_debug.mismatch_s == 0.0f && g_madgwick_debug.beta_used == 0.0f);
    repeat_sample(&s, period, 2U * hz);
    assert(g_madgwick_debug.beta_used == 0.0f);
    repeat_sample(&s, period, 6U * hz);
    close_to(g_roll, 36.87f, 0.1f);
    close_to(g_madgwick_debug.confidence, 1.0f, 0.001f);
    assert(!g_imu_learning.enabled && beta == 0.1f);

    /* Learning still needs explicit permission. The adaptive switch must
     * neither enable learning nor erase a frozen estimate. */
    s.gyro[2] = 0.001f;
    imu_learning_set_enabled(true);
    repeat_sample(&s, period, 5U * hz);
    assert(g_imu_learning.stationary && g_imu_learning.bias_dps[2] > 0.0f);
    imu_learning_set_enabled(false);
    const float frozen = g_imu_learning.bias_dps[2];
    s.accel[0] = NAN;
    s.timestamp = (uint32_t)(now_us += period);
    assert(!ins_process_sample(&s) && !imu_data.IMU_init_flag);
    assert(g_madgwick_debug.confidence == 0.0f);
    s.accel[0] = 0.0f;
    submit(&s, period);
    assert(g_madgwick_debug.confidence < 0.01f && imu_data.IMU_init_flag);
    g_madgwick_adaptive_enable = 0U;
    submit(&s, period);
    assert(g_imu_learning.bias_dps[2] == frozen && g_madgwick_debug.beta_used == beta);
    printf("PASS: %u Hz, 0.2 g pulse for 0.5 s, pitch error %.3f fixed / %.3f adaptive deg, "
           "vibration, gyro, toggling, tilt recovery\n", hz, fixed_error, adaptive_error);
}

int main(int argc, char **argv)
{
    assert(argc == 2 || argc == 3);
    if (!strcmp(argv[1], "ICM45686")) sensor = IMU_TYPE_ICM45686;
    else if (!strcmp(argv[1], "ICM42688")) sensor = IMU_TYPE_ICM42688;
    else if (!strcmp(argv[1], "BMI088")) sensor = IMU_TYPE_BMI088;
    else return EXIT_FAILURE;

    const unsigned hz = sensor == IMU_TYPE_ICM45686 ? 800U : 1000U;
    const uint32_t period = 1000000U / hz;
    /* Cross both 32-bit time bases 375 ms after the one-second startup delay. */
    now_us = (UINT64_C(1) << 32) * 1000U - 1375000U;
    if (setjmp(first_tick) == 0) INS_task(NULL);
    assert(barometer_init_calls == BSP_ENABLE_SPL06);
    IMU_data_t pid;
    FlowAttitude_t flow;
    assert(!ins_get_snapshot(&pid) && !ins_get_flow_attitude(&flow));
    if (argc == 3) {
        if (!strcmp(argv[2], "learn"))
            check_learning(hz, period);
        else if (!strcmp(argv[2], "adaptive"))
            check_adaptive(hz, period);
        else
            return EXIT_FAILURE;
        return 0;
    }
    check_timing(hz, period);
    check_axes(hz, period);
    printf("PASS: %s %u Hz, PID/flow axes, timing, wrap, sample gaps and recovery\n", argv[1], hz);
    return 0;
}
