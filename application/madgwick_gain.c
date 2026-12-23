/* Optional accelerometer confidence for the existing six-axis Madgwick filter. */
#include "madgwick_gain.h"
#include <math.h>
#include <stdbool.h>

/* Keil Watch: 0 = original fixed beta (default), 1 = adaptive correction. */
volatile uint8_t g_madgwick_adaptive_enable = 0U;
volatile MadgwickGainDebug g_madgwick_debug;

/* Initial tuning for bench tests. Each weight decreases linearly from 1 to 0. */
#define NORM_FULL_G        0.05f /* absolute deviation from 1 g */
#define NORM_REJECT_G      0.20f
#define ANGLE_FULL_DEG     3.0f
#define ANGLE_REJECT_DEG  15.0f
#define VIB_FULL_G         0.03f
#define VIB_REJECT_G       0.15f
#define VIB_TAU_S          0.05f
#define RECOVERY_TAU_S     0.25f
#define REALIGN_DELAY_S    3.0f
#define GRAVITY_MPS2       9.80665f

static struct {
    bool started;
    float mean[3];
    float variance;
    float mismatch_s;
    float confidence;
} state;

void madgwick_gain_reset(void)
{
    state.started = false; /* Seed the next window from its first valid sample. */
    g_madgwick_debug = (MadgwickGainDebug){0};
}

static float weight(float error, float full, float reject)
{
    if (error <= full)
        return 1.0f;
    if (error >= reject)
        return 0.0f;
    return (reject - error) / (reject - full);
}

/* Exponentially weighted vector variance captures vibration even when
 * opposite accelerations cancel in the 10 Hz low-pass. */
static float vibration_rms(const float a[3], float dt)
{
    const float alpha = dt / (VIB_TAU_S + dt);
    float delta_sq = 0.0f;
    for (unsigned i = 0; i < 3; ++i) {
        const float delta = a[i] - state.mean[i];
        state.mean[i] += alpha * delta;
        delta_sq += delta * delta;
    }
    state.variance = (1.0f - alpha) * (state.variance + alpha * delta_sq);
    return sqrtf(state.variance) / GRAVITY_MPS2;
}

static float direction_error(const float a[3], float norm, const float q[4])
{
    /* The fast quaternion normalisation in INS is approximate. Divide by
     * the squared quaternion norm, which is the length of this gravity vector. */
    const float q_sq = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
    if (norm < 1.0e-6f || q_sq < 1.0e-6f)
        return 180.0f;
    const float gx = 2.0f * (q[1] * q[3] - q[0] * q[2]);
    const float gy = 2.0f * (q[0] * q[1] + q[2] * q[3]);
    const float gz = q_sq - 2.0f * (q[1] * q[1] + q[2] * q[2]);
    const float cosine = (gx * a[0] + gy * a[1] + gz * a[2]) / (norm * q_sq);
    return acosf(fminf(1.0f, fmaxf(-1.0f, cosine))) * 57.2957795f;
}

float madgwick_gain_update(float base_beta, const float raw[3], const float filtered[3],
                           const float q[4], float dt_s)
{
    if (g_madgwick_adaptive_enable != 1U) {
        if (state.started)
            madgwick_gain_reset();
        g_madgwick_debug.confidence = 1.0f;
        g_madgwick_debug.beta_used = base_beta;
        return base_beta;
    }
    if (dt_s <= 0.0f) {
        madgwick_gain_reset();
        return 0.0f;
    }
    if (!state.started) {
        for (unsigned i = 0; i < 3; ++i)
            state.mean[i] = raw[i];
        state.variance = 0.0f;
        state.mismatch_s = 0.0f;
        state.confidence = 0.0f;
        state.started = true;
    }

    const float norm = sqrtf(filtered[0] * filtered[0] + filtered[1] * filtered[1] +
                             filtered[2] * filtered[2]);
    const float norm_g = norm / GRAVITY_MPS2;
    const float angle = direction_error(filtered, norm, q);
    const float vibration = vibration_rms(raw, dt_s);
    const float norm_weight = weight(fabsf(norm_g - 1.0f), NORM_FULL_G, NORM_REJECT_G);
    const float vib_weight = weight(vibration, VIB_FULL_G, VIB_REJECT_G);
    float angle_weight = weight(angle, ANGLE_FULL_DEG, ANGLE_REJECT_DEG);

    /* A tilted start can otherwise reject gravity indefinitely. Only relax
     * the direction test after sustained quiet, near-1 g disagreement. */
    if (norm_weight == 1.0f && vib_weight == 1.0f && angle_weight < 1.0f) {
        state.mismatch_s = fminf(REALIGN_DELAY_S, state.mismatch_s + dt_s);
        if (state.mismatch_s >= REALIGN_DELAY_S)
            angle_weight = 1.0f;
    } else {
        state.mismatch_s = 0.0f;
    }

    /* Suppress bad samples immediately and restore correction gradually. */
    const float target = fminf(norm_weight, fminf(vib_weight, angle_weight));
    if (target <= state.confidence)
        state.confidence = target;
    else
        state.confidence += dt_s / (RECOVERY_TAU_S + dt_s) * (target - state.confidence);

    const float gain = base_beta * state.confidence;
    g_madgwick_debug = (MadgwickGainDebug){
        .beta_used = gain,
        .confidence = state.confidence,
        .accel_norm_g = norm_g,
        .direction_error_deg = angle,
        .vibration_rms_g = vibration,
        .mismatch_s = state.mismatch_s,
    };
    return gain;
}
