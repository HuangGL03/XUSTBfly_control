#ifndef MADGWICK_GAIN_H
#define MADGWICK_GAIN_H

#include <stdint.h>

/* Keil Watch. Only the enable flag is an input. */
typedef struct {
    float beta_used;
    float confidence;          /* 0..1, fixed at 1 when disabled */
    float accel_norm_g;        /* after the INS low-pass */
    float direction_error_deg; /* measured versus predicted gravity */
    float vibration_rms_g;     /* before the INS low-pass */
    float mismatch_s;          /* quiet, near-1 g direction disagreement */
} MadgwickGainDebug;

extern volatile uint8_t g_madgwick_adaptive_enable;
extern volatile MadgwickGainDebug g_madgwick_debug;

/* INS task only. Both accelerations are in Madgwick axes (m/s^2).
 * q is the previous wxyz attitude. Pass dt_s = 0 on a sampling gap. */
void madgwick_gain_reset(void);
float madgwick_gain_update(float base_beta, const float raw[3], const float filtered[3],
                           const float q[4], float dt_s);

#endif
