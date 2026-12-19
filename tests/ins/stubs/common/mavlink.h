#pragma once
#include <stdint.h>
typedef struct { unsigned unused; } mavlink_message_t;
typedef struct {
    float Left_X, Left_Y, Right_X, Right_Y;
    uint8_t B, C, E, F;
} ELRS_Data;
typedef struct {
    float roll, pitch, yaw, thrust, vx_set_mps, vy_set_mps;
    float flow_pitch_set_deg, flow_roll_set_deg;
    uint32_t flow_target_echo_ms, flow_target_update_ms, flow_target_rx_count;
} PC_Data_t;
const ELRS_Data *get_remote_control_point(void);
const PC_Data_t *get_pc_data_point(void);
void PC_Data_Clear(void);
