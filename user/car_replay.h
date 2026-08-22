#ifndef _car_replay_h_
#define _car_replay_h_

#include "car_path.h"
#include "car_replay_config.h"

typedef enum
{
    CAR_REPLAY_RUNNING = 0,
    CAR_REPLAY_FINISHED,
    CAR_REPLAY_PATH_INVALID,
    CAR_REPLAY_HEADING_ERROR,
} car_replay_status_enum;

typedef struct
{
    int16 rear_pwm;
    float steer_deg;
    float target_speed_mps;
    float target_yaw_deg;
    float heading_error_deg;
    float cross_track_error_m;
    float lookahead_m;
    float remaining_m;
    float curvature;
    uint32 path_index;
} car_replay_output_struct;

extern volatile float car_replay_s_m;
extern volatile uint32 car_replay_index;
extern volatile float car_replay_pose_x_m;
extern volatile float car_replay_pose_y_m;
extern volatile float car_replay_cross_track_error_m;
extern volatile float car_replay_target_yaw_deg;
extern volatile float car_replay_phase_offset_m;
extern volatile float car_replay_lookahead_m;

void car_replay_reset(void);
car_replay_status_enum car_replay_update(float delta_s_m, float yaw_deg,
        float yaw_rate_dps, float measured_speed_mps, float measured_steer_deg,
        float dt_s, uint8 drive_enable, car_replay_output_struct *output);
float car_replay_finish_steer(float delta_s_m, float yaw_deg,
        float yaw_rate_dps, int8 drive_direction, float dt_s);

#endif
