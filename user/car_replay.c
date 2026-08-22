#include "car_replay.h"
#include <math.h>
#include <string.h>

#pragma section all "cpu0_dsram"

volatile float car_replay_s_m = 0.0f;
volatile uint32 car_replay_index = 0;
volatile float car_replay_pose_x_m = 0.0f;
volatile float car_replay_pose_y_m = 0.0f;
volatile float car_replay_cross_track_error_m = 0.0f;
volatile float car_replay_target_yaw_deg = 0.0f;
volatile float car_replay_phase_offset_m = 0.0f;
volatile float car_replay_lookahead_m = 0.0f;

static float replay_speed_integral = 0.0f;
static float replay_heading_integral = 0.0f;
static float replay_steer_filtered_deg = 0.0f;
static float replay_target_yaw_filtered_deg = 0.0f;
static uint8 replay_target_yaw_valid = 0U;
static float replay_yaw_offset_deg = 0.0f;
static uint8 replay_yaw_offset_valid = 0U;
static float replay_reference_s_m = 0.0f;
static uint8 replay_reference_valid = 0U;
static uint8 replay_turn_active = 0U;
static float replay_pose_yaw_deg = 0.0f;
static uint8 replay_pose_valid = 0U;

static float replay_absf(float value)
{
    return (value >= 0.0f) ? value : -value;
}

static float replay_limitf(float value, float min_value, float max_value)
{
    if(value < min_value) return min_value;
    if(value > max_value) return max_value;
    return value;
}

static float replay_wrap_deg(float value)
{
    while(value > 180.0f) value -= 360.0f;
    while(value < -180.0f) value += 360.0f;
    return value;
}

static uint8 replay_same_curvature_sign(float a, float b)
{
    if((replay_absf(a) < CAR_REPLAY_SIGN_COMPARE_EPS)
            || (replay_absf(b) < CAR_REPLAY_SIGN_COMPARE_EPS)) return 1U;
    return ((a > 0.0f) == (b > 0.0f)) ? 1U : 0U;
}

static uint8 replay_path_has_turn(const car_path_sample_struct *sample)
{
    float neutral = car_path_neutral_steer_deg;
    if(sample == NULL) return 0U;
    return ((replay_absf(sample->curvature_short) >= CAR_REPLAY_CURVE_MIN_CURVATURE)
            || (replay_absf(sample->curvature_long) >= CAR_REPLAY_CURVE_MIN_CURVATURE)
            || (replay_absf(sample->steer_deg - neutral)
                >= CAR_REPLAY_RECORDED_STEER_MIN_DEG)
            || (replay_absf(sample->yaw_change_long_deg)
                >= CAR_REPLAY_TURN_ENTER_LONG_YAW_DEG)) ? 1U : 0U;
}

static float replay_select_curvature(const car_path_sample_struct *sample)
{
    float short_k;
    float long_k;
    if(sample == NULL) return 0.0f;
    short_k = sample->curvature_short;
    long_k = sample->curvature_long;
    if(!replay_same_curvature_sign(short_k, long_k))
    {
        return (replay_absf(short_k) >= CAR_REPLAY_SIGN_COMPARE_EPS) ? short_k : 0.0f;
    }
    if(replay_absf(short_k) >= CAR_REPLAY_SHORT_SELECT_CURVATURE) return short_k;
    if((replay_absf(sample->yaw_change_long_deg) >= CAR_REPLAY_TURN_ENTER_LONG_YAW_DEG)
            || (replay_absf(long_k) >= CAR_REPLAY_CURVE_MIN_CURVATURE))
    {
        return 0.30f * short_k + 0.70f * long_k;
    }
    if(replay_turn_active && (replay_absf(short_k) >= CAR_REPLAY_SIGN_COMPARE_EPS)) return short_k;
    return 0.0f;
}

static void replay_integrate_pose(float delta_s_m, float yaw_deg)
{
    float yaw_record_deg;
    float midpoint_yaw_rad;
    if(!replay_pose_valid || !replay_yaw_offset_valid) return;
    yaw_record_deg = yaw_deg - replay_yaw_offset_deg;
    midpoint_yaw_rad = (replay_pose_yaw_deg
            + 0.5f * (yaw_record_deg - replay_pose_yaw_deg)) * CAR_DEG_TO_RAD;
    car_replay_pose_x_m += delta_s_m * (float)cos((double)midpoint_yaw_rad);
    car_replay_pose_y_m += delta_s_m * (float)sin((double)midpoint_yaw_rad);
    replay_pose_yaw_deg = yaw_record_deg;
}

static float replay_cross_track_error(const car_path_sample_struct *reference)
{
    float yaw_rad;
    float dx;
    float dy;
    if(reference == NULL) return 0.0f;
    yaw_rad = reference->yaw_deg * CAR_DEG_TO_RAD;
    dx = car_replay_pose_x_m - reference->x_m;
    dy = car_replay_pose_y_m - reference->y_m;
    return -(float)sin((double)yaw_rad) * dx + (float)cos((double)yaw_rad) * dy;
}

static float replay_phase_aligned_s(float encoder_s_m, float yaw_deg,
        float total_m, uint8 enable)
{
    float desired_offset = 0.0f;
    float best_cost = 1.0e30f;
    float offset;
    float filter_alpha;
    uint8 search_enable = enable;

    if(search_enable)
    {
        float encoder_yaw_deg;
        if(!car_path_sample_yaw(encoder_s_m, &encoder_yaw_deg, NULL)
                || (replay_absf(encoder_yaw_deg + replay_yaw_offset_deg - yaw_deg)
                    < CAR_REPLAY_PHASE_YAW_ERROR_MIN_DEG)) search_enable = 0U;
    }
    if(search_enable)
    {
        desired_offset = car_replay_phase_offset_m;
        for(offset = -CAR_REPLAY_PHASE_ADVANCE_LIMIT_M;
                offset <= CAR_REPLAY_PHASE_DELAY_LIMIT_M + 0.0001f;
                offset += CAR_REPLAY_PHASE_SEARCH_STEP_M)
        {
            car_path_sample_struct candidate;
            float candidate_s = replay_limitf(encoder_s_m + offset, 0.0f, total_m);
            float yaw_error;
            float distance_penalty;
            float position_error;
            float dx;
            float dy;
            float cost;
            if(replay_reference_valid
                    && (candidate_s > replay_reference_s_m + CAR_REPLAY_REFERENCE_BACKSTEP_M)) continue;
            if(!car_path_sample(candidate_s, &candidate)) continue;
            yaw_error = candidate.yaw_deg + replay_yaw_offset_deg - yaw_deg;
            distance_penalty = (candidate_s - encoder_s_m) * CAR_REPLAY_PHASE_DISTANCE_DEG_PER_M;
            dx = car_replay_pose_x_m - candidate.x_m;
            dy = car_replay_pose_y_m - candidate.y_m;
            position_error = (float)sqrt((double)(dx * dx + dy * dy))
                    * CAR_REPLAY_PHASE_POSITION_DEG_PER_M;
            cost = yaw_error * yaw_error + distance_penalty * distance_penalty
                    + position_error * position_error;
            if(cost < best_cost)
            {
                best_cost = cost;
                desired_offset = candidate_s - encoder_s_m;
            }
        }
    }
    if(desired_offset - car_replay_phase_offset_m > CAR_REPLAY_PHASE_MAX_STEP_M)
        desired_offset = car_replay_phase_offset_m + CAR_REPLAY_PHASE_MAX_STEP_M;
    if(desired_offset - car_replay_phase_offset_m < -CAR_REPLAY_PHASE_MAX_STEP_M)
        desired_offset = car_replay_phase_offset_m - CAR_REPLAY_PHASE_MAX_STEP_M;
    filter_alpha = search_enable ? CAR_REPLAY_PHASE_FILTER_ALPHA : CAR_REPLAY_PHASE_STRAIGHT_ALPHA;
    car_replay_phase_offset_m += (desired_offset - car_replay_phase_offset_m) * filter_alpha;
    car_replay_phase_offset_m = replay_limitf(car_replay_phase_offset_m,
            -CAR_REPLAY_PHASE_ADVANCE_LIMIT_M, CAR_REPLAY_PHASE_DELAY_LIMIT_M);
    encoder_s_m = replay_limitf(encoder_s_m + car_replay_phase_offset_m, 0.0f, total_m);
    if(replay_reference_valid && (encoder_s_m > replay_reference_s_m))
        encoder_s_m = replay_reference_s_m;
    replay_reference_s_m = encoder_s_m;
    replay_reference_valid = 1U;
    return encoder_s_m;
}

static float replay_dynamic_lookahead(float speed_mps, float curvature)
{
    float lookahead = CAR_REPLAY_LOOKAHEAD_BASE_M
            + replay_absf(speed_mps) * CAR_REPLAY_LOOKAHEAD_TIME_S;
    lookahead /= 1.0f + CAR_REPLAY_LOOKAHEAD_CURVATURE_GAIN * replay_absf(curvature);
    return replay_limitf(lookahead, CAR_REPLAY_LOOKAHEAD_MIN_M, CAR_REPLAY_LOOKAHEAD_MAX_M);
}

static float replay_cross_track_steer(float error_m, float speed_mps, float gain,
        float limit_deg)
{
    float steer = -(float)atan((double)(gain * error_m
            / (replay_absf(speed_mps) + CAR_REPLAY_CROSS_TRACK_SPEED_SOFT_MPS)))
            * CAR_RAD_TO_DEG;
    return replay_limitf(steer, -limit_deg, limit_deg);
}

void car_replay_reset(void)
{
    car_replay_s_m = 0.0f;
    car_replay_index = (car_path_count > 0U) ? (car_path_count - 1U) : 0U;
    car_replay_pose_x_m = 0.0f;
    car_replay_pose_y_m = 0.0f;
    car_replay_cross_track_error_m = 0.0f;
    car_replay_target_yaw_deg = 0.0f;
    car_replay_phase_offset_m = 0.0f;
    car_replay_lookahead_m = 0.0f;
    replay_speed_integral = 0.0f;
    replay_heading_integral = 0.0f;
    replay_steer_filtered_deg = 0.0f;
    replay_target_yaw_filtered_deg = 0.0f;
    replay_target_yaw_valid = 0U;
    replay_yaw_offset_deg = 0.0f;
    replay_yaw_offset_valid = 0U;
    replay_reference_s_m = 0.0f;
    replay_reference_valid = 0U;
    replay_turn_active = 0U;
    replay_pose_yaw_deg = 0.0f;
    replay_pose_valid = 0U;
}

car_replay_status_enum car_replay_update(float delta_s_m, float yaw_deg,
        float yaw_rate_dps, float measured_speed_mps, float measured_steer_deg,
        float dt_s, uint8 drive_enable, car_replay_output_struct *output)
{
    car_path_sample_struct encoder_sample;
    car_path_sample_struct reference_sample;
    car_path_sample_struct sample;
    float total_m;
    float remaining_m;
    float reference_s_m;
    float sample_s_m;
    float speed_abs_mps;
    float speed_error;
    float pwm_abs;
    float curvature;
    float feedforward_deg;
    float curvature_feedforward_deg;
    float desired_yaw_rate_dps;
    float steer_deg = 0.0f;
    float cross_steer_deg;
    float target_yaw_error_deg;
    float neutral_steer = car_path_neutral_steer_deg;
    uint8 steer_control_active;
    uint8 recorded_straight;
    uint8 phase_enable;

    if(NULL == output) return CAR_REPLAY_PATH_INVALID;
    memset(output, 0, sizeof(*output));
    if(!car_path_is_ready()) return CAR_REPLAY_PATH_INVALID;
    if(dt_s <= 0.0f) dt_s = CAR_CONTROL_PERIOD_S;
    total_m = car_path_total_length();

    if(!replay_yaw_offset_valid)
    {
        car_path_sample_struct end_sample;
        float start_error_deg;
        if(!car_path_sample(total_m, &end_sample)) return CAR_REPLAY_PATH_INVALID;
        start_error_deg = replay_wrap_deg(end_sample.yaw_deg - yaw_deg);
        if(replay_absf(start_error_deg) > CAR_REPLAY_START_HEADING_MAX_DEG)
        {
            output->remaining_m = total_m;
            return CAR_REPLAY_HEADING_ERROR;
        }
        replay_yaw_offset_deg = yaw_deg - end_sample.yaw_deg;
        replay_yaw_offset_valid = 1U;
        replay_reference_s_m = total_m;
        replay_reference_valid = 1U;
        car_replay_pose_x_m = end_sample.x_m;
        car_replay_pose_y_m = end_sample.y_m;
        replay_pose_yaw_deg = yaw_deg - replay_yaw_offset_deg;
        replay_pose_valid = 1U;
    }

    replay_integrate_pose(delta_s_m, yaw_deg);
    if(delta_s_m < 0.0f) car_replay_s_m += -delta_s_m;
    remaining_m = total_m - car_replay_s_m;
    if(remaining_m <= CAR_REPLAY_STOP_MARGIN_M)
    {
        output->remaining_m = 0.0f;
        return CAR_REPLAY_FINISHED;
    }

    if(!car_path_sample(remaining_m, &encoder_sample)) return CAR_REPLAY_PATH_INVALID;
    phase_enable = replay_path_has_turn(&encoder_sample);
    if(phase_enable) replay_turn_active = 1U;
    reference_s_m = replay_phase_aligned_s(remaining_m, yaw_deg, total_m, phase_enable);
    if(!car_path_sample(reference_s_m, &reference_sample)) return CAR_REPLAY_PATH_INVALID;
    curvature = replay_limitf(replay_select_curvature(&reference_sample)
            * CAR_REPLAY_CURVATURE_GAIN, -CAR_REPLAY_CURVATURE_LIMIT, CAR_REPLAY_CURVATURE_LIMIT);
    car_replay_lookahead_m = replay_dynamic_lookahead(measured_speed_mps, curvature);
    sample_s_m = reference_s_m - car_replay_lookahead_m;
    if(sample_s_m < 0.0f) sample_s_m = 0.0f;
    if(!car_path_sample(sample_s_m, &sample)) return CAR_REPLAY_PATH_INVALID;
    if(replay_path_has_turn(&sample)) replay_turn_active = 1U;

    if(!replay_target_yaw_valid)
    {
        replay_target_yaw_filtered_deg = sample.yaw_deg + replay_yaw_offset_deg;
        replay_target_yaw_valid = 1U;
    }
    else
    {
        target_yaw_error_deg = sample.yaw_deg + replay_yaw_offset_deg
                - replay_target_yaw_filtered_deg;
        if(replay_absf(target_yaw_error_deg) > CAR_REPLAY_TARGET_YAW_DEADBAND_DEG)
            replay_target_yaw_filtered_deg += target_yaw_error_deg
                    * CAR_REPLAY_TARGET_YAW_FILTER_ALPHA;
    }
    output->heading_error_deg = replay_wrap_deg(replay_target_yaw_filtered_deg - yaw_deg);
    if(replay_absf(output->heading_error_deg) > CAR_REPLAY_HEADING_ABORT_DEG)
    {
        output->remaining_m = remaining_m;
        return CAR_REPLAY_HEADING_ERROR;
    }

    car_replay_cross_track_error_m = replay_cross_track_error(&reference_sample);
    speed_abs_mps = CAR_REPLAY_TARGET_SPEED_MPS
            / (1.0f + CAR_REPLAY_CURVE_SPEED_GAIN * replay_absf(curvature));
    if(speed_abs_mps < CAR_REPLAY_CURVE_MIN_SPEED_MPS) speed_abs_mps = CAR_REPLAY_CURVE_MIN_SPEED_MPS;
    if(remaining_m < CAR_REPLAY_SLOWDOWN_DISTANCE_M)
    {
        float finish_speed = CAR_REPLAY_TARGET_SPEED_MPS
                * remaining_m / CAR_REPLAY_SLOWDOWN_DISTANCE_M;
        if(finish_speed < CAR_REPLAY_MIN_SPEED_MPS) finish_speed = CAR_REPLAY_MIN_SPEED_MPS;
        if(speed_abs_mps > finish_speed) speed_abs_mps = finish_speed;
    }

    if(replay_turn_active
            && (replay_absf(sample.curvature_short) <= CAR_REPLAY_TURN_EXIT_CURVATURE)
            && (replay_absf(sample.curvature_long) <= CAR_REPLAY_TURN_EXIT_CURVATURE)
            && (replay_absf(sample.steer_deg - neutral_steer) < CAR_REPLAY_RECORDED_STEER_MIN_DEG)
            && (replay_absf(sample.yaw_change_long_deg) <= CAR_REPLAY_TURN_EXIT_LONG_YAW_DEG)
            && (replay_absf(output->heading_error_deg) <= CAR_REPLAY_STRAIGHT_HEADING_MAX_DEG)
            && (replay_absf(yaw_rate_dps) <= CAR_REPLAY_STRAIGHT_YAW_RATE_MAX_DPS))
        replay_turn_active = 0U;

    curvature = replay_limitf(replay_select_curvature(&sample)
            * CAR_REPLAY_CURVATURE_GAIN, -CAR_REPLAY_CURVATURE_LIMIT, CAR_REPLAY_CURVATURE_LIMIT);
    curvature_feedforward_deg = (float)atan((double)(CAR_WHEELBASE_M * curvature)) * CAR_RAD_TO_DEG;
    recorded_straight = (replay_absf(sample.steer_deg - neutral_steer)
            < CAR_REPLAY_RECORDED_STEER_MIN_DEG) ? 1U : 0U;
    cross_steer_deg = replay_cross_track_steer(car_replay_cross_track_error_m,
            speed_abs_mps, CAR_REPLAY_CROSS_TRACK_K, CAR_REPLAY_CROSS_TRACK_STEER_LIMIT_DEG);

    if(!replay_turn_active
            && (replay_absf(curvature) <= CAR_REPLAY_STRAIGHT_CURVATURE_MAX)
            && recorded_straight
            && (replay_absf(output->heading_error_deg) <= CAR_REPLAY_STRAIGHT_LOCK_HEADING_DEG)
            && (replay_absf(car_replay_cross_track_error_m) < 0.010f)
            && (replay_absf(yaw_rate_dps) <= CAR_REPLAY_STRAIGHT_YAW_RATE_MAX_DPS))
    {
        steer_deg = neutral_steer + cross_steer_deg;
        replay_steer_filtered_deg = steer_deg;
        feedforward_deg = neutral_steer;
        steer_control_active = 0U;
        replay_heading_integral *= 0.80f;
    }
    else
    {
        if(recorded_straight) feedforward_deg = neutral_steer + curvature_feedforward_deg;
        else if(sample.steer_deg >= neutral_steer)
            feedforward_deg = neutral_steer + (sample.steer_deg - neutral_steer)
                    * CAR_REPLAY_RECORDED_STEER_LEFT_GAIN;
        else feedforward_deg = neutral_steer + (sample.steer_deg - neutral_steer)
                    * CAR_REPLAY_RECORDED_STEER_RIGHT_GAIN;
        steer_control_active = 1U;
        if((replay_absf(output->heading_error_deg) > CAR_REPLAY_STRAIGHT_LOCK_HEADING_DEG)
                || (replay_absf(car_replay_cross_track_error_m) >= 0.010f))
        {
            replay_heading_integral += output->heading_error_deg * dt_s;
            replay_heading_integral = replay_limitf(replay_heading_integral,
                    -CAR_REPLAY_HEADING_I_LIMIT_DEG, CAR_REPLAY_HEADING_I_LIMIT_DEG);
        }
        else replay_heading_integral *= 0.95f;
    }

    if(steer_control_active)
    {
        desired_yaw_rate_dps = -speed_abs_mps * curvature * CAR_RAD_TO_DEG;
        steer_deg = feedforward_deg
                - CAR_REPLAY_HEADING_KP * output->heading_error_deg
                - CAR_REPLAY_HEADING_KI * replay_heading_integral
                - CAR_REPLAY_YAW_RATE_KD * (desired_yaw_rate_dps - yaw_rate_dps)
                + cross_steer_deg;
        steer_deg *= CAR_REPLAY_STEER_SIGN;
        steer_deg = replay_limitf(steer_deg, -CAR_STEER_TARGET_LIMIT_DEG, CAR_STEER_TARGET_LIMIT_DEG);
        replay_steer_filtered_deg += (steer_deg - replay_steer_filtered_deg)
                * CAR_REPLAY_STEER_FILTER_ALPHA;
    }
    if(replay_absf(replay_steer_filtered_deg - measured_steer_deg)
            >= CAR_REPLAY_STEER_ERROR_SLOW_DEG)
    {
        speed_abs_mps *= CAR_REPLAY_STEER_ERROR_SPEED_SCALE;
        if(speed_abs_mps < CAR_REPLAY_MIN_SPEED_MPS)
            speed_abs_mps = CAR_REPLAY_MIN_SPEED_MPS;
    }

    if(drive_enable)
    {
        speed_error = speed_abs_mps - replay_absf(measured_speed_mps);
        replay_speed_integral += speed_error * CAR_REPLAY_SPEED_KI * dt_s;
        replay_speed_integral = replay_limitf(replay_speed_integral,
                -CAR_REPLAY_SPEED_I_LIMIT, CAR_REPLAY_SPEED_I_LIMIT);
        pwm_abs = speed_abs_mps * CAR_REPLAY_PWM_PER_MPS
                + speed_error * CAR_REPLAY_SPEED_KP + replay_speed_integral;
        if((speed_abs_mps >= CAR_REPLAY_MIN_SPEED_MPS)
                && (pwm_abs > 0.0f) && (pwm_abs < (float)CAR_REPLAY_PWM_MIN_MOVE))
            pwm_abs = (float)CAR_REPLAY_PWM_MIN_MOVE;
        pwm_abs = replay_limitf(pwm_abs, 0.0f, (float)CAR_REAR_DUTY_LIMIT);
        output->rear_pwm = -(int16)pwm_abs;
        output->target_speed_mps = -speed_abs_mps;
    }

    car_replay_index = sample.lower_index;
    car_replay_target_yaw_deg = replay_target_yaw_filtered_deg;
    output->steer_deg = replay_steer_filtered_deg;
    output->target_yaw_deg = replay_target_yaw_filtered_deg;
    output->remaining_m = remaining_m;
    output->curvature = curvature;
    output->cross_track_error_m = car_replay_cross_track_error_m;
    output->lookahead_m = car_replay_lookahead_m;
    output->path_index = sample.lower_index;
    return CAR_REPLAY_RUNNING;
}

float car_replay_finish_steer(float delta_s_m, float yaw_deg,
        float yaw_rate_dps, int8 drive_direction, float dt_s)
{
    car_path_sample_struct start;
    float heading_error;
    float cross_error;
    float steer;
    (void)dt_s;
    if(!replay_yaw_offset_valid || !car_path_sample(0.0f, &start)) return 0.0f;
    replay_integrate_pose(delta_s_m, yaw_deg);
    heading_error = replay_wrap_deg(start.yaw_deg + replay_yaw_offset_deg - yaw_deg);
    cross_error = replay_cross_track_error(&start);
    steer = car_path_neutral_steer_deg
            + replay_cross_track_steer(cross_error, CAR_REPLAY_FINISH_SPEED_MPS,
                    CAR_REPLAY_FINISH_CROSS_TRACK_K, CAR_REPLAY_FINISH_STEER_LIMIT_DEG);
    if(drive_direction != 0)
    {
        steer += (float)drive_direction
                * (CAR_REPLAY_FINISH_HEADING_KP * heading_error
                   + CAR_REPLAY_FINISH_YAW_RATE_KD * (0.0f - yaw_rate_dps));
    }
    car_replay_cross_track_error_m = cross_error;
    car_replay_target_yaw_deg = start.yaw_deg + replay_yaw_offset_deg;
    return replay_limitf(steer, -CAR_REPLAY_FINISH_STEER_LIMIT_DEG,
            CAR_REPLAY_FINISH_STEER_LIMIT_DEG);
}

#pragma section all restore
