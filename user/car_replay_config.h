#ifndef _car_replay_config_h_
#define _car_replay_config_h_

#include "car_config.h"
#include "car_follow_config.h"

// Replay controller only. None of these values are used while following.
#define CAR_REPLAY_TARGET_SPEED_MPS        (CAR_VISION_TARGET_SPEED_MPS)
#define CAR_REPLAY_MIN_SPEED_MPS           (CAR_FOLLOW_PWM_MIN_MOVE_SPEED_MPS)
#define CAR_REPLAY_SLOWDOWN_DISTANCE_M     (0.65f)
// Start the single finish maneuver before the speed profile reaches its
// 0.05 m/s floor (0.65 * 0.05 / 0.23 ~= 0.141 m).  This removes the
// minimum-PWM stick-slip zone at the tail of route replay.
#define CAR_REPLAY_STOP_MARGIN_M           (0.141f)
#define CAR_REPLAY_FINISH_FORWARD_M        (0.70f)
#define CAR_REPLAY_FINISH_REVERSE_M        (0.70f)
#define CAR_REPLAY_FINISH_SPEED_MPS        (CAR_REPLAY_TARGET_SPEED_MPS)
#define CAR_REPLAY_LOOKAHEAD_MIN_M         (0.06f)
#define CAR_REPLAY_LOOKAHEAD_BASE_M        (0.08f)
#define CAR_REPLAY_LOOKAHEAD_TIME_S        (0.35f)
#define CAR_REPLAY_LOOKAHEAD_MAX_M         (0.18f)
#define CAR_REPLAY_LOOKAHEAD_CURVATURE_GAIN (0.85f)
#define CAR_REPLAY_HEADING_KP              (0.50f)
#define CAR_REPLAY_HEADING_KI              (0.12f)
#define CAR_REPLAY_HEADING_I_LIMIT_DEG     (8.0f)
#define CAR_REPLAY_YAW_RATE_KD             (0.025f)
#define CAR_REPLAY_STEER_SIGN               (1.0f)
#define CAR_REPLAY_CURVATURE_GAIN          (1.00f)
#define CAR_REPLAY_CURVATURE_LIMIT         (2.20f)
#define CAR_REPLAY_CURVE_MIN_CURVATURE     (0.12f)
#define CAR_REPLAY_TIGHT_CURVATURE         (0.55f)
#define CAR_REPLAY_SHORT_SELECT_CURVATURE  (0.45f)
#define CAR_REPLAY_SIGN_COMPARE_EPS        (0.06f)
#define CAR_REPLAY_TARGET_YAW_DEADBAND_DEG (0.50f)
#define CAR_REPLAY_TARGET_YAW_FILTER_ALPHA (0.35f)
#define CAR_REPLAY_TURN_ENTER_LONG_YAW_DEG (4.0f)
#define CAR_REPLAY_TURN_EXIT_LONG_YAW_DEG  (2.0f)
#define CAR_REPLAY_TURN_EXIT_CURVATURE     (0.07f)
#define CAR_REPLAY_STRAIGHT_CURVATURE_MAX  (0.10f)
#define CAR_REPLAY_STRAIGHT_HEADING_MAX_DEG (4.0f)
#define CAR_REPLAY_STRAIGHT_LOCK_HEADING_DEG (1.2f)
#define CAR_REPLAY_STRAIGHT_YAW_RATE_MAX_DPS (3.0f)
#define CAR_REPLAY_RECORDED_STEER_MIN_DEG  (1.0f)
#define CAR_REPLAY_RECORDED_STEER_LEFT_GAIN  (1.00f)
#define CAR_REPLAY_RECORDED_STEER_RIGHT_GAIN (1.00f)
#define CAR_REPLAY_STEER_FILTER_ALPHA      (0.40f)
#define CAR_REPLAY_PHASE_ADVANCE_LIMIT_M   (0.10f)
#define CAR_REPLAY_PHASE_DELAY_LIMIT_M     (0.20f)
#define CAR_REPLAY_PHASE_SEARCH_STEP_M     (0.025f)
#define CAR_REPLAY_PHASE_DISTANCE_DEG_PER_M (55.0f)
#define CAR_REPLAY_PHASE_POSITION_DEG_PER_M (80.0f)
#define CAR_REPLAY_PHASE_YAW_ERROR_MIN_DEG (2.0f)
#define CAR_REPLAY_PHASE_FILTER_ALPHA      (0.12f)
#define CAR_REPLAY_PHASE_STRAIGHT_ALPHA    (0.25f)
#define CAR_REPLAY_PHASE_MAX_STEP_M        (0.015f)
#define CAR_REPLAY_REFERENCE_BACKSTEP_M    (0.005f)
#define CAR_REPLAY_PWM_PER_MPS             (CAR_FOLLOW_PWM_PER_MPS)
#define CAR_REPLAY_PWM_MIN_MOVE            (CAR_FOLLOW_PWM_MIN_MOVE)
#define CAR_REPLAY_SPEED_KP                (CAR_FOLLOW_SPEED_KP)
#define CAR_REPLAY_SPEED_KI                (CAR_FOLLOW_SPEED_KI)
#define CAR_REPLAY_SPEED_I_LIMIT           (CAR_FOLLOW_SPEED_I_LIMIT)
#define CAR_REPLAY_START_HEADING_MAX_DEG   (15.0f)
#define CAR_REPLAY_HEADING_ABORT_DEG       (120.0f)

// Cross-track feedback closes the lateral degree of freedom that yaw-only
// replay cannot observe.  Units of K are 1/s in the Stanley-style term.
#define CAR_REPLAY_CROSS_TRACK_K           (0.85f)
#define CAR_REPLAY_CROSS_TRACK_SPEED_SOFT_MPS (0.12f)
#define CAR_REPLAY_CROSS_TRACK_STEER_LIMIT_DEG (18.0f)

// Reverse is deliberately slower in curves and while the steering actuator
// is still catching its target.
#define CAR_REPLAY_CURVE_SPEED_GAIN        (1.20f)
#define CAR_REPLAY_CURVE_MIN_SPEED_MPS     (0.11f)
#define CAR_REPLAY_STEER_ERROR_SLOW_DEG    (7.0f)
#define CAR_REPLAY_STEER_ERROR_SPEED_SCALE (0.65f)

// Start alignment: hold the rear wheels until the first replay steering
// target is physically reached and stable.
#define CAR_REPLAY_ALIGN_TOL_RAW           (18)
#define CAR_REPLAY_ALIGN_STABLE_MS         (150U)
#define CAR_REPLAY_ALIGN_TIMEOUT_MS        (3000U)

// The mandatory finish translation stays on the tangent through the recorded
// start instead of running open-loop at a fixed raw steering center.
#define CAR_REPLAY_FINISH_HEADING_KP       (0.65f)
#define CAR_REPLAY_FINISH_YAW_RATE_KD      (0.030f)
#define CAR_REPLAY_FINISH_CROSS_TRACK_K    (0.95f)
#define CAR_REPLAY_FINISH_STEER_LIMIT_DEG  (20.0f)

#endif
