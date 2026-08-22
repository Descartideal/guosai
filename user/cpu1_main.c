/*********************************************************************************************************************
 * TC387QP vision worker task.
 * CPU1 consumes immutable camera buffers, runs the tracker from PSPR1/DSPR1, and publishes a sequence-locked result.
 ********************************************************************************************************************/
#include "zf_common_headfile.h"
#include "../code/vision_calibration_store.h"
#include "../code/vision_shared.h"
#include "../code/vision_tag_tracker.h"
#include "car_follow_config.h"
#include "car_nav.h"
#include "car_replay.h"
#include "IfxStm.h"

#define VISION_EXPOSURE_MIN             (16U)
#define VISION_EXPOSURE_MAX             (128U)
#define VISION_EXPOSURE_ENABLED         (1U)
#define VISION_EXPOSURE_INTERVAL        (20U)
#define VISION_EXPOSURE_SETTLE_FRAMES   (4U)
#define VISION_EXPOSURE_LOST_HOLD       (15U)
#define VISION_EXPOSURE_SEARCH_INTERVAL (25U)
#define VISION_EXPOSURE_ROI_WHITE_LOW   (180U)
#define VISION_EXPOSURE_ROI_WHITE_HIGH  (246U)
#define VISION_EXPOSURE_ROI_BLACK_HIGH  (118U)
#define VISION_EXPOSURE_ROI_SAT_HIGH    (120U)
/* Keep IPS traffic tiny: only the tuning parameters are shown. */
#define VISION_DISPLAY_INTERVAL_MS   (200U)
#define VISION_UI_Y0                 (0U)
#define VISION_UI_ROW                (18U)
#define VISION_UI_VALUE_X            (64U)

static void vision_ips_status_labels_show(void);

typedef struct
{
    uint8 p10;
    uint8 p90;
    uint16 saturated_permille;
} vision_exposure_roi_stats_t;

static void vision_debug_output_uart(const char *str)
{
    if(str != NULL)
    {
        debug_send_buffer((const uint8 *)str, (uint32)strlen(str));
    }
}

static void vision_ips_detach_debug_screen(void)
{
    debug_output_struct info;

    debug_output_struct_init(&info);
    info.output_uart = vision_debug_output_uart;
    debug_output_init(&info);
}

static int32 vision_round_float_to_i32(float value)
{
    return (int32)((value >= 0.0f) ? (value + 0.5f) : (value - 0.5f));
}

static const char *vision_state_text(void)
{
    switch(car_state)
    {
        case CAR_STATE_FOLLOW_RECORD: return "REC";
        case CAR_STATE_WAIT:          return "READY";
        case CAR_STATE_RETURN:        return "BACK";
        case CAR_STATE_PARK_STOP:     return "PARK";
        case CAR_STATE_FINISHED:      return "DONE";
        case CAR_STATE_ERROR:         return "ERR";
        case CAR_STATE_RECORD_FULL:   return "FULL";
        default:                      return "WAIT";
    }
}

static void vision_ips_clear_value_row(uint8 row)
{
    ips200_show_string(VISION_UI_VALUE_X, VISION_UI_Y0 + (uint16)row * VISION_UI_ROW, "          ");
}

static void vision_ips_clear_values(void)
{
    uint8 row;

    for(row = 0U; row < 13U; row++)
    {
        vision_ips_clear_value_row(row);
    }
}

static void vision_ips_status_init(void)
{
    ips200_set_font(IPS200_8X16_FONT);
    ips200_set_color(RGB565_RED, RGB565_BLACK);
    ips200_clear();
    vision_ips_status_labels_show();
}

static void vision_ips_status_labels_show(void)
{
    ips200_show_string(0U, VISION_UI_Y0, "ST:");
    ips200_show_string(0U, VISION_UI_Y0 + VISION_UI_ROW, "ERR:");
    ips200_show_string(0U, VISION_UI_Y0 + 2U * VISION_UI_ROW, "DX:");
    ips200_show_string(0U, VISION_UI_Y0 + 3U * VISION_UI_ROW, "DIST:");
    ips200_show_string(0U, VISION_UI_Y0 + 4U * VISION_UI_ROW, "REC:");
    ips200_show_string(0U, VISION_UI_Y0 + 5U * VISION_UI_ROW, "REM:");
    ips200_show_string(0U, VISION_UI_Y0 + 6U * VISION_UI_ROW, "PT:");
    ips200_show_string(0U, VISION_UI_Y0 + 7U * VISION_UI_ROW, "SA:");
    ips200_show_string(0U, VISION_UI_Y0 + 8U * VISION_UI_ROW, "YAW:");
    ips200_show_string(0U, VISION_UI_Y0 + 9U * VISION_UI_ROW, "SPWM:");
    ips200_show_string(0U, VISION_UI_Y0 + 10U * VISION_UI_ROW, "CT:");
    ips200_show_string(0U, VISION_UI_Y0 + 11U * VISION_UI_ROW, "TY:");
    ips200_show_string(0U, VISION_UI_Y0 + 12U * VISION_UI_ROW, "EXP:");
}

static void vision_ips_status_update(const vision_tag_result_t *result, uint16 exposure)
{
    int32 remaining_mm;

    ips200_set_color(RGB565_RED, RGB565_BLACK);
    vision_ips_status_labels_show();
    vision_ips_clear_values();
    (void)result;

    ips200_show_string(VISION_UI_VALUE_X, VISION_UI_Y0, vision_state_text());
    ips200_show_uint(VISION_UI_VALUE_X, VISION_UI_Y0 + VISION_UI_ROW,
                     car_error_code, 3U);
    if((result != NULL) && (result->valid != 0U))
    {
        ips200_show_int(VISION_UI_VALUE_X, VISION_UI_Y0 + 2U * VISION_UI_ROW,
                        result->error_x_px, 5U);
        ips200_show_int(VISION_UI_VALUE_X, VISION_UI_Y0 + 3U * VISION_UI_ROW,
                        result->distance_mm, 5U);
    }
    else
    {
        ips200_show_string(VISION_UI_VALUE_X, VISION_UI_Y0 + 2U * VISION_UI_ROW, "-----");
        ips200_show_string(VISION_UI_VALUE_X, VISION_UI_Y0 + 3U * VISION_UI_ROW, "-----");
    }

    remaining_mm = (car_state == CAR_STATE_RETURN)
            ? vision_round_float_to_i32(car_replay_remaining_m * 1000.0f)
            : vision_round_float_to_i32(car_record_s_m * 1000.0f);
    ips200_show_int(VISION_UI_VALUE_X, VISION_UI_Y0 + 4U * VISION_UI_ROW,
                    vision_round_float_to_i32(car_record_s_m * 1000.0f), 6U);
    ips200_show_int(VISION_UI_VALUE_X, VISION_UI_Y0 + 5U * VISION_UI_ROW,
                    remaining_mm, 6U);
    ips200_show_uint(VISION_UI_VALUE_X, VISION_UI_Y0 + 6U * VISION_UI_ROW,
                     car_path_count, 4U);
    ips200_show_int(VISION_UI_VALUE_X, VISION_UI_Y0 + 7U * VISION_UI_ROW,
                    car_steer_abs_raw, 5U);
    ips200_show_int(VISION_UI_VALUE_X, VISION_UI_Y0 + 8U * VISION_UI_ROW,
                    vision_round_float_to_i32(car_yaw_unwrapped_deg), 5U);
    ips200_show_int(VISION_UI_VALUE_X, VISION_UI_Y0 + 9U * VISION_UI_ROW,
                    car_steer_pwm_output, 6U);
    ips200_show_int(VISION_UI_VALUE_X, VISION_UI_Y0 + 10U * VISION_UI_ROW,
                     vision_round_float_to_i32(car_replay_cross_track_error_m * 1000.0f), 6U);
    ips200_show_int(VISION_UI_VALUE_X, VISION_UI_Y0 + 11U * VISION_UI_ROW,
                     vision_round_float_to_i32(car_replay_target_yaw_deg), 6U);
    ips200_show_uint(VISION_UI_VALUE_X, VISION_UI_Y0 + 12U * VISION_UI_ROW,
                     exposure, 4U);
}

static uint8 vision_exposure_percentile(const uint16 histogram[64],
                                        uint32 total,
                                        uint16 permille)
{
    uint32 cumulative = 0U;
    uint32 target = (total * permille + 999U) / 1000U;
    uint8 bin;

    for(bin = 0U; bin < 64U; ++bin)
    {
        cumulative += histogram[bin];
        if(cumulative >= target)
        {
            return (uint8)((bin << 2) + 2U);
        }
    }
    return 255U;
}

static uint8 vision_exposure_measure_roi(const uint8 *image,
                                         const vision_tag_result_t *result,
                                         vision_exposure_roi_stats_t *stats)
{
    uint16 histogram[64];
    int32 margin_x;
    int32 margin_y;
    int32 x0;
    int32 y0;
    int32 x1;
    int32 y1;
    int32 x;
    int32 y;
    uint32 total = 0U;
    uint32 saturated = 0U;

    if((image == NULL) || (result == NULL) || (stats == NULL)
            || (result->detected == 0U)
            || (result->bbox.width < 8) || (result->bbox.height < 8))
    {
        return 0U;
    }

    memset(histogram, 0, sizeof(histogram));
    margin_x = result->bbox.width / 8;
    margin_y = result->bbox.height / 8;
    if(margin_x < 2) margin_x = 2;
    if(margin_y < 2) margin_y = 2;

    x0 = (int32)result->bbox.x - margin_x;
    y0 = (int32)result->bbox.y - margin_y;
    x1 = (int32)result->bbox.x + result->bbox.width + margin_x;
    y1 = (int32)result->bbox.y + result->bbox.height + margin_y;
    if(x0 < 0) x0 = 0;
    if(y0 < 0) y0 = 0;
    if(x1 > MT9V03X_W) x1 = MT9V03X_W;
    if(y1 > MT9V03X_H) y1 = MT9V03X_H;
    if((x1 <= x0) || (y1 <= y0)) return 0U;

    for(y = y0; y < y1; ++y)
    {
        const uint8 *row = image + (uint32)y * MT9V03X_W;
        for(x = x0; x < x1; ++x)
        {
            uint8 value = row[x];
            ++histogram[value >> 2];
            if(value >= 248U) ++saturated;
            ++total;
        }
    }

    if(total == 0U) return 0U;
    stats->p10 = vision_exposure_percentile(histogram, total, 100U);
    stats->p90 = vision_exposure_percentile(histogram, total, 900U);
    stats->saturated_permille = (uint16)((saturated * 1000U) / total);
    return 1U;
}

static uint16 vision_exposure_clamp(uint32 exposure)
{
    if(exposure < VISION_EXPOSURE_MIN) return VISION_EXPOSURE_MIN;
    if(exposure > VISION_EXPOSURE_MAX) return VISION_EXPOSURE_MAX;
    return (uint16)exposure;
}

static uint8 vision_exposure_update(const uint8 *image,
                                    const vision_tag_result_t *result,
                                    uint16 current,
                                    uint16 *requested)
{
    static const uint16 search_table[] = {48U, 32U, 64U, 24U, 80U, 16U, 96U, 128U};
    static uint8 settle_frames = 0U;
    static uint8 interval_frames = 0U;
    static uint8 lost_frames = 0U;
    static uint8 detected_frames = 0U;
    static uint8 search_index = 0U;
    vision_exposure_roi_stats_t roi;
    uint32 step;
    uint16 next = current;

    if((result != NULL) && (result->detected != 0U))
    {
        lost_frames = 0U;
        search_index = 0U;
        if(detected_frames < 255U) ++detected_frames;
    }
    else
    {
        detected_frames = 0U;
        if(lost_frames < 255U) ++lost_frames;
    }

    if(settle_frames != 0U)
    {
        --settle_frames;
        return 0U;
    }

    if(detected_frames != 0U)
    {
        if(detected_frames < 3U)
        {
            interval_frames = 0U;
            return 0U;
        }
        if(++interval_frames < VISION_EXPOSURE_INTERVAL) return 0U;
        interval_frames = 0U;
        if(vision_exposure_measure_roi(image, result, &roi) == 0U) return 0U;

        step = current / 8U;
        if(step < 2U) step = 2U;
        if((roi.saturated_permille >= VISION_EXPOSURE_ROI_SAT_HIGH)
                || (roi.p90 >= VISION_EXPOSURE_ROI_WHITE_HIGH)
                || (roi.p10 >= VISION_EXPOSURE_ROI_BLACK_HIGH))
        {
            next = vision_exposure_clamp((current > step) ? current - step
                                                          : VISION_EXPOSURE_MIN);
        }
        else if(roi.p90 <= VISION_EXPOSURE_ROI_WHITE_LOW)
        {
            next = vision_exposure_clamp((uint32)current + step);
        }
    }
    else
    {
        uint8 attempts;
        uint8 table_count = (uint8)(sizeof(search_table) / sizeof(search_table[0]));

        if(lost_frames <= VISION_EXPOSURE_LOST_HOLD)
        {
            interval_frames = 0U;
            return 0U;
        }
        if(++interval_frames < VISION_EXPOSURE_SEARCH_INTERVAL) return 0U;
        interval_frames = 0U;
        for(attempts = 0U; attempts < table_count; ++attempts)
        {
            next = search_table[search_index];
            search_index = (uint8)((search_index + 1U) % table_count);
            if(next != current) break;
        }
    }

    if(next == current) return 0U;
    *requested = next;
    settle_frames = VISION_EXPOSURE_SETTLE_FRAMES;
    return 1U;
}

void core1_main(void)
{
#if !CAR_VISION_ENABLE
    disable_Watchdog();
    interrupt_global_enable(0);
    cpu_wait_event_ready();

    while(TRUE)
    {
        system_delay_ms(1000U);
    }
#else
    const uint8 *camera_frame;
    const vision_tag_result_t *vision_result = NULL;
    vision_tag_config_t tracker_config;
    vision_calibration_t calibration;
    Ifx_STM *stm;
    uint32 camera_sequence = 0U;
#if CAR_DISPLAY_MODE
    uint32 display_window_start;
#endif
    uint32 stm_frequency;
    uint16 exposure = MT9V03X_EXP_TIME_DEF;

    disable_Watchdog();
    interrupt_global_enable(0);
#if CAR_DISPLAY_MODE
    ips200_init(CAR_IPS200_TYPE);
    vision_ips_detach_debug_screen();
    vision_ips_status_init();
#endif

    cpu_wait_event_ready();
    vision_tag_tracker_default_config(&tracker_config);
    tracker_config.distance_scale_mm_px = CAR_VISION_DISTANCE_SCALE_MM_PX;
    tracker_config.follow_near_mm = CAR_VISION_FOLLOW_NEAR_MM;
    tracker_config.follow_far_mm = CAR_VISION_FOLLOW_FAR_MM;
    if (vision_calibration_store_get(&calibration) != 0U)
    {
        tracker_config.distance_scale_mm_px = calibration.distance_scale_mm_px;
        tracker_config.follow_near_mm = calibration.follow_near_mm;
        tracker_config.follow_far_mm = calibration.follow_far_mm;
    }
    vision_tag_tracker_init(&tracker_config);
    stm = IfxStm_getAddress((IfxStm_Index)IfxCpu_getCoreId());
    stm_frequency = IfxStm_getFrequency(stm);
#if CAR_DISPLAY_MODE
    display_window_start = IfxStm_getLower(stm);
#endif

    while (TRUE)
    {
        camera_frame = mt9v03x_acquire_frame(&camera_sequence);
        if (camera_frame != NULL)
        {
            uint32 process_us;
            uint16 requested_exposure = exposure;
            uint8 exposure_change = 0U;

            system_start();
            vision_result = vision_tag_tracker_process(camera_frame,
                                                       MT9V03X_W,
                                                       MT9V03X_H,
                                                       MT9V03X_W);
            process_us = system_getval_us();
            if(VISION_EXPOSURE_ENABLED != 0U)
            {
                exposure_change = vision_exposure_update(camera_frame, vision_result,
                                                         exposure, &requested_exposure);
            }
            vision_shared_publish(vision_result, camera_sequence, process_us);

            mt9v03x_release_frame();

            if(exposure_change != 0U)
            {
                exposure = requested_exposure;
                vision_shared_request_exposure(exposure);
            }
        }

#if CAR_DISPLAY_MODE
        {
            uint32 now_ticks = IfxStm_getLower(stm);
            if((now_ticks - display_window_start)
               >= (stm_frequency * VISION_DISPLAY_INTERVAL_MS / 1000U))
            {
                vision_ips_status_update(vision_result, exposure);
                display_window_start = now_ticks;
            }
        }
#endif
    }
#endif
}
