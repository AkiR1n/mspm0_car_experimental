#include "test_task.h"

#include <ctype.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#include "app_state.h"
#include "bmi088_drv.h"
#include "bt_uart.h"
#include "chassis_system.h"
#include "encoder_hal.h"
#include "imu_drv.h"
#include "linetracker.h"
#include "oled_hardware_i2c.h"
#include "pid.h"
#include "uart_printf.h"
#include "uart_rx.h"
#include "wit_imu_uart.h"

#define MODE_TASK_PERIOD_MS          50U
#define MODE_CMD_BUFFER_SIZE         96U
#define MODE_AUTO_PHASE_SIZE         32U
#define MODE_REPORT_PERIOD_MS        50U
#define MODE_DUTY_SCALE              0.01f
#define MODE_KEY_COUNT               4U
#define MODE_KEY_DEBOUNCE_SAMPLES    2U
#define MODE_TASKSTAT_MAX_TASKS      12U
#define MODE_IMUBIAS_DEFAULT_SEC     60U
#define MODE_IMUBIAS_MIN_SEC         5U
#define MODE_IMUBIAS_MAX_SEC         180U
#define MODE_IMUBIAS_REPORT_MS       1000U
#define MODE_IMUBIAS_ABS_LIMIT_DPS   2.0f
#define MODE_IMUBIAS_STD_LIMIT_DPS   0.25f
#define MODE_IMUBIAS_MEAN_LIMIT_DPS  0.25f
#define MODE_KEY_LONG_PRESS_MS       800U
#define MODE_KEY_DOUBLE_CLICK_MS     350U
#define MODE_ANGLE_STEP_MAX_COUNT    2U
#define MODE_ANGLE_DT_S              ((float)MODE_TASK_PERIOD_MS / 1000.0f)
#define MODE_ANGLE_W_LIMIT_RADPS     1.20f
#define MODE_ANGLE_W_MIN_RADPS       0.35f
#define MODE_ANGLE_W_MIN_ERROR_DEG   12.0f
#define MODE_ANGLE_TOL_DEG           3.0f
#define MODE_ANGLE_GYRO_TOL_DPS      8.0f
#define MODE_ANGLE_SETTLE_MS         300U
#define MODE_ANGLE_STEP_TIMEOUT_MS   12000U
#define MODE_ANGLE_HEADING_STEER_SIGN (-1.0f)

typedef struct {
    GPIO_Regs *port;
    uint32_t   pin;
    const char *name;
} mode_key_desc_t;

typedef struct {
    uint8_t raw_pressed;
    uint8_t stable_pressed;
    uint8_t same_count;
    uint8_t click_count;
    uint8_t long_handled;
    uint32_t pressed_ms;
    uint32_t released_ms;
} mode_key_state_t;

typedef struct {
    uint8_t active;
    uint8_t step_index;
    uint8_t step_count;
    float step_delta_deg[MODE_ANGLE_STEP_MAX_COUNT];
    float target_delta_deg;
    float traveled_deg;
    float last_yaw_deg;
    float home_yaw_deg;
    uint8_t home_valid;
    uint32_t step_start_ms;
    uint32_t settle_ms;
    pid_controller_t pid;
} angle_test_state_t;

typedef struct {
    uint8_t active;
    uint32_t start_ms;
    uint32_t target_ms;
    uint32_t last_report_ms;
    uint32_t sample_count;
    float sum_z;
    float sum_z_sq;
    float sum_z_nominal;
    float max_abs_z;
} imu_bias_refine_state_t;

typedef struct {
    char     rx_line[MODE_CMD_BUFFER_SIZE];
    size_t   rx_len;
    char     bt_rx_line[MODE_CMD_BUFFER_SIZE];
    size_t   bt_rx_len;
    char     auto_phase[MODE_AUTO_PHASE_SIZE];
    uint32_t last_report_tick_ms;
    uint32_t last_irq_count;
    uint32_t last_event_seq_seen;
    uint8_t  auto_stream_enabled;
    mode_key_state_t keys[MODE_KEY_COUNT];
    angle_test_state_t angle;
} test_task_ctx_t;

static uint8_t  s_imu_only_mode = 0u;
static uint8_t  s_bmi088_diag_mode = 0u;
static uint8_t  s_imu_cal_mode = 0u;
static uint8_t  s_human_report_enabled = 0u;
static uint32_t s_imu_report_period_ms = MODE_REPORT_PERIOD_MS;
static uint32_t s_bmi088_diag_period_ms = 500u;
static uint32_t s_imu_cal_period_ms = 100u;
static uint32_t s_uart0_non_ascii_drop = 0u;
static uint32_t s_uart0_line_too_long = 0u;
static uint32_t s_uart1_non_ascii_drop = 0u;
static uint32_t s_uart1_line_too_long = 0u;
static imu_bias_refine_state_t s_imu_bias_refine;

static const mode_key_desc_t k_mode_keys[MODE_KEY_COUNT] = {
    {GPIO_Switch_Key_1_PORT, GPIO_Switch_Key_1_PIN, "key1"},
    {GPIO_Switch_Key_2_PORT, GPIO_Switch_Key_2_PIN, "key2"},
    {GPIO_Switch_Key_3_PORT, GPIO_Switch_Key_3_PIN, "key3"},
    {GPIO_Switch_Key_4_PORT, GPIO_Switch_Key_4_PIN, "key4"},
};

static const pid_config_t k_angle_pid_cfg = {
    .kp = 0.020f,
    .ki = 0.0f,
    .kd = 0.0004f,
    .out_min = -MODE_ANGLE_W_LIMIT_RADPS,
    .out_max = MODE_ANGLE_W_LIMIT_RADPS,
    .integral_min = -0.5f,
    .integral_max = 0.5f,
    .d_filter_alpha = 0.90f,
    .anti_windup_enable = 1u,
    .mode = PID_MODE_POSITIONAL,
};

static void format_line_bits(uint8_t bits, char out[8])
{
    uint8_t i;

    if (out == NULL) {
        return;
    }

    for (i = 0u; i < 7u; ++i) {
        out[i] = ((bits & (1u << i)) != 0u) ? '1' : '0';
    }
    out[7] = '\0';
}

static float clampf(float value, float min_value, float max_value)
{
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }
    return value;
}

static float mode_absf(float value)
{
    return (value < 0.0f) ? -value : value;
}

static float mode_signf(float value)
{
    return (value < 0.0f) ? -1.0f : 1.0f;
}

static float wrap_angle_deg(float angle_deg)
{
    while (angle_deg > 180.0f) {
        angle_deg -= 360.0f;
    }
    while (angle_deg < -180.0f) {
        angle_deg += 360.0f;
    }
    return angle_deg;
}

static char *trim_ascii(char *text)
{
    char *end;

    while ((*text != '\0') && isspace((unsigned char)*text)) {
        ++text;
    }

    end = text + strlen(text);
    while ((end > text) && isspace((unsigned char)end[-1])) {
        --end;
    }
    *end = '\0';
    return text;
}

static bool is_command_char(char ch)
{
    unsigned char value = (unsigned char)ch;

    return (value >= 0x20u) && (value <= 0x7Eu);
}

static void sanitize_phase_label(char *dst, size_t dst_size, const char *src)
{
    size_t dst_index = 0u;

    if ((dst == NULL) || (dst_size == 0u)) {
        return;
    }

    if (src == NULL) {
        dst[0] = '\0';
        return;
    }

    while ((*src != '\0') && (dst_index + 1u < dst_size)) {
        char ch = *src++;

        if ((ch == ',') || (ch == '\r') || (ch == '\n')) {
            continue;
        }
        if (isspace((unsigned char)ch)) {
            ch = '_';
        }
        dst[dst_index++] = ch;
    }
    dst[dst_index] = '\0';
}

static bool parse_float_pair(const char *text, float *left, float *right)
{
    char *endptr;
    float left_value;
    float right_value;

    if ((text == NULL) || (left == NULL) || (right == NULL)) {
        return false;
    }

    while (isspace((unsigned char)*text)) {
        ++text;
    }
    if (*text == '(') {
        ++text;
    }

    left_value = strtof(text, &endptr);
    if (endptr == text) {
        return false;
    }

    text = endptr;
    while (isspace((unsigned char)*text)) {
        ++text;
    }
    if (*text != ',') {
        return false;
    }
    ++text;

    while (isspace((unsigned char)*text)) {
        ++text;
    }
    right_value = strtof(text, &endptr);
    if (endptr == text) {
        return false;
    }

    text = endptr;
    while (isspace((unsigned char)*text)) {
        ++text;
    }
    if (*text == ')') {
        ++text;
    }
    while (isspace((unsigned char)*text)) {
        ++text;
    }
    if (*text != '\0') {
        return false;
    }

    *left = left_value;
    *right = right_value;
    return true;
}

static bool parse_float_list(const char *text,
                             float *values,
                             unsigned max_count,
                             unsigned *count_out)
{
    unsigned count = 0u;
    const char *cursor = text;

    if ((values == NULL) || (count_out == NULL) || (max_count == 0u)) {
        return false;
    }

    if (cursor == NULL) {
        *count_out = 0u;
        return true;
    }

    while (isspace((unsigned char)*cursor)) {
        ++cursor;
    }
    if (*cursor == '\0') {
        *count_out = 0u;
        return true;
    }

    while (*cursor != '\0') {
        char *endptr;

        if (count >= max_count) {
            return false;
        }

        values[count] = strtof(cursor, &endptr);
        if (endptr == cursor) {
            return false;
        }
        ++count;
        cursor = endptr;

        while (isspace((unsigned char)*cursor)) {
            ++cursor;
        }
        if (*cursor == '\0') {
            break;
        }
        if (*cursor != ',') {
            return false;
        }
        ++cursor;
        while (isspace((unsigned char)*cursor)) {
            ++cursor;
        }
        if (*cursor == '\0') {
            return false;
        }
    }

    *count_out = count;
    return true;
}

static void clear_challenge_runtime(app_challenge_info_t *challenge,
                                    app_challenge_status_t status,
                                    uint8_t clear_events)
{
    if (challenge == NULL) {
        return;
    }

    challenge->active = APP_CHALLENGE_NONE;
    challenge->status = status;
    challenge->phase = APP_CHALLENGE_PHASE_IDLE;
    challenge->action = APP_PHASE_ACTION_NONE;
    challenge->checkpoint_count = 0u;
    challenge->lap_total = app_challenge_lap_total(challenge->selected);
    challenge->lap_index = (challenge->lap_total != 0u) ? 1u : 0u;
    challenge->geometry_heading_deg = 0.0f;
    challenge->hold_heading_deg = 0.0f;
    challenge->heading_error_deg = 0.0f;
    challenge->phase_distance_m = 0.0f;
    challenge->target_distance_m = 0.0f;
    challenge->target_speed_mps = 0.0f;

    if (clear_events != 0u) {
        challenge->last_event = APP_EVENT_NONE;
        challenge->last_event_ms = 0u;
        challenge->event_seq = 0u;
    }
}

static void apply_stop_command(void)
{
    app_challenge_info_t challenge;
    chassis_command_t command = {0};
    uint8_t should_emit_stop = 0u;

    app_state_get_challenge(&challenge);
    should_emit_stop = (uint8_t)((challenge.status == APP_CHALLENGE_STATUS_ALIGN) ||
                                 (challenge.status == APP_CHALLENGE_STATUS_RUNNING));
    clear_challenge_runtime(&challenge, APP_CHALLENGE_STATUS_READY, 0u);

    if (should_emit_stop != 0u) {
        app_state_emit_event(APP_EVENT_STOP);
        app_state_get_challenge(&challenge);
        clear_challenge_runtime(&challenge, APP_CHALLENGE_STATUS_READY, 0u);
    }

    app_state_set_challenge(&challenge);

    command.stop = 1u;
    command.enable_closed_loop = 0u;
    app_state_set_mode(APP_MODE_STOP);
    app_state_set_command(&command);
}

static void set_imu_calibration_mode(uint8_t enabled)
{
    if (enabled != 0u) {
        apply_stop_command();
        s_human_report_enabled = 0u;
        s_imu_cal_mode = 1u;
        app_state_set_imu_calibration_active(1u);
    } else {
        s_imu_cal_mode = 0u;
        app_state_set_imu_calibration_active(0u);
    }
}

static float imubias_stddev(float sum, float sum_sq, uint32_t count)
{
    float mean;
    float variance;

    if (count == 0u) {
        return 0.0f;
    }

    mean = sum / (float)count;
    variance = (sum_sq / (float)count) - (mean * mean);
    if (variance < 0.0f) {
        variance = 0.0f;
    }
    return sqrtf(variance);
}

static void imubias_cancel(const char *reason)
{
    if (s_imu_bias_refine.active != 0u) {
        s_imu_bias_refine.active = 0u;
        uart_printf("imubias,cancel,reason=%s,count=%lu\r\n",
                    reason,
                    (unsigned long)s_imu_bias_refine.sample_count);
    }
}

static void start_imu_bias_refine(uint32_t duration_sec)
{
    imu_t *imu = chassis_system_get_imu();
    uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);

    if ((imu == NULL) || (imu->cfg.backend != IMU_BACKEND_BMI088)) {
        uart_printf("imubias,error,backend=%s\r\n",
                    (imu != NULL) ? Imu_BackendName(imu->cfg.backend) : "none");
        return;
    }
    if ((duration_sec < MODE_IMUBIAS_MIN_SEC) ||
        (duration_sec > MODE_IMUBIAS_MAX_SEC)) {
        uart_printf("imubias,error,range=%u..%u_sec\r\n",
                    (unsigned)MODE_IMUBIAS_MIN_SEC,
                    (unsigned)MODE_IMUBIAS_MAX_SEC);
        return;
    }
    if ((imu->ready == 0u) || (imu->stable == 0u) || (imu->bias_committed == 0u)) {
        uart_printf("imubias,error,ready=%u,stable=%u,biasok=%u\r\n",
                    (unsigned)imu->ready,
                    (unsigned)imu->stable,
                    (unsigned)imu->bias_committed);
        return;
    }

    apply_stop_command();
    s_imu_only_mode = 0u;
    s_bmi088_diag_mode = 0u;

    memset(&s_imu_bias_refine, 0, sizeof(s_imu_bias_refine));
    s_imu_bias_refine.active = 1u;
    s_imu_bias_refine.start_ms = now_ms;
    s_imu_bias_refine.target_ms = duration_sec * 1000u;
    s_imu_bias_refine.last_report_ms = now_ms;

    uart_printf("imubias,start,duration=%lus,old_bias=%.6f,old_nominal_bias=%.6f\r\n",
                (unsigned long)duration_sec,
                imu->gyro_z_bias,
                imu->gyro_z_nominal_bias);
}

static void service_imu_bias_refine(uint32_t now_ms)
{
    imu_t *imu;
    uint32_t elapsed_ms;
    float z;
    float zn;
    float abs_z;

    if (s_imu_bias_refine.active == 0u) {
        return;
    }

    imu = chassis_system_get_imu();
    if ((imu == NULL) || (imu->cfg.backend != IMU_BACKEND_BMI088)) {
        imubias_cancel("backend");
        return;
    }
    if ((imu->ready == 0u) || (imu->stable == 0u) || (imu->bias_committed == 0u)) {
        imubias_cancel("not_ready");
        return;
    }

    z = imu->gyro_z;
    zn = imu->gyro_z_nominal;
    if ((z != z) || (zn != zn)) {
        imubias_cancel("nan");
        return;
    }

    abs_z = mode_absf(z);
    if (abs_z > MODE_IMUBIAS_ABS_LIMIT_DPS) {
        s_imu_bias_refine.active = 0u;
        uart_printf("imubias,cancel,reason=motion,z=%.6f,limit=%.3f,count=%lu\r\n",
                    z,
                    MODE_IMUBIAS_ABS_LIMIT_DPS,
                    (unsigned long)s_imu_bias_refine.sample_count);
        return;
    }

    s_imu_bias_refine.sum_z += z;
    s_imu_bias_refine.sum_z_sq += z * z;
    s_imu_bias_refine.sum_z_nominal += zn;
    ++s_imu_bias_refine.sample_count;
    if (abs_z > s_imu_bias_refine.max_abs_z) {
        s_imu_bias_refine.max_abs_z = abs_z;
    }

    elapsed_ms = now_ms - s_imu_bias_refine.start_ms;
    if ((now_ms - s_imu_bias_refine.last_report_ms) >= MODE_IMUBIAS_REPORT_MS) {
        float mean = s_imu_bias_refine.sum_z / (float)s_imu_bias_refine.sample_count;
        float stddev = imubias_stddev(s_imu_bias_refine.sum_z,
                                      s_imu_bias_refine.sum_z_sq,
                                      s_imu_bias_refine.sample_count);

        s_imu_bias_refine.last_report_ms = now_ms;
        uart_printf("imubias,run,elapsed=%lums,target=%lums,count=%lu,mean=%.6f,std=%.6f,max=%.6f\r\n",
                    (unsigned long)elapsed_ms,
                    (unsigned long)s_imu_bias_refine.target_ms,
                    (unsigned long)s_imu_bias_refine.sample_count,
                    mean,
                    stddev,
                    s_imu_bias_refine.max_abs_z);
    }

    if (elapsed_ms >= s_imu_bias_refine.target_ms) {
        float mean = s_imu_bias_refine.sum_z / (float)s_imu_bias_refine.sample_count;
        float mean_nominal = s_imu_bias_refine.sum_z_nominal /
                             (float)s_imu_bias_refine.sample_count;
        float stddev = imubias_stddev(s_imu_bias_refine.sum_z,
                                      s_imu_bias_refine.sum_z_sq,
                                      s_imu_bias_refine.sample_count);
        float old_bias = imu->gyro_z_bias;
        float old_nominal_bias = imu->gyro_z_nominal_bias;

        s_imu_bias_refine.active = 0u;

        if ((mode_absf(mean) > MODE_IMUBIAS_MEAN_LIMIT_DPS) ||
            (stddev > MODE_IMUBIAS_STD_LIMIT_DPS)) {
            uart_printf("imubias,done,applied=0,count=%lu,mean=%.6f,std=%.6f,max=%.6f,reason=unstill\r\n",
                        (unsigned long)s_imu_bias_refine.sample_count,
                        mean,
                        stddev,
                        s_imu_bias_refine.max_abs_z);
            return;
        }

        taskENTER_CRITICAL();
        Imu_ApplyGyroZBiasRefinementWithSource(imu,
                                                mean,
                                                mean_nominal,
                                                IMU_BIAS_SOURCE_MANUAL);
        taskEXIT_CRITICAL();

        uart_printf("imubias,done,applied=1,count=%lu,mean=%.6f,std=%.6f,max=%.6f,old_bias=%.6f,new_bias=%.6f,old_nominal_bias=%.6f,new_nominal_bias=%.6f\r\n",
                    (unsigned long)s_imu_bias_refine.sample_count,
                    mean,
                    stddev,
                    s_imu_bias_refine.max_abs_z,
                    old_bias,
                    old_bias + mean,
                    old_nominal_bias,
                    old_nominal_bias + mean_nominal);
    }
}

static void apply_main_command(void)
{
    chassis_command_t command = {0};

    command.stop = 1u;
    command.enable_closed_loop = 0u;
    app_state_set_mode(APP_MODE_MAIN);
    app_state_set_command(&command);
}

static void select_challenge(app_challenge_t challenge_id)
{
    app_challenge_info_t challenge;

    app_state_get_challenge(&challenge);
    challenge.selected = challenge_id;
    clear_challenge_runtime(&challenge, APP_CHALLENGE_STATUS_READY, 1u);
    app_state_set_challenge(&challenge);
}

static bool start_selected_challenge(void)
{
    app_challenge_info_t challenge;

    app_state_get_challenge(&challenge);

    if (challenge.selected == APP_CHALLENGE_NONE) {
        return false;
    }

    challenge.active = challenge.selected;
    challenge.status = APP_CHALLENGE_STATUS_ALIGN;
    challenge.phase = APP_CHALLENGE_PHASE_IDLE;
    challenge.action = APP_PHASE_ACTION_NONE;
    challenge.checkpoint_count = 0u;
    challenge.lap_total = app_challenge_lap_total(challenge.selected);
    challenge.lap_index = (challenge.lap_total != 0u) ? 1u : 0u;
    challenge.geometry_heading_deg = 0.0f;
    challenge.hold_heading_deg = 0.0f;
    challenge.heading_error_deg = 0.0f;
    challenge.phase_distance_m = 0.0f;
    challenge.target_distance_m = 0.0f;
    challenge.target_speed_mps = 0.0f;
    challenge.last_event = APP_EVENT_NONE;
    challenge.last_event_ms = 0u;
    challenge.event_seq = 0u;
    app_state_set_challenge(&challenge);
    apply_main_command();
    return true;
}

static void apply_wheel_duty_command(float left_percent, float right_percent)
{
    chassis_command_t command = {0};

    command.stop = 0u;
    command.enable_closed_loop = 0u;
    command.left_duty = clampf(left_percent * MODE_DUTY_SCALE, -1.0f, 1.0f);
    command.right_duty = clampf(right_percent * MODE_DUTY_SCALE, -1.0f, 1.0f);
    app_state_set_mode(APP_MODE_WHEEL_TEST);
    app_state_set_command(&command);
}

static void apply_speed_command(float left_mps, float right_mps)
{
    chassis_command_t command = {0};

    command.stop = 0u;
    command.enable_closed_loop = 1u;
    command.left_speed_mps = left_mps;
    command.right_speed_mps = right_mps;
    app_state_set_mode(APP_MODE_WHEEL_SPEED_TEST);
    app_state_set_command(&command);
}

static void apply_twist_command(float v_mps, float w_radps)
{
    chassis_command_t command = {0};

    command.stop = 0u;
    command.enable_closed_loop = 1u;
    command.v_mps = v_mps;
    command.w_radps = w_radps;
    app_state_set_mode(APP_MODE_TWIST_OPEN);
    app_state_set_command(&command);
}

static uint8_t angle_feedback_usable(const chassis_feedback_t *feedback)
{
    if (feedback == NULL) {
        return 0u;
    }
    if ((feedback->imu_ready == 0u) ||
        (feedback->imu_stable == 0u) ||
        (feedback->imu_bias_committed == 0u) ||
        (feedback->imu_fault_flags != 0u)) {
        return 0u;
    }
    if ((feedback->yaw_deg < -181.0f) || (feedback->yaw_deg > 181.0f) ||
        (feedback->gyro_z != feedback->gyro_z)) {
        return 0u;
    }
    return 1u;
}

static void angle_test_stop(test_task_ctx_t *ctx, const char *reason)
{
    if ((ctx != NULL) && (ctx->angle.active != 0u)) {
        ctx->angle.active = 0u;
        uart_printf("angle,stop,reason=%s\r\n", (reason != NULL) ? reason : "done");
    }
    apply_stop_command();
}

static void angle_test_begin_step(test_task_ctx_t *ctx,
                                  const chassis_feedback_t *feedback,
                                  uint32_t now_ms)
{
    if ((ctx == NULL) || (feedback == NULL) ||
        (ctx->angle.step_index >= ctx->angle.step_count)) {
        return;
    }

    ctx->angle.target_delta_deg =
        ctx->angle.step_delta_deg[ctx->angle.step_index];
    ctx->angle.traveled_deg = 0.0f;
    ctx->angle.last_yaw_deg = feedback->yaw_deg;
    ctx->angle.step_start_ms = now_ms;
    ctx->angle.settle_ms = 0u;
    Pid_Reset(&ctx->angle.pid);

    uart_printf("angle,step,%u/%u,target_delta=%.1f,start_yaw=%.1f\r\n",
                (unsigned)(ctx->angle.step_index + 1u),
                (unsigned)ctx->angle.step_count,
                ctx->angle.target_delta_deg,
                feedback->yaw_deg);
}

static void angle_test_start(test_task_ctx_t *ctx,
                             const float *deltas,
                             uint8_t count,
                             const char *label)
{
    app_challenge_info_t challenge;
    chassis_feedback_t feedback;
    chassis_command_t command = {0};
    float home_yaw_deg;
    uint8_t home_valid;
    uint8_t i;
    uint32_t now_ms;

    if ((ctx == NULL) || (deltas == NULL) ||
        (count == 0u) || (count > MODE_ANGLE_STEP_MAX_COUNT)) {
        return;
    }

    app_state_get_feedback(&feedback);
    if (angle_feedback_usable(&feedback) == 0u) {
        uart_printf("angle,start blocked,reason=imu,imuf=0x%08lX\r\n",
                    (unsigned long)feedback.imu_fault_flags);
        apply_stop_command();
        return;
    }

    app_state_get_challenge(&challenge);
    if ((challenge.status == APP_CHALLENGE_STATUS_ALIGN) ||
        (challenge.status == APP_CHALLENGE_STATUS_RUNNING)) {
        uart_printf("angle,start blocked,reason=challenge,busy=%s\r\n",
                    app_challenge_name(challenge.active));
        return;
    }
    clear_challenge_runtime(&challenge, APP_CHALLENGE_STATUS_READY, 1u);
    app_state_set_challenge(&challenge);

    home_yaw_deg = ctx->angle.home_yaw_deg;
    home_valid = ctx->angle.home_valid;
    memset(&ctx->angle, 0, sizeof(ctx->angle));
    ctx->angle.home_yaw_deg = home_yaw_deg;
    ctx->angle.home_valid = home_valid;
    Pid_Init(&ctx->angle.pid, &k_angle_pid_cfg);
    ctx->angle.active = 1u;
    ctx->angle.step_count = count;
    for (i = 0u; i < count; ++i) {
        ctx->angle.step_delta_deg[i] = deltas[i];
    }

    command.stop = 0u;
    command.enable_closed_loop = 1u;
    app_state_set_mode(APP_MODE_ANGLE_TEST);
    app_state_set_command(&command);

    now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    angle_test_begin_step(ctx, &feedback, now_ms);
    uart_printf("angle,start,label=%s,steps=%u,yaw=%.1f\r\n",
                (label != NULL) ? label : "-",
                (unsigned)count,
                feedback.yaw_deg);
}

static void angle_test_start_single(test_task_ctx_t *ctx,
                                    float delta_deg,
                                    const char *label)
{
    float deltas[1];

    deltas[0] = delta_deg;
    angle_test_start(ctx, deltas, 1u, label);
}

static void angle_test_start_pair(test_task_ctx_t *ctx,
                                  float first_delta_deg,
                                  float second_delta_deg,
                                  const char *label)
{
    float deltas[2];

    deltas[0] = first_delta_deg;
    deltas[1] = second_delta_deg;
    angle_test_start(ctx, deltas, 2u, label);
}

static void angle_test_record_home(test_task_ctx_t *ctx)
{
    chassis_feedback_t feedback;

    if (ctx == NULL) {
        return;
    }

    app_state_get_feedback(&feedback);
    if (angle_feedback_usable(&feedback) == 0u) {
        uart_printf("angle,home blocked,reason=imu,imuf=0x%08lX\r\n",
                    (unsigned long)feedback.imu_fault_flags);
        return;
    }

    ctx->angle.home_yaw_deg = feedback.yaw_deg;
    ctx->angle.home_valid = 1u;
    uart_printf("angle,home=%.1f\r\n", feedback.yaw_deg);
}

static void angle_test_return_home(test_task_ctx_t *ctx)
{
    chassis_feedback_t feedback;
    float delta_deg;

    if (ctx == NULL) {
        return;
    }
    if (ctx->angle.home_valid == 0u) {
        uart_printf("angle,return blocked,reason=no_home\r\n");
        return;
    }

    app_state_get_feedback(&feedback);
    if (angle_feedback_usable(&feedback) == 0u) {
        uart_printf("angle,return blocked,reason=imu,imuf=0x%08lX\r\n",
                    (unsigned long)feedback.imu_fault_flags);
        apply_stop_command();
        return;
    }

    delta_deg = wrap_angle_deg(ctx->angle.home_yaw_deg - feedback.yaw_deg);
    angle_test_start_single(ctx, delta_deg, "return_home");
}

static void service_angle_test(test_task_ctx_t *ctx, uint32_t now_ms)
{
    chassis_feedback_t feedback;
    chassis_command_t command = {0};
    float yaw_delta;
    float error_deg;
    float abs_error;
    float control_w;

    if ((ctx == NULL) || (ctx->angle.active == 0u)) {
        return;
    }
    if (app_state_get_mode() != APP_MODE_ANGLE_TEST) {
        ctx->angle.active = 0u;
        return;
    }

    app_state_get_feedback(&feedback);
    if (angle_feedback_usable(&feedback) == 0u) {
        angle_test_stop(ctx, "imu_fault");
        return;
    }

    yaw_delta = wrap_angle_deg(feedback.yaw_deg - ctx->angle.last_yaw_deg);
    ctx->angle.traveled_deg += yaw_delta;
    ctx->angle.last_yaw_deg = feedback.yaw_deg;
    error_deg = ctx->angle.target_delta_deg - ctx->angle.traveled_deg;
    abs_error = mode_absf(error_deg);

    if ((abs_error <= MODE_ANGLE_TOL_DEG) &&
        (mode_absf(feedback.gyro_z_filt) <= MODE_ANGLE_GYRO_TOL_DPS)) {
        if (ctx->angle.settle_ms < MODE_ANGLE_SETTLE_MS) {
            ctx->angle.settle_ms += MODE_TASK_PERIOD_MS;
        }
    } else {
        ctx->angle.settle_ms = 0u;
    }

    if (ctx->angle.settle_ms >= MODE_ANGLE_SETTLE_MS) {
        uart_printf("angle,step_done,%u/%u,target=%.1f,travel=%.1f,error=%.1f,yaw=%.1f\r\n",
                    (unsigned)(ctx->angle.step_index + 1u),
                    (unsigned)ctx->angle.step_count,
                    ctx->angle.target_delta_deg,
                    ctx->angle.traveled_deg,
                    error_deg,
                    feedback.yaw_deg);
        ++ctx->angle.step_index;
        if (ctx->angle.step_index >= ctx->angle.step_count) {
            angle_test_stop(ctx, "done");
            return;
        }
        angle_test_begin_step(ctx, &feedback, now_ms);
        return;
    }

    if ((now_ms - ctx->angle.step_start_ms) > MODE_ANGLE_STEP_TIMEOUT_MS) {
        uart_printf("angle,timeout,target=%.1f,travel=%.1f,error=%.1f,yaw=%.1f\r\n",
                    ctx->angle.target_delta_deg,
                    ctx->angle.traveled_deg,
                    error_deg,
                    feedback.yaw_deg);
        angle_test_stop(ctx, "timeout");
        return;
    }

    control_w = Pid_Update(&ctx->angle.pid,
                           ctx->angle.target_delta_deg,
                           ctx->angle.traveled_deg,
                           MODE_ANGLE_DT_S);
    if ((abs_error > MODE_ANGLE_W_MIN_ERROR_DEG) &&
        (mode_absf(control_w) < MODE_ANGLE_W_MIN_RADPS)) {
        control_w = mode_signf(error_deg) * MODE_ANGLE_W_MIN_RADPS;
    }

    command.stop = 0u;
    command.enable_closed_loop = 1u;
    command.v_mps = 0.0f;
    command.w_radps = MODE_ANGLE_HEADING_STEER_SIGN *
                      clampf(control_w,
                             -MODE_ANGLE_W_LIMIT_RADPS,
                             MODE_ANGLE_W_LIMIT_RADPS);
    app_state_set_command(&command);
}

static void apply_straight_test_command(float distance_m, float speed_mps)
{
    app_challenge_info_t challenge;
    chassis_command_t command = {0};

    app_state_get_challenge(&challenge);
    clear_challenge_runtime(&challenge, APP_CHALLENGE_STATUS_READY, 1u);
    app_state_set_challenge(&challenge);

    command.stop = 0u;
    command.enable_closed_loop = 1u;
    command.v_mps = speed_mps;
    command.left_speed_mps = distance_m;
    app_state_set_mode(APP_MODE_STRAIGHT_TEST);
    app_state_set_command(&command);
}

static void apply_line_test_command(float speed_mps, float distance_m)
{
    app_challenge_info_t challenge;
    chassis_command_t command = {0};

    app_state_get_challenge(&challenge);
    clear_challenge_runtime(&challenge, APP_CHALLENGE_STATUS_READY, 1u);
    app_state_set_challenge(&challenge);

    command.stop = 0u;
    command.enable_closed_loop = 1u;
    command.v_mps = speed_mps;
    command.left_speed_mps = distance_m;
    app_state_set_mode(APP_MODE_LINE_TEST);
    app_state_set_command(&command);
}

static void print_pid_line(const char *label, int wheel_index)
{
    pid_config_t pid_cfg;
    float ff_gain;
    const char *mode_name;

    chassis_system_get_wheel_pid_config(wheel_index, &pid_cfg);
    ff_gain = chassis_system_get_wheel_ff_gain(wheel_index);
    mode_name = (pid_cfg.mode == PID_MODE_INCREMENTAL) ? "inc" : "pos";

    uart_printf(
        "pid[%s] kp=%.4f ki=%.4f kd=%.4f ff=%.4f mode=%s alpha=%.3f out=(%.3f,%.3f) i=(%.3f,%.3f)\r\n",
        label,
        pid_cfg.kp,
        pid_cfg.ki,
        pid_cfg.kd,
        ff_gain,
        mode_name,
        pid_cfg.d_filter_alpha,
        pid_cfg.out_min,
        pid_cfg.out_max,
        pid_cfg.integral_min,
        pid_cfg.integral_max);
}

static void emit_auto_pid_line(const char *label, int wheel_index)
{
    pid_config_t pid_cfg;
    float ff_gain;
    const char *mode_name;

    chassis_system_get_wheel_pid_config(wheel_index, &pid_cfg);
    ff_gain = chassis_system_get_wheel_ff_gain(wheel_index);
    mode_name = (pid_cfg.mode == PID_MODE_INCREMENTAL) ? "inc" : "pos";

    uart_printf(
        "auto,pid,%s,%.6f,%.6f,%.6f,%.6f,%s,%.6f,%.6f,%.6f,%.6f,%.6f\r\n",
        label,
        pid_cfg.kp,
        pid_cfg.ki,
        pid_cfg.kd,
        ff_gain,
        mode_name,
        pid_cfg.d_filter_alpha,
        pid_cfg.out_min,
        pid_cfg.out_max,
        pid_cfg.integral_min,
        pid_cfg.integral_max);
}

static bool parse_pid_values(const char *payload, float values[4], unsigned *count_out)
{
    unsigned count = 0u;
    const char *cursor = payload;

    if ((payload == NULL) || (values == NULL) || (count_out == NULL)) {
        return false;
    }

    while (*cursor != '\0') {
        char *endptr;

        while (isspace((unsigned char)*cursor)) {
            ++cursor;
        }
        if (*cursor == '\0') {
            break;
        }
        if (count >= 4u) {
            return false;
        }

        values[count] = strtof(cursor, &endptr);
        if (endptr == cursor) {
            return false;
        }

        ++count;
        cursor = endptr;

        while (isspace((unsigned char)*cursor)) {
            ++cursor;
        }
        if (*cursor == '\0') {
            break;
        }
        if (*cursor != ',') {
            return false;
        }
        ++cursor;
    }

    if (count < 3u) {
        return false;
    }

    *count_out = count;
    return true;
}

static void apply_pid_values_to_wheel(int wheel_index,
                                      const float values[4],
                                      unsigned count)
{
    pid_config_t pid_cfg;

    chassis_system_get_wheel_pid_config(wheel_index, &pid_cfg);

    pid_cfg.kp = values[0];
    pid_cfg.ki = values[1];
    pid_cfg.kd = values[2];
    chassis_system_set_wheel_pid_config(wheel_index, &pid_cfg);
    if (count >= 4u) {
        chassis_system_set_wheel_ff_gain(wheel_index, values[3]);
    }
}

static uint32_t calc_irq_per_second(test_task_ctx_t *ctx, uint32_t now_ms)
{
    uint32_t irq_count;
    uint32_t delta_irq;
    uint32_t elapsed_ms;
    uint32_t irq_per_s = 0u;

    irq_count = EncoderHal_GetGpioIrqCount();
    elapsed_ms = now_ms - ctx->last_report_tick_ms;
    delta_irq = irq_count - ctx->last_irq_count;

    if (elapsed_ms > 0u) {
        irq_per_s = (delta_irq * 1000u) / elapsed_ms;
    }

    ctx->last_report_tick_ms = now_ms;
    ctx->last_irq_count = irq_count;
    return irq_per_s;
}

static void emit_auto_sample(test_task_ctx_t *ctx, uint32_t now_ms, uint32_t irq_per_s)
{
    app_state_snapshot_t snapshot;
    imu_t *imu = chassis_system_get_imu();
    const char *phase;

    app_state_get_snapshot(&snapshot);
    phase = (ctx->auto_phase[0] == '\0') ? "-" : ctx->auto_phase;

    uart_printf(
        "auto,sample,%lu,%s,%s,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%ld,%ld,%lu,%lu,"
        "backend=%s,ready=%u,stable=%u,bias=%u,bias_src=%s,"
        "yaw=%.3f,yaw_raw=%.3f,yaw_rel=%.3f,"
        "gyro_z=%.3f,gyro_z_raw=%.3f,gyro_z_bias=%.3f,"
        "target_yaw=%.3f,turn_error=%.3f,"
        "cmd_v=%.3f,cmd_w=%.3f,motor=(%.3f,%.3f),imu_fault=0x%08lX\r\n",
        (unsigned long)now_ms,
        phase,
        app_mode_name(snapshot.mode),
        snapshot.command.left_duty,
        snapshot.command.right_duty,
        snapshot.command.left_speed_mps,
        snapshot.command.right_speed_mps,
        snapshot.debug.left_target_mps,
        snapshot.debug.right_target_mps,
        snapshot.feedback.left_speed_mps,
        snapshot.feedback.right_speed_mps,
        snapshot.debug.left_motor_duty,
        snapshot.debug.right_motor_duty,
        (long)snapshot.feedback.left_count,
        (long)snapshot.feedback.right_count,
        (unsigned long)irq_per_s,
        (unsigned long)EncoderHal_GetSampleTickCount(),
        (imu != NULL) ? Imu_BackendName(imu->cfg.backend) : "none",
        (unsigned)snapshot.feedback.imu_ready,
        (unsigned)snapshot.feedback.imu_stable,
        (unsigned)snapshot.feedback.imu_bias_committed,
        Imu_BiasSourceName((imu != NULL) ? imu->bias_source : IMU_BIAS_SOURCE_NONE),
        snapshot.feedback.yaw_deg,
        snapshot.feedback.yaw_raw_deg,
        snapshot.feedback.yaw_rel_deg,
        snapshot.feedback.gyro_z,
        snapshot.feedback.gyro_z_raw,
        snapshot.feedback.gyro_z_bias,
        snapshot.challenge.hold_heading_deg,
        snapshot.challenge.heading_error_deg,
        snapshot.command.v_mps,
        snapshot.command.w_radps,
        snapshot.debug.left_motor_duty,
        snapshot.debug.right_motor_duty,
        (unsigned long)snapshot.feedback.imu_fault_flags);
}

static const char *imu_yaw_source_name(uint8_t yaw_source)
{
    if (yaw_source == 2u) {
        return "xio_fusion";
    }
    if (yaw_source == 1u) {
        return "legacy_quat";
    }
    return "backend";
}

static void emit_imu_only(const app_state_snapshot_t *snapshot)
{
    imu_t *imu = chassis_system_get_imu();
    wit_imu_uart_stats_t stats;

    if ((imu != NULL) && (imu->cfg.backend == IMU_BACKEND_BMI088)) {
        uart_printf(
            "imu: backend=%s alg=%s yaw=%.3f yuw=%.3f ye=%.3f ys=%u "
            "gz=%.3f gzf=%.3f bias=(%.3f,%.3f,%.3f) "
            "rdy=%u stb=%u biasok=%u up=%lu seq=%lu dt=%lu age=%lu "
            "imuf=0x%08lX\r\n",
            Imu_BackendName(imu->cfg.backend),
            imu_yaw_source_name(snapshot->feedback.yaw_source),
            snapshot->feedback.yaw_deg,
            snapshot->feedback.yaw_unwrapped_deg,
            snapshot->feedback.yaw_est_deg,
            (unsigned)snapshot->feedback.yaw_stationary,
            snapshot->feedback.gyro_z,
            snapshot->feedback.gyro_z_filt,
            imu->gyro_x_bias,
            imu->gyro_y_bias,
            imu->gyro_z_bias,
            (unsigned)snapshot->feedback.imu_ready,
            (unsigned)snapshot->feedback.imu_stable,
            (unsigned)imu->bias_committed,
            (unsigned long)snapshot->feedback.imu_uptime_ms,
            (unsigned long)snapshot->feedback.imu_sample_sequence,
            (unsigned long)snapshot->feedback.imu_sample_dt_us,
            (unsigned long)snapshot->feedback.imu_sample_age_us,
            (unsigned long)snapshot->feedback.imu_fault_flags);
        uart_printf(
            "imud: yc=%.3f yb=%.6f dgz=%.3f src=%s n=%lu "
            "drdy=%lu lost=%lu dto=%lu rerr=%lu ov=%lu "
            "temp=%.2f tv=%u terr=%lu gzc=%d "
            "fusion=(s%u,ar%u,xr%u,ai%u,ae%.2f) note=%s\r\n",
            snapshot->feedback.yaw_confidence,
            snapshot->feedback.yaw_bias_est_dps,
            snapshot->feedback.gyro_z_delta,
            Imu_BiasSourceName(imu->bias_source),
            (unsigned long)imu->gyro_bias_sample_count,
            (unsigned long)snapshot->feedback.imu_drdy_count,
            (unsigned long)snapshot->feedback.imu_lost_sample_count,
            (unsigned long)snapshot->feedback.imu_drdy_timeout_count,
            (unsigned long)snapshot->feedback.imu_read_error_count,
            (unsigned long)snapshot->feedback.imu_acq_overrun_count,
            snapshot->feedback.imu_temperature_c,
            (unsigned)snapshot->feedback.imu_temperature_valid,
            (unsigned long)imu->temperature_read_error_count,
            (int)imu->gyro_raw_counts[2],
            (unsigned)snapshot->feedback.fusion_startup,
            (unsigned)snapshot->feedback.fusion_angular_rate_recovery,
            (unsigned)snapshot->feedback.fusion_acceleration_recovery,
            (unsigned)snapshot->feedback.fusion_accelerometer_ignored,
            snapshot->feedback.fusion_acceleration_error_deg,
            (snapshot->feedback.yaw_source == 2u) ?
                "xio_6axis_no_absolute_yaw" :
                ((snapshot->feedback.yaw_source == 1u) ?
                    "quat_projected_yawrate_no_abs_yaw" :
                    ((imu->cfg.integrate_gyro_yaw != 0u) ?
                        "gyro_integral_yaw_drift" : "no_dmp_yaw")));
        return;
    }

    WitImuUart_GetStats(&stats);
    uart_printf(
        "imu: backend=%s yaw=%.1f yaw_dmp=%.1f yaw_rel=%.1f "
        "gz=%.2f gz_raw=%.1f gz_bias=%.2f "
        "pitch=%.1f roll=%.1f "
        "rdy=%u stb=%u bias=%u up=%lu "
        "sign=%.0f sens=%.1f "
        "rx=%lu ok=(a%lu,g%lu) err=(sum%lu,sync%lu,of%lu,hw%lu)\r\n",
        (imu != NULL) ? Imu_BackendName(imu->cfg.backend) : "none",
        snapshot->feedback.yaw_deg,
        (imu != NULL) ? imu->yaw_deg_raw : 0.0f,
        (imu != NULL) ? imu->yaw_rel_deg : 0.0f,
        snapshot->feedback.gyro_z,
        (imu != NULL) ? imu->gyro_z_raw : 0.0f,
        (imu != NULL) ? imu->gyro_z_bias : 0.0f,
        snapshot->feedback.pitch_deg,
        snapshot->feedback.roll_deg,
        (unsigned)snapshot->feedback.imu_ready,
        (unsigned)snapshot->feedback.imu_stable,
        (imu != NULL) ? imu->bias_committed : 0u,
        (unsigned long)snapshot->feedback.imu_uptime_ms,
        (imu != NULL) ? imu->cfg.gyro_z_sign : 0.0f,
        (imu != NULL) ? imu->gyro_sens_lsb_per_dps : 0.0f,
        (unsigned long)stats.rx_bytes,
        (unsigned long)stats.frame_angle,
        (unsigned long)stats.frame_gyro,
        (unsigned long)stats.checksum_error,
        (unsigned long)stats.sync_drop,
        (unsigned long)stats.rx_overflow,
        (unsigned long)stats.hw_overrun);
}

static void emit_imu_cal(const app_state_snapshot_t *snapshot)
{
    imu_t *imu = chassis_system_get_imu();

    if ((snapshot == NULL) || (imu == NULL) ||
        (imu->cfg.backend != IMU_BACKEND_BMI088)) {
        uart_printf("imucal,backend=none\r\n");
        return;
    }

    (void)uart0_printf_async(
        "imucal,s=%lu,t=%lu,dt=%lu,a=%lu,y=%.4f,yf=%.4f,yi=%.4f,yn=%.4f,ho=%.4f,"
        "g=%.4f,gn=%.4f,b=%.4f,bn=%.4f,sc=%.7f,tc=%.2f,"
        "r=%u,st=%u,bo=%u,ys=%u,sr=%u,br=%lu,sx=%.4f,sy=%.4f,sz=%.4f,"
        "l=%lu,to=%lu,e=%lu,o=%lu\r\n",
        (unsigned long)snapshot->feedback.imu_sample_sequence,
        (unsigned long)snapshot->feedback.imu_sample_timestamp_us,
        (unsigned long)snapshot->feedback.imu_sample_dt_us,
        (unsigned long)snapshot->feedback.imu_sample_age_us,
        snapshot->feedback.yaw_unwrapped_deg,
        snapshot->feedback.yaw_fusion_raw_unwrapped_deg,
        imu->yaw_unwrapped_deg,
        snapshot->feedback.yaw_nominal_unwrapped_deg,
        snapshot->feedback.yaw_heading_offset_deg,
        snapshot->feedback.gyro_z,
        snapshot->feedback.gyro_z_nominal,
        snapshot->feedback.gyro_z_bias,
        snapshot->feedback.gyro_z_nominal_bias,
        snapshot->feedback.gyro_scale_z,
        snapshot->feedback.imu_temperature_c,
        (unsigned)snapshot->feedback.imu_ready,
        (unsigned)snapshot->feedback.imu_stable,
        (unsigned)imu->bias_committed,
        (unsigned)snapshot->feedback.yaw_stationary,
        (unsigned)snapshot->feedback.yaw_stationary_reject_flags,
        (unsigned long)snapshot->feedback.gyro_bias_retry_count,
        snapshot->feedback.gyro_bias_stddev_x,
        snapshot->feedback.gyro_bias_stddev_y,
        snapshot->feedback.gyro_bias_stddev_z,
        (unsigned long)snapshot->feedback.imu_lost_sample_count,
        (unsigned long)snapshot->feedback.imu_drdy_timeout_count,
        (unsigned long)snapshot->feedback.imu_read_error_count,
        (unsigned long)snapshot->feedback.imu_acq_overrun_count);
}

static void emit_bmi088_diag_line(void)
{
    app_state_snapshot_t snapshot;
    imu_t *imu = chassis_system_get_imu();
    bmi088_diag_t diag;

    app_state_get_snapshot(&snapshot);
    Bmi088_GetDiag(&diag);

    uart_printf(
        "bmi088,diag,backend=%s,ready=%u,stable=%u,bias_ok=%u,bias_src=%s,bias_n=%lu,"
        "error=%s,stage=%s,result=%d,"
        "id_accel=0x%02X,id_gyro=0x%02X,exp_accel=0x%02X,exp_gyro=0x%02X,"
        "raw_acc=(%d,%d,%d),raw_gyro=(%d,%d,%d),"
        "acc_mps2=(%.3f,%.3f,%.3f),gyro_dps=(%.3f,%.3f,%.3f),"
        "gyro_bias_dps=(%.3f,%.3f,%.3f),yaw_deg=%.3f,uptime_ms=%lu,"
        "axis_acc=(%u,%u,%u),axis_gyro=(%u,%u,%u),"
        "sign_acc=(%d,%d,%d),sign_gyro=(%d,%d,%d),zsign=%.0f,note=%s\r\n",
        (imu != NULL) ? Imu_BackendName(imu->cfg.backend) : "none",
        (unsigned)snapshot.feedback.imu_ready,
        (unsigned)snapshot.feedback.imu_stable,
        (imu != NULL) ? (unsigned)imu->bias_committed : 0u,
        Imu_BiasSourceName((imu != NULL) ? imu->bias_source : IMU_BIAS_SOURCE_NONE),
        (imu != NULL) ? (unsigned long)imu->gyro_bias_sample_count : 0ul,
        Bmi088_DiagErrorName(diag.error),
        Bmi088_DiagStageName(diag.stage),
        diag.result,
        (unsigned)diag.accel_chip_id,
        (unsigned)diag.gyro_chip_id,
        (unsigned)diag.expected_accel_chip_id,
        (unsigned)diag.expected_gyro_chip_id,
        (int)diag.last_sample.accel_raw[0],
        (int)diag.last_sample.accel_raw[1],
        (int)diag.last_sample.accel_raw[2],
        (int)diag.last_sample.gyro_raw[0],
        (int)diag.last_sample.gyro_raw[1],
        (int)diag.last_sample.gyro_raw[2],
        snapshot.feedback.accel_x,
        snapshot.feedback.accel_y,
        snapshot.feedback.accel_z,
        snapshot.feedback.gyro_x,
        snapshot.feedback.gyro_y,
        snapshot.feedback.gyro_z,
        (imu != NULL) ? imu->gyro_x_bias : 0.0f,
        (imu != NULL) ? imu->gyro_y_bias : 0.0f,
        (imu != NULL) ? imu->gyro_z_bias : 0.0f,
        snapshot.feedback.yaw_deg,
        (unsigned long)snapshot.feedback.imu_uptime_ms,
        (imu != NULL) ? (unsigned)imu->cfg.accel_axis_map[0] : 0u,
        (imu != NULL) ? (unsigned)imu->cfg.accel_axis_map[1] : 0u,
        (imu != NULL) ? (unsigned)imu->cfg.accel_axis_map[2] : 0u,
        (imu != NULL) ? (unsigned)imu->cfg.gyro_axis_map[0] : 0u,
        (imu != NULL) ? (unsigned)imu->cfg.gyro_axis_map[1] : 0u,
        (imu != NULL) ? (unsigned)imu->cfg.gyro_axis_map[2] : 0u,
        (imu != NULL) ? (int)imu->cfg.accel_axis_sign[0] : 0,
        (imu != NULL) ? (int)imu->cfg.accel_axis_sign[1] : 0,
        (imu != NULL) ? (int)imu->cfg.accel_axis_sign[2] : 0,
        (imu != NULL) ? (int)imu->cfg.gyro_axis_sign[0] : 0,
        (imu != NULL) ? (int)imu->cfg.gyro_axis_sign[1] : 0,
        (imu != NULL) ? (int)imu->cfg.gyro_axis_sign[2] : 0,
        (imu != NULL) ? imu->cfg.gyro_z_sign : 0.0f,
        ((imu != NULL) && (imu->cfg.integrate_gyro_yaw != 0u)) ? "gyro_integral_yaw_drift" : "no_bmi088_fused_yaw");
}

static void emit_imu_status_suffix(const app_state_snapshot_t *snapshot)
{
    imu_t *imu = chassis_system_get_imu();

    if (snapshot == NULL) {
        uart_printf("\r\n");
        return;
    }

    uart_printf(
        " backend=%s bias=%u bias_src=%s yaw_raw=%.2f yaw_rel=%.2f gz_raw=%.2f gz_bias=%.2f imuf=0x%08lX\r\n",
        (imu != NULL) ? Imu_BackendName(imu->cfg.backend) : "none",
        (unsigned)snapshot->feedback.imu_bias_committed,
        Imu_BiasSourceName((imu != NULL) ? imu->bias_source : IMU_BIAS_SOURCE_NONE),
        snapshot->feedback.yaw_raw_deg,
        snapshot->feedback.yaw_rel_deg,
        snapshot->feedback.gyro_z_raw,
        snapshot->feedback.gyro_z_bias,
        (unsigned long)snapshot->feedback.imu_fault_flags);
}

static void emit_human_status(uint32_t irq_per_s)
{
    app_state_snapshot_t snapshot;
    char line_text[8];

    app_state_get_snapshot(&snapshot);

    if (s_imu_only_mode != 0u) {
        emit_imu_only(&snapshot);
        return;
    }

    format_line_bits(snapshot.feedback.line_bits, line_text);

    switch (snapshot.mode) {
    case APP_MODE_WHEEL_SPEED_TEST:
        uart_printf(
            "mode=%s spd=(%.3f,%.3f) target=(%.3f,%.3f) meas=(%.3f,%.3f) duty=(%.3f,%.3f) count=(%ld,%ld) line=%s bits=0x%02X det=%u pos=%d imu=(%u,%u) yaw=%.1f gz=%.2f up=%lu irq/s=%lu tick=%lu",
            app_mode_name(snapshot.mode),
            snapshot.command.left_speed_mps,
            snapshot.command.right_speed_mps,
            snapshot.debug.left_target_mps,
            snapshot.debug.right_target_mps,
            snapshot.feedback.left_speed_mps,
            snapshot.feedback.right_speed_mps,
            snapshot.debug.left_motor_duty,
            snapshot.debug.right_motor_duty,
            (long)snapshot.feedback.left_count,
            (long)snapshot.feedback.right_count,
            line_text,
            (unsigned)snapshot.feedback.line_bits,
            (unsigned)snapshot.feedback.line_detected,
            (int)snapshot.feedback.line_position,
            (unsigned)snapshot.feedback.imu_ready,
            (unsigned)snapshot.feedback.imu_stable,
            snapshot.feedback.yaw_deg,
            snapshot.feedback.gyro_z,
            (unsigned long)snapshot.feedback.imu_uptime_ms,
            (unsigned long)irq_per_s,
            (unsigned long)EncoderHal_GetSampleTickCount());
        emit_imu_status_suffix(&snapshot);
        break;
    case APP_MODE_WHEEL_TEST:
        uart_printf(
            "mode=%s duty=(%.3f,%.3f) meas=(%.3f,%.3f) count=(%ld,%ld) line=%s bits=0x%02X det=%u pos=%d imu=(%u,%u) yaw=%.1f gz=%.2f up=%lu irq/s=%lu tick=%lu",
            app_mode_name(snapshot.mode),
            snapshot.command.left_duty,
            snapshot.command.right_duty,
            snapshot.feedback.left_speed_mps,
            snapshot.feedback.right_speed_mps,
            (long)snapshot.feedback.left_count,
            (long)snapshot.feedback.right_count,
            line_text,
            (unsigned)snapshot.feedback.line_bits,
            (unsigned)snapshot.feedback.line_detected,
            (int)snapshot.feedback.line_position,
            (unsigned)snapshot.feedback.imu_ready,
            (unsigned)snapshot.feedback.imu_stable,
            snapshot.feedback.yaw_deg,
            snapshot.feedback.gyro_z,
            (unsigned long)snapshot.feedback.imu_uptime_ms,
            (unsigned long)irq_per_s,
            (unsigned long)EncoderHal_GetSampleTickCount());
        emit_imu_status_suffix(&snapshot);
        break;
    case APP_MODE_TWIST_OPEN:
        uart_printf(
            "mode=%s vw=(%.3f,%.3f) target=(%.3f,%.3f) meas=(%.3f,%.3f) duty=(%.3f,%.3f) count=(%ld,%ld) line=%s bits=0x%02X det=%u pos=%d imu=(%u,%u) yaw=%.1f gz=%.2f up=%lu irq/s=%lu tick=%lu",
            app_mode_name(snapshot.mode),
            snapshot.command.v_mps,
            snapshot.command.w_radps,
            snapshot.debug.left_target_mps,
            snapshot.debug.right_target_mps,
            snapshot.feedback.left_speed_mps,
            snapshot.feedback.right_speed_mps,
            snapshot.debug.left_motor_duty,
            snapshot.debug.right_motor_duty,
            (long)snapshot.feedback.left_count,
            (long)snapshot.feedback.right_count,
            line_text,
            (unsigned)snapshot.feedback.line_bits,
            (unsigned)snapshot.feedback.line_detected,
            (int)snapshot.feedback.line_position,
            (unsigned)snapshot.feedback.imu_ready,
            (unsigned)snapshot.feedback.imu_stable,
            snapshot.feedback.yaw_deg,
            snapshot.feedback.gyro_z,
            (unsigned long)snapshot.feedback.imu_uptime_ms,
            (unsigned long)irq_per_s,
            (unsigned long)EncoderHal_GetSampleTickCount());
        emit_imu_status_suffix(&snapshot);
        break;
    case APP_MODE_STRAIGHT_TEST:
    case APP_MODE_LINE_TEST:
        uart_printf(
            "mode=%s state=%s dist=%.3f/%.3f hold=%.1f err=%.1f vw=(%.3f,%.3f) target=(%.3f,%.3f) meas=(%.3f,%.3f) duty=(%.3f,%.3f) count=(%ld,%ld) line=%s bits=0x%02X det=%u pos=%d imu=(%u,%u) yaw=%.1f gz=%.2f up=%lu irq/s=%lu tick=%lu",
            app_mode_name(snapshot.mode),
            app_main_state_name(snapshot.main_state),
            snapshot.challenge.phase_distance_m,
            snapshot.challenge.target_distance_m,
            snapshot.challenge.hold_heading_deg,
            snapshot.challenge.heading_error_deg,
            snapshot.command.v_mps,
            snapshot.command.w_radps,
            snapshot.debug.left_target_mps,
            snapshot.debug.right_target_mps,
            snapshot.feedback.left_speed_mps,
            snapshot.feedback.right_speed_mps,
            snapshot.debug.left_motor_duty,
            snapshot.debug.right_motor_duty,
            (long)snapshot.feedback.left_count,
            (long)snapshot.feedback.right_count,
            line_text,
            (unsigned)snapshot.feedback.line_bits,
            (unsigned)snapshot.feedback.line_detected,
            (int)snapshot.feedback.line_position,
            (unsigned)snapshot.feedback.imu_ready,
            (unsigned)snapshot.feedback.imu_stable,
            snapshot.feedback.yaw_deg,
            snapshot.feedback.gyro_z,
            (unsigned long)snapshot.feedback.imu_uptime_ms,
            (unsigned long)irq_per_s,
            (unsigned long)EncoderHal_GetSampleTickCount());
        emit_imu_status_suffix(&snapshot);
        break;
    case APP_MODE_MAIN:
        uart_printf(
            "mode=%s q=%s/%s ph=%s act=%s lap=%u/%u cp=%u evt=%s@%lu state=%s hdg=(%.1f,%.1f,%.1f) dist=%.3f vw=(%.3f,%.3f) target=(%.3f,%.3f) meas=(%.3f,%.3f) duty=(%.3f,%.3f) line=%s bits=0x%02X det=%u pos=%d imu=(%u,%u) yaw=%.1f gz=%.2f up=%lu irq/s=%lu tick=%lu",
            app_mode_name(snapshot.mode),
            app_challenge_name(snapshot.challenge.selected),
            app_challenge_status_name(snapshot.challenge.status),
            app_challenge_phase_name(snapshot.challenge.phase),
            app_phase_action_name(snapshot.challenge.action),
            (unsigned)snapshot.challenge.lap_index,
            (unsigned)snapshot.challenge.lap_total,
            (unsigned)snapshot.challenge.checkpoint_count,
            app_event_name(snapshot.challenge.last_event),
            (unsigned long)snapshot.challenge.last_event_ms,
            app_main_state_name(snapshot.main_state),
            snapshot.challenge.geometry_heading_deg,
            snapshot.challenge.hold_heading_deg,
            snapshot.challenge.heading_error_deg,
            snapshot.challenge.phase_distance_m,
            snapshot.command.v_mps,
            snapshot.command.w_radps,
            snapshot.debug.left_target_mps,
            snapshot.debug.right_target_mps,
            snapshot.feedback.left_speed_mps,
            snapshot.feedback.right_speed_mps,
            snapshot.debug.left_motor_duty,
            snapshot.debug.right_motor_duty,
            line_text,
            (unsigned)snapshot.feedback.line_bits,
            (unsigned)snapshot.feedback.line_detected,
            (int)snapshot.feedback.line_position,
            (unsigned)snapshot.feedback.imu_ready,
            (unsigned)snapshot.feedback.imu_stable,
            snapshot.feedback.yaw_deg,
            snapshot.feedback.gyro_z,
            (unsigned long)snapshot.feedback.imu_uptime_ms,
            (unsigned long)irq_per_s,
            (unsigned long)EncoderHal_GetSampleTickCount());
        emit_imu_status_suffix(&snapshot);
        break;
    case APP_MODE_STOP:
    default:
        uart_printf(
            "mode=%s stop=%u meas=(%.3f,%.3f) count=(%ld,%ld) line=%s bits=0x%02X det=%u pos=%d imu=(%u,%u) yaw=%.1f gz=%.2f up=%lu irq/s=%lu tick=%lu",
            app_mode_name(snapshot.mode),
            (unsigned)snapshot.command.stop,
            snapshot.feedback.left_speed_mps,
            snapshot.feedback.right_speed_mps,
            (long)snapshot.feedback.left_count,
            (long)snapshot.feedback.right_count,
            line_text,
            (unsigned)snapshot.feedback.line_bits,
            (unsigned)snapshot.feedback.line_detected,
            (int)snapshot.feedback.line_position,
            (unsigned)snapshot.feedback.imu_ready,
            (unsigned)snapshot.feedback.imu_stable,
            snapshot.feedback.yaw_deg,
            snapshot.feedback.gyro_z,
            (unsigned long)snapshot.feedback.imu_uptime_ms,
            (unsigned long)irq_per_s,
            (unsigned long)EncoderHal_GetSampleTickCount());
        emit_imu_status_suffix(&snapshot);
        break;
    }
}

static void emit_event_if_changed(test_task_ctx_t *ctx)
{
    app_challenge_info_t challenge;

    if (ctx == NULL) {
        return;
    }

    app_state_get_challenge(&challenge);
    if (challenge.event_seq < ctx->last_event_seq_seen) {
        ctx->last_event_seq_seen = challenge.event_seq;
        return;
    }
    if ((challenge.event_seq == 0u) ||
        (challenge.event_seq == ctx->last_event_seq_seen) ||
        (challenge.last_event == APP_EVENT_NONE)) {
        return;
    }

    ctx->last_event_seq_seen = challenge.event_seq;
    uart_printf("event=%s t=%lu q=%s ph=%s lap=%u/%u\r\n",
                app_event_name(challenge.last_event),
                (unsigned long)challenge.last_event_ms,
                app_challenge_name(challenge.selected),
                app_challenge_phase_name(challenge.phase),
                (unsigned)challenge.lap_index,
                (unsigned)challenge.lap_total);
}

static uint8_t read_gpio_level(GPIO_Regs *port, uint32_t pin)
{
    return (DL_GPIO_readPins(port, pin) != 0u) ? 1u : 0u;
}

static uint8_t read_switch_pressed(const mode_key_desc_t *key)
{
    if (key == NULL) {
        return 0u;
    }

    return (DL_GPIO_readPins(key->port, key->pin) == 0u) ? 1u : 0u;
}

static uint8_t challenge_is_running(const app_challenge_info_t *challenge)
{
    if (challenge == NULL) {
        return 0u;
    }
    return ((challenge->status == APP_CHALLENGE_STATUS_ALIGN) ||
            (challenge->status == APP_CHALLENGE_STATUS_RUNNING)) ? 1u : 0u;
}

static void start_q2_from_key(test_task_ctx_t *ctx, uint8_t key_index)
{
    app_challenge_info_t challenge;

    app_state_get_challenge(&challenge);
    if (challenge_is_running(&challenge) != 0u) {
        uart_printf("%s busy=%s\r\n",
                    k_mode_keys[key_index].name,
                    app_challenge_name(challenge.active));
        return;
    }

    if (ctx != NULL) {
        ctx->angle.active = 0u;
    }
    select_challenge(APP_CHALLENGE_Q2);
    if (start_selected_challenge()) {
        app_state_get_challenge(&challenge);
        uart_printf("%s run=%s\r\n",
                    k_mode_keys[key_index].name,
                    app_challenge_name(challenge.active));
    } else {
        app_state_get_challenge(&challenge);
        uart_printf("%s start blocked: sel=%s\r\n",
                    k_mode_keys[key_index].name,
                    app_challenge_name(challenge.selected));
    }
}

static void handle_key_single(test_task_ctx_t *ctx, uint8_t key_index)
{
    switch (key_index) {
    case 0u:
        angle_test_start_single(ctx, 180.0f, "key1_cw180");
        break;
    case 1u:
        angle_test_start_single(ctx, 360.0f, "key2_cw360");
        break;
    case 2u:
        angle_test_return_home(ctx);
        break;
    case 3u:
        start_q2_from_key(ctx, key_index);
        break;
    default:
        break;
    }
}

static void handle_key_double(test_task_ctx_t *ctx, uint8_t key_index)
{
    switch (key_index) {
    case 0u:
        angle_test_start_single(ctx, -180.0f, "key1_ccw180");
        break;
    case 1u:
        angle_test_start_single(ctx, -360.0f, "key2_ccw360");
        break;
    case 2u:
        angle_test_return_home(ctx);
        break;
    case 3u:
        start_q2_from_key(ctx, key_index);
        break;
    default:
        break;
    }
}

static void handle_key_long(test_task_ctx_t *ctx, uint8_t key_index)
{
    switch (key_index) {
    case 0u:
        angle_test_start_pair(ctx, 180.0f, -180.0f, "key1_cw180_ccw180");
        break;
    case 1u:
        angle_test_start_pair(ctx, 360.0f, -360.0f, "key2_cw360_ccw360");
        break;
    case 2u:
        angle_test_record_home(ctx);
        break;
    case 3u:
        start_q2_from_key(ctx, key_index);
        break;
    default:
        break;
    }
}

static void poll_keys(test_task_ctx_t *ctx, uint32_t now_ms)
{
    uint8_t i;

    if (ctx == NULL) {
        return;
    }

    for (i = 0u; i < MODE_KEY_COUNT; ++i) {
        uint8_t pressed = read_switch_pressed(&k_mode_keys[i]);
        mode_key_state_t *state = &ctx->keys[i];

        if (pressed == state->raw_pressed) {
            if (state->same_count < 0xFFu) {
                ++state->same_count;
            }
        } else {
            state->raw_pressed = pressed;
            state->same_count = 1u;
        }

        if ((state->same_count >= MODE_KEY_DEBOUNCE_SAMPLES) &&
            (state->stable_pressed != state->raw_pressed)) {
            state->stable_pressed = state->raw_pressed;
            if (state->stable_pressed != 0u) {
                state->pressed_ms = now_ms;
                state->long_handled = 0u;
            } else {
                if (state->long_handled == 0u) {
                    state->released_ms = now_ms;
                    if (state->click_count < 2u) {
                        ++state->click_count;
                    }
                    if (state->click_count >= 2u) {
                        state->click_count = 0u;
                        handle_key_double(ctx, i);
                    }
                }
            }
        }

        if ((state->stable_pressed != 0u) &&
            (state->long_handled == 0u) &&
            ((now_ms - state->pressed_ms) >= MODE_KEY_LONG_PRESS_MS)) {
            state->long_handled = 1u;
            state->click_count = 0u;
            handle_key_long(ctx, i);
        }

        if ((state->stable_pressed == 0u) &&
            (state->click_count == 1u) &&
            ((now_ms - state->released_ms) >= MODE_KEY_DOUBLE_CLICK_MS)) {
            state->click_count = 0u;
            handle_key_single(ctx, i);
        }
    }
}
static void print_line_config(void)
{
    uart_printf("linecfg 0:%s 1:%s 2:%s 3:%s 4:%s 5:%s 6:%s\r\n",
                LineTracker_GetSensorPinName(0u),
                LineTracker_GetSensorPinName(1u),
                LineTracker_GetSensorPinName(2u),
                LineTracker_GetSensorPinName(3u),
                LineTracker_GetSensorPinName(4u),
                LineTracker_GetSensorPinName(5u),
                LineTracker_GetSensorPinName(6u));
    uart_printf("line_logic=%s\r\n", LineTracker_GetSensorLogicName());
}

static void print_line_raw_status(void)
{
    char raw_text[8];
    char norm_text[8];
    uint8_t raw_bits;
    uint8_t norm_bits;
    uint8_t i;

    LineTracker_ReadSensors();
    raw_bits = LineTracker_GetRawSensorBits();
    norm_bits = LineTracker_GetSensorBits();
    format_line_bits(raw_bits, raw_text);
    format_line_bits(norm_bits, norm_text);

    uart_printf("lineraw logic=%s raw=%s norm=%s bits=0x%02X det=%u pos=%d\r\n",
                LineTracker_GetSensorLogicName(),
                raw_text,
                norm_text,
                (unsigned)norm_bits,
                (unsigned)LineTracker_IsLineDetected(),
                (int)LineTracker_GetLinePosition());

    for (i = 0u; i < 7u; ++i) {
        uart_printf("linech[%u] pin=%s raw=%u norm=%u\r\n",
                    (unsigned)i,
                    LineTracker_GetSensorPinName(i),
                    (unsigned)LineTracker_GetRawSensorValue(i),
                    (unsigned)LineTracker_GetSensorValue(i));
    }

    uart_printf("lineaux pb18=%u pa15=%u\r\n",
                (unsigned)read_gpio_level(GPIO_Switch_Key_3_PORT, GPIO_Switch_Key_3_PIN),
                (unsigned)read_gpio_level(GPIO_LED_PIN_1_PORT, GPIO_LED_PIN_1_PIN));
}

static void print_uart_stats(void)
{
    uart_rx_stats_t uart0;
    bt_uart_stats_t uart1;
    oled_i2c_stats_t oled;

    uart_rx_get_stats(&uart0);
    bt_uart_get_stats(&uart1);
    OLED_GetI2cStats(&oled);
    uart_printf("uart0 rx_overflow=%lu hw_overrun=%lu tx_drop=%lu txq=%lu txs=%lu txp=%lu non_ascii=%lu line_long=%lu\r\n",
                (unsigned long)uart0.rx_overflow,
                (unsigned long)uart0.hw_overrun,
                (unsigned long)uart0.tx_drop,
                (unsigned long)uart0.tx_enqueued,
                (unsigned long)uart0.tx_sent,
                (unsigned long)uart0.tx_pending,
                (unsigned long)s_uart0_non_ascii_drop,
                (unsigned long)s_uart0_line_too_long);
    uart_printf("uart1 rx_overflow=%lu hw_overrun=%lu non_ascii=%lu line_long=%lu\r\n",
                (unsigned long)uart1.rx_overflow,
                (unsigned long)uart1.hw_overrun,
                (unsigned long)s_uart1_non_ascii_drop,
                (unsigned long)s_uart1_line_too_long);
    uart_printf("oled timeout=%lu recovery=%lu write_error=%lu\r\n",
                (unsigned long)oled.timeout_count,
                (unsigned long)oled.recovery_count,
                (unsigned long)oled.write_error_count);
}

static void print_imu_uart_stats(void)
{
    wit_imu_uart_stats_t stats;

    WitImuUart_GetStats(&stats);
    uart_printf("imu_uart rx=%lu angle=%lu gyro=%lu other=%lu sample=%lu sumerr=%lu sync=%lu overflow=%lu hw_overrun=%lu\r\n",
                (unsigned long)stats.rx_bytes,
                (unsigned long)stats.frame_angle,
                (unsigned long)stats.frame_gyro,
                (unsigned long)stats.frame_other,
                (unsigned long)stats.sample_seq,
                (unsigned long)stats.checksum_error,
                (unsigned long)stats.sync_drop,
                (unsigned long)stats.rx_overflow,
                (unsigned long)stats.hw_overrun);
}

static void clear_uart_stats(void)
{
    uart_rx_clear_stats();
    bt_uart_clear_stats();
    WitImuUart_ClearStats();
    s_uart0_non_ascii_drop = 0u;
    s_uart0_line_too_long = 0u;
    s_uart1_non_ascii_drop = 0u;
    s_uart1_line_too_long = 0u;
}

static const char *task_state_name(eTaskState state)
{
    switch (state) {
    case eRunning:
        return "RUN";
    case eReady:
        return "READY";
    case eBlocked:
        return "BLK";
    case eSuspended:
        return "SUSP";
    case eDeleted:
        return "DEL";
    case eInvalid:
    default:
        return "INV";
    }
}

static void print_task_stats(void)
{
    TaskStatus_t tasks[MODE_TASKSTAT_MAX_TASKS];
    UBaseType_t count;
    UBaseType_t total_tasks;
    UBaseType_t i;
    UBaseType_t j;
    configRUN_TIME_COUNTER_TYPE total_runtime = 0u;

    total_tasks = uxTaskGetNumberOfTasks();
    count = uxTaskGetSystemState(tasks, MODE_TASKSTAT_MAX_TASKS, &total_runtime);

    for (i = 0u; i < count; ++i) {
        for (j = (UBaseType_t)(i + 1u); j < count; ++j) {
            if (tasks[j].ulRunTimeCounter > tasks[i].ulRunTimeCounter) {
                TaskStatus_t tmp = tasks[i];
                tasks[i] = tasks[j];
                tasks[j] = tmp;
            }
        }
    }

    uart_printf("taskstat total_us=%lu n=%u/%u\r\n",
                (unsigned long)total_runtime,
                (unsigned)count,
                (unsigned)total_tasks);

    for (i = 0u; i < count; ++i) {
        uint32_t pct_x10 = 0u;

        if (total_runtime != 0u) {
            pct_x10 =
                (uint32_t)((((uint64_t)tasks[i].ulRunTimeCounter * 1000ull) +
                            ((uint64_t)total_runtime / 2ull)) /
                           (uint64_t)total_runtime);
        }

        uart_printf("task %-8s p=%u st=%s run=%lu pct=%lu.%lu stack=%u\r\n",
                    tasks[i].pcTaskName,
                    (unsigned)tasks[i].uxCurrentPriority,
                    task_state_name(tasks[i].eCurrentState),
                    (unsigned long)tasks[i].ulRunTimeCounter,
                    (unsigned long)(pct_x10 / 10u),
                    (unsigned long)(pct_x10 % 10u),
                    (unsigned)tasks[i].usStackHighWaterMark);
    }

    if (count < total_tasks) {
        uart_printf("taskstat warn: increase MODE_TASKSTAT_MAX_TASKS\r\n");
    }
}

static void print_help(void)
{
    uart_printf("test task ready\r\n");
    uart_printf("keys: key1=q1_run key2=q2_run key3=q3_run key4=q4_run\r\n");
    uart_printf("cmd: q1 | q2 | q3 | q4 | run | straight[,dist_m[,v_mps]] | line[,v_mps[,dist_m]] | <left%%>,<right%%> | spd,<left_mps>,<right_mps> | twist,<v>,<w> | pid[|l|r],kp,ki,kd[,ff] | showpid | linepol,<0|1> | lineraw | linecfg[,reset|<idx>,<pin>] | uartstat[,clear] | imustat | taskstat | status | report,on|off | main | stop | imu[,<ms>] | imucal[,<ms>] | bmi088[,<ms>|once] | imubias[,<sec>|stop] | imuz,<sign> | imus,<sens> | imuscale,<scale>\r\n");
    uart_printf("auto: auto,on|off | auto,phase,<label> | auto,duty,<l%%>,<r%%> | auto,spd,<l>,<r> | auto,pid | auto,pid,<left|right|both>,kp,ki,kd[,ff] | auto,sample | auto,stop\r\n");
    print_pid_line("left", 0);
    print_pid_line("right", 1);
    print_line_config();
}

static void handle_auto_command(test_task_ctx_t *ctx, char *payload)
{
    char *token;
    char *saveptr = NULL;

    token = strtok_r(payload, ",", &saveptr);
    if (token == NULL) {
        uart_printf("auto,err,empty\r\n");
        return;
    }
    token = trim_ascii(token);

    if (strcmp(token, "on") == 0) {
        ctx->auto_stream_enabled = 1u;
        uart_printf("auto,ack,on\r\n");
        return;
    }
    if (strcmp(token, "off") == 0) {
        ctx->auto_stream_enabled = 0u;
        uart_printf("auto,ack,off\r\n");
        return;
    }
    if (strcmp(token, "sample") == 0) {
        uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
        uint32_t irq_per_s = calc_irq_per_second(ctx, now_ms);
        emit_auto_sample(ctx, now_ms, irq_per_s);
        return;
    }
    if (strcmp(token, "stop") == 0) {
        apply_stop_command();
        uart_printf("auto,ack,stop\r\n");
        return;
    }
    if (strcmp(token, "phase") == 0) {
        char *label = saveptr;
        sanitize_phase_label(ctx->auto_phase,
                             sizeof(ctx->auto_phase),
                             (label == NULL) ? "" : trim_ascii(label));
        uart_printf("auto,ack,phase,%s\r\n",
                    (ctx->auto_phase[0] == '\0') ? "-" : ctx->auto_phase);
        return;
    }
    if (strcmp(token, "duty") == 0) {
        float left_percent;
        float right_percent;
        char *pair = saveptr;

        if ((pair == NULL) || !parse_float_pair(trim_ascii(pair), &left_percent, &right_percent)) {
            uart_printf("auto,err,duty\r\n");
            return;
        }

        apply_wheel_duty_command(left_percent, right_percent);
        uart_printf("auto,ack,duty,%.3f,%.3f\r\n", left_percent, right_percent);
        return;
    }
    if ((strcmp(token, "spd") == 0) || (strcmp(token, "speed") == 0)) {
        float left_mps;
        float right_mps;
        char *pair = saveptr;

        if ((pair == NULL) || !parse_float_pair(trim_ascii(pair), &left_mps, &right_mps)) {
            uart_printf("auto,err,spd\r\n");
            return;
        }

        apply_speed_command(left_mps, right_mps);
        uart_printf("auto,ack,spd,%.6f,%.6f\r\n", left_mps, right_mps);
        return;
    }
    if (strcmp(token, "pid") == 0) {
        char *selector = strtok_r(NULL, ",", &saveptr);

        if (selector == NULL) {
            emit_auto_pid_line("left", 0);
            emit_auto_pid_line("right", 1);
            return;
        }

        selector = trim_ascii(selector);
        if ((strcmp(selector, "left") == 0) || (strcmp(selector, "l") == 0)) {
            char *rest = saveptr;
            float values[4];
            unsigned count = 0u;

            if (rest == NULL) {
                emit_auto_pid_line("left", 0);
                return;
            }
            if (parse_pid_values(trim_ascii(rest), values, &count)) {
                apply_pid_values_to_wheel(0, values, count);
                uart_printf("auto,ack,pid,left\r\n");
                emit_auto_pid_line("left", 0);
            } else {
                uart_printf("auto,err,pid,left\r\n");
            }
            return;
        }
        if ((strcmp(selector, "right") == 0) || (strcmp(selector, "r") == 0)) {
            char *rest = saveptr;
            float values[4];
            unsigned count = 0u;

            if (rest == NULL) {
                emit_auto_pid_line("right", 1);
                return;
            }
            if (parse_pid_values(trim_ascii(rest), values, &count)) {
                apply_pid_values_to_wheel(1, values, count);
                uart_printf("auto,ack,pid,right\r\n");
                emit_auto_pid_line("right", 1);
            } else {
                uart_printf("auto,err,pid,right\r\n");
            }
            return;
        }
        if ((strcmp(selector, "both") == 0) || (strcmp(selector, "all") == 0)) {
            char *rest = saveptr;
            float values[4];
            unsigned count = 0u;

            if (rest == NULL) {
                emit_auto_pid_line("left", 0);
                emit_auto_pid_line("right", 1);
                return;
            }
            if (parse_pid_values(trim_ascii(rest), values, &count)) {
                apply_pid_values_to_wheel(0, values, count);
                apply_pid_values_to_wheel(1, values, count);
                uart_printf("auto,ack,pid,both\r\n");
                emit_auto_pid_line("left", 0);
                emit_auto_pid_line("right", 1);
            } else {
                uart_printf("auto,err,pid,both\r\n");
            }
            return;
        }

        uart_printf("auto,err,pid,selector\r\n");
        return;
    }

    uart_printf("auto,err,unknown,%s\r\n", token);
}

static void handle_command_line(test_task_ctx_t *ctx, char *line)
{
    float left_value;
    float right_value;

    line = trim_ascii(line);
    if (*line == '\0') {
        return;
    }

    if (strcmp(line, "help") == 0) {
        print_help();
        return;
    }
    if (strcmp(line, "showpid") == 0) {
        print_pid_line("left", 0);
        print_pid_line("right", 1);
        print_line_config();
        return;
    }
    if (strcmp(line, "lineraw") == 0) {
        print_line_raw_status();
        return;
    }
    if (strcmp(line, "uartstat") == 0) {
        print_uart_stats();
        return;
    }
    if (strcmp(line, "uartstat,clear") == 0) {
        clear_uart_stats();
        uart_printf("uartstat cleared\r\n");
        return;
    }
    if (strcmp(line, "imustat") == 0) {
        print_imu_uart_stats();
        return;
    }
    if (strcmp(line, "taskstat") == 0) {
        print_task_stats();
        return;
    }
    if (strcmp(line, "status") == 0) {
        uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
        uint32_t irq_per_s = calc_irq_per_second(ctx, now_ms);
        emit_human_status(irq_per_s);
        return;
    }
    if (strcmp(line, "report,on") == 0) {
        s_human_report_enabled = 1u;
        uart_printf("report=on period=%lums\r\n", (unsigned long)MODE_REPORT_PERIOD_MS);
        return;
    }
    if (strcmp(line, "report,off") == 0) {
        s_human_report_enabled = 0u;
        uart_printf("report=off\r\n");
        return;
    }
    if (strcmp(line, "linecfg") == 0) {
        print_line_config();
        return;
    }
    if (strcmp(line, "linecfg,reset") == 0) {
        LineTracker_ResetSensorMapping();
        print_line_config();
        return;
    }
    if (strncmp(line, "linecfg,", 8) == 0) {
        char *cursor = line + 8;
        char *endptr;
        long index;
        char *pin_name;

        index = strtol(cursor, &endptr, 10);
        if ((endptr == cursor) || (*endptr != ',')) {
            uart_printf("linecfg parse error: %s\r\n", line);
            return;
        }

        pin_name = trim_ascii(endptr + 1);
        if ((index < 0L) || (index >= 7L) || (*pin_name == '\0')) {
            uart_printf("linecfg parse error: %s\r\n", line);
            return;
        }

        if (!LineTracker_SetSensorPinByName((uint8_t)index, pin_name)) {
            uart_printf("linecfg invalid pin: %s\r\n", pin_name);
            return;
        }

        print_line_config();
        return;
    }
    if (strcmp(line, "stop") == 0) {
        set_imu_calibration_mode(0u);
        apply_stop_command();
        uart_printf("cmd=stop\r\n");
        return;
    }
    if (strcmp(line, "imu") == 0) {
        s_imu_only_mode = (s_imu_only_mode == 0u) ? 1u : 0u;
        if (s_imu_only_mode != 0u) {
            s_bmi088_diag_mode = 0u;
            set_imu_calibration_mode(0u);
        }
        uart_printf("imu=%s\r\n", (s_imu_only_mode != 0u) ? "on" : "off");
        return;
    }
    if (strncmp(line, "imu,", 4) == 0) {
        char *cursor = line + 4;
        char *endptr;
        long ms = strtol(cursor, &endptr, 10);
        if ((endptr != cursor) && (ms >= 20L) && (ms <= 2000L)) {
            s_imu_report_period_ms = (uint32_t)ms;
            s_imu_only_mode = 1u;
            s_bmi088_diag_mode = 0u;
            set_imu_calibration_mode(0u);
            uart_printf("imu=on period=%lums\r\n", ms);
        }
        return;
    }
    if (strcmp(line, "imucal") == 0) {
        set_imu_calibration_mode((s_imu_cal_mode == 0u) ? 1u : 0u);
        if (s_imu_cal_mode != 0u) {
            s_imu_only_mode = 0u;
            s_bmi088_diag_mode = 0u;
        }
        uart_printf("imucal=%s period=%lums\r\n",
                    (s_imu_cal_mode != 0u) ? "on" : "off",
                    (unsigned long)s_imu_cal_period_ms);
        return;
    }
    if (strcmp(line, "imucal,off") == 0) {
        set_imu_calibration_mode(0u);
        uart_printf("imucal=off period=%lums\r\n",
                    (unsigned long)s_imu_cal_period_ms);
        return;
    }
    if (strncmp(line, "imucal,", 7) == 0) {
        char *cursor = line + 7;
        char *endptr;
        long ms = strtol(cursor, &endptr, 10);
        if ((endptr != cursor) && (ms >= 50L) && (ms <= 2000L)) {
            s_imu_cal_period_ms = (uint32_t)ms;
            set_imu_calibration_mode(1u);
            s_imu_only_mode = 0u;
            s_bmi088_diag_mode = 0u;
            uart_printf("imucal=on period=%lums\r\n", ms);
        } else {
            uart_printf("imucal parse error: %s\r\n", line);
        }
        return;
    }
    if (strcmp(line, "bmi088") == 0) {
        s_bmi088_diag_mode = (s_bmi088_diag_mode == 0u) ? 1u : 0u;
        if (s_bmi088_diag_mode != 0u) {
            s_imu_only_mode = 0u;
            set_imu_calibration_mode(0u);
        }
        uart_printf("bmi088=%s period=%lums\r\n",
                    (s_bmi088_diag_mode != 0u) ? "on" : "off",
                    (unsigned long)s_bmi088_diag_period_ms);
        return;
    }
    if (strcmp(line, "bmi088,once") == 0) {
        emit_bmi088_diag_line();
        return;
    }
    if (strncmp(line, "bmi088,", 7) == 0) {
        char *cursor = line + 7;
        char *endptr;
        long ms = strtol(cursor, &endptr, 10);
        if ((endptr != cursor) && (ms >= 50L) && (ms <= 5000L)) {
            s_bmi088_diag_period_ms = (uint32_t)ms;
            s_bmi088_diag_mode = 1u;
            s_imu_only_mode = 0u;
            set_imu_calibration_mode(0u);
            uart_printf("bmi088=on period=%lums\r\n", ms);
        } else {
            uart_printf("bmi088 parse error: %s\r\n", line);
        }
        return;
    }
    if (strcmp(line, "imubias") == 0) {
        start_imu_bias_refine(MODE_IMUBIAS_DEFAULT_SEC);
        return;
    }
    if (strcmp(line, "imubias,stop") == 0) {
        imubias_cancel("user");
        return;
    }
    if (strncmp(line, "imubias,", 8) == 0) {
        char *cursor = line + 8;
        char *endptr;
        long seconds = strtol(cursor, &endptr, 10);
        if ((endptr != cursor) && (*endptr == '\0') &&
            (seconds >= (long)MODE_IMUBIAS_MIN_SEC) &&
            (seconds <= (long)MODE_IMUBIAS_MAX_SEC)) {
            start_imu_bias_refine((uint32_t)seconds);
        } else {
            uart_printf("imubias parse error: %s\r\n", line);
        }
        return;
    }
    if (strncmp(line, "imuz,", 5) == 0) {
        char *cursor = line + 5;
        char *endptr;
        float sign = strtof(cursor, &endptr);
        if (endptr != cursor) {
            Imu_SetGyroZSign(chassis_system_get_imu(), sign);
            uart_printf("imuz=%.1f gsens=%.1f\r\n",
                        chassis_system_get_imu()->cfg.gyro_z_sign,
                        chassis_system_get_imu()->gyro_sens_lsb_per_dps);
        }
        return;
    }
    if (strncmp(line, "imus,", 5) == 0) {
        char *cursor = line + 5;
        char *endptr;
        float sens = strtof(cursor, &endptr);
        if (endptr != cursor) {
            Imu_SetGyroSensOverride(chassis_system_get_imu(), sens);
            uart_printf("imus=%.1f gsens=%.1f\r\n",
                        chassis_system_get_imu()->cfg.gyro_sens_override,
                        chassis_system_get_imu()->gyro_sens_lsb_per_dps);
        }
        return;
    }
    if (strncmp(line, "imuscale,", 9) == 0) {
        char *cursor = line + 9;
        char *endptr;
        float scale = strtof(cursor, &endptr);
        if ((endptr != cursor) && (scale >= 0.90f) && (scale <= 1.10f)) {
            Imu_SetGyroScaleZ(chassis_system_get_imu(), scale);
            uart_printf("imuscale=%.7f effective_sens=%.4f\r\n",
                        chassis_system_get_imu()->gyro_scale[2],
                        chassis_system_get_imu()->gyro_sens_lsb_per_dps);
        } else {
            uart_printf("imuscale parse/range error: %s\r\n", line);
        }
        return;
    }
    if (strcmp(line, "q1") == 0) {
        select_challenge(APP_CHALLENGE_Q1);
        uart_printf("challenge=%s\r\n", app_challenge_name(APP_CHALLENGE_Q1));
        return;
    }
    if (strcmp(line, "q2") == 0) {
        select_challenge(APP_CHALLENGE_Q2);
        uart_printf("challenge=%s\r\n", app_challenge_name(APP_CHALLENGE_Q2));
        return;
    }
    if (strcmp(line, "q3") == 0) {
        select_challenge(APP_CHALLENGE_Q3);
        uart_printf("challenge=%s\r\n", app_challenge_name(APP_CHALLENGE_Q3));
        return;
    }
    if (strcmp(line, "q4") == 0) {
        select_challenge(APP_CHALLENGE_Q4);
        uart_printf("challenge=%s\r\n", app_challenge_name(APP_CHALLENGE_Q4));
        return;
    }
    if ((strcmp(line, "run") == 0) || (strcmp(line, "main") == 0)) {
        if (start_selected_challenge()) {
            app_challenge_info_t challenge;
            app_state_get_challenge(&challenge);
            uart_printf("cmd=run %s\r\n", app_challenge_name(challenge.active));
        } else {
            app_challenge_info_t challenge;
            app_state_get_challenge(&challenge);
            uart_printf("run blocked sel=%s\r\n",
                        app_challenge_name(challenge.selected));
        }
        return;
    }
    if ((strcmp(line, "straight") == 0) || (strncmp(line, "straight,", 9) == 0)) {
        float values[2] = {0.50f, 0.25f};
        float distance_m;
        float speed_mps;
        unsigned count = 0u;
        const char *payload = (line[8] == ',') ? (line + 9) : NULL;

        if (!parse_float_list(payload, values, 2u, &count)) {
            uart_printf("straight parse error: %s\r\n", line);
            return;
        }
        distance_m = (values[0] > 0.0f) ? values[0] : 0.50f;
        speed_mps = ((count >= 2u) && (values[1] > 0.0f)) ? values[1] : 0.25f;
        apply_straight_test_command(distance_m, speed_mps);
        uart_printf("cmd_straight dist=%.3f v=%.3f\r\n",
                    distance_m,
                    speed_mps);
        return;
    }
    if ((strcmp(line, "line") == 0) || (strncmp(line, "line,", 5) == 0)) {
        float values[2] = {0.18f, 0.0f};
        float speed_mps;
        float distance_m;
        unsigned count = 0u;
        const char *payload = (line[4] == ',') ? (line + 5) : NULL;

        if (!parse_float_list(payload, values, 2u, &count)) {
            uart_printf("line parse error: %s\r\n", line);
            return;
        }
        speed_mps = (values[0] > 0.0f) ? values[0] : 0.18f;
        distance_m = ((count >= 2u) && (values[1] > 0.0f)) ? values[1] : 0.0f;
        apply_line_test_command(speed_mps, distance_m);
        uart_printf("cmd_line v=%.3f dist=%.3f\r\n",
                    speed_mps,
                    distance_m);
        return;
    }
    if (strncmp(line, "linepol,", 8) == 0) {
        char *endptr;
        long value = strtol(line + 8, &endptr, 10);

        while (isspace((unsigned char)*endptr)) {
            ++endptr;
        }
        if ((*endptr == '\0') && ((value == 0L) || (value == 1L))) {
            LineTracker_SetSensorLogic((value == 0L)
                                           ? LINE_SENSOR_BLACK_LOW
                                           : LINE_SENSOR_BLACK_HIGH);
            print_line_config();
        } else {
            uart_printf("line logic parse error: %s\r\n", line);
        }
        return;
    }
    if ((strncmp(line, "spd,", 4) == 0) || (strncmp(line, "speed,", 6) == 0)) {
        char *payload = (line[1] == 'p') ? line + 4 : line + 6;
        if (parse_float_pair(payload, &left_value, &right_value)) {
            apply_speed_command(left_value, right_value);
            uart_printf("cmd_spd=(%.3f,%.3f)\r\n", left_value, right_value);
        } else {
            uart_printf("cmd parse error: %s\r\n", line);
        }
        return;
    }
    if (strncmp(line, "twist,", 6) == 0) {
        if (parse_float_pair(line + 6, &left_value, &right_value)) {
            apply_twist_command(left_value, right_value);
            uart_printf("cmd_twist=(%.3f,%.3f)\r\n", left_value, right_value);
        } else {
            uart_printf("cmd parse error: %s\r\n", line);
        }
        return;
    }
    if (strncmp(line, "pidl,", 5) == 0) {
        float values[4];
        unsigned count = 0u;

        if (parse_pid_values(line + 5, values, &count)) {
            apply_pid_values_to_wheel(0, values, count);
            print_pid_line("left", 0);
        } else {
            uart_printf("pid parse error: %s\r\n", line);
        }
        return;
    }
    if (strncmp(line, "pidr,", 5) == 0) {
        float values[4];
        unsigned count = 0u;

        if (parse_pid_values(line + 5, values, &count)) {
            apply_pid_values_to_wheel(1, values, count);
            print_pid_line("right", 1);
        } else {
            uart_printf("pid parse error: %s\r\n", line);
        }
        return;
    }
    if (strncmp(line, "pid,", 4) == 0) {
        float values[4];
        unsigned count = 0u;

        if (parse_pid_values(line + 4, values, &count)) {
            apply_pid_values_to_wheel(0, values, count);
            apply_pid_values_to_wheel(1, values, count);
            print_pid_line("left", 0);
            print_pid_line("right", 1);
        } else {
            uart_printf("pid parse error: %s\r\n", line);
        }
        return;
    }
    if (strncmp(line, "auto,", 5) == 0) {
        handle_auto_command(ctx, line + 5);
        return;
    }
    if (parse_float_pair(line, &left_value, &right_value)) {
        apply_wheel_duty_command(left_value, right_value);
        uart_printf("cmd=(%.3f,%.3f)\r\n",
                    clampf(left_value * MODE_DUTY_SCALE, -1.0f, 1.0f),
                    clampf(right_value * MODE_DUTY_SCALE, -1.0f, 1.0f));
        return;
    }

    uart_printf("cmd parse error: %s\r\n", line);
}

static void poll_uart(test_task_ctx_t *ctx)
{
    char ch;

    while (uart_rx_get_char(&ch) != 0) {
        if ((ch == '\r') || (ch == '\n')) {
            if (ctx->rx_len > 0u) {
                ctx->rx_line[ctx->rx_len] = '\0';
                handle_command_line(ctx, ctx->rx_line);
                ctx->rx_len = 0u;
            }
            continue;
        }
        if (!is_command_char(ch)) {
            ++s_uart0_non_ascii_drop;
            ctx->rx_len = 0u;
            continue;
        }

        if (ctx->rx_len + 1u >= sizeof(ctx->rx_line)) {
            ++s_uart0_line_too_long;
            ctx->rx_len = 0u;
            uart_printf("cmd parse error: line too long\r\n");
            continue;
        }

        ctx->rx_line[ctx->rx_len++] = ch;
    }
}

static void poll_bt_uart(test_task_ctx_t *ctx)
{
    char ch;

    while (bt_uart_get_char(&ch) != 0) {
        if ((ch == '\r') || (ch == '\n')) {
            if (ctx->bt_rx_len > 0u) {
                ctx->bt_rx_line[ctx->bt_rx_len] = '\0';
                handle_command_line(ctx, ctx->bt_rx_line);
                ctx->bt_rx_len = 0u;
            }
            continue;
        }
        if (!is_command_char(ch)) {
            ++s_uart1_non_ascii_drop;
            ctx->bt_rx_len = 0u;
            continue;
        }

        if (ctx->bt_rx_len + 1u >= sizeof(ctx->bt_rx_line)) {
            ++s_uart1_line_too_long;
            ctx->bt_rx_len = 0u;
            continue;
        }

        ctx->bt_rx_line[ctx->bt_rx_len++] = ch;
    }
}

void test_task(void *arg)
{
    TickType_t next = xTaskGetTickCount();
    test_task_ctx_t ctx;
    uint32_t now_ms;
    uint32_t irq_per_s;

    (void)arg;

    memset(&ctx, 0, sizeof(ctx));
    sanitize_phase_label(ctx.auto_phase, sizeof(ctx.auto_phase), "idle");
    ctx.last_report_tick_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    ctx.last_irq_count = EncoderHal_GetGpioIrqCount();

    uart_rx_init();
    bt_uart_init();
    apply_stop_command();
    print_help();

    for (;;) {
        now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);

        poll_keys(&ctx, now_ms);
        poll_uart(&ctx);
        poll_bt_uart(&ctx);
        emit_event_if_changed(&ctx);

        service_imu_bias_refine(now_ms);
        service_angle_test(&ctx, now_ms);
        {
            uint32_t period = MODE_REPORT_PERIOD_MS;

            if (s_imu_cal_mode != 0u) {
                period = s_imu_cal_period_ms;
            } else if (s_bmi088_diag_mode != 0u) {
                period = s_bmi088_diag_period_ms;
            } else if (s_imu_only_mode != 0u) {
                period = s_imu_report_period_ms;
            }
            if ((now_ms - ctx.last_report_tick_ms) >= period) {
                ctx.last_report_tick_ms = now_ms;
                irq_per_s = calc_irq_per_second(&ctx, now_ms);
                if (s_imu_cal_mode != 0u) {
                    app_state_snapshot_t snapshot;

                    app_state_get_snapshot(&snapshot);
                    emit_imu_cal(&snapshot);
                } else if (s_bmi088_diag_mode != 0u) {
                    emit_bmi088_diag_line();
                } else if (s_imu_only_mode != 0u) {
                    app_state_snapshot_t snapshot;

                    app_state_get_snapshot(&snapshot);
                    emit_imu_only(&snapshot);
                } else if (ctx.auto_stream_enabled != 0u) {
                    emit_auto_sample(&ctx, now_ms, irq_per_s);
                } else if (s_human_report_enabled != 0u) {
                    emit_human_status(irq_per_s);
                }
            }
        }

        vTaskDelayUntil(&next, pdMS_TO_TICKS(MODE_TASK_PERIOD_MS));
    }
}
