#include "mecanum_chassis.h"
#include "Emm_V5.h"
#include "Safewarning.h"
#include <math.h>
#include <string.h>

mecanum_context_t mecanum_ctx;
static float attitude_integral;
static float attitude_yaw_rad;
static float attitude_last_yaw_rad;
static uint8_t attitude_yaw_valid;
static float odometer_origin_x_mm;
static float odometer_origin_y_mm;
static float odometer_origin_yaw_rad;
static uint8_t odometer_origin_valid;

typedef enum
{
    MECANUM_PATH_WAIT = 0,
    MECANUM_PATH_TO_TARGET,
    MECANUM_PATH_HOLD,
    MECANUM_PATH_FINISHED
} mecanum_path_step_e;

typedef struct
{
    float x_mm;
    float y_mm;
    float yaw_deg;
    uint8_t hold;
    uint8_t transition;
} mecanum_path_target_t;

typedef struct
{
    mecanum_path_step_e step;
    uint32_t step_start_tick;
    uint32_t odom_reset_tick;
    uint32_t position_last_tick;
    float cruise_yaw_rad;
    uint8_t odom_reset_sent;
    uint8_t target_index;
} mecanum_path_context_t;

static const mecanum_path_target_t mecanum_path_targets[] = {
{-1050.0f, -88.5f, 0.0f, 1U, 0U},	/*取物料区*/
{-1966.5f, -88.5f, 90.0f, 0U, 1U},	/*前往暂存区过渡点*/
{-1966.5f, -1050.0f, 90.0f, 1U, 0U},	/*暂存区*/
{-1966.5f, -1966.5f, 180.0f, 0U, 1U},	/*前往加工区过渡点*/
{-1050.0f, -1966.5f, 180.0f, 1U, 0U},	/*加工区*/
{-1050.0f, -88.5f, 0.0f, 1U, 0U},	/*取物料区*/
{-1966.5f, -88.5f, 90.0f, 0U, 1U},
{-1966.5f, -1050.0f, 90.0f, 1U, 0U},
{-1966.5f, -1966.5f, 180.0f, 0U, 1U},
{-1050.0f, -1966.5f, 180.0f, 1U, 0U},
{-1050.0f, -88.5f, 0.0f, 0U, 1U},
{0.0f, 0.0f, 0.0f, 0U, 0U} /* 终点：Y 轴补偿 +30 mm。 */
};
static mecanum_path_context_t mecanum_path_ctx;
static float position_integral[2];

static uint16_t crc16(const uint8_t *p, uint16_t n)
{
    uint16_t c = 0xFFFFU;
    for (uint16_t i = 0U; i < n; i++)
    {
        c ^= p[i];
        for (uint8_t b = 0U; b < 8U; b++)
        {
            c = (c & 1U) ? (uint16_t)((c >> 1) ^ 0xA001U) : (uint16_t)(c >> 1);
        }
    }
    return c;
}

static float read_float(const uint8_t *p)
{
    float v;
    memcpy(&v, p, sizeof(v));
    return v;
}

static float clampf(float value, float min_value, float max_value)
{
    if (value < min_value)
    {
        return min_value;
    }

    if (value > max_value)
    {
        return max_value;
    }

    return value;
}

static float angle_wrap_rad(float angle_rad)
{
    /* 角度归一化到 [-pi, pi]，保留半圈目标原有的正负方向。 */
    while (angle_rad > MECANUM_PI_F)
    {
        angle_rad -= MECANUM_TWO_PI_F;
    }

    while (angle_rad < -MECANUM_PI_F)
    {
        angle_rad += MECANUM_TWO_PI_F;
    }
    return angle_rad;
}

static void attitude_yaw_update(float yaw_rad)
{
    if (attitude_yaw_valid == 0U)
    {
        attitude_yaw_rad = yaw_rad;
        attitude_last_yaw_rad = yaw_rad;
        attitude_yaw_valid = 1U;
        return;
    }

    attitude_yaw_rad += angle_wrap_rad(yaw_rad - attitude_last_yaw_rad);
    attitude_last_yaw_rad = yaw_rad;
}

static void mecanum_send_odom_zero(void)
{
    uint8_t frame[6] = {0xA5U, 0x5AU, 0xC3U, 0x00U, 0U, 0U};
    uint16_t crc = crc16(frame, 4U);
    frame[4] = (uint8_t)crc;
    frame[5] = (uint8_t)(crc >> 8);
    (void)HAL_UART_Transmit(&huart7, frame, sizeof(frame), 20U);
}

static void mecanum_position_reset(void)
{
    position_integral[0] = 0.0f;
    position_integral[1] = 0.0f;
    mecanum_path_ctx.position_last_tick = 0U;
}

static float mecanum_position_pid(float error, float feedback_speed_mps,
                                  uint8_t axis, float dt_s)
{
    float integral = clampf(position_integral[axis] + error * dt_s,
                            -MECANUM_POSITION_INTEGRAL_LIMIT,
                            MECANUM_POSITION_INTEGRAL_LIMIT);
    float unsaturated = MECANUM_POSITION_KP * error +
                        MECANUM_POSITION_KI * integral +
                        MECANUM_POSITION_KD * -feedback_speed_mps;
    float output = clampf(unsaturated,
                          -MECANUM_POSITION_MAX_SPEED_MPS,
                          MECANUM_POSITION_MAX_SPEED_MPS);

    /* ????????????????????????????? */
    if (output == unsaturated ||
        (output >= MECANUM_POSITION_MAX_SPEED_MPS && error < 0.0f) ||
        (output <= -MECANUM_POSITION_MAX_SPEED_MPS && error > 0.0f))
    {
        position_integral[axis] = integral;
    }

    return output;
}

static void mecanum_path_set_target(const mecanum_path_target_t *target, float dt_s)
{
    float yaw_rad = mecanum_ctx.odometer_yaw_deg * MECANUM_DEG_TO_RAD;
    float error_x_m = (target->x_mm - mecanum_ctx.odometer_x_mm) * MECANUM_MM_TO_M;
    float error_y_m = (target->y_mm - mecanum_ctx.odometer_y_mm) * MECANUM_MM_TO_M;
    float cos_yaw = cosf(yaw_rad);
    float sin_yaw = sinf(yaw_rad);
    float vx_world_mps = mecanum_position_pid(error_x_m,
                                               mecanum_ctx.odometer_vx_world_mps,
                                               0U, dt_s);
    float vy_world_mps = mecanum_position_pid(error_y_m,
                                               mecanum_ctx.odometer_vy_world_mps,
                                               1U, dt_s);
    float vx_body_mps = vx_world_mps * cos_yaw + vy_world_mps * sin_yaw;
    float vy_body_mps = -vx_world_mps * sin_yaw + vy_world_mps * cos_yaw;
    float body_speed_mps = sqrtf(vx_body_mps * vx_body_mps +
                                  vy_body_mps * vy_body_mps);

    /* 平移指令按整体比例限幅，保持麦克纳姆逆解前的运动方向。 */
    if (body_speed_mps > MECANUM_POSITION_MAX_SPEED_MPS)
    {
        float scale = MECANUM_POSITION_MAX_SPEED_MPS / body_speed_mps;
        vx_body_mps *= scale;
        vy_body_mps *= scale;
    }

    mecanum_set_target(vx_body_mps, vy_body_mps, 0.0f);
}

static uint8_t mecanum_path_target_reached(const mecanum_path_target_t *target)
{
    float dx_m = (target->x_mm - mecanum_ctx.odometer_x_mm) * MECANUM_MM_TO_M;
    float dy_m = (target->y_mm - mecanum_ctx.odometer_y_mm) * MECANUM_MM_TO_M;
    float yaw_rad = mecanum_ctx.odometer_yaw_deg * MECANUM_DEG_TO_RAD;
    float target_yaw_rad = target->yaw_deg * MECANUM_DEG_TO_RAD;
    float position_tolerance_m = (target->transition != 0U) ?
                                 MECANUM_TRANSITION_POSITION_TOLERANCE_M :
                                 MECANUM_POSITION_TOLERANCE_M;
    float yaw_tolerance_rad = (target->transition != 0U) ?
                              MECANUM_TRANSITION_YAW_TOLERANCE_RAD :
                              MECANUM_POSITION_YAW_TOLERANCE_RAD;

    return (uint8_t)(sqrtf(dx_m * dx_m + dy_m * dy_m) <= position_tolerance_m &&
                     fabsf(angle_wrap_rad(target_yaw_rad - yaw_rad)) <= yaw_tolerance_rad);
}

static float mecanum_path_speed_mps(void)
{
    return sqrtf(mecanum_ctx.odometer_vx_world_mps *
                 mecanum_ctx.odometer_vx_world_mps +
                 mecanum_ctx.odometer_vy_world_mps *
                 mecanum_ctx.odometer_vy_world_mps);
}

static void mecanum_path_update_yaw_target(const mecanum_path_target_t *target)
{
    float dx_m = (target->x_mm - mecanum_ctx.odometer_x_mm) * MECANUM_MM_TO_M;
    float dy_m = (target->y_mm - mecanum_ctx.odometer_y_mm) * MECANUM_MM_TO_M;
    float distance_m = sqrtf(dx_m * dx_m + dy_m * dy_m);

    if (distance_m <= MECANUM_PATH_TURN_START_DISTANCE_M)
    {
        mecanum_set_yaw_target_rad(target->yaw_deg * MECANUM_DEG_TO_RAD);
    }
    else
    {
        mecanum_set_yaw_target_rad(mecanum_path_ctx.cruise_yaw_rad);
    }
}

static void mecanum_path_next_target(void)
{
    mecanum_path_ctx.cruise_yaw_rad =
        mecanum_path_targets[mecanum_path_ctx.target_index].yaw_deg * MECANUM_DEG_TO_RAD;
    mecanum_path_ctx.target_index++;
    if (mecanum_path_ctx.target_index >=
        (uint8_t)(sizeof(mecanum_path_targets) / sizeof(mecanum_path_targets[0])))
    {
        mecanum_set_output_enabled(0U);
        mecanum_path_ctx.step = MECANUM_PATH_FINISHED;
        return;
    }

    mecanum_position_reset();
    mecanum_path_ctx.step = MECANUM_PATH_TO_TARGET;
}

/** @brief 执行路径上电初始化和里程计清零等待步骤。 */
static void mecanum_path_step_wait(uint32_t now)
{
    if (mecanum_path_ctx.odom_reset_sent == 0U)
    {
        if (now - mecanum_path_ctx.step_start_tick < MECANUM_PATH_ODOM_INIT_WAIT_MS)
        {
            return;
        }

        mecanum_send_odom_zero();
        mecanum_path_ctx.odom_reset_sent = 1U;
        mecanum_path_ctx.odom_reset_tick = now;
        mecanum_ctx.odometer_valid = 0U;
        odometer_origin_valid = 0U;
        attitude_yaw_valid = 0U;
        return;
    }

    if (now - mecanum_path_ctx.odom_reset_tick < MECANUM_PATH_ODOM_SETTLE_WAIT_MS ||
        mecanum_ctx.odometer_valid == 0U)
    {
        return;
    }

    ws2812_set_odom_wait(0U);
    mecanum_set_attitude_loop_enabled(1U);
    mecanum_set_output_enabled(1U);
    /* 首段先保持清零后首帧姿态，避免首个速度阶跃触发姿态突变。 */
    mecanum_path_ctx.cruise_yaw_rad =
        mecanum_ctx.odometer_yaw_deg * MECANUM_DEG_TO_RAD;
    mecanum_set_yaw_target_rad(mecanum_path_ctx.cruise_yaw_rad);
    mecanum_position_reset();
    mecanum_path_ctx.step = MECANUM_PATH_TO_TARGET;
}

/** @brief 执行当前路径点的位置、姿态和到点状态判断。 */
static void mecanum_path_step_target(uint32_t now)
{
    const mecanum_path_target_t *target =
        &mecanum_path_targets[mecanum_path_ctx.target_index];
    float dt_s = (mecanum_path_ctx.position_last_tick == 0U) ? ROBOT_TASK_PERIOD_S :
                 (float)(now - mecanum_path_ctx.position_last_tick) * MECANUM_MS_TO_S;
    mecanum_path_ctx.position_last_tick = now;
    if (dt_s <= 0.0f || dt_s > 0.1f)
    {
        dt_s = ROBOT_TASK_PERIOD_S;
    }

    mecanum_path_update_yaw_target(target);
    if (mecanum_path_target_reached(target) == 0U)
    {
        mecanum_path_set_target(target, dt_s);
        return;
    }

    position_integral[0] = 0.0f;
    position_integral[1] = 0.0f;

    uint8_t is_final_target =
        (uint8_t)(mecanum_path_ctx.target_index ==
                  (uint8_t)(sizeof(mecanum_path_targets) /
                            sizeof(mecanum_path_targets[0]) - 1U));
    if (is_final_target != 0U)
    {
        if (mecanum_path_speed_mps() > MECANUM_POSITION_STOP_SPEED_MPS)
        {
            mecanum_path_set_target(target, dt_s);
            return;
        }

        mecanum_set_output_enabled(0U);
        mecanum_path_ctx.step = MECANUM_PATH_FINISHED;
        return;
    }

    if (target->hold != 0U)
    {
        if (mecanum_path_speed_mps() > MECANUM_POSITION_STOP_SPEED_MPS)
        {
            mecanum_path_set_target(target, dt_s);
            return;
        }

        mecanum_set_target(0.0f, 0.0f, 0.0f);
        mecanum_path_ctx.step = MECANUM_PATH_HOLD;
        mecanum_path_ctx.step_start_tick = now;
        return;
    }

    /* 过渡点达到过渡容差后直接进入下一步骤。 */
    mecanum_path_next_target();
}

/** @brief 执行停留点计时步骤。 */
static void mecanum_path_step_hold(uint32_t now)
{
    if (now - mecanum_path_ctx.step_start_tick >= MECANUM_PATH_HOLD_TIME_MS)
    {
        mecanum_path_next_target();
    }
}

void mecanum_init(void)
{
    /* 初始化控制状态，并使能四个 EMM 电机驱动器。 */
    memset(&mecanum_ctx, 0, sizeof(mecanum_ctx));
    attitude_integral = 0.0f;
    attitude_yaw_rad = 0.0f;
    attitude_last_yaw_rad = 0.0f;
    attitude_yaw_valid = 0U;
    odometer_origin_x_mm = 0.0f;
    odometer_origin_y_mm = 0.0f;
    odometer_origin_yaw_rad = 0.0f;
    odometer_origin_valid = 0U;
    mecanum_ctx.last_odometer_tick = HAL_GetTick();
    for (uint8_t id = 1U; id <= MECANUM_WHEEL_COUNT; id++)
    {
        Emm_V5_En_Control(id, true, false);
    }
}

void mecanum_set_target(float vx_mps, float vy_mps, float wz_rad_s)
{
    mecanum_ctx.target_vx_mps = vx_mps;
    mecanum_ctx.target_vy_mps = vy_mps;
    mecanum_ctx.target_wz_rad_s = wz_rad_s;
}

void mecanum_set_yaw_target_rad(float yaw_rad)
{
    float target_change_rad = angle_wrap_rad(yaw_rad -
                                              angle_wrap_rad(mecanum_ctx.target_yaw_rad));

    if (fabsf(target_change_rad) > 0.001f)
    {
        attitude_integral = 0.0f;
        mecanum_ctx.target_yaw_rad += target_change_rad;
    }
}

void mecanum_set_attitude_loop_enabled(uint8_t enabled)
{
    if (enabled != mecanum_ctx.attitude_loop_enabled)
    {
        attitude_integral = 0.0f;
    }
    mecanum_ctx.attitude_loop_enabled = enabled;
}

void mecanum_set_output_enabled(uint8_t enabled)
{
    mecanum_ctx.output_enabled = enabled;
    if (enabled == 0U)
    {
        mecanum_set_target(0.0f, 0.0f, 0.0f);
    }
}

void mecanum_path_init(void)
{
    /* 路径状态机从等待里程计稳定开始，输出保持关闭。 */
    memset(&mecanum_path_ctx, 0, sizeof(mecanum_path_ctx));
    mecanum_path_ctx.step = MECANUM_PATH_WAIT;
    mecanum_path_ctx.step_start_tick = HAL_GetTick();
    mecanum_position_reset();
    ws2812_set_odom_wait(1U);
    mecanum_set_attitude_loop_enabled(0U);
    mecanum_set_output_enabled(0U);
}

void mecanum_path_update(void)
{
    /* 每个控制周期推进一次路径状态机，状态机只修改速度和姿态目标。 */
    uint32_t now = HAL_GetTick();

    switch (mecanum_path_ctx.step)
    {
    case MECANUM_PATH_WAIT:
        mecanum_path_step_wait(now);
        break;

    case MECANUM_PATH_TO_TARGET:
        mecanum_path_step_target(now);
        break;

    case MECANUM_PATH_HOLD:
        mecanum_path_step_hold(now);
        break;

    case MECANUM_PATH_FINISHED:
        break;

    default:
        mecanum_set_output_enabled(0U);
        mecanum_path_ctx.step = MECANUM_PATH_FINISHED;
        break;
    }
}

void mecanum_odometer_rx(const uint8_t *data, uint16_t len)
{
    /* 在 UART 接收回调中解析里程计帧，并将安装点数据换算到底盘中心坐标。 */
    if (data == 0 || len < MECANUM_ODOMETER_FRAME_LEN)
    {
        return;
    }
    for (uint16_t i = 0U; i <= len - MECANUM_ODOMETER_FRAME_LEN; i++)
    {
        if (data[i] != 0xA5U || data[i + 1U] != 0x5AU)
        {
            continue;
        }
        uint16_t rx = (uint16_t)data[i + 26U] | ((uint16_t)data[i + 27U] << 8);
        if (rx != crc16(&data[i], 26U))
        {
            continue;
        }
        float x = read_float(&data[i + 2U]);
        float y = read_float(&data[i + 6U]);
        float yaw = read_float(&data[i + 10U]);
        float gyro_dps = read_float(&data[i + 14U]);
        float body_vx = read_float(&data[i + 18U]) * MECANUM_MM_TO_M;
        float body_vy = read_float(&data[i + 22U]) * MECANUM_MM_TO_M;
        float yaw_rad = yaw * MECANUM_DEG_TO_RAD;
        attitude_yaw_update(yaw_rad);
        float c = cosf(yaw_rad);
        float s = sinf(yaw_rad);
        float odometer_x_mm = x;
        float odometer_y_mm = y;

        if (odometer_origin_valid == 0U)
        {
            odometer_origin_yaw_rad = yaw_rad;
        }

        /* XY 清零不改变里程计偏航角，偏置旋转必须使用清零后的相对航向。 */
        float offset_yaw_rad = angle_wrap_rad(yaw_rad - odometer_origin_yaw_rad);
        float offset_c = cosf(offset_yaw_rad);
        float offset_s = sinf(offset_yaw_rad);

        /* 里程计安装点坐标换算到底盘中心坐标。 */
        float center_x_mm = odometer_x_mm -
                            (offset_c * MECANUM_ODOMETER_OFFSET_X_MM -
                             offset_s * MECANUM_ODOMETER_OFFSET_Y_MM);
        float center_y_mm = odometer_y_mm -
                            (offset_s * MECANUM_ODOMETER_OFFSET_X_MM +
                             offset_c * MECANUM_ODOMETER_OFFSET_Y_MM);
        if (odometer_origin_valid == 0U)
        {
            odometer_origin_x_mm = center_x_mm;
            odometer_origin_y_mm = center_y_mm;
            odometer_origin_valid = 1U;
        }
        mecanum_ctx.odometer_x_mm = center_x_mm - odometer_origin_x_mm;
        mecanum_ctx.odometer_y_mm = center_y_mm - odometer_origin_y_mm;
        mecanum_ctx.odometer_yaw_deg = yaw;
        mecanum_ctx.odometer_gyro_dps = gyro_dps;
        mecanum_ctx.odometer_vx_world_mps = body_vx * c - body_vy * s;
        mecanum_ctx.odometer_vy_world_mps = body_vx * s + body_vy * c;
        mecanum_ctx.odometer_vx_body_mps = body_vx;
        mecanum_ctx.odometer_vy_body_mps = body_vy;
        mecanum_ctx.last_odometer_tick = HAL_GetTick();
        mecanum_ctx.odometer_valid = 1U;
        return;
    }
}

void mecanum_on_zdt_can_frame(uint16_t can_id, uint8_t *data, uint8_t len)
{
    (void)can_id;
    (void)data;
    (void)len;
}

void mecanum_update(float dt_s)
{
    /* 控制链：姿态误差修正 → 麦克纳姆轮逆解 → 单轮限速 → EMM 速度指令。 */
    if (dt_s <= 0.0f)
    {
        dt_s = ROBOT_TASK_PERIOD_S;
    }
    static const uint8_t polarity[MECANUM_WHEEL_COUNT] = {
        MECANUM_WHEEL_POLARITY_1,
        MECANUM_WHEEL_POLARITY_2,
        MECANUM_WHEEL_POLARITY_3,
        MECANUM_WHEEL_POLARITY_4
    };
    float wz = mecanum_ctx.target_wz_rad_s;

    if (mecanum_ctx.attitude_loop_enabled != 0U)
    {
        float error = angle_wrap_rad(mecanum_ctx.target_yaw_rad - attitude_yaw_rad);
        float integral_candidate = attitude_integral;
        if (fabsf(error) < MECANUM_ATTITUDE_I_ENABLE_ERROR_RAD)
        {
            integral_candidate = clampf(attitude_integral + error * dt_s,
                                        -MECANUM_ATTITUDE_INTEGRAL_LIMIT,
                                        MECANUM_ATTITUDE_INTEGRAL_LIMIT);
        }
        else
        {
            attitude_integral = 0.0f;
            integral_candidate = 0.0f;
        }

        float attitude_unsaturated = MECANUM_ATTITUDE_KP * error +
                                     MECANUM_ATTITUDE_KI * integral_candidate +
                                     MECANUM_ATTITUDE_KD *
                                     (-mecanum_ctx.odometer_gyro_dps * MECANUM_DEG_TO_RAD);
        float attitude_wz = clampf(attitude_unsaturated,
                                   -MECANUM_ATTITUDE_MAX_WZ_RAD_S,
                                   MECANUM_ATTITUDE_MAX_WZ_RAD_S);
        if (fabsf(error) < MECANUM_ATTITUDE_I_ENABLE_ERROR_RAD &&
            (attitude_unsaturated == attitude_wz ||
             (attitude_wz >= MECANUM_ATTITUDE_MAX_WZ_RAD_S && error < 0.0f) ||
             (attitude_wz <= -MECANUM_ATTITUDE_MAX_WZ_RAD_S && error > 0.0f)))
        {
            attitude_integral = integral_candidate;
        }
        wz += attitude_wz;
    }

    float k = MECANUM_HALF_SUM_M;
		float vx_mps = mecanum_ctx.target_vx_mps;

		float translation_mps[MECANUM_WHEEL_COUNT] = {
				vx_mps - mecanum_ctx.target_vy_mps,   /* ID1 LF */
				vx_mps + mecanum_ctx.target_vy_mps,   /* ID2 LR */
				vx_mps - mecanum_ctx.target_vy_mps,   /* ID3 RR */
				vx_mps + mecanum_ctx.target_vy_mps    /* ID4 RF */
		};
		float rotation_mps[MECANUM_WHEEL_COUNT] = {
                -k * wz,   /* ID1 LF */
                -k * wz,   /* ID2 LR */
                 k * wz,   /* ID3 RR */
                 k * wz    /* ID4 RF */
        };
    float linear_to_rpm = 60.0f / (MECANUM_TWO_PI_F * MECANUM_WHEEL_RADIUS_M) *
                          MECANUM_EMM_SPEED_SCALE * MECANUM_EMM_SPEED_COMPENSATION;

    float wheel_rpm[MECANUM_WHEEL_COUNT];
    float wheel_scale = 1.0f;
    const float max_wheel_mps = MECANUM_MAX_RPM / linear_to_rpm;

    for (uint8_t i = 0U; i < MECANUM_WHEEL_COUNT; i++)
    {
        if (mecanum_ctx.output_enabled == 0U)
        {
            translation_mps[i] = 0.0f;
            rotation_mps[i] = 0.0f;
        }
        if (translation_mps[i] > 0.0f)
        {
            float scale = (max_wheel_mps - rotation_mps[i]) / translation_mps[i];
            if (scale < wheel_scale)
            {
                wheel_scale = scale;
            }
        }
        else if (translation_mps[i] < 0.0f)
        {
            float scale = (-max_wheel_mps - rotation_mps[i]) / translation_mps[i];
            if (scale < wheel_scale)
            {
                wheel_scale = scale;
            }
        }
    }
    wheel_scale = clampf(wheel_scale, 0.0f, 1.0f);

    for (uint8_t i = 0U; i < MECANUM_WHEEL_COUNT; i++)
    {
        float wheel_mps = translation_mps[i] * wheel_scale + rotation_mps[i];
        float rpm = wheel_mps * linear_to_rpm;
        uint16_t speed = (uint16_t)fabsf(rpm);
        uint8_t dir = (rpm < 0.0f) ? 1U : 0U;
        dir ^= polarity[i];
        mecanum_ctx.wheel[i].target_mps = wheel_mps;
        mecanum_ctx.wheel[i].speed_rpm = rpm;
        Emm_V5_Vel_Control((uint8_t)(i + 1U), dir, speed,
                           MECANUM_EMM_ACCEL, MECANUM_EMM_SN_F);
    }
}
