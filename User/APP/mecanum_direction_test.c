#include "mecanum_direction_test.h"
#include "mecanum_chassis.h"
#include "Safewarning.h"
#include <math.h>

#define TEST_ODOM_INIT_WAIT_MS 11000U
#define TEST_SETTLE_TIME_MS 500U
#define TEST_POSITION_TOLERANCE_MM 3.0f
#define TEST_ANGLE_TOLERANCE_DEG 1.0f
#define TEST_LINEAR_LIMIT_MPS 0.15f
#define TEST_ANGULAR_LIMIT_RAD_S 0.40f
#define TEST_POSITION_KP 1.0f
#define TEST_POSITION_KI 0.0f
#define TEST_POSITION_KD 0.1f
#define TEST_ANGLE_KP 1.0f
#define TEST_ANGLE_KI 0.0f
#define TEST_ANGLE_KD 0.1f

mecanum_test_context_t mecanum_test_ctx;

static uint16_t test_crc16(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFFU;
    for (uint16_t i = 0U; i < length; i++)
    {
        crc ^= data[i];
        for (uint8_t bit = 0U; bit < 8U; bit++)
            crc = (crc & 1U) ? (uint16_t)((crc >> 1) ^ 0xA001U) : (uint16_t)(crc >> 1);
    }
    return crc;
}

static void test_send_odom_zero(void)
{
    uint8_t frame[6] = {0xA5U, 0x5AU, 0xC3U, 0x00U, 0U, 0U};
    uint16_t crc = test_crc16(frame, 4U);
    frame[4] = (uint8_t)crc;
    frame[5] = (uint8_t)(crc >> 8);
    (void)HAL_UART_Transmit(&huart7, frame, sizeof(frame), 20U);
}

static float clampf_test(float value, float limit)
{
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
}

static float angle_error_deg(float target, float current)
{
    float error = target - current;
    while (error > 180.0f) error -= 360.0f;
    while (error < -180.0f) error += 360.0f;
    return error;
}

static void test_pid_reset(void)
{
    mecanum_test_ctx.position_integral[0] = 0.0f;
    mecanum_test_ctx.position_integral[1] = 0.0f;
    mecanum_test_ctx.position_prev_error[0] = 0.0f;
    mecanum_test_ctx.position_prev_error[1] = 0.0f;
    mecanum_test_ctx.yaw_integral = 0.0f;
    mecanum_test_ctx.yaw_prev_error = 0.0f;
    mecanum_test_ctx.pid_tick = HAL_GetTick();
}

static float test_pid_calc(float error, float *integral, float *prev_error,
                           float kp, float ki, float kd)
{
    uint32_t now = HAL_GetTick();
    float dt = (float)(now - mecanum_test_ctx.pid_tick) * 0.001f;
    float derivative;

    if (dt <= 0.0f || dt > 0.1f) dt = 0.01f;
    *integral += error * dt;
    derivative = (error - *prev_error) / dt;
    *prev_error = error;
    return kp * error + ki * (*integral) + kd * derivative;
}

static void test_set_target(void)
{
    float yaw = mecanum_ctx.odometer_yaw_deg * 0.01745329252f;
    float dx = (mecanum_test_ctx.target_x_mm - mecanum_ctx.odometer_x_mm) * 0.001f;
    float dy = (mecanum_test_ctx.target_y_mm - mecanum_ctx.odometer_y_mm) * 0.001f;
    float forward = dx * cosf(yaw) + dy * sinf(yaw);
    float right = dx * sinf(yaw) - dy * cosf(yaw);
    float yaw_error = angle_error_deg(mecanum_test_ctx.target_yaw_deg,
                                      mecanum_ctx.odometer_yaw_deg) * 0.01745329252f;
    float forward_cmd = test_pid_calc(forward, &mecanum_test_ctx.position_integral[0],
                                      &mecanum_test_ctx.position_prev_error[0],
                                      TEST_POSITION_KP, TEST_POSITION_KI, TEST_POSITION_KD);
    float right_cmd = test_pid_calc(right, &mecanum_test_ctx.position_integral[1],
                                    &mecanum_test_ctx.position_prev_error[1],
                                    TEST_POSITION_KP, TEST_POSITION_KI, TEST_POSITION_KD);
    float yaw_cmd = test_pid_calc(yaw_error, &mecanum_test_ctx.yaw_integral,
                                  &mecanum_test_ctx.yaw_prev_error,
                                  TEST_ANGLE_KP, TEST_ANGLE_KI, TEST_ANGLE_KD);
    mecanum_test_ctx.pid_tick = HAL_GetTick();

    if (mecanum_test_ctx.step == MECANUM_TEST_FORWARD)
    {
        mecanum_set_target(clampf_test(forward_cmd, TEST_LINEAR_LIMIT_MPS),
                           clampf_test(right_cmd, TEST_LINEAR_LIMIT_MPS), 0.0f);
    }
    else
    {
        mecanum_set_target(0.0f, 0.0f,
                           clampf_test(yaw_cmd, TEST_ANGULAR_LIMIT_RAD_S));
    }
}

static uint8_t test_reached(void)
{
    float dx = mecanum_test_ctx.target_x_mm - mecanum_ctx.odometer_x_mm;
    float dy = mecanum_test_ctx.target_y_mm - mecanum_ctx.odometer_y_mm;
    float yaw_error = angle_error_deg(mecanum_test_ctx.target_yaw_deg,
                                      mecanum_ctx.odometer_yaw_deg);

    if (mecanum_test_ctx.step == MECANUM_TEST_FORWARD)
        return (fabsf(dx) <= TEST_POSITION_TOLERANCE_MM && fabsf(dy) <= TEST_POSITION_TOLERANCE_MM);
    return fabsf(yaw_error) <= TEST_ANGLE_TOLERANCE_DEG;
}

static void test_next_step(void)
{
    mecanum_test_ctx.step = (mecanum_test_step_e)(mecanum_test_ctx.step + 1U);
    switch (mecanum_test_ctx.step)
    {
        case MECANUM_TEST_FORWARD:
            mecanum_test_ctx.target_x_mm = mecanum_test_ctx.origin_x_mm - 500.0f;
            mecanum_test_ctx.target_y_mm = mecanum_test_ctx.origin_y_mm;
            break;
        case MECANUM_TEST_ROTATE_NEGATIVE:
            mecanum_test_ctx.target_yaw_deg = -180.0f;
            break;
        default:
            mecanum_test_ctx.running = 0U;
            break;
    }
}

void mecanum_direction_test_init(void)
{
    mecanum_test_ctx.step = MECANUM_TEST_WAIT;
    mecanum_test_ctx.step_start_tick = HAL_GetTick();
    mecanum_test_ctx.running = MECANUM_DIRECTION_TEST_ENABLE;
    mecanum_test_ctx.origin_captured = 0U;
    mecanum_test_ctx.odom_reset_sent = 0U;
    test_pid_reset();
    ws2812_set_odom_wait(1U);
    mecanum_set_target(0.0f, 0.0f, 0.0f);
}

void mecanum_direction_test_update(void)
{
    uint32_t elapsed;

    if (mecanum_test_ctx.running == 0U) return;
    elapsed = HAL_GetTick() - mecanum_test_ctx.step_start_tick;
    if (mecanum_test_ctx.step == MECANUM_TEST_WAIT)
    {
        if (mecanum_test_ctx.odom_reset_sent == 0U)
        {
            if (elapsed < TEST_ODOM_INIT_WAIT_MS) return;
            test_send_odom_zero();
            mecanum_test_ctx.odom_reset_sent = 1U;
            mecanum_ctx.odometer_valid = 0U;
            mecanum_test_ctx.step_start_tick = HAL_GetTick();
            return;
        }
        if (mecanum_ctx.odometer_valid == 0U) return;
        mecanum_test_ctx.origin_x_mm = mecanum_ctx.odometer_x_mm;
        mecanum_test_ctx.origin_y_mm = mecanum_ctx.odometer_y_mm;
        mecanum_test_ctx.origin_yaw_deg = mecanum_ctx.odometer_yaw_deg;
        mecanum_test_ctx.origin_captured = 1U;
        test_next_step();
        test_pid_reset();
        mecanum_test_ctx.step_start_tick = HAL_GetTick();
        ws2812_set_odom_wait(0U);
        test_set_target();
        return;
    }

    if (test_reached())
    {
        mecanum_set_target(0.0f, 0.0f, 0.0f);
        if (elapsed < TEST_SETTLE_TIME_MS) return;
        test_next_step();
        test_pid_reset();
        mecanum_test_ctx.step_start_tick = HAL_GetTick();
    }
    test_set_target();
}
