#include "mecanum_direction_test.h"
#include "mecanum_chassis.h"
#include "Safewarning.h"

#define TEST_ODOM_INIT_WAIT_MS 11000U
#define TEST_MOVE_TIME_MS 5000U
#define TEST_FORWARD_SPEED_MPS 0.3f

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

void mecanum_direction_test_init(void)
{
    mecanum_test_ctx.step = MECANUM_TEST_WAIT;
    mecanum_test_ctx.step_start_tick = HAL_GetTick();
    mecanum_test_ctx.odom_reset_sent = 0U;
    mecanum_test_ctx.running = MECANUM_DIRECTION_TEST_ENABLE;
    ws2812_set_odom_wait(1U);
    mecanum_set_output_enabled(0U);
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
            return;
        }
        if (mecanum_ctx.odometer_valid == 0U) return;
        mecanum_test_ctx.step = MECANUM_TEST_FORWARD;
        mecanum_test_ctx.step_start_tick = HAL_GetTick();
        ws2812_set_odom_wait(0U);
        mecanum_set_output_enabled(1U);
        mecanum_set_target(TEST_FORWARD_SPEED_MPS, 0.0f, 0.0f);
        return;
    }

    if (elapsed >= TEST_MOVE_TIME_MS)
    {
        mecanum_set_output_enabled(0U);
        mecanum_test_ctx.step = MECANUM_TEST_FINISHED;
        mecanum_test_ctx.running = 0U;
    }
}
