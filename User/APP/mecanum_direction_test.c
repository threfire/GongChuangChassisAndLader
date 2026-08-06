#include "mecanum_direction_test.h"
#include "mecanum_chassis.h"

#define TEST_LINEAR_SPEED_MPS 0.15f
#define TEST_ANGULAR_SPEED_RAD_S 0.50f
#define TEST_START_DELAY_MS 1500U
#define TEST_MOVE_TIME_MS 5000U
#define TEST_STOP_TIME_MS 2000U

mecanum_test_context_t mecanum_test_ctx;

static void mecanum_test_set_command(mecanum_test_step_e step)
{
    switch (step) {
        case MECANUM_TEST_FORWARD:
            mecanum_set_target(TEST_LINEAR_SPEED_MPS, 0.0f, 0.0f);
            break;
        case MECANUM_TEST_BACKWARD:
            mecanum_set_target(-TEST_LINEAR_SPEED_MPS, 0.0f, 0.0f);
            break;
        case MECANUM_TEST_RIGHT:
            mecanum_set_target(0.0f, TEST_LINEAR_SPEED_MPS, 0.0f);
            break;
        case MECANUM_TEST_LEFT:
            mecanum_set_target(0.0f, -TEST_LINEAR_SPEED_MPS, 0.0f);
            break;
        case MECANUM_TEST_ROTATE_POSITIVE:
            mecanum_set_target(0.0f, 0.0f, TEST_ANGULAR_SPEED_RAD_S);
            break;
        case MECANUM_TEST_ROTATE_NEGATIVE:
            mecanum_set_target(0.0f, 0.0f, -TEST_ANGULAR_SPEED_RAD_S);
            break;
        default:
            mecanum_set_target(0.0f, 0.0f, 0.0f);
            break;
    }
}

void mecanum_direction_test_init(void)
{
    mecanum_test_ctx.step = MECANUM_TEST_WAIT;
    mecanum_test_ctx.step_start_tick = HAL_GetTick();
    mecanum_test_ctx.running = MECANUM_DIRECTION_TEST_ENABLE;
    mecanum_set_target(0.0f, 0.0f, 0.0f);
}

void mecanum_direction_test_update(void)
{
    static uint8_t stopping;
    uint32_t elapsed;

    if (mecanum_test_ctx.running == 0U) return;
    elapsed = HAL_GetTick() - mecanum_test_ctx.step_start_tick;

    if (mecanum_test_ctx.step == MECANUM_TEST_WAIT) {
        if (elapsed < TEST_START_DELAY_MS) return;
        mecanum_test_ctx.step = MECANUM_TEST_FORWARD;
        mecanum_test_ctx.step_start_tick = HAL_GetTick();
        mecanum_test_set_command(mecanum_test_ctx.step);
        return;
    }

    if (stopping != 0U) {
        if (elapsed < TEST_STOP_TIME_MS) return;
        stopping = 0U;
        mecanum_test_ctx.step = (mecanum_test_step_e)(mecanum_test_ctx.step + 1);
        mecanum_test_ctx.step_start_tick = HAL_GetTick();
        if (mecanum_test_ctx.step == MECANUM_TEST_FINISHED) {
            mecanum_test_ctx.running = 0U;
        }
        mecanum_test_set_command(mecanum_test_ctx.step);
        return;
    }

    if (elapsed >= TEST_MOVE_TIME_MS) {
        mecanum_set_target(0.0f, 0.0f, 0.0f);
        mecanum_test_ctx.step_start_tick = HAL_GetTick();
        stopping = 1U;
    }
}
