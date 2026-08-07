#ifndef MECANUM_DIRECTION_TEST_H
#define MECANUM_DIRECTION_TEST_H

#include "main.h"

/* 前后左右方向测试参数 */
#define MECANUM_DIRECTION_TEST_ENABLE 0U /* 方向测试使能，1 表示执行前后左右测试。 */
#define MECANUM_DIRECTION_TEST_ODOM_WAIT_MS 11000U /* 测试前里程计稳定等待时间，单位 ms。 */
#define MECANUM_DIRECTION_TEST_MOVE_TIME_MS 2000U /* 单方向匀速运动时间，单位 ms。 */
#define MECANUM_DIRECTION_TEST_STOP_TIME_MS 2000U /* 相邻方向之间的静止时间，单位 ms。 */
#define MECANUM_DIRECTION_TEST_SPEED_MPS 0.10f /* 方向测试车体速度，单位 m/s。 */

typedef enum
{
    MECANUM_TEST_WAIT = 0,
    MECANUM_TEST_FORWARD,
    MECANUM_TEST_BACKWARD,
    MECANUM_TEST_LEFT,
    MECANUM_TEST_RIGHT,
    MECANUM_TEST_FINISHED
} mecanum_test_step_e;

typedef struct
{
    mecanum_test_step_e step;
    uint32_t step_start_tick;
    uint8_t odom_reset_sent;
    uint8_t running;
} mecanum_test_context_t;
extern mecanum_test_context_t mecanum_test_ctx;

void mecanum_direction_test_init(void);
void mecanum_direction_test_update(void);
#endif /* MECANUM_DIRECTION_TEST_H */
