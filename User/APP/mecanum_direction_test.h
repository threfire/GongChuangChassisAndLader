#ifndef MECANUM_DIRECTION_TEST_H
#define MECANUM_DIRECTION_TEST_H

#include "main.h"

#define MECANUM_DIRECTION_TEST_ENABLE 1U

typedef enum
{
    MECANUM_TEST_WAIT = 0,
    MECANUM_TEST_FORWARD,
    MECANUM_TEST_ROTATE_NEGATIVE,
    MECANUM_TEST_FINISHED
} mecanum_test_step_e;

typedef struct
{
    mecanum_test_step_e step;
    uint32_t step_start_tick;
    float origin_x_mm;
    float origin_y_mm;
    float origin_yaw_deg;
    float target_x_mm;
    float target_y_mm;
    float target_yaw_deg;
    float position_integral[2];
    float position_prev_error[2];
    float yaw_integral;
    float yaw_prev_error;
    uint32_t pid_tick;
    uint8_t origin_captured;
    uint8_t odom_reset_sent;
    uint8_t running;
} mecanum_test_context_t;

extern mecanum_test_context_t mecanum_test_ctx;

void mecanum_direction_test_init(void);
void mecanum_direction_test_update(void);

#endif
