#ifndef MECANUM_DIRECTION_TEST_H
#define MECANUM_DIRECTION_TEST_H

#include "main.h"

#define MECANUM_DIRECTION_TEST_ENABLE 1U

typedef enum {
    MECANUM_TEST_WAIT = 0,
    MECANUM_TEST_FORWARD,
    MECANUM_TEST_BACKWARD,
    MECANUM_TEST_RIGHT,
    MECANUM_TEST_LEFT,
    MECANUM_TEST_ROTATE_POSITIVE,
    MECANUM_TEST_ROTATE_NEGATIVE,
    MECANUM_TEST_FINISHED
} mecanum_test_step_e;

typedef struct {
    mecanum_test_step_e step;
    uint32_t step_start_tick;
    uint8_t running;
} mecanum_test_context_t;

extern mecanum_test_context_t mecanum_test_ctx;

void mecanum_direction_test_init(void);
void mecanum_direction_test_update(void);

#endif
