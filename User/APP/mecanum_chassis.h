#ifndef MECANUM_CHASSIS_H
#define MECANUM_CHASSIS_H

#include "main.h"

#define ROBOT_TASK_PERIOD_MS 10U
#define ROBOT_TASK_PERIOD_S 0.01f

#define MECANUM_WHEEL_COUNT 4U

typedef struct {
    float target_mps;
    float integral;
    float prev_error_rpm;
    float speed_rpm;
    float position_deg;
    float prev_position_deg;
} mecanum_wheel_state_t;

typedef struct {
    mecanum_wheel_state_t wheel[MECANUM_WHEEL_COUNT];
    float target_vx_mps;
    float target_vy_mps;
    float target_wz_rad_s;
    float odometer_x_mm;
    float odometer_y_mm;
    float odometer_yaw_deg;
    float odometer_gyro_dps;
    float odometer_vx_world_mps;
    float odometer_vy_world_mps;
    float odometer_vx_body_mps;
    float odometer_vy_body_mps;
    float last_velocity[3];
    float acceleration[3];
    uint32_t last_odometer_tick;
    uint8_t odometer_valid;
    uint8_t feedback_initialized;
    uint8_t output_enabled;
    uint8_t direct_test_enabled;
} mecanum_context_t;

typedef struct {
    float target[3];
    float feedback[3];
    float error[3];
    float integral[3];
    float prev_error[3];
    float output_ma[3];
    float wheel_output_ma[MECANUM_WHEEL_COUNT];
} mecanum_velocity_pid_context_t;

extern mecanum_context_t mecanum_ctx;
extern mecanum_velocity_pid_context_t mecanum_velocity_pid_ctx;

void mecanum_init(void);
/* 车体系：vx 向前、vy 向右、wz 与里程计 yaw 正方向一致。 */
void mecanum_set_target(float vx_mps, float vy_mps, float wz_rad_s);
void mecanum_set_output_enabled(uint8_t enabled);
void mecanum_motor_torque_test(uint8_t id, uint8_t sign, uint16_t torque_ma);
void mecanum_set_direct_test_enabled(uint8_t enabled);
void mecanum_body_torque_test(float x_ma, float y_ma);
void mecanum_update(float dt_s);
void mecanum_odometer_rx(const uint8_t *data, uint16_t len);
void mecanum_on_zdt_position(uint8_t id, float position_deg);
void mecanum_on_zdt_can_frame(uint16_t can_id, uint8_t *data, uint8_t len);

#endif
