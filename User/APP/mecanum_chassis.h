#ifndef MECANUM_CHASSIS_H
#define MECANUM_CHASSIS_H

#include "main.h"

#define ROBOT_TASK_PERIOD_MS 10U
#define ROBOT_TASK_PERIOD_S 0.01f

void mecanum_init(void);
/* 车体系：vx 向前、vy 向右、wz 与里程计 yaw 正方向一致。 */
void mecanum_set_target(float vx_mps, float vy_mps, float wz_rad_s);
void mecanum_update(float dt_s);
void mecanum_odometer_rx(const uint8_t *data, uint16_t len);
void mecanum_on_zdt_position(uint8_t id, float position_deg);
void mecanum_on_zdt_can_frame(uint16_t can_id, uint8_t *data, uint8_t len);

#endif
