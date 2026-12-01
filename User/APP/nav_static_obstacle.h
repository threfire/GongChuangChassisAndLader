/**
 * @file nav_static_obstacle.h
 * @brief 上电静止左前区域障碍物聚类接口。
 */
#ifndef NAV_STATIC_OBSTACLE_H
#define NAV_STATIC_OBSTACLE_H

#include "lidar_task.h"
#include <stdint.h>

#define NAV_STATIC_OBSTACLE_MAX_COUNT 16U

/* 0：左前，1：右前，2：左后，3：右后。 */
#define NAV_STATIC_OBSTACLE_DIRECTION 0U

#if NAV_STATIC_OBSTACLE_DIRECTION > 3U
#error "NAV_STATIC_OBSTACLE_DIRECTION must be 0, 1, 2 or 3"
#endif

typedef struct
{
    int32_t x_mm;
    int32_t y_mm;
    uint16_t point_count;
} nav_static_obstacle_t;

typedef struct
{
    int32_t x_mm;
    int32_t y_mm;
} nav_static_point_t;

extern nav_static_obstacle_t nav_static_obstacles[NAV_STATIC_OBSTACLE_MAX_COUNT];
extern uint8_t nav_static_obstacle_count;

void nav_static_obstacle_init(void);
void nav_static_obstacle_update_frame(const lidar_frame_t *frame);
uint8_t nav_static_obstacle_ready(void);
uint8_t nav_static_obstacle_copy(nav_static_obstacle_t *obstacles, uint8_t max_count);
uint16_t nav_static_obstacle_cloud_count(void);
uint16_t nav_static_obstacle_copy_cloud(nav_static_point_t *points,
                                        uint16_t offset, uint16_t max_count);

#endif /* NAV_STATIC_OBSTACLE_H */
