/**
 * @file lidar_slam.h
 * @brief LD-D500 三米局部占据栅格建图接口。
 */

#ifndef LIDAR_SLAM_H
#define LIDAR_SLAM_H

#include "lidar_task.h"
#include <stdint.h>

#define LIDAR_SLAM_MAP_RADIUS_MM 3000U
#define LIDAR_SLAM_MAP_RESOLUTION_MM 30U
#define LIDAR_SLAM_MAP_SIZE 200U
#define LIDAR_SLAM_MAP_CELL_COUNT (LIDAR_SLAM_MAP_SIZE * LIDAR_SLAM_MAP_SIZE)
#define LIDAR_SLAM_MOUNT_X_MM (-110.0f)
#define LIDAR_SLAM_MOUNT_Y_MM 0.0f
#define LIDAR_SLAM_MOUNT_YAW_DEG 0.0f
#define LIDAR_SLAM_FRONT_HALF_ANGLE_DEG 120.0f
#define LIDAR_SLAM_ALLOW_NO_ODOM 1U

typedef struct
{
    uint8_t cells[LIDAR_SLAM_MAP_CELL_COUNT];
    int32_t origin_x_mm;
    int32_t origin_y_mm;
    float pose_x_mm;
    float pose_y_mm;
    float pose_yaw_rad;
    uint32_t update_count;
} lidar_slam_map_t;

extern lidar_slam_map_t lidar_slam_map;

void lidar_slam_init(void);
void lidar_slam_update_frame(const lidar_frame_t *frame);
uint16_t lidar_slam_copy_map(uint8_t *dst, uint16_t offset, uint16_t size);
uint32_t lidar_slam_get_map_sequence(void);
uint8_t lidar_slam_pose_valid(void);
void lidar_slam_get_map_info(int32_t *origin_x_mm, int32_t *origin_y_mm,
                             float *pose_yaw_rad);
/** @brief 读取里程计车体位姿，坐标单位 mm，航向单位 rad。 */
void lidar_slam_get_navigation_pose(float *x_mm, float *y_mm, float *yaw_rad);
uint16_t lidar_slam_get_front_min_distance_mm(void);

#endif /* LIDAR_SLAM_H */
