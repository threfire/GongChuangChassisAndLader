#ifndef NAV_PATH_TEST_STUBS_H
#define NAV_PATH_TEST_STUBS_H

#include <stdint.h>

#define LIDAR_SLAM_H
#define LIDAR_SLAM_MAP_SIZE 200U
#define LIDAR_SLAM_MAP_RESOLUTION_MM 30U
#define LIDAR_SLAM_MAP_CELL_COUNT 40000U

typedef struct
{
    uint8_t cells[LIDAR_SLAM_MAP_CELL_COUNT];
    int32_t origin_x_mm;
    int32_t origin_y_mm;
} lidar_slam_map_t;

extern lidar_slam_map_t lidar_slam_map;

#endif
