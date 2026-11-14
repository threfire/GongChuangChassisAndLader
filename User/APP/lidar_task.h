/**
 * @file lidar_task.h
 * @brief LD-D500（STL-19P）雷达数据接收与任务接口。
 */

#ifndef LIDAR_TASK_H
#define LIDAR_TASK_H

#include <stdbool.h>
#include <stdint.h>

#define LIDAR_POINT_PER_PACK 12U
#define LIDAR_FRAME_SIZE 47U

typedef struct __attribute__((packed))
{
    uint16_t distance_mm;
    uint8_t confidence;
} lidar_point_t;

typedef struct __attribute__((packed))
{
    uint8_t header;
    uint8_t ver_len;
    uint16_t speed_deg_s;
    uint16_t start_angle_deg_100;
    lidar_point_t point[LIDAR_POINT_PER_PACK];
    uint16_t end_angle_deg_100;
    uint16_t timestamp_ms;
    uint8_t crc8;
} lidar_frame_t;

extern lidar_frame_t lidar_latest_frame;
extern volatile uint32_t lidar_valid_frame_count;
extern volatile uint32_t lidar_invalid_frame_count;
extern volatile uint32_t lidar_slam_drop_frame_count;

void LidarTask(void const *argument);
void lidar_rx_feed(const uint8_t *data, uint16_t size);
bool lidar_get_latest_frame(lidar_frame_t *frame);
bool lidar_get_latest_raw_frame(uint8_t *frame, uint16_t size);

#endif /* LIDAR_TASK_H */
