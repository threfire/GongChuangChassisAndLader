/**
 * @file lidar_task.c
 * @brief LD-D500（STL-19P）雷达协议解析。
 */

#include "lidar_task.h"

#include "main.h"
#include "cmsis_os.h"
#include "lidar_slam.h"
#include "lidar_usb.h"
#include "nav_mppi.h"
#include "nav_static_obstacle.h"
#include <string.h>

#define LIDAR_HEADER 0x54U
#define LIDAR_VER_LEN 0x2CU
volatile uint32_t lidar_valid_frame_count;
volatile uint32_t lidar_invalid_frame_count;
volatile uint32_t lidar_slam_drop_frame_count;

static uint8_t lidar_frame_buffer[LIDAR_FRAME_SIZE];
static uint8_t lidar_frame_index;
static uint8_t lidar_crc;
lidar_frame_t lidar_latest_frame;
static uint8_t lidar_latest_raw_frame[LIDAR_FRAME_SIZE];
static lidar_frame_t lidar_slam_queue[64];
static volatile uint16_t lidar_slam_queue_head;
static volatile uint16_t lidar_slam_queue_tail;

static uint8_t lidar_crc8_update(uint8_t crc, uint8_t data)
{
    uint8_t i;

    crc ^= data;
    for (i = 0U; i < 8U; i++)
    {
        crc = (crc & 0x80U) != 0U ? (uint8_t)((crc << 1U) ^ 0x4DU) : (uint8_t)(crc << 1U);
    }
    return crc;
}

static uint16_t lidar_u16_le(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8U);
}

static void lidar_publish_frame(void)
{
    uint8_t i;
    uint16_t head = lidar_slam_queue_head;

    memcpy(lidar_latest_raw_frame, lidar_frame_buffer, LIDAR_FRAME_SIZE);
    lidar_latest_frame.header = lidar_frame_buffer[0];
    lidar_latest_frame.ver_len = lidar_frame_buffer[1];
    lidar_latest_frame.speed_deg_s = lidar_u16_le(&lidar_frame_buffer[2]);
    lidar_latest_frame.start_angle_deg_100 = lidar_u16_le(&lidar_frame_buffer[4]);
    for (i = 0U; i < LIDAR_POINT_PER_PACK; i++)
    {
        lidar_latest_frame.point[i].distance_mm = lidar_u16_le(&lidar_frame_buffer[6U + 3U * i]);
        lidar_latest_frame.point[i].confidence = lidar_frame_buffer[8U + 3U * i];
    }
    lidar_latest_frame.end_angle_deg_100 = lidar_u16_le(&lidar_frame_buffer[42]);
    lidar_latest_frame.timestamp_ms = lidar_u16_le(&lidar_frame_buffer[44]);
    lidar_latest_frame.crc8 = lidar_frame_buffer[46];
    if ((uint16_t)(head - lidar_slam_queue_tail) < 64U)
    {
        memcpy(&lidar_slam_queue[head % 64U], &lidar_latest_frame, sizeof(lidar_frame_t));
        __DMB();
        lidar_slam_queue_head = (uint16_t)(head + 1U);
    }
    else
    {
        lidar_slam_drop_frame_count++;
    }
    lidar_valid_frame_count++;
}

void lidar_rx_feed(const uint8_t *data, uint16_t size)
{
    uint16_t i;
    uint8_t byte;

    if (data == NULL)
    {
        return;
    }

    for (i = 0U; i < size; i++)
    {
        byte = data[i];
        if (lidar_frame_index == 0U)
        {
            if (byte == LIDAR_HEADER)
            {
                lidar_frame_buffer[0] = byte;
                lidar_frame_index = 1U;
                lidar_crc = lidar_crc8_update(0U, byte);
            }
            continue;
        }

        if (lidar_frame_index == 1U)
        {
            if (byte != LIDAR_VER_LEN)
            {
                lidar_frame_index = 0U;
                lidar_crc = 0U;
                if (byte == LIDAR_HEADER)
                {
                    lidar_frame_buffer[0] = byte;
                    lidar_frame_index = 1U;
                    lidar_crc = lidar_crc8_update(0U, byte);
                }
                continue;
            }
        }

        lidar_frame_buffer[lidar_frame_index] = byte;
        if (lidar_frame_index < (LIDAR_FRAME_SIZE - 1U))
        {
            lidar_crc = lidar_crc8_update(lidar_crc, byte);
            lidar_frame_index++;
            continue;
        }

        if (byte == lidar_crc)
        {
            lidar_publish_frame();
        }
        else
        {
            lidar_invalid_frame_count++;
        }
        lidar_frame_index = 0U;
        lidar_crc = 0U;
    }
}

bool lidar_get_latest_frame(lidar_frame_t *frame)
{
    if (frame == NULL || lidar_valid_frame_count == 0U)
    {
        return false;
    }

    memcpy(frame, &lidar_latest_frame, sizeof(*frame));
    return true;
}

bool lidar_get_latest_raw_frame(uint8_t *frame, uint16_t size)
{
    if (frame == NULL || size < LIDAR_FRAME_SIZE || lidar_valid_frame_count == 0U)
    {
        return false;
    }

    memcpy(frame, lidar_latest_raw_frame, LIDAR_FRAME_SIZE);
    return true;
}

void LidarTask(void const *argument)
{
    lidar_frame_t frame;
    uint16_t tail;

    (void)argument;
    lidar_slam_init();
    lidar_usb_init();
    for (;;)
    {
        tail = lidar_slam_queue_tail;
        while (tail != lidar_slam_queue_head)
        {
            __DMB();
            memcpy(&frame, &lidar_slam_queue[tail % 64U], sizeof(frame));
#if NAV_RADAR_MODE == 0U
            nav_static_obstacle_update_frame(&frame);
#else
            lidar_slam_update_frame(&frame);
#endif
            tail = (uint16_t)(tail + 1U);
            lidar_slam_queue_tail = tail;
        }
        lidar_usb_step();
        osDelay(1U);
    }
}
