/**
 * @file lidar_usb.c
 * @brief 雷达局部地图 USB CDC 分片发送实现。
 */

#include "lidar_usb.h"

#include "FreeRTOS.h"
#include "task.h"
#include "lidar_slam.h"
#include "nav_mppi.h"
#include "nav_path.h"
#include "nav_static_obstacle.h"
#include "usbd_cdc_if.h"
#include <string.h>

#define LIDAR_USB_MAGIC0 0xA5U
#define LIDAR_USB_MAGIC1 0x5AU
#define LIDAR_USB_MAP_TYPE 0x01U
#define LIDAR_USB_STATS_TYPE 0x02U
#define LIDAR_USB_TRAJECTORY_TYPE 0x03U
#define LIDAR_USB_OBSTACLE_TYPE 0x04U
#define LIDAR_USB_PATH_TYPE 0x05U
#define LIDAR_USB_STATIC_CLOUD_TYPE 0x06U
#define LIDAR_USB_TRAJECTORY_POINT_COUNT 120U
#define LIDAR_USB_PROTOCOL_VERSION 0x01U
#define LIDAR_USB_SNAPSHOT_PERIOD_MS 100U
#define LIDAR_USB_TRAJECTORY_PERIOD_MS 100U
#define LIDAR_USB_PATH_PERIOD_MS 500U
#define LIDAR_USB_OBSTACLE_PERIOD_MS 500U
#define LIDAR_USB_STATIC_CLOUD_PERIOD_MS 100U
#define LIDAR_USB_MAP_PAYLOAD_SIZE 1024U
#define LIDAR_USB_MAP_HEADER_SIZE 24U
#define LIDAR_USB_PACKET_SIZE (LIDAR_USB_MAP_HEADER_SIZE + LIDAR_USB_MAP_PAYLOAD_SIZE + 1U)
#define LIDAR_USB_MAP_CHUNK_COUNT ((LIDAR_SLAM_MAP_CELL_COUNT + LIDAR_USB_MAP_PAYLOAD_SIZE - 1U) / LIDAR_USB_MAP_PAYLOAD_SIZE)
#define LIDAR_USB_STATS_RECORD_SIZE 24U
#define LIDAR_USB_STATS_MAX_PAYLOAD (10U + APP_MONITOR_MAX_TASKS * LIDAR_USB_STATS_RECORD_SIZE)
#define LIDAR_USB_STATIC_CLOUD_POINT_SIZE 8U
#define LIDAR_USB_STATIC_CLOUD_POINTS_PER_PACKET ((LIDAR_USB_MAP_PAYLOAD_SIZE - 2U) / LIDAR_USB_STATIC_CLOUD_POINT_SIZE)
#define LIDAR_USB_COMMAND_TYPE 0x10U
#define LIDAR_USB_COMMAND_SIZE 17U

volatile uint32_t lidar_usb_sent_packet_count;
volatile uint32_t lidar_usb_drop_packet_count;

static uint8_t lidar_usb_tx_buffer[LIDAR_USB_PACKET_SIZE];
static uint8_t lidar_usb_map_snapshot[LIDAR_SLAM_MAP_CELL_COUNT];
static uint32_t lidar_usb_snapshot_sequence;
static uint32_t lidar_usb_last_sent_sequence;
static uint32_t lidar_usb_last_snapshot_tick;
static uint16_t lidar_usb_chunk_index;
static uint8_t lidar_usb_sending;
static int32_t lidar_usb_snapshot_origin_x_mm;
static int32_t lidar_usb_snapshot_origin_y_mm;
static int16_t lidar_usb_snapshot_yaw_mrad;
static uint8_t lidar_usb_stats_payload[LIDAR_USB_STATS_MAX_PAYLOAD];
static uint16_t lidar_usb_stats_payload_size;
static volatile uint32_t lidar_usb_stats_sequence;
static uint32_t lidar_usb_stats_sent_sequence;
#if NAV_RADAR_MODE != 0U
static nav_mppi_point_t lidar_usb_trajectory[LIDAR_USB_TRAJECTORY_POINT_COUNT];
#endif
#if NAV_RADAR_MODE != 0U
static uint32_t lidar_usb_trajectory_sequence;
static uint32_t lidar_usb_last_trajectory_tick;
static uint32_t lidar_usb_path_sequence;
static uint32_t lidar_usb_last_path_tick;
#endif
#if NAV_RADAR_MODE == 0U
static uint32_t lidar_usb_obstacle_sequence;
static uint32_t lidar_usb_last_obstacle_tick;
static uint32_t lidar_usb_static_cloud_sequence;
static uint32_t lidar_usb_last_static_cloud_tick;
static uint16_t lidar_usb_static_cloud_chunk_index;
static uint16_t lidar_usb_static_cloud_chunk_count;
static nav_static_point_t lidar_usb_static_cloud_points[LIDAR_USB_STATIC_CLOUD_POINTS_PER_PACKET];
#endif
static uint8_t lidar_usb_command_buffer[LIDAR_USB_COMMAND_SIZE];
static uint8_t lidar_usb_command_length;

static uint8_t lidar_usb_crc8_update(uint8_t crc, uint8_t data)
{
    uint8_t i;

    crc ^= data;
    for (i = 0U; i < 8U; i++)
    {
        crc = (crc & 0x80U) != 0U ? (uint8_t)((crc << 1U) ^ 0x4DU) : (uint8_t)(crc << 1U);
    }
    return crc;
}

static void lidar_usb_write_u16(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t)value;
    dst[1] = (uint8_t)(value >> 8U);
}

static void lidar_usb_write_u32(uint8_t *dst, uint32_t value)
{
    dst[0] = (uint8_t)value;
    dst[1] = (uint8_t)(value >> 8U);
    dst[2] = (uint8_t)(value >> 16U);
    dst[3] = (uint8_t)(value >> 24U);
}

void lidar_usb_init(void)
{
    lidar_usb_last_sent_sequence = UINT32_MAX;
    lidar_usb_last_snapshot_tick = 0U;
    lidar_usb_snapshot_sequence = 0U;
    lidar_usb_chunk_index = 0U;
    lidar_usb_sending = 0U;
    lidar_usb_snapshot_origin_x_mm = 0;
    lidar_usb_snapshot_origin_y_mm = 0;
    lidar_usb_snapshot_yaw_mrad = 0;
    lidar_usb_stats_payload_size = 0U;
    lidar_usb_stats_sequence = 0U;
    lidar_usb_stats_sent_sequence = 0U;
#if NAV_RADAR_MODE != 0U
    lidar_usb_trajectory_sequence = 0U;
    lidar_usb_last_trajectory_tick = 0U;
    lidar_usb_path_sequence = 0U;
    lidar_usb_last_path_tick = 0U;
#endif
#if NAV_RADAR_MODE == 0U
    lidar_usb_obstacle_sequence = 0U;
    lidar_usb_last_obstacle_tick = 0U;
    lidar_usb_static_cloud_sequence = 0U;
    lidar_usb_last_static_cloud_tick = 0U;
    lidar_usb_static_cloud_chunk_index = 0U;
    lidar_usb_static_cloud_chunk_count = 0U;
#endif
    lidar_usb_command_length = 0U;
}

void lidar_usb_publish_task_stats(const app_monitor_snapshot_t *snapshot)
{
    uint8_t i;
    uint16_t offset;

    if (snapshot == NULL || snapshot->task_count > APP_MONITOR_MAX_TASKS)
    {
        return;
    }
    taskENTER_CRITICAL();
    memset(lidar_usb_stats_payload, 0, sizeof(lidar_usb_stats_payload));
    lidar_usb_stats_payload[0] = snapshot->task_count;
    lidar_usb_write_u32(&lidar_usb_stats_payload[2],
                        snapshot->free_heap_bytes);
    lidar_usb_write_u32(&lidar_usb_stats_payload[6],
                        snapshot->total_runtime_ms);
    for (i = 0U; i < snapshot->task_count; i++)
    {
        offset = (uint16_t)(10U + i * LIDAR_USB_STATS_RECORD_SIZE);
        memcpy(&lidar_usb_stats_payload[offset], snapshot->task[i].name,
               APP_MONITOR_TASK_NAME_SIZE);
        lidar_usb_write_u16(&lidar_usb_stats_payload[offset + 16U],
                            snapshot->task[i].cpu_permille);
        lidar_usb_write_u32(&lidar_usb_stats_payload[offset + 18U],
                            snapshot->task[i].runtime_ms);
        lidar_usb_write_u16(&lidar_usb_stats_payload[offset + 22U],
                            snapshot->task[i].stack_free_words);
    }
    lidar_usb_stats_payload_size =
        (uint16_t)(10U + snapshot->task_count * LIDAR_USB_STATS_RECORD_SIZE);
    lidar_usb_stats_sequence++;
    taskEXIT_CRITICAL();
}

void lidar_usb_receive(const uint8_t *data, uint16_t size)
{
    uint16_t i;
    uint8_t byte;
    uint8_t crc;
    uint8_t index;
    int32_t goal_x_mm;
    int32_t goal_y_mm;

    if (data == NULL)
    {
        return;
    }
    for (i = 0U; i < size; i++)
    {
        byte = data[i];
        if (lidar_usb_command_length == 0U)
        {
            if (byte == LIDAR_USB_MAGIC0)
            {
                lidar_usb_command_buffer[0] = byte;
                lidar_usb_command_length = 1U;
            }
            continue;
        }
        if (lidar_usb_command_length == 1U && byte != LIDAR_USB_MAGIC1)
        {
            lidar_usb_command_length = (byte == LIDAR_USB_MAGIC0) ? 1U : 0U;
            if (lidar_usb_command_length != 0U)
            {
                lidar_usb_command_buffer[0] = byte;
            }
            continue;
        }
        lidar_usb_command_buffer[lidar_usb_command_length++] = byte;
        if (lidar_usb_command_length < LIDAR_USB_COMMAND_SIZE)
        {
            continue;
        }
        crc = 0U;
        for (index = 0U; index < LIDAR_USB_COMMAND_SIZE - 1U; index++)
        {
            crc = lidar_usb_crc8_update(crc, lidar_usb_command_buffer[index]);
        }
        if (lidar_usb_command_buffer[2] == LIDAR_USB_COMMAND_TYPE &&
            lidar_usb_command_buffer[3] == LIDAR_USB_PROTOCOL_VERSION &&
            crc == lidar_usb_command_buffer[LIDAR_USB_COMMAND_SIZE - 1U])
        {
            goal_x_mm = (int32_t)((uint32_t)lidar_usb_command_buffer[8] |
                                  ((uint32_t)lidar_usb_command_buffer[9] << 8U) |
                                  ((uint32_t)lidar_usb_command_buffer[10] << 16U) |
                                  ((uint32_t)lidar_usb_command_buffer[11] << 24U));
            goal_y_mm = (int32_t)((uint32_t)lidar_usb_command_buffer[12] |
                                  ((uint32_t)lidar_usb_command_buffer[13] << 8U) |
                                  ((uint32_t)lidar_usb_command_buffer[14] << 16U) |
                                  ((uint32_t)lidar_usb_command_buffer[15] << 24U));
            nav_mppi_set_goal(goal_x_mm, goal_y_mm);
        }
        lidar_usb_command_length = 0U;
    }
}

void lidar_usb_step(void)
{
    uint16_t offset;
    uint16_t payload_size;
    uint16_t packet_size;
    float snapshot_yaw_rad;
    uint8_t crc;
    uint16_t i;
    uint32_t stats_sequence;
#if NAV_RADAR_MODE != 0U
    uint8_t trajectory_count;
    uint8_t path_packet;
    int32_t trajectory_origin_x_mm;
    int32_t trajectory_origin_y_mm;
    float trajectory_yaw_rad;
#endif
#if NAV_RADAR_MODE == 0U
    uint8_t obstacle_count;
    uint8_t obstacle_index;
    uint16_t cloud_total_count;
    uint16_t cloud_copy_count;
    uint16_t cloud_point_index;
    nav_static_obstacle_t obstacles[NAV_STATIC_OBSTACLE_MAX_COUNT];
#endif

    if (CDC_TransmitReady_HS() == 0U)
    {
        return;
    }

    if (lidar_usb_stats_sequence != lidar_usb_stats_sent_sequence)
    {
        taskENTER_CRITICAL();
        stats_sequence = lidar_usb_stats_sequence;
        packet_size = lidar_usb_stats_payload_size;
        memcpy(&lidar_usb_tx_buffer[LIDAR_USB_MAP_HEADER_SIZE],
               lidar_usb_stats_payload, packet_size);
        taskEXIT_CRITICAL();
        lidar_usb_tx_buffer[0] = LIDAR_USB_MAGIC0;
        lidar_usb_tx_buffer[1] = LIDAR_USB_MAGIC1;
        lidar_usb_tx_buffer[2] = LIDAR_USB_STATS_TYPE;
        lidar_usb_tx_buffer[3] = LIDAR_USB_PROTOCOL_VERSION;
        lidar_usb_write_u32(&lidar_usb_tx_buffer[4], stats_sequence);
        lidar_usb_write_u16(&lidar_usb_tx_buffer[8], 0U);
        lidar_usb_write_u16(&lidar_usb_tx_buffer[10], 1U);
        lidar_usb_write_u32(&lidar_usb_tx_buffer[12], 0U);
        lidar_usb_write_u32(&lidar_usb_tx_buffer[16], 0U);
        lidar_usb_write_u16(&lidar_usb_tx_buffer[20], 0U);
        lidar_usb_write_u16(&lidar_usb_tx_buffer[22], packet_size);
        packet_size = (uint16_t)(LIDAR_USB_MAP_HEADER_SIZE + packet_size);
        crc = 0U;
        for (i = 0U; i < packet_size; i++)
        {
            crc = lidar_usb_crc8_update(crc, lidar_usb_tx_buffer[i]);
        }
        lidar_usb_tx_buffer[packet_size] = crc;
        packet_size++;
        if (CDC_Transmit_HS(lidar_usb_tx_buffer, packet_size) == USBD_OK)
        {
            lidar_usb_stats_sent_sequence = stats_sequence;
            lidar_usb_sent_packet_count++;
        }
        else
        {
            lidar_usb_drop_packet_count++;
        }
        return;
    }

#if NAV_RADAR_MODE == 0U
    if (nav_static_obstacle_ready() != 0U &&
        HAL_GetTick() - lidar_usb_last_obstacle_tick >= LIDAR_USB_OBSTACLE_PERIOD_MS)
    {
        obstacle_count = nav_static_obstacle_copy(obstacles,
                                                   NAV_STATIC_OBSTACLE_MAX_COUNT);
        lidar_usb_tx_buffer[0] = LIDAR_USB_MAGIC0;
        lidar_usb_tx_buffer[1] = LIDAR_USB_MAGIC1;
        lidar_usb_tx_buffer[2] = LIDAR_USB_OBSTACLE_TYPE;
        lidar_usb_tx_buffer[3] = LIDAR_USB_PROTOCOL_VERSION;
        lidar_usb_write_u32(&lidar_usb_tx_buffer[4], lidar_usb_obstacle_sequence++);
        lidar_usb_write_u16(&lidar_usb_tx_buffer[8], 0U);
        lidar_usb_write_u16(&lidar_usb_tx_buffer[10], 1U);
        lidar_usb_write_u32(&lidar_usb_tx_buffer[12], 0U);
        lidar_usb_write_u32(&lidar_usb_tx_buffer[16], 0U);
        lidar_usb_write_u16(&lidar_usb_tx_buffer[20], 0U);
        payload_size = (uint16_t)(1U + obstacle_count * 8U);
        lidar_usb_write_u16(&lidar_usb_tx_buffer[22], payload_size);
        lidar_usb_tx_buffer[LIDAR_USB_MAP_HEADER_SIZE] = obstacle_count;
        for (obstacle_index = 0U; obstacle_index < obstacle_count; obstacle_index++)
        {
            offset = (uint16_t)(LIDAR_USB_MAP_HEADER_SIZE + 1U + obstacle_index * 8U);
            lidar_usb_write_u32(&lidar_usb_tx_buffer[offset],
                                (uint32_t)obstacles[obstacle_index].x_mm);
            lidar_usb_write_u32(&lidar_usb_tx_buffer[offset + 4U],
                                (uint32_t)obstacles[obstacle_index].y_mm);
        }
        packet_size = (uint16_t)(LIDAR_USB_MAP_HEADER_SIZE + payload_size);
        crc = 0U;
        for (i = 0U; i < packet_size; i++)
        {
            crc = lidar_usb_crc8_update(crc, lidar_usb_tx_buffer[i]);
        }
        lidar_usb_tx_buffer[packet_size] = crc;
        packet_size++;
        if (CDC_Transmit_HS(lidar_usb_tx_buffer, packet_size) == USBD_OK)
        {
            lidar_usb_last_obstacle_tick = HAL_GetTick();
            lidar_usb_sent_packet_count++;
        }
        else
        {
            lidar_usb_drop_packet_count++;
        }
        return;
    }

    if (nav_static_obstacle_ready() != 0U &&
        HAL_GetTick() - lidar_usb_last_static_cloud_tick >= LIDAR_USB_STATIC_CLOUD_PERIOD_MS)
    {
        if (lidar_usb_static_cloud_chunk_count == 0U)
        {
            cloud_total_count = nav_static_obstacle_cloud_count();
            lidar_usb_static_cloud_chunk_count =
                (uint16_t)((cloud_total_count + LIDAR_USB_STATIC_CLOUD_POINTS_PER_PACKET - 1U) /
                           LIDAR_USB_STATIC_CLOUD_POINTS_PER_PACKET);
            if (lidar_usb_static_cloud_chunk_count == 0U)
            {
                lidar_usb_static_cloud_chunk_count = 1U;
            }
            lidar_usb_static_cloud_chunk_index = 0U;
        }
        cloud_copy_count = nav_static_obstacle_copy_cloud(
            lidar_usb_static_cloud_points,
            (uint16_t)(lidar_usb_static_cloud_chunk_index *
                       LIDAR_USB_STATIC_CLOUD_POINTS_PER_PACKET),
            LIDAR_USB_STATIC_CLOUD_POINTS_PER_PACKET);
        lidar_usb_tx_buffer[0] = LIDAR_USB_MAGIC0;
        lidar_usb_tx_buffer[1] = LIDAR_USB_MAGIC1;
        lidar_usb_tx_buffer[2] = LIDAR_USB_STATIC_CLOUD_TYPE;
        lidar_usb_tx_buffer[3] = LIDAR_USB_PROTOCOL_VERSION;
        lidar_usb_write_u32(&lidar_usb_tx_buffer[4], lidar_usb_static_cloud_sequence);
        lidar_usb_write_u16(&lidar_usb_tx_buffer[8], lidar_usb_static_cloud_chunk_index);
        lidar_usb_write_u16(&lidar_usb_tx_buffer[10], lidar_usb_static_cloud_chunk_count);
        lidar_usb_write_u32(&lidar_usb_tx_buffer[12], 0U);
        lidar_usb_write_u32(&lidar_usb_tx_buffer[16], 0U);
        lidar_usb_write_u16(&lidar_usb_tx_buffer[20], 0U);
        lidar_usb_tx_buffer[LIDAR_USB_MAP_HEADER_SIZE] = NAV_STATIC_OBSTACLE_DIRECTION;
        lidar_usb_tx_buffer[LIDAR_USB_MAP_HEADER_SIZE + 1U] = (uint8_t)cloud_copy_count;
        for (cloud_point_index = 0U; cloud_point_index < cloud_copy_count; cloud_point_index++)
        {
            offset = (uint16_t)(LIDAR_USB_MAP_HEADER_SIZE + 2U +
                                cloud_point_index * LIDAR_USB_STATIC_CLOUD_POINT_SIZE);
            lidar_usb_write_u32(&lidar_usb_tx_buffer[offset],
                                (uint32_t)lidar_usb_static_cloud_points[cloud_point_index].x_mm);
            lidar_usb_write_u32(&lidar_usb_tx_buffer[offset + 4U],
                                (uint32_t)lidar_usb_static_cloud_points[cloud_point_index].y_mm);
        }
        payload_size = (uint16_t)(2U + cloud_copy_count * LIDAR_USB_STATIC_CLOUD_POINT_SIZE);
        lidar_usb_write_u16(&lidar_usb_tx_buffer[22], payload_size);
        packet_size = (uint16_t)(LIDAR_USB_MAP_HEADER_SIZE + payload_size);
        crc = 0U;
        for (i = 0U; i < packet_size; i++)
        {
            crc = lidar_usb_crc8_update(crc, lidar_usb_tx_buffer[i]);
        }
        lidar_usb_tx_buffer[packet_size] = crc;
        packet_size++;
        if (CDC_Transmit_HS(lidar_usb_tx_buffer, packet_size) == USBD_OK)
        {
            lidar_usb_last_static_cloud_tick = HAL_GetTick();
            lidar_usb_sent_packet_count++;
            lidar_usb_static_cloud_chunk_index++;
            if (lidar_usb_static_cloud_chunk_index >= lidar_usb_static_cloud_chunk_count)
            {
                lidar_usb_static_cloud_chunk_index = 0U;
                lidar_usb_static_cloud_chunk_count = 0U;
                lidar_usb_static_cloud_sequence++;
            }
        }
        else
        {
            lidar_usb_drop_packet_count++;
        }
        return;
    }
#endif

#if NAV_RADAR_MODE != 0U
    if (lidar_usb_sending == 0U &&
        (HAL_GetTick() - lidar_usb_last_path_tick >= LIDAR_USB_PATH_PERIOD_MS ||
         HAL_GetTick() - lidar_usb_last_trajectory_tick >= LIDAR_USB_TRAJECTORY_PERIOD_MS))
    {
        path_packet = (uint8_t)(HAL_GetTick() - lidar_usb_last_path_tick >=
                                 LIDAR_USB_PATH_PERIOD_MS);
        trajectory_count = path_packet != 0U ?
            nav_path_copy(lidar_usb_trajectory, LIDAR_USB_TRAJECTORY_POINT_COUNT) :
            nav_mppi_copy_trajectory(lidar_usb_trajectory,
                                     LIDAR_USB_TRAJECTORY_POINT_COUNT);
        if (trajectory_count != 0U || nav_mppi_has_goal() != 0U)
        {
            lidar_slam_get_map_info(&trajectory_origin_x_mm,
                                    &trajectory_origin_y_mm,
                                    &trajectory_yaw_rad);
            lidar_usb_tx_buffer[0] = LIDAR_USB_MAGIC0;
            lidar_usb_tx_buffer[1] = LIDAR_USB_MAGIC1;
            lidar_usb_tx_buffer[2] = path_packet != 0U ?
                                     LIDAR_USB_PATH_TYPE : LIDAR_USB_TRAJECTORY_TYPE;
            lidar_usb_tx_buffer[3] = LIDAR_USB_PROTOCOL_VERSION;
            lidar_usb_write_u32(&lidar_usb_tx_buffer[4], path_packet != 0U ?
                                lidar_usb_path_sequence++ : lidar_usb_trajectory_sequence++);
            lidar_usb_write_u16(&lidar_usb_tx_buffer[8], 0U);
            lidar_usb_write_u16(&lidar_usb_tx_buffer[10], 1U);
            lidar_usb_write_u32(&lidar_usb_tx_buffer[12], (uint32_t)trajectory_origin_x_mm);
            lidar_usb_write_u32(&lidar_usb_tx_buffer[16], (uint32_t)trajectory_origin_y_mm);
            lidar_usb_write_u16(&lidar_usb_tx_buffer[20], (uint16_t)(trajectory_yaw_rad * 1000.0f));
            payload_size = (uint16_t)(1U + trajectory_count * 8U);
            lidar_usb_write_u16(&lidar_usb_tx_buffer[22], payload_size);
            lidar_usb_tx_buffer[LIDAR_USB_MAP_HEADER_SIZE] = trajectory_count;
            for (i = 0U; i < trajectory_count; i++)
            {
                offset = (uint16_t)(LIDAR_USB_MAP_HEADER_SIZE + 1U + i * 8U);
                lidar_usb_write_u32(&lidar_usb_tx_buffer[offset],
                                    (uint32_t)lidar_usb_trajectory[i].x_mm);
                lidar_usb_write_u32(&lidar_usb_tx_buffer[offset + 4U],
                                    (uint32_t)lidar_usb_trajectory[i].y_mm);
            }
            packet_size = (uint16_t)(LIDAR_USB_MAP_HEADER_SIZE + payload_size);
            crc = 0U;
            for (i = 0U; i < packet_size; i++)
            {
                crc = lidar_usb_crc8_update(crc, lidar_usb_tx_buffer[i]);
            }
            lidar_usb_tx_buffer[packet_size] = crc;
            packet_size++;
            if (CDC_Transmit_HS(lidar_usb_tx_buffer, packet_size) == USBD_OK)
            {
                if (path_packet != 0U)
                {
                    lidar_usb_last_path_tick = HAL_GetTick();
                }
                else
                {
                    lidar_usb_last_trajectory_tick = HAL_GetTick();
                }
                lidar_usb_sent_packet_count++;
            }
            else
            {
                lidar_usb_drop_packet_count++;
            }
            return;
        }
        if (path_packet != 0U)
        {
            lidar_usb_last_path_tick = HAL_GetTick();
        }
        else
        {
            lidar_usb_last_trajectory_tick = HAL_GetTick();
        }
    }
#endif

    if (lidar_usb_sending == 0U)
    {
        if (lidar_slam_pose_valid() == 0U)
        {
            return;
        }
        if (lidar_slam_get_map_sequence() == lidar_usb_last_sent_sequence ||
            (lidar_usb_last_sent_sequence != UINT32_MAX &&
             HAL_GetTick() - lidar_usb_last_snapshot_tick < LIDAR_USB_SNAPSHOT_PERIOD_MS))
        {
            return;
        }

        lidar_usb_last_snapshot_tick = HAL_GetTick();
        lidar_usb_snapshot_sequence = lidar_slam_get_map_sequence();
        (void)lidar_slam_copy_map(lidar_usb_map_snapshot, 0U,
                                   LIDAR_SLAM_MAP_CELL_COUNT);
        lidar_slam_get_map_info(&lidar_usb_snapshot_origin_x_mm,
                                &lidar_usb_snapshot_origin_y_mm,
                                &snapshot_yaw_rad);
        while (snapshot_yaw_rad > 3.14159265359f)
        {
            snapshot_yaw_rad -= 6.28318530718f;
        }
        while (snapshot_yaw_rad < -3.14159265359f)
        {
            snapshot_yaw_rad += 6.28318530718f;
        }
        lidar_usb_snapshot_yaw_mrad = (int16_t)(snapshot_yaw_rad * 1000.0f);
        lidar_usb_chunk_index = 0U;
        lidar_usb_sending = 1U;
    }

    offset = (uint16_t)(lidar_usb_chunk_index * LIDAR_USB_MAP_PAYLOAD_SIZE);
    payload_size = (uint16_t)(LIDAR_SLAM_MAP_CELL_COUNT - offset);
    if (payload_size > LIDAR_USB_MAP_PAYLOAD_SIZE)
    {
        payload_size = LIDAR_USB_MAP_PAYLOAD_SIZE;
    }

    lidar_usb_tx_buffer[0] = LIDAR_USB_MAGIC0;
    lidar_usb_tx_buffer[1] = LIDAR_USB_MAGIC1;
    lidar_usb_tx_buffer[2] = LIDAR_USB_MAP_TYPE;
    lidar_usb_tx_buffer[3] = LIDAR_USB_PROTOCOL_VERSION;
    lidar_usb_write_u32(&lidar_usb_tx_buffer[4], lidar_usb_snapshot_sequence);
    lidar_usb_write_u16(&lidar_usb_tx_buffer[8], lidar_usb_chunk_index);
    lidar_usb_write_u16(&lidar_usb_tx_buffer[10], LIDAR_USB_MAP_CHUNK_COUNT);
    lidar_usb_write_u32(&lidar_usb_tx_buffer[12], (uint32_t)lidar_usb_snapshot_origin_x_mm);
    lidar_usb_write_u32(&lidar_usb_tx_buffer[16], (uint32_t)lidar_usb_snapshot_origin_y_mm);
    lidar_usb_write_u16(&lidar_usb_tx_buffer[20], (uint16_t)lidar_usb_snapshot_yaw_mrad);
    lidar_usb_write_u16(&lidar_usb_tx_buffer[22], payload_size);
    memcpy(&lidar_usb_tx_buffer[LIDAR_USB_MAP_HEADER_SIZE],
           &lidar_usb_map_snapshot[offset], payload_size);

    packet_size = (uint16_t)(LIDAR_USB_MAP_HEADER_SIZE + payload_size);
    crc = 0U;
    for (i = 0U; i < packet_size; i++)
    {
        crc = lidar_usb_crc8_update(crc, lidar_usb_tx_buffer[i]);
    }
    lidar_usb_tx_buffer[packet_size] = crc;
    packet_size++;

    if (CDC_Transmit_HS(lidar_usb_tx_buffer, packet_size) == USBD_OK)
    {
        lidar_usb_sent_packet_count++;
        lidar_usb_chunk_index++;
        if (lidar_usb_chunk_index >= LIDAR_USB_MAP_CHUNK_COUNT)
        {
            lidar_usb_last_sent_sequence = lidar_usb_snapshot_sequence;
            lidar_usb_sending = 0U;
        }
    }
    else
    {
        lidar_usb_drop_packet_count++;
    }
}
