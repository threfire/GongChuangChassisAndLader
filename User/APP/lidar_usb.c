/**
 * @file lidar_usb.c
 * @brief 雷达局部地图 USB CDC 分片发送实现。
 */

#include "lidar_usb.h"

#include "FreeRTOS.h"
#include "task.h"
#include "lidar_slam.h"
#include "usbd_cdc_if.h"
#include <string.h>

#define LIDAR_USB_MAGIC0 0xA5U
#define LIDAR_USB_MAGIC1 0x5AU
#define LIDAR_USB_MAP_TYPE 0x01U
#define LIDAR_USB_STATS_TYPE 0x02U
#define LIDAR_USB_PROTOCOL_VERSION 0x01U
#define LIDAR_USB_SNAPSHOT_PERIOD_MS 100U
#define LIDAR_USB_MAP_PAYLOAD_SIZE 1024U
#define LIDAR_USB_MAP_HEADER_SIZE 24U
#define LIDAR_USB_PACKET_SIZE (LIDAR_USB_MAP_HEADER_SIZE + LIDAR_USB_MAP_PAYLOAD_SIZE + 1U)
#define LIDAR_USB_MAP_CHUNK_COUNT ((LIDAR_SLAM_MAP_CELL_COUNT + LIDAR_USB_MAP_PAYLOAD_SIZE - 1U) / LIDAR_USB_MAP_PAYLOAD_SIZE)
#define LIDAR_USB_STATS_RECORD_SIZE 24U
#define LIDAR_USB_STATS_MAX_PAYLOAD (10U + APP_MONITOR_MAX_TASKS * LIDAR_USB_STATS_RECORD_SIZE)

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

void lidar_usb_step(void)
{
    uint16_t offset;
    uint16_t payload_size;
    uint16_t packet_size;
    float snapshot_yaw_rad;
    uint8_t crc;
    uint16_t i;
    uint32_t stats_sequence;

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
