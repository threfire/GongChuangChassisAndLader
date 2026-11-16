/**
 * @file lidar_usb.h
 * @brief 雷达局部地图 USB CDC 分片发送接口。
 */

#ifndef LIDAR_USB_H
#define LIDAR_USB_H

#include "app_monitor.h"
#include <stdint.h>

/* 上位机目标帧：A5 5A 10 01 + 序号4字节 + X(mm)4字节 + Y(mm)4字节 + CRC8。 */
extern volatile uint32_t lidar_usb_sent_packet_count;
extern volatile uint32_t lidar_usb_drop_packet_count;

void lidar_usb_init(void);
void lidar_usb_step(void);
void lidar_usb_publish_task_stats(const app_monitor_snapshot_t *snapshot);
void lidar_usb_receive(const uint8_t *data, uint16_t size);

#endif /* LIDAR_USB_H */
