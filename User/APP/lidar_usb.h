/**
 * @file lidar_usb.h
 * @brief 雷达局部地图 USB CDC 分片发送接口。
 */

#ifndef LIDAR_USB_H
#define LIDAR_USB_H

#include "app_monitor.h"
#include <stdint.h>

extern volatile uint32_t lidar_usb_sent_packet_count;
extern volatile uint32_t lidar_usb_drop_packet_count;

void lidar_usb_init(void);
void lidar_usb_step(void);
void lidar_usb_publish_task_stats(const app_monitor_snapshot_t *snapshot);

#endif /* LIDAR_USB_H */
