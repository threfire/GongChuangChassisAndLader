/** @file app_monitor.h @brief FreeRTOS runtime monitor data. */
#ifndef APP_MONITOR_H
#define APP_MONITOR_H

#include <stdint.h>

#define APP_MONITOR_MAX_TASKS 8U
#define APP_MONITOR_TASK_NAME_SIZE 16U

typedef struct
{
    uint8_t task_count;
    uint32_t total_runtime_ms;
    uint32_t free_heap_bytes;
    struct
    {
        char name[APP_MONITOR_TASK_NAME_SIZE];
        uint16_t cpu_permille;
        uint32_t runtime_ms;
        uint16_t stack_free_words;
    } task[APP_MONITOR_MAX_TASKS];
} app_monitor_snapshot_t;

void AppMonitorTask(void const *argument);

#endif /* APP_MONITOR_H */
