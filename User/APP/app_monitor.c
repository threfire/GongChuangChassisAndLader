/** @file app_monitor.c @brief FreeRTOS runtime monitor. */
#include "app_monitor.h"

#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "task.h"
#include "lidar_usb.h"
#include <string.h>

static TaskStatus_t app_monitor_status[APP_MONITOR_MAX_TASKS];
static app_monitor_snapshot_t app_monitor_snapshot;

void AppMonitorTask(void const *argument)
{
    UBaseType_t count;
    UBaseType_t i;
    uint32_t total_runtime;

    (void)argument;
    for (;;)
    {
        memset(&app_monitor_snapshot, 0, sizeof(app_monitor_snapshot));
        count = uxTaskGetSystemState(app_monitor_status,
                                     APP_MONITOR_MAX_TASKS, &total_runtime);
        if (count > APP_MONITOR_MAX_TASKS)
        {
            count = APP_MONITOR_MAX_TASKS;
        }
        app_monitor_snapshot.task_count = (uint8_t)count;
        app_monitor_snapshot.total_runtime_ms = total_runtime;
        app_monitor_snapshot.free_heap_bytes = (uint32_t)xPortGetFreeHeapSize();
        for (i = 0U; i < count; i++)
        {
            strncpy(app_monitor_snapshot.task[i].name,
                    app_monitor_status[i].pcTaskName,
                    APP_MONITOR_TASK_NAME_SIZE - 1U);
            app_monitor_snapshot.task[i].runtime_ms =
                app_monitor_status[i].ulRunTimeCounter;
            app_monitor_snapshot.task[i].stack_free_words =
                (uint16_t)app_monitor_status[i].usStackHighWaterMark;
            if (total_runtime != 0U)
            {
                app_monitor_snapshot.task[i].cpu_permille =
                    (uint16_t)(((uint64_t)app_monitor_status[i].ulRunTimeCounter * 1000U) /
                               (uint64_t)total_runtime);
            }
        }
        lidar_usb_publish_task_stats(&app_monitor_snapshot);
        osDelay(1000U);
    }
}
