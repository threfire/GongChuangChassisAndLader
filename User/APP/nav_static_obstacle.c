/**
 * @file nav_static_obstacle.c
 * @brief 上电静止左前区域障碍物聚类实现。
 */
#include "nav_static_obstacle.h"

#include "FreeRTOS.h"
#include "task.h"
#include "lidar_slam.h"
#include "mecanum_chassis.h"
#include <math.h>
#include <string.h>

#define NAV_STATIC_AREA_SIZE_MM 2200U
#define NAV_STATIC_MAX_DISTANCE_MM 2200U
#define NAV_STATIC_RESOLUTION_MM 50U
#define NAV_STATIC_GRID_WIDTH (NAV_STATIC_AREA_SIZE_MM / NAV_STATIC_RESOLUTION_MM)
#define NAV_STATIC_GRID_CELL_COUNT (NAV_STATIC_GRID_WIDTH * NAV_STATIC_GRID_WIDTH)
#define NAV_STATIC_ACCUMULATE_MS 3000U
#define NAV_STATIC_MIN_POINTS 4U
#define NAV_STATIC_MIN_CELL_POINTS 2U
#define NAV_STATIC_PI 3.14159265359f
#define NAV_STATIC_TWO_PI 6.28318530718f

static uint16_t static_cell_count[NAV_STATIC_GRID_CELL_COUNT];
static int32_t static_cell_sum_x[NAV_STATIC_GRID_CELL_COUNT];
static int32_t static_cell_sum_y[NAV_STATIC_GRID_CELL_COUNT];
static uint16_t static_cloud_point_count;
static uint8_t static_visited[NAV_STATIC_GRID_CELL_COUNT];
static uint16_t static_queue[NAV_STATIC_GRID_CELL_COUNT];
nav_static_obstacle_t nav_static_obstacles[NAV_STATIC_OBSTACLE_MAX_COUNT];
uint8_t nav_static_obstacle_count;
static uint8_t static_ready;
static uint8_t static_origin_valid;
static uint32_t static_start_tick;
static float static_origin_x_mm;
static float static_origin_y_mm;
static float static_origin_yaw_rad;

static float static_wrap(float angle_rad)
{
    while (angle_rad > NAV_STATIC_PI)
    {
        angle_rad -= NAV_STATIC_TWO_PI;
    }
    while (angle_rad < -NAV_STATIC_PI)
    {
        angle_rad += NAV_STATIC_TWO_PI;
    }
    return angle_rad;
}

static uint8_t static_grid_index(int32_t x_mm, int32_t y_mm, uint16_t *index)
{
    int32_t grid_x;
    int32_t grid_y;

#if NAV_STATIC_OBSTACLE_DIRECTION == 0U || NAV_STATIC_OBSTACLE_DIRECTION == 1U
    grid_x = (x_mm + (int32_t)NAV_STATIC_AREA_SIZE_MM) /
             (int32_t)NAV_STATIC_RESOLUTION_MM;
#else
    grid_x = x_mm / (int32_t)NAV_STATIC_RESOLUTION_MM;
#endif
#if NAV_STATIC_OBSTACLE_DIRECTION == 0U || NAV_STATIC_OBSTACLE_DIRECTION == 2U
    grid_y = y_mm / (int32_t)NAV_STATIC_RESOLUTION_MM;
#else
    grid_y = (y_mm + (int32_t)NAV_STATIC_AREA_SIZE_MM) /
             (int32_t)NAV_STATIC_RESOLUTION_MM;
#endif

    if (index == NULL || grid_x < 0 || grid_x >= (int32_t)NAV_STATIC_GRID_WIDTH ||
        grid_y < 0 || grid_y >= (int32_t)NAV_STATIC_GRID_WIDTH)
    {
        return 0U;
    }
    *index = (uint16_t)(grid_y * (int32_t)NAV_STATIC_GRID_WIDTH + grid_x);
    return 1U;
}

static void static_finalize(void)
{
    uint16_t start;
    uint16_t head;
    uint16_t tail;
    uint16_t index;
    uint16_t neighbor;
    uint16_t cell_x;
    uint16_t cell_y;
    uint16_t nx;
    uint16_t ny;
    uint32_t points;
    int64_t sum_x;
    int64_t sum_y;
    uint8_t dx;
    uint8_t dy;

    memset(static_visited, 0, sizeof(static_visited));
    nav_static_obstacle_count = 0U;
    static_cloud_point_count = 0U;
    for (start = 0U; start < NAV_STATIC_GRID_CELL_COUNT; start++)
    {
        if (static_cell_count[start] != 0U)
        {
            static_cloud_point_count++;
        }
        if (static_visited[start] != 0U ||
            static_cell_count[start] < NAV_STATIC_MIN_CELL_POINTS)
        {
            continue;
        }
        head = 0U;
        tail = 0U;
        static_queue[tail++] = start;
        static_visited[start] = 1U;
        points = 0U;
        sum_x = 0;
        sum_y = 0;
        while (head < tail)
        {
            index = static_queue[head++];
            points += static_cell_count[index];
            sum_x += static_cell_sum_x[index];
            sum_y += static_cell_sum_y[index];
            cell_x = (uint16_t)(index % NAV_STATIC_GRID_WIDTH);
            cell_y = (uint16_t)(index / NAV_STATIC_GRID_WIDTH);
            for (dy = 0U; dy < 3U; dy++)
            {
                for (dx = 0U; dx < 3U; dx++)
                {
                    if (dx == 1U && dy == 1U)
                    {
                        continue;
                    }
                    nx = (uint16_t)((int32_t)cell_x + (int32_t)dx - 1);
                    ny = (uint16_t)((int32_t)cell_y + (int32_t)dy - 1);
                    if (nx >= NAV_STATIC_GRID_WIDTH || ny >= NAV_STATIC_GRID_WIDTH)
                    {
                        continue;
                    }
                    neighbor = (uint16_t)(ny * NAV_STATIC_GRID_WIDTH + nx);
                    if (static_visited[neighbor] == 0U &&
                        static_cell_count[neighbor] >= NAV_STATIC_MIN_CELL_POINTS)
                    {
                        static_visited[neighbor] = 1U;
                        if (tail < NAV_STATIC_GRID_CELL_COUNT)
                        {
                            static_queue[tail++] = neighbor;
                        }
                    }
                }
            }
        }
        if (points >= NAV_STATIC_MIN_POINTS &&
            nav_static_obstacle_count < NAV_STATIC_OBSTACLE_MAX_COUNT)
        {
            nav_static_obstacles[nav_static_obstacle_count].x_mm = (int32_t)(sum_x / (int64_t)points);
            nav_static_obstacles[nav_static_obstacle_count].y_mm = (int32_t)(sum_y / (int64_t)points);
            nav_static_obstacles[nav_static_obstacle_count].point_count =
                (points > 65535U) ? 65535U : (uint16_t)points;
            nav_static_obstacle_count++;
        }
    }
    taskENTER_CRITICAL();
    static_ready = 1U;
    taskEXIT_CRITICAL();
}

void nav_static_obstacle_init(void)
{
    memset(static_cell_count, 0, sizeof(static_cell_count));
    memset(static_cell_sum_x, 0, sizeof(static_cell_sum_x));
    memset(static_cell_sum_y, 0, sizeof(static_cell_sum_y));
    memset(nav_static_obstacles, 0, sizeof(nav_static_obstacles));
    nav_static_obstacle_count = 0U;
    static_cloud_point_count = 0U;
    static_ready = 0U;
    static_origin_valid = 0U;
    static_start_tick = HAL_GetTick();
}

void nav_static_obstacle_update_frame(const lidar_frame_t *frame)
{
    uint8_t i;
    float start;
    float end;
    float step;
    float radar_angle;
    float point_x_mm;
    float point_y_mm;
    float relative_yaw;
    float c;
    float s;
    float world_x_mm;
    float world_y_mm;
    float local_x_mm;
    float local_y_mm;
    uint16_t index;

    if (frame == NULL || static_ready != 0U)
    {
        return;
    }
    if (static_origin_valid == 0U)
    {
        static_origin_x_mm = mecanum_ctx.odometer_x_mm;
        static_origin_y_mm = mecanum_ctx.odometer_y_mm;
        static_origin_yaw_rad = mecanum_ctx.odometer_yaw_deg * MECANUM_DEG_TO_RAD;
        static_origin_valid = 1U;
        static_start_tick = HAL_GetTick();
    }
    start = (float)frame->start_angle_deg_100 * 0.01f * MECANUM_DEG_TO_RAD;
    end = (float)frame->end_angle_deg_100 * 0.01f * MECANUM_DEG_TO_RAD;
    step = end - start;
    if (step < 0.0f)
    {
        step += NAV_STATIC_TWO_PI;
    }
    step /= (float)(LIDAR_POINT_PER_PACK - 1U);
    relative_yaw = static_wrap(mecanum_ctx.odometer_yaw_deg * MECANUM_DEG_TO_RAD -
                                static_origin_yaw_rad);
    c = cosf(relative_yaw);
    s = sinf(relative_yaw);
    for (i = 0U; i < LIDAR_POINT_PER_PACK; i++)
    {
        if (frame->point[i].distance_mm < 30U ||
            frame->point[i].distance_mm > NAV_STATIC_MAX_DISTANCE_MM)
        {
            continue;
        }
        radar_angle = start + step * (float)i;
        point_x_mm = (float)frame->point[i].distance_mm * cosf(radar_angle);
        point_y_mm = -(float)frame->point[i].distance_mm * sinf(radar_angle);
        local_x_mm = LIDAR_SLAM_MOUNT_X_MM - point_x_mm;
        local_y_mm = LIDAR_SLAM_MOUNT_Y_MM - point_y_mm;
#if NAV_STATIC_OBSTACLE_DIRECTION == 0U
        if (local_x_mm >= 0.0f || local_y_mm <= 0.0f)
        {
            continue;
        }
#elif NAV_STATIC_OBSTACLE_DIRECTION == 1U
        if (local_x_mm >= 0.0f || local_y_mm >= 0.0f)
        {
            continue;
        }
#elif NAV_STATIC_OBSTACLE_DIRECTION == 2U
        if (local_x_mm <= 0.0f || local_y_mm <= 0.0f)
        {
            continue;
        }
#else
        if (local_x_mm <= 0.0f || local_y_mm >= 0.0f)
        {
            continue;
        }
#endif
        world_x_mm = c * local_x_mm - s * local_y_mm +
                     (mecanum_ctx.odometer_x_mm - static_origin_x_mm);
        world_y_mm = s * local_x_mm + c * local_y_mm +
                     (mecanum_ctx.odometer_y_mm - static_origin_y_mm);
        if (static_grid_index((int32_t)world_x_mm, (int32_t)world_y_mm, &index) != 0U)
        {
            static_cell_count[index]++;
            static_cell_sum_x[index] += (int32_t)world_x_mm;
            static_cell_sum_y[index] += (int32_t)world_y_mm;
        }
    }
    if (HAL_GetTick() - static_start_tick >= NAV_STATIC_ACCUMULATE_MS)
    {
        static_finalize();
    }
}

uint8_t nav_static_obstacle_ready(void)
{
    return static_ready;
}

uint8_t nav_static_obstacle_copy(nav_static_obstacle_t *obstacles, uint8_t max_count)
{
    uint8_t count;

    if (obstacles == NULL || max_count == 0U)
    {
        return 0U;
    }
    taskENTER_CRITICAL();
    count = nav_static_obstacle_count;
    if (count > max_count)
    {
        count = max_count;
    }
    memcpy(obstacles, nav_static_obstacles, (uint32_t)count * sizeof(nav_static_obstacle_t));
    taskEXIT_CRITICAL();
    return count;
}

uint16_t nav_static_obstacle_cloud_count(void)
{
    return static_cloud_point_count;
}

uint16_t nav_static_obstacle_copy_cloud(nav_static_point_t *points,
                                        uint16_t offset, uint16_t max_count)
{
    uint16_t i;
    uint16_t point_index = 0U;
    uint16_t copied = 0U;

    if (points == NULL || max_count == 0U || static_ready == 0U)
    {
        return 0U;
    }
    for (i = 0U; i < NAV_STATIC_GRID_CELL_COUNT && copied < max_count; i++)
    {
        if (static_cell_count[i] == 0U)
        {
            continue;
        }
        if (point_index++ < offset)
        {
            continue;
        }
        points[copied].x_mm = static_cell_sum_x[i] / (int32_t)static_cell_count[i];
        points[copied].y_mm = static_cell_sum_y[i] / (int32_t)static_cell_count[i];
        copied++;
    }
    return copied;
}
