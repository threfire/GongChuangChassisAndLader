/** @file lidar_slam.c @brief Odometry-assisted local occupancy mapping. */
#include "lidar_slam.h"
#include "mecanum_chassis.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define FREE_CELL 20U
#define OCCUPIED_CELL 100U
#define DECAY_STEP 2U
#define MAX_SCAN_POINTS 600U
#define MIN_SCAN_POINTS 100U
#define TWO_PI 6.28318530718f
#define YAW_STEP_RAD (2.0f * MECANUM_DEG_TO_RAD)

lidar_slam_map_t lidar_slam_map;
static uint8_t shift_buffer[LIDAR_SLAM_MAP_CELL_COUNT];

typedef struct { int16_t x_mm; int16_t y_mm; } scan_point_t;
static scan_point_t scan_points[MAX_SCAN_POINTS];
static uint16_t scan_count;
static uint16_t previous_angle;
static uint8_t scan_active;
static float scan_pose_x, scan_pose_y, scan_pose_yaw;
static float correction_x, correction_y, correction_yaw;

static int32_t cell(float mm)
{
    return (int32_t)floorf(mm / (float)LIDAR_SLAM_MAP_RESOLUTION_MM);
}

static uint8_t cell_index(int32_t x, int32_t y, uint16_t *index)
{
    if (x < 0 || x >= (int32_t)LIDAR_SLAM_MAP_SIZE ||
        y < 0 || y >= (int32_t)LIDAR_SLAM_MAP_SIZE) return 0U;
    *index = (uint16_t)(y * (int32_t)LIDAR_SLAM_MAP_SIZE + x);
    return 1U;
}

static void shift_map(int32_t sx, int32_t sy)
{
    int32_t x, y, nx, ny;
    if (sx == 0 && sy == 0) return;
    memcpy(shift_buffer, lidar_slam_map.cells, sizeof(shift_buffer));
    memset(lidar_slam_map.cells, 0, sizeof(lidar_slam_map.cells));
    for (y = 0; y < (int32_t)LIDAR_SLAM_MAP_SIZE; y++)
    {
        for (x = 0; x < (int32_t)LIDAR_SLAM_MAP_SIZE; x++)
        {
            nx = x - sx;
            ny = y - sy;
            if (nx >= 0 && nx < (int32_t)LIDAR_SLAM_MAP_SIZE &&
                ny >= 0 && ny < (int32_t)LIDAR_SLAM_MAP_SIZE)
                lidar_slam_map.cells[(uint16_t)(ny * (int32_t)LIDAR_SLAM_MAP_SIZE + nx)] =
                    shift_buffer[(uint16_t)(y * (int32_t)LIDAR_SLAM_MAP_SIZE + x)];
        }
    }
}

static void update_origin(float x_mm, float y_mm)
{
    int32_t px = cell(x_mm - (float)lidar_slam_map.origin_x_mm);
    int32_t py = cell(y_mm - (float)lidar_slam_map.origin_y_mm);
    int32_t ox, oy;
    if (px == (int32_t)LIDAR_SLAM_MAP_SIZE / 2 &&
        py == (int32_t)LIDAR_SLAM_MAP_SIZE / 2) return;
    ox = cell(x_mm) * (int32_t)LIDAR_SLAM_MAP_RESOLUTION_MM -
         (int32_t)LIDAR_SLAM_MAP_RADIUS_MM;
    oy = cell(y_mm) * (int32_t)LIDAR_SLAM_MAP_RESOLUTION_MM -
         (int32_t)LIDAR_SLAM_MAP_RADIUS_MM;
    shift_map((ox - lidar_slam_map.origin_x_mm) / (int32_t)LIDAR_SLAM_MAP_RESOLUTION_MM,
              (oy - lidar_slam_map.origin_y_mm) / (int32_t)LIDAR_SLAM_MAP_RESOLUTION_MM);
    lidar_slam_map.origin_x_mm = ox;
    lidar_slam_map.origin_y_mm = oy;
}

static void mark_ray(int32_t x, int32_t y, int32_t ex, int32_t ey)
{
    int32_t dx = abs(ex - x), sx = x < ex ? 1 : -1;
    int32_t dy = -abs(ey - y), sy = y < ey ? 1 : -1;
    int32_t err = dx + dy;
    uint16_t index;
    uint16_t step;
    for (step = 0U; step < 512U; step++)
    {
        if (x == ex && y == ey) break;
        if (cell_index(x, y, &index)) lidar_slam_map.cells[index] = FREE_CELL;
        {
            int32_t error2 = 2 * err;
            if (error2 >= dy) { err += dy; x += sx; }
            if (error2 <= dx) { err += dx; y += sy; }
        }
    }
}

static void sensor_point_to_world(float vehicle_x_mm, float vehicle_y_mm,
                                  float vehicle_yaw_rad, float sensor_x_mm,
                                  float sensor_y_mm, float *world_x_mm,
                                  float *world_y_mm)
{
    float c = cosf(vehicle_yaw_rad);
    float s = sinf(vehicle_yaw_rad);
    float mount_x_mm = c * LIDAR_SLAM_MOUNT_X_MM -
                       s * LIDAR_SLAM_MOUNT_Y_MM;
    float mount_y_mm = s * LIDAR_SLAM_MOUNT_X_MM +
                       c * LIDAR_SLAM_MOUNT_Y_MM;

    /* Radar zero is vehicle -X; positive radar angle is clockwise. */
    *world_x_mm = vehicle_x_mm + mount_x_mm - c * sensor_x_mm + s * sensor_y_mm;
    *world_y_mm = vehicle_y_mm + mount_y_mm - s * sensor_x_mm - c * sensor_y_mm;
}

static int32_t score_pose(float px, float py, float yaw)
{
    int32_t score = 0;
    uint16_t i, index;
    for (i = 0U; i < scan_count; i += 2U)
    {
        float world_x;
        float world_y;
        float x;
        float y;
        sensor_point_to_world(px, py, yaw, scan_points[i].x_mm,
                              scan_points[i].y_mm, &world_x, &world_y);
        x = world_x - (float)lidar_slam_map.origin_x_mm;
        y = world_y - (float)lidar_slam_map.origin_y_mm;
        if (x < 30.0f || y < 30.0f ||
            x >= (float)(LIDAR_SLAM_MAP_SIZE - 1U) * LIDAR_SLAM_MAP_RESOLUTION_MM ||
            y >= (float)(LIDAR_SLAM_MAP_SIZE - 1U) * LIDAR_SLAM_MAP_RESOLUTION_MM) continue;
        index = (uint16_t)((int32_t)(y / LIDAR_SLAM_MAP_RESOLUTION_MM) *
                           (int32_t)LIDAR_SLAM_MAP_SIZE +
                           (int32_t)(x / LIDAR_SLAM_MAP_RESOLUTION_MM));
        if (lidar_slam_map.cells[index] >= 80U) score += 4;
        else if (lidar_slam_map.cells[index - 1U] >= 80U ||
                 lidar_slam_map.cells[index + 1U] >= 80U ||
                 lidar_slam_map.cells[index - LIDAR_SLAM_MAP_SIZE] >= 80U ||
                 lidar_slam_map.cells[index + LIDAR_SLAM_MAP_SIZE] >= 80U) score++;
    }
    return score;
}

static void finish_scan(void)
{
    float x = scan_pose_x + correction_x;
    float y = scan_pose_y + correction_y;
    float yaw = scan_pose_yaw + correction_yaw;
    float best_x = x, best_y = y, best_yaw = yaw;
    int32_t baseline, best, dx, dy, da;
    uint16_t i;
    int32_t start_x, start_y;
    if (scan_count < MIN_SCAN_POINTS) return;
    update_origin(x, y);
    baseline = score_pose(x, y, yaw);
    best = baseline;
    if (lidar_slam_map.update_count != 0U)
    {
        for (da = -1; da <= 1; da++)
            for (dy = -2; dy <= 2; dy++)
                for (dx = -2; dx <= 2; dx++)
                {
                    float tx = x + (float)(dx * (int32_t)LIDAR_SLAM_MAP_RESOLUTION_MM);
                    float ty = y + (float)(dy * (int32_t)LIDAR_SLAM_MAP_RESOLUTION_MM);
                    float ta = yaw + (float)da * YAW_STEP_RAD;
                    int32_t value = score_pose(tx, ty, ta) -
                                    abs(dx) - abs(dy) - abs(da) * 2;
                    if (value > best)
                    {
                        best = value;
                        best_x = tx; best_y = ty; best_yaw = ta;
                    }
                }
        if (best >= 40 && best >= baseline + 8)
        {
            correction_x += best_x - x;
            correction_y += best_y - y;
            correction_yaw += best_yaw - yaw;
            x = best_x; y = best_y; yaw = best_yaw;
        }
    }
    update_origin(x, y);
    for (i = 0U; i < LIDAR_SLAM_MAP_CELL_COUNT; i++)
    {
        if (lidar_slam_map.cells[i] > DECAY_STEP)
            lidar_slam_map.cells[i] -= DECAY_STEP;
        else
            lidar_slam_map.cells[i] = 0U;
    }
    start_x = cell(x - (float)lidar_slam_map.origin_x_mm);
    start_y = cell(y - (float)lidar_slam_map.origin_y_mm);
    for (i = 0U; i < scan_count; i++)
    {
        float world_x;
        float world_y;
        int32_t ex;
        int32_t ey;
        sensor_point_to_world(x, y, yaw, scan_points[i].x_mm,
                              scan_points[i].y_mm, &world_x, &world_y);
        ex = cell(world_x - (float)lidar_slam_map.origin_x_mm);
        ey = cell(world_y - (float)lidar_slam_map.origin_y_mm);
        if (ex >= 0 && ex < (int32_t)LIDAR_SLAM_MAP_SIZE &&
            ey >= 0 && ey < (int32_t)LIDAR_SLAM_MAP_SIZE)
            mark_ray(start_x, start_y, ex, ey);
    }
    for (i = 0U; i < scan_count; i++)
    {
        float world_x;
        float world_y;
        int32_t ex;
        int32_t ey;
        uint16_t endpoint_index;
        sensor_point_to_world(x, y, yaw, scan_points[i].x_mm,
                              scan_points[i].y_mm, &world_x, &world_y);
        ex = cell(world_x - (float)lidar_slam_map.origin_x_mm);
        ey = cell(world_y - (float)lidar_slam_map.origin_y_mm);
        if (cell_index(ex, ey, &endpoint_index))
            lidar_slam_map.cells[endpoint_index] = OCCUPIED_CELL;
    }
    lidar_slam_map.pose_x_mm = x;
    lidar_slam_map.pose_y_mm = y;
    lidar_slam_map.pose_yaw_rad = yaw;
    lidar_slam_map.update_count++;
}

void lidar_slam_init(void)
{
    memset(&lidar_slam_map, 0, sizeof(lidar_slam_map));
    lidar_slam_map.origin_x_mm = -(int32_t)LIDAR_SLAM_MAP_RADIUS_MM;
    lidar_slam_map.origin_y_mm = -(int32_t)LIDAR_SLAM_MAP_RADIUS_MM;
    scan_count = 0U; scan_active = 0U;
    correction_x = 0.0f; correction_y = 0.0f; correction_yaw = 0.0f;
}

void lidar_slam_update_frame(const lidar_frame_t *frame)
{
    uint32_t primask, tick;
    uint8_t valid, i;
    float ox, oy, oyaw, start, end, step;
    if (frame == NULL) return;
    primask = __get_PRIMASK();
    __disable_irq();
    ox = mecanum_ctx.odometer_x_mm;
    oy = mecanum_ctx.odometer_y_mm;
    oyaw = mecanum_ctx.odometer_yaw_deg * MECANUM_DEG_TO_RAD;
    tick = mecanum_ctx.last_odometer_tick;
    valid = mecanum_ctx.odometer_valid;
    __set_PRIMASK(primask);
    if (valid == 0U || HAL_GetTick() - tick > 200U)
    {
#if LIDAR_SLAM_ALLOW_NO_ODOM
        ox = 0.0f;
        oy = 0.0f;
        oyaw = 0.0f;
#else
        scan_active = 0U; scan_count = 0U;
        return;
#endif
    }
    if (scan_active != 0U &&
        (int32_t)previous_angle - (int32_t)frame->start_angle_deg_100 > 18000)
    {
        finish_scan();
        scan_active = 0U;
    }
    if (scan_active == 0U)
    {
        scan_pose_x = ox; scan_pose_y = oy; scan_pose_yaw = oyaw;
        scan_count = 0U; scan_active = 1U;
    }
    else
    {
        scan_pose_x = ox; scan_pose_y = oy; scan_pose_yaw = oyaw;
    }
    previous_angle = frame->start_angle_deg_100;
    start = (float)frame->start_angle_deg_100 * 0.01f * MECANUM_DEG_TO_RAD;
    end = (float)frame->end_angle_deg_100 * 0.01f * MECANUM_DEG_TO_RAD;
    step = end - start;
    if (step < 0.0f) step += TWO_PI;
    step /= (float)(LIDAR_POINT_PER_PACK - 1U);
    for (i = 0U; i < LIDAR_POINT_PER_PACK && scan_count < MAX_SCAN_POINTS; i++)
    {
        float distance = (float)frame->point[i].distance_mm;
        float angle;
        if (distance < 30.0f || distance > (float)LIDAR_SLAM_MAP_RADIUS_MM) continue;
        angle = start + step * (float)i +
                LIDAR_SLAM_MOUNT_YAW_DEG * MECANUM_DEG_TO_RAD;
        scan_points[scan_count].x_mm = (int16_t)(distance * cosf(angle));
        scan_points[scan_count].y_mm = (int16_t)(-distance * sinf(angle));
        scan_count++;
    }
}

uint16_t lidar_slam_copy_map(uint8_t *dst, uint16_t offset, uint16_t size)
{
    uint16_t available;
    if (dst == NULL || offset >= LIDAR_SLAM_MAP_CELL_COUNT) return 0U;
    available = (uint16_t)(LIDAR_SLAM_MAP_CELL_COUNT - offset);
    if (size > available) size = available;
    memcpy(dst, &lidar_slam_map.cells[offset], size);
    return size;
}

uint32_t lidar_slam_get_map_sequence(void) { return lidar_slam_map.update_count; }

uint8_t lidar_slam_pose_valid(void)
{
#if LIDAR_SLAM_ALLOW_NO_ODOM
    return 1U;
#else
    return (uint8_t)(mecanum_ctx.odometer_valid != 0U &&
                     HAL_GetTick() - mecanum_ctx.last_odometer_tick <= 200U);
#endif
}

void lidar_slam_get_map_info(int32_t *origin_x_mm, int32_t *origin_y_mm,
                             float *pose_yaw_rad)
{
    if (origin_x_mm != NULL) *origin_x_mm = lidar_slam_map.origin_x_mm;
    if (origin_y_mm != NULL) *origin_y_mm = lidar_slam_map.origin_y_mm;
    if (pose_yaw_rad != NULL) *pose_yaw_rad = lidar_slam_map.pose_yaw_rad;
}
