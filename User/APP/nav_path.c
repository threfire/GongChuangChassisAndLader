/**
 * @file nav_path.c
 * @brief 60 mm 栅格、车体膨胀和固定内存的八邻域路径搜索。
 */
#include "nav_path.h"

#include "FreeRTOS.h"
#include "task.h"
#include "lidar_slam.h"
#include <math.h>
#include <string.h>

#if NAV_RADAR_MODE != 0U
#define NAV_PATH_GRID_SIZE (LIDAR_SLAM_MAP_SIZE / 2U)
#define NAV_PATH_CELL_COUNT (NAV_PATH_GRID_SIZE * NAV_PATH_GRID_SIZE)
#define NAV_PATH_CELL_MM (LIDAR_SLAM_MAP_RESOLUTION_MM * 2U)
#define NAV_PATH_INFLATION_CELLS 4 /* 半径 240 mm：181 mm 车体半对角线及余量。 */
#define NAV_PATH_OCCUPIED_VALUE 45U
#define NAV_PATH_LOOKAHEAD_MM 450.0f
#define NAV_PATH_SHORTCUT_CELLS 48U

static uint8_t nav_path_blocked[NAV_PATH_CELL_COUNT];
static uint16_t nav_path_distance[NAV_PATH_CELL_COUNT];
static uint16_t nav_path_queue[NAV_PATH_CELL_COUNT];
static nav_mppi_point_t nav_path_work[NAV_PATH_MAX_POINTS];
static nav_mppi_point_t nav_path_smooth[NAV_PATH_MAX_POINTS];
static nav_mppi_point_t nav_path_points[NAV_PATH_MAX_POINTS];
static volatile uint8_t nav_path_count;
static int32_t nav_path_origin_x_mm;
static int32_t nav_path_origin_y_mm;

static int32_t nav_path_cell(float mm, int32_t origin_mm)
{
    return (int32_t)floorf((mm - (float)origin_mm) / (float)NAV_PATH_CELL_MM);
}

static uint8_t nav_path_free(int32_t x, int32_t y)
{
    if (x < NAV_PATH_INFLATION_CELLS ||
        y < NAV_PATH_INFLATION_CELLS ||
        x >= (int32_t)NAV_PATH_GRID_SIZE - NAV_PATH_INFLATION_CELLS ||
        y >= (int32_t)NAV_PATH_GRID_SIZE - NAV_PATH_INFLATION_CELLS)
    {
        return 0U;
    }
    return (uint8_t)(nav_path_blocked[y * (int32_t)NAV_PATH_GRID_SIZE + x] == 0U);
}

static void nav_path_snapshot(void)
{
    uint16_t x;
    uint16_t y;

    /* 地图平移与读取不能交叉，临界区只覆盖 2x2 降采样。 */
    taskENTER_CRITICAL();
    nav_path_origin_x_mm = lidar_slam_map.origin_x_mm;
    nav_path_origin_y_mm = lidar_slam_map.origin_y_mm;
    for (y = 0U; y < NAV_PATH_GRID_SIZE; y++)
    {
        for (x = 0U; x < NAV_PATH_GRID_SIZE; x++)
        {
            uint16_t raw = (uint16_t)(2U * y * LIDAR_SLAM_MAP_SIZE + 2U * x);
            uint16_t index = (uint16_t)(y * NAV_PATH_GRID_SIZE + x);
            nav_path_distance[index] =
                (uint16_t)(lidar_slam_map.cells[raw] >= NAV_PATH_OCCUPIED_VALUE ||
                           lidar_slam_map.cells[raw + 1U] >= NAV_PATH_OCCUPIED_VALUE ||
                           lidar_slam_map.cells[raw + LIDAR_SLAM_MAP_SIZE] >= NAV_PATH_OCCUPIED_VALUE ||
                           lidar_slam_map.cells[raw + LIDAR_SLAM_MAP_SIZE + 1U] >= NAV_PATH_OCCUPIED_VALUE);
        }
    }
    taskEXIT_CRITICAL();

    memset(nav_path_blocked, 0, sizeof(nav_path_blocked));
    for (y = 0U; y < NAV_PATH_GRID_SIZE; y++)
    {
        for (x = 0U; x < NAV_PATH_GRID_SIZE; x++)
        {
            int32_t dx;
            int32_t dy;
            if (nav_path_distance[y * NAV_PATH_GRID_SIZE + x] == 0U)
            {
                continue;
            }
            for (dy = -NAV_PATH_INFLATION_CELLS; dy <= NAV_PATH_INFLATION_CELLS; dy++)
            {
                for (dx = -NAV_PATH_INFLATION_CELLS; dx <= NAV_PATH_INFLATION_CELLS; dx++)
                {
                    int32_t nx = (int32_t)x + dx;
                    int32_t ny = (int32_t)y + dy;
                    if (dx * dx + dy * dy <=
                            NAV_PATH_INFLATION_CELLS * NAV_PATH_INFLATION_CELLS &&
                        nx >= 0 && ny >= 0 &&
                        nx < (int32_t)NAV_PATH_GRID_SIZE &&
                        ny < (int32_t)NAV_PATH_GRID_SIZE)
                    {
                        nav_path_blocked[ny * (int32_t)NAV_PATH_GRID_SIZE + nx] = 1U;
                    }
                }
            }
        }
    }
    memset(nav_path_distance, 0xFF, sizeof(nav_path_distance));
}

static void nav_path_point(uint16_t index, float *x_mm, float *y_mm)
{
    *x_mm = (float)nav_path_origin_x_mm +
            ((float)(index % NAV_PATH_GRID_SIZE) + 0.5f) * NAV_PATH_CELL_MM;
    *y_mm = (float)nav_path_origin_y_mm +
            ((float)(index / NAV_PATH_GRID_SIZE) + 0.5f) * NAV_PATH_CELL_MM;
}

static uint8_t nav_path_line_clear(float x0, float y0, float x1, float y1)
{
    float dx = x1 - x0;
    float dy = y1 - y0;
    uint16_t steps = (uint16_t)(fmaxf(fabsf(dx), fabsf(dy)) /
                                LIDAR_SLAM_MAP_RESOLUTION_MM) + 1U;
    uint16_t step;

    for (step = 0U; step <= steps; step++)
    {
        float fraction = (float)step / (float)steps;
        if (nav_path_free(nav_path_cell(x0 + fraction * dx, nav_path_origin_x_mm),
                          nav_path_cell(y0 + fraction * dy, nav_path_origin_y_mm)) == 0U)
        {
            return 0U;
        }
    }
    return 1U;
}

static uint8_t nav_path_publish(uint16_t raw_count, float goal_x_mm, float goal_y_mm)
{
    uint16_t current = 0U;
    uint8_t count = 1U;

    while (current + 1U < raw_count)
    {
        uint16_t candidate = current + NAV_PATH_SHORTCUT_CELLS;
        uint16_t selected = current + 1U;
        float x0 = (float)nav_path_work[count - 1U].x_mm;
        float y0 = (float)nav_path_work[count - 1U].y_mm;

        if (candidate >= raw_count)
        {
            candidate = raw_count - 1U;
        }
        for (;;)
        {
            float x1;
            float y1;
            nav_path_point(nav_path_queue[candidate], &x1, &y1);
            if (nav_path_line_clear(x0, y0, x1, y1) != 0U)
            {
                selected = candidate;
                break;
            }
            if (candidate == current + 1U)
            {
                break;
            }
            candidate--;
        }
        if (count >= NAV_PATH_MAX_POINTS)
        {
            return 0U;
        }
        if (selected == raw_count - 1U)
        {
            if (nav_path_line_clear(x0, y0, goal_x_mm, goal_y_mm) == 0U)
            {
                return 0U;
            }
            nav_path_work[count].x_mm = (int32_t)goal_x_mm;
            nav_path_work[count].y_mm = (int32_t)goal_y_mm;
        }
        else
        {
            float px;
            float py;
            nav_path_point(nav_path_queue[selected], &px, &py);
            nav_path_work[count].x_mm = (int32_t)px;
            nav_path_work[count].y_mm = (int32_t)py;
        }
        count++;
        current = selected;
    }
    {
        uint8_t smooth_count = 1U;
        uint8_t i;
        nav_path_smooth[0] = nav_path_work[0];

        for (i = 1U; i + 1U < count; i++)
        {
            float px = (float)nav_path_work[i - 1U].x_mm;
            float py = (float)nav_path_work[i - 1U].y_mm;
            float cx = (float)nav_path_work[i].x_mm;
            float cy = (float)nav_path_work[i].y_mm;
            float nx = (float)nav_path_work[i + 1U].x_mm;
            float ny = (float)nav_path_work[i + 1U].y_mm;
            float in_x = cx - px;
            float in_y = cy - py;
            float out_x = nx - cx;
            float out_y = ny - cy;
            float in_length = sqrtf(in_x * in_x + in_y * in_y);
            float out_length = sqrtf(out_x * out_x + out_y * out_y);
            nav_mppi_point_t curve[5];
            uint8_t j;
            uint8_t clear = 1U;

            if (in_length < 60.0f || out_length < 60.0f ||
                smooth_count + 5U + count - i - 1U > NAV_PATH_MAX_POINTS)
            {
                nav_path_smooth[smooth_count++] = nav_path_work[i];
                continue;
            }
            in_x = cx - in_x / in_length * fminf(120.0f, in_length * 0.25f);
            in_y = cy - in_y / in_length * fminf(120.0f, in_length * 0.25f);
            out_x = cx + out_x / out_length * fminf(120.0f, out_length * 0.25f);
            out_y = cy + out_y / out_length * fminf(120.0f, out_length * 0.25f);
            for (j = 0U; j < 5U; j++)
            {
                float t = (float)j * 0.25f;
                float a = (1.0f - t) * (1.0f - t);
                float b = 2.0f * (1.0f - t) * t;
                float c = t * t;
                curve[j].x_mm = (int32_t)(a * in_x + b * cx + c * out_x);
                curve[j].y_mm = (int32_t)(a * in_y + b * cy + c * out_y);
                if (nav_path_line_clear(j == 0U ?
                                            (float)nav_path_smooth[smooth_count - 1U].x_mm :
                                            (float)curve[j - 1U].x_mm,
                                        j == 0U ?
                                            (float)nav_path_smooth[smooth_count - 1U].y_mm :
                                            (float)curve[j - 1U].y_mm,
                                        (float)curve[j].x_mm,
                                        (float)curve[j].y_mm) == 0U)
                {
                    clear = 0U;
                    break;
                }
            }
            if (clear != 0U &&
                nav_path_line_clear((float)curve[4].x_mm, (float)curve[4].y_mm,
                                    nx, ny) != 0U)
            {
                memcpy(&nav_path_smooth[smooth_count], curve, sizeof(curve));
                smooth_count += 5U;
            }
            else
            {
                nav_path_smooth[smooth_count++] = nav_path_work[i];
            }
        }
        nav_path_smooth[smooth_count++] = nav_path_work[count - 1U];
        taskENTER_CRITICAL();
        memcpy(nav_path_points, nav_path_smooth,
               (uint32_t)smooth_count * sizeof(nav_mppi_point_t));
        nav_path_count = smooth_count;
    }
    taskEXIT_CRITICAL();
    return 1U;
}

void nav_path_reset(void)
{
    taskENTER_CRITICAL();
    nav_path_count = 0U;
    taskEXIT_CRITICAL();
}

uint8_t nav_path_plan(float x_mm, float y_mm,
                      float goal_x_mm, float goal_y_mm)
{
    static const int8_t neighbor[8][2] = {
        {-1, 0}, {1, 0}, {0, -1}, {0, 1},
        {-1, -1}, {-1, 1}, {1, -1}, {1, 1}
    };
    int32_t start_x;
    int32_t start_y;
    int32_t goal_x;
    int32_t goal_y;
    uint16_t start;
    uint16_t goal;
    uint16_t head = 0U;
    uint16_t tail = 0U;
    uint16_t raw_count = 0U;

    nav_path_reset();
    nav_path_snapshot();
    start_x = nav_path_cell(x_mm, nav_path_origin_x_mm);
    start_y = nav_path_cell(y_mm, nav_path_origin_y_mm);
    goal_x = nav_path_cell(goal_x_mm, nav_path_origin_x_mm);
    goal_y = nav_path_cell(goal_y_mm, nav_path_origin_y_mm);
    if (nav_path_free(start_x, start_y) == 0U ||
        nav_path_free(goal_x, goal_y) == 0U)
    {
        return 0U;
    }
    start = (uint16_t)(start_y * NAV_PATH_GRID_SIZE + start_x);
    goal = (uint16_t)(goal_y * NAV_PATH_GRID_SIZE + goal_x);
    nav_path_queue[tail++] = goal;
    nav_path_distance[goal] = 0U;
    while (head < tail && nav_path_distance[start] == UINT16_MAX)
    {
        uint16_t current = nav_path_queue[head++];
        int32_t cx = current % NAV_PATH_GRID_SIZE;
        int32_t cy = current / NAV_PATH_GRID_SIZE;
        uint8_t i;

        for (i = 0U; i < 8U; i++)
        {
            int32_t nx = cx + neighbor[i][0];
            int32_t ny = cy + neighbor[i][1];
            uint16_t next;
            if (nav_path_free(nx, ny) == 0U ||
                (i >= 4U &&
                 (nav_path_free(nx, cy) == 0U || nav_path_free(cx, ny) == 0U)))
            {
                continue;
            }
            next = (uint16_t)(ny * NAV_PATH_GRID_SIZE + nx);
            if (nav_path_distance[next] != UINT16_MAX)
            {
                continue;
            }
            nav_path_distance[next] = (uint16_t)(nav_path_distance[current] + 1U);
            nav_path_queue[tail++] = next;
        }
    }
    if (nav_path_distance[start] == UINT16_MAX)
    {
        return 0U;
    }

    nav_path_queue[raw_count++] = start;
    while (start != goal && raw_count < NAV_PATH_CELL_COUNT)
    {
        uint8_t i;
        uint16_t next = start;
        uint16_t best = nav_path_distance[start];
        int32_t cx = start % NAV_PATH_GRID_SIZE;
        int32_t cy = start / NAV_PATH_GRID_SIZE;

        for (i = 0U; i < 8U; i++)
        {
            int32_t nx = cx + neighbor[i][0];
            int32_t ny = cy + neighbor[i][1];
            uint16_t index;
            if (nav_path_free(nx, ny) == 0U ||
                (i >= 4U &&
                 (nav_path_free(nx, cy) == 0U || nav_path_free(cx, ny) == 0U)))
            {
                continue;
            }
            index = (uint16_t)(ny * NAV_PATH_GRID_SIZE + nx);
            if (nav_path_distance[index] < best)
            {
                best = nav_path_distance[index];
                next = index;
            }
        }
        if (next == start)
        {
            return 0U;
        }
        start = next;
        nav_path_queue[raw_count++] = start;
    }
    if (start != goal)
    {
        return 0U;
    }
    nav_path_work[0].x_mm = (int32_t)x_mm;
    nav_path_work[0].y_mm = (int32_t)y_mm;
    if (raw_count == 1U)
    {
        nav_path_work[1].x_mm = (int32_t)goal_x_mm;
        nav_path_work[1].y_mm = (int32_t)goal_y_mm;
        raw_count = 2U;
        nav_path_queue[1] = goal;
    }
    return nav_path_publish(raw_count, goal_x_mm, goal_y_mm);
}

uint8_t nav_path_target(float x_mm, float y_mm,
                        float *target_x_mm, float *target_y_mm)
{
    float nearest = 3.402823466e+38f;
    float progress = 0.0f;
    float lookahead_mm = NAV_PATH_LOOKAHEAD_MM;
    uint8_t nearest_index = 0U;
    uint8_t target_found = 0U;
    uint8_t count = nav_path_count;
    uint8_t i;

    if (target_x_mm == NULL || target_y_mm == NULL || count < 2U)
    {
        return 0U;
    }
    for (i = 0U; i + 1U < count; i++)
    {
        float ax = (float)nav_path_points[i].x_mm;
        float ay = (float)nav_path_points[i].y_mm;
        float dx = (float)nav_path_points[i + 1U].x_mm - ax;
        float dy = (float)nav_path_points[i + 1U].y_mm - ay;
        float length2 = dx * dx + dy * dy;
        float t = length2 > 0.0f ?
                  fmaxf(0.0f, fminf(1.0f, ((x_mm - ax) * dx + (y_mm - ay) * dy) /
                                             length2)) : 0.0f;
        float error_x = x_mm - ax - t * dx;
        float error_y = y_mm - ay - t * dy;
        float error2 = error_x * error_x + error_y * error_y;
        if (error2 < nearest)
        {
            nearest = error2;
            nearest_index = i;
            progress = t;
        }
    }
    for (i = nearest_index; i + 1U < count; i++)
    {
        float ax = (float)nav_path_points[i].x_mm;
        float ay = (float)nav_path_points[i].y_mm;
        float dx = (float)nav_path_points[i + 1U].x_mm - ax;
        float dy = (float)nav_path_points[i + 1U].y_mm - ay;
        float length = sqrtf(dx * dx + dy * dy);
        float remaining = length * (1.0f - progress);

        if (length <= 0.001f)
        {
            progress = 0.0f;
            continue;
        }
        if (remaining >= lookahead_mm)
        {
            float fraction = progress + lookahead_mm / length;
            *target_x_mm = ax + fraction * dx;
            *target_y_mm = ay + fraction * dy;
            target_found = 1U;
            break;
        }
        lookahead_mm -= remaining;
        progress = 0.0f;
        if (i + 2U >= count)
        {
            break;
        }
    }
    if (target_found == 0U)
    {
        *target_x_mm = (float)nav_path_points[count - 1U].x_mm;
        *target_y_mm = (float)nav_path_points[count - 1U].y_mm;
    }
    if (nav_path_line_clear(x_mm, y_mm, *target_x_mm, *target_y_mm) == 0U)
    {
        uint8_t visible = 0U;
        float visible_x = 0.0f;
        float visible_y = 0.0f;
        for (i = nearest_index + 1U; i < count; i++)
        {
            float px = (float)nav_path_points[i].x_mm;
            float py = (float)nav_path_points[i].y_mm;
            if (nav_path_line_clear(x_mm, y_mm, px, py) == 0U)
            {
                break;
            }
            if ((px - x_mm) * (px - x_mm) +
                (py - y_mm) * (py - y_mm) >= 3600.0f)
            {
                visible = 1U;
                visible_x = px;
                visible_y = py;
            }
        }
        if (visible != 0U)
        {
            *target_x_mm = visible_x;
            *target_y_mm = visible_y;
        }
    }
    return 1U;
}

uint8_t nav_path_copy(nav_mppi_point_t *points, uint8_t capacity)
{
    uint8_t count;

    if (points == NULL || capacity == 0U)
    {
        return 0U;
    }
    taskENTER_CRITICAL();
    count = nav_path_count;
    if (count > capacity)
    {
        count = capacity;
    }
    memcpy(points, nav_path_points, (uint32_t)count * sizeof(nav_mppi_point_t));
    taskEXIT_CRITICAL();
    return count;
}
#endif /* NAV_RADAR_MODE */
