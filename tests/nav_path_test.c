#include "nav_path.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

lidar_slam_map_t lidar_slam_map;

static void reset_map(void)
{
    memset(&lidar_slam_map, 0, sizeof(lidar_slam_map));
    lidar_slam_map.origin_x_mm = -3000;
    lidar_slam_map.origin_y_mm = -3000;
}

static void wall(int32_t gap_low_mm, int32_t gap_high_mm)
{
    int32_t y_mm;
    uint16_t x = (uint16_t)((600 - lidar_slam_map.origin_x_mm) / 30);

    for (y_mm = -3000; y_mm < 3000; y_mm += 30)
    {
        uint16_t y = (uint16_t)((y_mm - lidar_slam_map.origin_y_mm) / 30);
        if (y_mm < gap_low_mm || y_mm > gap_high_mm)
        {
            lidar_slam_map.cells[y * 200U + x] = 100U;
        }
    }
}

int main(void)
{
    nav_mppi_point_t points[NAV_PATH_MAX_POINTS];
    uint8_t count;
    uint8_t i;
    float target_x;
    float target_y;
    uint8_t bends;

    reset_map();
    assert(nav_path_plan(0.0f, 0.0f, 1200.0f, 0.0f) == 1U);
    count = nav_path_copy(points, NAV_PATH_MAX_POINTS);
    assert(count == 2U && points[count - 1U].x_mm == 1200);

    reset_map();
    wall(450, 1050);
    assert(nav_path_plan(0.0f, 0.0f, 1200.0f, 0.0f) == 1U);
    count = nav_path_copy(points, NAV_PATH_MAX_POINTS);
    bends = 0U;
    for (i = 0U; i < count; i++)
    {
        if (points[i].y_mm > 400)
        {
            bends = 1U;
        }
    }
    assert(count > 2U && bends != 0U);
    assert(points[count - 1U].x_mm == 1200 && points[count - 1U].y_mm == 0);
    assert(nav_path_target(0.0f, 0.0f, &target_x, &target_y) == 1U);
    for (i = 1U; i < count; i++)
    {
        float dx = (float)(points[i].x_mm - points[i - 1U].x_mm);
        float dy = (float)(points[i].y_mm - points[i - 1U].y_mm);
        uint16_t steps = (uint16_t)(fmaxf(fabsf(dx), fabsf(dy)) / 30.0f) + 1U;
        uint16_t step;
        for (step = 0U; step <= steps; step++)
        {
            float x = (float)points[i - 1U].x_mm + dx * (float)step / steps;
            float y = (float)points[i - 1U].y_mm + dy * (float)step / steps;
            {
                float dx_wall = fabsf(x - 600.0f);
                float distance = dx_wall;
                if (y >= 420.0f && y <= 1080.0f)
                {
                    float dy_wall = fminf(y - 420.0f, 1080.0f - y);
                    distance = sqrtf(dx_wall * dx_wall + dy_wall * dy_wall);
                }
                if (distance < 210.0f)
                {
                    fprintf(stderr, "clearance: segment=%u x=%.1f y=%.1f d=%.1f\n",
                            i, x, y, distance);
                }
                assert(distance >= 210.0f);
            }
        }
    }

    reset_map();
    wall(3000, 3000);
    assert(nav_path_plan(0.0f, 0.0f, 1200.0f, 0.0f) == 0U);
    assert(nav_path_copy(points, NAV_PATH_MAX_POINTS) == 0U);

    reset_map();
    lidar_slam_map.cells[100U * 200U + 140U] = 100U;
    assert(nav_path_plan(0.0f, 0.0f, 1200.0f, 0.0f) == 0U);
    puts("nav_path: 4 scenarios passed");
    return 0;
}
