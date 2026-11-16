/**
 * @file nav_mppi.c
 * @brief 固定缓存的简化 MPPI 局部导航与动态障碍物避障实现。
 *
 * 轨迹逐条计算，运行时只保存控制序列和代价数组，地图直接读取片上栅格 SRAM。
 */
#include "nav_mppi.h"

#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "task.h"
#include "lidar_slam.h"
#include "nav_static_obstacle.h"
#include "nav_path.h"
#include "mecanum_chassis.h"
#include <math.h>
#include <string.h>

#define NAV_MPPI_SAMPLE_COUNT 32U
#define NAV_MPPI_HORIZON 40U
#define NAV_MPPI_ITERATIONS 2U
#define NAV_MPPI_PERIOD_MS 50U
#define NAV_MPPI_DT_S 0.05f
#define NAV_MPPI_MAX_SPEED_MPS 0.30f
#define NAV_MPPI_MAX_WZ_RAD_S 0.0f
#define NAV_MPPI_NOISE_V_MPS 0.12f
#define NAV_MPPI_NOISE_MEMORY 0.90f
#define NAV_MPPI_NOISE_INPUT 0.45f
#define NAV_MPPI_TEMPERATURE 8.0f
#define NAV_MPPI_GOAL_TOLERANCE_MM 30.0f
#define NAV_MPPI_GOAL_STOP_SPEED_MPS 0.03f
#define NAV_MPPI_GOAL_SPEED_KD 0.65f
#define NAV_MPPI_BRAKE_ACCEL_MPS2 0.35f
#define NAV_MPPI_OCCUPIED_THRESHOLD 80U
#define NAV_MPPI_RISK_THRESHOLD 45U
#define NAV_MPPI_OUTSIDE_COST 1500.0f
#define NAV_MPPI_OCCUPIED_COST 1200.0f
#define NAV_MPPI_RISK_COST 18.0f
#define NAV_MPPI_GOAL_COST 3.0f
#define NAV_MPPI_TERMINAL_GOAL_COST 80.0f
#define NAV_MPPI_TERMINAL_SPEED_COST 8.0f
#define NAV_MPPI_CONTROL_COST 0.12f
#define NAV_MPPI_SMOOTH_COST 40.0f
#define NAV_MPPI_GOAL_KP 1.2f
#define NAV_MPPI_PI 3.14159265359f
#define NAV_MPPI_TWO_PI 6.28318530718f
#define NAV_MPPI_GUARD_STEPS 6U
#define NAV_MPPI_GUARD_DT_S 0.05f
#define NAV_MPPI_GUARD_ACCEL_MPS2 0.60f
#define NAV_MPPI_FRONT_STOP_DISTANCE_MM 360U
#define NAV_MPPI_PATH_PERIOD_MS 500U

/* 当前底盘坐标约定：车体前方为 vx<0，目标在世界 +X 方向时需要 vx>0。 */

typedef struct
{
    float vx_mps;
    float vy_mps;
    float wz_rad_s;
} nav_control_t;

static nav_control_t nav_nominal[NAV_MPPI_HORIZON];
static nav_control_t nav_sample[NAV_MPPI_HORIZON];
static nav_control_t nav_weighted_sum[NAV_MPPI_HORIZON];
static nav_mppi_point_t nav_trajectory[NAV_MPPI_HORIZON];
static nav_mppi_point_t nav_trajectory_work[NAV_MPPI_HORIZON];
static float nav_cost[NAV_MPPI_SAMPLE_COUNT];
static volatile int32_t nav_goal_x_mm;
static volatile int32_t nav_goal_y_mm;
static volatile uint8_t nav_goal_valid;
static volatile uint8_t nav_goal_reached;
static volatile uint8_t nav_goal_braking;
static volatile uint8_t nav_command_valid;
static volatile uint32_t nav_goal_generation;
static volatile float nav_command_vx_mps;
static volatile float nav_command_vy_mps;
static volatile float nav_command_wz_rad_s;
static volatile uint8_t nav_trajectory_count;
#if NAV_RADAR_MODE != 0U
static uint32_t nav_applied_generation;
#endif
#if NAV_RADAR_MODE != 0U
static uint32_t nav_random_state;
static uint32_t nav_path_last_tick;
static uint32_t nav_path_map_sequence;
static uint8_t nav_mppi_active;
#endif

#if NAV_RADAR_MODE != 0U
static float nav_clampf(float value, float min_value, float max_value)
{
    if (value < min_value)
    {
        return min_value;
    }
    if (value > max_value)
    {
        return max_value;
    }
    return value;
}

static float nav_angle_wrap(float angle_rad)
{
    while (angle_rad > NAV_MPPI_PI)
    {
        angle_rad -= NAV_MPPI_TWO_PI;
    }
    while (angle_rad < -NAV_MPPI_PI)
    {
        angle_rad += NAV_MPPI_TWO_PI;
    }
    return angle_rad;
}

static uint32_t nav_random_u32(void)
{
    nav_random_state = nav_random_state * 1664525UL + 1013904223UL;
    return nav_random_state;
}

static float nav_random_unit(void)
{
    return (float)(nav_random_u32() & 0xFFFFU) / 65535.0f * 2.0f - 1.0f;
}

static uint8_t nav_map_cell_mm(float x_mm, float y_mm, uint8_t *cell_value)
{
    int32_t cell_x;
    int32_t cell_y;
    uint16_t index;

    if (cell_value == NULL)
    {
        return 0U;
    }
    cell_x = (int32_t)floorf((x_mm - (float)lidar_slam_map.origin_x_mm) /
                             (float)LIDAR_SLAM_MAP_RESOLUTION_MM);
    cell_y = (int32_t)floorf((y_mm - (float)lidar_slam_map.origin_y_mm) /
                             (float)LIDAR_SLAM_MAP_RESOLUTION_MM);
    if (cell_x < 0 || cell_x >= (int32_t)LIDAR_SLAM_MAP_SIZE ||
        cell_y < 0 || cell_y >= (int32_t)LIDAR_SLAM_MAP_SIZE)
    {
        return 0U;
    }
    index = (uint16_t)(cell_y * (int32_t)LIDAR_SLAM_MAP_SIZE + cell_x);
    *cell_value = lidar_slam_map.cells[index];
    return 1U;
}

static float nav_obstacle_cost(float x_mm, float y_mm)
{
    static const int16_t footprint[9][2] = {
        {0, 0}, {190, 0}, {-190, 0}, {0, 190}, {0, -190},
        {135, 135}, {135, -135}, {-135, 135}, {-135, -135}
    };
    uint8_t i;
    uint8_t cell_value;
    uint8_t max_value = 0U;

    for (i = 0U; i < 9U; i++)
    {
        if (nav_map_cell_mm(x_mm + (float)footprint[i][0],
                            y_mm + (float)footprint[i][1], &cell_value) == 0U)
        {
            return NAV_MPPI_OUTSIDE_COST;
        }
        if (cell_value > max_value)
        {
            max_value = cell_value;
        }
    }
    if (max_value >= NAV_MPPI_OCCUPIED_THRESHOLD)
    {
        return NAV_MPPI_OCCUPIED_COST;
    }
    if (max_value >= NAV_MPPI_RISK_THRESHOLD)
    {
        return NAV_MPPI_RISK_COST * (float)(max_value - NAV_MPPI_RISK_THRESHOLD + 1U);
    }
    return 0.0f;
}

static float nav_rate_limit(float current, float target)
{
    float max_delta = NAV_MPPI_GUARD_ACCEL_MPS2 *
                      ((float)NAV_MPPI_PERIOD_MS * 0.001f);
    float delta = target - current;

    if (delta > max_delta)
    {
        return current + max_delta;
    }
    if (delta < -max_delta)
    {
        return current - max_delta;
    }
    return target;
}

static nav_control_t nav_goal_control(float x_mm, float y_mm, float yaw_rad,
                                      float goal_x_mm, float goal_y_mm,
                                      float vx_mps, float vy_mps)
{
    nav_control_t control = {0.0f, 0.0f, 0.0f};
    float dx_mm = goal_x_mm - x_mm;
    float dy_mm = goal_y_mm - y_mm;
    float distance_mm = sqrtf(dx_mm * dx_mm + dy_mm * dy_mm);
    float speed_mps;
    float speed_limit_mps;
    float scale;

    if (distance_mm <= NAV_MPPI_GOAL_TOLERANCE_MM)
    {
        return control;
    }
    control.vx_mps = NAV_MPPI_GOAL_KP * 0.001f *
                     (cosf(yaw_rad) * dx_mm + sinf(yaw_rad) * dy_mm) -
                     NAV_MPPI_GOAL_SPEED_KD * vx_mps;
    control.vy_mps = NAV_MPPI_GOAL_KP * 0.001f *
                     (-sinf(yaw_rad) * dx_mm + cosf(yaw_rad) * dy_mm) -
                     NAV_MPPI_GOAL_SPEED_KD * vy_mps;
    speed_mps = sqrtf(control.vx_mps * control.vx_mps +
                      control.vy_mps * control.vy_mps);
    speed_limit_mps = sqrtf(2.0f * NAV_MPPI_BRAKE_ACCEL_MPS2 *
                            (distance_mm - NAV_MPPI_GOAL_TOLERANCE_MM) * 0.001f);
    if (speed_limit_mps > NAV_MPPI_MAX_SPEED_MPS)
    {
        speed_limit_mps = NAV_MPPI_MAX_SPEED_MPS;
    }
    if (speed_mps > speed_limit_mps)
    {
        scale = speed_limit_mps / speed_mps;
        control.vx_mps *= scale;
        control.vy_mps *= scale;
    }
    return control;
}

static void nav_seed_nominal(float x_mm, float y_mm, float yaw_rad,
                             float goal_x_mm, float goal_y_mm)
{
    uint8_t step;
    float vx_mps = mecanum_ctx.odometer_vx_body_mps;
    float vy_mps = mecanum_ctx.odometer_vy_body_mps;

    for (step = 0U; step < NAV_MPPI_HORIZON; step++)
    {
        nav_nominal[step] = nav_goal_control(x_mm, y_mm, yaw_rad,
                                              goal_x_mm, goal_y_mm,
                                              vx_mps, vy_mps);
        nav_nominal[step].vx_mps = nav_rate_limit(step == 0U ? nav_command_vx_mps :
                                                 nav_nominal[step - 1U].vx_mps,
                                                 nav_nominal[step].vx_mps);
        nav_nominal[step].vy_mps = nav_rate_limit(step == 0U ? nav_command_vy_mps :
                                                 nav_nominal[step - 1U].vy_mps,
                                                 nav_nominal[step].vy_mps);
        vx_mps = nav_nominal[step].vx_mps;
        vy_mps = nav_nominal[step].vy_mps;
        x_mm += (nav_nominal[step].vx_mps * cosf(yaw_rad) -
                 nav_nominal[step].vy_mps * sinf(yaw_rad)) * NAV_MPPI_DT_S * 1000.0f;
        y_mm += (nav_nominal[step].vx_mps * sinf(yaw_rad) +
                 nav_nominal[step].vy_mps * cosf(yaw_rad)) * NAV_MPPI_DT_S * 1000.0f;
    }
}

static uint8_t nav_direct_path_clear(float x_mm, float y_mm,
                                     float goal_x_mm, float goal_y_mm)
{
    float dx_mm = goal_x_mm - x_mm;
    float dy_mm = goal_y_mm - y_mm;
    uint8_t steps = (uint8_t)(sqrtf(dx_mm * dx_mm + dy_mm * dy_mm) / 50.0f) + 1U;
    uint8_t step;

    for (step = 1U; step <= steps; step++)
    {
        float fraction = (float)step / (float)steps;
        if (nav_obstacle_cost(x_mm + fraction * dx_mm,
                              y_mm + fraction * dy_mm) > 0.0f)
        {
            return 0U;
        }
    }
    return 1U;
}

static float nav_command_path_cost(float vx_mps, float vy_mps, float wz_rad_s)
{
    uint8_t step;
    float x_mm;
    float y_mm;
    float yaw_rad;
    float world_vx_mps;
    float world_vy_mps;
    float obstacle_cost;
    float max_cost = 0.0f;

    lidar_slam_get_navigation_pose(&x_mm, &y_mm, &yaw_rad);
    for (step = 0U; step < NAV_MPPI_GUARD_STEPS; step++)
    {
        world_vx_mps = vx_mps * cosf(yaw_rad) - vy_mps * sinf(yaw_rad);
        world_vy_mps = vx_mps * sinf(yaw_rad) + vy_mps * cosf(yaw_rad);
        x_mm += world_vx_mps * NAV_MPPI_GUARD_DT_S * 1000.0f;
        y_mm += world_vy_mps * NAV_MPPI_GUARD_DT_S * 1000.0f;
        yaw_rad = nav_angle_wrap(yaw_rad + wz_rad_s * NAV_MPPI_GUARD_DT_S);
        obstacle_cost = nav_obstacle_cost(x_mm, y_mm);
        if (obstacle_cost > max_cost)
        {
            max_cost = obstacle_cost;
        }
    }
    return max_cost;
}

static void nav_collision_guard(float *vx_mps, float *vy_mps, float *wz_rad_s)
{
    uint16_t front_min_distance_mm;
    float current_cost;

    front_min_distance_mm = lidar_slam_get_front_min_distance_mm();
    current_cost = nav_command_path_cost(*vx_mps, *vy_mps, *wz_rad_s);
    if (current_cost < NAV_MPPI_OCCUPIED_COST &&
        !(*vx_mps < -0.02f && front_min_distance_mm <= NAV_MPPI_FRONT_STOP_DISTANCE_MM))
    {
        return;
    }
    if (fabsf(*vy_mps) > 0.02f &&
        nav_command_path_cost(0.0f, *vy_mps, 0.0f) < NAV_MPPI_OCCUPIED_COST)
    {
        *vx_mps = 0.0f;
        *wz_rad_s = 0.0f;
        return;
    }
    *vx_mps = 0.0f;
    *vy_mps = 0.0f;
    *wz_rad_s = 0.0f;
}

static nav_control_t nav_sample_control(uint8_t step, float *noise_vx_mps,
                                         float *noise_vy_mps)
{
    nav_control_t control;

    *noise_vx_mps = NAV_MPPI_NOISE_MEMORY * *noise_vx_mps +
                    NAV_MPPI_NOISE_INPUT * nav_random_unit() * NAV_MPPI_NOISE_V_MPS;
    *noise_vy_mps = NAV_MPPI_NOISE_MEMORY * *noise_vy_mps +
                    NAV_MPPI_NOISE_INPUT * nav_random_unit() * NAV_MPPI_NOISE_V_MPS;
    control.vx_mps = nav_clampf(nav_nominal[step].vx_mps + *noise_vx_mps,
                                -NAV_MPPI_MAX_SPEED_MPS, NAV_MPPI_MAX_SPEED_MPS);
    control.vy_mps = nav_clampf(nav_nominal[step].vy_mps + *noise_vy_mps,
                                -NAV_MPPI_MAX_SPEED_MPS, NAV_MPPI_MAX_SPEED_MPS);
    control.vx_mps = nav_rate_limit(step == 0U ? nav_command_vx_mps :
                                    nav_sample[step - 1U].vx_mps, control.vx_mps);
    control.vy_mps = nav_rate_limit(step == 0U ? nav_command_vy_mps :
                                    nav_sample[step - 1U].vy_mps, control.vy_mps);
    control.wz_rad_s = 0.0f;
    return control;
}

static float nav_rollout_cost(const nav_control_t *sample,
                              float x_mm, float y_mm, float yaw_rad,
                              float goal_x_mm, float goal_y_mm)
{
    uint8_t step;
    float cost = 0.0f;
    float dx_mm;
    float dy_mm;
    float distance_m;
    float world_vx_mps;
    float world_vy_mps;
    float obstacle_cost;

    for (step = 0U; step < NAV_MPPI_HORIZON; step++)
    {
        world_vx_mps = sample[step].vx_mps * cosf(yaw_rad) -
                       sample[step].vy_mps * sinf(yaw_rad);
        world_vy_mps = sample[step].vx_mps * sinf(yaw_rad) +
                       sample[step].vy_mps * cosf(yaw_rad);
        x_mm += world_vx_mps * NAV_MPPI_DT_S * 1000.0f;
        y_mm += world_vy_mps * NAV_MPPI_DT_S * 1000.0f;
        yaw_rad = nav_angle_wrap(yaw_rad + sample[step].wz_rad_s * NAV_MPPI_DT_S);
        dx_mm = goal_x_mm - x_mm;
        dy_mm = goal_y_mm - y_mm;
        distance_m = sqrtf(dx_mm * dx_mm + dy_mm * dy_mm) * 0.001f;
        obstacle_cost = nav_obstacle_cost(x_mm, y_mm);
        cost += NAV_MPPI_GOAL_COST * distance_m + obstacle_cost;
        cost += NAV_MPPI_CONTROL_COST *
                (sample[step].vx_mps * sample[step].vx_mps +
                 sample[step].vy_mps * sample[step].vy_mps +
                 0.20f * sample[step].wz_rad_s * sample[step].wz_rad_s);
        if (step != 0U)
        {
            cost += NAV_MPPI_SMOOTH_COST *
                    ((sample[step].vx_mps - sample[step - 1U].vx_mps) *
                     (sample[step].vx_mps - sample[step - 1U].vx_mps) +
                     (sample[step].vy_mps - sample[step - 1U].vy_mps) *
                     (sample[step].vy_mps - sample[step - 1U].vy_mps));
        }
    }
    dx_mm = goal_x_mm - x_mm;
    dy_mm = goal_y_mm - y_mm;
    cost += NAV_MPPI_TERMINAL_GOAL_COST * sqrtf(dx_mm * dx_mm + dy_mm * dy_mm) * 0.001f;
    cost += NAV_MPPI_TERMINAL_SPEED_COST *
            (sample[NAV_MPPI_HORIZON - 1U].vx_mps * sample[NAV_MPPI_HORIZON - 1U].vx_mps +
             sample[NAV_MPPI_HORIZON - 1U].vy_mps * sample[NAV_MPPI_HORIZON - 1U].vy_mps);
    return cost;
}

static void nav_store_trajectory(float x_mm, float y_mm, float yaw_rad,
                                 float goal_x_mm, float goal_y_mm)
{
    uint8_t step;
    uint8_t count = 0U;
    float world_vx_mps;
    float world_vy_mps;
    float dx_mm;
    float dy_mm;

    for (step = 0U; step < NAV_MPPI_HORIZON; step++)
    {
        world_vx_mps = nav_nominal[step].vx_mps * cosf(yaw_rad) -
                       nav_nominal[step].vy_mps * sinf(yaw_rad);
        world_vy_mps = nav_nominal[step].vx_mps * sinf(yaw_rad) +
                       nav_nominal[step].vy_mps * cosf(yaw_rad);
        x_mm += world_vx_mps * NAV_MPPI_DT_S * 1000.0f;
        y_mm += world_vy_mps * NAV_MPPI_DT_S * 1000.0f;
        yaw_rad = nav_angle_wrap(yaw_rad + nav_nominal[step].wz_rad_s * NAV_MPPI_DT_S);
        nav_trajectory_work[step].x_mm = (int32_t)x_mm;
        nav_trajectory_work[step].y_mm = (int32_t)y_mm;
        count = step + 1U;
        dx_mm = goal_x_mm - x_mm;
        dy_mm = goal_y_mm - y_mm;
        if (dx_mm * dx_mm + dy_mm * dy_mm <=
            NAV_MPPI_GOAL_TOLERANCE_MM * NAV_MPPI_GOAL_TOLERANCE_MM)
        {
            break;
        }
    }
    taskENTER_CRITICAL();
    memcpy(nav_trajectory, nav_trajectory_work, (uint32_t)count * sizeof(nav_mppi_point_t));
    nav_trajectory_count = count;
    taskEXIT_CRITICAL();
}

static void nav_mppi_plan(void)
{
    float x_mm;
    float y_mm;
    float yaw_rad;
    float goal_x_mm;
    float goal_y_mm;
    float target_x_mm;
    float target_y_mm;
    float min_cost;
    float weight_sum;
    float weight;
    uint32_t random_seed;
    float noise_vx_mps;
    float noise_vy_mps;
    float dx_mm;
    float dy_mm;
    uint32_t generation;
    uint32_t map_sequence;
    uint8_t iteration;
    uint8_t sample_index;
    uint8_t step;

    lidar_slam_get_navigation_pose(&x_mm, &y_mm, &yaw_rad);
    goal_x_mm = (float)nav_goal_x_mm;
    goal_y_mm = (float)nav_goal_y_mm;
    generation = nav_goal_generation;
    if (generation != nav_applied_generation)
    {
        nav_path_reset();
        nav_path_last_tick = 0U;
        nav_mppi_active = 0U;
        nav_goal_reached = 0U;
        nav_goal_braking = 0U;
        nav_applied_generation = generation;
    }
    dx_mm = goal_x_mm - x_mm;
    dy_mm = goal_y_mm - y_mm;
    if (dx_mm * dx_mm + dy_mm * dy_mm <=
        NAV_MPPI_GOAL_TOLERANCE_MM * NAV_MPPI_GOAL_TOLERANCE_MM)
    {
        nav_goal_braking = 1U;
    }
    if (nav_goal_reached != 0U || nav_goal_braking != 0U)
    {
        memset(nav_nominal, 0, sizeof(nav_nominal));
        nav_trajectory_count = 0U;
        nav_command_vx_mps = 0.0f;
        nav_command_vy_mps = 0.0f;
        nav_command_wz_rad_s = 0.0f;
        if (nav_goal_reached == 0U &&
            sqrtf(mecanum_ctx.odometer_vx_world_mps *
                  mecanum_ctx.odometer_vx_world_mps +
                  mecanum_ctx.odometer_vy_world_mps *
                  mecanum_ctx.odometer_vy_world_mps) <= NAV_MPPI_GOAL_STOP_SPEED_MPS)
        {
            if (dx_mm * dx_mm + dy_mm * dy_mm <=
                NAV_MPPI_GOAL_TOLERANCE_MM * NAV_MPPI_GOAL_TOLERANCE_MM)
            {
                nav_goal_reached = 1U;
            }
            else
            {
                nav_goal_braking = 0U;
            }
        }
        nav_command_valid = 1U;
        return;
    }

    map_sequence = lidar_slam_get_map_sequence();
    if (map_sequence != 0U &&
        (nav_path_last_tick == 0U ||
         (map_sequence != nav_path_map_sequence &&
          HAL_GetTick() - nav_path_last_tick >= NAV_MPPI_PATH_PERIOD_MS)))
    {
        nav_path_plan(x_mm, y_mm, goal_x_mm, goal_y_mm);
        nav_mppi_active = 0U;
        nav_path_map_sequence = map_sequence;
        nav_path_last_tick = HAL_GetTick();
    }
    if (nav_path_target(x_mm, y_mm, &target_x_mm, &target_y_mm) == 0U)
    {
        nav_mppi_active = 0U;
        nav_command_vx_mps = 0.0f;
        nav_command_vy_mps = 0.0f;
        nav_command_wz_rad_s = 0.0f;
        nav_command_valid = 1U;
        nav_trajectory_count = 0U;
        return;
    }

    if (nav_direct_path_clear(x_mm, y_mm, target_x_mm, target_y_mm) != 0U)
    {
        nav_mppi_active = 0U;
        nav_seed_nominal(x_mm, y_mm, yaw_rad, target_x_mm, target_y_mm);
        nav_store_trajectory(x_mm, y_mm, yaw_rad, target_x_mm, target_y_mm);
        nav_command_vx_mps = nav_nominal[0].vx_mps;
        nav_command_vy_mps = nav_nominal[0].vy_mps;
        nav_command_wz_rad_s = 0.0f;
        nav_command_valid = 1U;
        return;
    }

    if (nav_mppi_active == 0U)
    {
        nav_seed_nominal(x_mm, y_mm, yaw_rad, target_x_mm, target_y_mm);
        nav_mppi_active = 1U;
    }

    for (iteration = 0U; iteration < NAV_MPPI_ITERATIONS; iteration++)
    {
        nav_random_state += 0x9E3779B9UL;
        random_seed = nav_random_state;
        min_cost = 1000000.0f;
        for (sample_index = 0U; sample_index < NAV_MPPI_SAMPLE_COUNT; sample_index++)
        {
            noise_vx_mps = 0.0f;
            noise_vy_mps = 0.0f;
            for (step = 0U; step < NAV_MPPI_HORIZON; step++)
            {
                nav_sample[step] = nav_sample_control(step, &noise_vx_mps,
                                                       &noise_vy_mps);
            }
            nav_cost[sample_index] = nav_rollout_cost(nav_sample, x_mm, y_mm, yaw_rad,
                                                      target_x_mm, target_y_mm);
            if (nav_cost[sample_index] < min_cost)
            {
                min_cost = nav_cost[sample_index];
            }
        }

        memset(nav_weighted_sum, 0, sizeof(nav_weighted_sum));
        weight_sum = 0.0f;
        nav_random_state = random_seed;
        for (sample_index = 0U; sample_index < NAV_MPPI_SAMPLE_COUNT; sample_index++)
        {
            weight = expf(-(nav_cost[sample_index] - min_cost) / NAV_MPPI_TEMPERATURE);
            weight_sum += weight;
            noise_vx_mps = 0.0f;
            noise_vy_mps = 0.0f;
            for (step = 0U; step < NAV_MPPI_HORIZON; step++)
            {
                nav_sample[step] = nav_sample_control(step, &noise_vx_mps,
                                                       &noise_vy_mps);
                nav_weighted_sum[step].vx_mps += weight * nav_sample[step].vx_mps;
                nav_weighted_sum[step].vy_mps += weight * nav_sample[step].vy_mps;
                nav_weighted_sum[step].wz_rad_s += weight * nav_sample[step].wz_rad_s;
            }
        }
        if (weight_sum > 0.000001f)
        {
            for (step = 0U; step < NAV_MPPI_HORIZON; step++)
            {
                nav_nominal[step].vx_mps = nav_clampf(nav_weighted_sum[step].vx_mps / weight_sum,
                                                       -NAV_MPPI_MAX_SPEED_MPS,
                                                       NAV_MPPI_MAX_SPEED_MPS);
                nav_nominal[step].vy_mps = nav_clampf(nav_weighted_sum[step].vy_mps / weight_sum,
                                                       -NAV_MPPI_MAX_SPEED_MPS,
                                                       NAV_MPPI_MAX_SPEED_MPS);
                nav_nominal[step].wz_rad_s = nav_clampf(nav_weighted_sum[step].wz_rad_s / weight_sum,
                                                         -NAV_MPPI_MAX_WZ_RAD_S,
                                                         NAV_MPPI_MAX_WZ_RAD_S);
            }
        }
    }

    nav_store_trajectory(x_mm, y_mm, yaw_rad, target_x_mm, target_y_mm);
    nav_command_vx_mps = nav_rate_limit(nav_command_vx_mps, nav_nominal[0].vx_mps);
    nav_command_vy_mps = nav_rate_limit(nav_command_vy_mps, nav_nominal[0].vy_mps);
    nav_command_wz_rad_s = 0.0f;
    nav_command_valid = 1U;
    for (step = 0U; step + 1U < NAV_MPPI_HORIZON; step++)
    {
        nav_nominal[step] = nav_nominal[step + 1U];
    }
    nav_nominal[NAV_MPPI_HORIZON - 1U].vx_mps = 0.0f;
    nav_nominal[NAV_MPPI_HORIZON - 1U].vy_mps = 0.0f;
    nav_nominal[NAV_MPPI_HORIZON - 1U].wz_rad_s = 0.0f;
}
#endif

void nav_mppi_init(void)
{
    memset(nav_nominal, 0, sizeof(nav_nominal));
    memset(nav_sample, 0, sizeof(nav_sample));
    memset(nav_weighted_sum, 0, sizeof(nav_weighted_sum));
    memset(nav_trajectory, 0, sizeof(nav_trajectory));
    memset(nav_trajectory_work, 0, sizeof(nav_trajectory_work));
    memset(nav_cost, 0, sizeof(nav_cost));
    nav_goal_x_mm = 0;
    nav_goal_y_mm = 0;
    nav_goal_valid = 0U;
    nav_goal_reached = 0U;
    nav_goal_braking = 0U;
    nav_command_valid = 0U;
    nav_goal_generation = 0U;
    nav_command_vx_mps = 0.0f;
    nav_command_vy_mps = 0.0f;
    nav_command_wz_rad_s = 0.0f;
    nav_trajectory_count = 0U;
#if NAV_RADAR_MODE != 0U
    nav_applied_generation = 0U;
#endif
#if NAV_RADAR_MODE != 0U
    nav_random_state = 0x13572468UL;
    nav_path_last_tick = 0U;
    nav_path_map_sequence = 0U;
    nav_mppi_active = 0U;
    nav_path_reset();
#endif
}

void nav_mppi_set_goal(int32_t goal_x_mm, int32_t goal_y_mm)
{
    nav_goal_x_mm = goal_x_mm;
    nav_goal_y_mm = goal_y_mm;
    nav_goal_reached = 0U;
    nav_goal_braking = 0U;
    nav_command_vx_mps = 0.0f;
    nav_command_vy_mps = 0.0f;
    nav_command_wz_rad_s = 0.0f;
    nav_command_valid = 1U;
    nav_trajectory_count = 0U;
    nav_goal_valid = 1U;
    nav_goal_generation++;
}

uint8_t nav_mppi_has_goal(void)
{
    return nav_goal_valid;
}

uint8_t nav_mppi_get_command(float *vx_mps, float *vy_mps, float *wz_rad_s)
{
#if NAV_RADAR_MODE == 0U
    (void)vx_mps;
    (void)vy_mps;
    (void)wz_rad_s;
    return 0U;
#else
    if (vx_mps == NULL || vy_mps == NULL || wz_rad_s == NULL ||
        nav_goal_valid == 0U || nav_command_valid == 0U)
    {
        return 0U;
    }
    *vx_mps = nav_command_vx_mps;
    *vy_mps = nav_command_vy_mps;
    *wz_rad_s = nav_command_wz_rad_s;
    nav_collision_guard(vx_mps, vy_mps, wz_rad_s);
    return 1U;
#endif
}

uint8_t nav_mppi_copy_trajectory(nav_mppi_point_t *points, uint8_t max_count)
{
    uint8_t count;

    if (points == NULL || max_count == 0U)
    {
        return 0U;
    }
    taskENTER_CRITICAL();
    count = nav_trajectory_count;
    if (count > max_count)
    {
        count = max_count;
    }
    memcpy(points, nav_trajectory, (uint32_t)count * sizeof(nav_mppi_point_t));
    taskEXIT_CRITICAL();
    return count;
}

void NavMppiTask(void const *argument)
{
    (void)argument;
#if NAV_RADAR_MODE == 0U
    nav_static_obstacle_init();
    for (;;)
    {
        osDelay(NAV_MPPI_PERIOD_MS);
    }
#else
    nav_mppi_init();
    for (;;)
    {
        if (nav_goal_valid != 0U && mecanum_ctx.odometer_valid != 0U &&
            HAL_GetTick() - mecanum_ctx.last_odometer_tick <= 200U)
        {
            nav_mppi_plan();
        }
        else
        {
            nav_command_vx_mps = 0.0f;
            nav_command_vy_mps = 0.0f;
            nav_command_wz_rad_s = 0.0f;
            nav_trajectory_count = 0U;
            nav_command_valid = 1U;
        }
        osDelay(NAV_MPPI_PERIOD_MS);
    }
#endif
}
