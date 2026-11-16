/**
 * @file nav_mppi.h
 * @brief 简化 MPPI 局部导航与动态障碍物避障接口。
 */
#ifndef NAV_MPPI_H
#define NAV_MPPI_H

#include <stdint.h>

/* 1：MPPI 导航；0：上电静止左前区域障碍物聚类。 */
#define NAV_RADAR_MODE 1U

typedef struct
{
    int32_t x_mm;
    int32_t y_mm;
} nav_mppi_point_t;

/**
 * @brief 初始化简化 MPPI 导航状态。
 */
void nav_mppi_init(void);

/**
 * @brief FreeRTOS 导航任务入口。
 * @param argument 任务参数。
 */
void NavMppiTask(void const *argument);

/**
 * @brief 设置世界坐标系目标点。
 * @param goal_x_mm 目标 X 坐标，单位 mm。
 * @param goal_y_mm 目标 Y 坐标，单位 mm。
 */
void nav_mppi_set_goal(int32_t goal_x_mm, int32_t goal_y_mm);

/**
 * @brief 查询是否存在导航目标。
 * @return 1 表示目标有效，0 表示没有目标。
 */
uint8_t nav_mppi_has_goal(void);

/**
 * @brief 读取导航任务生成的底盘速度。
 * @param vx_mps 车体 X 方向速度，单位 m/s。
 * @param vy_mps 车体 Y 方向速度，单位 m/s。
 * @param wz_rad_s 车体角速度，单位 rad/s。
 * @return 1 表示已生成速度，0 表示当前没有有效速度。
 */
uint8_t nav_mppi_get_command(float *vx_mps, float *vy_mps, float *wz_rad_s);

/**
 * @brief 复制当前 MPPI 预测轨迹。
 * @param points 轨迹点输出缓存，单位 mm。
 * @param max_count 输出缓存容量。
 * @return 已复制的轨迹点数量。
 */
uint8_t nav_mppi_copy_trajectory(nav_mppi_point_t *points, uint8_t max_count);

#endif /* NAV_MPPI_H */
