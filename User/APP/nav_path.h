/**
 * @file nav_path.h
 * @brief 局部栅格路径搜索与跟踪目标接口。
 */
#ifndef NAV_PATH_H
#define NAV_PATH_H

#include "nav_mppi.h"
#include <stdint.h>

#define NAV_PATH_MAX_POINTS 120U /* USB 单包可发送的路径点上限。 */

/** @brief 清除当前路径。 */
void nav_path_reset(void);

/**
 * @brief 在当前局部地图搜索车体中心到目标的路径。
 * @param x_mm 当前地图坐标 X，单位 mm。
 * @param y_mm 当前地图坐标 Y，单位 mm。
 * @param goal_x_mm 目标地图坐标 X，单位 mm。
 * @param goal_y_mm 目标地图坐标 Y，单位 mm。
 * @return 1 表示找到路径，0 表示当前地图中无可通行路径。
 */
uint8_t nav_path_plan(float x_mm, float y_mm,
                      float goal_x_mm, float goal_y_mm);

/**
 * @brief 沿当前路径取前视跟踪点。
 * @param x_mm 当前地图坐标 X，单位 mm。
 * @param y_mm 当前地图坐标 Y，单位 mm。
 * @param target_x_mm 输出跟踪点 X，单位 mm。
 * @param target_y_mm 输出跟踪点 Y，单位 mm。
 * @return 1 表示路径有效，0 表示路径不可用。
 */
uint8_t nav_path_target(float x_mm, float y_mm,
                        float *target_x_mm, float *target_y_mm);

/**
 * @brief 复制当前路径供 USB 显示。
 * @param points 输出缓存，单位 mm。
 * @param capacity 输出缓存点数。
 * @return 已复制的点数。
 */
uint8_t nav_path_copy(nav_mppi_point_t *points, uint8_t capacity);

#endif /* NAV_PATH_H */
