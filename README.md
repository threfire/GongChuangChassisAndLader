# 底盘里程计与雷达测试例程

## 静态扫描障碍物识别

静态扫描模式在启动后累积 3 秒雷达数据，结合里程计将扫描点变换到扫描开始时的车体参考坐标系，再筛选指定象限内的点并聚类。障碍识别区域为 2.2 m × 2.2 m，单点测距保留范围为 30～2200 mm；点云落入 50 mm 栅格，每格至少 2 个点才参与连通聚类，连通簇累计至少 4 个点才作为一个障碍，最多输出 16 个障碍。

### 配置

在 `User/APP/nav_mppi.h` 中将 `NAV_RADAR_MODE` 设为 `0U`，启用静态扫描模式。该模式下导航任务初始化静态扫描模块并保持底盘静止，雷达任务逐帧调用 `nav_static_obstacle_update_frame()` 累积扫描数据。

在 `User/APP/nav_static_obstacle.h` 中设置 `NAV_STATIC_OBSTACLE_DIRECTION`：

| 值 | 扫描方位 |
| --- | --- |
| `0U` | 左前 |
| `1U` | 右前 |
| `2U` | 左后 |
| `3U` | 右后 |

宏值超出 0～3 时编译会报错。程序坐标采用 X 负方向为车体前方、Y 正方向为车体左侧，坐标单位为毫米。

### 接口与调用

接口声明位于 `User/APP/nav_static_obstacle.h`：

| 接口 | 功能 |
| --- | --- |
| `nav_static_obstacle_init()` | 清空累积栅格和障碍数组，开始新一轮 3 秒扫描。静态模式下由 `NavMppiTask()` 调用。 |
| `nav_static_obstacle_update_frame(const lidar_frame_t *frame)` | 加入一帧雷达数据；静态模式下由 `LidarTask()` 对每个有效帧自动调用。 |
| `nav_static_obstacle_ready()` | 扫描累积和聚类完成后返回非零。 |
| `nav_static_obstacle_copy(nav_static_obstacle_t *obstacles, uint8_t max_count)` | 将结果复制到调用者数组，返回实际复制的障碍数量，最大不超过 `max_count`。 |
| `nav_static_obstacle_cloud_count()` | 扫描完成后返回累计点云中的非空栅格数量。 |
| `nav_static_obstacle_copy_cloud(nav_static_point_t *points, uint16_t offset, uint16_t max_count)` | 从点云序号 `offset` 开始复制最多 `max_count` 个栅格代表点，返回复制数量，用于分片读取。 |

结果也公开为全局数组 `nav_static_obstacles[NAV_STATIC_OBSTACLE_MAX_COUNT]` 和数量 `nav_static_obstacle_count`。`nav_static_obstacle_ready()` 返回非零后，读取数组前 `nav_static_obstacle_count` 项。每个 `nav_static_obstacle_t` 包含：

| 字段 | 含义 |
| --- | --- |
| `x_mm` | 障碍中心相对扫描开始参考坐标系的 X 坐标，单位 mm。 |
| `y_mm` | 障碍中心相对扫描开始参考坐标系的 Y 坐标，单位 mm。 |
| `point_count` | 该聚类中参与中心坐标计算的累计点数。 |

障碍中心坐标由簇内有效点的 X、Y 坐标分别求平均得到。数组内容是相对扫描开始位置和航向的坐标，车体后续移动不会把已完成的扫描结果转换为里程计绝对坐标。

### USB 返回

静态模式下，`lidar_usb_step()` 每 500 ms 发送一次障碍数据包，包类型为 `0x04`。载荷格式为 1 字节障碍数量，随后每个障碍使用 8 字节，依次为有符号 32 位小端序 `x_mm` 和有符号 32 位小端序 `y_mm`；USB 载荷不发送 `point_count`。上位机将坐标从毫米换算为米显示。

累计点云通过 `0x06` 类型分片发送，每 100 ms 发送一个分片，每片最多 127 个点。每个载荷以 1 字节方向号和 1 字节点数开头，随后是若干个 8 字节坐标点（有符号 32 位小端序 X、Y，单位 mm）；包头的分片序号和分片总数用于重组同一轮扫描。点云从每个非空 50 mm 栅格取一个平均坐标，因此保留单点噪声供观察，已滤噪并完成聚类的障碍中心通过 `0x04` 叠加显示。上位机完整接收一轮 `0x06` 分片后，按方向宏切换到对应 2.2 m × 2.2 m 区域并显示点云和红色障碍中心。
