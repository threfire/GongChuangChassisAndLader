#ifndef MECANUM_CHASSIS_H
#define MECANUM_CHASSIS_H

#include "main.h"

/* 机器人控制任务周期。 */
#define ROBOT_TASK_PERIOD_MS 10U /* 机器人控制任务周期，单位 ms。 */
#define ROBOT_TASK_PERIOD_S 0.01f /* 机器人控制任务周期，单位 s。 */

/* 麦克纳姆底盘几何参数与 EMM 速度模式参数。 */
#define MECANUM_WHEEL_COUNT 4U /* 麦克纳姆轮数量。 */
#define MECANUM_WHEEL_DIAMETER_M 0.078f /* 轮径，单位 m。 */
#define MECANUM_WHEEL_RADIUS_M (MECANUM_WHEEL_DIAMETER_M * 0.5f) /* 轮半径，单位 m。 */
#define MECANUM_WHEELBASE_M 0.198f /* 前后轮中心距，单位 m。 */
#define MECANUM_TRACK_WIDTH_M 0.198f /* 左右轮中心距，单位 m。 */
#define MECANUM_HALF_SUM_M ((MECANUM_WHEELBASE_M + MECANUM_TRACK_WIDTH_M) * 0.5f) /* 逆解角速度力臂，单位 m。 */
#define MECANUM_EMM_SPEED_SCALE 2.0f /* 电机转速相对轮速的传动倍率。 */
#define MECANUM_EMM_SPEED_COMPENSATION 1.05f /* EMM 速度指令补偿倍率。 */
#define MECANUM_EMM_ACCEL 235U /* EMM 速度模式内部加速度，单位为驱动器参数计数。 */
#define MECANUM_EMM_SN_F 0U /* EMM 多机同步标志，0 表示每帧立即执行。 */
#define MECANUM_MAX_RPM 1000.0f /* 单轮速度指令限幅，单位 RPM。 */
#define MECANUM_WHEEL_POLARITY_1 0U /* 1 号轮速度方向翻转标志。 */
#define MECANUM_WHEEL_POLARITY_2 0U /* 2 号轮速度方向翻转标志。 */
#define MECANUM_WHEEL_POLARITY_3 1U /* 3 号轮速度方向翻转标志。 */
#define MECANUM_WHEEL_POLARITY_4 1U /* 4 号轮速度方向翻转标志。 */
#define MECANUM_PI_F 3.14159265359f /* 圆周率。 */
#define MECANUM_TWO_PI_F 6.28318530718f /* 一周角度，单位 rad。 */
#define MECANUM_DEG_TO_RAD 0.01745329252f /* 角度转弧度系数。 */
#define MECANUM_MM_TO_M 0.001f /* 毫米转米系数。 */
#define MECANUM_MS_TO_S 0.001f /* 毫秒转秒系数。 */
#define MECANUM_ODOMETER_OFFSET_X_MM 14.5f /* 里程计安装点相对底盘中心的 X 偏置，单位 mm。 */
#define MECANUM_ODOMETER_OFFSET_Y_MM 0.0f /* 里程计安装点相对底盘中心的 Y 偏置，单位 mm。 */

/* 姿态环 PID 参数与角速度输出限幅。 */
#define MECANUM_ATTITUDE_KP 1.850f /* 姿态角误差比例系数。 */
#define MECANUM_ATTITUDE_KI 0.20f /* ?????????? */
#define MECANUM_ATTITUDE_KD 0.15f /* 偏航角速度阻尼系数，单位 s。 */
#define MECANUM_ATTITUDE_INTEGRAL_LIMIT 0.3f /* ?????????? rad?s? */
#define MECANUM_ATTITUDE_I_ENABLE_ERROR_RAD 0.0872664626f /* ?????????????? rad? */
#define MECANUM_ATTITUDE_MAX_WZ_RAD_S 1.5f /* ????????????? rad/s? */

/* 坐标闭环路径参数。路径坐标单位为 mm，速度单位为 m/s。 */
#define MECANUM_PATH_ODOM_INIT_WAIT_MS 2000U /* 上电后里程计稳定等待时间，单位 ms。 */
#define MECANUM_PATH_ODOM_SETTLE_WAIT_MS 100U /* 里程计清零帧下发后的数据稳定等待时间，单位 ms。 */
#define MECANUM_PATH_HOLD_TIME_MS 500U /* 停留点静止保持时间，单位 ms。 */
#define MECANUM_PATH_TURN_START_DISTANCE_M 0.55f /* 距当前目标小于该距离时切换目标姿态，单位 m。 */
#define MECANUM_POSITION_TOLERANCE_M 0.002f /* 精确点位置到点容差，单位 m。 */
#define MECANUM_POSITION_YAW_TOLERANCE_RAD 0.00872664626f /* 精确点姿态到点容差，单位 rad。 */
#define MECANUM_TRANSITION_POSITION_TOLERANCE_M 0.400f /* 过渡点位置切换容差，单位 m。 */
#define MECANUM_TRANSITION_YAW_TOLERANCE_RAD 0.3545329252f /* 过渡点姿态切换容差，单位 rad。 */
#define MECANUM_POSITION_STOP_SPEED_MPS 0.02f /* 停留点和终点确认静止速度阈值，单位 m/s。 */
#define MECANUM_POSITION_KP 1.35f /* 世界坐标位置误差比例系数。 */
#define MECANUM_POSITION_KI 0.005f /* 世界坐标位置误差积分系数。 */
#define MECANUM_POSITION_KD 0.15f /* 世界坐标速度反馈阻尼系数，单位 s。 */
#define MECANUM_POSITION_INTEGRAL_LIMIT 0.05f /* 位置积分项限幅，单位 m·s。 */
#define MECANUM_POSITION_MAX_SPEED_MPS 0.32f /* 位置环平移速度整体限幅，单位 m/s。 */

#define MECANUM_ODOMETER_FRAME_LEN 28U /* 里程计 UART 数据帧长度，单位 byte。 */

typedef struct
{
    float target_mps;
    float speed_rpm;
} mecanum_wheel_state_t;

typedef struct
{
    mecanum_wheel_state_t wheel[MECANUM_WHEEL_COUNT];
    float target_vx_mps;
    float target_vy_mps;
    float target_wz_rad_s;
    float target_yaw_rad;
    float odometer_x_mm;
    float odometer_y_mm;
    float odometer_yaw_deg;
    float odometer_gyro_dps;
    float odometer_vx_world_mps;
    float odometer_vy_world_mps;
    float odometer_vx_body_mps;
    float odometer_vy_body_mps;
    uint32_t last_odometer_tick;
    uint8_t odometer_valid;
    uint8_t output_enabled;
    uint8_t attitude_loop_enabled;
} mecanum_context_t;

extern mecanum_context_t mecanum_ctx;

void mecanum_init(void);
/* 车体坐标系：vx 向前、vy 向左，wz 与里程计 yaw 正方向一致。 */
void mecanum_set_target(float vx_mps, float vy_mps, float wz_rad_s);
void mecanum_set_yaw_target_rad(float yaw_rad);
void mecanum_set_attitude_loop_enabled(uint8_t enabled);
void mecanum_set_output_enabled(uint8_t enabled);
void mecanum_path_init(void);
void mecanum_path_update(void);
void mecanum_update(float dt_s);
void mecanum_odometer_rx(const uint8_t *data, uint16_t len);
void mecanum_on_zdt_can_frame(uint16_t can_id, uint8_t *data, uint8_t len);

#endif /* MECANUM_CHASSIS_H */
