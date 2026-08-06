#include "mecanum_chassis.h"
#include "ZDT_X42_V2.h"
#include "bsp_fdcan.h"
#include <math.h>
#include <string.h>

#define MECANUM_HALF_SUM_M 0.25f
#define MECANUM_TORQUE_RAMP_MA_S 10000U
#define MECANUM_VEL_KP_XY 2500.0f
#define MECANUM_VEL_KI_XY 0.0f
#define MECANUM_VEL_KD_XY 0.0f
#define MECANUM_VEL_KP_WZ 10000.0f
#define MECANUM_VEL_KI_WZ 0.0f
#define MECANUM_VEL_KD_WZ 100.0f
#define MECANUM_WZ_OUTPUT_SIGN -1.0f
#define MECANUM_WZ_LOOP_ENABLE 0U
#define ODOMETER_FRAME_LEN 28U

mecanum_context_t mecanum_ctx;
mecanum_velocity_pid_context_t mecanum_velocity_pid_ctx;

static uint16_t crc16(const uint8_t *p, uint16_t n) { uint16_t c=0xFFFFU; for(uint16_t i=0;i<n;i++){c^=p[i];for(uint8_t b=0;b<8;b++)c=(c&1U)?(uint16_t)((c>>1)^0xA001U):(uint16_t)(c>>1);} return c; }
static float read_float(const uint8_t *p) { float v; memcpy(&v,p,sizeof(v)); return v; }
static uint16_t torque_limit(float torque)
{
    torque = fabsf(torque);
    if (torque > 1000.0f) torque = 1000.0f;
    return (uint16_t)torque;
}
static float velocity_pid(float error, float *integral, float *previous, float dt, float kp, float ki, float kd)
{
    float output;
    *integral += error * dt;
    if (*integral > 10.0f) *integral = 10.0f;
    if (*integral < -10.0f) *integral = -10.0f;
    output = kp * error + ki * (*integral) + kd * (error - *previous) / dt;
    *previous = error;
    return output;
}

void mecanum_init(void) { memset(&mecanum_ctx,0,sizeof(mecanum_ctx)); memset(&mecanum_velocity_pid_ctx,0,sizeof(mecanum_velocity_pid_ctx)); mecanum_ctx.last_odometer_tick=HAL_GetTick(); for(uint8_t id=1U;id<=4U;id++) ZDT_X42_V2_En_Control(id,true,0U); }
void mecanum_set_target(float vx_mps, float vy_mps, float wz_rad_s) { mecanum_ctx.target_vx_mps=vx_mps; mecanum_ctx.target_vy_mps=vy_mps; mecanum_ctx.target_wz_rad_s=wz_rad_s; }
void mecanum_set_output_enabled(uint8_t enabled)
{
    mecanum_ctx.output_enabled = enabled;
    if (enabled != 0U)
    {
        mecanum_velocity_pid_ctx.prev_error[0] = mecanum_ctx.target_vx_mps - mecanum_ctx.odometer_vx_body_mps;
        mecanum_velocity_pid_ctx.prev_error[1] = mecanum_ctx.target_vy_mps - mecanum_ctx.odometer_vy_body_mps;
        mecanum_velocity_pid_ctx.prev_error[2] = mecanum_ctx.target_wz_rad_s - mecanum_ctx.odometer_gyro_dps * 0.01745329252f;
        return;
    }
    if (enabled == 0U)
    {
        mecanum_set_target(0.0f, 0.0f, 0.0f);
        memset(&mecanum_velocity_pid_ctx, 0, sizeof(mecanum_velocity_pid_ctx));
    }
}
void mecanum_motor_torque_test(uint8_t id, uint8_t sign, uint16_t torque_ma)
{
    if (id == 1U || id == 4U) sign = (sign == 0U) ? 1U : 0U;
    if (id >= 1U && id <= 4U)
        USER_ZDT_X42_V2_Torque_Control(&hfdcan1, id, sign, MECANUM_TORQUE_RAMP_MA_S, torque_ma, 0U);
}
void mecanum_set_direct_test_enabled(uint8_t enabled)
{
    mecanum_ctx.direct_test_enabled = enabled;
}
void mecanum_body_torque_test(float x_ma, float y_ma)
{
    float wheel[4] = {x_ma + y_ma, x_ma - y_ma, x_ma + y_ma, x_ma - y_ma};
    for (uint8_t i = 0U; i < 4U; i++)
        mecanum_motor_torque_test((uint8_t)(i + 1U), wheel[i] < 0.0f ? 1U : 0U,
                                  torque_limit(wheel[i]));
}

void mecanum_odometer_rx(const uint8_t *data, uint16_t len)
{
    if(data==0 || len<ODOMETER_FRAME_LEN) return;
    for(uint16_t i=0;i<=len-ODOMETER_FRAME_LEN;i++) if(data[i]==0xA5U && data[i+1U]==0x5AU) {
        uint16_t rx=(uint16_t)data[i+26U]|((uint16_t)data[i+27U]<<8); if(rx!=crc16(&data[i],26U)) continue;
        float x=read_float(&data[i+2U]), y=read_float(&data[i+6U]), yaw=read_float(&data[i+10U]);
        float gyro_dps=read_float(&data[i+14U]);
        float body_vx=-read_float(&data[i+18U])*0.001f;
        float body_vy=-read_float(&data[i+22U])*0.001f;
        float a=yaw*0.01745329252f, c=cosf(a), sn=sinf(a);
        float vx=body_vx*c-body_vy*sn, vy=body_vx*sn+body_vy*c;
        float gyro=gyro_dps*0.01745329252f;
        mecanum_ctx.odometer_x_mm=x;
        mecanum_ctx.odometer_y_mm=y;
        mecanum_ctx.odometer_yaw_deg=yaw;
        mecanum_ctx.odometer_gyro_dps=gyro_dps;
        mecanum_ctx.odometer_vx_world_mps=vx;
        mecanum_ctx.odometer_vy_world_mps=vy;
        mecanum_ctx.odometer_vx_body_mps=body_vx;
        mecanum_ctx.odometer_vy_body_mps=body_vy;
        uint32_t now=HAL_GetTick(); float dt=(float)(now-mecanum_ctx.last_odometer_tick)*0.001f;
        if(dt>0.001f && dt<0.2f) { for(uint8_t k=0;k<2;k++){float v=k==0?body_vx:body_vy; float raw=(v-mecanum_ctx.last_velocity[k])/dt; mecanum_ctx.acceleration[k]+=0.2f*(raw-mecanum_ctx.acceleration[k]); mecanum_ctx.last_velocity[k]=v;} float raw=(gyro-mecanum_ctx.last_velocity[2])/dt; mecanum_ctx.acceleration[2]+=0.2f*(raw-mecanum_ctx.acceleration[2]); mecanum_ctx.last_velocity[2]=gyro; }
        mecanum_ctx.last_odometer_tick=now; mecanum_ctx.odometer_valid=1U; return;
    }
}

void mecanum_on_zdt_position(uint8_t id, float position_deg) { if(id>=1U && id<=4U) mecanum_ctx.wheel[id-1U].position_deg=position_deg; }

void mecanum_on_zdt_can_frame(uint16_t can_id, uint8_t *data, uint8_t len)
{
    if(data == 0 || len < 7U || data[0] != 0x36U || data[6] != 0x6BU) return;
    uint8_t id = (uint8_t)can_id;
    if(id < 1U || id > 4U) return;
    int32_t raw = ((int32_t)data[2] << 24) | ((int32_t)data[3] << 16) |
                  ((int32_t)data[4] << 8) | data[5];
    if(data[1] == 0x01U) raw = -raw;
    mecanum_on_zdt_position(id, (float)raw * 0.1f);
}

void mecanum_update(float dt_s)
{
    (void)dt_s;
    static const uint8_t ids[4]={1U,2U,3U,4U};
    static const float polarity[4]={-1.0f,1.0f,1.0f,-1.0f};
    float k=MECANUM_HALF_SUM_M;
    if (mecanum_ctx.direct_test_enabled != 0U) return;
    if (mecanum_ctx.output_enabled == 0U)
    {
        for(uint8_t i=0;i<4;i++)
            USER_ZDT_X42_V2_Torque_Control(&hfdcan1,ids[i],0U,MECANUM_TORQUE_RAMP_MA_S,0U,0U);
        return;
    }
    float wheel_v[4]={mecanum_ctx.target_vx_mps+mecanum_ctx.target_vy_mps+k*mecanum_ctx.target_wz_rad_s,mecanum_ctx.target_vx_mps-mecanum_ctx.target_vy_mps-k*mecanum_ctx.target_wz_rad_s,mecanum_ctx.target_vx_mps+mecanum_ctx.target_vy_mps-k*mecanum_ctx.target_wz_rad_s,mecanum_ctx.target_vx_mps-mecanum_ctx.target_vy_mps+k*mecanum_ctx.target_wz_rad_s};
    mecanum_velocity_pid_ctx.feedback[0] = mecanum_ctx.odometer_vx_body_mps;
    mecanum_velocity_pid_ctx.feedback[1] = mecanum_ctx.odometer_vy_body_mps;
    mecanum_velocity_pid_ctx.feedback[2] = mecanum_ctx.odometer_gyro_dps * 0.01745329252f;
    mecanum_velocity_pid_ctx.target[0] = mecanum_ctx.target_vx_mps;
    mecanum_velocity_pid_ctx.target[1] = mecanum_ctx.target_vy_mps;
    mecanum_velocity_pid_ctx.target[2] = mecanum_ctx.target_wz_rad_s;
    for(uint8_t i=0;i<3;i++) mecanum_velocity_pid_ctx.error[i] = mecanum_velocity_pid_ctx.target[i] - mecanum_velocity_pid_ctx.feedback[i];
    if (dt_s <= 0.0f) dt_s = 0.01f;
    mecanum_velocity_pid_ctx.output_ma[0] = velocity_pid(mecanum_velocity_pid_ctx.error[0], &mecanum_velocity_pid_ctx.integral[0], &mecanum_velocity_pid_ctx.prev_error[0], dt_s, MECANUM_VEL_KP_XY, MECANUM_VEL_KI_XY, MECANUM_VEL_KD_XY);
    mecanum_velocity_pid_ctx.output_ma[1] = velocity_pid(mecanum_velocity_pid_ctx.error[1], &mecanum_velocity_pid_ctx.integral[1], &mecanum_velocity_pid_ctx.prev_error[1], dt_s, MECANUM_VEL_KP_XY, MECANUM_VEL_KI_XY, MECANUM_VEL_KD_XY);
    mecanum_velocity_pid_ctx.output_ma[2] = velocity_pid(mecanum_velocity_pid_ctx.error[2], &mecanum_velocity_pid_ctx.integral[2], &mecanum_velocity_pid_ctx.prev_error[2], dt_s, MECANUM_VEL_KP_WZ, MECANUM_VEL_KI_WZ, MECANUM_VEL_KD_WZ);
    mecanum_velocity_pid_ctx.output_ma[2] *= MECANUM_WZ_OUTPUT_SIGN;
    if (MECANUM_WZ_LOOP_ENABLE == 0U) mecanum_velocity_pid_ctx.output_ma[2] = 0.0f;
    mecanum_velocity_pid_ctx.wheel_output_ma[0] = mecanum_velocity_pid_ctx.output_ma[0] - mecanum_velocity_pid_ctx.output_ma[1] + k * mecanum_velocity_pid_ctx.output_ma[2];
    mecanum_velocity_pid_ctx.wheel_output_ma[1] = mecanum_velocity_pid_ctx.output_ma[0] + mecanum_velocity_pid_ctx.output_ma[1] - k * mecanum_velocity_pid_ctx.output_ma[2];
    mecanum_velocity_pid_ctx.wheel_output_ma[2] = mecanum_velocity_pid_ctx.output_ma[0] - mecanum_velocity_pid_ctx.output_ma[1] - k * mecanum_velocity_pid_ctx.output_ma[2];
    mecanum_velocity_pid_ctx.wheel_output_ma[3] = mecanum_velocity_pid_ctx.output_ma[0] + mecanum_velocity_pid_ctx.output_ma[1] + k * mecanum_velocity_pid_ctx.output_ma[2];
    for(uint8_t i=0;i<4;i++) {
        float command = mecanum_velocity_pid_ctx.wheel_output_ma[i] * polarity[i];
        mecanum_ctx.wheel[i].target_mps = wheel_v[i];
        USER_ZDT_X42_V2_Torque_Control(&hfdcan1,ids[i],command < 0.0f ? 1U : 0U,
                                       MECANUM_TORQUE_RAMP_MA_S,
                                       torque_limit(command),0U);
    }
}
