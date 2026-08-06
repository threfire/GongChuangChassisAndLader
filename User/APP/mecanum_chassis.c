#include "mecanum_chassis.h"
#include "ZDT_X42_V2.h"
#include "bsp_fdcan.h"
#include <math.h>
#include <string.h>

#define MECANUM_WHEEL_COUNT 4U
#define MECANUM_WHEEL_RADIUS_M 0.039f
#define MECANUM_HALF_SUM_M 0.25f
#define MECANUM_RPM_LIMIT 500.0f
#define MECANUM_ACCEL_FF 0.03f
#define MECANUM_STATIC_FF 8.0f
#define MECANUM_KP 0.6f
#define MECANUM_KI 0.4f
#define MECANUM_KD 0.005f
#define MECANUM_CMD_RAMP 30000U
#define ODOMETER_FRAME_LEN 28U

typedef struct { float target; float integral; float prev_error; float speed; float position; float prev_position; } wheel_state_t;
static wheel_state_t s_wheel[MECANUM_WHEEL_COUNT];
static float s_target[3];
static float s_last_v[3];
static float s_accel[3];
static uint32_t s_last_odom_tick;
static uint8_t s_odom_valid;

static float clampf_local(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static uint16_t crc16(const uint8_t *p, uint16_t n) { uint16_t c=0xFFFFU; for(uint16_t i=0;i<n;i++){c^=p[i];for(uint8_t b=0;b<8;b++)c=(c&1U)?(uint16_t)((c>>1)^0xA001U):(uint16_t)(c>>1);} return c; }
static float read_float(const uint8_t *p) { float v; memcpy(&v,p,sizeof(v)); return v; }

void mecanum_init(void) { memset(s_wheel,0,sizeof(s_wheel)); memset(s_target,0,sizeof(s_target)); memset(s_last_v,0,sizeof(s_last_v)); memset(s_accel,0,sizeof(s_accel)); s_last_odom_tick=HAL_GetTick(); s_odom_valid=0U; for(uint8_t id=1U;id<=4U;id++) ZDT_X42_V2_En_Control(id,true,0U); }
void mecanum_set_target(float vx_mps, float vy_mps, float wz_rad_s) { s_target[0]=vx_mps; s_target[1]=vy_mps; s_target[2]=wz_rad_s; }

void mecanum_odometer_rx(const uint8_t *data, uint16_t len)
{
    if(data==0 || len<ODOMETER_FRAME_LEN) return;
    for(uint16_t i=0;i<=len-ODOMETER_FRAME_LEN;i++) if(data[i]==0xA5U && data[i+1U]==0x5AU) {
        uint16_t rx=(uint16_t)data[i+26U]|((uint16_t)data[i+27U]<<8); if(rx!=crc16(&data[i],26U)) continue;
        float x=read_float(&data[i+2U]), y=read_float(&data[i+6U]), yaw=read_float(&data[i+10U]);
        float gyro=read_float(&data[i+14U])*0.01745329252f;
        float vx=read_float(&data[i+18U])*0.001f, vy=read_float(&data[i+22U])*0.001f;
        float a=yaw*0.01745329252f, c=cosf(a), sn=sinf(a);
        float body_vx=-(vx*c+vy*sn), body_vy=-vx*sn+vy*c;
        (void)x; (void)y;
        uint32_t now=HAL_GetTick(); float dt=(float)(now-s_last_odom_tick)*0.001f;
        if(dt>0.001f && dt<0.2f) { for(uint8_t k=0;k<2;k++){float v=k==0?body_vx:body_vy; float raw=(v-s_last_v[k])/dt; s_accel[k]+=0.2f*(raw-s_accel[k]); s_last_v[k]=v;} float raw=(gyro-s_last_v[2])/dt; s_accel[2]+=0.2f*(raw-s_accel[2]); s_last_v[2]=gyro; }
        s_last_odom_tick=now; s_odom_valid=1U; return;
    }
}

void mecanum_on_zdt_position(uint8_t id, float position_deg) { if(id>=1U && id<=4U) s_wheel[id-1U].position=position_deg; }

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
    static const uint8_t ids[4]={1U,2U,3U,4U};
    static const float polarity[4]={1.0f,-1.0f,-1.0f,1.0f};
    static uint8_t first=1U;
    float k=MECANUM_HALF_SUM_M;
    float wheel_v[4]={s_target[0]-s_target[1]+k*s_target[2],s_target[0]+s_target[1]-k*s_target[2],s_target[0]-s_target[1]-k*s_target[2],s_target[0]+s_target[1]+k*s_target[2]};
    float wheel_accel[4]={s_accel[0]-s_accel[1]+k*s_accel[2],s_accel[0]+s_accel[1]-k*s_accel[2],s_accel[0]-s_accel[1]-k*s_accel[2],s_accel[0]+s_accel[1]+k*s_accel[2]};
    for(uint8_t i=0;i<4;i++) { float pos=s_wheel[i].position; if(!first) s_wheel[i].speed=(pos-s_wheel[i].prev_position)/dt_s/360.0f*60.0f*polarity[i]; s_wheel[i].prev_position=pos; s_wheel[i].target=wheel_v[i]; }
    first=0U;
    for(uint8_t i=0;i<4;i++) {
        float target_rpm=s_wheel[i].target/(2.0f*3.14159265359f*MECANUM_WHEEL_RADIUS_M)*60.0f;
        float error=target_rpm-s_wheel[i].speed; s_wheel[i].integral=clampf_local(s_wheel[i].integral+error*dt_s,-100.0f,100.0f);
        float u=MECANUM_ACCEL_FF*wheel_accel[i]/(2.0f*3.14159265359f*MECANUM_WHEEL_RADIUS_M)*60.0f+MECANUM_STATIC_FF*(fabsf(target_rpm)>1.0f?(target_rpm>0?1.0f:-1.0f):0.0f)+MECANUM_KP*error+MECANUM_KI*s_wheel[i].integral+MECANUM_KD*(error-s_wheel[i].prev_error)/dt_s;
        s_wheel[i].prev_error=error; u=clampf_local(u,-MECANUM_RPM_LIMIT,MECANUM_RPM_LIMIT);
        u*=polarity[i];
        USER_ZDT_X42_V2_Read_Sys_Params(&hfdcan1,ids[i],S_CPOS);
        USER_ZDT_X42_V2_Velocity_Control(&hfdcan1,ids[i],u<0.0f?1U:0U,MECANUM_CMD_RAMP,fabsf(u),0U);
    }
    (void)s_odom_valid;
}
