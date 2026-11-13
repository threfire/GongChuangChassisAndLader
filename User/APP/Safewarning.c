#include "safewarning.h"
#include "ws2812.h"
#include "tim.h"
#include "cmsis_os.h"

uint8_t r = 1;
uint8_t g = 1;
uint8_t b = 1;
static volatile uint8_t odom_wait_led;

void ws2812_set_odom_wait(uint8_t enabled)
{
    /* 路径初始化期间点亮等待标志，LED 任务据此切换为橙色闪烁。 */
    odom_wait_led = enabled;
}

void ws2812_task(void){
	static uint32_t blink_tick;
	static uint8_t blink_on;
	uint32_t now;

	/* 等待里程计稳定时优先显示等待状态，避免被普通彩灯动画覆盖。 */
	if (odom_wait_led != 0U)
	{
		now = HAL_GetTick();
		if ((now - blink_tick) >= 250U)
		{
			blink_tick = now;
			blink_on = (uint8_t)(blink_on == 0U);
		}
		WS2812_Ctrl(blink_on != 0U ? 255U : 0U,
		           blink_on != 0U ? 180U : 0U, 0U);
		return;
	}

	WS2812_Ctrl(r, g, b);
    r++;
    g += 5;
    b += 10;
    vTaskDelay(1);
    r++;g++;b++;
    vTaskDelay(100);
}

void beep_test(void)
{
	HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_2);
	TIM12->CCR2 = 1800;
}

#define NOTE_1K 1000U
#define NOTE_2K 2000U
#define NOTE_3K 3000U
#define NOTE_4K 4000U
#define NOTE_5K 5000U

Beep_State_t beep_state = {BEEP_POWER_ON, 0U, 0U, 0U, 0U, 0U};

// 开机提示音：由 3 kHz、3.5 kHz、4 kHz 三个音符组成。
static const Note_t power_on_melody[] = {
    {3000, 200},   // 第一个音符。
	{3500, 200},   // 第二个音符。
	{4000, 400},   // 结束音符。
    {0, 0}
};

// 短按提示音：4 kHz 短音。
static const Note_t short_press_melody[] = {
    {NOTE_4K, 100},
    {0, 50},
    {0, 0}
};

// 连按提示音：2 kHz 和 4 kHz 交替，形成较长提示音。
static const Note_t long_press_melody[] = {
    {NOTE_2K, 300},
    {0, 100},
    {NOTE_4K, 200},
    {0, 100},
    {NOTE_4K, 400},
    {0, 0}
};

// 错误提示音：4 kHz、3 kHz、2 kHz、1 kHz 依次下降。
static const Note_t error_melody[] = {
    {NOTE_4K, 100},
    {NOTE_3K, 100},
    {NOTE_2K, 100},
    {NOTE_1K, 200},
    {0, 0}
};

// 成功提示音：4 kHz 与 5 kHz 交替，最后以 4 kHz 收尾。
static const Note_t success_melody[] = {
    {NOTE_4K, 100},
    {0, 50},
    {NOTE_4K, 100},
    {NOTE_5K, 150},
    {NOTE_4K, 200},
    {0, 0}
};

// 根据提示音类型返回对应的音符序列。
static const Note_t* GetMelody(BeepType_t type) {
    switch(type) {
        case BEEP_POWER_ON:     return power_on_melody;
        case BEEP_SHORT_PRESS:  return short_press_melody;
        case BEEP_DOUBLE_PRESS:   return long_press_melody;
        case BEEP_ERROR:        return error_melody;
        case BEEP_SUCCESS:      return success_melody;
        default:                return NULL;
    }
}

// 设置蜂鸣器 PWM 频率和 50% 占空比。
static void SetBeepFrequency(uint16_t freq) {
    uint32_t tim_freq = 1000000;  // TIM12 计数频率为 1 MHz。
    uint32_t arr, ccr;
    
    if (freq == 0) {
        HAL_TIM_PWM_Stop(&htim12, TIM_CHANNEL_2);
        return;
    }
    
    arr = tim_freq / freq;
    ccr = arr / 2;  // 占空比为 50%。
    
    __HAL_TIM_SET_AUTORELOAD(&htim12, arr - 1);
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, ccr);
    HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_2);
}

// 初始化蜂鸣器状态并停止 PWM 输出。
void Beep_Init(void) {
    beep_state.is_playing = 0;
    beep_state.step = 0;
    beep_state.counter = 0;
    Beep_Stop();
}

// 启动指定类型的提示音，新的提示音会覆盖当前播放状态。
void Beep_Play(BeepType_t type) {
    if (beep_state.is_playing) {
        Beep_Stop();
    }
    
    beep_state.current_type = type;
    beep_state.step = 0;
    beep_state.counter = 0;
    beep_state.is_playing = 1;
}

// 停止蜂鸣器并清除播放进度。
void Beep_Stop(void) {
    HAL_TIM_PWM_Stop(&htim12, TIM_CHANNEL_2);
    beep_state.is_playing = 0;
    beep_state.step = 0;
    beep_state.counter = 0;
}

// 返回蜂鸣器是否正在播放。
uint8_t Beep_IsPlaying(void) {
    return beep_state.is_playing;
}

// 蜂鸣器周期任务，由 TIM6 中断每 1 ms 调用一次。
void Beep_Task(void) {
    if (!beep_state.is_playing) {
        return;
    }
    
    const Note_t* melody = GetMelody(beep_state.current_type);
    if (melody == NULL) {
        beep_state.is_playing = 0;
        return;
    }
    
    Note_t current_note = melody[beep_state.step];
    
    if (current_note.duration == 0 && current_note.freq == 0) {
        Beep_Stop();
        return;
    }
    
    beep_state.counter++;
    
    if (beep_state.counter == 1) {
        SetBeepFrequency(current_note.freq);
    }
    
    if (beep_state.counter >= current_note.duration) {
        beep_state.step++;
        beep_state.counter = 0;
    }
}
