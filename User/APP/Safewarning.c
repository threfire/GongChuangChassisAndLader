#include "safewarning.h"
#include "ws2812.h"
#include "tim.h"
#include "cmsis_os.h"

uint8_t r = 1;
uint8_t g = 1;
uint8_t b = 1;

void ws2812_task(void){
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

// 闊崇棰戠巼瀹氫箟锛堝崟浣嶏細Hz锛? 璋冩暣涓烘帴杩?kHz鐨勯娈?
#define NOTE_1K 1000
#define NOTE_2K 2000
#define NOTE_3K 3000
#define NOTE_4K 4000  // 铚傞福鍣ㄨ皭鎸鐜?
#define NOTE_5K 5000  // 鍙€夛紝浣嗘敞鎰忓畾鏃跺櫒鑳藉姏瓒冲

// 铚傞福鍣ㄧ姸鎬佺粨鏋勪綋
typedef struct {
    BeepType_t current_type;      // 褰撳墠鎾斁鐨勬彁绀洪煶绫诲瀷
    uint16_t step;                 // 褰撳墠姝ラ
    uint16_t counter;              // 璁℃椂璁℃暟鍣?
    uint8_t is_playing;            // 鏄惁姝ｅ湪鎾斁
    uint16_t frequency;            // 褰撳墠棰戠巼
    uint16_t duration;             // 褰撳墠闊崇鎸佺画鏃堕棿
} Beep_State_t;

static Beep_State_t beep_state = {BEEP_POWER_ON, 0U, 0U, 0U, 0U, 0U};

// 鎻愮ず闊抽煶鏁堝簭鍒楀畾涔?
typedef struct {
    uint16_t freq;      // 棰戠巼锛圚z锛夛紝0琛ㄧず闈欓煶
    uint16_t duration;  // 鎸佺画鏃堕棿锛坢s锛?
} Note_t;

// 寮€鏈烘彁绀洪煶锛氫粠1kHz鍒?kHz鐨勭粏鑷撮煶闃?
static const Note_t power_on_melody[] = {
    {3000, 200},   // 婊?
	{3500, 200},   // 婊?
	{4000, 400},   // 婊达級
    {0, 0}
};

// 鐭寜鎻愮ず闊筹細鐭績鐨?婊?锛?kHz锛?
static const Note_t short_press_melody[] = {
    {NOTE_4K, 100},
    {0, 50},
    {0, 0}
};

// 杩炴寜鎻愮ず闊筹細浣庨闀块煶锛堜娇鐢?kHz鍜?kHz浜ゆ浛锛岀獊鍑洪暱鎸夋劅锛?
static const Note_t long_press_melody[] = {
    {NOTE_2K, 300},
    {0, 100},
    {NOTE_4K, 200},
    {0, 100},
    {NOTE_4K, 400},
    {0, 0}
};

// 閿欒鎻愮ず闊筹細鎬ヤ績鐨勪笅闄嶉煶锛堜粠4kHz鍒?kHz锛?
static const Note_t error_melody[] = {
    {NOTE_4K, 100},
    {NOTE_3K, 100},
    {NOTE_2K, 100},
    {NOTE_1K, 200},
    {0, 0}
};

// 鎴愬姛鎻愮ず闊筹細娆㈠揩鐨勫弻闊筹紙4kHz涓?kHz浜ゆ浛锛?kHz鐣ラ珮浜庤皭鎸偣浣嗕粛鍦ㄥ彲鎺ュ彈鑼冨洿锛?
static const Note_t success_melody[] = {
    {NOTE_4K, 100},
    {0, 50},
    {NOTE_4K, 100},
    {NOTE_5K, 150},
    {NOTE_4K, 200},
    {0, 0}
};

// 鑾峰彇瀵瑰簲鎻愮ず闊崇殑闊崇搴忓垪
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

// 璁剧疆PWM棰戠巼
static void SetBeepFrequency(uint16_t freq) {
    uint32_t tim_freq = 1000000;  // 瀹氭椂鍣ㄨ鏁版椂閽熶负1MHz锛圥SC=239锛?
    uint32_t arr, ccr;
    
    if (freq == 0) {
        HAL_TIM_PWM_Stop(&htim12, TIM_CHANNEL_2);
        return;
    }
    
    arr = tim_freq / freq;
    ccr = arr / 2;  // 50%鍗犵┖姣?
    
    __HAL_TIM_SET_AUTORELOAD(&htim12, arr - 1);
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, ccr);
    HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_2);
}

// 鍒濆鍖栬渹楦ｅ櫒
void Beep_Init(void) {
    beep_state.is_playing = 0;
    beep_state.step = 0;
    beep_state.counter = 0;
    Beep_Stop();
}

// 鎾斁鎻愮ず闊?
void Beep_Play(BeepType_t type) {
    if (beep_state.is_playing) {
        Beep_Stop();
    }
    
    beep_state.current_type = type;
    beep_state.step = 0;
    beep_state.counter = 0;
    beep_state.is_playing = 1;
}

// 鍋滄铚傞福鍣?
void Beep_Stop(void) {
    HAL_TIM_PWM_Stop(&htim12, TIM_CHANNEL_2);
    beep_state.is_playing = 0;
    beep_state.step = 0;
    beep_state.counter = 0;
}

// 妫€鏌ヨ渹楦ｅ櫒鏄惁姝ｅ湪鎾斁
uint8_t Beep_IsPlaying(void) {
    return beep_state.is_playing;
}

// 铚傞福鍣ㄤ换鍔★紙姣?ms璋冪敤涓€娆★紝宸插湪TIM6涓柇涓墽琛岋級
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
