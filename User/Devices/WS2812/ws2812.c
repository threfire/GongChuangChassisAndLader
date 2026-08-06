#include "ws2812.h"
#include "spi.h"
#include "tim.h"

#define WS2812_BYTES_PER_LED 24U
#define BEEP_PWM_COMPARE 1000U
static uint8_t s_ws2812_data[WS2812_BYTES_PER_LED];
static uint16_t s_beep_ticks;

static void ws2812_encode(uint8_t value, uint8_t *output)
{
    for (uint8_t bit = 0U; bit < 8U; bit++) {
        uint8_t code = (value & (uint8_t)(1U << (7U - bit))) ? 0xF8U : 0xC0U;
        output[bit * 3U] = code;
        output[bit * 3U + 1U] = code;
        output[bit * 3U + 2U] = code;
    }
}

void ws2812_init(void)
{
    ws2812_encode(0x00U, &s_ws2812_data[0]);
    ws2812_encode(0x10U, &s_ws2812_data[8]);
    ws2812_encode(0x00U, &s_ws2812_data[16]);
}

void ws2812_task(void) { HAL_SPI_Transmit(&hspi6, s_ws2812_data, sizeof(s_ws2812_data), 2U); }

void Beep_Init(void)
{
    s_beep_ticks = 0U;
    HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_2);
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, 0U);
}

void Beep_Play(uint16_t duration_ms)
{
    s_beep_ticks = duration_ms;
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, BEEP_PWM_COMPARE);
}

void Beep_Task(void)
{
    if (s_beep_ticks > 0U) {
        s_beep_ticks--;
        if (s_beep_ticks == 0U) __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, 0U);
    }
}
