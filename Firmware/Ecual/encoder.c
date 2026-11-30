/**
 * @file encoder.c
 * @brief Quadrature encoder driver.
 *
 * The timer counts both edges of both channels (x4). Casting the difference of
 * two uint16_t samples to int16_t handles counter wrap-around for free.
 * Speed = counts over a sliding window of ENCODER_SPEED_WINDOW samples: at low
 * speed a single 5 ms sample holds only 2-3 counts (too coarse).
 */
#include "encoder.h"
#include "ecual_cfg.h"
#include "tim.h"

static TIM_HandleTypeDef *const k_tim[ENCODER_COUNT] = {&htim3, &htim4};
static const uint8_t k_reversed[ENCODER_COUNT] = {ENCODER_A_REVERSED, ENCODER_B_REVERSED};

static uint16_t s_last[ENCODER_COUNT];
static int32_t s_total[ENCODER_COUNT];
static int16_t s_window[ENCODER_COUNT][ENCODER_SPEED_WINDOW];
static int32_t s_window_sum[ENCODER_COUNT];
static uint32_t s_window_idx;

void Encoder_Init(void) {
    for (uint32_t i = 0U; i < (uint32_t)ENCODER_COUNT; i++) {
        (void)HAL_TIM_Encoder_Start(k_tim[i], TIM_CHANNEL_ALL);
        s_last[i] = (uint16_t)__HAL_TIM_GET_COUNTER(k_tim[i]);
        s_total[i] = 0;
        s_window_sum[i] = 0;
        for (uint32_t k = 0U; k < ENCODER_SPEED_WINDOW; k++) {
            s_window[i][k] = 0;
        }
    }
    s_window_idx = 0U;
}

void Encoder_Update(void) {
    for (uint32_t i = 0U; i < (uint32_t)ENCODER_COUNT; i++) {
        const uint16_t now = (uint16_t)__HAL_TIM_GET_COUNTER(k_tim[i]);
        int16_t d = (int16_t)(uint16_t)(now - s_last[i]);
        s_last[i] = now;
        if (k_reversed[i] != 0U) {
            d = (int16_t)(-d);
        }
        s_total[i] += d;
        /* sliding window: remove the oldest sample, add the newest */
        s_window_sum[i] += (int32_t)d - (int32_t)s_window[i][s_window_idx];
        s_window[i][s_window_idx] = d;
    }
    s_window_idx = (s_window_idx + 1U) % ENCODER_SPEED_WINDOW;
}

int32_t Encoder_GetTotal(Encoder_Id_t id) {
    return (id < ENCODER_COUNT) ? s_total[id] : 0;
}

float Encoder_GetDistanceMm(Encoder_Id_t id) {
    return (float)Encoder_GetTotal(id) * MM_PER_COUNT;
}

float Encoder_GetSpeedMps(Encoder_Id_t id) {
    if (id >= ENCODER_COUNT) {
        return 0.0f;
    }
    const float window_s = (float)(ENCODER_SPEED_WINDOW * ENCODER_SAMPLE_MS) / 1000.0f;
    return ((float)s_window_sum[id] * MM_PER_COUNT) / 1000.0f / window_s;
}
