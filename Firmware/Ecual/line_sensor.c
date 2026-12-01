/**
 * @file line_sensor.c
 * @brief Thin hardware wrapper: ADC1 + DMA (circular) -> line_algo.
 *
 * DMA rewrites s_dma[] continuously, so every reading first takes a snapshot.
 * Otherwise the 5 values used in one calculation could come from different
 * conversion rounds.
 */
#include "line_sensor.h"
#include "adc.h"
#include "ecual_cfg.h"

static volatile uint16_t s_dma[LINE_N];
static LineCal_t s_cal;
static bool s_calibrated;

static void snapshot(uint16_t out[LINE_N]) {
    for (uint32_t i = 0U; i < LINE_N; i++) {
#if LINE_SENSOR_MIRRORED
        out[i] = s_dma[(LINE_N - 1U) - i];
#else
        out[i] = s_dma[i];
#endif
    }
}

void LineSensor_Init(void) {
    LineAlgo_CalReset(&s_cal, (LINE_SENSOR_INVERTED != 0));
    s_calibrated = false;
    (void)HAL_ADCEx_Calibration_Start(&hadc1);
    (void)HAL_ADC_Start_DMA(&hadc1, (uint32_t *)s_dma, LINE_N);
    __HAL_DMA_DISABLE_IT(hadc1.DMA_Handle, DMA_IT_TC | DMA_IT_HT);
}

void LineSensor_CalibrationStart(void) {
    LineAlgo_CalReset(&s_cal, (LINE_SENSOR_INVERTED != 0));
    s_calibrated = false;
}

void LineSensor_CalibrationStep(void) {
    uint16_t raw[LINE_N];
    snapshot(raw);
    LineAlgo_CalUpdate(&s_cal, raw);
    s_calibrated = LineAlgo_IsCalibrated(&s_cal, LINE_SENSOR_MIN_SPAN);
}

bool LineSensor_IsCalibrated(void) {
    return s_calibrated;
}

void LineSensor_Read(LineBias_t bias, LineReading_t *out) {
    uint16_t raw[LINE_N];
    snapshot(raw);
    out->ok = s_calibrated && LineAlgo_PositionBiased(&s_cal, raw, bias, &out->pos);
    out->sum = s_calibrated ? LineAlgo_SumNormalized(&s_cal, raw) : 0;
}

void LineSensor_GetRaw(uint16_t raw[LINE_N]) {
    snapshot(raw);
}
