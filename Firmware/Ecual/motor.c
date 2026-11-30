/**
 * @file    motor.c
 * @brief   TB6612FNG driver.
 *
 * Truth table (STBY tied high on this board):
 *   IN1 IN2 | PWM=H      | PWM=L
 *    H   L  | forward    | short brake
 *    L   H  | reverse    | short brake
 *    H   H  | short brake
 *    L   L  | coast (outputs off)
 */
#include "motor.h"
#include "ecual_cfg.h"
#include "main.h"
#include "tim.h"

#define MOTOR_PWM_TIM (&htim1)

typedef struct {
    uint32_t channel;
    GPIO_TypeDef *in1_port;
    uint16_t in1_pin;
    GPIO_TypeDef *in2_port;
    uint16_t in2_pin;
    uint8_t reversed;
} MotorCfg_t;

static const MotorCfg_t k_cfg[MOTOR_COUNT] = {
    [MOTOR_A] = {TIM_CHANNEL_1, AIN1_GPIO_Port, AIN1_Pin, AIN2_GPIO_Port, AIN2_Pin,
                 MOTOR_A_REVERSED},
    [MOTOR_B] = {TIM_CHANNEL_2, BIN1_GPIO_Port, BIN1_Pin, BIN2_GPIO_Port, BIN2_Pin,
                 MOTOR_B_REVERSED},
};

static int16_t s_duty[MOTOR_COUNT];

static void set_inputs(const MotorCfg_t *m, GPIO_PinState in1, GPIO_PinState in2) {
    HAL_GPIO_WritePin(m->in1_port, m->in1_pin, in1);
    HAL_GPIO_WritePin(m->in2_port, m->in2_pin, in2);
}

static void set_compare(const MotorCfg_t *m, uint32_t magnitude) {
    const uint32_t arr = __HAL_TIM_GET_AUTORELOAD(MOTOR_PWM_TIM);
    __HAL_TIM_SET_COMPARE(MOTOR_PWM_TIM, m->channel,
                          (magnitude * (arr + 1U)) / (uint32_t)MOTOR_DUTY_MAX);
}

void Motor_Init(void) {
    for (uint32_t i = 0U; i < (uint32_t)MOTOR_COUNT; i++) {
        set_inputs(&k_cfg[i], GPIO_PIN_RESET, GPIO_PIN_RESET);
        set_compare(&k_cfg[i], 0U);
        (void)HAL_TIM_PWM_Start(MOTOR_PWM_TIM, k_cfg[i].channel); /* also sets MOE on TIM1 */
        s_duty[i] = 0;
    }
}

void Motor_SetDuty(Motor_Id_t id, int16_t duty) {
    if (id >= MOTOR_COUNT) {
        return;
    }
    if (duty > MOTOR_DUTY_MAX) {
        duty = MOTOR_DUTY_MAX;
    }
    if (duty < -MOTOR_DUTY_MAX) {
        duty = -MOTOR_DUTY_MAX;
    }
    s_duty[id] = duty;

    const MotorCfg_t *m = &k_cfg[id];
    const int16_t d = (m->reversed != 0U) ? (int16_t)(-duty) : duty;

    if (d > 0) {
        set_inputs(m, GPIO_PIN_SET, GPIO_PIN_RESET);
    } else if (d < 0) {
        set_inputs(m, GPIO_PIN_RESET, GPIO_PIN_SET);
    } else {
        set_inputs(m, GPIO_PIN_RESET, GPIO_PIN_RESET);
    }
    set_compare(m, (uint32_t)((d < 0) ? -d : d));
}

int16_t Motor_GetDuty(Motor_Id_t id) {
    return (id < MOTOR_COUNT) ? s_duty[id] : 0;
}

void Motor_Coast(Motor_Id_t id) {
    Motor_SetDuty(id, 0);
}

void Motor_Brake(Motor_Id_t id) {
    if (id >= MOTOR_COUNT) {
        return;
    }
    s_duty[id] = 0;
    set_compare(&k_cfg[id], 0U);
    set_inputs(&k_cfg[id], GPIO_PIN_SET, GPIO_PIN_SET);
}

void Motor_BrakeAll(void) {
    Motor_Brake(MOTOR_A);
    Motor_Brake(MOTOR_B);
}

/* TIM1 sits on APB2; its clock is PCLK2, doubled when the APB2 prescaler != 1. */
static uint32_t pwm_timer_clock_hz(void) {
    uint32_t clk = HAL_RCC_GetPCLK2Freq();
    if ((RCC->CFGR & RCC_CFGR_PPRE2) != RCC_CFGR_PPRE2_DIV1) {
        clk *= 2U;
    }
    return clk;
}

void Motor_Beep(uint16_t freq_hz, uint16_t duration_ms) {
    if ((freq_hz < 100U) || (freq_hz > 10000U)) {
        return;
    }

    TIM_HandleTypeDef *htim = MOTOR_PWM_TIM;
    const uint32_t old_psc = htim->Instance->PSC;
    const uint32_t old_arr = __HAL_TIM_GET_AUTORELOAD(htim);
    const uint32_t psc = (pwm_timer_clock_hz() / 1000000U) - 1U; /* 1 MHz tick */
    const uint32_t arr = (1000000U / freq_hz) - 1U;
    const MotorCfg_t *m = &k_cfg[MOTOR_A];

    Motor_Coast(MOTOR_A);
    Motor_Coast(MOTOR_B);

    __HAL_TIM_SET_PRESCALER(htim, psc);
    __HAL_TIM_SET_AUTORELOAD(htim, arr);
    htim->Instance->EGR = TIM_EGR_UG; /* apply new PSC/ARR now */

    set_inputs(m, GPIO_PIN_SET, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(htim, m->channel, arr / 20U); /* 5 % duty: audible, no torque */
    HAL_Delay(duration_ms);
    __HAL_TIM_SET_COMPARE(htim, m->channel, 0U);
    set_inputs(m, GPIO_PIN_RESET, GPIO_PIN_RESET);

    __HAL_TIM_SET_PRESCALER(htim, old_psc);
    __HAL_TIM_SET_AUTORELOAD(htim, old_arr);
    htim->Instance->EGR = TIM_EGR_UG;
}
