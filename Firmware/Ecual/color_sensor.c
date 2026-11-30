/**
 * @file    color_sensor.c
 * @brief   TCS34725 driver (blocking I2C with short timeouts).
 */
#include "color_sensor.h"
#include "ecual_cfg.h"
#include "i2c.h"

#define TCS_ADDR (0x29U << 1)
#define TCS_CMD 0x80U     /* command bit                 */
#define TCS_AUTOINC 0x20U /* auto-increment protocol     */
#define TCS_REG_ENABLE 0x00U
#define TCS_REG_ATIME 0x01U
#define TCS_REG_CONTROL 0x0FU
#define TCS_REG_ID 0x12U
#define TCS_REG_CDATAL 0x14U
#define TCS_EN_PON 0x01U
#define TCS_EN_AEN 0x02U
#define TCS_ID_34725 0x44U
#define TCS_ID_34727 0x4DU
#define I2C_TIMEOUT_MS 5U

static bool s_present;

static bool write_reg(uint8_t reg, uint8_t value) {
    return HAL_I2C_Mem_Write(&hi2c1, TCS_ADDR, (uint16_t)(TCS_CMD | reg), I2C_MEMADD_SIZE_8BIT,
                             &value, 1U, I2C_TIMEOUT_MS) == HAL_OK;
}

static bool read_regs(uint8_t reg, uint8_t *buf, uint16_t len) {
    return HAL_I2C_Mem_Read(&hi2c1, TCS_ADDR, (uint16_t)(TCS_CMD | TCS_AUTOINC | reg),
                            I2C_MEMADD_SIZE_8BIT, buf, len, I2C_TIMEOUT_MS) == HAL_OK;
}

bool ColorSensor_Init(void) {
    uint8_t id = 0U;

    s_present = false;
    if (!read_regs(TCS_REG_ID, &id, 1U)) {
        return false;
    }
    if ((id != TCS_ID_34725) && (id != TCS_ID_34727)) {
        return false;
    }
    if (!write_reg(TCS_REG_ATIME, COLOR_SENSOR_ATIME)) {
        return false;
    }
    if (!write_reg(TCS_REG_CONTROL, COLOR_SENSOR_GAIN)) {
        return false;
    }
    if (!write_reg(TCS_REG_ENABLE, TCS_EN_PON)) {
        return false;
    }
    HAL_Delay(3U); /* datasheet: >= 2.4 ms after PON */
    if (!write_reg(TCS_REG_ENABLE, TCS_EN_PON | TCS_EN_AEN)) {
        return false;
    }

    s_present = true;
    return true;
}

bool ColorSensor_IsPresent(void) {
    return s_present;
}

bool ColorSensor_Read(ColorRaw_t *out) {
    uint8_t b[8];

    if (!s_present || !read_regs(TCS_REG_CDATAL, b, (uint16_t)sizeof(b))) {
        return false;
    }
    out->c = (uint16_t)(((uint16_t)b[1] << 8) | b[0]);
    out->r = (uint16_t)(((uint16_t)b[3] << 8) | b[2]);
    out->g = (uint16_t)(((uint16_t)b[5] << 8) | b[4]);
    out->b = (uint16_t)(((uint16_t)b[7] << 8) | b[6]);
    return true;
}
