#include "bsp_as5600.h"
#include "i2c.h"
#include <math.h>

#define AS5600_I2C_TIMEOUT_MS       2U
#define AS5600_MIN_DT               0.00005f
#define AS5600_MAX_DT               0.10000f
#define AS5600_OBSERVER_ALPHA_LOW   0.02000f
#define AS5600_OBSERVER_ALPHA_FAST  0.22000f
#define AS5600_LOW_SPEED_BAND_RAD   2.00000f
#define AS5600_FAST_ALPHA_1MS       0.12000f
#define AS5600_FAST_CORRECTION_RAD  (2.0f * AS5600_COUNT_TO_RAD)
#define AS5600_MAX_SPEED_RAD        1000.0f
#define AS5600_RAD_TO_DEG           57.29577951308232f

extern I2C_HandleTypeDef hi2c1;   // 由系统初始化

static float AS5600_WrapPi(float angle)
{
    while (angle > 3.141592653589793f)
        angle -= 6.283185307179586f;

    while (angle < -3.141592653589793f)
        angle += 6.283185307179586f;

    return angle;
}

/* 写寄存器 */
HAL_StatusTypeDef AS5600_WriteReg(uint8_t reg, uint8_t dat)
{
    return HAL_I2C_Mem_Write(&hi2c1,
                             (AS5600_DEV_ADDR << 1),
                             reg,
                             I2C_MEMADD_SIZE_8BIT,
                             &dat,
                             1,
                             AS5600_I2C_TIMEOUT_MS);
}

/* 读寄存器 */
HAL_StatusTypeDef AS5600_ReadReg(uint8_t reg, uint8_t *buf, uint16_t len)
{
    if (buf == NULL)
        return HAL_ERROR;

    return HAL_I2C_Mem_Read(&hi2c1,
                           (AS5600_DEV_ADDR << 1),
                           reg,
                           I2C_MEMADD_SIZE_8BIT,
                           buf,
                           len,
                           AS5600_I2C_TIMEOUT_MS);
}

/* AS5600 设备层初始化（只写寄存器） */
HAL_StatusTypeDef AS5600_Init(void)
{
    uint8_t conf[2] = {AS5600_CONF_H, AS5600_CONF_L};

    /* 两个配置字节一次写入，减少一次 I2C 事务。 */
    return HAL_I2C_Mem_Write(&hi2c1,
                             (AS5600_DEV_ADDR << 1),
                             AS5600_REG_CONF,
                             I2C_MEMADD_SIZE_8BIT,
                             conf,
                             sizeof(conf),
                             AS5600_I2C_TIMEOUT_MS);
}

/* 读取角度数据 */
HAL_StatusTypeDef AS5600_GetSample(AS5600_Data_t *as)
{
    uint8_t buf[2];

    if (as == NULL)
        return HAL_ERROR;

    as->sample_valid = 0U;

    if (AS5600_ReadReg(AS5600_REG_RAW_H, buf, 2) != HAL_OK)
        return HAL_ERROR;

    as->raw = ((buf[0] & 0x0F) << 8) | buf[1];
    as->deg = as->raw * AS5600_COUNT_TO_DEG;

    return HAL_OK;
}

void AS5600_Reset(AS5600_Data_t *as)
{
    if (as == NULL)
        return;

    as->raw = 0U;
    as->deg = 0.0f;
    as->cont_angle = 0.0f;
    as->speed_rad = 0.0f;
    as->last_raw = 0U;
    as->observer_angle = 0.0f;
    as->observer_speed = 0.0f;
    as->initialized = 0U;
    as->sample_valid = 0U;
}

void AS5600_Update(AS5600_Data_t *as, float dt)
{
    float alpha;
    float beta;
    float measured_angle;
    float error;
    float speed_ratio;
    float alpha_1ms;
    float max_delta;
    int16_t delta_raw;

    if ((as == NULL) || !isfinite(dt) || (dt < AS5600_MIN_DT) || (dt > AS5600_MAX_DT))
    {
        if (as != NULL)
            as->sample_valid = 0U;
        return;
    }

    if (as->initialized == 0U)
    {
        as->observer_angle = as->raw * AS5600_COUNT_TO_RAD;
        as->observer_speed = 0.0f;
        as->cont_angle = as->observer_angle * AS5600_RAD_TO_DEG;
        as->speed_rad = 0.0f;
        as->last_raw = as->raw;
        as->initialized = 1U;
        as->sample_valid = 1U;
        return;
    }

    /* 先按上一速度预测，再判断本次原始增量是否属于合理的机械运动。 */
    as->observer_angle += as->observer_speed * dt;

    delta_raw = (int16_t)((as->raw - as->last_raw + 2048U) & 0x0FFFU) - 2048;
    max_delta = AS5600_MAX_SPEED_RAD * dt + (2.0f * AS5600_COUNT_TO_RAD);
    if (fabsf((float)delta_raw * AS5600_COUNT_TO_RAD) > max_delta)
    {
        as->cont_angle = as->observer_angle * AS5600_RAD_TO_DEG;
        as->speed_rad = as->observer_speed;
        as->sample_valid = 0U;
        return;
    }

    measured_angle = as->raw * AS5600_COUNT_TO_RAD;
    error = AS5600_WrapPi(measured_angle - as->observer_angle);

    /*
     * At low speed the 12-bit encoder may keep the same raw value for many
     * samples. A smaller alpha damps this quantization limit cycle; the gain
     * returns smoothly to the fast value as speed rises or the error grows.
     */
    speed_ratio = fabsf(as->observer_speed) / AS5600_LOW_SPEED_BAND_RAD;
    if (speed_ratio > 1.0f)
        speed_ratio = 1.0f;

    speed_ratio = speed_ratio * speed_ratio * (3.0f - 2.0f * speed_ratio);
    alpha_1ms = AS5600_OBSERVER_ALPHA_LOW +
                (AS5600_OBSERVER_ALPHA_FAST - AS5600_OBSERVER_ALPHA_LOW) * speed_ratio;

    if (fabsf(error) > AS5600_FAST_CORRECTION_RAD)
    {
        if (alpha_1ms < AS5600_FAST_ALPHA_1MS)
            alpha_1ms = AS5600_FAST_ALPHA_1MS;
    }

    /*
     * Two-state alpha-beta observer:
     * - beta = alpha^2 / (2 - alpha) gives a critically damped response;
     * - alpha scales with dt so the bandwidth stays consistent.
     */
    alpha = alpha_1ms * (dt / 0.001f);
    if (alpha < 0.020f)
        alpha = 0.020f;
    else if (alpha > 0.500f)
        alpha = 0.500f;

    beta = (alpha * alpha) / (2.0f - alpha);

    as->observer_angle += alpha * error;
    as->observer_speed += (beta / dt) * error;

    if (as->observer_speed > AS5600_MAX_SPEED_RAD)
        as->observer_speed = AS5600_MAX_SPEED_RAD;
    else if (as->observer_speed < -AS5600_MAX_SPEED_RAD)
        as->observer_speed = -AS5600_MAX_SPEED_RAD;

    /* 用预测角补偿测量与更新之间的单位采样延迟。 */
    as->cont_angle = (as->observer_angle + as->observer_speed * dt) * AS5600_RAD_TO_DEG;
    as->speed_rad = as->observer_speed;
    as->last_raw = as->raw;
    as->sample_valid = 1U;
}
