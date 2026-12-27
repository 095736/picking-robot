#ifndef __BSP_AS5600_H__
#define __BSP_AS5600_H__

#include "main.h"
#define AS5600_DEV_ADDR          0x36

#define AS5600_REG_CONF          0x07
#define AS5600_REG_RAW_H         0x0C
#define AS5600_REG_RAW_L         0x0D

#define AS5600_CONF_H            0x00
#define AS5600_CONF_L            0x00

#define AS5600_CPR               4096.0f
#define AS5600_COUNT_TO_DEG      (360.0f / AS5600_CPR)
#define AS5600_COUNT_TO_RAD      (6.283185307179586f / AS5600_CPR)

typedef struct
{
    uint16_t raw;             // 0~4095
    float deg;                // 0~360
    float cont_angle;         // 连续、滤波后的机械角（deg）
    float speed_rad;          // 连续、滤波后的机械角速度（rad/s）
    uint16_t last_raw;        // 上一次有效采样
    float observer_angle;     // 二状态观测器角度（rad）
    float observer_speed;     // 二状态观测器速度（rad/s）
    uint8_t initialized;      // 滤波器是否已用首个样本初始化
    uint8_t sample_valid;     // 最近一次采样是否有效
} AS5600_Data_t;

HAL_StatusTypeDef AS5600_WriteReg(uint8_t reg, uint8_t dat);
HAL_StatusTypeDef AS5600_ReadReg(uint8_t reg, uint8_t *buf, uint16_t len);

HAL_StatusTypeDef AS5600_Init(void);
HAL_StatusTypeDef AS5600_GetSample(AS5600_Data_t *as);
void AS5600_Reset(AS5600_Data_t *as);
void AS5600_Update(AS5600_Data_t *as, float dt);
#endif
