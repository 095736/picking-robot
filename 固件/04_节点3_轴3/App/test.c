#include "bsp_sys.h"

AS5600_Data_t g_as5600;

/* FOC 编码器外推基准 (User_Encoder_ReadRad 在20kHz中断消费) */
volatile float    Enc_Base_Rad = 0.0f;   /* 0~2π 基准角 (rad) */
volatile uint8_t  Enc_Seq     = 0U;

static volatile uint32_t as5600_tick_count;
static uint32_t as5600_last_tick;

void AS5600_Task(void)
{
    uint32_t tick_now;
    uint32_t elapsed_ticks;
    uint32_t primask;

    primask = __get_PRIMASK();
    __disable_irq();
    tick_now = as5600_tick_count;
    if (!primask)
        __enable_irq();

    if (tick_now == 0U)
        return;

    elapsed_ticks = tick_now - as5600_last_tick;
    if (elapsed_ticks == 0U)
        return;

    if (AS5600_GetSample(&g_as5600) == HAL_OK)
    {
        AS5600_Update(&g_as5600, (float)elapsed_ticks * 0.001f);
        as5600_last_tick = tick_now;

        /* 发布 0~2π 基准角 (cont_angle 多圈deg → 单圈rad) */
        {
            float rad = g_as5600.cont_angle * (3.14159265f / 180.0f);
            rad -= 6.28318531f * (float)((int32_t)(rad / 6.28318531f));
            if (rad < 0.0f) rad += 6.28318531f;
            Enc_Base_Rad = rad;
            Enc_Seq++;      /* u8自增, ISR端 != 比较检测变化, 无需临界区 */
        }
    }
}

void AS5600_TimerTick(void)
{
    as5600_tick_count++;
}



