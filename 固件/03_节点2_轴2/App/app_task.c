#include "app_task.h"
#include "app_comm.h"
#if COMM_GATEWAY
#include "app_gateway.h"
#endif
#include "test.h"
#include "tim.h"
#include "adc.h"
#include "SguanFOC.h"

/* TIM2 更新中断向量: CubeMX 未生成, 定义在此, 分发进 HAL */
void TIM2_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&htim2);
}

void App_Task_Init(void)
{
    /* 中断优先级重排: FOC 20kHz 最高, CAN 次之(µs级), 1kHz 心跳再次。
       覆盖 MspInit 里的默认 0/0/0, 不怕 CubeMX 重生成 */
    HAL_NVIC_SetPriority(TIM2_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM2_IRQn);
    HAL_NVIC_SetPriority(FDCAN1_IT0_IRQn, 1, 0);
    HAL_NVIC_SetPriority(FDCAN1_IT1_IRQn, 1, 0);
    HAL_NVIC_SetPriority(TIM1_TRG_COM_TIM17_IRQn, 2, 0);

    /* 电流 ADC 上电校准一次 (之后由 TIM2 TRGO 在 PWM 谷底触发注入组) */
    (void)HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED);

    Comm_Init();

    /* 注入组: 使能一次, 之后每个 TIM2 更新事件(计数器归零=零矢量中点)自动触发,
       两个 rank 顺次转换, FOC ISR 直接读 JDR1/JDR2 (无需 JEOC 中断) */
    (void)HAL_ADCEx_InjectedStart(&hadc2);

    /* 使能 TIM2 更新中断 = FOC 调度入口 (PWM 已在 main 启动, 计数器在跑) */
    __HAL_TIM_ENABLE_IT(&htim2, TIM_IT_UPDATE);
}

void App_Task_Loop(void)
{
    Comm_Poll();
#if COMM_GATEWAY
    Gateway_Poll();
#endif
    SguanFOC_main_Loop();   /* START 初始化序列(5.2s阻塞) + printf 任务 */
}

/* 系统唯一心跳入口: TIM2=20kHz FOC, TIM17=1kHz 心跳 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM2)
    {
#if USER_PWM_CENTER_ALIGNED
        /* 中心对齐: 谷底和顶点各来一次更新中断, 只在"向上计数"那一拍(谷底)
           执行 FOC —— 这样控制率仍是 20kHz, 且采样点与载波谷底对齐。
           顶点那一拍只清标志, 不跑环路。 */
        if (__HAL_TIM_IS_TIM_COUNTING_DOWN(htim) == 0U)
#endif
        SguanFOC_High_Loop();
    }
    else if (htim->Instance == TIM17)
    {
        AS5600_TimerTick();
        Comm_OnTick();
        SguanFOC_Low_Loop();
    }
}
