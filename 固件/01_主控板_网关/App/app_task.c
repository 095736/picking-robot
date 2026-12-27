#include "app_task.h"
#include "app_comm.h"
#include "app_gateway.h"
#include "tim.h"
#include "adc.h"

/* ============================================================================
 * 主控板 (第 4 块板): 纯网关, 不驱动电机
 *
 * 与节点固件的区别:
 *   - 不启动 TIM2 20kHz 更新中断 (没有 FOC 要跑)
 *   - 不跑 SguanFOC_main_Loop / High_Loop / Low_Loop
 *   - 不读 AS5600 (没有编码器)
 *   - TIM17 1kHz 只保留 Comm_OnTick (看门狗/节拍)
 *
 * 工程里 SguanFOC.c / test.c / bsp_as5600.c 仍在文件列表中 (避免改 uvprojx),
 * 但主控板一个都不调用, 链接进来不占执行时间, 只占一点 Flash。
 * ==========================================================================*/

void App_Task_Init(void)
{
    /* CAN 优先级: 比节点板更宽松 (主控不跑 20kHz FOC, 不会被电机打断) */
    HAL_NVIC_SetPriority(FDCAN1_IT0_IRQn, 1, 0);
    HAL_NVIC_SetPriority(FDCAN1_IT1_IRQn, 1, 0);
    HAL_NVIC_SetPriority(TIM1_TRG_COM_TIM17_IRQn, 2, 0);

    Comm_Init();        /* FDCAN 滤波/通知/启动 */
    Gateway_Init();     /* UART2 单字节中断接收 */
}

void App_Task_Loop(void)
{
    Comm_Poll();        /* 收 STATUS / ACK, 维护镜像, 看门狗 */
    Gateway_Poll();     /* UART 下行解析 -> 按轴点名下发; 100Hz 状态上行 */
}

/* 1kHz 心跳入口: 主控只需要节拍, 不需要电机状态机 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM17)
    {
        Comm_OnTick();
    }
}
