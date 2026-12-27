#ifndef __APP_TASK_H
#define __APP_TASK_H

void App_Task_Init(void);   /* main 上下文: 通信栈初始化 (须在 MX_FDCAN1_Init 之后) */
void App_Task_Loop(void);   /* 主循环: 通信轮询 (与 AS5600_Task 一起跑) */

#endif /* __APP_TASK_H */
