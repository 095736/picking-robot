#ifndef __APP_GATEWAY_H
#define __APP_GATEWAY_H

#include "app_comm.h"

#if COMM_GATEWAY
/* 树莓派 UART 网关 (仅 COMM_GATEWAY=1 编译):
 * 下行 AA 55 type payload XOR -> 喂狗 + CAN 主站帧(hop=0) + 本地执行
 * 上行 AA 55 81 mask 3x12B状态 XOR, 每 10ms, 中断发送 */
void Gateway_Init(void);
void Gateway_Poll(void);
#endif

#endif /* __APP_GATEWAY_H */
