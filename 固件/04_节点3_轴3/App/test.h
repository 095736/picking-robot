#ifndef __TEST_H__
#define __TEST_H__
#include "bsp_sys.h"

extern AS5600_Data_t g_as5600;

void AS5600_Task(void);
void AS5600_TimerTick(void);

#endif
