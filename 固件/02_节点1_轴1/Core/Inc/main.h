/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32g4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/

/* USER CODE BEGIN Private defines */

/* ---- PWM 载波几何: 只改这一处, tim.c / Motor.Duty / FOC 中断门控 自动跟随 ----
 *  1 = 中心对齐 (简历口径): ARR=4249 -> 20kHz = 170MHz/(2*4250)
 *      谷底与顶点各产生一次更新事件, FOC ISR 只在谷底那一拍执行 (见 app_task.c)
 *  0 = 边沿对齐:            ARR=8499 -> 20kHz = 170MHz/8500
 * 两种模式 ADC 注入组都靠 TIM2_CH4 比较事件在谷底触发。 */
#ifndef USER_PWM_CENTER_ALIGNED
#define USER_PWM_CENTER_ALIGNED   1
#endif
#define USER_PWM_ARR    ((USER_PWM_CENTER_ALIGNED) ? 4249U : 8499U)

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
