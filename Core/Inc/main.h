/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2021 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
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
#include "stm32f4xx_hal.h"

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
#define Brake_Light_Pin GPIO_PIN_0
#define Brake_Light_GPIO_Port GPIOC
#define Susp_Pot_RL_Pin GPIO_PIN_0
#define Susp_Pot_RL_GPIO_Port GPIOA
#define Susp_Pot_RR_Pin GPIO_PIN_1
#define Susp_Pot_RR_GPIO_Port GPIOA
#define Susp_SG_RL_Pin GPIO_PIN_2
#define Susp_SG_RL_GPIO_Port GPIOA
#define Susp_SG_RR_Pin GPIO_PIN_3
#define Susp_SG_RR_GPIO_Port GPIOA
#define HV_Cable_1_MC_Pin GPIO_PIN_4
#define HV_Cable_1_MC_GPIO_Port GPIOA
#define HV_Cable_2_MC_Pin GPIO_PIN_5
#define HV_Cable_2_MC_GPIO_Port GPIOA
#define DC_Link_Voltage_Pin GPIO_PIN_6
#define DC_Link_Voltage_GPIO_Port GPIOA
#define Radiator_fans_right_sense_Pin GPIO_PIN_7
#define Radiator_fans_right_sense_GPIO_Port GPIOA
#define Safe_State_Pin GPIO_PIN_15
#define Safe_State_GPIO_Port GPIOB
#define Green_TSAL_Pin GPIO_PIN_6
#define Green_TSAL_GPIO_Port GPIOC
#define TS_Off_Pin GPIO_PIN_7
#define TS_Off_GPIO_Port GPIOC
#define User_LED_Pin GPIO_PIN_10
#define User_LED_GPIO_Port GPIOA
#define Radiator_fans_left_MC_Pin GPIO_PIN_10
#define Radiator_fans_left_MC_GPIO_Port GPIOC
#define Radiator_fans_right_MC_Pin GPIO_PIN_11
#define Radiator_fans_right_MC_GPIO_Port GPIOC
#define Radiator_fans_left_sense_Pin GPIO_PIN_4
#define Radiator_fans_left_sense_GPIO_Port GPIOB
/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
