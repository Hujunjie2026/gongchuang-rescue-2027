/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    iwdg.c
  * @brief   This file provides code for the configuration
  *          of the IWDG instances.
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
/* Includes ------------------------------------------------------------------*/
#include "iwdg.h"

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

IWDG_HandleTypeDef hiwdg;

/* IWDG init function */
void MX_IWDG_Init(void)
{

  /* USER CODE BEGIN IWDG_Init 0 */
  // 超时（用户 2026-10-25 同意标称 1.5 s，README §1.8）：T = 4 × 2^PR × (RLR + 1) / fLSI
  //   = 32 × 1500 / fLSI；fLSI 17 / 32 / 47 kHz（数据手册 Table 35）→ 2.82 / 1.50 / 1.02 s。
  // 最短 1.02 s 要容得下 W25Q16 扇区擦除这类阻塞操作：tSE 最大 400 ms（W25Q16JV Rev H p.62），满足。
  // 喂狗由 safety 任务负责，规则见 safety/wdg_monitor.h。
  // 调试时冻结 IWDG：内核停在断点或单步时 IWDG 也停，否则 1 s 左右就会把芯片复位，没法调试。
  // DBGMCU_APB1_FZ.DBG_IWDG_STOP，参考手册中文版 §33.16.4 p.1261；IWDG 章节 §18.3.3 同样提到这一位
  __HAL_DBGMCU_FREEZE_IWDG();
  /* USER CODE END IWDG_Init 0 */

  /* USER CODE BEGIN IWDG_Init 1 */

  /* USER CODE END IWDG_Init 1 */
  hiwdg.Instance = IWDG;
  hiwdg.Init.Prescaler = IWDG_PRESCALER_32;
  hiwdg.Init.Reload = 1499;
  if (HAL_IWDG_Init(&hiwdg) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN IWDG_Init 2 */

  /* USER CODE END IWDG_Init 2 */

}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

