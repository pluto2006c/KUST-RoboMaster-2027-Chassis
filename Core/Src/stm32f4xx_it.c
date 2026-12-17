/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32f4xx_it.c
  * @brief   Interrupt Service Routines.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "main.h"
#include "stm32f4xx_it.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <sys/types.h>

#include "bsp.h"
#include "../../User_Lib/user_music.h"
#include "../../User_Algorithm/user_coord.h"
#include <math.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN TD */

/* USER CODE END TD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define CHASSIS_STICK_FULL   (660.0f)  /* 遥控器摇杆满量程 */
#define CHASSIS_MAX_VX       (3.0f)    /* 底盘横向最大速度 m/s */
#define CHASSIS_MAX_VY       (3.0f)    /* 底盘纵向最大速度 m/s */
#define CHASSIS_MAX_OMEGA    (6.0f)    /* 底盘最大旋转角速度 rad/s */
#define GIMBAL_YAW_STICK_GAIN (0.0002f) /* 云台偏航摇杆积分系数 与俯仰一致 单位：度/(ms·摇杆量程) */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/* External variables --------------------------------------------------------*/
extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;
extern TIM_HandleTypeDef htim2;
extern DMA_HandleTypeDef hdma_uart7_rx;
extern DMA_HandleTypeDef hdma_uart8_rx;
extern DMA_HandleTypeDef hdma_uart8_tx;
extern DMA_HandleTypeDef hdma_usart1_rx;
extern DMA_HandleTypeDef hdma_usart3_rx;
extern DMA_HandleTypeDef hdma_usart3_tx;
extern DMA_HandleTypeDef hdma_usart6_rx;
extern DMA_HandleTypeDef hdma_usart6_tx;
extern UART_HandleTypeDef huart8;
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart6;
/* USER CODE BEGIN EV */


/* USER CODE END EV */

/******************************************************************************/
/*           Cortex-M4 Processor Interruption and Exception Handlers          */
/******************************************************************************/
/**
  * @brief This function handles Non maskable interrupt.
  */
void NMI_Handler(void)
{
  /* USER CODE BEGIN NonMaskableInt_IRQn 0 */

  /* USER CODE END NonMaskableInt_IRQn 0 */
  /* USER CODE BEGIN NonMaskableInt_IRQn 1 */
  while (1) {
  }
  /* USER CODE END NonMaskableInt_IRQn 1 */
}

/**
  * @brief This function handles Hard fault interrupt.
  */
void HardFault_Handler(void)
{
  /* USER CODE BEGIN HardFault_IRQn 0 */

  /* USER CODE END HardFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_HardFault_IRQn 0 */
    /* USER CODE END W1_HardFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Memory management fault.
  */
void MemManage_Handler(void)
{
  /* USER CODE BEGIN MemoryManagement_IRQn 0 */

  /* USER CODE END MemoryManagement_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_MemoryManagement_IRQn 0 */
    /* USER CODE END W1_MemoryManagement_IRQn 0 */
  }
}

/**
  * @brief This function handles Pre-fetch fault, memory access fault.
  */
void BusFault_Handler(void)
{
  /* USER CODE BEGIN BusFault_IRQn 0 */

  /* USER CODE END BusFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_BusFault_IRQn 0 */
    /* USER CODE END W1_BusFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Undefined instruction or illegal state.
  */
void UsageFault_Handler(void)
{
  /* USER CODE BEGIN UsageFault_IRQn 0 */

  /* USER CODE END UsageFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_UsageFault_IRQn 0 */
    /* USER CODE END W1_UsageFault_IRQn 0 */
  }
}

/**
  * @brief This function handles System service call via SWI instruction.
  */
void SVC_Handler(void)
{
  /* USER CODE BEGIN SVCall_IRQn 0 */

  /* USER CODE END SVCall_IRQn 0 */
  /* USER CODE BEGIN SVCall_IRQn 1 */

  /* USER CODE END SVCall_IRQn 1 */
}

/**
  * @brief This function handles Debug monitor.
  */
void DebugMon_Handler(void)
{
  /* USER CODE BEGIN DebugMonitor_IRQn 0 */

  /* USER CODE END DebugMonitor_IRQn 0 */
  /* USER CODE BEGIN DebugMonitor_IRQn 1 */

  /* USER CODE END DebugMonitor_IRQn 1 */
}

/**
  * @brief This function handles Pendable request for system service.
  */
void PendSV_Handler(void)
{
  /* USER CODE BEGIN PendSV_IRQn 0 */

  /* USER CODE END PendSV_IRQn 0 */
  /* USER CODE BEGIN PendSV_IRQn 1 */

  /* USER CODE END PendSV_IRQn 1 */
}

/**
  * @brief This function handles System tick timer.
  */
void SysTick_Handler(void)
{
  /* USER CODE BEGIN SysTick_IRQn 0 */
  static float pitch_angle = 0.0f;
  static uint8_t shoot_mode = 0 ;
  static float yaw_world_angle = 0.0f;    /* 云台世界朝向指令 单位：度 俯视逆时针为正 */
  static float chassis_yaw_angle = 0.0f;  /* 底盘朝向估计 指令前馈积分 单位：度 */
  if (user_time_counyer <= 1000000) {
    user_time_counyer ++ ;
  }else {
    user_time_counyer = 0 ;
  }

  /* 电机 Init 完成前跳过控制 (SysTick 可能先于 Init 运行 空 controller 会 HardFault) */
  if (Pitch_MG4010E.can == NULL) {
    HAL_IncTick();
    return;
  }

  /* 上电回零: 俯仰/偏航先回 0 点 摇杆不屏蔽立即生效 */
  static uint8_t yaw_homed = 0;
  if (!yaw_homed && Yaw_MG4010E.encoder_synced) {
      /* 偏航 0 点是朝向 ±360° 整数倍都是 0 点 上电就近归零 俯仰行程有限直接回 0 */
      yaw_world_angle = 360.0f * roundf(KOTECH_Motor_Get_Angle(&Yaw_MG4010E) / 360.0f);
      yaw_homed = 1;
  }

  pitch_angle -= 0.0002*dji_user_dbus.ch1;

  if (pitch_angle > 18.0f)
    pitch_angle = 18.0f;
  else if (pitch_angle < -16.0f)
    pitch_angle = -16.0f;

  KOTECH_Motor_Set_State(&Pitch_MG4010E, pitch_angle);

  /* 云台偏航: 摇杆积分 → 世界朝向指令 位置环 底盘旋转时自动锁方向 */
  yaw_world_angle -= GIMBAL_YAW_STICK_GAIN * (float)dji_user_dbus.ch0;
  KOTECH_Motor_Set_State(&Yaw_MG4010E, 0);

  KOTECH_Motor_Set_State(&Yaw_MG4010E, yaw_world_angle - chassis_yaw_angle);
  DJI_Motor_Set_State(&RW_M3508, -1000);
  DJI_Motor_Set_State(&LW_M3508, 1000);






  if (shoot_mode == 0 || shoot_mode == 1) {
    if (time_counyer(3000)) {
      DJI_Motor_Set_State(&TP_M2006,(float)(DJI_Motor_Get_Angle(&TP_M2006) + 3600.0f));
    }
    // if (DJI_Motor_Get_Speed(&TP_M2006) > 50){
    //   shoot_mode = 1 ;
    //
    // }
  }

  // if (shoot_mode == 1 && DJI_Motor_Get_Speed(&TP_M2006) < 5) {
  //   shoot_mode = 3 ;
  // }
  //
  //
  // //发射机构控制
  // if (shoot_mode == 3) {
  //   //连发
  //   if ( dji_user_dbus.sw2== 1 ){
  //     DJI_Motor_Set_State(&RW_M3508, -6300);
  //     DJI_Motor_Set_State(&LW_M3508, 6300);
  //
  //     //全自动连发
  //     if (dji_user_dbus.sw1 == 2  && shoot_heat_control()) {
  //       if (user_PC.shoot_delay != 0xFFFF && virtual_user_remote.shoot_by_ai == 0) {
  //         virtual_user_remote.shoot_by_ai = 1 ;
  //       }
  //       if (dji_user_dbus.sw1 == 1 && user_delay(user_PC.shoot_delay) ) {
  //         DJI_Motor_Set_State(&TP_M2006,(float)(DJI_Motor_Get_Angle(&TP_M2006) - 1296.0f));
  //         virtual_user_remote.shoot_by_ai = 0 ;
  //       }
  //     }
  //
  //     if (virtual_user_remote.shoot_by_user) {
  //       //发射频率计时
  //       if (user_time_counyer % 100 == 0 && shoot_heat >=  10 ) {
  //         DJI_Motor_Set_State(&TP_M2006,(float)(DJI_Motor_Get_Angle(&TP_M2006) - 1296.0f));
  //         shoot_heat -= 10 ;
  //       }
  //     }
  //     if (virtual_user_remote.custom_key[2] == 1) {
  //       if (user_time_counyer % 1000 == 0) {
  //         DJI_Motor_Set_State(&TP_M2006,(float)(DJI_Motor_Get_Angle(&TP_M2006) + 1296.0f));
  //       }
  //     }
  //   }
  // }
  //
  //全向轮底盘控制 (云台系指令 → 车体系 → 轮速)
  if (user_omni_chassis.wheel_fl.wheel_motor != NULL) {
    const float vx_g  = (float)dji_user_dbus.ch2 / CHASSIS_STICK_FULL * CHASSIS_MAX_VX;
    const float vy_g  = (float)dji_user_dbus.ch3 / CHASSIS_STICK_FULL * CHASSIS_MAX_VY;
    /* 拨轮→底盘角速度 以云台方向为正 (俯视逆时针为正) 若拨轮手感相反在此取反 */
    const float omega = (float)dji_user_dbus.roll / CHASSIS_STICK_FULL * CHASSIS_MAX_OMEGA;

    /* 无陀螺仪: 底盘朝向按指令角速度前馈积分 允许滑移误差
       与 omega 同源 锁向不受拨轮手感符号影响; 若拨轮转动时云台反向加倍转 在此取反 */
    chassis_yaw_angle += Math_Rad2Deg(omega) * 0.001f;

    //云台系 → 车体系 (θ = 云台相对底盘方位角 俯视逆时针为正)
    const float theta = Math_Deg2Rad(Math_WrapAngleDeg(KOTECH_Motor_Get_Angle(&Yaw_MG4010E)));
    const float cos_t = cosf(theta);
    const float sin_t = sinf(theta);

    OmniChassis_Kinematics(&user_omni_chassis,
        vx_g * cos_t - vy_g * sin_t,
        vx_g * sin_t + vy_g * cos_t,
        omega);
    OmniChassis_Set_Motor_Target(&user_omni_chassis);
  }

  KOTECH_Motor_Execute(&user_can_1);
  KOTECH_Motor_Execute(&user_can_2);
  DJI_Motor_Execute(&user_can_1);
  DJI_Motor_Execute(&user_can_2);


  /* USER CODE END SysTick_IRQn 0 */
  HAL_IncTick();
  /* USER CODE BEGIN SysTick_IRQn 1 */

  /* USER CODE END SysTick_IRQn 1 */
}

/******************************************************************************/
/* STM32F4xx Peripheral Interrupt Handlers                                    */
/* Add here the Interrupt Handlers for the used peripherals.                  */
/* For the available peripheral interrupt handler names,                      */
/* please refer to the startup file (startup_stm32f4xx.s).                    */
/******************************************************************************/

/**
  * @brief This function handles DMA1 stream0 global interrupt.
  */
void DMA1_Stream0_IRQHandler(void)
{
  /* USER CODE BEGIN DMA1_Stream0_IRQn 0 */

  /* USER CODE END DMA1_Stream0_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_uart8_tx);
  /* USER CODE BEGIN DMA1_Stream0_IRQn 1 */

  /* USER CODE END DMA1_Stream0_IRQn 1 */
}

/**
  * @brief This function handles DMA1 stream1 global interrupt.
  */
void DMA1_Stream1_IRQHandler(void)
{
  /* USER CODE BEGIN DMA1_Stream1_IRQn 0 */

  /* USER CODE END DMA1_Stream1_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_usart3_rx);
  /* USER CODE BEGIN DMA1_Stream1_IRQn 1 */

  /* USER CODE END DMA1_Stream1_IRQn 1 */
}

/**
  * @brief This function handles DMA1 stream3 global interrupt.
  */
void DMA1_Stream3_IRQHandler(void)
{
  /* USER CODE BEGIN DMA1_Stream3_IRQn 0 */

  /* USER CODE END DMA1_Stream3_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_uart7_rx);
  /* USER CODE BEGIN DMA1_Stream3_IRQn 1 */

  /* USER CODE END DMA1_Stream3_IRQn 1 */
}

/**
  * @brief This function handles DMA1 stream4 global interrupt.
  */
void DMA1_Stream4_IRQHandler(void)
{
  /* USER CODE BEGIN DMA1_Stream4_IRQn 0 */

  /* USER CODE END DMA1_Stream4_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_usart3_tx);
  /* USER CODE BEGIN DMA1_Stream4_IRQn 1 */

  /* USER CODE END DMA1_Stream4_IRQn 1 */
}

/**
  * @brief This function handles DMA1 stream6 global interrupt.
  */
void DMA1_Stream6_IRQHandler(void)
{
  /* USER CODE BEGIN DMA1_Stream6_IRQn 0 */

  /* USER CODE END DMA1_Stream6_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_uart8_rx);
  /* USER CODE BEGIN DMA1_Stream6_IRQn 1 */

  /* USER CODE END DMA1_Stream6_IRQn 1 */
}

/**
  * @brief This function handles CAN1 RX0 interrupts.
  */
void CAN1_RX0_IRQHandler(void)
{
  /* USER CODE BEGIN CAN1_RX0_IRQn 0 */

  /* USER CODE END CAN1_RX0_IRQn 0 */
  HAL_CAN_IRQHandler(&hcan1);
  /* USER CODE BEGIN CAN1_RX0_IRQn 1 */

  /* USER CODE END CAN1_RX0_IRQn 1 */
}

/**
  * @brief This function handles TIM2 global interrupt.
  */
void TIM2_IRQHandler(void)
{
  /* USER CODE BEGIN TIM2_IRQn 0 */

  JScope_Transmit(htim2.Init.AutoReloadPreload + 1);

  /* USER CODE END TIM2_IRQn 0 */
  HAL_TIM_IRQHandler(&htim2);
  /* USER CODE BEGIN TIM2_IRQn 1 */

  /* USER CODE END TIM2_IRQn 1 */
}

/**
  * @brief This function handles USART1 global interrupt.
  */
void USART1_IRQHandler(void)
{
  /* USER CODE BEGIN USART1_IRQn 0 */
  DBUS_Handler(&huart1);
  /* USER CODE END USART1_IRQn 0 */
  HAL_UART_IRQHandler(&huart1);
  /* USER CODE BEGIN USART1_IRQn 1 */

  /* USER CODE END USART1_IRQn 1 */
}

/**
  * @brief This function handles DMA2 stream1 global interrupt.
  */
void DMA2_Stream1_IRQHandler(void)
{
  /* USER CODE BEGIN DMA2_Stream1_IRQn 0 */

  /* USER CODE END DMA2_Stream1_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_usart6_rx);
  /* USER CODE BEGIN DMA2_Stream1_IRQn 1 */

  /* USER CODE END DMA2_Stream1_IRQn 1 */
}

/**
  * @brief This function handles DMA2 stream2 global interrupt.
  */
void DMA2_Stream2_IRQHandler(void)
{
  /* USER CODE BEGIN DMA2_Stream2_IRQn 0 */

  /* USER CODE END DMA2_Stream2_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_usart1_rx);
  /* USER CODE BEGIN DMA2_Stream2_IRQn 1 */

  /* USER CODE END DMA2_Stream2_IRQn 1 */
}

/**
  * @brief This function handles CAN2 RX0 interrupts.
  */
void CAN2_RX0_IRQHandler(void)
{
  /* USER CODE BEGIN CAN2_RX0_IRQn 0 */

  /* USER CODE END CAN2_RX0_IRQn 0 */
  HAL_CAN_IRQHandler(&hcan2);
  /* USER CODE BEGIN CAN2_RX0_IRQn 1 */

  /* USER CODE END CAN2_RX0_IRQn 1 */
}

/**
  * @brief This function handles DMA2 stream6 global interrupt.
  */
void DMA2_Stream6_IRQHandler(void)
{
  /* USER CODE BEGIN DMA2_Stream6_IRQn 0 */

  /* USER CODE END DMA2_Stream6_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_usart6_tx);
  /* USER CODE BEGIN DMA2_Stream6_IRQn 1 */

  /* USER CODE END DMA2_Stream6_IRQn 1 */
}

/**
  * @brief This function handles USART6 global interrupt.
  */
void USART6_IRQHandler(void)
{
  /* USER CODE BEGIN USART6_IRQn 0 */

  /* USER CODE END USART6_IRQn 0 */
  HAL_UART_IRQHandler(&huart6);
  /* USER CODE BEGIN USART6_IRQn 1 */

  /* USER CODE END USART6_IRQn 1 */
}

/**
  * @brief This function handles UART8 global interrupt.
  */
void UART8_IRQHandler(void)
{
  /* USER CODE BEGIN UART8_IRQn 0 */

  /* USER CODE END UART8_IRQn 0 */
  HAL_UART_IRQHandler(&huart8);
  /* USER CODE BEGIN UART8_IRQn 1 */

  /* USER CODE END UART8_IRQn 1 */
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
