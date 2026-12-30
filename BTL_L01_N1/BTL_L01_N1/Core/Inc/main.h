/**
  * @file    main.h
  * @brief   Dinh nghia chan phan cung va khai bao ham dung chung cho xe do line STM32F103C8T6
  */

#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f1xx_hal.h"

/* Chan dieu khien cau H L298N */
#define MOTOR_IN1_Pin           GPIO_PIN_12
#define MOTOR_IN2_Pin           GPIO_PIN_13
#define MOTOR_IN3_Pin           GPIO_PIN_14
#define MOTOR_IN4_Pin           GPIO_PIN_15
#define MOTOR_IN_GPIO_Port      GPIOB

#define MOTOR_ENA_Pin           GPIO_PIN_6      /* TIM4_CH1 -> Banh Phai */
#define MOTOR_ENB_Pin           GPIO_PIN_7      /* TIM4_CH2 -> Banh Trai */
#define MOTOR_EN_GPIO_Port      GPIOB

/* LED bao trang thai tren BluePill (Active-Low) */
#define LED_STATUS_Pin          GPIO_PIN_13
#define LED_STATUS_GPIO_Port    GPIOC

/* Cam bien do line 8 mat Analog (PA0..PA7) */
#define LINE_SENSOR_COUNT       8U
#define LINE_ADC_OVERSAMPLE     6U

void Error_Handler(void);
void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
