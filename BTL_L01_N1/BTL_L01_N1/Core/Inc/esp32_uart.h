/**
  * @file    esp32_uart.h
  * @brief   Giao tiep UART1 (PA9/PA10) gui telemetry Fuzzy-PID (e, edot, u, vbase)
  *          tu STM32F103C8T6 sang ESP32 (GPIO16=RX2, GPIO17=TX2) de hien thi tren RobotDashboard.
  *
  * So do noi day (Header P5 - ESP, Baudrate 115200 bps, 8N1):
  *   - STM32 PA9  (USART1_TX) ---> ESP32 GPIO16 (RX2)
  *   - STM32 PA10 (USART1_RX) <--- ESP32 GPIO17 (TX2)
  *   - STM32 GND              <--> ESP32 GND (bat buoc noi chung mass)
  *
  * Dinh dang ban tin gui 20 Hz (moi 50 ms):
  *   e=<err>,edot=<derr>,u=<u>,vbase=<vbase>\r\n
  */

#ifndef __ESP32_UART_H
#define __ESP32_UART_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* Bat/tat module UART ESP32 (1U: Bat, 0U: Tat hoan toan khong anh huong do line) */
#define ESP32_UART_ENABLE           1U

/* Cau hinh ngoai vi USART1 */
#define ESP32_UART_INSTANCE         USART1
#define ESP32_UART_BAUDRATE         115200U
#define ESP32_UART_TX_PIN           GPIO_PIN_9
#define ESP32_UART_RX_PIN           GPIO_PIN_10
#define ESP32_UART_GPIO_PORT        GPIOA

/* Chu ky gui telemetry 20 Hz (50 ms) co loc trung binh 10 mau chong rang cua */
#define ESP32_UART_TX_PERIOD_MS     50U
#define ESP32_UART_TX_BUF_SIZE      64U
#define ESP32_UART_RX_BUF_SIZE      32U

typedef struct {
    float    e;                     /* Sai so vi tri trung binh gui len ESP32 */
    float    edot;                  /* Dao ham sai so trung binh */
    float    u;                     /* Tin hieu lai Fuzzy-PID trung binh */
    float    vbase;                 /* Toc do nen trung binh (%) */
    uint32_t tx_count;              /* So goi telemetry da gui thanh cong */
    uint32_t rx_cmd_count;          /* So lenh LED nhan duoc tu ESP32 */
    int8_t   led_override;          /* -1: Tu dong theo cam bien, 0: Tat PC13, 1: Bat PC13 */
} ESP32_Telemetry_t;

extern UART_HandleTypeDef         g_esp32_huart1;
extern volatile ESP32_Telemetry_t g_esp32_telemetry;

void   ESP32_UART_Init(void);
void   ESP32_UART_SendTelemetry(float e, float edot, float u, float vbase, uint32_t now_ms);
int8_t ESP32_UART_GetLedOverride(void);

#ifdef __cplusplus
}
#endif

#endif /* __ESP32_UART_H */
