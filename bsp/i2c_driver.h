/*
    文件名：软件IIC（支持双路）
    模块名：IIC
    日期：2025/4/25
*/

#ifndef __I2C_DRIVER_H 
#define __I2C_DRIVER_H

#include "stm32f1xx_hal.h"
#include "delay.h"

#define DELYATIME 10

/* I2C1 引脚定义（连接编码器1） */
#define I2C1_SCL_PORT   GPIOB
#define I2C1_SCL_GPIO   GPIO_PIN_8
#define I2C1_SDA_PORT   GPIOB
#define I2C1_SDA_GPIO   GPIO_PIN_9

/* I2C2 引脚定义（连接编码器2） */
#define I2C2_SCL_PORT   GPIOB
#define I2C2_SCL_GPIO   GPIO_PIN_10
#define I2C2_SDA_PORT   GPIOB
#define I2C2_SDA_GPIO   GPIO_PIN_11

/* I2C1 操作宏 */
#define I2C1_SCL_H  HAL_GPIO_WritePin(I2C1_SCL_PORT, I2C1_SCL_GPIO, GPIO_PIN_SET)
#define I2C1_SCL_L  HAL_GPIO_WritePin(I2C1_SCL_PORT, I2C1_SCL_GPIO, GPIO_PIN_RESET)
#define I2C1_SDA_H  HAL_GPIO_WritePin(I2C1_SDA_PORT, I2C1_SDA_GPIO, GPIO_PIN_SET)
#define I2C1_SDA_L  HAL_GPIO_WritePin(I2C1_SDA_PORT, I2C1_SDA_GPIO, GPIO_PIN_RESET)
#define I2C1_SDA_READ  HAL_GPIO_ReadPin(I2C1_SDA_PORT, I2C1_SDA_GPIO)

/* I2C2 操作宏 */
#define I2C2_SCL_H  HAL_GPIO_WritePin(I2C2_SCL_PORT, I2C2_SCL_GPIO, GPIO_PIN_SET)
#define I2C2_SCL_L  HAL_GPIO_WritePin(I2C2_SCL_PORT, I2C2_SCL_GPIO, GPIO_PIN_RESET)
#define I2C2_SDA_H  HAL_GPIO_WritePin(I2C2_SDA_PORT, I2C2_SDA_GPIO, GPIO_PIN_SET)
#define I2C2_SDA_L  HAL_GPIO_WritePin(I2C2_SDA_PORT, I2C2_SDA_GPIO, GPIO_PIN_RESET)
#define I2C2_SDA_READ  HAL_GPIO_ReadPin(I2C2_SDA_PORT, I2C2_SDA_GPIO)

/* 初始化函数 */
void I2C1_Init(void);
void I2C2_Init(void);

/* I2C1 基本操作函数 */
void I2C1_Start(void);
void I2C1_Stop(void);
void I2C1_SendByte(uint8_t byte);
uint8_t I2C1_WaitAck(void);
uint8_t I2C1_ReadByte(void);
void I2C1_Ack(void);
void I2C1_NAck(void);

/* I2C2 基本操作函数（类似） */
void I2C2_Start(void);
void I2C2_Stop(void);
void I2C2_SendByte(uint8_t byte);
uint8_t I2C2_WaitAck(void);
uint8_t I2C2_ReadByte(void);
void I2C2_Ack(void);
void I2C2_NAck(void);

#endif
