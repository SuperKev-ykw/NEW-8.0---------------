#ifndef __SERIAL_H
#define __SERIAL_H

#include <stdio.h>

extern uint8_t Serial_RxPacket[5];
extern volatile uint16_t X_X;
extern volatile uint16_t Y_Y;
extern volatile uint8_t data_received;
extern volatile uint8_t Data_Valid_Flag;
// 环形缓冲区配置
#define RX_BUFFER_SIZE 256  // 增大缓冲区大小

// 串口2相关函数
void Serial2_Init(void);
void Serial2_SendByte(uint8_t Byte);
void Serial2_SendArray(uint8_t *Array, uint16_t Length);
void Serial2_SendString(char *String);
void Serial2_SendNumber(uint32_t Number, uint8_t Length);
void Serial2_Printf(char *format, ...);
void USART2_IRQHandler(void);
void Process_Received_Data(void);

uint8_t Serial2_GetRxFlag(void);
uint8_t Serial2_GetRxData(void);

// 串口3相关函数
void Serial3_Init(void);
void Serial3_SendByte(uint8_t Byte);
void Serial3_SendArray(uint8_t *Array, uint16_t Length);
void Serial3_SendString(char *String);
void Serial3_SendNumber(uint32_t Number, uint8_t Length);
void Serial3_SendPacket(void);
void Serial3_Printf(char *format, ...);
void USART3_IRQHandler(void);
void Process_Received_Data(void);

uint8_t Serial3_GetRxFlag(void);
uint8_t Serial3_GetRxData(void);

#endif
