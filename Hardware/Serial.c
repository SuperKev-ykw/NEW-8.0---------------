/**
  * @file    Serial.c
  * @brief   串口通信驱动文件
  * @details 实现了串口2和串口3的初始化、发送和接收功能
  *          串口2：PA2(TX), PA3(RX) - 用于printf调试输出
  *          串口3：PB10(TX), PB11(RX) - 用于接收坐标数据包
  * @author
  * @date    2026-03-21
  */

#include "stm32f10x.h"
#include <stdio.h>
#include <stdarg.h>
#include "Serial.h"

// 数据有效性标志
volatile uint8_t Data_Valid_Flag = 0;

extern uint32_t System_Tick_Count;
extern uint32_t X_Data_Tick;
// extern uint32_t frame_count;           // 有效坐标帧累计计数（定义在main.c）


/**
  * @brief   X坐标（全局变量）
  * @note    由串口3中断自动更新，可直接读取
  */
volatile uint16_t X_X = 0;

/**
  * @brief   Y坐标（全局变量）
  * @note    由串口3中断自动更新，可直接读取
  */
volatile uint16_t Y_Y = 0;

volatile uint8_t data_received = 0;

// 环形缓冲区结构体
typedef struct {
    uint8_t buffer[RX_BUFFER_SIZE];
    volatile uint16_t head;  // 写指针
    volatile uint16_t tail;  // 读指针
    volatile uint16_t count; // 缓冲区数据量
} RingBuffer;

// 环形缓冲区实例
RingBuffer rxBuffer = {
    .head = 0,
    .tail = 0,
    .count = 0
};

// 串口接收状态机
 typedef enum {
    STATE_WAIT_HEADER,          // 等待帧头
    STATE_RECEIVE_DATA,			// 接收数据内容
    STATE_WAIT_TAIL     		// 等待帧尾
} ReceiveState;

ReceiveState state = STATE_WAIT_HEADER;			// 当前接收状态

// 环形缓冲区操作函数
// 向环形缓冲区写入一个字节
void RingBuffer_Write(RingBuffer *rb, uint8_t data) {
    if (rb->count < RX_BUFFER_SIZE) {
        rb->buffer[rb->head] = data;
        rb->head = (rb->head + 1) % RX_BUFFER_SIZE;
        rb->count++;
    }
    // 缓冲区满时，新数据会覆盖旧数据
    else {
        rb->buffer[rb->head] = data;
        rb->head = (rb->head + 1) % RX_BUFFER_SIZE;
        rb->tail = (rb->tail + 1) % RX_BUFFER_SIZE;
    }
}

// 从环形缓冲区读取一个字节
uint8_t RingBuffer_Read(RingBuffer *rb) {
    if (rb->count > 0) {
        uint8_t data = rb->buffer[rb->tail];
        rb->tail = (rb->tail + 1) % RX_BUFFER_SIZE;
        rb->count--;
        return data;
    }
    return 0;
}

// 检查环形缓冲区是否为空
uint8_t RingBuffer_IsEmpty(RingBuffer *rb) {
    return (rb->count == 0);
}

// 检查环形缓冲区是否已满
uint8_t RingBuffer_IsFull(RingBuffer *rb) {
    return (rb->count >= RX_BUFFER_SIZE);
}

// 获取环形缓冲区中的数据量
uint16_t RingBuffer_GetCount(RingBuffer *rb) {
    return rb->count;
}

/**
  * @brief   发送数据包数组
  * @note    数据包格式：FF D0 D1 D2 D3 FE
  *          用于Serial3_SendPacket函数发送数据
  */
uint8_t Serial_TxPacket[4];

/*============================================================================*/
/*                            串口2相关函数                                     */
/*                       PA2(TX) PA3(RX) 波特率115200                             */
/*============================================================================*/

/**
  * @brief   串口2信息结构体
  */
typedef struct
{
	uint8_t RxData;  // 接收到的单字节数据
	uint8_t RxFlag;  // 接收完成标志位（1表示有新数据）
} Serial2_Info;

Serial2_Info Serial2;  // 串口2信息实例

/**
  * @brief   串口2初始化函数
  * @details 初始化USART2，配置GPIO和中断
  *          - TX: PA2 复用推挽输出
  *          - RX: PA3 上拉输入
  *          - 波特率: 115200
  *          - 数据位: 8位
  *          - 停止位: 1位
  *          - 校验位: 无
  *          - 中断: 接收中断使能
  * @param   无
  * @retval  无
  */
void Serial2_Init(void)
{
	// 使能USART2和GPIOA时钟
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
	
	// 配置GPIO
	GPIO_InitTypeDef GPIO_InitStructure;
	// PA2: TX 复用推挽输出
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	// PA3: RX 上拉输入
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	// 配置USART参数
	USART_InitTypeDef USART_InitStructure;
	USART_InitStructure.USART_BaudRate = 115200;                              // 波特率
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;  // 无硬件流控
	USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;         // 收发模式
	USART_InitStructure.USART_Parity = USART_Parity_No;                     // 无校验
	USART_InitStructure.USART_StopBits = USART_StopBits_1;                  // 1位停止位
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;             // 8位数据位
	USART_Init(USART2, &USART_InitStructure);
	
	// 使能接收中断
	USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
	
	// 配置NVIC中断优先级
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
	
	NVIC_InitTypeDef NVIC_InitStructure;
	NVIC_InitStructure.NVIC_IRQChannel = USART2_IRQn;                       // USART2中断通道
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;                         // 使能中断通道
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;               // 抢占优先级1
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;                      // 子优先级1
	NVIC_Init(&NVIC_InitStructure);
	
	// 使能USART2
	USART_Cmd(USART2, ENABLE);
}

/**
  * @brief   串口2发送单个字节
  * @param   Byte 要发送的字节
  * @retval  无
  */
void Serial2_SendByte(uint8_t Byte)
{
	USART_SendData(USART2, Byte);                                          // 写入数据寄存器
	while (USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET);          // 等待发送缓冲区空
}

/**
  * @brief   串口2发送数组
  * @param   Array 要发送的数组指针
  * @param   Length 数组长度
  * @retval  无
  */
void Serial2_SendArray(uint8_t *Array, uint16_t Length)
{
	uint16_t i;
	for (i = 0; i < Length; i ++)
	{
		Serial2_SendByte(Array[i]);
	}
}

/**
  * @brief   串口2发送字符串
  * @param   String 要发送的字符串指针（以'\0'结尾）
  * @retval  无
  */
void Serial2_SendString(char *String)
{
	uint8_t i;
	for (i = 0; String[i] != '\0'; i ++)
	{
		Serial2_SendByte(String[i]);
	}
}

/**
  * @brief   计算X的Y次方（内部使用）
  * @param   X 底数
  * @param   Y 指数
  * @retval  X^Y的结果
  */
uint32_t Serial_Pow(uint32_t X, uint32_t Y)
{
	uint32_t Result = 1;
	while (Y --)
	{
		Result *= X;
	}
	return Result;
}

/**
  * @brief   串口2发送数字（按位发送）
  * @param   Number 要发送的数字
  * @param   Length 数字位数
  * @retval  无
  * @example Serial2_SendNumber(123, 3) 发送字符'1','2','3'
  */
void Serial2_SendNumber(uint32_t Number, uint8_t Length)
{
	uint8_t i;
	for (i = 0; i < Length; i ++)
	{
		Serial2_SendByte(Number / Serial_Pow(10, Length - i - 1) % 10 + '0');
	}
}

/**
  * @brief   串口2格式化输出（类似printf）
  * @param   format 格式化字符串
  * @param   ... 可变参数
  * @retval  无
  * @example Serial2_Printf("X=%d, Y=%d\n", X_X, Y_Y);
  */
void Serial2_Printf(char *format, ...)
{
	char String[100];
	va_list arg;
	va_start(arg, format);
	vsprintf(String, format, arg);
	va_end(arg);
	Serial2_SendString(String);
}

/**
  * @brief   获取串口2接收标志位
  * @param   无
  * @retval  1: 有新数据接收  0: 无新数据
  * @note    读取后自动清除标志位
  */
uint8_t Serial2_GetRxFlag(void)
{
	if (Serial2.RxFlag == 1)
	{
		Serial2.RxFlag = 0;  // 清除标志位
		return 1;
	}
	return 0;
}

/**
  * @brief   获取串口2接收到的数据
  * @param   无
  * @retval  接收到的单字节数据
  */
uint8_t Serial2_GetRxData(void)
{
	return Serial2.RxData;
}



// 串口2接收中断处理函数
void USART2_IRQHandler(void) {
    if (USART_GetITStatus(USART2, USART_IT_RXNE) != RESET) {
        uint8_t received = USART_ReceiveData(USART2);  // 读取接收到的数据
        
        // 将数据写入环形缓冲区
        RingBuffer_Write(&rxBuffer, received);
        
        // 设置接收标志位
        Serial2.RxData = received;
        Serial2.RxFlag = 1;
    }
}

// 从环形缓冲区中解析数据
void Process_Received_Data(void)
{
    static uint8_t rx_state = 0;
    static uint8_t rx_buf[4];
    static uint8_t rx_index = 0;

    while (!RingBuffer_IsEmpty(&rxBuffer))
    {
        uint8_t received = RingBuffer_Read(&rxBuffer);

        switch (rx_state)
        {
            case 0: // 等待帧头 0xAA
                if (received == 0xAA)
                {
                    rx_index = 0;
                    rx_state = 1;
                }
                break;

            case 1: // 固定接收 4 个数据字节
                rx_buf[rx_index++] = received;

                if (rx_index >= 4)
                {
                    rx_state = 2;
                }
                break;

            case 2: // 等待帧尾 0xFF
                if (received == 0xFF)
                {
                    X_X = ((uint16_t)rx_buf[0] << 8) | rx_buf[1];
                    Y_Y = ((uint16_t)rx_buf[2] << 8) | rx_buf[3];

                    data_received = 1;
                    Data_Valid_Flag = 1;
                    X_Data_Tick = System_Tick_Count;  // 记录有效数据时间戳，防超时误判
                    // frame_count++;                     // 收到一帧有效坐标，累计计数
                }
                else if (received == 0xAA)
                {
                    // 如果帧尾错误，但当前字节又是新的帧头，则直接重新同步
                    rx_index = 0;
                    rx_state = 1;
                    break;
                }

                rx_state = 0;
                break;

            default:
                rx_state = 0;
                rx_index = 0;
                break;
        }
    }
}
