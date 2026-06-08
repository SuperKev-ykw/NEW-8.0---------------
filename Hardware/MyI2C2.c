#include "stm32f10x.h"
#include "Delay.h"

/* �ڶ�·���I2C���Ŷ��壬��������GY-87������ģ�� */
#define MYI2C2_PORT        GPIOB
#define MYI2C2_SCL_PIN     GPIO_Pin_6
#define MYI2C2_SDA_PIN     GPIO_Pin_7
#define MYI2C2_RCC_PORT    RCC_APB2Periph_GPIOB

/* дSCL���ŵ�ƽ */
void MyI2C2_W_SCL(uint8_t BitValue)
{
	GPIO_WriteBit(MYI2C2_PORT, MYI2C2_SCL_PIN, (BitAction)BitValue);
	Delay_us(10);
}

/* дSDA���ŵ�ƽ */
void MyI2C2_W_SDA(uint8_t BitValue)
{
	GPIO_WriteBit(MYI2C2_PORT, MYI2C2_SDA_PIN, (BitAction)BitValue);
	Delay_us(10);
}

/* ��SDA���ŵ�ƽ */
uint8_t MyI2C2_R_SDA(void)
{
	uint8_t BitValue;
	BitValue = GPIO_ReadInputDataBit(MYI2C2_PORT, MYI2C2_SDA_PIN);
	Delay_us(10);
	return BitValue;
}

/* ��ʼ��I2C2����Ϊ��©���ģʽ */
void MyI2C2_Init(void)
{
	RCC_APB2PeriphClockCmd(MYI2C2_RCC_PORT, ENABLE);

	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_OD;
	GPIO_InitStructure.GPIO_Pin = MYI2C2_SCL_PIN | MYI2C2_SDA_PIN;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(MYI2C2_PORT, &GPIO_InitStructure);

	/* ��ʼ״̬SCL��SDA��Ϊ�ߵ�ƽ */
	GPIO_SetBits(MYI2C2_PORT, MYI2C2_SCL_PIN | MYI2C2_SDA_PIN);
}

/* ����I2C��ʼ�ź� */
void MyI2C2_Start(void)
{
	MyI2C2_W_SDA(1);
	MyI2C2_W_SCL(1);
	MyI2C2_W_SDA(0);
	MyI2C2_W_SCL(0);
}

/* ����I2Cֹͣ�ź� */
void MyI2C2_Stop(void)
{
	MyI2C2_W_SDA(0);
	MyI2C2_W_SCL(1);
	MyI2C2_W_SDA(1);
}

/* ����һ���ֽ����� */
void MyI2C2_SendByte(uint8_t Byte)
{
	uint8_t i;
	for (i = 0; i < 8; i ++)
	{
		MyI2C2_W_SDA(!!(Byte & (0x80 >> i)));
		MyI2C2_W_SCL(1);
		MyI2C2_W_SCL(0);
	}
}

/* ����һ���ֽ����� */
uint8_t MyI2C2_ReceiveByte(void)
{
	uint8_t i, Byte = 0x00;
	MyI2C2_W_SDA(1);
	for (i = 0; i < 8; i ++)
	{
		MyI2C2_W_SCL(1);
		if (MyI2C2_R_SDA()){Byte |= (0x80 >> i);}
		MyI2C2_W_SCL(0);
	}
	return Byte;
}

/* ����Ӧ���ź� */
void MyI2C2_SendAck(uint8_t AckBit)
{
	MyI2C2_W_SDA(AckBit);
	MyI2C2_W_SCL(1);
	MyI2C2_W_SCL(0);
}

/* ����Ӧ���ź� */
uint8_t MyI2C2_ReceiveAck(void)
{
	uint8_t AckBit;
	MyI2C2_W_SDA(1);
	MyI2C2_W_SCL(1);
	AckBit = MyI2C2_R_SDA();
	MyI2C2_W_SCL(0);
	return AckBit;
}
