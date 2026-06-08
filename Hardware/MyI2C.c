#include "stm32f10x.h"
#include "Delay.h"

/* ��һ·���I2C���Ŷ��壺����OLED��Ļͨ�ţ�ʹ��PB4(SCL)��PB3(SDA) */
#define MYI2C_PORT        GPIOB         /* I2Cʹ�õ�GPIO�˿� */
#define MYI2C_SCL_PIN     GPIO_Pin_4    /* SCL����ΪPB4���踴��JTAG���� */
#define MYI2C_SDA_PIN     GPIO_Pin_3    /* SDA����ΪPB3���踴��JTAG���� */
#define MYI2C_RCC_PORT    RCC_APB2Periph_GPIOB  /* GPIOB�˿�ʱ�� */

/* �ڲ��������� */

/**
  * @brief  ��I2CдSCL���ŵ�ƽ
  * @param  BitValue: Ҫд��ĵ�ƽֵ����Χ0~1
  * @retval ��
  */
void MyI2C_W_SCL(uint8_t BitValue)
{
	GPIO_WriteBit(MYI2C_PORT, MYI2C_SCL_PIN, (BitAction)BitValue);
	Delay_us(10);
}

/**
  * @brief  ��I2CдSDA���ŵ�ƽ
  * @param  BitValue: Ҫд��ĵ�ƽֵ����Χ0~1
  * @retval ��
  */
void MyI2C_W_SDA(uint8_t BitValue)
{
	GPIO_WriteBit(MYI2C_PORT, MYI2C_SDA_PIN, (BitAction)BitValue);
	Delay_us(10);
}

/**
  * @brief  ��I2C��SDA���ŵ�ƽ
  * @param  ��
  * @retval SDA���ŵ�ǰ��ƽֵ����Χ0~1
  */
uint8_t MyI2C_R_SDA(void)
{
	uint8_t BitValue;
	BitValue = GPIO_ReadInputDataBit(MYI2C_PORT, MYI2C_SDA_PIN);
	Delay_us(10);
	return BitValue;
}

/**
  * @brief  ��ʼ��I2C�ӿ�
  * @param  ��
  * @retval ��
  */
void MyI2C_Init(void)
{
	/* ����GPIOBʱ�� */
	RCC_APB2PeriphClockCmd(MYI2C_RCC_PORT, ENABLE);
	
	/* 1. ����GPIOB��AFIOʱ�ӣ�PB3/PB4ΪJTAG���ţ���ҪAFIO��ӳ�� */
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);
	
	/* 2. ����JTAG���ܣ��ͷ�PB3/PB4������Ϊ��ͨIOʹ�� */
	GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);
	
	/* GPIO����Ϊ��©���ģʽ */
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_OD;
	GPIO_InitStructure.GPIO_Pin = MYI2C_SCL_PIN | MYI2C_SDA_PIN;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(MYI2C_PORT, &GPIO_InitStructure);
	
	/* ��ʼ״̬SCL��SDA��Ϊ�ߵ�ƽ */
	GPIO_SetBits(MYI2C_PORT, MYI2C_SCL_PIN | MYI2C_SDA_PIN);
}

/* ���º���ΪI2CЭ����غ��� */

/**
  * @brief  ����I2C��ʼ�ź�
  * @param  ��
  * @retval ��
  */
void MyI2C_Start(void)
{
	MyI2C_W_SDA(1);
	MyI2C_W_SCL(1);
	MyI2C_W_SDA(0);
	MyI2C_W_SCL(0);
}

/**
  * @brief  ����I2Cֹͣ�ź�
  * @param  ��
  * @retval ��
  */
void MyI2C_Stop(void)
{
	MyI2C_W_SDA(0);
	MyI2C_W_SCL(1);
	MyI2C_W_SDA(1);
}

/**
  * @brief  ����һ���ֽ�����
  * @param  Byte: Ҫ���͵��ֽ�
  * @retval ��
  */
void MyI2C_SendByte(uint8_t Byte)
{
	uint8_t i;
	for (i = 0; i < 8; i ++)
	{
		MyI2C_W_SDA(!!(Byte & (0x80 >> i)));
		MyI2C_W_SCL(1);
		MyI2C_W_SCL(0);
	}
}

/**
  * @brief  ����һ���ֽ�����
  * @param  ��
  * @retval ���յ����ֽ�
  */
uint8_t MyI2C_ReceiveByte(void)
{
	uint8_t i, Byte = 0x00;
	MyI2C_W_SDA(1);
	for (i = 0; i < 8; i ++)
	{
		MyI2C_W_SCL(1);
		if (MyI2C_R_SDA()){Byte |= (0x80 >> i);}
		MyI2C_W_SCL(0);
	}
	return Byte;
}

/**
  * @brief  ����Ӧ���ź�
  * @param  AckBit: Ӧ��λ��0��ʾӦ��1��ʾ��Ӧ��
  * @retval ��
  */
void MyI2C_SendAck(uint8_t AckBit)
{
	MyI2C_W_SDA(AckBit);
	MyI2C_W_SCL(1);
	MyI2C_W_SCL(0);
}

/**
  * @brief  ����Ӧ���ź�
  * @param  ��
  * @retval ���յ���Ӧ��λ��0��ʾӦ��1��ʾ��Ӧ��
  */
uint8_t MyI2C_ReceiveAck(void)
{
	uint8_t AckBit;
	MyI2C_W_SDA(1);
	MyI2C_W_SCL(1);
	AckBit = MyI2C_R_SDA();
	MyI2C_W_SCL(0);
	return AckBit;
}
