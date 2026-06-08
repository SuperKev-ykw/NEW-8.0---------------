#include "Laser.h"
#include "stm32f10x.h"

void Laser_Init(void)
{
	// 1. ʹ��GPIOD�˿�ʱ��
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOD, ENABLE);
	
	// 2. ����GPIO��ʼ���ṹ��
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;    // 开漏输出模式�������ģʽ
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5;           // ����PD5����
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;   // �������50MHz
	
	// 3. ��ʼ��GPIOD����
	GPIO_Init(GPIOD, &GPIO_InitStructure);
	
	// ��ʼ״̬���رռ��⣨�͵�ƽ���������Գ�ʼ�øߣ�
	GPIO_SetBits(GPIOD, GPIO_Pin_5);
}

// �򿪼��⣨�͵�ƽ������
void Laser_On(void)
{
	GPIO_ResetBits(GPIOD, GPIO_Pin_5);
}

// �رռ��⣨�͵�ƽ������
void Laser_Off(void)
{
	GPIO_SetBits(GPIOD, GPIO_Pin_5);
}

// �л�����״̬
void Laser_Toggle(void)
{
	GPIOD->ODR ^= GPIO_Pin_5;
}
