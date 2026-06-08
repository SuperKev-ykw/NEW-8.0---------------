#include "stm32f10x.h"                  // STM32F10xϵ������Ĵ�������ͷ�ļ�

/**
  * @brief  LED��ʼ��������PC13���ţ�
  * @param  ��
  * @retval ��
  * @note   1. LEDӲ�����ӣ�PC13��������͵�ƽ�������ߵ�ƽϨ��
  *         2. ����Ϊ�������ģʽ��50MHz������ʣ���ʼ����Ĭ��Ϩ��LED��
  */
void LED_Init(void)
{
	// 1. ʹ��GPIOE�˿�ʱ�ӣ�LED������GPIOE��
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOE, ENABLE);
	
	// 2. ����GPIO��ʼ���ṹ�岢���ò���
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;    // �������ģʽ���ʺ�����LED��
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11 | GPIO_Pin_12;          // ����PE11����
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;   // �������50MHz��LED�޸���Ҫ�󣬼������ã�
	
	// 3. ��ʼ��GPIOE����
	GPIO_Init(GPIOE, &GPIO_InitStructure);
	
	// 4. ��ʼ����Ĭ��Ϩ��LED��PE11�õ͵�ƽ��	
	GPIO_ResetBits(GPIOE, GPIO_Pin_11);
	GPIO_ResetBits(GPIOE, GPIO_Pin_12);
}

/**
  * @brief  ����LED1����
  * @param  ��
  * @retval ��
  * @note   PE11����ߵ�ƽ������LED1������Ӳ���߼����ߵ�ƽ����
  */
void LED1_ON(void)
{
	GPIO_SetBits(GPIOE, GPIO_Pin_11);  // ��PE11������Ϊ�ߵ�ƽ
}

/**
  * @brief  Ϩ��LED1����
  * @param  ��
  * @retval ��
  * @note   PE11����͵�ƽ������LED1Ϩ��Ӳ���߼����͵�ƽ��
  */
void LED1_OFF(void)
{
	GPIO_ResetBits(GPIOE, GPIO_Pin_11);    // ��PE11������Ϊ�͵�ƽ			
}

/**
  * @brief  LED1״̬��ת����		
  * @param  ��
  * @retval ��
  * @note   ��ȡ��ǰPE11���״̬���������������������ⲿ������¼״̬
  */
void LED1_Turn(void)
{
	// ��ȡPE11��ǰ�����ƽ��0=�͵�ƽ���𣩣�1=�ߵ�ƽ������
	if (GPIO_ReadOutputDataBit(GPIOE, GPIO_Pin_11) == 0)
	{
		GPIO_SetBits(GPIOE, GPIO_Pin_11);    // ��ǰ����øߵ�ƽ����
	}
	else
	{
		GPIO_ResetBits(GPIOE, GPIO_Pin_11);  // ��ǰ�����õ͵�ƽϨ��	
	}
}


/**
  * @brief  ����LED2����
  * @param  ��
  * @retval ��
  * @note   PE12����ߵ�ƽ������LED2������Ӳ���߼����ߵ�ƽ����
  */
void LED2_ON(void)
{
	GPIO_SetBits(GPIOE, GPIO_Pin_12);  // ��PE12������Ϊ�ߵ�ƽ
}

/**
  * @brief  Ϩ��LED2����
  * @param  ��
  * @retval ��
  * @note   PE12����͵�ƽ������LED2Ϩ��Ӳ���߼����͵�ƽ��
  */
void LED2_OFF(void)
{
	GPIO_ResetBits(GPIOE, GPIO_Pin_12);    // ��PE12������Ϊ�͵�ƽ			
}

/**
  * @brief  LED2״̬��ת����		
  * @param  ��
  * @retval ��
  * @note   ��ȡ��ǰPE12���״̬���������������������ⲿ������¼״̬
  */
void LED2_Turn(void)
{
	// ��ȡPE12��ǰ�����ƽ��0=�͵�ƽ���𣩣�1=�ߵ�ƽ������
	if (GPIO_ReadOutputDataBit(GPIOE, GPIO_Pin_12) == 0)
	{
		GPIO_SetBits(GPIOE, GPIO_Pin_12);    // ��ǰ����øߵ�ƽ����
	}
	else
	{
		GPIO_ResetBits(GPIOE, GPIO_Pin_12);  // ��ǰ�����õ͵�ƽϨ��		
	}
}
