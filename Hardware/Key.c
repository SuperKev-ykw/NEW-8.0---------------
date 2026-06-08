#include "stm32f10x.h"                  // Device header
#include "Delay.h"

// ȫ�ֱ������洢������ţ�1=PE7��2=PE8��3=PE9��4=PE10��0=�ް�����
uint8_t Key_Num;

/**
  * @brief  ������ʼ��������PE7/8/9/10���������룩
  * @param  ��
  * @retval ��
  * @note   ����PE7/8/9/10Ϊ��������ģʽ
  */
void Key_Init(void)
{
    // 1. ʹ��GPIOEʱ��
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOE, ENABLE);
    
    // 2. ����PE7/8/9/10Ϊ�������루������׼���ã�
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;         // �������루�����ɿ�ʱΪ�ߵ�ƽ��
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_7 | GPIO_Pin_8 | GPIO_Pin_9 | GPIO_Pin_10; // ����PE7/8/9/10
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOE, &GPIO_InitStructure);               // Ӧ�����õ�GPIOE
}

/**
  * @brief  ��ȡ������ţ����δ�������ȡ�����㣩
  * @param  ��
  * @retval uint8_t: 1=PE7������2=PE8������3=PE9������4=PE10������0=�ް���
  * @note   ������ʽ��ȡ���ʺ���ѭ������
  */
uint8_t Key_GetNum(void)
{
    uint8_t Temp;
    if (Key_Num)  // ��⵽�а�������
    {
        Temp = Key_Num;
        Key_Num = 0;  // ��ȡ�����㣬�����ظ�����
        return Temp;
    }
    return 0;
}

/**
  * @brief  ��ȡ������ǰ״̬���ײ��⣩
  * @param  ��
  * @retval uint8_t: 1=PE7���£�2=PE8���£�3=PE9���£�4=PE10���£�0=�ް���
  * @note   ������ƽ��δ�������ڲ����ü���
  */
uint8_t Key_GetState(void)
{
    // PE7���£��͵�ƽ��
    if (GPIO_ReadInputDataBit(GPIOE, GPIO_Pin_7) == 0)
    {
        return 1;
    }
    // PE8���£��͵�ƽ��
    if (GPIO_ReadInputDataBit(GPIOE, GPIO_Pin_8) == 0)
    {
        return 2;
    }
    // PE9���£��͵�ƽ��
    if (GPIO_ReadInputDataBit(GPIOE, GPIO_Pin_9) == 0)
    {
        return 3;
    }
    // PE10���£��͵�ƽ��
    if (GPIO_ReadInputDataBit(GPIOE, GPIO_Pin_10) == 0)
    {
        return 4;
    }
    // �ް�������
    return 0;
}

/**
  * @brief  ��������ɨ�躯�����趨ʱ���ã���10ms����һ�Σ�
  * @param  ��
  * @retval ��
  * @note   �Ƽ��ڶ�ʱ���ж��е��ã�����ѭ���м���ʱ����
  */
void Key_Tick(void)
{
    static uint8_t Count;
    static uint8_t CurrState, PrevState;
	
    Count ++;
    // �����������ۼ�20��ɨ���200ms���ɸ������������
    if (Count >= 20)
    {
        Count = 0;
		
        // ������һ��״̬����ȡ��ǰ״̬
        PrevState = CurrState;
        CurrState = Key_GetState();
		
        // �����ɿ�ʱ���������ؼ�⣬���ⳤ���ظ�������
        if (CurrState == 0 && PrevState != 0)
        {
            Key_Num = PrevState;  // ��¼�������
        }
    }
}
