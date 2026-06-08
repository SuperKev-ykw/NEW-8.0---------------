#include "stm32f10x.h"                  // Device header

/**
  * @brief  TIM6��ʱ����ʼ���������滻ԭTIM3��1ms��ʱ�жϣ�
  * @note   STM32F103VET6��TIM6�ǻ�����ʱ����TIM6/TIM7������֧�ֶ�ʱ�жϣ���IOͨ��
  *         ��ʱ��ʽ��T = (PSC+1)*(ARR+1)/TIM_CLK = (71+1)*(999+1)/72000000 = 1ms
  */
void Timer_Init(void)
{
    // 1. ʹ��TIM6ʱ�ӣ�TIM6������APB1���ߣ�ʱ��Ƶ��36MHz����Ƶ��72MHz��
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM6, ENABLE);
	
    // 2. ����TIM6Ϊ�ڲ�ʱ�ӣ�������ʱ����֧���ڲ�ʱ�ӣ�
    TIM_InternalClockConfig(TIM6);
	
    // 3. ���ö�ʱ��ʱ������
    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;          // ʱ�ӷ�Ƶ1������Ƶ��
    TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;      // ���ϼ���ģʽ
    TIM_TimeBaseInitStructure.TIM_Period = 1000 - 1;                     // �Զ���װ��ֵ999
    TIM_TimeBaseInitStructure.TIM_Prescaler = 72 - 1;                    // Ԥ��Ƶϵ��71
    TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;                 // ������ʱ����Ч����Ϊ0
    TIM_TimeBaseInit(TIM6, &TIM_TimeBaseInitStructure);                  // ��ʼ��TIM6
	
    // 4. ������±�־λ�������ʼ�������������ж�
    TIM_ClearFlag(TIM6, TIM_FLAG_Update);
    // 5. ʹ��TIM6�����жϣ�����жϣ�
    TIM_ITConfig(TIM6, TIM_IT_Update, ENABLE);
	
    // 6. ����NVIC�ж����ȼ���STM32F103VET6֧�����ȼ�����2��
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
	
    NVIC_InitTypeDef NVIC_InitStructure;
    NVIC_InitStructure.NVIC_IRQChannel = TIM6_IRQn;                       // TIM6�ж�ͨ����STM32F103VE���ܶ��豸��
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;                       // ʹ���ж�
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;             // ��ռ���ȼ�2
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;                    // �����ȼ�1
    NVIC_Init(&NVIC_InitStructure);                                       // ��ʼ��NVIC
	
    // 7. ʹ��TIM6��ʱ��
    TIM_Cmd(TIM6, ENABLE);
}

///**
//  * @brief  TIM6�жϷ��������ؼ���STM32F10x��TIM6��DAC�����жϣ��������̶�ΪTIM6_DAC_IRQHandler��
//  * @note   �����������޸ģ������ж��޷���������������жϱ�־λ�����ظ�����
//  */
//void TIM6_DAC_IRQHandler(void)
//{
//    // ����Ƿ�ΪTIM6�����ж�
//    if (TIM_GetITStatus(TIM6, TIM_IT_Update) == SET)
//    {   
//        // ---------------------- �˴�����ж�ҵ���߼� ----------------------
//        // �磺����������Key_Tick()����������������ת�ټ����
//        // -----------------------------------------------------------------
//		
//        TIM_ClearITPendingBit(TIM6, TIM_IT_Update); // ����жϱ�־λ�����裩
//    }
//}
