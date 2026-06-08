// #include "stm32f10x.h"                  // Device header
// #include "Delay.h"
// #include "OLED.h"
// #include "LED.h"
// #include "Timer.h"
// #include "Key.h"
// #include "MPU6050.h"
// #include "Motor.h"
// #include "Encoder.h"
// #include "Serial.h"
// #include "BlueSerial.h"
// #include "Grayscale.h"
// #include "Step_Motor.h"
// #include "PWM_Step.h"
// #include "PID.h"
// #include <iso646.h>
// #include <string.h>
// #include <stdlib.h>
// #include "Laser.h"

// /*��ʱ�жϺͷ�����ʽ��������*/
// /*���°���1��Num�����������ޣ��ɸ�����������޷���*/
// /*���°���2��Num�Լ��������ޣ��ɸ�����������޷���*/
// /*���°���3��Num����10�������ޣ��ɸ�����������޷���*/
// /*���°���4��Num�Լ�10�������ޣ��ɸ�����������޷���*/
// /*�ڼ�OLED����ʾ����ֵ���Լ���ʱʱ��*/


//PID_t PID_X = {
//	.Kp = 8,
//	.Ki = 0.08,
//	.Kd = 11,
//	.OutMax = 800.0,
//	.OutMin = -800.0,
//};
//PID_t PID_Y = {
//	.Kp = 0.5,
//	.Ki = 0.0,
//	.Kd = 6 ,
//	.OutMax = 300.0,
//	.OutMin = -300.0,
//};

//uint8_t Data_Valid_Flag = 0;

// /**
//  * @brief  ȫ�ֱ�������
//  * @note   Count����ʱ���ж��ۼƼ���������KeyNum��������Ż��棻Num���������Ƶļ�������
//  */
// uint16_t Count;        // TIM4�ж��ۼƼ�����ÿ10ms+1��1���ۼ�100�Σ�
// uint8_t Num;   // KeyNum����ȡ���İ�����ţ�0=�ް�����1=����1��2=����2����Num���������Ƶ���������
//extern uint8_t KeyNum;
// /**
//  * @brief  ��������������ڣ�
//  * @param  ��
//  * @retval ��
//  * @note   ��ʼ������������ѭ����ʵ�ְ�������Num������OLEDʵʱ��ʾCount��Num
//  */
// int main(void)
// {
// 	// �����ʼ����OLED��ʾ��������TIM4��ʱ����10ms�жϣ�
// 	OLED_Init();       // ��ʼ��OLED��ʾ��
// 	Key_Init();        // ��ʼ��������������GPIO���ã�
// 	Timer_Init();      // ��ʼ��TIM4��ʱ����10ms��ʱ�жϣ�
//	
// 	// ��ѭ������������߼���
// 	while (1)
// 	{
// 		// ��ȡ������ţ�0=�ް�����1=����1��2=����2��
// 		KeyNum = Key_GetNum();
//		
// 		// ����1��Num�����������ޣ��ɸ�����������޷���
// 		if (KeyNum == 1)
// 		{
// 			Num ++;
// 		}
// 		// ����2��Num�Լ��������ޣ��ɸ�����������޷���
// 		if (KeyNum == 2)
// 		{
// 			Num --;
// 		}
// 		if (KeyNum == 3)
// 		{
// 			Num += 10;
// 		}
// 		if (KeyNum == 4)
// 		{
// 			Num -= 10;
// 		}
//		
// 		// OLED��ʾ��ʵʱˢ��Count��Numֵ
// 		OLED_Printf(0, 0, OLED_8X16, "Count:%05d", Count);  // ��0����ʾCount��5λ���㣩
// 		OLED_Printf(0, 16, OLED_8X16, "Num:%03d", Num);     // ��1����ʾNum��3λ���㣩
// 		OLED_Update();                                      // OLED�Դ�ˢ�µ���Ļ
// 	}
// }

// /**
//  * @brief  TIM6��ʱ���жϷ��������滻ԭTIM4�жϣ�
//  * @param  ��
//  * @retval ��
//  * @note   1. STM32F103VE���ܶ��豸��TIM6�жϺ�����ΪTIM6_IRQHandler��
//  *         2. ÿ1ms����һ���жϣ�����10ms�����ڲ��Ӽ�����Ƶ����ִ��Count�����Ͱ�������ɨ�裻
//  *         3. �������жϱ�־λ������������ж��ظ�������
//  *         4. �ж����߼��辫�򣬱���ռ�ù���CPUʱ�䡣
//  */
// void TIM6_IRQHandler(void)
// {   
//    // ����ȫ�ֱ�������Count/Key_Tick�������ļ����壬�����extern��
//    extern uint16_t Count;          // ��ʱ����������������main.c�ж���һ�£�
//    extern void Key_Tick(void);     // ����������������
//   
//    // ����Ƿ�ΪTIM6�����жϣ�����жϣ�����
//    if (TIM_GetITStatus(TIM6, TIM_IT_Update) == SET)
//    {   
//        // -------------------------- �ж�ҵ���߼� --------------------------
//        Count++;          // ��ʱ������������ԭTIM4 10ms+1�����豣��10ms���ɼӷ�Ƶ�߼���
//        Key_Tick();       // ��������ɨ�裨�����ڶ�ʱ�ж���ִ�У���֤�������ȣ�
//       
//        // ��ѡ�����豣��ԭ10ms����һ��Count����������ԭ���߼���
//        // static uint8_t tim6_div = 0;
//        // tim6_div++;
//        // if(tim6_div >= 10)  // 1ms��10=10ms
//        // {
//        //     tim6_div = 0;
//        //     Count++;          // ÿ10ms����+1����ԭTIM4�߼�һ��
//        // }
//        // -----------------------------------------------------------------
//		
//        // ���TIM6�����жϹ���λ�����������������ظ������жϣ�
//        TIM_ClearITPendingBit(TIM6, TIM_IT_Update);
//    }
// }