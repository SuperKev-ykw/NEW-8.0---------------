//#include "stm32f10x.h"
//#include "Delay.h"
//#include "OLED.h"
//#include "LED.h"
//#include "Timer.h"
//#include "Key.h"
//#include "MPU6050.h"
//#include "Motor.h"
//#include "Encoder.h"
//#include "Serial.h"
//#include "BlueSerial.h"
//#include "Grayscale.h"
//#include "PID.h"
//#include <iso646.h>
//#include <string.h>
//#include <stdlib.h>

///*�ҶȲ��Ժ���*/
///*���� 1������Ҷ�ѭ����С�����Զ�ѭ����ֱ��Ŀ��Ȧ�����
// *���� 2��ֹͣ�Ҷ�ѭ��
// *���� 3������Ŀ��Ȧ��
// *���� 4������Ŀ��Ȧ��
// *һȦ����ʱ�䣺16s
// */

//// ȫ�ֱ������壨�������ļ�ʹ�ã�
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
//	.Kd = 6,
//	.OutMax = 300.0,
//	.OutMin = -300.0,
//};

//uint8_t Data_Valid_Flag = 0;

//// �ⲿ������������ Grayscale.c ���ã�
//extern uint8_t RunFlag;
//extern uint8_t TurnPID_RunFlag;
//extern uint8_t KeyNum, Num;
//extern int8_t PWML, PWMR;
//extern float SpeedL, SpeedR;
//extern uint8_t Gray_Left2, Gray_Left1, Gray_Mid, Gray_Right1, Gray_Right2;

//// Ȧ�����Ʊ���
//uint8_t target_laps = 0;
//uint32_t run_time = 0;
//uint8_t running = 0;
//uint8_t reset_laps = 0;

///**
//  * @brief   �Ҷ�ѭ������������
//  * @details ʵ�ֻҶȴ�����ѭ�����ܣ�֧�ְ�����ͣ��Ȧ������
//  * @param   ��
//  * @retval  ��
//  */
//int main(void)
//{
//	// ��ʼ������
//	OLED_Init();
//	Key_Init();
//	Motor_Init();
//	Gray_Sensor_Init();
//	Timer_Init();
//	
//	// ���ò��������ʱ����������̨����ת��
//	TIM_Cmd(TIM2, DISABLE);
//	TIM_Cmd(TIM8, DISABLE);
//	
//	// ��ѭ��
//	while (1)
//	{
//		// ��������
//		KeyNum = Key_GetNum();
//		
//		// ���� 1������Ҷ�ѭ��
//		if(KeyNum == 1)
//		{
//			RunFlag = 1;
//			running = 1;
//			run_time = 0;
//			reset_laps = 1;
//			PWML = 19;
//			PWMR = 21;
//		}
//		
//		// ���� 2��ֹͣ�Ҷ�ѭ��
//		if(KeyNum == 2)
//		{
//			RunFlag = 0;
//			running = 0;
//			target_laps = 0;
//			PWML = 0;
//			PWMR = 0;
//		}
//		
//		// ���� 3������Ŀ��Ȧ��
//		if(KeyNum == 3)
//		{
//			if(target_laps > 0)
//				target_laps--;
//		}
//		
//		// ���� 4������Ŀ��Ȧ��
//		if(KeyNum == 4)
//		{
//			target_laps++;
//			if(target_laps > 5)
//				target_laps = 5;
//		}
//		
//		// �Ҷ�ѭ������
//		if(RunFlag)
//		{
//			Gray_Track_Control();
//		}
//		
//		// �������
//		Motor_SetPWM(1, PWML);
//		Motor_SetPWM(2, PWMR);
//		
//		// OLED ��ʾ��Ϣ
//		OLED_Printf(0, 0, OLED_8X16, "PWML:%+04d", PWML);
//		OLED_Printf(0, 16, OLED_8X16, "PWMR:%+04d", PWMR);
//		OLED_Printf(0, 32, OLED_8X16, "Laps:%02d", target_laps);
//		OLED_Printf(0, 48, OLED_8X16, "Time:%03d", run_time);
//		OLED_Printf(0, 64, OLED_8X16, "SpdL:%+06.2f", SpeedL);
//		OLED_Update();
//	}
//}

///**
//  * @brief   TIM6 ��ʱ���жϷ�����
//  * @details ���������������ʱ��Ȧ�����ȹ���
//  * @param   ��
//  * @retval  ��
//  */
//void TIM6_IRQHandler(void)
//{
//	static uint16_t secondCnt = 0;
//	static uint8_t current_laps = 0;
//	
//	// �����ⲿ����
//	extern uint8_t running;
//	extern uint32_t run_time;
//	extern uint8_t target_laps;
//	extern int8_t PWML, PWMR;
//	extern uint8_t RunFlag;
//	extern uint8_t reset_laps;
//	
//	if (TIM_GetITStatus(TIM6, TIM_IT_Update) == SET)
//	{
//		Key_Tick();
//		
//		// ����Ƿ���Ҫ����Ȧ��
//		if(reset_laps)
//		{
//			reset_laps = 0;
//			current_laps = 0;
//		}
//		
//		// ��ʱ�߼���ÿ 1ms ������1000ms=1 ��
//		secondCnt++;
//		if(secondCnt >= 1000)
//		{
//			secondCnt = 0;
//			if(running)
//			{
//				run_time++;
//				
//				// Ȧ����⣺ÿ 16 �����һȦ
//				if(run_time % 16 == 0)
//				{
//					current_laps++;
//					// ����Ƿ�ﵽĿ��Ȧ��
//					if(current_laps >= target_laps && target_laps > 0)
//					{
//						RunFlag = 0;
//						running = 0;
//						PWML = 0;
//						PWMR = 0;
//					}
//				}
//			}
//		}
//		
//		TIM_ClearITPendingBit(TIM6, TIM_IT_Update);
//	}
//}
