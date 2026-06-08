//#include "stm32f10x.h"                  // Device header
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
//#include "Step_Motor.h"
//#include "PWM_Step.h"
//#include "PID.h"
//#include <iso646.h>
//#include <string.h>
//#include <stdlib.h>
//#include "Laser.h"

///*ֱ������ͱ���������*/
///* �����ܣ�ֱ��������ٿ��� + ���������ݲɼ����ԣ�������������ע�ͣ�
// *����1����ߵ��ת�٣�С�����Զ��������ҵ��ת��һ��
// *����2�����͵��ת�٣�С�����Զ��������ҵ��ת��һ��

//*/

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


///**
//* @brief  ȫ�ֱ�������
//* @note   PWML/PWMR�����ҵ��PWMռ�ձȣ�-100~100����������ת�򣩣�
//*         SpeedL/SpeedR�����ҵ��ת�٣���λ��r/min����δ��ֵ����
//*         KeyNum��������Ż��棨0=�ް�����1=����1��2=����2����
//*/
////extern uint8_t KeyNum;
////int8_t PWML = 0, PWMR = 0;  // ��ʼ��PWMֵΪ0�������ϵ����ֵ���µ������
////float SpeedL = 0.0f, SpeedR = 0.0f;  // ת�ٱ�����ʼ��
////uint8_t TurnPID_RunFlag= 0;


//static uint16_t encoder_count = 0;//�жϼ�������

///**
//* @brief  ��������������ڣ�
//* @param  ��
//* @retval ��
//* @note   ��ʼ������������ѭ����ʵ�֣�
//*         1. �������Ƶ��PWMռ�ձ�������
//*         2. ���PWM���Ƶ��ת��/ת��
//*         3. OLEDʵʱ��ʾPWMֵ��ת�٣�ת����Ϊ��ʼֵ����
//*/
//int main(void)
//{
//	// �����ʼ����OLED��ʾ�������������TIM6��ʱ���������������ݹرգ�
//	OLED_Init();       // ��ʼ��OLED��ʾ�����������ݿ��ӻ���
//	Timer_Init(); 
//	Key_Init();        // ��ʼ���������������ã������ֶ����ƣ�
//	Motor_Init();      // ��ʼ��ֱ���������������+PWM���٣�
//	Encoder_Init();  // ��������ʼ������ע�ͣ����ⶨʱ����Դ��ͻ��
//    // ��ʼ��TIM6��ʱ����1ms�жϣ����ڰ���������

//	// ��ѭ������������߼���
//	while (1)
//	{
//		// ---------------------- ���������߼� ----------------------
//		KeyNum = Key_GetNum();  // ��ȡ��ǰ������ţ�������ʽ��
//		
//		if(KeyNum == 1)
//		{	
//			PWML += 10;  // ����1������PWMռ�ձ�+10
//			PWMR -= 10;  // ����2���ҵ��PWMռ�ձ�+10
//		}
//		if(KeyNum == 2)
//		{
//			PWML -= 10;
//			PWMR += 10;
//		}			
//		// PWM��Χ�޷���ȷ��PWML/PWMR��-100~100֮�䣨���ⳬ�����������Χ��
//		PWML = (PWML > 100) ? 100 : (PWML < -100) ? -100 : PWML;
//		PWMR = (PWMR > 100) ? 100 : (PWMR < -100) ? -100 : PWMR;
//		
//		// ---------------------- ������� + OLED��ʾ ----------------------
//		Motor_SetPWM(2, PWMR);  // �����ұߵ��PWM��2=�ұߵ����PWML=ռ�ձ�/ת��
//		Motor_SetPWM(1, PWML);  // ������ߵ��PWM��1=������PWMR=ռ�ձ�/ת��
//		
//		// OLED��ʾ��ʵʱˢ��PWMֵ��ת�٣���ʽ��+/-��λ������2λС����
//		OLED_Printf(0, 0, OLED_8X16, "PWML:%+04d", PWML);   // ��0����ʾ����PWM
//		OLED_Printf(0, 16, OLED_8X16, "PWMR:%+04d", PWMR);  // ��1����ʾ�ҵ��PWM
//		OLED_Printf(0, 32, OLED_8X16, "SpdL:%+06.2f", SpeedL); // ��2����ʾ����ת��
//		OLED_Printf(0, 48, OLED_8X16, "SpdR:%+06.2f", SpeedR); // ��3����ʾ�ҵ��ת��
//		OLED_Update();  // ���Դ�����ˢ�µ�OLED��Ļ�����������
//	}
//}

///**
//* @brief  TIM6��ʱ���жϷ�����
//* @param  ��
//* @retval ��
//* @note   1. �жϴ���������Timer_Init���ã�Ĭ��1ms����
//*         2. ���Ĺ��ܣ�ִ�а�������ɨ�裨Key_Tick����
//*         3. �����鲢����жϱ�־λ�������ظ�������
//*/
//void TIM6_IRQHandler(void)
//{   
//	if (TIM_GetITStatus(TIM6, TIM_IT_Update) == SET)
//	{   
//		Key_Tick();  // ��������ɨ��
//		
//		// ������ÿ50ms��ȡһ�α�����������TIM6�ж�1msһ�Σ�50��=50ms��
//		encoder_count++;
//		if(encoder_count >= 50)
//		{
//			encoder_count = 0;
//			// ��ȡ��������������ʱ��ȡ����50ms�ڵ��ۼ�������
//			SpeedL = (float)Encode_GetPos_Left();
//			SpeedR = (float)Encode_GetPos_Right();
//			// ����ʵ��ת�٣�ת/�룩��ƥ�����������
//			// 4��Ƶģʽ������������13ppr��4��Ƶ��ÿת52������
//			SpeedL = SpeedL / 52.0 / 0.05 / 28.0;
//			SpeedR = SpeedR / 52.0 / 0.05 / 28.0;
//		}
//		
//		TIM_ClearITPendingBit(TIM6, TIM_IT_Update);
//	}
//}