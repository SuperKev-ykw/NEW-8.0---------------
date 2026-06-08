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

///*���ں��������ڲ���*/
///*��¼�����serial2�ᷢ��"Hello Serial2"��"Serial2 Test"
// *OLED��Ļ����ʾ"RxPacket"��serial2�Լ�BlueSerial���յ�������
// */

///*ע�⣺
///*Serial3����Ϊ�������ڣ�����ͬʱʹ��Serial3����������
// *ʹ��Serial3����������ʱ��Ҫ��Hardware��ע����һ���ĳ�ʼ���ʹ����жϺ���
//  */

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

//int main(void)
//{
//	OLED_Init();
//	Serial2_Init();
////	Serial3_Init();
//	LED_Init();
//	BlueSerial_Init();
////	
//	// ����2����
//	Serial2_SendString("Hello Serial2");
//	Serial2_Printf("\r\nSerial2 Test\r\n");
//	
//	// ����3����
////	Serial3_SendString("Hello Serial3");
//	
//	// �������ڲ���
//	BlueSerial_SendString("hello");
//	BlueSerial_Printf("world");
//	
//	LED2_ON();
//	OLED_Printf(0, 0, OLED_8X16, "RxPacket");

//	OLED_Update();
//	
//	while (1)
//	{
//		// ����2���ղ���
//		if (Serial2_GetRxFlag() == 1)
//		{
//			uint8_t RxData = Serial2_GetRxData();
//			
//			OLED_Printf(0, 0, OLED_8X16, "Serial1:%02X", RxData);
//			OLED_Update();
//			
//			// ���Խ��յ�������
//			Serial2_SendByte(RxData);
//		}
//		
////		// ����3���ղ���
////		if (Serial3_GetRxFlag() == 1)	//������յ����ݰ�
////		{
////			uint8_t RxData = Serial3_GetRxData();
////			
////			OLED_Printf(0, 0, OLED_8X16, "Serial1:%02X", RxData);
////			OLED_Update();
////		}
//		
//		// �������ڽ��ղ���
//		if (BlueSerial_RxFlag == 1)
//		{
//			OLED_Clear();
//			OLED_Printf(0, 32, OLED_8X16, "Blue:%s", BlueSerial_RxPacket);
//			OLED_Update();
//			
//			BlueSerial_RxFlag = 0;
//		}
//	}
//}
