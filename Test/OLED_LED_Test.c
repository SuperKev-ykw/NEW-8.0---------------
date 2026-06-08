// #include "stm32f10x.h"                  // Device header
// #include "Delay.h"
// #include "OLED.h"
// #include "LED.h"
// #include "PID.h"


// /*OLED��LED����*/
// /*��¼�����OLED����ʾ"Hello World!"��LED�ύ����˸*/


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


// int main(void)
// {
// 	OLED_Init();
// 	LED_Init();
//	
// 	OLED_Printf(0, 0, OLED_8X16, "Hello World!");
// 	OLED_Printf(0, 16, OLED_6X8, "Hello World!");
// 	OLED_Update();
//	
// 	while (1)
// 	{
// 		LED1_ON();  
//         LED2_OFF();
// 		Delay_ms(500);
//         LED1_OFF();
//         LED2_ON();
// 		Delay_ms(500);
//         LED1_Turn();
// 		LED2_Turn();
// 	} 
// }