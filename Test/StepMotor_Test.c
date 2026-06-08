// #include "stm32f10x.h"
// #include "Delay.h"
// #include "OLED.h"
// #include "LED.h"
// #include "Timer.h"
// #include "Key.h"
// #include "Step_Motor.h"
// #include "PWM_Step.h"
//  #include "PID.h"

// /*
//    ����������� - ʹ�� StepMotor_MoveAngle ���Ƕȿ���
//    Ӳ��PWM+�жϼ���������������
//   
//    ����1�����1(Y��) ˳ʱ��ת90�ȣ� Ƶ��800Hz
//    ����2�����2(X��) ˳ʱ��ת180�ȣ�Ƶ��800Hz
//    ����3�����1(Y��) ��ʱ��ת90�ȣ� Ƶ��800Hz
//    ����4�����2(X��) ��ʱ��ת180�ȣ�Ƶ��800Hz
//   
//    OLED��ʾ���״̬��ʣ�ಽ��
//    LED�ڵ��ת��ʱ����ֹͣʱ��
// */


// PID_t PID_X = {
// 	.Kp = 8,
// 	.Ki = 0.08,
// 	.Kd = 11,
// 	.OutMax = 800.0,
// 	.OutMin = -800.0,
// };
// PID_t PID_Y = {
// 	.Kp = 0.5,
// 	.Ki = 0.0,
// 	.Kd = 6 ,
// 	.OutMax = 300.0,
// 	.OutMin = -300.0,
// };

// uint8_t Data_Valid_Flag = 0;


// uint32_t System_Tick_Count = 0;

// int main(void)
// {
//     uint8_t KeyNum = 0;

//     Timer_Init();
//     OLED_Init();
//     Key_Init();
//     LED_Init();
//     StepMotor_GPIO_Init();

//     StepMotor_SetMicrostep(SIXTEENTH_STEP);

//     OLED_Printf(0, 0, OLED_8X16, "StepMotor Test");
//     OLED_Printf(0, 16, OLED_6X8, "1:Y_CW_90  2:X_CW_180");
//     OLED_Printf(0, 24, OLED_6X8, "3:Y_CCW_90 4:X_CCW_180");
//     OLED_Update();

//     while(1)
//     {
//         KeyNum = Key_GetNum();

//         if(KeyNum == 1)
//         {
//             if(!StepMotor_IsMoving(MOTOR1))
//             {
//                 OLED_Printf(0, 40, OLED_6X8, "Y CW 90    ");
//                 OLED_Update();
//                 StepMotor_MoveAngle(MOTOR1, CW, 90.0f, 2000);
//             }
//         }

//         if(KeyNum == 2)
//         {
//             if(!StepMotor_IsMoving(MOTOR2))
//             {
//                 OLED_Printf(0, 40, OLED_6X8, "X CW 180   ");
//                 OLED_Update();
//                 StepMotor_MoveAngle(MOTOR2, CW, 180.0f, 800);
//             }
//         }

//         if(KeyNum == 3)
//         {
//             if(!StepMotor_IsMoving(MOTOR1))
//             {
//                 OLED_Printf(0, 40, OLED_6X8, "Y CCW 90   ");
//                 OLED_Update();
//                 StepMotor_MoveAngle(MOTOR1, CCW, 90.0f, 2000);
//             }
//         }

//         if(KeyNum == 4)
//         {
//             if(!StepMotor_IsMoving(MOTOR2))
//             {
//                 OLED_Printf(0, 40, OLED_6X8, "X CCW 180  ");
//                 OLED_Update();
//                 StepMotor_MoveAngle(MOTOR2, CCW, 180.0f, 800);
//             }
//         }

//         if(StepMotor_IsMoving(MOTOR1) || StepMotor_IsMoving(MOTOR2))
//         {
//             LED1_ON();
//         }
//         else
//         {
//             LED1_OFF();
//         }

//         OLED_Printf(0, 48, OLED_6X8, "M1_Remain:%04lu", StepMotor_GetRemainingSteps(MOTOR1));
//         OLED_Printf(0, 56, OLED_6X8, "M2_Remain:%04lu", StepMotor_GetRemainingSteps(MOTOR2));
//         OLED_Update();

//         Delay_ms(50);
//     }
// }

// void TIM6_IRQHandler(void)
// {
//     if (TIM_GetITStatus(TIM6, TIM_IT_Update) == SET)
//     {
//         Key_Tick();
//         System_Tick_Count++;
//         TIM_ClearITPendingBit(TIM6, TIM_IT_Update);
//     }
// }
