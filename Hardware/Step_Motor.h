#ifndef STEP_MOTOR_H
#define STEP_MOTOR_H

#include "stm32f10x.h"

/* 细分模式 */
typedef enum
{
    FULL_STEP = 0,        /* 全步 1.8度/步 */
    HALF_STEP,            /* 1/2步 0.9度/步 */
    QUARTER_STEP,         /* 1/4步 0.45度/步 */
    EIGHTH_STEP,          /* 1/8步 0.225度/步 */
    SIXTEENTH_STEP        /* 1/16步 0.1125度/步 （默认DRV8825） */
} Microstep_Mode;

/* 旋转方向 */
typedef enum
{
    CW = 0,               /* 顺时针 */
    CCW                   /* 逆时针旋转 */
} Motor_Dir;

/* 电机ID */
typedef enum
{
    MOTOR1 = 0,           /* 电机1 Y轴 */
    MOTOR2                /* 电机2 X轴 */
} Motor_ID;

/* ===================== 细分控制引脚 MS1/MS2/MS3 ===================== */
#define MS1_PIN    GPIO_Pin_9
#define MS1_PORT   GPIOC
#define MS2_PIN    GPIO_Pin_10
#define MS2_PORT   GPIOC
#define MS3_PIN    GPIO_Pin_11
#define MS3_PORT   GPIOC

/* ===================== 电机1引脚 ===================== */
#define MOTOR1_STEP_PIN   GPIO_Pin_1
#define MOTOR1_STEP_PORT  GPIOA
#define MOTOR1_DIR_PIN    GPIO_Pin_8
#define MOTOR1_DIR_PORT   GPIOC
#define MOTOR1_EN_PIN     GPIO_Pin_12
#define MOTOR1_EN_PORT    GPIOC

/* ===================== 电机2引脚 ===================== */
#define MOTOR2_STEP_PIN   GPIO_Pin_6
#define MOTOR2_STEP_PORT  GPIOC
#define MOTOR2_DIR_PIN    GPIO_Pin_0
#define MOTOR2_DIR_PORT   GPIOD
#define MOTOR2_EN_PIN     GPIO_Pin_1
#define MOTOR2_EN_PORT    GPIOD

/* GPIO初始化 */
void StepMotor_GPIO_Init(void);                     /* 初始化步进电机控制GPIO */
void StepMotor_SetMicrostep(Microstep_Mode mode);   /* 设置细分模式 */
void StepMotor_SetDir(Motor_ID motor, Motor_Dir dir);/* 设置电机方向 */
void StepMotor_Enable(Motor_ID motor);              /* 使能电机 */
void StepMotor_Disable(Motor_ID motor);             /* 禁用电机 */

/* PWM频率设置 */
void StepMotor_SetFrequency(uint16_t frequency);    /* 同时设置两个电机PWM频率 */
void StepMotor_SetFrequency_M1(uint16_t frequency); /* 电机1频率（Y轴/Step1）- TIM2_CH2/PA1 */
void StepMotor_SetFrequency_M2(uint16_t frequency); /* 电机2频率（X轴/Step2）- TIM8_CH1/PC6 */

void StepMotor_Run(Motor_ID motor, uint32_t steps, uint16_t delay_us); /* 简单延时方式转动指定步数 */

/* 位置/角度控制（PWM+中断脉冲计数实现） */
void StepMotor_MoveSteps(Motor_ID motor, Motor_Dir dir, uint32_t steps, uint16_t frequency);
void StepMotor_MoveAngle(Motor_ID motor, Motor_Dir dir, float angle, uint16_t frequency);
void StepMotor_ExtendSteps(Motor_ID motor, Motor_Dir dir, uint32_t extra_steps, uint16_t frequency);
uint8_t StepMotor_IsMoving(Motor_ID motor);           /* 查询电机是否正在运动 */
uint32_t StepMotor_GetRemainingSteps(Motor_ID motor); /* 获取剩余步数 */


extern uint16_t arr_value;
#endif
