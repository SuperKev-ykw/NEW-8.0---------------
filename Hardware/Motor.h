/**
  * @file    Motor.h
  * @brief   电机驱动 + 双环PID控制接口
  * @details 提供电机初始化/PWM控制，以及双环PID循迹所需的：
  *          - 速度环结构体(Motor_Speed_t)和PID参数
  *          - 内环速度PID更新函数
  *          - 外环差速控制函数(Racecar)
  */

#ifndef __MOTOR_H
#define __MOTOR_H

#include "stm32f10x.h"

void Motor_Init(void);
void Motor_SetPWM(uint8_t n, int16_t PWM);

/**
  * @brief  电机速度控制结构体
  * @note   target_speed 由外环(Racecar)设置
  *         actual_speed 由编码器测速更新(5点滑动平均滤波)
  *         pwm 由内环PID运算结果填充
  *         integral 带±500限幅防积分饱和
  */
typedef struct {
    int16_t target_speed;     // 目标速度（外环设定）
    int16_t actual_speed;     // 实际速度（编码器测量）
    float pwm;                // PID输出PWM值
    float error;              // 当前误差
    float last_error;         // 上次误差（用于微分项）
    float integral;           // 积分累加（带限幅）
} Motor_Speed_t;

/* ===================== 速度环限幅 ===================== */
#define MOTOR_SPEED_PWM_MAX  1000.0f   // 最大PWM输出（正向，分辨率0~1000）
#define MOTOR_SPEED_PWM_MIN  -1000.0f  // 最小PWM输出（反向）

/* ===================== 速度环结构体实例（定义在Motor.c） ===================== */
extern Motor_Speed_t motor_l_ctrl;
extern Motor_Speed_t motor_r_ctrl;

/* ===================== 速度环PID参数（蓝牙可调） ===================== */
extern float Motor_Kp;       // 比例：加速响应
extern float Motor_Ki;       // 积分：消除静差
extern float Motor_Kd;       // 微分：抑制超调

/* ===================== 位置环PD参数（蓝牙可调） ===================== */
extern float Track_Kp;       // 比例：偏差→转向力度
extern float Track_Kd;       // 微分：偏差变化率→平滑过弯

/* ===================== 函数声明 ===================== */
void Motor_Speed_Init(void);                         // 初始化速度PID状态
void Motor_Speed_PID_Reset(void);                    // 重置速度PID状态（停止时调用）
void Motor_Speed_PID_Update(void);                   // 内环：速度PID更新（中断中调用）
void Motor_SetTargetSpeed(int16_t left, int16_t right);  // 设置目标速度
void Racecar(float base_speed, float deviation);     // 外环：差速循迹控制

#endif
