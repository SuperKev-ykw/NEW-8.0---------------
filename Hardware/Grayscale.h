/**
  * @file    Grayscale.h
  * @brief   5路灰度传感器接口
  * @details 定义了灰度传感器引脚、权重、电平和基础速度的宏
  */

#ifndef __GRAYSCALE_H
#define __GRAYSCALE_H

#include "stm32f10x.h"

/* ===================== 传感器权重表 =====================
  * 传感器位置：       L2  L1  M   R1  R2
  * 对应权重：         -2  -1   0  +1  +2
  * 偏差 = 加权和 / 检测到的线数
  * ==================================================== */
#define GRAY_WEIGHT_L2  -2
#define GRAY_WEIGHT_L1  -1
#define GRAY_WEIGHT_M    0
#define GRAY_WEIGHT_R1   1
#define GRAY_WEIGHT_R2   2

/* ===================== 电平定义 ===================== */
#define GRAY_BLACK       1            // 检测到黑线（高电平）
#define GRAY_WHITE       0            // 检测到白底（低电平）

/* ===================== 基础速度 ===================== */
#ifndef BASE_SPEED
#define BASE_SPEED       90  // 默认基础速度（编码器脉冲/50ms）
#endif

/* ===================== 全局变量 ===================== */
extern uint8_t Gray_Left2, Gray_Left1, Gray_Mid, Gray_Right1, Gray_Right2;
extern uint8_t KeyNum;
extern int16_t PWML, PWMR;
extern float SpeedL, SpeedR;
extern uint8_t TurnPID_RunFlag;
extern uint8_t Turn_State;               // 拐弯状态机状态
extern uint8_t Turn_Direction;           // 拐弯方向

/* ===================== 拐弯参数（蓝牙可调） ===================== */
extern uint16_t TurnDecelTime;           // 减速时间（ms）
extern uint8_t  TurnPower;               // 拐弯差速力度
extern uint8_t  DecelSpeed;              // 减速入弯速度
extern uint16_t BaseSpeed;               // 基础速度（蓝牙可调）
extern uint32_t System_Tick_Count;

/* ===================== 函数声明 ===================== */
void Gray_Sensor_Init(void);                   // 初始化5路灰度传感器GPIO
void Gray_Sensor_Read(void);                   // 读取5路灰度传感器数据
void Gray_Track_Control(void);                 // 灰度传感器循迹控制逻辑
void Update_TurnPID_Flag(void);                // 更新拐弯PID标志
float Grayscale_GetDeviation(void);            // 获取偏差值
void Gray_SoftStart_Tick(void);                // 软启动Tick（TIM6中调用）
void Gray_SoftStart_Reset(void);               // 重置软启动状态（按键停止时调用）

#endif
