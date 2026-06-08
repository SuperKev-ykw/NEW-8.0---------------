/**
  * @file    Grayscale.c
  * @brief   5路灰度传感器驱动 + 外环PID循迹控制
  * @details 实现灰度传感器的读取、偏差计算和循迹控制
  *          循迹控制由 Gray_Track_Control() 负责外环偏差计算和差速分配
  */

#include "stm32f10x.h"
#include "Motor.h"
#include "Grayscale.h"

/* ===================== 引脚宏定义 ===================== */
#define GRAY_LEFT2_PIN   GPIO_Pin_1   // 最左传感器
#define GRAY_LEFT1_PIN   GPIO_Pin_2   // 左侧传感器
#define GRAY_MID_PIN     GPIO_Pin_3   // 中间传感器
#define GRAY_RIGHT1_PIN  GPIO_Pin_4   // 右侧传感器
#define GRAY_RIGHT2_PIN  GPIO_Pin_5   // 最右传感器

#define GRAY_PORT        GPIOE        // 5路传感器全部使用GPIOE

/* ===================== 全局变量 ===================== */
uint8_t KeyNum;
int16_t PWML, PWMR;                    // 左右电机PWM值（正=前进，负=后退，范围-1000~1000）
float SpeedL, SpeedR;                  // 左右轮当前速度值
uint8_t TurnPID_RunFlag;               // 拐弯PID标志（最外侧检测到线时置1）
uint8_t RunFlag = 0;                   // 循迹运行标志
uint8_t Gray_Left2, Gray_Left1, Gray_Mid, Gray_Right1, Gray_Right2;

extern uint32_t System_Tick_Count;

int16_t Last_PWML = 0;                  // 上一次左电机PWM值（用于离线恢复）
int16_t Last_PWMR = 0;                  // 上一次右电机PWM值

uint8_t Turn_Direction = 0;            // 拐弯方向 1=左弯 2=右弯

/* ===================== 拐弯状态机 =====================
  * TURN_IDLE:   正常循迹，Racecar PD 微调
  * TURN_DECEL:  外侧触发，减速直行等待（防高速甩尾）
  * TURN_ACTIVE: 差速拐弯中，直到中间传感器重新捕获黑线
  * ==================================================== */
#define TURN_IDLE     0
#define TURN_DECEL    1
#define TURN_ACTIVE   2

uint8_t  Turn_State = TURN_IDLE;         // 当前拐弯状态
uint32_t Turn_Start_Tick = 0;            // 进入DECEL时的系统滴答

#define TURN_DECEL_TIME   200             // 减速时间（ms）
#define TURN_POWER        35              // 拐弯差速力度（左右轮目标速度差 2倍）
#define DECEL_SPEED       65              // 减速入弯时的基础速度

/* 拐弯参数（蓝牙可调） */
uint16_t TurnDecelTime = TURN_DECEL_TIME;
uint8_t  TurnPower = TURN_POWER;
uint8_t  DecelSpeed = DECEL_SPEED;
uint16_t BaseSpeed = BASE_SPEED;            // 基础速度（蓝牙可调）

/* ===================== 软启动参数 ===================== */
#define SOFT_START_STEP      6     // 每步速度增量（参考工程：PWM步长25）
#define SOFT_START_INTERVAL 50      // 步进间隔（ms，与TIM6 1ms匹配）

uint8_t  soft_start_active = 0;     // 软启动进行中
int16_t  soft_current_speed = 0;    // 当前软启动速度
int16_t  soft_target_speed = 0;     // 目标速度（=BaseSpeed）
uint16_t soft_start_counter = 0;    // 软启动计时器
uint8_t  soft_was_running = 0;      // 上次RunFlag状态（检测上升沿）

/* ===================== 拐弯软启动参数 ===================== */
#define TURN_SOFT_START_STEP      5     // 每步速度增量
#define TURN_SOFT_START_INTERVAL  30    // 步进间隔（ms）

uint8_t  turn_soft_active = 0;         // 拐弯软启动进行中
int16_t  turn_soft_current = 0;        // 当前拐弯软启动速度
uint16_t turn_soft_counter = 0;        // 拐弯软启动计时器

/**
  * @brief  初始化5路灰度传感器GPIO
  * @details GPIOE Pin1~5 配置为上拉输入模式
  */
void Gray_Sensor_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOE, ENABLE);

    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Pin = GRAY_LEFT2_PIN | GRAY_LEFT1_PIN | GRAY_MID_PIN | GRAY_RIGHT1_PIN | GRAY_RIGHT2_PIN;
    GPIO_Init(GRAY_PORT, &GPIO_InitStructure);
}

/**
  * @brief  读取5路灰度传感器数据
  * @details 保存到全局变量 Gray_Left2~Gray_Right2
  */
void Gray_Sensor_Read(void)
{
    Gray_Left2 = GPIO_ReadInputDataBit(GRAY_PORT, GRAY_LEFT2_PIN);
    Gray_Left1 = GPIO_ReadInputDataBit(GRAY_PORT, GRAY_LEFT1_PIN);
    Gray_Mid = GPIO_ReadInputDataBit(GRAY_PORT, GRAY_MID_PIN);
    Gray_Right1 = GPIO_ReadInputDataBit(GRAY_PORT, GRAY_RIGHT1_PIN);
    Gray_Right2 = GPIO_ReadInputDataBit(GRAY_PORT, GRAY_RIGHT2_PIN);
}

/**
  * @brief  计算灰度传感器偏差值（仅中间3个传感器）
  * @retval 偏差值（-1 ~ +1范围）
  *         >0 表示线偏右侧（车头偏左，需左转）
  *         <0 表示线偏左侧（车头偏右，需右转）
  *         0 表示在中间 或 全白离线
  * @note   最外侧L2/R2不参与偏差计算，仅用于触发拐弯状态机
  *         偏差 = 加权和(权重 * 电平) / 检测到黑线的数量
  */
float Grayscale_GetDeviation(void)
{
    Gray_Sensor_Read();

    float weighted_sum = 0;
    uint8_t active_count = 0;

    if (Gray_Left1 == GRAY_BLACK)  { weighted_sum += GRAY_WEIGHT_L1; active_count++; }
    if (Gray_Mid == GRAY_BLACK)    { weighted_sum += GRAY_WEIGHT_M;  active_count++; }
    if (Gray_Right1 == GRAY_BLACK) { weighted_sum += GRAY_WEIGHT_R1; active_count++; }

    if (active_count == 0) return 0;   // 中间3个全白，偏差返回0

    return weighted_sum / active_count;
}

/**
  * @brief  更新拐弯标志
  * @details 检测最外侧(L2/R2)是否在黑线上，是则置1 TurnPID_RunFlag
  *          拐弯检测：最外侧检测到黑线时触发拐弯
  */
void Update_TurnPID_Flag(void)
{
    Gray_Sensor_Read();

    if (Gray_Left2 == GRAY_BLACK)
    {
        TurnPID_RunFlag = 1;
    }
    else if (Gray_Right2 == GRAY_BLACK)
    {
        TurnPID_RunFlag = 1;
    }
    else
    {
        TurnPID_RunFlag = 0;
    }
}

/**
  * @brief  灰度传感器循迹控制主函数
  * @details 三段式拐弯状态机控制：
  *          TURN_IDLE:   PD微调循迹（Racecar）
  *          TURN_DECEL:  外侧触发→减速直行 TURN_DECEL_TIME ms，防高速甩尾
  *          TURN_ACTIVE: 差速拐弯，直到中间3个传感器(L1/M/R1)捕获到黑线后退出
  *
  *          状态机流转：
  *          IDLE ──(L2/R2检测到黑线)──→ DECEL ──(计时到)──→ ACTIVE
  *          ACTIVE ──(L1/M/R1任意检测到黑线)──→ IDLE
  */
void Gray_Track_Control(void)
{
    Gray_Sensor_Read();

    /* ---- 保护：5个全黑=停止（压线/出界保护） ---- */
    if (Gray_Left2 == GRAY_BLACK && Gray_Left1 == GRAY_BLACK && Gray_Mid == GRAY_BLACK && Gray_Right1 == GRAY_BLACK && Gray_Right2 == GRAY_BLACK)
    {
        Turn_State = TURN_IDLE;
        TurnPID_RunFlag = 0;
        Turn_Direction = 0;
        Motor_SetTargetSpeed(0, 0);
        PWML = 0;
        PWMR = 0;
        return;
    }

    /* ============ 拐弯中：中间三个检测到黑线 → 退出拐弯 ============ */
    if (Turn_State == TURN_ACTIVE &&
        (Gray_Left1 == GRAY_BLACK || Gray_Mid == GRAY_BLACK || Gray_Right1 == GRAY_BLACK))
    {
        Turn_State = TURN_IDLE;
        Turn_Direction = 0;
        TurnPID_RunFlag = 0;
        turn_soft_active = 0;            /* 关闭拐弯软启动 */

        /* 拐弯结束，触发软启动从DecelSpeed平滑加速到BaseSpeed */
        soft_start_active = 1;
        soft_current_speed = DecelSpeed;
        soft_target_speed = BaseSpeed;
        soft_start_counter = 0;
    }

    /* ============ 正常循迹中：外侧检测到黑线 → 触发拐弯 ============ */
    if (Turn_State == TURN_IDLE &&
        (Gray_Left2 == GRAY_BLACK || Gray_Right2 == GRAY_BLACK))
    {
        if (Gray_Left2 == GRAY_BLACK) Turn_Direction = 1;
        if (Gray_Right2 == GRAY_BLACK) Turn_Direction = 2;
        TurnPID_RunFlag = 1;
        Turn_State = TURN_DECEL;
        Turn_Start_Tick = System_Tick_Count;
    }

    /* ============ RunFlag上升沿检测：启动软启动 ============ */
    if (RunFlag && !soft_was_running)
    {
        soft_was_running = 1;
        soft_target_speed = BaseSpeed;
        soft_current_speed = 0;
        soft_start_active = 1;
        soft_start_counter = 0;
    }

    /* ============ 三段状态机控制 ============ */
    if (Turn_State == TURN_DECEL)
    {
        if (System_Tick_Count - Turn_Start_Tick >= TurnDecelTime)
        {
            Turn_State = TURN_ACTIVE;
            /* 进入拐弯激活阶段，启动拐弯软启动 */
            turn_soft_active = 1;
            turn_soft_current = 0;
            turn_soft_counter = 0;
        }
        else
        {
            Motor_SetTargetSpeed(DecelSpeed, DecelSpeed);
        }
    }
    else if (Turn_State == TURN_ACTIVE)
    {
        /* 差速拐弯阶段：使用拐弯软启动速度 */
        int16_t turn_speed = turn_soft_active ? turn_soft_current : (int16_t)TurnPower;
        if (Turn_Direction == 1)
            Motor_SetTargetSpeed(0, turn_speed);
        else
            Motor_SetTargetSpeed(turn_speed, 0);
    }
    else
    {
        /* 正常循迹阶段：PD微调 */
        float deviation = Grayscale_GetDeviation();

        /* 使用软启动速度代替BaseSpeed */
        int16_t speed = soft_start_active ? soft_current_speed : BaseSpeed;
        Racecar((float)speed, deviation);
    }

    /* ---- 更新用于OLED显示的PWM值 ---- */
    PWML = (int16_t)motor_l_ctrl.target_speed;
    PWMR = (int16_t)motor_r_ctrl.target_speed;
    Last_PWML = PWML;
    Last_PWMR = PWMR;
}

/**
 * @brief   软启动Tick函数（TIM6中断中调用，每1ms一次）
 * @details 参考频率云台工程实现：每50ms增加一次速度，
 *          直到达到目标速度BaseSpeed。
 *          同时处理拐弯软启动：每30ms增加一次拐弯速度。
 */
void Gray_SoftStart_Tick(void)
{
    if (soft_start_active)
    {
        soft_start_counter++;
        if (soft_start_counter >= SOFT_START_INTERVAL)
        {
            soft_start_counter = 0;
            /* 增加速度 */
            soft_current_speed += SOFT_START_STEP;
            if (soft_current_speed >= soft_target_speed)
            {
                soft_current_speed = soft_target_speed;
                soft_start_active = 0;  /* 到达目标，关闭软启动 */
            }
        }
    }

    /* 拐弯软启动 */
    if (turn_soft_active)
    {
        turn_soft_counter++;
        if (turn_soft_counter >= TURN_SOFT_START_INTERVAL)
        {
            turn_soft_counter = 0;
            turn_soft_current += TURN_SOFT_START_STEP;
            if (turn_soft_current >= TurnPower)
            {
                turn_soft_current = TurnPower;
                turn_soft_active = 0;
            }
        }
    }
}

/**
 * @brief   重置软启动状态（按键停止时调用）
 * @details 清除所有软启动状态变量，确保下次启动重新从0开始加速
 */
void Gray_SoftStart_Reset(void)
{
    soft_was_running = 0;
    soft_start_active = 0;
    soft_current_speed = 0;
    soft_start_counter = 0;
    turn_soft_active = 0;
}
