#include "step_motor.h"
#include "delay.h"
#include "PWM_Step.h"

extern volatile int32_t current_pulse_x;
extern volatile int32_t current_pulse_y;
extern volatile int8_t motor_x_dir;
extern volatile int8_t motor_y_dir;

uint16_t arr_value;
static Microstep_Mode current_microstep = SIXTEENTH_STEP;

/* 电机内部状态结构体 */
typedef struct
{
    uint32_t target_steps;
    uint32_t current_steps;
    uint8_t moving;
} MotorState;

static MotorState motor1_state = {0, 0, 0};
static MotorState motor2_state = {0, 0, 0};

/**
 * @brief   步进电机GPIO初始化
 * @param   无
 * @retval  无
 * @note    包含两个电机、细分控制和PWM模块的初始化
 */
void StepMotor_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct;
    
    // 使能步进电机相关的GPIO时钟
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_GPIOC | RCC_APB2Periph_GPIOD, ENABLE);
    
    // ===================== 1. 细分控制引脚配置（MS1/MS2/MS3引脚） =====================
    GPIO_InitStruct.GPIO_Pin = MS1_PIN | MS2_PIN | MS3_PIN;
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(MS1_PORT, &GPIO_InitStruct);
    
    // ===================== 2. 电机1方向/使能（Y轴） =====================
    GPIO_InitStruct.GPIO_Pin = MOTOR1_DIR_PIN | MOTOR1_EN_PIN;
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(MOTOR1_DIR_PORT, &GPIO_InitStruct);
    
    // ===================== 3. 电机2方向/使能（X轴） =====================
    GPIO_InitStruct.GPIO_Pin = MOTOR2_DIR_PIN | MOTOR2_EN_PIN;
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(MOTOR2_DIR_PORT, &GPIO_InitStruct);
    
    // ===================== 4. 初始化PWM =====================
    Step_PWM_Init();
    
    // ===================== 初始状态 =====================
    // 默认设置为16细分
    StepMotor_SetMicrostep(SIXTEENTH_STEP);
    // 初始化后关闭所有电机（释放状态）
    StepMotor_Disable(MOTOR1);
    StepMotor_Disable(MOTOR2);
}

/**
 * @brief   设置电机微步细分模式
 * @param   mode: 细分模式，可选FULL_STEP, HALF_STEP, QUARTER_STEP, EIGHTH_STEP, SIXTEENTH_STEP
 * @retval  无
 * @note    控制MS1/MS2/MS3引脚电平来设定细分，默认16细分
 */
void StepMotor_SetMicrostep(Microstep_Mode mode)
{
    current_microstep = mode;
    switch(mode)
    {
        case FULL_STEP:        // 整步：MS1=0, MS2=0, MS3=0
            GPIO_ResetBits(MS1_PORT, MS1_PIN);
            GPIO_ResetBits(MS2_PORT, MS2_PIN);
            GPIO_ResetBits(MS3_PORT, MS3_PIN);
            break;
        case HALF_STEP:        // 1/2步：MS1=1, MS2=0, MS3=0
            GPIO_SetBits(MS1_PORT, MS1_PIN);
            GPIO_ResetBits(MS2_PORT, MS2_PIN);
            GPIO_ResetBits(MS3_PORT, MS3_PIN);
            break;
        case QUARTER_STEP:     // 1/4步：MS1=0, MS2=1, MS3=0
            GPIO_ResetBits(MS1_PORT, MS1_PIN);
            GPIO_SetBits(MS2_PORT, MS2_PIN);
            GPIO_ResetBits(MS3_PORT, MS3_PIN);
            break;
        case EIGHTH_STEP:      // 1/8步：MS1=1, MS2=1, MS3=0
            GPIO_SetBits(MS1_PORT, MS1_PIN);
            GPIO_SetBits(MS2_PORT, MS2_PIN);
            GPIO_ResetBits(MS3_PORT, MS3_PIN);
            break;
        case SIXTEENTH_STEP:   // 1/16步：MS1=1, MS2=1, MS3=1
            GPIO_SetBits(MS1_PORT, MS1_PIN);
            GPIO_SetBits(MS2_PORT, MS2_PIN);
            GPIO_SetBits(MS3_PORT, MS3_PIN);
            break;
        default:
            StepMotor_SetMicrostep(FULL_STEP);
            break;
    }
}

/**
 * @brief   设置电机方向
 * @param   motor: 电机ID，MOTOR1或MOTOR2
 * @param   dir: 方向，CW（顺时针）或CCW（逆时针）
 * @retval  无
 */
void StepMotor_SetDir(Motor_ID motor, Motor_Dir dir)
{
    if(motor == MOTOR1)
    {
        dir == CW ? GPIO_SetBits(MOTOR1_DIR_PORT, MOTOR1_DIR_PIN) : GPIO_ResetBits(MOTOR1_DIR_PORT, MOTOR1_DIR_PIN);
    }
    else if(motor == MOTOR2)
    {
        dir == CW ? GPIO_SetBits(MOTOR2_DIR_PORT, MOTOR2_DIR_PIN) : GPIO_ResetBits(MOTOR2_DIR_PORT, MOTOR2_DIR_PIN);
    }
}

/**
 * @brief   使能电机（EN引脚拉低）
 * @param   motor: 电机ID，MOTOR1或MOTOR2
 * @retval  无
 * @note    使能后电机上电保持当前位置力矩
 */
void StepMotor_Enable(Motor_ID motor)
{
    if(motor == MOTOR1)
    {
        GPIO_ResetBits(MOTOR1_EN_PORT, MOTOR1_EN_PIN);
    }
    else if(motor == MOTOR2)
    {
        GPIO_ResetBits(MOTOR2_EN_PORT, MOTOR2_EN_PIN);
    }
}

/**
 * @brief   禁用电机（EN引脚拉高）
 * @param   motor: 电机ID，MOTOR1或MOTOR2
 * @retval  无
 * @note    禁用后电机掉电释放，可自由旋转
 */
void StepMotor_Disable(Motor_ID motor)
{
    if(motor == MOTOR1)
    {
        GPIO_SetBits(MOTOR1_EN_PORT, MOTOR1_EN_PIN);
    }
    else if(motor == MOTOR2)
    {
        GPIO_SetBits(MOTOR2_EN_PORT, MOTOR2_EN_PIN);
    }
}

/**
 * @brief   根据目标频率计算ARR值
 * @param   frequency: 目标PWM频率（Hz）
 * @retval  计算得到的ARR寄存器值
 */
static uint16_t CalculateARR(uint16_t frequency)
{
    uint16_t arr;
    // ARR = (1MHz / 频率) - 1，因为定时器预分频后为1MHz
    if (frequency == 0)
    {
        arr = 65535;  // 频率为0时设最大ARR值，停止PWM输出
    }
//    else if (frequency < 40) 
//    {
//        frequency = 40;    // 最低频率限制40Hz，防止电机失步
//        arr = (1000000 / frequency) - 1;
//    }
    else if (frequency > 10000) 
    {
        frequency = 10000;  // 最高频率限制10kHz，防止超速
        arr = (1000000 / frequency) - 1;
    }
    else
    {
        // 正常频率范围内直接计算ARR值
        arr = (1000000 / frequency) - 1;
    }
    return arr;
}

/**
 * @brief   设置电机1（Y轴/Step1）PWM频率
 * @param   frequency: 目标PWM频率（Hz），范围60-10000
 * @retval  无
 * @note    对应TIM2_CH2，输出引脚PA1
 */
void StepMotor_SetFrequency_M1(uint16_t frequency)
{
    uint16_t arr = CalculateARR(frequency);
    
    // 更新TIM2自动重装值，改变PWM周期从而改变频率
    TIM_SetAutoreload(TIM2, arr);
    // 设置占空比为50%
    TIM_SetCompare2(TIM2, arr / 2);  // TIM2_CH2 (Step1: PA1)
}

/**
 * @brief   设置电机2（X轴/Step2）PWM频率
 * @param   frequency: 目标PWM频率（Hz），范围60-10000
 * @retval  无
 * @note    对应TIM8_CH1，输出引脚PC6
 */
void StepMotor_SetFrequency_M2(uint16_t frequency)
{
    uint16_t arr = CalculateARR(frequency);
    
    // 更新TIM8自动重装值，改变PWM周期从而改变频率
    TIM_SetAutoreload(TIM8, arr);
    // 设置占空比为50%
    TIM_SetCompare1(TIM8, arr / 2);  // TIM8_CH1 (Step2: PC6)
}

/**
 * @brief   同时设置两个电机的PWM频率（封装函数）
 * @param   frequency: 目标PWM频率（Hz），范围60-10000
 * @retval  无
 * @note    内部调用分别设置两个电机的频率
 */
void StepMotor_SetFrequency(uint16_t frequency)
{
    StepMotor_SetFrequency_M1(frequency);
    StepMotor_SetFrequency_M2(frequency);
}

/**
 * @brief   步进电机按步数运行（软件方式，阻塞）
 * @param   motor: 电机ID，MOTOR1或MOTOR2
 * @param   steps: 运行步数
 * @param   delay_us: 每步延时（微秒），控制速度
 * @retval  无
 * @note    此函数为阻塞方式，通过软件翻转STEP引脚电平产生脉冲
 */
void StepMotor_Run(Motor_ID motor, uint32_t steps, uint16_t delay_us)
{
    // 先使能电机
    StepMotor_Enable(motor);
    
    for(uint32_t i=0; i<steps; i++)
    {
        // 翻转对应电机的STEP引脚产生脉冲
        if(motor == MOTOR1)
        {
            GPIO_SetBits(MOTOR1_STEP_PORT, MOTOR1_STEP_PIN);
            Delay_us(delay_us);
            GPIO_ResetBits(MOTOR1_STEP_PORT, MOTOR1_STEP_PIN);
            Delay_us(delay_us);
        }
        else if(motor == MOTOR2)
        {
            GPIO_SetBits(MOTOR2_STEP_PORT, MOTOR2_STEP_PIN);
            Delay_us(delay_us);
            GPIO_ResetBits(MOTOR2_STEP_PORT, MOTOR2_STEP_PIN);
            Delay_us(delay_us);
        }
    }
    
    // 运行完毕后禁用电机
    StepMotor_Disable(motor);
}

/**
 * @brief   启动PWM控制（持续运转）
 * @param   motor: 电机ID，MOTOR1或MOTOR2
 * @param   frequency: PWM频率（Hz），范围60-10000
 * @retval  无
 * @note    使用PWM方式控制，电机持续运转
 */
void StepMotor_PWM_Start(Motor_ID motor, uint16_t frequency)
{
    StepMotor_Enable(motor);
    
    if(motor == MOTOR1)
    {
        StepMotor_SetFrequency_M1(frequency);
    }
    else if(motor == MOTOR2)
    {
        StepMotor_SetFrequency_M2(frequency);
    }
}

/**
 * @brief   停止PWM控制
 * @param   motor: 电机ID，MOTOR1或MOTOR2
 * @retval  无
 * @note    禁用电机并清零PWM频率
 */
void StepMotor_PWM_Stop(Motor_ID motor)
{
    StepMotor_Disable(motor);
    
    if(motor == MOTOR1)
    {
        StepMotor_SetFrequency_M1(0);
    }
    else if(motor == MOTOR2)
    {
        StepMotor_SetFrequency_M2(0);
    }
}

/* ==================== 非阻塞：PWM+中断步数控制 ==================== */

/**
 * @brief   获取当前细分模式下的单步角度
 * @param   无
 * @retval  单步旋转角度（度/步）
 */
static float GetStepAngle(void)
{
    switch(current_microstep)
    {
        case FULL_STEP:       return 1.8f;
        case HALF_STEP:       return 0.9f;
        case QUARTER_STEP:    return 0.45f;
        case EIGHTH_STEP:     return 0.225f;
        case SIXTEENTH_STEP:  return 0.1125f;
        default:              return 0.1125f;
    }
}

/**
 * @brief   步进电机按步数控制（非阻塞，PWM+中断方式）
 * @param   motor:     电机ID，MOTOR1(Y轴)或MOTOR2(X轴)
 * @param   dir:       方向，CW(顺时针)或CCW(逆时针)
 * @param   steps:     目标步数
 * @param   frequency: PWM频率（Hz），范围60~10000
 * @retval  无
 * @note    每次调用重置步数计数器，适合PID等周期性控制
 */
void StepMotor_MoveSteps(Motor_ID motor, Motor_Dir dir, uint32_t steps, uint16_t frequency)
{
    if(steps == 0) return;
    
    StepMotor_SetDir(motor, dir);
    
    if(motor == MOTOR1)
    {
        motor1_state.target_steps = steps;
        motor1_state.current_steps = 0;
        motor1_state.moving = 1;
        StepMotor_Enable(MOTOR1);
        TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
        TIM_ITConfig(TIM2, TIM_IT_Update, ENABLE);
        StepMotor_SetFrequency_M1(frequency);
    }
    else
    {
        motor2_state.target_steps = steps;
        motor2_state.current_steps = 0;
        motor2_state.moving = 1;
        StepMotor_Enable(MOTOR2);
        TIM_ClearITPendingBit(TIM8, TIM_IT_Update);
        TIM_ITConfig(TIM8, TIM_IT_Update, ENABLE);
        StepMotor_SetFrequency_M2(frequency);
    }
}

/**
 * @brief   StepMotor_MoveSteps的延续版本，累加步数不重置计数器
 * @param   motor:     电机ID，MOTOR1(Y轴)或MOTOR2(X轴)
 * @param   dir:       方向，CW(顺时针)或CCW(逆时针)
 * @param   extra_steps: 额外增加的步数
 * @param   frequency: PWM频率（Hz），范围60~10000
 * @retval  无
 * @note    电机运动中延长目标步数，不重置current_steps
 *          避免MoveSteps清零导致步数浪费
 */
void StepMotor_ExtendSteps(Motor_ID motor, Motor_Dir dir, uint32_t extra_steps, uint16_t frequency)
{
    if(extra_steps == 0) return;

    StepMotor_SetDir(motor, dir);

    if(motor == MOTOR1)
    {
        StepMotor_SetFrequency_M1(frequency);

        if(motor1_state.moving)
        {
            motor1_state.target_steps = motor1_state.current_steps + extra_steps;
        }
        else
        {
            motor1_state.target_steps = extra_steps;
            motor1_state.current_steps = 0;
            motor1_state.moving = 1;
            StepMotor_Enable(MOTOR1);
            TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
            TIM_ITConfig(TIM2, TIM_IT_Update, ENABLE);
        }
    }
    else
    {
        StepMotor_SetFrequency_M2(frequency);

        if(motor2_state.moving)
        {
            motor2_state.target_steps = motor2_state.current_steps + extra_steps;
        }
        else
        {
            motor2_state.target_steps = extra_steps;
            motor2_state.current_steps = 0;
            motor2_state.moving = 1;
            StepMotor_Enable(MOTOR2);
            TIM_ClearITPendingBit(TIM8, TIM_IT_Update);
            TIM_ITConfig(TIM8, TIM_IT_Update, ENABLE);
        }
    }
}

/**
 * @brief   步进电机按角度控制（非阻塞，PWM+中断方式）
 * @param   motor:     电机ID，MOTOR1(Y轴)或MOTOR2(X轴)
 * @param   dir:       方向，CW(顺时针)或CCW(逆时针)
 * @param   angle:     目标旋转角度（度）
 * @param   frequency: PWM频率（Hz），范围60~10000
 * @retval  无
 * @note    内部将角度换算为步数后调用StepMotor_MoveSteps
 */
void StepMotor_MoveAngle(Motor_ID motor, Motor_Dir dir, float angle, uint16_t frequency)
{
    uint32_t steps;
    if(angle < 0) angle = -angle;

    steps = (uint32_t)(angle / GetStepAngle() + 0.5f);
    if(steps == 0) return;

    StepMotor_MoveSteps(motor, dir, steps, frequency);
}

/**
 * @brief   查询电机是否正在运动
 * @param   motor: 电机ID，MOTOR1或MOTOR2
 * @retval  1=运动中，0=已停止
 */
uint8_t StepMotor_IsMoving(Motor_ID motor)
{
    if(motor == MOTOR1)
        return motor1_state.moving;
    else
        return motor2_state.moving;
}

/**
 * @brief   获取电机剩余步数
 * @param   motor: 电机ID，MOTOR1或MOTOR2
 * @retval  剩余待执行的步数
 */
uint32_t StepMotor_GetRemainingSteps(Motor_ID motor)
{
    if(motor == MOTOR1)
        return motor1_state.target_steps - motor1_state.current_steps;
    else
        return motor2_state.target_steps - motor2_state.current_steps;
}

/* ==================== 定时器中断服务函数（步数计数） ==================== */

/**
 * @brief   TIM2更新中断服务函数（电机1 Step1步数计数）
 * @param   无
 * @retval  无
 * @note    每个PWM脉冲触发一次中断，计数+1，到达目标后停止PWM输出
 */
void TIM2_IRQHandler(void)
{
    if(TIM_GetITStatus(TIM2, TIM_IT_Update) == SET)
    {
        TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
        
        if(motor1_state.moving)
        {
            motor1_state.current_steps++;
            current_pulse_y += motor_y_dir;
            if(motor1_state.current_steps >= motor1_state.target_steps)
            {
                motor1_state.moving = 0;
                TIM_SetCompare2(TIM2, 0);          /* 停止PWM输出，保持电机使能 */
                TIM_ITConfig(TIM2, TIM_IT_Update, DISABLE);
            }
        }
    }
}

/**
 * @brief   TIM8更新中断服务函数（电机2 Step2步数计数）
 * @param   无
 * @retval  无
 * @note    每个PWM脉冲触发一次中断，计数+1，到达目标后停止PWM输出
 */
void TIM8_UP_IRQHandler(void)
{
    if(TIM_GetITStatus(TIM8, TIM_IT_Update) == SET)
    {
        TIM_ClearITPendingBit(TIM8, TIM_IT_Update);
        
        if(motor2_state.moving)
        {
            motor2_state.current_steps++;
            current_pulse_x += motor_x_dir;
            if(motor2_state.current_steps >= motor2_state.target_steps)
            {
                motor2_state.moving = 0;
                TIM_SetCompare1(TIM8, 0);          /* 停止PWM输出，保持电机使能 */
                TIM_ITConfig(TIM8, TIM_IT_Update, DISABLE);
            }
        }
    }
}
