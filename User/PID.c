/*
  * @file    PID.c
  * @brief   PID控制器 + 卡尔曼滤波器实现（云台步进电机用）
  * @details 包含增量式位置式混合PID、一维卡尔曼滤波器、
  *          X/Y轴PID控制等完整实现
  * @note    当前循迹系统使用 Motor.c 中的独立PID，此文件为云台旧代码保留
  */

#include "stm32f10x.h"
#include <iso646.h>
#include "Step_Motor.h"
#include "PID.h"
#include <math.h>
#include <stdlib.h>

extern uint32_t System_Tick_Count;

/* ==================== 全局变量定义 ==================== */

/* PID控制器实例 */
PID_t PID_X;  /* X轴PID控制器（云台俯仰轴） */
PID_t PID_Y;  /* Y轴PID控制器（云台航向轴） */

/* PID输出频率值（频率控制模式，正负表示方向） */
volatile int16_t fre_x = 0;  /* X轴PID输出频率，正值CW负值CCW，直接作为PWM频率 */
volatile int16_t fre_y = 0;  /* Y轴PID输出频率，正值CW负值CCW，直接作为PWM频率 */

/* ==================== PID误差显示变量 ==================== */

volatile uint16_t Err_x = 0;  /* X轴当前误差绝对值，用于OLED显示和死区判断 */
volatile uint16_t Err_y = 0;  /* Y轴当前误差绝对值，用于OLED显示和死区判断 */

/* ==================== 卡尔曼滤波器实例 ==================== */

Kalman_t kalman_x;  /* X轴卡尔曼滤波器，平滑编码器测量值，滤除噪声 */
Kalman_t kalman_y;  /* Y轴卡尔曼滤波器，平滑编码器测量值，滤除噪声 */

/* ==================== 卡尔曼滤波器初始化 ==================== */

/**
 * @brief   初始化卡尔曼滤波器
 * @details 设置卡尔曼滤波器的初始状态，包括系统状态x、速度v、
 *          估计误差协方差p、过程噪声协方差q和测量噪声协方差r
 * @param   k: 卡尔曼滤波器结构体指针
 * @param   q: 过程噪声协方差，控制对系统模型的信任程度
 *             q越大表示系统模型越不可靠，越相信测量值
 *             q越小表示系统模型越可靠，对测量值滤波越强
 * @param   r: 测量噪声协方差，控制对传感器测量的信任程度
 *             r越大表示测量噪声越大，越不相信测量值
 *             r越小表示测量越精确，越相信测量值
 * @retval  无
 * @note    典型取值q=0.1f, r=1.0f，可根据实际传感器噪声调整
 */
void Kalman_Init(Kalman_t *k, float q, float r)
{
    k->x = 0;        /* 初始状态估计值为0 */
    k->v = 0;        /* 初始速度估计值为0 */
    k->p = 1;        /* 初始估计误差协方差为1，表示初始估计不确定 */
    k->q = q;        /* 过程噪声协方差 */
    k->r = r;        /* 测量噪声协方差 */
    k->last_t = 0;   /* 上次更新时间戳初始为0，首次更新时特殊处理 */
}

/**
 * @brief   卡尔曼滤波器更新（一维位置-速度模型）
 * @details 使用一维卡尔曼滤波对测量值进行平滑处理，包含时间更新
 *          和测量更新两个步骤。采用简化的位置-速度模型，适合
 *          对连续变化的角度或位置信号进行实时滤波。
 *          
 *          算法步骤：
 *          1. 首次调用直接返回测量值并初始化状态
 *          2. 预测步骤：p_pred = p + q
 *          3. 卡尔曼增益计算：k_gain = p_pred / (p_pred + r)
 *             增益范围在0~1之间，反映对测量值的信任程度
 *             k_gain越接近1越相信测量值，越接近0越相信预测值
 *          4. 状态更新：x = x + k_gain * (measurement - x)
 *          5. 协方差更新：p = (1 - k_gain) * p_pred
 *          
 * @param   k: 卡尔曼滤波器结构体指针
 * @param   measurement: 当前传感器测量值（待滤波的信号）
 * @param   dt: 距离上次更新的时间间隔（单位ms），用于时间同步
 * @retval  滤波后的估计值，可直接用于PID控制器输入
 * @note    首次调用时会直接返回测量值并初始化内部状态
 *          后续调用才会进行真正的滤波计算，dt应尽量准确
 */
float Kalman_Update(Kalman_t *k, float measurement, float dt)
{
    /* 首次调用直接返回测量值并初始化状态 */
    if (k->last_t == 0)
    {
        k->last_t = dt;       /* 记录首次更新时间 */
        k->x = measurement;   /* 初始状态设为当前测量值 */
        return measurement;   /* 首次不滤波直接返回 */
    }
    k->last_t = dt;  /* 更新上次时间戳 */

    /* 第1步：预测协方差（时间更新） */
    float p_pred = k->p + k->q;
    
    /* 第2步：计算卡尔曼增益 */
    float k_gain = p_pred / (p_pred + k->r);

    /* 第3步：用测量值更新状态估计 */
    k->x = k->x + k_gain * (measurement - k->x);
    
    /* 第4步：更新估计误差协方差 */
    k->p = (1 - k_gain) * p_pred;

    return k->x;  /* 返回滤波后的估计值 */
}

/* ==================== PID控制器初始化 ==================== */

/**
 * @brief   PID控制器初始化
 * @details 将PID控制器的所有内部变量清零，包括目标值、实际值、
 *          输出值、当前误差、上次误差和误差积分项
 * @param   p: PID控制器结构体指针
 * @retval  无
 * @note    初始化后需要单独设置Kp、Ki、Kd、OutMin、OutMax参数
 */
void PID_Init(PID_t *p)
{
    p->Target = 0;     /* 目标值清零 */
    p->Actual = 0;     /* 实际值清零 */
    p->Out = 0;        /* 输出值清零 */
    p->Error0 = 0;     /* 当前误差清零 */
    p->Error1 = 0;     /* 上次误差清零 */
    p->ErrorInt = 0;   /* 误差积分项清零 */
}

/**
 * @brief   PID控制器复位
 * @details 复位PID控制器的历史状态，清除累积误差和上次误差，
 *          但不修改PID参数（Kp、Ki、Kd）和限幅值（OutMin、OutMax）
 * @param   p: PID控制器结构体指针
 * @retval  无
 * @note    PID_Init只应在首次初始化时调用，PID_Reset用于运行时复位
 *          复位后不会改变Target和Actual的当前值，仅清除历史状态
 */
void PID_Reset(PID_t *p)
{
    p->Error0 = 0;     /* 清除当前误差 */
    p->Error1 = 0;     /* 清除上次误差 */
    p->ErrorInt = 0;   /* 复位误差积分项，防止积分饱和 */
    p->Out = 0;        /* 输出清零 */
}

/**
 * @brief   PID控制器核心计算（增量式位置式混合PID）
 * @details 执行完整的PID运算，包含比例、积分、微分三个环节
 *          具有积分限幅和输出限幅保护功能
 *          
 *          算法步骤：
 *          1. 计算当前误差：Error0 = Target - Actual
 *             并保存上次误差：Error1 = 上次的Error0
 *          2. 积分项处理（抗积分饱和）：
 *             - 误差绝对值 > 20时，不进行积分（防止大幅偏差时积分饱和）
 *             - 误差绝对值 <= 20时，累加积分，并限幅在[-1000, 1000]
 *             - Ki=0时为PD控制，积分项始终清零
 *          3. PID输出计算：Out = Kp*Error0 + Ki*ErrorInt + Kd*(Error0 - Error1)
 *             - Kp*Error0：比例项，快速响应当前偏差
 *             - Ki*ErrorInt：积分项，消除稳态误差
 *             - Kd*(Error0-Error1)：微分项，抑制超调和振荡
 *          4. 输出限幅：将Out限制在[OutMin, OutMax]范围内
 *          
 * @param   p: PID控制器结构体指针
 * @retval  无，计算结果存储在p->Out中
 * @note    误差绝对值大于20时不进行积分，防止积分饱和
 *          输出限幅范围由OutMin和OutMax决定，防止执行机构过载
 */
void PID_Update(PID_t *p)
{
    /* 第1步：更新误差 */
    p->Error1 = p->Error0;  /* 保存上次误差 */
    p->Error0 = p->Target - p->Actual;  /* 计算当前误差 */

    /* 第2步：积分项处理（抗积分饱和） */
    /* 当Ki不为0且误差较小时才进行积分累加 */
    if (p->Ki != 0 && fabs(p->Error0) <= 30.0f)
    {
        p->ErrorInt += p->Error0;  /* 累加积分项 */
        
        /* 积分限幅，防止积分饱和 */
        if (p->ErrorInt > 3000) p->ErrorInt = 3000;
        if (p->ErrorInt < -3000) p->ErrorInt = -3000;
    }
    /* Ki=0时为PD控制，积分项始终清零 */
    else if (p->Ki == 0)
    {
        p->ErrorInt = 0;
    }
    /* 误差绝对值大于30时不进行积分，抗积分饱和 */

    /* 第3步：PID输出计算 */
    p->Out = p->Kp * p->Error0              /* 比例项 */
           + p->Ki * p->ErrorInt            /* 积分项 */
           + p->Kd * (p->Error0 - p->Error1);  /* 微分项 */

    /* 第4步：输出限幅 */
    if (p->Out > p->OutMax) { p->Out = p->OutMax; }
    if (p->Out < p->OutMin) { p->Out = p->OutMin; }
}

/* ==================== X轴PID控制函数 ==================== */

/**
 * @brief   X轴PID控制（频率控制模式）
 * @details 对X轴（云台俯仰轴）执行频率模式PID控制，直接将
 *          PID输出值作为PWM频率控制步进电机，输出正负决定方向
 *          
 *          控制流程：
 *          1. 设置PID目标值和实际值，调用PID_Update计算控制量
 *          2. PID输出取反后作为频率值（由于电机安装方向导致）
 *          3. 根据频率正负设置电机方向（>0=CW，<0=CCW）
 *          4. 记录当前误差绝对值用于死区判断和显示
 *          5. 死区处理：误差小于4时停止PWM输出，电机保持锁定
 *             误差大于等于4时使能PWM并设置对应频率
 *          
 *          关联MOTOR2作为X轴（俯仰轴）控制电机
 *          调用StepMotor_SetFrequency_M2设置PWM频率
 *          
 * @param   true_S: 当前实际位置（来自编码器的实际角度/位置）
 * @param   tar_S: 目标位置（期望到达的角度/位置）
 * @retval  无
 * @note    死区阈值Err_x < 4表示误差小于4个单位时停止电机
 *          频率取负是由于电机物理安装方向与控制信号反向
 */
void PID_X_Control(float true_S, float tar_S)
{
    /* 第1步：设置PID参数并计算控制量 */
    PID_X.Target = tar_S;         /* 设置目标值 */
    PID_X.Actual = true_S;        /* 设置当前实际值 */
    PID_Update(&PID_X);           /* 执行PID计算，结果存入PID_X.Out */

    /* 第2步：PID输出转换为频率值（取反补偿安装方向） */
    fre_x = -(int16_t)PID_X.Out;   /* 取反使实际运动方向与期望一致 */

    /* 第3步：根据频率正负设置电机方向 */
    if (fre_x > 0)
    {
        StepMotor_SetDir(MOTOR2, CW);   /* 正频率：顺时针旋转 */
    }
    else
    {
        StepMotor_SetDir(MOTOR2, CCW);  /* 负频率：逆时针旋转 */
    }

    /* 第4步：记录当前误差绝对值 */
    Err_x = (uint16_t)fabs(PID_X.Error0);

    /* 第5步：死区判断和电机控制 */
    /* 误差小于4个单位时进入死区，停止电机，同时清除积分防饱和 */
    if (Err_x < 6)
    {
        PID_X.ErrorInt = 0;               /* 清除积分，防止死区积分饱和 */
        TIM_Cmd(TIM8, DISABLE);           /* 关闭TIM8，停止输出PWM */
        StepMotor_Enable(MOTOR2);         /* 使能电机保持锁定 */
    }
    else
    {
        StepMotor_Enable(MOTOR2);         /* 使能电机 */
        TIM_Cmd(TIM8, ENABLE);            /* 开启TIM8，启动PWM输出 */
        StepMotor_SetFrequency_M2((uint16_t)abs(fre_x));  /* 设置PWM频率 */
    }
}

/* ==================== Y轴PID控制函数 ==================== */

/**
 * @brief   Y轴PID控制（频率控制模式）
 * @details 对Y轴（云台航向轴）执行频率模式PID控制，直接将
 *          PID输出值作为PWM频率控制步进电机，输出正负决定方向
 *          
 *          控制流程：
 *          1. 设置PID目标值和实际值，调用PID_Update计算控制量
 *          2. PID输出直接作为频率值
 *          3. 根据频率正负设置电机方向（>0=CW，<0=CCW）
 *          4. 记录当前误差绝对值用于死区判断和显示
 *          5. 死区处理：误差小于4时停止PWM输出，电机保持锁定
 *             误差大于等于4时使能PWM并设置对应频率
 *          
 *          关联MOTOR1作为Y轴（航向轴）控制电机
 *          调用StepMotor_SetFrequency_M1设置PWM频率
 *          
 * @param   true_S: 当前实际位置（来自编码器的实际角度/位置）
 * @param   tar_S: 目标位置（期望到达的角度/位置）
 * @retval  无
 * @note    死区阈值Err_y < 4表示误差小于4个单位时停止电机
 *          与X轴不同，Y轴输出无需取反，直接使用PID计算结果
 */
void PID_Y_Control(float true_S, float tar_S)
{
    /* 第1步：设置PID参数并计算控制量 */
    PID_Y.Target = tar_S;         /* 设置目标值 */
    PID_Y.Actual = true_S;        /* 设置当前实际值 */
    PID_Update(&PID_Y);           /* 执行PID计算，结果存入PID_Y.Out */

    /* 第2步：PID输出转换为频率值 */
    fre_y = -(int16_t)PID_Y.Out;

    /* 第3步：根据频率正负设置电机方向 */
    if (fre_y > 0)
    {
        StepMotor_SetDir(MOTOR1, CW);   /* 正频率：顺时针旋转 */
    }
    else
    {
        StepMotor_SetDir(MOTOR1, CCW);  /* 负频率：逆时针旋转 */
    }

    /* 第4步：记录当前误差绝对值 */
    Err_y = (uint16_t)fabs(PID_Y.Error0);

    /* 第5步：死区判断和电机控制 */
    /* 误差小于4个单位时进入死区，停止电机，同时清除积分防饱和 */
    if (Err_y < 6)
    {
        PID_Y.ErrorInt = 0;               /* 清除积分，防止死区积分饱和 */
        TIM_Cmd(TIM2, DISABLE);           /* 关闭TIM2，停止输出PWM */
        StepMotor_Enable(MOTOR1);         /* 使能电机保持锁定 */
    }
    else
    {
        StepMotor_Enable(MOTOR1);         /* 使能电机 */
        TIM_Cmd(TIM2, ENABLE);            /* 开启TIM2，启动PWM输出 */
        StepMotor_SetFrequency_M1((uint16_t)abs(fre_y));  /* 设置PWM频率 */
    }
}

/* ==================== 增量式2D伺服PID（X轴） ==================== */

/* 2D伺服PID实例 */
Servo2D_t servo_x;

/* 步进电机脉冲追踪变量 */
volatile int32_t current_pulse_x = 0;
volatile int32_t current_pulse_y = 0;
volatile int8_t motor_x_dir = 1;
volatile int8_t motor_y_dir = 1;

/* 陀螺仪前馈全局变量 */
volatile int16_t ff_adjust_global = 0;

/**
 * @brief   X轴2D伺服PID复位
 * @details 清零所有误差项和累计角度，但保留PID参数
 * @param   无
 * @retval  无
 * @note    在切换目标或重新上电时调用
 */
void Servo2D_X_Reset(void)
{
    servo_x.error = 0;
    servo_x.last_error = 0;
    servo_x.last_error2 = 0;
    servo_x.angle = 0;
}

/**
 * @brief   X轴增量式2D伺服PID计算
 * @details 增量式PID：将像素误差转化为角度增量并累加
 *          
 *          公式：angle += Kp*(e - e1) + Ki*e + Kd*(e - 2*e1 + e2)
 *          - e:   当前误差 (tar_S - true_S)
 *          - e1:  上次误差
 *          - e2:  上上次误差
 *          
 *          增量式的优势：
 *          - 丢帧时误差为0，角度保持不变，云台停在当前位置
 *          - 只有误差变化时才调整角度，抗干扰能力强
 *          - 积分项隐含在角度累加中，无积分饱和问题
 *          
 * @param   true_S: 当前实际像素坐标（OpenMV检测到的靶心坐标）
 * @param   tar_S:  目标像素坐标（屏幕中心+激光偏移量）
 * @retval  无，结果累计在servo_x.angle中
 * @note    角度限幅由servo_x.angle_min/max控制
 */
void Servo2D_X_Calculate(float true_S, float tar_S)
{
    /* 对原始像素误差做卡尔曼滤波，平滑跳变 */
    static uint32_t last_kalman_tick = 0;
    float raw_error = tar_S - true_S;
    float dt = (last_kalman_tick == 0) ? 20.0f : (float)(System_Tick_Count - last_kalman_tick);
    last_kalman_tick = System_Tick_Count;
    float filtered_error = Kalman_Update(&kalman_x, raw_error, dt);

    /* 更新误差链（使用滤波后的值） */
    servo_x.last_error2 = servo_x.last_error;
    servo_x.last_error = servo_x.error;
    servo_x.error = filtered_error;

    /* 增量式PID：角度增量 = Kp*(e-e1) + Ki*e + Kd*(e-2*e1+e2) */
    servo_x.angle += servo_x.Kp * (servo_x.error - servo_x.last_error)
                  + servo_x.Ki * servo_x.error
                  + servo_x.Kd * (servo_x.error - 2.0f * servo_x.last_error + servo_x.last_error2);

    /* 角度限幅，防止超出机械行程 */
    if (servo_x.angle > servo_x.angle_max) servo_x.angle = servo_x.angle_max;
    if (servo_x.angle < servo_x.angle_min) servo_x.angle = servo_x.angle_min;
}

/**
 * @brief   X轴步进电机输出（带陀螺仪前馈）
 * @details 将servo_x.angle转换为步进电机频率控制：
 *          1. 角度 → 目标脉冲数 (16细分: 0.1125°/步, 即8.8889步/度)
 *          2. 脉冲误差 = 目标脉冲 - 当前脉冲(current_pulse_x)
 *          3. 脉冲误差 → 基础速度（有符号，含方向）
 *          4. 叠加陀螺仪前馈（有符号，可反转方向）
 *          5. 综合速度决定最终方向和频率
 *          
 *          方向由"基础速度+前馈"的代数和的符号决定，
 *          参考频率云台工程：fre_x = pid_out + ff_adjust
 *          
 * @param   ff_speed: 陀螺仪前馈频率值(Hz)，来自ff_adjust_global
 * @retval  无
 * @note    死区<4Hz，频率限幅60~10000Hz
 */
void StepMotor_X_Output(int16_t ff_speed)
{
    int32_t target_pulse;
    int32_t pulse_error;
    int16_t speed;

    /* 第1步：角度 → 目标脉冲数（取反修正方向） */
    target_pulse = -(int32_t)(servo_x.angle * 8.8889f);

    /* 第2步：计算脉冲误差 */
    pulse_error = target_pulse - current_pulse_x;

    /* 第 3 步：基础速度 + 陀螺仪前馈（有符号代数叠加） */
    speed = (int16_t)(pulse_error * 10) + ff_speed;

    /* 第 4 步：死区判断（像素域 ） */
    /* 条件 1：像素误差绝对值 < 4（与 Y 轴死区统一） */
    /* 条件 2：综合速度绝对值 < 10Hz（防止微小速度抖动） */
    if (fabs(servo_x.error) < 5.0f )
    {
        TIM_Cmd(TIM8, DISABLE);
        StepMotor_Enable(MOTOR2);
        return;
    }

    /* 第5步：方向由综合速度的符号决定（前馈可影响方向） */
    if (speed > 0)
    {
        motor_x_dir = 1;
        StepMotor_SetDir(MOTOR2, CW);
    }
    else
    {
        motor_x_dir = -1;
        StepMotor_SetDir(MOTOR2, CCW);
        speed = -speed;
    }

    /* 第6步：限幅 */
    if (speed < 60) speed = 60;
    if (speed > 10000) speed = 10000;

    /* 第7步：输出PWM到电机 */
    StepMotor_Enable(MOTOR2);
    TIM_Cmd(TIM8, ENABLE);
    StepMotor_SetFrequency_M2((uint16_t)speed);
}

/**
 * @brief   Y轴步进电机输出（频率位置式PID）
 * @details Y轴沿用原有的频率位置式PID控制，作为StepMotor_X_Output
 *          的对应接口。读取PID_Y.Out并驱动MOTOR1。
 *          
 * @param   无
 * @retval  无
 * @note    此函数仅做输出，PID计算由PID_Y_Control完成
 *          使用时需先调用PID_Y_Control再调用此函数
 */
void StepMotor_Y_Output(void)
{
    /* 第1步：读取PID输出频率 */
    fre_y = (int16_t)PID_Y.Out;

    /* 第2步：根据频率正负设置方向 */
    if (fre_y > 0)
    {
        motor_y_dir = 1;
        StepMotor_SetDir(MOTOR1, CW);
    }
    else if (fre_y < 0)
    {
        motor_y_dir = -1;
        StepMotor_SetDir(MOTOR1, CCW);
        fre_y = -fre_y;
    }
    else
    {
        TIM_Cmd(TIM2, DISABLE);
        StepMotor_Enable(MOTOR1);
        return;
    }

    /* 第3步：死区判断和电机控制 */
    Err_y = (uint16_t)fabs(PID_Y.Error0);

    if (Err_y < 4)
    {
        TIM_Cmd(TIM2, DISABLE);
        StepMotor_Enable(MOTOR1);
    }
    else
    {
        StepMotor_Enable(MOTOR1);
        TIM_Cmd(TIM2, ENABLE);
        StepMotor_SetFrequency_M1((uint16_t)fre_y);
    }
}

/**
 * @brief   X轴纯陀螺仪前馈输出（无视觉PID）
 * @details 当GyroFF使能但视觉PID关闭时，直接将陀螺仪前馈频率
 *          输出到步进电机，实现云台偏航轴稳定。
 *          参考工程：fre_x = ff_adjust，仅做方向判断和限幅
 *          
 * @param   ff_speed: 陀螺仪前馈频率值(Hz)，已含K_ff增益
 * @retval  无
 * @note    与StepMotor_X_Output不同，此函数不依赖servo_x.angle
 *          死区2Hz，频率限幅60~10000Hz
 */
void StepMotor_X_GyroOnly(int16_t ff_speed)
{
    if (ff_speed > 2)
    {
        motor_x_dir = 1;
        StepMotor_SetDir(MOTOR2, CW);
    }
    else if (ff_speed < -2)
    {
        motor_x_dir = -1;
        StepMotor_SetDir(MOTOR2, CCW);
        ff_speed = -ff_speed;
    }
    else
    {
        TIM_Cmd(TIM8, DISABLE);
        StepMotor_Enable(MOTOR2);
        return;
    }

    /* 限幅 */
    if (ff_speed < 60) ff_speed = 60;
    if (ff_speed > 10000) ff_speed = 10000;

    StepMotor_Enable(MOTOR2);
    TIM_Cmd(TIM8, ENABLE);
    StepMotor_SetFrequency_M2((uint16_t)ff_speed);
}
