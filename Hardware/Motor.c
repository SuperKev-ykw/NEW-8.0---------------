#include "stm32f10x.h"
#include "PWM.h"
#include "Encoder.h"
#include "Motor.h"

// ===================== 电机硬件配置宏定义（集中管理，便于修改） =====================
// 1. 方向引脚配置（修正注释与实际引脚匹配）
#define MOTOR_LEFT_DIR_PORT    GPIOB       // 左电机方向引脚所属端口
#define MOTOR_LEFT_DIR_PIN1    GPIO_Pin_0  // 左电机方向引脚1（原注释错误为PA4，修正为PB0）
#define MOTOR_LEFT_DIR_PIN2    GPIO_Pin_1  // 左电机方向引脚2（原注释错误为PA5，修正为PB1）
#define MOTOR_RIGHT_DIR_PORT   GPIOB       // 右电机方向引脚所属端口
#define MOTOR_RIGHT_DIR_PIN1   GPIO_Pin_3  // 右电机方向引脚1
#define MOTOR_RIGHT_DIR_PIN2   GPIO_Pin_4  // 右电机方向引脚2（已解除JTAG复用）

// 2. JTAG复用配置（PB4解除复用）
#define MOTOR_JTAG_REMAP_MODE  GPIO_Remap_SWJ_JTAGDisable  // JTAG解除复用模式

// 3. PWM通道映射（与PWM驱动层解耦）
#define MOTOR_LEFT_PWM_FUNC    PWM_SetCompare1  // 左电机调速PWM函数（对应TIM通道1）
#define MOTOR_RIGHT_PWM_FUNC   PWM_SetCompare2  // 右电机调速PWM函数（对应TIM通道2）

/**
  * @brief  直流电机初始化函数（左右双电机）
  * @param  无
  * @retval 无
  * @note   1. 配置电机方向引脚为推挽输出，初始化PWM模块用于电机调速；
  *         2. PB4默认复用为JTAG的NJTRST引脚，需解除复用才能作为普通GPIO使用；
  *         3. 初始化后电机默认停止，方向引脚无输出；
  *         4. 方向引脚：左电机=PB0/PB1，右电机=PB3/PB4；PWM引脚=TIM3_CH3(PB0)/TIM3_CH4(PB1)。
  */
void Motor_Init(void)
{
    // 1. 使能时钟：GPIOB（方向引脚） + AFIO（复用功能）
    // 注：无需使能GPIOA，方向引脚均在GPIOB，减少无用时钟开启
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);
	
    // 2. 解除PB4的JTAG复用（必须在GPIO初始化前执行，否则PB4无法作为普通GPIO）
    GPIO_PinRemapConfig(MOTOR_JTAG_REMAP_MODE, ENABLE);
	
    // 3. 方向引脚配置：推挽输出，50MHz
    GPIO_InitTypeDef GPIO_InitStructure;                    
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;         // 推挽输出（驱动电机驱动板）
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;        // 高速输出，适配电机控制响应速度

    // 左电机方向引脚（PB0+PB1）
    GPIO_InitStructure.GPIO_Pin = MOTOR_LEFT_DIR_PIN1 | MOTOR_LEFT_DIR_PIN2;   
    GPIO_Init(MOTOR_LEFT_DIR_PORT, &GPIO_InitStructure);      
    GPIO_ResetBits(MOTOR_LEFT_DIR_PORT, MOTOR_LEFT_DIR_PIN1 | MOTOR_LEFT_DIR_PIN2); // 默认停止

    // 右电机方向引脚（PB3+PB4）
    GPIO_InitStructure.GPIO_Pin = MOTOR_RIGHT_DIR_PIN1 | MOTOR_RIGHT_DIR_PIN2;   
    GPIO_Init(MOTOR_RIGHT_DIR_PORT, &GPIO_InitStructure);     
    GPIO_ResetBits(MOTOR_RIGHT_DIR_PORT, MOTOR_RIGHT_DIR_PIN1 | MOTOR_RIGHT_DIR_PIN2); // 默认停止

    // 4. 初始化PWM模块（由PWM.c实现，对应TIM3_CH3/PB0、TIM3_CH4/PB1）
    PWM_Init();
}

/**
  * @brief  设置电机PWM占空比及转向
  * @param  n      电机编号（2=右边电机，1=左电机）
  * @param  PWM    占空比及转向控制（-1000~1000）：
  *                - 正数：对应正转方向，占空比=PWM/1000×100%；
  *                - 负数：对应反转方向，占空比=|PWM|/1000×100%；
  *                - 0：电机停止（占空比0）。
  * @retval 无
  * @note   1. 方向由GPIO引脚高低电平组合控制，转速由PWM占空比控制；
  *         2. PWM驱动仅接收0~1000的占空比值，负数需取绝对值后设置；
  *         3. 左/右电机的正反转引脚电平组合不同，需严格匹配硬件驱动板；
  *         4. 限幅保护：防止PWM值超出-1000~1000范围导致驱动板异常。
  */
void Motor_SetPWM(uint8_t n, int16_t PWM)
{
    int16_t pwm_val = PWM;
    // 限幅保护：限制PWM范围在-1000~1000，避免超出驱动板能力
    if (pwm_val > 1000) pwm_val = 1000;
    if (pwm_val < -1000) pwm_val = -1000;

    // 左电机（1）：方向=PB0/PB1，调速=TIM3_CH3(PWM_SetCompare1)
    if (n == 1)
    {
        if (pwm_val > 0) // 正转：PIN1=高，PIN2=低
        {
            GPIO_SetBits(MOTOR_LEFT_DIR_PORT, MOTOR_LEFT_DIR_PIN1);    
            GPIO_ResetBits(MOTOR_LEFT_DIR_PORT, MOTOR_LEFT_DIR_PIN2);  
            PWM_SetCompare1(pwm_val);
        }
        else if (pwm_val < 0) // 反转：PIN1=低，PIN2=高
        {
            GPIO_ResetBits(MOTOR_LEFT_DIR_PORT, MOTOR_LEFT_DIR_PIN1);  
            GPIO_SetBits(MOTOR_LEFT_DIR_PORT, MOTOR_LEFT_DIR_PIN2);    
            PWM_SetCompare1(-pwm_val); // 取绝对值设置占空比
        }
        else // 停止：方向引脚全低，PWM=0
        {
            GPIO_ResetBits(MOTOR_LEFT_DIR_PORT, MOTOR_LEFT_DIR_PIN1 | MOTOR_LEFT_DIR_PIN2);
            PWM_SetCompare1(0);
        }
    }
    // 右电机（2）：方向=PB3/PB4，调速=TIM3_CH4(PWM_SetCompare2)
    else if (n == 2)
    {
        if (pwm_val > 0) // 正转：PIN1=低，PIN2=高（与左电机电平相反，适配硬件）
        {
            GPIO_ResetBits(MOTOR_RIGHT_DIR_PORT, MOTOR_RIGHT_DIR_PIN1); 
            GPIO_SetBits(MOTOR_RIGHT_DIR_PORT, MOTOR_RIGHT_DIR_PIN2);   
            PWM_SetCompare2(pwm_val);
        }
        else if (pwm_val < 0) // 反转：PIN1=高，PIN2=低
        {
            GPIO_SetBits(MOTOR_RIGHT_DIR_PORT, MOTOR_RIGHT_DIR_PIN1);   
            GPIO_ResetBits(MOTOR_RIGHT_DIR_PORT, MOTOR_RIGHT_DIR_PIN2); 
            PWM_SetCompare2(-pwm_val);
        }
        else // 停止：方向引脚全低，PWM=0
        {
            GPIO_ResetBits(MOTOR_RIGHT_DIR_PORT, MOTOR_RIGHT_DIR_PIN1 | MOTOR_RIGHT_DIR_PIN2);
            PWM_SetCompare2(0);
        }
    }
}

// ===================== 双环PID循迹：速度环控制 =====================
/**
  * @brief  电机速度控制结构体
  * @note   target_speed 由 Racecar()（外环）设置
  *         actual_speed 由 Encoder_CalcSpeed() 更新
  *         PAWM 由 Motor_Speed_PID_Update()（内环）计算
  */
Motor_Speed_t motor_l_ctrl = {0};
Motor_Speed_t motor_r_ctrl = {0};

/**
  * @name   速度环PID参数（内环）
  * @brief  控制电机实际速度跟踪目标速度（PWM范围0~1000）
  * @param  Motor_Kp  比例系数，增大可加快响应速度
  * @param  Motor_Ki  积分系数，增大可消除静差
  * @param  Motor_Kd  微分系数，增大可抑制超调
  * @note   PWM分辨率从0~99升级到0~1000，参数相应放大10倍,

			这套PID做多使得PWM到250！！！！！
  */
float Motor_Kp = 1.0f;
float Motor_Ki = 0.5f;
float Motor_Kd = 1.0f;

/**
  * @name   位置环PD参数（外环）
  * @brief  根据灰度偏差计算差速目标
  * @param  Track_Kp  比例系数，偏差越大转向越猛
  * @param  Track_Kd  微分系数，抑制偏差变化率，平滑过弯
  */
float Track_Kp = 3.0f;
float Track_Kd = 0.f;

static float last_deviation = 0;     // 上次偏差值（用于位置环微分项）

/**
  * @brief  初始化速度PID控制参数
  * @details 清零所有电机的目标速度、实际速度、误差、积分等状态
  */
void Motor_Speed_Init(void)
{
    motor_l_ctrl.target_speed = 0;
    motor_l_ctrl.actual_speed = 0;
    motor_l_ctrl.pwm = 0;
    motor_l_ctrl.error = 0;
    motor_l_ctrl.last_error = 0;
    motor_l_ctrl.integral = 0;

    motor_r_ctrl.target_speed = 0;
    motor_r_ctrl.actual_speed = 0;
    motor_r_ctrl.pwm = 0;
    motor_r_ctrl.error = 0;
    motor_r_ctrl.last_error = 0;
    motor_r_ctrl.integral = 0;

    last_deviation = 0;
}

/**
  * @brief  重置速度PID状态（按键停止时调用）
  * @details 清零积分项和误差状态，防止残留积分影响下次启动
  */
void Motor_Speed_PID_Reset(void)
{
    motor_l_ctrl.error = 0;
    motor_l_ctrl.last_error = 0;
    motor_l_ctrl.integral = 0;

    motor_r_ctrl.error = 0;
    motor_r_ctrl.last_error = 0;
    motor_r_ctrl.integral = 0;

    last_deviation = 0;
}

/**
  * @brief  设置左右电机目标速度（外环→内环的接口）
  * @param  left   左电机目标速度（编码器脉冲计数/周期）
  * @param  right  右电机目标速度
  */
void Motor_SetTargetSpeed(int16_t left, int16_t right)
{
    motor_l_ctrl.target_speed = left;
    motor_r_ctrl.target_speed = right;
}

/**
  * @brief  速度环PID更新（内环，在TIM6中断中每5ms调用一次）
  * @details 读取编码器实际速度，与目标速度比较，PID计算后输出PWM：
  *          error = target - actual
  *          integral += error（带±500限幅抗饱和）
  *          output = Kp*error + Ki*integral + Kd*(error - last_error)
  *          output 限幅到 MOTOR_SPEED_PWM_MAX/MIN 后输出
  */
void Motor_Speed_PID_Update(void)
{
    /* ---- 读取编码器实际速度（5点滑动平均滤波后） ---- */
    motor_l_ctrl.actual_speed = Encoder_GetSpeed(ENCODER_LEFT);
    motor_r_ctrl.actual_speed = Encoder_GetSpeed(ENCODER_RIGHT);

    /* ---- 左电机PID计算 ---- */
    motor_l_ctrl.error = motor_l_ctrl.target_speed - motor_l_ctrl.actual_speed;
    motor_l_ctrl.integral += motor_l_ctrl.error;
    if (motor_l_ctrl.integral > 500) motor_l_ctrl.integral = 500;
    if (motor_l_ctrl.integral < -500) motor_l_ctrl.integral = -500;

    float output_l = Motor_Kp * motor_l_ctrl.error
                   + Motor_Ki * motor_l_ctrl.integral
                   + Motor_Kd * (motor_l_ctrl.error - motor_l_ctrl.last_error);
    motor_l_ctrl.last_error = motor_l_ctrl.error;

    if (output_l > MOTOR_SPEED_PWM_MAX) output_l = MOTOR_SPEED_PWM_MAX;
    if (output_l < MOTOR_SPEED_PWM_MIN) output_l = MOTOR_SPEED_PWM_MIN;
    motor_l_ctrl.pwm = output_l;

    /* ---- 右电机PID计算 ---- */
    motor_r_ctrl.error = motor_r_ctrl.target_speed - motor_r_ctrl.actual_speed;
    motor_r_ctrl.integral += motor_r_ctrl.error;
    if (motor_r_ctrl.integral > 500) motor_r_ctrl.integral = 500;
    if (motor_r_ctrl.integral < -500) motor_r_ctrl.integral = -500;

    float output_r = Motor_Kp * motor_r_ctrl.error
                   + Motor_Ki * motor_r_ctrl.integral
                   + Motor_Kd * (motor_r_ctrl.error - motor_r_ctrl.last_error);
    motor_r_ctrl.last_error = motor_r_ctrl.error;

    if (output_r > MOTOR_SPEED_PWM_MAX) output_r = MOTOR_SPEED_PWM_MAX;
    if (output_r < MOTOR_SPEED_PWM_MIN) output_r = MOTOR_SPEED_PWM_MIN;
    motor_r_ctrl.pwm = output_r;

    /* ---- 输出PWM到电机 ---- */
    Motor_SetPWM(1, (int16_t)output_l);
    Motor_SetPWM(2, (int16_t)output_r);
}

/**
  * @brief  差速循迹控制（外环，在主循环中调用）
  * @param  base_speed  基础速度（正数表示前进）
  * @param  deviation   灰度偏差值：
  *                     >0 表示线偏右（车偏左），<0 表示线偏左（车偏右）
  * @details target_l = base + value
  *          target_r = base - value
  *          线偏左(dev<0)→value负→左轮慢+右轮快→车左转修正
  */
void Racecar(float base_speed, float deviation)
{
    float value = deviation * Track_Kp + Track_Kd * (deviation - last_deviation);
    last_deviation = deviation;

    int16_t target_l = (int16_t)(base_speed + value);
    int16_t target_r = (int16_t)(base_speed - value);

    Motor_SetTargetSpeed(target_l, target_r);
}
