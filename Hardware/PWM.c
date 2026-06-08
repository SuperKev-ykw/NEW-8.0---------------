#include "stm32f10x.h"                  // STM32F10x系列标准外设库头文件

// PWM输出宏定义（PA8/PA9 -> TIM1_CH1/TIM1_CH2）
#define PWM_TIM           TIM1           // PWM定时器选择TIM1（高级定时器，挂载APB2总线）
#define PWM_CH_PA8        TIM_Channel_1  // PA8对应TIM1的通道1
#define PWM_CH_PA9        TIM_Channel_2  // PA9对应TIM1的通道2
#define PWM_PORT          GPIOA          // PWM输出口所属GPIO端口（GPIOA）
#define PWM_PIN_PA8       GPIO_Pin_8     // PWM输出引脚PA8
#define PWM_PIN_PA9       GPIO_Pin_9     // PWM输出引脚PA9
#define PWM_ALL_PIN       (PWM_PIN_PA8 | PWM_PIN_PA9) // PA8+PA9合并配置

/**
  * @brief  TIM1 PWM初始化（PA8/PA9输出PWM信号）
  * @param  无
  * @retval 无
  * @note   1. 使用TIM1_CH1（PA8）和TIM1_CH2（PA9）输出PWM信号
  *         2. PWM周期约1ms（72MHz时钟，PSC=71，ARR=999）
  *         3. 占空比范围0~1000，对应0%~100%（占空比0%即停止）
  *         4. 从0~99升级到0~1000，实现更精细的速度控制
  */
void PWM_Init(void)
{
    /* 1. 开启相关外设时钟 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);    // 开启TIM1时钟（TIM1挂载在APB2总线）
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);   // 开启GPIOA时钟（PWM输出口所在端口）

    /* 2. GPIO配置（PA8/PA9 复用推挽输出） */
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;         // 复用推挽输出模式（配合PWM输出)
    GPIO_InitStructure.GPIO_Pin = PWM_ALL_PIN;              // 选中PA8和PA9两根引脚
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;       // 输出速度选择50MHz
    GPIO_Init(PWM_PORT, &GPIO_InitStructure);               // 写入GPIOA配置

    /* 3. TIM1时基参数配置 */
    TIM_InternalClockConfig(PWM_TIM);                       // TIM1选择内部时钟源（72MHz）

    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1; // 时钟分频1（不分频）
    TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up; // 向上计数模式
    TIM_TimeBaseInitStructure.TIM_Period = 1000 - 1;         // 自动重载值ARR=999，PWM频率=1MHz/1000=1kHz
    TIM_TimeBaseInitStructure.TIM_Prescaler = 72 - 1;       // 预分频值PSC=71，计数频率=72MHz/72=1MHz
    TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;    // 重复计数器（高级定时器特有，设为0不重复）
    TIM_TimeBaseInit(PWM_TIM, &TIM_TimeBaseInitStructure);  // 写入TIM1时基配置

    /* 4. PWM输出配置（TIM1_CH1/TIM1_CH2） */
    TIM_OCInitTypeDef TIM_OCInitStructure;
    TIM_OCStructInit(&TIM_OCInitStructure);                 // 先填充PWM结构体默认值
    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;       // PWM模式1（计数器<CCR时输出有效电平）
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High; // 输出极性高（有效电平为高电平）
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable; // 输出使能
    TIM_OCInitStructure.TIM_Pulse = 0;                      // 初始占空比CCR=0（电机初始停止，占空比0%）

    TIM_OC1Init(PWM_TIM, &TIM_OCInitStructure);             // 初始化TIM1通道1（PA8）
    TIM_OC2Init(PWM_TIM, &TIM_OCInitStructure);             // 初始化TIM1通道2（PA9）

    /* 5. 开启TIM1主输出（高级定时器必须手动使能） */
    TIM_CtrlPWMOutputs(PWM_TIM, ENABLE);

    /* 6. 启动TIM1计数器（开始输出PWM） */
    TIM_Cmd(PWM_TIM, ENABLE);
}

/**
  * @brief  函数PWM_SetCompare1：设置通道1占空比（PA8/TIM1_CH1）
  * @param  Compare 占空比值（0~1000，对应0%~100%）
  * @retval 无
  */
void PWM_SetCompare1(uint16_t Compare)
{
   TIM_SetCompare1(PWM_TIM, Compare); // 写入TIM1通道1的CCR寄存器，控制PA8输出PWM占空比
}

/**
  * @brief  函数PWM_SetCompare2：设置通道2占空比（PA9/TIM1_CH2）
  * @param  Compare 占空比值（0~1000，对应0%~100%）
  * @retval 无
  */
void PWM_SetCompare2(uint16_t Compare)
{
    TIM_SetCompare2(PWM_TIM, Compare); // 写入TIM1通道2的CCR寄存器，控制PA9输出PWM占空比
}
