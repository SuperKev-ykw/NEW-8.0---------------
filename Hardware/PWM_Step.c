/* PWM_Step.c - 步进电机PWM驱动 */
#include "stm32f10x.h"
#include "PWM_Step.h"

void Step_PWM_Init(void)
{
	// 1. 使能外设时钟
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM8, ENABLE);  // 开启TIM8时钟
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);  // 开启TIM2时钟
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE); // 开启GPIOC时钟
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE); // 开启GPIOA时钟

	// 2. 配置GPIO为复用推挽输出
	GPIO_InitTypeDef GPIO_InitStruct;
	GPIO_InitStruct.GPIO_Mode = GPIO_Mode_AF_PP;  // 复用推挽输出模式
	GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;

	// 输出PC6（TIM8通道1，Step2）
	GPIO_InitStruct.GPIO_Pin = GPIO_Pin_6;
	GPIO_Init(GPIOC, &GPIO_InitStruct);

	// 输出PA1（TIM2通道2，Step1）
	GPIO_InitStruct.GPIO_Pin = GPIO_Pin_1;
	GPIO_Init(GPIOA, &GPIO_InitStruct);

	// 3. TIM8时基参数配置（Step2输出PWM）
	TIM_TimeBaseInitTypeDef TIM_TimeBaseStruct;
	TIM_TimeBaseStruct.TIM_Period = 1000-1;       // 1ms周期
	TIM_TimeBaseStruct.TIM_Prescaler = 72-1;       // 72MHz/72=1MHz
	TIM_TimeBaseStruct.TIM_ClockDivision = TIM_CKD_DIV1;
	TIM_TimeBaseStruct.TIM_CounterMode = TIM_CounterMode_Up;
	TIM_TimeBaseInit(TIM8, &TIM_TimeBaseStruct);

	// 4. TIM2时基参数配置（Step1输出PWM）
	TIM_TimeBaseStruct.TIM_Period = 1000-1;       // 1ms周期
	TIM_TimeBaseStruct.TIM_Prescaler = 72-1;       // 72MHz/72=1MHz
	TIM_TimeBaseStruct.TIM_ClockDivision = TIM_CKD_DIV1;
	TIM_TimeBaseStruct.TIM_CounterMode = TIM_CounterMode_Up;
	TIM_TimeBaseInit(TIM2, &TIM_TimeBaseStruct);

	// 5. TIM8 PWM输出配置（Step2 - PC6）
	TIM_OCInitTypeDef TIM_OCStruct;
	TIM_OCStruct.TIM_OCMode = TIM_OCMode_PWM1;    // PWM模式1
	TIM_OCStruct.TIM_OutputState = TIM_OutputState_Enable;
	TIM_OCStruct.TIM_OCPolarity = TIM_OCPolarity_High;

	// TIM8通道1输出（Step2）
	TIM_OCStruct.TIM_Pulse = 500; // 初始50%占空比
	TIM_OC1Init(TIM8, &TIM_OCStruct);
	TIM_OC1PreloadConfig(TIM8, TIM_OCPreload_Enable);

	// 6. TIM2 PWM输出配置（Step1 - PA1）
	TIM_OCStruct.TIM_OCMode = TIM_OCMode_PWM1;    // PWM模式1
	TIM_OCStruct.TIM_OutputState = TIM_OutputState_Enable;
	TIM_OCStruct.TIM_OCPolarity = TIM_OCPolarity_High;

	// TIM2通道2输出（Step1）
	TIM_OCStruct.TIM_Pulse = 500; // 初始50%占空比
	TIM_OC2Init(TIM2, &TIM_OCStruct);
	TIM_OC2PreloadConfig(TIM2, TIM_OCPreload_Enable);

	// 7. 配置预装载和使能ARR缓冲
    TIM_ARRPreloadConfig(TIM8, ENABLE); // 开启ARR预装载
    TIM_Cmd(TIM8, ENABLE);          // TIM8启动计数
    TIM_CtrlPWMOutputs(TIM8, ENABLE);

	TIM_ARRPreloadConfig(TIM2, ENABLE); // 开启ARR预装载
    TIM_Cmd(TIM2, ENABLE);          // TIM2启动计数

	// 8. NVIC中断配置（用于StepMotor_MoveAngle中的脉冲计数）
	NVIC_InitTypeDef NVIC_InitStruct;
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

	NVIC_InitStruct.NVIC_IRQChannel = TIM2_IRQn;
	NVIC_InitStruct.NVIC_IRQChannelCmd = ENABLE;
	NVIC_InitStruct.NVIC_IRQChannelPreemptionPriority = 1;
	NVIC_InitStruct.NVIC_IRQChannelSubPriority = 1;
	NVIC_Init(&NVIC_InitStruct);

	NVIC_InitStruct.NVIC_IRQChannel = TIM8_UP_IRQn;
	NVIC_InitStruct.NVIC_IRQChannelCmd = ENABLE;
	NVIC_InitStruct.NVIC_IRQChannelPreemptionPriority = 1;
	NVIC_InitStruct.NVIC_IRQChannelSubPriority = 2;
	NVIC_Init(&NVIC_InitStruct);

	// 默认关闭中断更新（由StepMotor_MoveAngle函数按需开启）
	TIM_ITConfig(TIM2, TIM_IT_Update, DISABLE);
	TIM_ITConfig(TIM8, TIM_IT_Update, DISABLE);
}
