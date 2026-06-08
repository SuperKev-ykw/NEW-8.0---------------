/**
  * @file    Encoder.c
  * @brief   编码器驱动（TIM4=左轮, TIM3=右轮）
  * @details 使用定时器编码器模式读取编码器脉冲计数值，
  *          通过5点滑动平均滤波计算速度
  */

#include "stm32f10x.h"
#include "stm32f10x_tim.h"
#include "Encoder.h"

#define ENCODER_LEFT     1
#define ENCODER_RIGHT    2

#define SPEED_FILTER_BUF 5

Encoder_Speed_t enc_speed_left = {0};
Encoder_Speed_t enc_speed_right = {0};

/**
  * @brief  编码器初始化函数（TIM4=左轮, TIM3=右轮）
  * @note   使用定时器编码器模式读取编码器脉冲计数值，16位计数范围
  * @param  无
  * @retval 无
  */
void Encoder_Init(void)
{
    /* ---------------------- 左轮编码器TIM4（PD12=CH1, PD13=CH2） ---------------------- */
    // 1. 开启外设时钟：TIM4(APB1)、GPIOD(APB2)、AFIO(APB2)
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);  
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOD | RCC_APB2Periph_AFIO, ENABLE); 

    // 2. TIM4完全重映射到PD12/PD13（默认引脚为PB6/PB7）
    GPIO_PinRemapConfig(GPIO_Remap_TIM4, ENABLE);

    // 3. 配置PD12/PD13为上拉输入
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;         // 上拉输入，增强抗干扰能力
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12 | GPIO_Pin_13;// PD12=CH1, PD13=CH2
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOD, &GPIO_InitStructure);

    // 3. TIM4时基参数配置
    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInitStructure.TIM_Period = 65535;         // ARR=65535（16位最大值）
    TIM_TimeBaseInitStructure.TIM_Prescaler = 0;          // PSC=0（不分频）
    TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM4, &TIM_TimeBaseInitStructure);

    // 4. TIM4输入捕获滤波配置（抗毛刺）
    TIM_ICInitTypeDef TIM_ICInitStructure;
    TIM_ICStructInit(&TIM_ICInitStructure);
    TIM_ICInitStructure.TIM_Channel = TIM_Channel_1;
    TIM_ICInitStructure.TIM_ICFilter = 0xF;               // 16次采样滤波，提高信号可靠性
    TIM_ICInit(TIM4, &TIM_ICInitStructure);
    TIM_ICInitStructure.TIM_Channel = TIM_Channel_2;
    TIM_ICInitStructure.TIM_ICFilter = 0xF;
    TIM_ICInit(TIM4, &TIM_ICInitStructure);

    // 5. TIM4编码器模式：TI1/TI2双沿计数（4倍频）
    TIM_EncoderInterfaceConfig(TIM4, TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);
    TIM_Cmd(TIM4, ENABLE);  // 启动TIM4

    /* ---------------------- 右轮编码器TIM3（PA6=CH1, PA7=CH2） ---------------------- */
    // 1. 开启外设时钟：TIM3(APB1)、GPIOA(APB2)
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);  
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE); 

    // 2. 配置PA6/PA7为上拉输入
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;         // 上拉输入
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;// PA6=CH1, PA7=CH2
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    // 3. TIM3时基参数（同TIM4）
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInitStructure.TIM_Period = 65535;
    TIM_TimeBaseInitStructure.TIM_Prescaler = 0;
    TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM3, &TIM_TimeBaseInitStructure);

    // 4. TIM3输入捕获滤波配置
    TIM_ICStructInit(&TIM_ICInitStructure);
    TIM_ICInitStructure.TIM_Channel = TIM_Channel_1;
    TIM_ICInitStructure.TIM_ICFilter = 0xF;
    TIM_ICInit(TIM3, &TIM_ICInitStructure);
    TIM_ICInitStructure.TIM_Channel = TIM_Channel_2;
    TIM_ICInitStructure.TIM_ICFilter = 0xF;
    TIM_ICInit(TIM3, &TIM_ICInitStructure);

    // 5. TIM3编码器模式
    TIM_EncoderInterfaceConfig(TIM3, TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising, TIM_ICPolarity_Falling);
    TIM_Cmd(TIM3, ENABLE);  // 启动TIM3
}

/**
  * @brief  读取编码器脉冲计数值并清零计数器
  * @note   将16位计数器值转换为int16_t（-32768~32767），正=正转，负=反转
  * @param  n: 编码器编号（ENCODER_LEFT/ENCODER_RIGHT）
  * @retval int16_t: 脉冲计数值（正=正向旋转，负=反向旋转）
  */
int16_t Encoder_Get(uint8_t n)
{
    int16_t Temp = 0;
    switch(n)
    {
        case ENCODER_LEFT:  // 左轮编码器TIM4
            Temp = (int16_t)TIM_GetCounter(TIM4);  // 读取并转换为有符号数
            TIM_SetCounter(TIM4, 0);               // 清零以便下次测速
            break;
        case ENCODER_RIGHT: // 右轮编码器TIM3
            Temp = (int16_t)TIM_GetCounter(TIM3);
            TIM_SetCounter(TIM3, 0);
            break;
        default:
            Temp = 0;
            break;
    }
    return Temp;
}

// 获取编码器当前计数值（不清零，用于获取累计位置）
int16_t Encoder_GetCurrent(uint8_t n)
{
    if(n == ENCODER_LEFT)  return (int16_t)TIM_GetCounter(TIM4);
    if(n == ENCODER_RIGHT) return (int16_t)TIM_GetCounter(TIM3);
    return 0;
}

// 清零编码器当前计数值
void Encoder_Clear(uint8_t n)
{
    if(n == ENCODER_LEFT)  TIM_SetCounter(TIM4, 0);
    if(n == ENCODER_RIGHT) TIM_SetCounter(TIM3, 0);
}

// 便捷函数：供main.c/调试使用，等同于Encoder_Get()
int16_t Encode_GetPos_Left(void)
{
    return Encoder_Get(ENCODER_LEFT);
}

int16_t Encode_GetPos_Right(void)
{
    return Encoder_Get(ENCODER_RIGHT);
}

void Encode_Clear(void)
{
    Encoder_Clear(ENCODER_LEFT);
    Encoder_Clear(ENCODER_RIGHT);
}

// 5点滑动平均滤波：平滑速度信号，消除脉冲噪声
static int16_t speed_low_pass_filter(int16_t raw, Encoder_Speed_t *spd)
{
    spd->speed_buf[spd->buf_idx] = raw;
    spd->buf_idx = (spd->buf_idx + 1) % SPEED_FILTER_BUF;
    int32_t sum = 0;
    for (uint8_t i = 0; i < SPEED_FILTER_BUF; i++) {
        sum += spd->speed_buf[i];
    }
    return (int16_t)(sum / SPEED_FILTER_BUF);
}

void Encoder_CalcSpeed(void)//计算编码器速度
{
    /* 编码器安装反向：前进时计数为负数，取反使正数=前进 */
    enc_speed_left.speed_raw = -Encoder_Get(ENCODER_LEFT);
    enc_speed_left.speed_filtered = speed_low_pass_filter(enc_speed_left.speed_raw, &enc_speed_left);

    enc_speed_right.speed_raw = -Encoder_Get(ENCODER_RIGHT);
    enc_speed_right.speed_filtered = speed_low_pass_filter(enc_speed_right.speed_raw, &enc_speed_right);
}

int16_t Encoder_GetSpeed(uint8_t n)//获取编码器速度
{
    if (n == ENCODER_LEFT) return enc_speed_left.speed_filtered;
    if (n == ENCODER_RIGHT) return enc_speed_right.speed_filtered;
    return 0;
}
