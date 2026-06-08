/**
  * @file    main.c
  * @brief   双环PID循迹主程序 + 视觉PID云台控制
  * @details 本工程整合了两套独立控制系统：
  *
  *          【系统1 - 双环PID循迹】
  *          外环（位置环）：
  *            灰度传感器读取5路黑线位置 → Grayscale_GetDeviation()计算加权偏差
  *            → Racecar()差速分配 → 左右轮目标速度
  *          内环（速度环）：
  *            编码器实测速度(5点滑动平均) → Motor_Speed_PID_Update()
  *            → PWM输出(0~1000) → 电机驱动
  *          控制周期：外环在主循环中软实时执行(~10ms)，内环在TIM6中断中50ms固定周期执行
  *          拐弯策略：三段式状态机（IDLE → DECEL减速直行 → ACTIVE差速拐弯）
  *
  *          【系统2 - 视觉PID云台打靶】
 *          OpenMV识别靶标坐标(x,y) → 串口发送 → STM32接收
 *          云台控制（Gimbal_Control 在TIM6 ISR中每5ms执行）：
 *          - X轴(俯仰)：PID_Update 频率位置式PID + 陀螺仪Z轴前馈叠加（参考国奖版）
 *          - Y轴(航向)：PID_Update 频率位置式PID
 *          前馈原理：小车转弯时陀螺仪检测Z轴原始角速度 → 减去零偏 →
 *          死区判断+截断 → 乘以K_ff直接作为频率补偿到X轴电机输出
 *          （参考国奖版方式，跳过卡尔曼滤波和单位转换，减少延迟）
  *
  *          按键功能：
 *            Key1(PE7) - 循迹启停
 *            Key2(PE8) - 视觉PID打靶启停（打开后视觉PID+陀螺仪前馈同时工作）
 *            Key3(PE9) - 搜索模式启停（无靶标时X轴CW旋转+Y轴交替扫描，寻找靶标）
 *            Key4(PE10)- 设置目标圈数（0~5，0=无限跑）
  *          
  *          蓝牙调参(USART3)：MKp/MKi/MKd=电机速度PID，
 *          TKp/TKd=循迹PD，TdT/TdP/TdS=拐弯参数，
 *          SKp/SKi/SKd/SAm=云台X轴PID，
 *          YKp/YKi/YKd/YAm=云台Y轴PID，Kff=前馈增益
  */

#include "stm32f10x.h"              // STM32标准外设库头文件
#include "Delay.h"                   // 软件延时（毫秒/微秒级）
#include "OLED.h"                    // 0.96寸OLED显示屏驱动（I2C接口）
#include "LED.h"                     // 板载指示灯控制
#include "Timer.h"                   // TIM6 1ms定时器（系统心跳）
#include "Key.h"                     // 4路按键扫描（PE7~PE10）
#include "Motor.h"                   // 直流电机驱动 + 双环PID循迹接口
#include "Encoder.h"                 // 编码器测速（TIM3/TIM4）
#include "Serial.h"                  // 串口2（OpenMV通信）+ 串口3（预留）
#include "BlueSerial.h"              // 蓝牙串口USART3（无线调参+数据回传）
#include "Grayscale.h"               // 5路灰度传感器驱动 + 循迹控制
#include "Laser.h"                   // 激光瞄准器控制（PD5）
#include "Step_Motor.h"              // 步进电机驱动（X轴TIM8/PC6, Y轴TIM2/PA1）
#include "MPU6050.h"                 // MPU6050六轴陀螺仪+加速度计
#include "PID.h"                     // PID控制器 + 卡尔曼滤波器
#include <string.h>                  // C标准库：字符串操作(strtok等)
#include <stdlib.h>                  // C标准库：类型转换(atof/atoi等)
#include <math.h>                    // C数学库：fabs等

/* ===================== 外部变量声明（定义在其他模块中） ===================== */
extern uint8_t RunFlag;              // 循迹运行标志（定义在Grayscale.c）
extern uint8_t KeyNum, Num;          // 按键编号（KeyNum定义在Key.c，Num定义在Grayscale.c）
extern int16_t PWML, PWMR;           // 左右电机PWM值（定义在Grayscale.c）
extern float SpeedL, SpeedR;         // 左右轮编码器速度（定义在Encoder.c）
extern uint8_t Gray_Left2, Gray_Left1, Gray_Mid, Gray_Right1, Gray_Right2;  // 五路灰度传感器电平值

/* ===================== 视觉坐标变量（定义在Serial.c，由串口中断自动更新） ===================== */
extern volatile uint16_t X_X;                 // OpenMV发送的靶标X坐标
extern volatile uint16_t Y_Y;                 // OpenMV发送的靶标Y坐标
extern volatile uint8_t data_received;        // 串口一帧数据接收完成标志
extern volatile uint8_t Data_Valid_Flag;      // 数据校验通过标志

/* 摄像头靶标目标坐标（屏幕中心 + 激光发射器偏移量），需根据实际机械安装标定 */
//场地坐标
// #define TARGET_X 204
// #define TARGET_Y 272

//测试坐标
#define TARGET_X 213
#define TARGET_Y 249

/* 摄像头分辨率（与OpenMV设置保持一致） */
#define CAM_W 448
#define CAM_H 448

/* 摄像头物理逆时针旋转90°安装，坐标轴交换：
 *   X轴电机(俯仰) ← 摄像头Y坐标
 *   Y轴电机(航向) ← 摄像头X坐标
 */

/* ===================== 循迹控制变量 ===================== */
uint8_t target_laps = 0;             // 目标循迹圈数（0=无限跑，1~5=指定圈数）
uint32_t run_time = 0;               // 运行时间累计（秒），用于圈数计时
uint8_t running = 0;                 // 运行状态标志（区别于RunFlag的中断同步版本）
uint8_t reset_laps = 0;              // 圈数计数复位标志（按键启动时置1）
uint8_t Line_num = 0;                // 按键1状态机：0=停止，1=启动

/* ===================== 视觉PID控制变量 ===================== */
volatile uint8_t VisionPID_Enable = 0;   // 视觉PID使能标志（Key2切换）：打开后视觉PID+陀螺仪前馈同时工作（ISR访问）
volatile uint8_t Search_Mode = 0;        // 搜索模式标志（Key3切换）：无靶标时自动扫描寻找靶标（ISR访问）
volatile uint8_t vision_valid_count = 0; // 视觉有效帧连续计数（仅Key2启停时复位）
volatile uint32_t X_Data_Tick = 0;       // 最后有效数据的时间戳（ms），超时500ms清坐标（ISR访问）
#define VISION_DATA_TIMEOUT  500         // 数据超时阈值：500ms无有效数据则清零坐标
// uint32_t frame_count = 0;                // 有效坐标帧累计计数
// uint16_t frame_fps = 0;                  // 每秒有效帧数（FPS）

/* ===================== 搜索模式控制变量 ===================== */
uint16_t Search_Speed_X = 300;           // X轴搜索速度(Hz)，蓝牙SSx可调
uint16_t Search_Speed_Y = 200;           // Y轴搜索速度(Hz)，蓝牙SSy可调
volatile uint32_t Search_Y_Tick = 0;     // Y轴方向切换计时器（ISR访问）

/* ===================== 陀螺仪前馈控制 ===================== */
int16_t GZ_Offset = 0;               // 陀螺仪Z轴零偏（启动时100次采样平均校准值）
float K_ff = 0.50;                   // 陀螺仪前馈增益系数（蓝牙可调）
int16_t GZ_20ms = 0;                 // 陀螺仪Z轴原始数据缓存（用于调试显示）
volatile int16_t gz_latest = 0;      // 最新校准后的陀螺仪Z轴值（主循环更新，ISR只读）
#define GYRO_DEADBAND 100             // 前馈死区：原始值±100以内不输出（参考国奖版）
#define GYRO_CLAMP   1500            // 前馈截断：原始值超过±1500截断（参考国奖版）

extern uint8_t Turn_Direction;       // 拐弯方向标志（1=左弯，2=右弯，定义在 Grayscale.c）
extern float Grayscale_GetDeviation(void);  // 灰度传感器偏差计算函数


/* ===================== 函数前置声明 ===================== */
static void System_Init(void);           // 系统初始化
static void Handle_Keys(uint8_t key);    // 按键任务处理
static void Tracking_Task(void);         // 循迹控制任务
static void Gyro_Read_Task(void);        // 陀螺仪5ms读取任务
static void Laser_Task(void);            // 激光控制任务
static void OLED_Task(void);             // OLED显示任务
static void Bluetooth_Tasks(void);       // 蓝牙数据回传+调参


/***************************************************************************************
 *  主函数
 ***************************************************************************************
 *  初始化 → 主循环（串口解析 → 按键 → 循迹 → 陀螺仪 → 激光 → OLED → 蓝牙）
 */
int main(void)
{
    System_Init();                       // 所有外设初始化

    while (1)
    {
        Process_Received_Data();         // 串口解析OpenMV坐标

        uint8_t key = Key_GetNum();      // 非阻塞按键扫描
        Handle_Keys(key);                // 按键1~4任务处理

        Tracking_Task();                 // 循迹控制
        Gyro_Read_Task();                // 陀螺仪前馈数据更新
        Laser_Task();                    // 激光开关控制
        OLED_Task();                     // OLED刷新显示
        Bluetooth_Tasks();               // 蓝牙波形回传 + 无线调参
    }
}


/* ==================== 系统初始化 ==================== */
static void System_Init(void)
{
    Timer_Init();                        // TIM6 1ms系统时基
    OLED_Init();                         // OLED 128×64
    LED_Init();                          // 板载指示灯
    Laser_Init();                        // 激光瞄准器
    Serial2_Init();                      // 串口2 - OpenMV通信
    BlueSerial_Init();                   // 蓝牙串口 - 无线调参
    Key_Init();                          // 4路按键

    Motor_Init();                        // 电机GPIO+PWM
    Encoder_Init();                      // 编码器接口
    Motor_Speed_Init();                  // 速度环PID清零
    Gray_Sensor_Init();                  // 灰度传感器

    StepMotor_GPIO_Init();               // 步进电机GPIO+PWM

    MPU6050_Init();                      // MPU6050陀螺仪

    /* ---- 陀螺仪Z轴零偏校准（上电静止100次平均） ---- */
    OLED_Printf(0, 48, OLED_6X8, "Calib GZ...");
    OLED_Update();
    {
        int32_t sum = 0;
        int16_t ax, ay, az, gx, gy, gz;
        for (int i = 0; i < 100; i++)
        {
            MPU6050_GetData(&ax, &ay, &az, &gx, &gy, &gz);
            sum += gz;
            Delay_ms(5);
        }
        GZ_Offset = (int16_t)(sum / 100);
    }

    /* ---- 卡尔曼滤波器初始化 ---- */
    Kalman_Init(&kalman_x, 0.1f, 1.0f);
    Kalman_Init(&kalman_y, 0.1f, 1.0f);

    /* ---- X轴云台PID参数（俯仰） ---- */
    PID_Init(&PID_X);
    PID_X.Kp = 3.1f;
    PID_X.Ki = 0.01f;
    PID_X.Kd = 0.0f;
    PID_X.OutMax = 500.0f;
    PID_X.OutMin = -500.0f;

    /* ---- Y轴云台PID参数（航向） ---- */
    PID_Init(&PID_Y);
    PID_Y.Kp = 1.5f;
    PID_Y.Ki = 0.0f;
    PID_Y.Kd = 0.0f;
    PID_Y.OutMax = 300.0f;
    PID_Y.OutMin = -300.0f;

    Laser_Off();
    OLED_Update();
}


/* ==================== 按键任务处理 ==================== */
static void Handle_Keys(uint8_t key)
{
    /* Key1：循迹启停（翻转模式） */
    if (key == 1)
    {
        Line_num++;
        if (Line_num > 1) Line_num = 0;

        switch (Line_num)
        {
            case 1:  // 停止
                RunFlag = 0;
                running = 0;
                PWML = 0;  PWMR = 0;
                Motor_SetTargetSpeed(0, 0);
                Gray_SoftStart_Reset();
                Motor_Speed_PID_Reset();
                break;
            case 0:  // 启动
                if (RunFlag == 0)
                {
                    RunFlag = 1;
                    running = 1;
                    run_time = 0;
                    reset_laps = 1;
                    Turn_State = 0;
                }
                break;
        }
    }

    /* Key4：目标圈数（0→1→2→3→4→5→0循环） */
    if (key == 4)
    {
        target_laps++;
        if (target_laps > 5) target_laps = 0;
    }

    /* Key2：视觉PID云台启停 */
    if (key == 2)
    {
        VisionPID_Enable = !VisionPID_Enable;
        if (VisionPID_Enable)
        {
            PID_Reset(&PID_X);
            PID_Reset(&PID_Y);
            vision_valid_count = 0;
            X_Data_Tick = System_Tick_Count;
            Search_Y_Tick = System_Tick_Count;
        }
        else
        {
            PID_Reset(&PID_X);
            PID_Reset(&PID_Y);
            TIM_Cmd(TIM8, DISABLE);   StepMotor_Disable(MOTOR2);
            TIM_Cmd(TIM2, DISABLE);   StepMotor_Disable(MOTOR1);
        }
    }

    /* Key3：搜索模式启停 */
    if (key == 3)
    {
        Search_Mode = !Search_Mode;
        Search_Y_Tick = System_Tick_Count;
    }
}


/* ==================== 循迹控制任务 ==================== */
static void Tracking_Task(void)
{
    if (RunFlag)
    {
        Gray_Track_Control();            // 三段式拐弯 + 灰度偏差PD差速
    }
    else
    {
        Gray_Sensor_Read();
        if (Gray_Left2 == GRAY_BLACK && Turn_Direction == 0)
            Turn_Direction = 1;
        else if (Gray_Right2 == GRAY_BLACK && Turn_Direction == 0)
            Turn_Direction = 2;
        else if (Gray_Left2 == GRAY_WHITE && Gray_Right2 == GRAY_WHITE)
            Turn_Direction = 0;
        Motor_SetTargetSpeed(0, 0);
    }
}


/* ==================== 陀螺仪读取任务（5ms，主循环中执行避免I2C阻塞ISR） ==================== */
static void Gyro_Read_Task(void)
{
    static uint32_t last_gyro_tick = 0;
    if (System_Tick_Count - last_gyro_tick >= 5)
    {
        last_gyro_tick = System_Tick_Count;
        gz_latest = 0;    // 暂时关闭陀螺仪前馈
        GZ_20ms = 0;
    }
}


/* ==================== 激光控制任务 ==================== */
static void Laser_Task(void)
{
    if (VisionPID_Enable && X_X != 0 && Y_Y != 0 && Err_x < 4 && Err_y < 4)
        Laser_On();
    else
        Laser_Off();
}


/* ==================== OLED刷新显示 ==================== */
static void OLED_Task(void)
{
    OLED_Printf(0, 0, OLED_6X8, "Xcam:%04d Ycam:%04d", X_X, Y_Y);
    OLED_Printf(0, 8, OLED_6X8, "ErrX:%4d OutX:%5.1f",
        (int16_t)PID_X.Error0, PID_X.Out);
    OLED_Printf(0, 16, OLED_6X8, "GZ:%+5d ff:%+5d",
        GZ_20ms, ff_adjust_global);
    OLED_Printf(0, 24, OLED_6X8, "Key2:%s Srch:%s",
        VisionPID_Enable ? "ON " : "OFF",
        Search_Mode ? "ON " : "OFF");
    OLED_Printf(0, 32, OLED_6X8, "Kp:%.2f Ki:%.2f",
        PID_X.Kp, PID_X.Ki);
    OLED_Printf(0, 40, OLED_6X8, "Kd:%.2f ff:%4d",
        PID_X.Kd, ff_adjust_global);
    OLED_Printf(0, 48, OLED_6X8, "SSx:%-4d SSy:%-4d",
        Search_Speed_X, Search_Speed_Y);
    OLED_Update();
}


/* ==================== 蓝牙任务（波形回传 + 无线调参） ==================== */
static void Bluetooth_Tasks(void)
{
    /* ---- 蓝牙波形回传 ---- */
    if (VisionPID_Enable)
        BlueSerial_Printf("[plot,%d,%d]", (int16_t)PID_X.Error0, -(int16_t)fre_x);
    else
        BlueSerial_Printf("[plot,%d,%d]", GZ_20ms, ff_adjust_global);

    /* ---- 蓝牙调参（接收手机APP滑条数据） ---- */
    if (BlueSerial_RxFlag == 1)
    {
        char *Tag = strtok(BlueSerial_RxPacket, ",");

        if (strcmp(Tag, "slider") == 0)
        {
            char *Name = strtok(NULL, ",");
            char *Value = strtok(NULL, ",");

            /* 电机速度环PID */
            if (strcmp(Name, "MKp") == 0) { Motor_Kp = atof(Value); }
            else if (strcmp(Name, "MKi") == 0) { Motor_Ki = atof(Value); }
            else if (strcmp(Name, "MKd") == 0) { Motor_Kd = atof(Value); }
            /* 循迹位置环PD */
            else if (strcmp(Name, "TKp") == 0) { Track_Kp = atof(Value); }
            else if (strcmp(Name, "TKd") == 0) { Track_Kd = atof(Value); }
            /* 拐弯参数 */
            else if (strcmp(Name, "TdT") == 0) { TurnDecelTime = atoi(Value); }
            else if (strcmp(Name, "TdP") == 0) { TurnPower = atoi(Value); }
            else if (strcmp(Name, "TdS") == 0) { DecelSpeed = atoi(Value); }
            else if (strcmp(Name, "BSp") == 0) { BaseSpeed = atoi(Value); }
            /* 云台X轴PID */
            else if (strcmp(Name, "SKp") == 0) { PID_X.Kp = atof(Value); }
            else if (strcmp(Name, "SKi") == 0) { PID_X.Ki = atof(Value); }
            else if (strcmp(Name, "SKd") == 0) { PID_X.Kd = atof(Value); }
            else if (strcmp(Name, "SAm") == 0) { PID_X.OutMax = atof(Value); PID_X.OutMin = -atof(Value); }
            /* 云台Y轴PID */
            else if (strcmp(Name, "YKp") == 0) { PID_Y.Kp = atof(Value); }
            else if (strcmp(Name, "YKi") == 0) { PID_Y.Ki = atof(Value); }
            else if (strcmp(Name, "YKd") == 0) { PID_Y.Kd = atof(Value); }
            else if (strcmp(Name, "YAm") == 0) { PID_Y.OutMax = atof(Value); PID_Y.OutMin = -atof(Value); }
            /* 陀螺仪前馈增益 */
            else if (strcmp(Name, "Kff") == 0) { K_ff = atof(Value); }
            /* 云台搜索速度 */
            else if (strcmp(Name, "SSx") == 0) { Search_Speed_X = (uint16_t)atoi(Value); }
            else if (strcmp(Name, "SSy") == 0) { Search_Speed_Y = (uint16_t)atoi(Value); }
        }
        BlueSerial_RxFlag = 0;
    }
}


/* ==================== 云台控制任务（参考国奖版风格：前馈+PID融合输出） ====================
 * 在TIM6中断中每5ms执行一次，流程：
 *   ① 读陀螺仪 → 前馈计算
 *   ② 视觉PID使能 → PID+前馈融合控制
 *   ③ 搜索模式 → 自动扫描
 *   ④ 云台关闭 → 停电机
 *
 * 融合方式（参考国奖版 Stepper_SetState(2, mpu6050_output + Stepper2_PIDControl())）：
 *   x_speed = -(int16_t)PID_X.Out + ff
 *             ↑ PID锁靶        ↑ 前馈补偿转弯
 *   两者在速度域直接相加，前馈承担主力，PID负责微调
 */
void Gimbal_Control(void)
{
    int16_t gz;
    int16_t ff = 0;
    int16_t x_speed;
    uint16_t xx, yy;

    /* ========== 第1步：读取最新陀螺仪数据 → 前馈计算 ==========
     * 不直接调用 MPU6050_GetData（I2C会阻塞ISR），
     * 而是使用主循环5ms定时更新的 gz_latest
     */
    gz = gz_latest;

    if (gz > GYRO_DEADBAND || gz < -GYRO_DEADBAND)
    {
        if (gz > GYRO_CLAMP) gz = GYRO_CLAMP;
        if (gz < -GYRO_CLAMP) gz = -GYRO_CLAMP;
        ff = (int16_t)(K_ff * gz);
    }
    ff_adjust_global = ff;

    /* ---- 快照视觉坐标（跨ISR/主循环） ---- */
    xx = X_X;
    yy = Y_Y;

    /* ---- 500ms超时检测 ---- */
    if (System_Tick_Count - X_Data_Tick > VISION_DATA_TIMEOUT)
    {
        X_X = 0;  Y_Y = 0;
        xx = 0;   yy = 0;
    }

    /* ========== 第2步：视觉PID使能 → PID+前馈融合控制 ========== */
    if (VisionPID_Enable)
    {
        if (xx != 0 && yy != 0 && yy > 0 && yy < CAM_H && xx > 0 && xx < CAM_W)
        {
            X_Data_Tick = System_Tick_Count;

            /* 卡尔曼滤波平滑坐标跳变 */
            float filtered_x = Kalman_Update(&kalman_x, (float)xx, 5.0f);
            float filtered_y = Kalman_Update(&kalman_y, (float)yy, 5.0f);

            /* === Y轴（左右航向）：纯PID控制 === */
            PID_Y.Target = TARGET_X;
            PID_Y.Actual = filtered_x;
            PID_Update(&PID_Y);
            fre_y = -(int16_t)PID_Y.Out;

            if (fre_y > 0) StepMotor_SetDir(MOTOR1, CW);
            else           StepMotor_SetDir(MOTOR1, CCW);
            Err_y = (uint16_t)fabs(PID_Y.Error0);

            if (Err_y < 6)
            {
                PID_Y.ErrorInt = 0;
                TIM_Cmd(TIM2, DISABLE);
                StepMotor_Enable(MOTOR1);
            }
            else
            {
                StepMotor_Enable(MOTOR1);
                TIM_Cmd(TIM2, ENABLE);
                StepMotor_SetFrequency_M1((uint16_t)abs(fre_y));
            }

            /* === X轴（上下俯仰）：PID + 前馈融合 ===
             * x_speed = -(int16_t)PID_X.Out + ff_adjust
             */
            PID_X.Target = TARGET_Y;
            PID_X.Actual = filtered_y;
            PID_Update(&PID_X);

            x_speed = -(int16_t)PID_X.Out + ff;

            if (x_speed > 0) StepMotor_SetDir(MOTOR2, CW);
            else              StepMotor_SetDir(MOTOR2, CCW);
            Err_x = (uint16_t)fabs(PID_X.Error0);

            if (Err_x < 6)
            {
                PID_X.ErrorInt = 0;
                TIM_Cmd(TIM8, DISABLE);
                StepMotor_Enable(MOTOR2);
            }
            else
            {
                StepMotor_Enable(MOTOR2);
                TIM_Cmd(TIM8, ENABLE);
                StepMotor_SetFrequency_M2((uint16_t)abs(x_speed));
            }
            fre_x = x_speed;
        }
        else
        {
            /* 视觉丢失 → X轴纯前馈稳像，Y轴停止 */
            StepMotor_Enable(MOTOR1);
            StepMotor_Enable(MOTOR2);

            if (ff != 0)
            {
                if (ff > 0) StepMotor_SetDir(MOTOR2, CW);
                else        StepMotor_SetDir(MOTOR2, CCW);
                TIM_Cmd(TIM8, ENABLE);
                StepMotor_SetFrequency_M2((uint16_t)abs(ff));
                fre_x = ff;
            }
            else
            {
                TIM_Cmd(TIM8, DISABLE);
                fre_x = 0;
            }
            TIM_Cmd(TIM2, DISABLE);
        }

        data_received = 0;
        Data_Valid_Flag = 0;
    }
    /* ========== 第3步：搜索模式（无靶标时自动扫描） ========== */
    else if (Search_Mode)
    {
        if (xx != 0 && yy != 0)
        {
            VisionPID_Enable = 1;
            Search_Mode = 0;
            PID_Reset(&PID_X);
            PID_Reset(&PID_Y);
            X_Data_Tick = System_Tick_Count;
        }
        else
        {
            StepMotor_Enable(MOTOR1);
            StepMotor_Enable(MOTOR2);

            StepMotor_SetDir(MOTOR2, CW);
            TIM_Cmd(TIM8, ENABLE);
            StepMotor_SetFrequency_M2(Search_Speed_X);

            static uint8_t search_y_cw = 0;
            if (System_Tick_Count - Search_Y_Tick >= 800)
            {
                Search_Y_Tick = System_Tick_Count;
                search_y_cw = !search_y_cw;
            }
            StepMotor_SetDir(MOTOR1, search_y_cw ? CW : CCW);
            TIM_Cmd(TIM2, ENABLE);
            StepMotor_SetFrequency_M1(Search_Speed_Y);
        }
    }
    /* ========== 第4步：云台关闭 → 停所有电机 ========== */
    else
    {
        TIM_Cmd(TIM8, DISABLE);
        TIM_Cmd(TIM2, DISABLE);
        StepMotor_Disable(MOTOR1);
        StepMotor_Disable(MOTOR2);
    }
}


/* ===================== 系统心跳计数器 ===================== */
uint32_t System_Tick_Count = 0;      // 系统毫秒计数器（由TIM6中断每1ms递增）

/**
  * @brief  TIM6更新中断服务函数（1ms中断周期）
  * @note   STM32F103的TIM6是基本定时器，中断入口固定为TIM6_DAC_IRQHandler，
  *         但MDK标准外设库中使用TIM6_IRQHandler名称，需确保启动文件匹配
  * 
  * @details 定时任务调度（所有任务基于1ms嘀嗒累加）：
  * 
  *          任务1（每1ms）：
  *            - System_Tick_Count++（系统时钟源）
  *            - Key_Tick()（按键10ms消抖扫描）
  *            - Gray_SoftStart_Tick()（循迹软启动步进计时）
  *            - gimbal_count++（5ms云台任务计数器）
  * 
  *          任务2（每5ms）：
  *            - Gimbal_Control()（云台控制：陀螺仪前馈+视觉PID融合）
  *            注：不受RunFlag影响，视觉PID和搜索模式下均有效
  * 
  *          任务3（每50ms）：
  *            - Encoder_CalcSpeed()（编码器5点平均测速）
  *            - Motor_Speed_PID_Update()（速度环PID计算→PWM输出）
  *            注：RunFlag=0时强制PWM=0停止电机
  * 
  *          任务4（每1000ms）：
  *            - run_time++（运行秒数累计）
  *            - 每19秒计为1圈，累计达target_laps时自动停车
  * 
  *          特殊处理：
  *            - 上升沿检测：running从0→1时重置圈数计数器
  *            - reset_laps标志：按键启动时触发圈数复位
  */
void TIM6_IRQHandler(void)
{
    static uint16_t speed_count = 0;
    static uint16_t secondCnt = 0;
    static uint16_t gimbal_count = 0;
    static uint8_t current_laps = 0;
    static uint8_t last_running = 0;

    extern uint8_t running;
    extern uint32_t run_time;
    extern uint8_t target_laps;
    extern int16_t PWML, PWMR;
    extern uint8_t RunFlag;
    extern uint8_t reset_laps;

    if (TIM_GetITStatus(TIM6, TIM_IT_Update) == SET)
    {
        Key_Tick();
        Gray_SoftStart_Tick();
        speed_count++;
        secondCnt++;
        gimbal_count++;

        System_Tick_Count++;

        if (running == 1 && last_running == 0)
            current_laps = 0;
        last_running = running;

        if (reset_laps)
        {
            reset_laps = 0;
            current_laps = 0;
        }

        /* 5ms云台控制任务 */
        if (gimbal_count >= 5)
        {
            gimbal_count = 0;
            Gimbal_Control();
        }

        /* 50ms内环任务 */
        if (speed_count >= 50)
        {
            speed_count = 0;
            Encoder_CalcSpeed();
            if (RunFlag)
                Motor_Speed_PID_Update();
            else
            {
                Motor_SetPWM(1, 0);
                Motor_SetPWM(2, 0);
            }
        }

        /* 1000ms圈数检测 */
        if (secondCnt >= 1000)
        {
            secondCnt = 0;
            if (running)
            {
                run_time++;
                if (run_time % 19 == 0)
                {
                    current_laps++;
                    if (current_laps >= target_laps && target_laps > 0)
                    {
                        RunFlag = 0;
                        running = 0;
                        PWML = 0;
                        PWMR = 0;
                        Motor_SetTargetSpeed(0, 0);
                    }
                }
            }
        }

        TIM_ClearITPendingBit(TIM6, TIM_IT_Update);
    }
}