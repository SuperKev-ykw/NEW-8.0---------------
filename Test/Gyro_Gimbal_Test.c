//#include "stm32f10x.h"
//#include "Delay.h"
//#include "OLED.h"
//#include "MPU6050.h"
//#include "HMC5883L.h"
//#include "AHRS.h"
//#include "PID.h"


// PID_t PID_X = {
// 	.Kp = 8,
// 	.Ki = 0.08,
// 	.Kd = 11,
// 	.OutMax = 800.0,
// 	.OutMin = -800.0,
// };
// PID_t PID_Y = {
// 	.Kp = 0.5,
// 	.Ki = 0.0,
// 	.Kd = 6 ,
// 	.OutMax = 300.0,
// 	.OutMin = -300.0,
// };

// uint8_t Data_Valid_Flag = 0;

//uint32_t System_Tick_Count = 0;
//int main(void)
//{
//    uint8_t ID;
//    int16_t AX, AY, AZ, GX, GY, GZ;
//    int16_t MX, MY, MZ;
//    float Yaw, Pitch, Roll;
//    float MagOffX, MagOffY, MagOffZ;
//    uint16_t i;

//    OLED_Init();

//    MPU6050_Init();
//    ID = MPU6050_GetID();
//    OLED_Printf(0, 0, OLED_8X16, "Gyro Test");
//    OLED_Printf(0, 16, OLED_6X8, "MPU6050 ID:0x%02X", ID);
//    OLED_Update();
//    Delay_ms(500);

//    if (ID != 0x68)
//    {
//        OLED_Printf(0, 32, OLED_8X16, "MPU6050 FAIL");
//        OLED_Update();
//        while (1);
//    }

//    HMC5883L_Init();
//    OLED_Printf(0, 24, OLED_8X16, "HMC5883L OK");
//    OLED_Update();
//    Delay_ms(500);

//    OLED_Clear();
//    OLED_Printf(0, 0, OLED_8X16, "Calibrating...");
//    OLED_Printf(0, 16, OLED_6X8, "Rotate car 360 deg");
//    OLED_Update();

//    for (i = 0; i < 300; i++)
//    {
//        HMC5883L_GetData(&MX, &MY, &MZ);
//        AHRS_CalibrateMag(MX, MY, MZ);
//        Delay_ms(30);
//    }

//    AHRS_GetMagOffset(&MagOffX, &MagOffY, &MagOffZ);
//    OLED_Clear();
//    OLED_Printf(0, 0, OLED_8X16, "Calib Done!");
//    OLED_Printf(0, 16, OLED_6X8, "Off:%.0f %.0f %.0f",
//                MagOffX, MagOffY, MagOffZ);
//    OLED_Update();
//    Delay_ms(1500);

//    MPU6050_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ);
//    HMC5883L_GetData(&MX, &MY, &MZ);
//    AHRS_Update(AX, AY, AZ, MX, MY, MZ);

//    OLED_Clear();

//    while (1)
//    {
//        MPU6050_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ);
//        HMC5883L_GetData(&MX, &MY, &MZ);
//        AHRS_Update(AX, AY, AZ, MX, MY, MZ);

//        Yaw   = AHRS_GetYaw();
//        Pitch = AHRS_GetPitch();
//        Roll  = AHRS_GetRoll();

//        OLED_Printf(0, 0, OLED_8X16, "Yaw  : %3d.%01d",
//                    (int)Yaw, (int)(Yaw * 10) % 10);
//        OLED_Printf(0, 16, OLED_8X16, "Pitch: %+3d.%01d",
//                    (int)Pitch, (int)(Pitch >= 0 ? Pitch : -Pitch) * 10 % 10);
//        OLED_Printf(0, 32, OLED_8X16, "Roll : %+3d.%01d",
//                    (int)Roll, (int)(Roll >= 0 ? Roll : -Roll) * 10 % 10);

//        OLED_Update();
//        Delay_ms(30);
//    }
//}
