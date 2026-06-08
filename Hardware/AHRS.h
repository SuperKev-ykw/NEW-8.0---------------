#ifndef __AHRS_H
#define __AHRS_H

void AHRS_Update(int16_t AccX, int16_t AccY, int16_t AccZ,
                 int16_t MagX, int16_t MagY, int16_t MagZ);
float AHRS_GetYaw(void);
float AHRS_GetPitch(void);
float AHRS_GetRoll(void);

/* 磁力计校准相关函数 */
void AHRS_CalibrateMag(int16_t MagX, int16_t MagY, int16_t MagZ);
void AHRS_SetMagOffset(float OffsetX, float OffsetY, float OffsetZ);
void AHRS_GetMagOffset(float *OffsetX, float *OffsetY, float *OffsetZ);

/* Yaw角增量（用于检测航向变化速度） */
float AHRS_GetYawDelta(void);

#endif
