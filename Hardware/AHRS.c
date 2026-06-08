#include "stm32f10x.h"
#include "AHRS.h"
#include <math.h>

#define PI  3.14159265f
#define RAD_TO_DEG  57.29578f

static float Yaw, Pitch, Roll;

/* ������Ӳ��ƫ���������У׼ֵ�� */
static float Mag_OffsetX = 0.0f;
static float Mag_OffsetY = 0.0f;
static float Mag_OffsetZ = 0.0f;

/* ������У׼��������¼���������Сֵ������ƫ���������ֶ���ת360�Ȳɼ����������� */
void AHRS_CalibrateMag(int16_t MagX, int16_t MagY, int16_t MagZ)
{
    static int16_t MagX_Min = 32767, MagX_Max = -32768;
    static int16_t MagY_Min = 32767, MagY_Max = -32768;
    static int16_t MagZ_Min = 32767, MagZ_Max = -32768;
    static uint8_t Calib_Count = 0;

    if (MagX < MagX_Min) MagX_Min = MagX;
    if (MagX > MagX_Max) MagX_Max = MagX;
    if (MagY < MagY_Min) MagY_Min = MagY;
    if (MagY > MagY_Max) MagY_Max = MagY;
    if (MagZ < MagZ_Min) MagZ_Min = MagZ;
    if (MagZ > MagZ_Max) MagZ_Max = MagZ;

    Calib_Count++;

    /* ÿ�ɼ�100�θ���һ��ƫ������Ӳ�������� */
    if (Calib_Count >= 100)
    {
        Mag_OffsetX = (float)(MagX_Max + MagX_Min) / 2.0f;
        Mag_OffsetY = (float)(MagY_Max + MagY_Min) / 2.0f;
        Mag_OffsetZ = (float)(MagZ_Max + MagZ_Min) / 2.0f;
        Calib_Count = 0;
        MagX_Min = MagZ_Min = MagY_Min = 32767;
        MagX_Max = MagY_Max = MagZ_Max = -32768;
    }
}

/* �ֶ����ô�����ƫ���������ڱ���У׼�����ֱ�Ӽ��أ� */
void AHRS_SetMagOffset(float OffsetX, float OffsetY, float OffsetZ)
{
    Mag_OffsetX = OffsetX;
    Mag_OffsetY = OffsetY;
    Mag_OffsetZ = OffsetZ;
}

/* ��ȡ��ǰ������ƫ���������ڱ���У׼����� */
void AHRS_GetMagOffset(float *OffsetX, float *OffsetY, float *OffsetZ)
{
    if (OffsetX) *OffsetX = Mag_OffsetX;
    if (OffsetY) *OffsetY = Mag_OffsetY;
    if (OffsetZ) *OffsetZ = Mag_OffsetZ;
}

/**
 * @brief   AHRS��̬�������
 * @details ���ü��ٶȼƼ���Roll��Pitch���ٽ�ϴ����Ƽ���Yaw
 *          ���ٶȼ����������������ţ������ƾ���ƫ�Ʋ���
 *          ������Yaw����ʹ����б�����㷨����֤��ˮƽ��̬��׼ȷ
 * @param   AccX/Y/Z: MPU6050���ٶȼ�ԭʼADCֵ
 * @param   MagX/Y/Z: HMC5883L������ԭʼADCֵ
 * @retval  ��
 */
void AHRS_Update(int16_t AccX, int16_t AccY, int16_t AccZ,
                 int16_t MagX, int16_t MagY, int16_t MagZ)
{
    float ax, ay, az;
    float mx, my, mz;
    float roll, pitch;
    float cos_roll, sin_roll, cos_pitch, sin_pitch;
    float mx_comp, my_comp;

    /* ���ٶȼ�תg����4g���̣������2048LSB/g�� */
    ax = (float)AccX / 2048.0f;
    ay = (float)AccY / 2048.0f;
    az = (float)AccZ / 2048.0f;

    /* ���ٶȼƼ���Roll��Pitch�����ȣ� */
    roll = atan2f(ay, az);
    pitch = atan2f(-ax, sqrtf(ay * ay + az * az));

    Roll = roll * RAD_TO_DEG;
    Pitch = pitch * RAD_TO_DEG;

    /* �����Ƽ�ȥӲ��ƫ�� */
    mx = (float)MagX - Mag_OffsetX;
    my = (float)MagY - Mag_OffsetY;
    mz = (float)MagZ - Mag_OffsetZ;

    cos_roll = cosf(roll);
    sin_roll = sinf(roll);
    cos_pitch = cosf(pitch);
    sin_pitch = sinf(pitch);

    /* ��б�������������ƴӻ�������ϵ��ת��ˮƽ����ϵ */
    mx_comp = mx * cos_pitch + mz * sin_pitch;
    my_comp = mx * sin_roll * sin_pitch + my * cos_roll - mz * sin_roll * cos_pitch;

    /* ͨ��atan2����Yaw��ӳ�䵽0~360�ȷ�Χ */
    Yaw = atan2f(-my_comp, mx_comp) * RAD_TO_DEG;
    if (Yaw < 0)
    {
        Yaw += 360.0f;
    }
}

float AHRS_GetYaw(void)
{
    return Yaw;
}

float AHRS_GetPitch(void)
{
    return Pitch;
}

float AHRS_GetRoll(void)
{
    return Roll;
}

/* ==================== Yaw�������㣨����ѭ������ԽǶȿ��ƣ� ==================== */

static float last_yaw = -1.0f;
static uint8_t yaw_initialized = 0;

/**
  * @brief   ��ȡYaw������ϴβ����ı仯����������
  * @details ����360�ȹ�������䣬�����ΧΪ-180~+180��
  *          С�Ƕȶ���ʱ����0������0.2�ȣ�����ֹ��ֹʱƯ��
  * @param   ��
  * @retval  Yaw�仯������ֵΪ˳ʱ����ת����ֵΪ��ʱ����ת
  */
float AHRS_GetYawDelta(void)
{
    float delta;

    if(!yaw_initialized)
    {
        last_yaw = Yaw;
        yaw_initialized = 1;
        return 0.0f;
    }

    delta = Yaw - last_yaw;

    /* ����360�ȹ���㣨��359�ȵ�1�ȣ���ֵΪ+2�ȣ� */
    if(delta > 180.0f)  delta -= 360.0f;
    if(delta < -180.0f) delta += 360.0f;

    /* С�Ƕ��������仯С��0.2����Ϊ��ֹ������0 */
    if(fabs(delta) < 0.2f) delta = 0.0f;

    last_yaw = Yaw;
    return delta;
}
