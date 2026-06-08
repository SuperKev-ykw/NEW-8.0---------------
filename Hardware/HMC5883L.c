#include "stm32f10x.h"
#include "MyI2C2.h"
#include "HMC5883L.h"
#include "MPU6050.h"
#include "MPU6050_Reg.h"

/* HMC5883L 7λI2C��ַ������1λ��Ϊ0x3C�� */
#define HMC5883L_ADDRESS	0x3C

/* HMC5883L�Ĵ�����ַ���� */
#define HMC5883L_CONFIG_A	0x00  /* ���üĴ���A������ƽ������������� */
#define HMC5883L_CONFIG_B	0x01  /* ���üĴ���B���������ã����̣� */
#define HMC5883L_MODE		0x02  /* ģʽ�Ĵ�������������/���β���/���� */
#define HMC5883L_DATA_X_MSB	0x03  /* X�����ݸ�8λ�Ĵ��� */

/**
 * @brief   дHMC5883L�Ĵ�����ͨ��I2C2��
 * @param   RegAddress: �Ĵ�����ַ
 * @param   Data: Ҫд�������
 * @retval  ��
 */
static void HMC5883L_WriteReg(uint8_t RegAddress, uint8_t Data)
{
	MyI2C2_Start();
	MyI2C2_SendByte(HMC5883L_ADDRESS);
	MyI2C2_ReceiveAck();
	MyI2C2_SendByte(RegAddress);
	MyI2C2_ReceiveAck();
	MyI2C2_SendByte(Data);
	MyI2C2_ReceiveAck();
	MyI2C2_Stop();
}

/**
 * @brief   ��HMC5883L�Ĵ�����ͨ��I2C2��
 * @param   RegAddress: �Ĵ�����ַ
 * @retval  ��ȡ��������
 */
static uint8_t HMC5883L_ReadReg(uint8_t RegAddress)
{
	uint8_t Data;

	MyI2C2_Start();
	MyI2C2_SendByte(HMC5883L_ADDRESS);
	MyI2C2_ReceiveAck();
	MyI2C2_SendByte(RegAddress);
	MyI2C2_ReceiveAck();

	MyI2C2_Start();
	MyI2C2_SendByte(HMC5883L_ADDRESS | 0x01);
	MyI2C2_ReceiveAck();
	Data = MyI2C2_ReceiveByte();
	MyI2C2_SendAck(1);
	MyI2C2_Stop();

	return Data;
}

/**
 * @brief   ��ʼ��HMC5883L������
 * @details ͨ��MPU6050��I2C����������AUX I2C������HMC5883L
 *          ���ò�����15Hz�������1.3Ga����Ӧ1090LSB/Ga������������ģʽ
 *          �����ȳ�ʼ��MPU6050��ʹ��AUX I2C��·ģʽ
 * @param   ��
 * @retval  ��
 */
void HMC5883L_Init(void)
{
	/* ����MPU6050��INT_PIN_CFG�Ĵ�����ʹ��AUX I2C��·ģʽ */
	/* 0x02 = BYFS_ENABLE������MPU6050��AUX I2Cֱ�������ⲿ������ */
	MPU6050_WriteReg(MPU6050_INT_PIN_CFG, 0x02);

	/* ���üĴ���A: 0x70 = 8��ƽ������ + 15Hz������� + �������� */
	HMC5883L_WriteReg(HMC5883L_CONFIG_A, 0x70);

	/* ���üĴ���B: 0xA0 = �������ã���Ӧ��1.3Ga���̣��ֱ���1090LSB/Ga */
	HMC5883L_WriteReg(HMC5883L_CONFIG_B, 0xA0);

	/* ģʽ�Ĵ���: 0x00 = ��������ģʽ��оƬ�����ɼ��ų����� */
	HMC5883L_WriteReg(HMC5883L_MODE, 0x00);
}

/**
 * @brief   ��ȡHMC5883L����ų�����
 * @details ������ȡX/Z/Y�����ݼĴ�����2�ֽڣ���8λ+��8λ������ϳ�16λ�з�������
 *          ע������˳��ΪX��Z��Y����X��Y��Z��
 * @param   MagX: X��ų��������ָ��
 * @param   MagY: Y��ų��������ָ��
 * @param   MagZ: Z��ų��������ָ��
 * @retval  ��
 */
void HMC5883L_GetData(int16_t *MagX, int16_t *MagY, int16_t *MagZ)
{
	uint8_t DataH, DataL;

	/* ��ȡX�����ݣ��Ĵ���0x03��8λ��0x04��8λ�� */
	DataH = HMC5883L_ReadReg(HMC5883L_DATA_X_MSB);
	DataL = HMC5883L_ReadReg(HMC5883L_DATA_X_MSB + 1);
	*MagX = (DataH << 8) | DataL;

	/* ��ȡZ�����ݣ��Ĵ���0x05��8λ��0x06��8λ�� */
	DataH = HMC5883L_ReadReg(HMC5883L_DATA_X_MSB + 2);
	DataL = HMC5883L_ReadReg(HMC5883L_DATA_X_MSB + 3);
	*MagZ = (DataH << 8) | DataL;

	/* ��ȡY�����ݣ��Ĵ���0x07��8λ��0x08��8λ�� */
	DataH = HMC5883L_ReadReg(HMC5883L_DATA_X_MSB + 4);
	DataL = HMC5883L_ReadReg(HMC5883L_DATA_X_MSB + 5);
	*MagY = (DataH << 8) | DataL;
}
