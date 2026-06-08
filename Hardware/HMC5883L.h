#ifndef __HMC5883L_H
#define __HMC5883L_H

void HMC5883L_Init(void);
void HMC5883L_GetData(int16_t *MagX, int16_t *MagY, int16_t *MagZ);

#endif
