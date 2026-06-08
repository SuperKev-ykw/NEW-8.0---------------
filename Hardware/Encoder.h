#ifndef __ENCODER_H
#define __ENCODER_H

#include "stm32f10x.h"

#define ENCODER_LEFT     1
#define ENCODER_RIGHT    2

#define SPEED_FILTER_BUF 5

typedef struct {
    int16_t speed_raw;
    int16_t speed_filtered;
    int16_t speed_buf[SPEED_FILTER_BUF];
    uint8_t buf_idx;
} Encoder_Speed_t;

void Encoder_Init(void);
int16_t Encoder_Get(uint8_t n);
int16_t Encoder_GetCurrent(uint8_t n);
void Encoder_Clear(uint8_t n);

int16_t Encode_GetPos_Left(void);
int16_t Encode_GetPos_Right(void);
void Encode_Clear(void);

void Encoder_CalcSpeed(void);
int16_t Encoder_GetSpeed(uint8_t n);

extern Encoder_Speed_t enc_speed_left;
extern Encoder_Speed_t enc_speed_right;

#endif
