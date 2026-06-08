#ifndef __PID_H
#define __PID_H

typedef struct {
	float Target;
	float Actual;
	float Out;

	float Kp;
	float Ki;
	float Kd;

	float Error0;
	float Error1;
	float Error2;
	float ErrorInt;

	float OutMax;
	float OutMin;
} PID_t;

typedef struct {
	float x;
	float v;
	float p;
	float q;
	float r;
	float last_t;
} Kalman_t;

typedef struct {
	float Kp;
	float Ki;
	float Kd;

	float error;
	float last_error;
	float last_error2;

	float angle;
	float angle_min;
	float angle_max;
} Servo2D_t;

void PID_Init(PID_t *p);
void PID_Reset(PID_t *p);
void PID_Update(PID_t *p);

extern PID_t PID_X;
extern PID_t PID_Y;

extern Servo2D_t servo_x;

extern Kalman_t kalman_x;
extern Kalman_t kalman_y;

void PID_X_Control(float true_S, float tar_S);
void PID_Y_Control(float true_S, float tar_S);

void Kalman_Init(Kalman_t *k, float q, float r);
float Kalman_Update(Kalman_t *k, float measurement, float dt);

extern volatile int16_t ff_adjust_global;
extern volatile int16_t fre_x;
extern volatile int16_t fre_y;
extern volatile uint16_t Err_x;
extern volatile uint16_t Err_y;

#endif