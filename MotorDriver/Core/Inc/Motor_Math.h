/*
 * Motor_Math.h
 *
 *  Created on: 29 de dez. de 2026
 *      Author: udavi
 */

#ifndef INC_MOTOR_MATH_H_
#define INC_MOTOR_MATH_H_

#include "arm_math.h"

#define TWOPI 6.2831853f
#define SQRT3 1.73205f

typedef struct {

	float g1; // Ganho no e[k]
	float g2; // Ganho no e[k-1]
	float out_min;
	float out_max;
	volatile float error_prev; // Erro da iteração anterior
	volatile float out; // Saída
	volatile float out_prev; // Saída anterior

} PI_Controller;

//Funções curtas para tempo real

static inline float MotorMath_Clamp(float val, float max, float min){
	if(val>max) return max;
	if(val<min) return min;
	return val;
}

static inline float PI_Update(PI_Controller* pi, float error){
	float out = pi->out_prev + error*pi->g1 - pi->error_prev*pi->g2;
	out = MotorMath_Clamp(out, pi->out_max, pi->out_min);
	pi->error_prev = error;
	pi->out_prev = out;
	return out;
}

static inline void PI_Reset(PI_Controller* pi){
	pi->error_prev=0;
	pi->out_prev=0;
}


// Funções declaradas no .c
void PI_Init(PI_Controller* pi, float g1, float g2, float out_min, float out_max);
void Vector_Limit(float* vd, float* vq, float vmax);
void SVPWM(float Va, float Vb, float Vc, float Vbus ,float dutyCycles[]);


#endif /* INC_MOTOR_MATH_H_ */
