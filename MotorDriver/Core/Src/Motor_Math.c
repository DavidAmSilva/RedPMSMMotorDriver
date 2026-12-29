/*
 * Motor_Math.c
 *
 *  Created on: 29 de dez. de 2026
 *      Author: udavi
 */

#include "Motor_Math.h"

void PI_Init(PI_Controller* pi, float g1, float g2, float out_min, float out_max){
	pi->g1 = g1;
	pi->g2 = g2;
	pi->out_min = out_min;
	pi->out_max = out_max;
	pi->error_prev = 0;
	pi->out_prev = 0;
}

void Vector_Limit(float* vd, float* vq, float vmax){
	float vout_q = (*vd)*(*vd) + (*vq)*(*vq);
	float vmax_q = vmax*vmax;
	if(vout_q > vmax_q){
		float vout = sqrtf(vout_q);
		float scale = vmax/vout;
		*vd = (*vd) * scale;
		*vq = (*vq) * scale;
	}
}

void SVPWM(float Va, float Vb, float Vc, float Vmax ,float dutyCycles[]){
	Va=(Va/Vmax);
	Vb=(Vb/Vmax);
	Vc=(Vc/Vmax);
	float Vbiggest = Va;
	if(Vb> Vbiggest) Vbiggest = Vb;
	if(Vc>Vbiggest) Vbiggest = Vc;

	float Vmin = Va;
	if(Vb< Vmin) Vmin = Vb;
	if(Vc< Vmin) Vmin = Vc;

	float V_offset = -0.5f*(Vbiggest + Vmin);

	float va_mod = 1.1547*(Va + V_offset);
	float vb_mod = 1.1547*(Vb + V_offset);
	float vc_mod = 1.1547*(Vc + V_offset);


	dutyCycles[0] = 0.5f*(va_mod+1);
	dutyCycles[1] = 0.5f*(vb_mod+1);
	dutyCycles[2] = 0.5f*(vc_mod+1);

}
