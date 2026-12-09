#ifndef _DRV8313_
#define	_DRV8313_

#include "stm32f1xx_hal.h"
#include "math.h"

#define _round(x) ((x)>=0?(long)((x)+0.5):(long)((x)-0.5))
#define CLAMP(val, min, max) ((val) < (min) ? (min) : ((val) > (max) ? (max) : (val)))
#define IDX_CLAMP(idx) ( (idx) > 199 ? 199 : ( (idx) < 0 ? 0 : (idx) ) )
	
// utility defines
#define _2_SQRT3     1.15470053838f
#define _SQRT3       1.73205080757f
#define _1_SQRT3     0.57735026919f
#define _SQRT3_2     0.86602540378f
#define _SQRT2       1.41421356237f

#define _PI          3.14159265359f
#define _PI_2        1.57079632679f
#define _PI_3        1.04719755120f
#define _2PI         6.28318530718f
#define _3PI_2       4.71238898038f
#define _PI_6        0.52359877559f
#define _PI_12       0.26179938780f
#define _PI_180      0.01745329240f
#define _PI_4        0.78539816340f
#define _3PI_4       2.35619449020f

#define _1_OVER_2PI  0.15915494309f   

typedef struct{
	TIM_HandleTypeDef *htim_x;
	
	float Vd;
	float Vq;
	float V_bus;
	
	float Duty_A;
	float Duty_B;
	float Duty_C;
	
	uint8_t sector;
}DRV8313_t;

float _normalize_angle(float a);
float _sin(float a);
float _cos(float a);

void DRV8313_Init(DRV8313_t *svpwm, TIM_HandleTypeDef *htim, float V_bus, float Vd, float Vq);
void DRV8313_setPhaseVoltage(DRV8313_t *svpwm);

#endif
