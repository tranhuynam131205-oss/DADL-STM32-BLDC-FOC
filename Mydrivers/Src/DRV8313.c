#include "DRV8313.h"


/***************************************************************************/
// int array instead of float array
// 4x200 points per 360 deg
// 2x storage save (int 2Byte float 4 Byte )
// sin*10000
const int16_t sine_array[200] = {0,79,158,237,316,395,473,
		552,631,710,789,867,946,1024,1103,1181,1260,
		1338,1416,1494,1572,1650,1728,1806,1883,1961,
		2038,2115,2192,2269,2346,2423,2499,2575,2652,
		2728,2804,2879,2955,3030,3105,3180,3255,3329,
		3404,3478,3552,3625,3699,3772,3845,3918,3990,
		4063,4135,4206,4278,4349,4420,4491,4561,4631,
		4701,4770,4840,4909,4977,5046,5113,5181,5249,
		5316,5382,5449,5515,5580,5646,5711,5775,5839,
		5903,5967,6030,6093,6155,6217,6279,6340,6401,
		6461,6521,6581,6640,6699,6758,6815,6873,6930,
		6987,7043,7099,7154,7209,7264,7318,7371,7424,
		7477,7529,7581,7632,7683,7733,7783,7832,7881,
		7930,7977,8025,8072,8118,8164,8209,8254,8298,
		8342,8385,8428,8470,8512,8553,8594,8634,8673,
		8712,8751,8789,8826,8863,8899,8935,8970,9005,
		9039,9072,9105,9138,9169,9201,9231,9261,9291,
		9320,9348,9376,9403,9429,9455,9481,9506,9530,
		9554,9577,9599,9621,9642,9663,9683,9702,9721,
		9739,9757,9774,9790,9806,9821,9836,9850,9863,
		9876,9888,9899,9910,9920,9930,9939,9947,9955,
		9962,9969,9975,9980,9985,9989,9992,9995,9997,
		9999,10000,10000};
/***************************************************************************/
// function approximating the sine calculation by using fixed size array
// ~40us (float array)
// ~50us (int array)
// precision +-0.005
// it has to receive an angle in between 0 and 2PI
float _normalize_angle(float a) {
    int rotations = (int)(a * _1_OVER_2PI);
    a = a - (rotations * _2PI);
    if (a < 0.0f) a += _2PI;
    return a;
}	

float _sin(float a){
	a = _normalize_angle(a);
  if(a < _PI_2){
    //return sine_array[(int)(126.6873* a)];           // float array optimized
    return 0.0001*sine_array[IDX_CLAMP(_round(126.6873* a))];      // int array optimized
  }else if(a < _PI){
    //return sine_array[398 - (int)(126.6873*a)];          // float array optimized
    return 0.0001*sine_array[IDX_CLAMP(398 - _round(126.6873*a))];     // int array optimized
  }else if(a < _3PI_2){
    //return -sine_array[-398 + (int)(126.6873*a)];           // float array optimized
    return -0.0001*sine_array[IDX_CLAMP(-398 + _round(126.6873*a))];      // int array optimized
  } else {
    //return -sine_array[796 - (int)(126.6873*a)];           // float array optimized
    return -0.0001*sine_array[IDX_CLAMP(796 - _round(126.6873*a))];      // int array optimized
  }
}
/***************************************************************************/
// function approximating cosine calculation by using fixed size array
// ~55us (float array)
// ~56us (int array)
// precision +-0.005
// it has to receive an angle in between 0 and 2PI
float _cos(float a){
	a = _normalize_angle(a);
  float a_sin = a + _PI_2;
  a_sin = a_sin > _2PI ? a_sin - _2PI : a_sin;
  return _sin(a_sin);
}

static float _atan2_fast(float y, float x) {
    float abs_y = (y > 0.0f) ? y : -y;
    float angle;
    
    if (x >= 0.0f) {
        
        float r = (x - abs_y) / (x + abs_y + 1e-7f); 
        
        
        angle = 0.1963f * r * r * r - 0.9817f * r + _PI_4;
    } else {
        float r = (x + abs_y) / (abs_y - x + 1e-7f);
        angle = 0.1963f * r * r * r - 0.9817f * r + _3PI_4;
    }
    
    return (y < 0.0f) ? -angle : angle;
}

static float _sqrt_fast(float x) {
    if (x <= 1e-6f) return 0.0f; 

    float half_x = 0.5f * x;
    
    union { float f; int32_t i; } u = { .f = x }; 

    u.i = 0x5f3759df - (u.i >> 1); 

    u.f = u.f * (1.5f - (half_x * u.f * u.f)); 
    u.f = u.f * (1.5f - (half_x * u.f * u.f)); 

    return x * u.f; 
}

void DRV8313_Init(DRV8313_t *svpwm, TIM_HandleTypeDef *htim, float V_bus, float Vd, float Vq){
	
	
	svpwm->htim_x = htim;
	svpwm->sector = 0;
	svpwm->V_bus = V_bus;
	svpwm->Vd = Vd;
	svpwm->Vq = Vq;
	HAL_TIM_PWM_Start(svpwm->htim_x,TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(svpwm->htim_x,TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(svpwm->htim_x,TIM_CHANNEL_3);
}


/******************************************************************/
// thuat toan dua tren tai lieu tham khao: cua Haui " https://khcn.haui.edu.vn/media/30/uffile-upload-no-title30304.pdf "
void DRV8313_setPhaseVoltage(DRV8313_t *svpwm){
	
	if (svpwm->V_bus <= 0.001f) {
		svpwm->Duty_A = 0.0f;
		svpwm->Duty_B = 0.0f;
		svpwm->Duty_C = 0.0f;
		svpwm->htim_x->Instance->CCR1 = 0;
		svpwm->htim_x->Instance->CCR2 = 0;
		svpwm->htim_x->Instance->CCR3 = 0;
		return; // Thoat ham ngay lap tuc, khong tinh toan gi them
	}
	
	float T0, T1, T2;
	float T_pwm = 1.0f; // He so chu ki (100%)
	
	
	// 1. Tinh do lon Vref v  G c alpha
	
	float V_ref = _sqrt_fast(svpwm->Vd*svpwm->Vd + svpwm->Vq*svpwm->Vq);
	
	float V_max = svpwm->V_bus * _1_SQRT3; 
	if (V_ref > V_max) {
    V_ref = V_max; 
	}
	
	float angle_alpha = _atan2_fast(svpwm->Vq, svpwm->Vd);
	
	// Ep ve khoang [0, 2PI]
	
	if (angle_alpha < 0) {
    angle_alpha += 2.0f * _PI;  
  }
	
	// 2. Tim Sector 
	
	svpwm->sector = ((int)(angle_alpha / (_PI / 3.0f)) % 6) + 1;
	
	// 3. Tinh T0, T1, T2
	
	T1 = T_pwm*_SQRT3*(float)(V_ref/svpwm->V_bus)*_sin((svpwm->sector/3.0f)*_PI - angle_alpha);
	T2 = T_pwm*_SQRT3*(float)(V_ref/svpwm->V_bus)*_sin(angle_alpha - ((svpwm->sector-1)/3.0f)*_PI);
	
	if(T1+T2> T_pwm){
		float sum = T1+T2;
		T1 /= sum;
		T2 /= sum;
	}
	T0 = T_pwm - T1 - T2;
	
	
	switch(svpwm->sector){
		case 1:
			svpwm->Duty_A = T1 + T2 + T0*0.5f;
			svpwm->Duty_B = T2 + T0*0.5f;
			svpwm->Duty_C = T0*0.5f;
		break;
		case 2:
			svpwm->Duty_A = T1 + T0*0.5f;
			svpwm->Duty_B = T1 + T2 + T0*0.5f;
			svpwm->Duty_C = T0*0.5f;
		break;
		case 3:
			svpwm->Duty_A = T0*0.5f;
			svpwm->Duty_B = T1 + T2 + T0*0.5f;
			svpwm->Duty_C = T2 + T0*0.5f;
		break;
		case 4:
			svpwm->Duty_A = T0*0.5f;
			svpwm->Duty_B = T1 + T0*0.5f;
			svpwm->Duty_C = T1 + T2 + T0*0.5f;
		break;
		case 5:
			svpwm->Duty_A = T2 + T0*0.5f;
			svpwm->Duty_B = T0*0.5f;
			svpwm->Duty_C = T1 + T2 + T0*0.5f;
		break;
		case 6:
			svpwm->Duty_A = T1 + T2 + T0*0.5f;
			svpwm->Duty_B = T0*0.5f;
			svpwm->Duty_C = T1 + T0*0.5f;
		break;
	}
	
	uint16_t arr = svpwm->htim_x->Instance->ARR;
	
	svpwm->Duty_A = CLAMP(svpwm->Duty_A, 0.0f, 1.0f);
	svpwm->Duty_B = CLAMP(svpwm->Duty_B, 0.0f, 1.0f);
	svpwm->Duty_C = CLAMP(svpwm->Duty_C, 0.0f, 1.0f);
	
	svpwm->htim_x->Instance->CCR1 = (uint16_t)(svpwm->Duty_A * arr);
	svpwm->htim_x->Instance->CCR2 = (uint16_t)(svpwm->Duty_B * arr);
	svpwm->htim_x->Instance->CCR3 = (uint16_t)(svpwm->Duty_C * arr);
}