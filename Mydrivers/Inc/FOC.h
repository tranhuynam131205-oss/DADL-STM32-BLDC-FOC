#ifndef _FOC_
#define _FOC_

#include "DRV8313.h"
#include "AS5600.h"
#include "PID.h"
typedef enum{
	MODE_VELOCITY,
	MODE_POSITION
}Foc_pid_mode_t;



typedef struct{
	DRV8313_t svpwm;
	AS5600_t  encoder;
	
	uint8_t pole_pairs; // so cap cuc cua bldc.
	float sensor_dir;   // chieu cam bien, dien 1.0f hoac -1.0f, neu cam bien rung thi doi lai
	float theta_e; 			// goc dien.
	float theta_offset_e;
	
	// 2 cai U nay khong góng trong tai lieu Haui " https://khcn.haui.edu.vn/media/30/uffile-upload-no-title30304.pdf " dau.
	float Ud_rotor;
	float Uq_rotor;
	
	//
	Foc_pid_mode_t mode;
	float alpha; 							// He so loc thông thap LPF (tu 0.0 den 1.0). Càng nho thi tin hieu càng muot nhung tre (lag) cang nhieu.
	float dt;
	float angle_prev;         // Luu góc cu
	float velocity_filtered;	// van toc
	
	//pid vel
	float target_velocity;
	PID_t pid_vel; //Kp = 0.0002; Ki= 0.04; Kd =0;
	
	//pid pos
	float target_position;
	PID_t pid_pos;
	
}Foc_t;



void Foc_Init(Foc_t *foc, uint8_t pole_pairs, TIM_HandleTypeDef *htim, float V_bus, I2C_HandleTypeDef *hi2c, float sensor_dir, float zero_offset);

void Foc_Run(Foc_t *foc);

void Foc_OpenLoop(Foc_t *foc, float Uq_cmd, float dt, float alpha);

void Foc_Loop_PID(Foc_t *foc, Foc_pid_mode_t mode);   // mode ( MODE_VELOCITY, MODE_POSITION)

#endif
