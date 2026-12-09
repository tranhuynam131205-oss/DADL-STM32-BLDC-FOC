#include "PID.h"

void PID_Init(PID_t *pid, float Kp, float Ki, float Kd, float output_min, float output_max){
	pid->Kp = Kp;
	pid->Ki = Ki;
	pid->Kd = Kd;
	pid->integral   = 0.0f;
	pid->prev_error = 0.0f;
	pid->output_min = output_min;
	pid->output_max = output_max;
	pid->deadband = 0.0f;
}


void PID_Reset(PID_t *pid){
	// Goi khi doi setpoint dot ngot hoac vua bat lai dieu khien,
	// tranh D-term "giat" do prev_error cu khong lien quan, tranh integral cu con dong lai.
	pid->integral   = 0.0f;
	pid->prev_error = 0.0f;
}

float PID_ComputeWithError(PID_t *pid, float error, float dt){
	if(dt <= 0.0f) return 0.0f; // tranh chia cho 0 hoac dt am (loi doc timer)

	// D-term: xu huong thay doi cua error (dung de "phanh", chong overshoot)
	float derivative = (error - pid->prev_error) / dt;

	// --- Anti-windup: conditional integration ---
	// Thu tinh output NEU cong them integral cua lan nay (chua ghi vao pid->integral that su)
	float integral_candidate = pid->integral + error * dt;
	float output_unclamped = pid->Kp*error + pid->Ki*integral_candidate + pid->Kd*derivative;

	if(output_unclamped > pid->output_max || output_unclamped < pid->output_min){
		// Output se bi bao hoa (saturate) -> KHONG cong them integral nua,
		// de tranh windup (integral phinh to "ngam" phia sau output da bi clamp).
		// Giu nguyen pid->integral cu.
	}else{
		pid->integral = integral_candidate;
	}

	float output = pid->Kp*error + pid->Ki*pid->integral + pid->Kd*derivative;

	// Clamp output cuoi cung (an toan phan cung: V_bus, dong toi da, gioi han toc do...)
	if(output > pid->output_max) output = pid->output_max;
	if(output < pid->output_min) output = pid->output_min;

	pid->prev_error = error; // luu lai CHO LAN GOI SAU, khong can luu error hien tai vao struct

	return output;
}

float PID_Compute(PID_t *pid, float setpoint, float measured, float dt){
	float error = setpoint - measured; // KHONG wraparound-safe, chi dung cho dai luong lien tuc (VD toc do do/s)
	if(error > -pid->deadband && error < pid->deadband) {
        error = 0.0f;
  }
	return PID_ComputeWithError(pid, error, dt);
}
