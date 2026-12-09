#ifndef _PID_
#define	_PID_

#include "stdint.h"

// PID_t la struct TRUNG LAP ve y nghia vat ly.
// KHONG duoc them field kieu "speed"/"angle" vao day -
// bai hoc tu loi zero_offset: 1 field dung cho 2 muc dich khac nhau se gay bug.
// setpoint/measured la THAM SO truyen vao ham, khong phai field,
// de cung 1 PID_t co the tai su dung cho ca vong toc do (do/s) va vi tri (do).
typedef struct{
	// Hang so (tuning gains) - co dinh, khong doi khi chay
	float Kp;
	float Ki;
	float Kd;
	float deadband;
	// Trang thai noi bo (internal state) - PHAI luu giua cac lan goi
	float integral;      // tong don cho I-term (Sum error*dt)
	float prev_error;    // error cua lan goi TRUOC, dung tinh D-term

	// Gioi han output (anti-windup + an toan phan cung)
	float output_min;
	float output_max;
}PID_t;

void  PID_Init(PID_t *pid, float Kp, float Ki, float Kd, float output_min, float output_max);
void  PID_Reset(PID_t *pid);

// Dung khi KHONG co van de wraparound (VD: vong toc do, error = setpoint - measured binh thuong)
float PID_Compute(PID_t *pid, float setpoint, float measured, float dt);

// Dung khi error da duoc tinh san BEN NGOAI theo cach xu ly wraparound rieng
// (VD: vong vi tri, error = Foc_AngleDiff(target, current))
float PID_ComputeWithError(PID_t *pid, float error, float dt);

#endif
