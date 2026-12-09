#include "FOC.h"

// tim zero_offset
void Foc_Align(Foc_t *foc){
    // 1. Bom dien ap thang vào truc d (Pha A) de khóa nam châm
    foc->svpwm.Vd = 4.0f; // Bom 4V (co the tang len 5V neu bldc can luc hut manh hon)
    foc->svpwm.Vq = 0.0f;
    DRV8313_setPhaseVoltage(&foc->svpwm);
    
    
    HAL_Delay(1000); 
    
    
    if(AS5600_Read(&foc->encoder) == AS5600_OK){
        
        float mech_angle_rad = foc->encoder.current_angle * (_PI / 180.0f);
        foc->theta_offset_e = mech_angle_rad * foc->sensor_dir * foc->pole_pairs;
    }else{
			foc->svpwm.Vd = 0.0f;
			foc->svpwm.Vq = 0.0f;
			DRV8313_setPhaseVoltage(&foc->svpwm);
			HAL_Delay(1000);
			return;
		}
    
   
    foc->svpwm.Vd = 0.0f;
    foc->svpwm.Vq = 0.0f;
    DRV8313_setPhaseVoltage(&foc->svpwm);
    
    HAL_Delay(500);
}

void Foc_Init(Foc_t *foc, uint8_t pole_pairs, TIM_HandleTypeDef *htim, float V_bus, I2C_HandleTypeDef *hi2c, float sensor_dir, float zero_offset){
	foc->theta_e = 0;
	foc->pole_pairs = pole_pairs;
	foc->Ud_rotor = 0;
	foc->Uq_rotor = 0;
	foc->sensor_dir = sensor_dir;
	foc->svpwm.htim_x = htim;
	foc->svpwm.V_bus  = V_bus;
	foc->encoder.hi2c_x = hi2c;
	foc->theta_offset_e = zero_offset;
	AS5600_Init(&foc->encoder, foc->encoder.hi2c_x, 0.0f);
	DRV8313_Init(&foc->svpwm, foc->svpwm.htim_x, foc->svpwm.V_bus, 0, 0);
	if(AS5600_Read(&foc->encoder) == AS5600_OK){
        foc->angle_prev = foc->encoder.current_angle;
    } else {
        foc->angle_prev = 0.0f;
    }
}

void Foc_Run(Foc_t *foc){
	
	float V_alpha = foc->Ud_rotor * _cos(foc->theta_e) - foc->Uq_rotor * _sin(foc->theta_e);
	float V_beta  = foc->Ud_rotor * _sin(foc->theta_e) + foc->Uq_rotor * _cos(foc->theta_e);
	
	foc->svpwm.Vd = V_alpha;
	foc->svpwm.Vq = V_beta;
	
	DRV8313_setPhaseVoltage(&foc->svpwm);
}

static void Foc_CalculateVelocity(Foc_t *foc, float dt, float alpha){
    foc->alpha = alpha;
    if(dt <= 0.0f) {
    foc->velocity_filtered = 0.0f;
    foc->angle_prev = foc->encoder.current_angle; // cap nhat de tranh nhay goc
    return;
	}
    
    
    float delta_angle = foc->encoder.current_angle - foc->angle_prev;
    
    
    if(delta_angle > 180.0f){
        delta_angle -= 360.0f;
    }else if(delta_angle < -180.0f){
        delta_angle += 360.0f;
    }
    
    
    foc->angle_prev = foc->encoder.current_angle;
    
    
    float raw_vel = (delta_angle * (_PI / 180.0f)) / dt;
    
    // Loc thông thap LPF (Lay raw_vel tron voi van toc da loc cu)
    foc->velocity_filtered = (foc->alpha * raw_vel) + (1.0f - foc->alpha) * foc->velocity_filtered;
}

static void Foc_CalculatePosistion(Foc_t *foc, float dt){
	float error = foc->target_position - foc->encoder.current_angle;
	if (error > 180.0f)   error -= 360.0f;
	else if (error < -180.0f) error += 360.0f;
	foc->target_velocity = PID_ComputeWithError(&foc->pid_pos, error, dt);
	if (foc->target_velocity >  4000.0f) foc->target_velocity =  4000.0f;
  if (foc->target_velocity < -4000.0f) foc->target_velocity = -4000.0f;
}

static void Foc_SpinVelocity(Foc_t *foc, float target_velocity, float dt){

		float max_voltage = 9.5f; 
    
    // Đảm bảo không vượt quá giới hạn phần cứng của V_bus
    float hardware_max = foc->svpwm.V_bus * _1_SQRT3;
    if (max_voltage > hardware_max) {
        max_voltage = hardware_max;
    }
    
    
    foc->pid_vel.output_max = max_voltage;
    foc->pid_vel.output_min = -max_voltage;

    
    foc->Ud_rotor = 0.0f;
    foc->Uq_rotor = foc->sensor_dir * PID_Compute(&foc->pid_vel, target_velocity, foc->velocity_filtered, dt);

    Foc_Run(foc);
}

void Foc_Loop_PID(Foc_t *foc, Foc_pid_mode_t mode){
	foc->mode = mode;
	if(AS5600_Read(&foc->encoder)== AS5600_OK){
		// Bước 1: Tính vận tốc trước để lấy velocity_filtered mới nhất
		Foc_CalculateVelocity(foc, foc->dt, foc->alpha);
		
		// Bước 2: Định nghĩa hệ số thời gian trễ cần bù (2.0 ms = 0.0020f)
		float t_lag = 0.0020f;
		
		// Bước 3: Tính góc điện cơ bản cộng thêm góc bù đón đầu (Phase Lead)
		float base_theta = foc->sensor_dir * foc->encoder.current_angle * foc->pole_pairs * (_PI/180.0f) - foc->theta_offset_e;
		float lead_angle = foc->sensor_dir * foc->velocity_filtered * foc->pole_pairs * t_lag;
		
		foc->theta_e = _normalize_angle(base_theta + lead_angle);
	}else{
		PID_Reset(&foc->pid_vel);
    PID_Reset(&foc->pid_pos);
		foc->svpwm.Vd = 0.0f;
		foc->svpwm.Vq = 0.0f;
		DRV8313_setPhaseVoltage(&foc->svpwm);
		return;
	}
	
	switch(foc->mode){
		case MODE_VELOCITY:
			Foc_SpinVelocity(foc, foc->target_velocity, foc->dt);
			break;
		case MODE_POSITION:
			Foc_CalculatePosistion(foc, foc->dt);
			Foc_SpinVelocity(foc, foc->target_velocity, foc->dt);
			break;
		default:
        // T?t d?ng co và reset PID
        foc->svpwm.Vd = 0.0f;
        foc->svpwm.Vq = 0.0f;
        DRV8313_setPhaseVoltage(&foc->svpwm);
        PID_Reset(&foc->pid_vel);
        PID_Reset(&foc->pid_pos);
        break;
			
	}
}

void Foc_OpenLoop(Foc_t *foc, float Uq_cmd, float dt, float alpha){
    if(AS5600_Read(&foc->encoder) == AS5600_OK){
        
        Foc_CalculateVelocity(foc, dt, alpha); 
				foc->theta_e = foc->sensor_dir * foc->encoder.current_angle * foc->pole_pairs * (_PI/180.0f) - foc->theta_offset_e;
				foc->theta_e = _normalize_angle(foc->theta_e);
        foc->Ud_rotor = 0.0f;
        foc->Uq_rotor = Uq_cmd; 

        Foc_Run(foc);
    }
}