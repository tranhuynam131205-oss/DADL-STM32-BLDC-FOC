#ifndef	_AS5600_
#define	_AS5600_

#include "stm32f1xx_hal.h"
// thong so 

#define ADD_AS5600 		(0x36<<1)
#define ADD_RAW_ANGLE	 0x0C
#define ADD_STATUS		 0x0B
#define ADD_CONF			 0x07


#define AS5600_RESOLUTION       4096.0f   // gia tri tra ve trong khoang tu 0->4096 
#define AS5600_FULL_CIRCLE_DEG  360.0f		// quay full 360 do tu 0 ->360
#define AS5600_I2C_TIMEOUT_MS   10

#define AS5600_STATUS_MD_MASK   0x20u   
#define AS5600_STATUS_ML_MASK   0x10u   
#define AS5600_STATUS_MH_MASK   0x08u

typedef enum{
		AS5600_OK = 0,                 // 0: He thong hoan hao, nam cham dat dung cho
    AS5600_ERR_I2C_DISCONNECT,     // 1: Dut day SDA/SCL, hoac chip chua co dien
    AS5600_ERR_MAGNET_LOST,        // 2: Khong thay nam cham (Bit MD = 0)( Page 18 datasheet AS5600)
    AS5600_ERR_MAGNET_TOO_FAR,     // 3: Nam cham qua xa, tu truong yeu (Bit ML = 1)
    AS5600_ERR_MAGNET_TOO_CLOSE    // 4: Nam cham qua gan IC, tu truong manh (Bit MH = 1)
}AS5600_Status_t;

typedef struct{
	I2C_HandleTypeDef *hi2c_x;
	float current_angle;
	float zero_offset;
	AS5600_Status_t status;
}AS5600_t;

AS5600_Status_t AS5600_Init(AS5600_t *dev, I2C_HandleTypeDef *hi2c, float zero_offset);
AS5600_Status_t AS5600_Read(AS5600_t *dev);
//static AS5600_Status_t AS5600_Diagnostics(AS5600_t *dev);

#endif
