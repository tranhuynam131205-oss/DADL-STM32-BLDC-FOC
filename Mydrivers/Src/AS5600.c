#include "AS5600.h"

static AS5600_Status_t AS5600_Diagnostics(AS5600_t *dev){
	if (dev == NULL || dev->hi2c_x == NULL) return AS5600_ERR_I2C_DISCONNECT;
	HAL_StatusTypeDef status;
  uint8_t check_reg = 0;
	status = HAL_I2C_Mem_Read(dev->hi2c_x, ADD_AS5600, ADD_STATUS, I2C_MEMADD_SIZE_8BIT, &check_reg, 1, AS5600_I2C_TIMEOUT_MS);
	
	if (status != HAL_OK){ 																	
																													dev->status = AS5600_ERR_I2C_DISCONNECT;
																													return dev->status;
	}
	
	if ((check_reg & 0x20) != AS5600_STATUS_MD_MASK){
																													dev->status = AS5600_ERR_MAGNET_LOST;
																													return dev->status;
	}else if((check_reg & 0x10) == AS5600_STATUS_ML_MASK){
																													dev->status = AS5600_ERR_MAGNET_TOO_FAR;
																													return dev->status;
	}else if((check_reg & 0x08) == AS5600_STATUS_MH_MASK){
																													dev->status = AS5600_ERR_MAGNET_TOO_CLOSE;
																													return dev->status;
	}
																													dev->status = AS5600_OK;
																													return dev->status;
}

AS5600_Status_t AS5600_Init(AS5600_t *dev, I2C_HandleTypeDef *hi2c, float zero_offset){
	if (dev == NULL || hi2c == NULL) return AS5600_ERR_I2C_DISCONNECT;
	dev->hi2c_x = hi2c;
	dev->zero_offset = zero_offset;
	HAL_StatusTypeDef Is_address_ok;
	uint8_t check=0;
	uint8_t mData[2]; 
	Is_address_ok = HAL_I2C_Mem_Read(dev->hi2c_x, ADD_AS5600, ADD_STATUS, I2C_MEMADD_SIZE_8BIT, &check, 1, AS5600_I2C_TIMEOUT_MS);
	if((Is_address_ok == HAL_OK) && ((check & 0x20) == AS5600_STATUS_MD_MASK)){ // kiem tra xem co dung dia chi khong va co nam cham khong
		mData[0] = 0x00;  																			                  // high				Che do mac dinh 
		mData[1] = 0x00;																				 									// low				Page 19 datashet AS5600
		HAL_I2C_Mem_Write(dev->hi2c_x, ADD_AS5600, ADD_CONF, I2C_MEMADD_SIZE_8BIT, mData, 2, AS5600_I2C_TIMEOUT_MS);
		dev->status = AS5600_OK;
		return dev->status;
	}else{
		return AS5600_Diagnostics(dev);
	}
}

AS5600_Status_t AS5600_Read(AS5600_t *dev){
	if (dev == NULL || dev->hi2c_x == NULL) return AS5600_ERR_I2C_DISCONNECT;
	if (AS5600_Diagnostics(dev) != AS5600_OK) {
		dev->current_angle = 0.0f; 
		return dev->status; 
	}
	uint8_t Data[2];
	if(HAL_I2C_Mem_Read(dev->hi2c_x, ADD_AS5600, ADD_RAW_ANGLE,I2C_MEMADD_SIZE_8BIT, Data, 2, AS5600_I2C_TIMEOUT_MS) != HAL_OK){
		return dev->status = AS5600_ERR_I2C_DISCONNECT;
	}else{
		uint16_t angle_raw = (uint16_t)((Data[0] & 0x0F) << 8 | Data[1]);
		float temp_angle = (float)(angle_raw*AS5600_FULL_CIRCLE_DEG)/AS5600_RESOLUTION;
		temp_angle -= dev->zero_offset;
		if (temp_angle < 0.0f) {
			temp_angle += AS5600_FULL_CIRCLE_DEG;
		} else if (temp_angle >= 360.0f) {
			temp_angle -= AS5600_FULL_CIRCLE_DEG;
		}
		dev->current_angle = temp_angle;
		return dev->status = AS5600_OK;
	}
}