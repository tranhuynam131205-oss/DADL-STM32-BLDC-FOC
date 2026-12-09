#ifndef _LCD1602_I2C_
#define _LCD1602_I2C_

#include "stm32f1xx_hal.h"

/* ======================================================================
 * Thu vien LCD1602 giao tiep I2C (HD44780 + PCF8574)
 * Dung cho STM32F1 HAL
 *
 * So do chan PCF8574 (module I2C LCD thong dung):
 *   P0 = RS
 *   P1 = RW  (noi GND -> luon ghi)
 *   P2 = EN
 *   P3 = Backlight
 *   P4..P7 = D4..D7 (che do 4-bit)
 * ====================================================================== */

// Dia chi I2C cua module (7-bit, da dich trai 1 bit cho HAL)
#define LCD1602_ADDR_27   ((uint8_t)(0x27 << 1))   // module thuong gap nhat
#define LCD1602_ADDR_3F   ((uint8_t)(0x3F << 1))   // mot so module khac

// Chan PCF8574
#define LCD1602_PIN_RS    ((uint8_t)(1 << 0))
#define LCD1602_PIN_EN    ((uint8_t)(1 << 2))
#define LCD1602_PIN_BL    ((uint8_t)(1 << 3))

#define LCD1602_TIMEOUT_MS   1000u

typedef struct {
    I2C_HandleTypeDef *hi2c;   // con tro toi handle I2C (vi du &hi2c2)
    uint8_t  addr;             // dia chi I2C da dich trai 1 bit
    uint8_t  backlight;        // trang thai den nen (LCD1602_PIN_BL hoac 0)
} LCD1602_t;

HAL_StatusTypeDef LCD1602_Init(LCD1602_t *lcd, I2C_HandleTypeDef *hi2c, uint8_t addr);
void LCD1602_Clear(LCD1602_t *lcd);
void LCD1602_Home(LCD1602_t *lcd);
void LCD1602_SetCursor(LCD1602_t *lcd, uint8_t row, uint8_t col);
void LCD1602_Backlight(LCD1602_t *lcd, uint8_t on);
void LCD1602_PrintChar(LCD1602_t *lcd, char c);
void LCD1602_PrintStr(LCD1602_t *lcd, const char *str);
void LCD1602_PrintInt(LCD1602_t *lcd, int32_t num);
void LCD1602_PrintFloat(LCD1602_t *lcd, float num, uint8_t decimals);

#endif
