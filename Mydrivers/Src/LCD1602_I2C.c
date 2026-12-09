#include "LCD1602_I2C.h"

/* Ghi 1 nibble (4 bit) len LCD, co xung EN */
static void LCD1602_WriteNibble(LCD1602_t *lcd, uint8_t nibble, uint8_t rs)
{
    uint8_t data = (uint8_t)(nibble & 0xF0) | (rs ? LCD1602_PIN_RS : 0) | lcd->backlight;
    uint8_t buf[2];

    buf[0] = data | LCD1602_PIN_EN;   // EN = 1
    buf[1] = data;                    // EN = 0 (chot du lieu)
    HAL_I2C_Master_Transmit(lcd->hi2c, lcd->addr, buf, 2, LCD1602_TIMEOUT_MS);
}

/* Ghi 1 byte (2 nibble) */
static void LCD1602_WriteByte(LCD1602_t *lcd, uint8_t data, uint8_t rs)
{
    LCD1602_WriteNibble(lcd, data & 0xF0, rs);          // nibble cao
    LCD1602_WriteNibble(lcd, (uint8_t)(data << 4) & 0xF0, rs);  // nibble thap
}

static void LCD1602_WriteCmd(LCD1602_t *lcd, uint8_t cmd)
{
    LCD1602_WriteByte(lcd, cmd, 0);
}

static void LCD1602_WriteData(LCD1602_t *lcd, uint8_t data)
{
    LCD1602_WriteByte(lcd, data, 1);
}

HAL_StatusTypeDef LCD1602_Init(LCD1602_t *lcd, I2C_HandleTypeDef *hi2c, uint8_t addr)
{
    if (lcd == NULL || hi2c == NULL) return HAL_ERROR;

    lcd->hi2c = hi2c;
    lcd->addr = addr;
    lcd->backlight = LCD1602_PIN_BL;   // bat den nen

    HAL_Delay(50);   // cho LCD on dinh sau khi cap nguon

    // Khoi tao che do 4-bit (trinh tu chuan HD44780)
    LCD1602_WriteNibble(lcd, 0x30, 0);
    HAL_Delay(5);
    LCD1602_WriteNibble(lcd, 0x30, 0);
    HAL_Delay(1);
    LCD1602_WriteNibble(lcd, 0x30, 0);
    HAL_Delay(1);
    LCD1602_WriteNibble(lcd, 0x20, 0);   // chuyen sang che do 4-bit
    HAL_Delay(1);

    LCD1602_WriteCmd(lcd, 0x28);   // 4-bit, 2 dong, font 5x8
    LCD1602_WriteCmd(lcd, 0x08);   // tat display
    LCD1602_WriteCmd(lcd, 0x01);   // xoa man hinh
    HAL_Delay(2);
    LCD1602_WriteCmd(lcd, 0x06);   // che do tang dia chi, con tro sang phai
    LCD1602_WriteCmd(lcd, 0x0C);   // bat display, tat con tro, tat nhap nhay

    return HAL_OK;
}

void LCD1602_Clear(LCD1602_t *lcd)
{
    LCD1602_WriteCmd(lcd, 0x01);
    HAL_Delay(2);
}

void LCD1602_Home(LCD1602_t *lcd)
{
    LCD1602_WriteCmd(lcd, 0x02);
    HAL_Delay(2);
}

void LCD1602_SetCursor(LCD1602_t *lcd, uint8_t row, uint8_t col)
{
    uint8_t addr;
    if (row == 0)
        addr = (uint8_t)(0x00 + col);   // dong 1
    else
        addr = (uint8_t)(0x40 + col);   // dong 2

    LCD1602_WriteCmd(lcd, (uint8_t)(0x80 | addr));
}

void LCD1602_Backlight(LCD1602_t *lcd, uint8_t on)
{
    lcd->backlight = on ? LCD1602_PIN_BL : 0;
    {
        uint8_t data = lcd->backlight;
        HAL_I2C_Master_Transmit(lcd->hi2c, lcd->addr, &data, 1, LCD1602_TIMEOUT_MS);
    }
}

void LCD1602_PrintChar(LCD1602_t *lcd, char c)
{
    LCD1602_WriteData(lcd, (uint8_t)c);
}

void LCD1602_PrintStr(LCD1602_t *lcd, const char *str)
{
    while (*str != '\0')
    {
        LCD1602_WriteData(lcd, (uint8_t)(*str));
        str++;
    }
}

/* In so nguyen (khong dung printf de tiet kiem flash) */
void LCD1602_PrintInt(LCD1602_t *lcd, int32_t num)
{
    char buf[12];
    uint8_t len;
    uint32_t n;

    if (num < 0)
    {
        LCD1602_WriteData(lcd, '-');
        n = (uint32_t)(-(int64_t)num);
    }
    else
    {
        n = (uint32_t)num;
    }

    len = 0;
    do
    {
        buf[len++] = (char)('0' + (n % 10));
        n /= 10;
    } while (n > 0);

    while (len > 0)
    {
        LCD1602_WriteData(lcd, buf[--len]);
    }
}

/* In so thuc voi so chu so thap phan cho truoc (khong dung printf) */
void LCD1602_PrintFloat(LCD1602_t *lcd, float num, uint8_t decimals)
{
    int32_t int_part;
    float frac;
    uint32_t scale;
    uint32_t f;
    uint8_t i;
    char buf[8];
    uint8_t len;

    if (num < 0.0f)
    {
        LCD1602_WriteData(lcd, '-');
        num = -num;
    }

    int_part = (int32_t)num;
    LCD1602_PrintInt(lcd, int_part);

    if (decimals == 0) return;

    LCD1602_WriteData(lcd, '.');

    frac = num - (float)int_part;
    scale = 1;
    for (i = 0; i < decimals; i++) scale *= 10;

    f = (uint32_t)(frac * (float)scale + 0.5f);
    if (f >= scale) f = scale - 1;   // chong lam tron tran (0.999 -> 0.99)

    len = 0;
    do
    {
        buf[len++] = (char)('0' + (f % 10));
        f /= 10;
    } while (f > 0);

    while (len < decimals)
    {
        buf[len++] = '0';
    }

    while (len > 0)
    {
        LCD1602_WriteData(lcd, buf[--len]);
    }
}
