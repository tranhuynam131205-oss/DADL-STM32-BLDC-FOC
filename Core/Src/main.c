/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "FOC.h"
#include "LCD1602_I2C.h"
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum {
    ST_OFF = 0,
    ST_START,
    ST_WARN,
    ST_MENU,
    ST_SETTING,
    ST_SETTING_EDIT,
    ST_CONFIG,
    ST_RUN,
    ST_RUN_EDIT
} AppState_t;

typedef struct {
    uint8_t  pole_pairs;
    uint16_t kv;
    uint16_t alpha;
    uint8_t  v_bus;
    uint64_t kp;
    uint64_t ki;
    uint64_t kd;
} Settings_t;

typedef struct {
    uint8_t  raw;
    uint8_t  stable;
    uint32_t last_change;
    uint32_t press_tick;
} Btn_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define Sensor_dir  1.0f

#define BTN_PORT   GPIOB
#define BTN_B1     GPIO_PIN_12
#define BTN_B2     GPIO_PIN_13
#define BTN_B3     GPIO_PIN_14
#define BTN_B4     GPIO_PIN_15

#define BTN_DEBOUNCE_MS   30u
#define HOLD_MS           3000u
#define BLINK_MS          400u
#define RAMP_RATE         50.0f

#define MENU_SETTING     0
#define MENU_CONFIG      1
#define MENU_RUN         2
#define MENU_SHUTDOWN    3

#define SET_POLEPAIRS    0
#define SET_KV           1
#define SET_ALPHA        2
#define SET_VBUS         3
#define SET_P            4
#define SET_I            5
#define SET_D            6
#define SET_OK           7

#define EDIT_POLEPAIRS   0
#define EDIT_KV          1
#define EDIT_ALPHA       2
#define EDIT_VBUS        3
#define EDIT_P           4
#define EDIT_I           5
#define EDIT_D           6
#define EDIT_VELTAR      7
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c2;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;

/* USER CODE BEGIN PV */
void Foc_Align(Foc_t *foc);
Foc_t foc;
LCD1602_t lcd;

AppState_t g_state = ST_OFF;
Settings_t g_cfg = { 0, 0, 0, 0, 20, 4000, 10 };
uint8_t    g_lcd_ok = 0;

uint8_t g_menu_cursor = 0;
uint8_t g_set_cursor  = 0;
uint8_t g_cfg_cursor  = 0;

uint8_t g_edit_kind  = 0;
uint8_t g_edit_digit = 0;

int16_t g_vel_tar      = 0;
int16_t g_vel_tar_edit = 0;
uint8_t g_motor_running = 0;

uint8_t  g_blink = 0;
uint8_t  g_last_blink = 0;
uint8_t  g_need_render = 1;
uint32_t g_start_tick = 0;
uint32_t g_warn_tick  = 0;
uint32_t g_last_run_refresh = 0;

Btn_t g_btn[4];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_I2C2_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static int8_t Btn_Process(uint8_t i, uint16_t pin)
{
    uint8_t raw = (HAL_GPIO_ReadPin(BTN_PORT, pin) == GPIO_PIN_RESET) ? 1u : 0u;
    Btn_t *b = &g_btn[i];
    uint32_t now = HAL_GetTick();

    if (raw != b->raw) {
        b->raw = raw;
        b->last_change = now;
    }

    if ((now - b->last_change) >= BTN_DEBOUNCE_MS) {
        if (raw != b->stable) {
            b->stable = raw;
            if (raw) { b->press_tick = now; return 1; }
            return -1;
        }
    }
    return 0;
}

static uint32_t Btn_HeldMs(uint8_t i)
{
    return g_btn[i].stable ? (HAL_GetTick() - g_btn[i].press_tick) : 0;
}

static void PutUInt(char *dst, uint32_t v, uint8_t width)
{
    int32_t i;
    for (i = (int32_t)width - 1; i >= 0; i--) {
        dst[i] = (char)('0' + (v % 10));
        v /= 10;
    }
}

static void PutFloat1(char *dst, float v, uint8_t maxw)
{
    int32_t ip = (int32_t)v;
    float   fr = v - (float)ip;
    if (fr < 0.0f) fr = -fr;
    int32_t frac = (int32_t)(fr * 10.0f + 0.5f);
    if (frac >= 10) { frac = 0; ip += (v < 0.0f) ? -1 : 1; }

    char tmp[16];
    uint8_t t = 0;

    if (v < 0.0f) { tmp[t++] = '-'; ip = -ip; }
    if (ip == 0) tmp[t++] = '0';
    else {
        char d[8]; uint8_t n = 0;
        uint32_t a = (uint32_t)ip;
        while (a) { d[n++] = (char)('0' + (a % 10)); a /= 10; }
        while (n) tmp[t++] = d[--n];
    }
    tmp[t++] = '.';
    tmp[t++] = (char)('0' + frac);

    for (uint8_t i = 0; i < maxw; i++) dst[i] = (i < t) ? tmp[i] : ' ';
}

static void LCD_Pad(const char *s, uint8_t width)
{
    while (*s && width) { LCD1602_PrintChar(&lcd, *s++); width--; }
    while (width--) LCD1602_PrintChar(&lcd, ' ');
}

static uint8_t LCD_FindAddr(I2C_HandleTypeDef *hi2c)
{
    uint8_t a;
    for (a = 0x20; a <= 0x27; a++)
        if (HAL_I2C_IsDeviceReady(hi2c, (uint16_t)(a << 1), 2, 20) == HAL_OK)
            return (uint8_t)(a << 1);
    for (a = 0x38; a <= 0x3F; a++)
        if (HAL_I2C_IsDeviceReady(hi2c, (uint16_t)(a << 1), 2, 20) == HAL_OK)
            return (uint8_t)(a << 1);
    return 0;
}

static const char *AS5600_StatusStr(AS5600_Status_t s)
{
    switch (s) {
        case AS5600_OK:                   return "AS_OK";
        case AS5600_ERR_I2C_DISCONNECT:   return "I2C_DISC";
        case AS5600_ERR_MAGNET_LOST:      return "MAG_LOST";
        case AS5600_ERR_MAGNET_TOO_FAR:   return "MAG_FAR";
        case AS5600_ERR_MAGNET_TOO_CLOSE: return "MAG_CLOSE";
        default:                          return "????";
    }
}

static uint8_t WindowTop(uint8_t cursor, uint8_t item_count)
{
    uint8_t top = (uint8_t)(cursor & 0xFE);
    if (top > (item_count - 2u)) top = (uint8_t)(item_count - 2u);
    return top;
}

static float Vmax_RadS(void)
{
    return (float)g_cfg.kv * (float)g_cfg.v_bus * 0.10472f;
}

static int32_t Vmax_RadS_Int(void)
{
    return (int32_t)(Vmax_RadS() + 0.5f);
}

static uint8_t Edit_NumDigits(uint8_t kind)
{
    switch (kind) {
        case EDIT_POLEPAIRS: return 2;
        case EDIT_KV:        return 4;
        case EDIT_ALPHA:     return 3;
        case EDIT_VBUS:      return 2;
        case EDIT_P:
        case EDIT_I:
        case EDIT_D:         return 10;
        case EDIT_VELTAR:    return 3;
    }
    return 2;
}

static uint64_t Edit_GetValue(uint8_t kind)
{
    switch (kind) {
        case EDIT_POLEPAIRS: return g_cfg.pole_pairs;
        case EDIT_KV:        return g_cfg.kv;
        case EDIT_ALPHA:     return g_cfg.alpha;
        case EDIT_VBUS:      return g_cfg.v_bus;
        case EDIT_P:         return g_cfg.kp;
        case EDIT_I:         return g_cfg.ki;
        case EDIT_D:         return g_cfg.kd;
        case EDIT_VELTAR:    return (uint64_t)(g_vel_tar_edit < 0 ? -g_vel_tar_edit : g_vel_tar_edit);
    }
    return 0;
}

static void Edit_SetValue(uint8_t kind, uint64_t v)
{
    switch (kind) {
        case EDIT_POLEPAIRS: g_cfg.pole_pairs = (uint8_t)v; break;
        case EDIT_KV:        g_cfg.kv = (uint16_t)v; break;
        case EDIT_ALPHA:     g_cfg.alpha = (uint16_t)v; break;
        case EDIT_VBUS:      g_cfg.v_bus = (uint8_t)v; break;
        case EDIT_P:         g_cfg.kp = v; break;
        case EDIT_I:         g_cfg.ki = v; break;
        case EDIT_D:         g_cfg.kd = v; break;
        case EDIT_VELTAR:    g_vel_tar_edit = (g_vel_tar_edit < 0) ? -(int16_t)v : (int16_t)v; break;
    }
}

static uint8_t Edit_GetDigit(uint8_t kind, uint8_t digit)
{
    uint64_t v = Edit_GetValue(kind);
    uint64_t place = 1;
    while (digit--) place *= 10;
    return (uint8_t)((v / place) % 10);
}

static void Edit_SetDigit(uint8_t kind, uint8_t digit, uint8_t d)
{
    uint64_t v = Edit_GetValue(kind);
    uint64_t place = 1;
    while (digit--) place *= 10;
    uint64_t old = ((v / place) % 10) * place;
    v = v - old + (uint64_t)d * place;
    Edit_SetValue(kind, v);
}

static uint8_t Edit_RightCol(uint8_t kind)
{
    switch (kind) {
        case EDIT_POLEPAIRS: return 15;
        case EDIT_KV:        return 9;
        case EDIT_ALPHA:     return 15;
        case EDIT_VBUS:      return 13;
        case EDIT_VELTAR:    return 15;
    }
    return 15;
}

static uint8_t Edit_Col(uint8_t kind, uint8_t digit)
{
    if (kind == EDIT_P || kind == EDIT_I || kind == EDIT_D) {
        if (digit < 5) return (uint8_t)(15 - digit);
        return (uint8_t)(14 - digit);
    }
    return (uint8_t)(Edit_RightCol(kind) - digit);
}

static void Motor_EnterRun(void)
{
    Foc_Init(&foc, g_cfg.pole_pairs, &htim2, (float)g_cfg.v_bus, &hi2c1, Sensor_dir, 0.0f);
    foc.dt = 0.0005f;
    foc.alpha = (float)g_cfg.alpha / 1000.0f;
    foc.target_velocity = 0.0f;
    PID_Init(&foc.pid_vel,
             (float)g_cfg.kp / 100000.0f,
             (float)g_cfg.ki / 100000.0f,
             (float)g_cfg.kd / 100000.0f,
             -2.0f, 2.0f);
    g_vel_tar = 0;
    g_vel_tar_edit = 0;
    g_motor_running = 0;
}

static void Motor_Start(void)
{
    HAL_TIM_Base_Stop_IT(&htim1);
    Foc_Align(&foc);
    foc.angle_prev = foc.encoder.current_angle;
    foc.velocity_filtered = 0.0f;
    foc.target_velocity = 0.0f;
    PID_Reset(&foc.pid_vel);
    PID_Reset(&foc.pid_pos);
    HAL_TIM_Base_Start_IT(&htim1);
    g_motor_running = 1;
}

static void Motor_Stop(void)
{
    g_motor_running = 0;
}

static void Motor_ExitRun(void)
{
    HAL_TIM_Base_Stop_IT(&htim1);
    foc.target_velocity = 0.0f;
    foc.svpwm.Vd = 0.0f;
    foc.svpwm.Vq = 0.0f;
    DRV8313_setPhaseVoltage(&foc.svpwm);
    g_motor_running = 0;
}

static void FormatSettingLine(uint8_t idx, char *buf)
{
    memset(buf, ' ', 16);
    switch (idx) {
        case SET_POLEPAIRS:
            memcpy(buf, "Pole_pairs:", 11);
            PutUInt(buf + 14, g_cfg.pole_pairs, 2);
            break;
        case SET_KV:
            memcpy(buf, "Kv:", 3);
            PutUInt(buf + 6, g_cfg.kv, 4);
            memcpy(buf + 10, " RPM/V", 6);
            break;
        case SET_ALPHA:
            memcpy(buf, "Alpha:", 6);
            buf[11] = '0';
            buf[12] = '.';
            buf[13] = (char)('0' + (g_cfg.alpha / 100) % 10);
            buf[14] = (char)('0' + (g_cfg.alpha / 10) % 10);
            buf[15] = (char)('0' + g_cfg.alpha % 10);
            break;
        case SET_VBUS:
            memcpy(buf, "V_bus:", 6);
            PutUInt(buf + 12, g_cfg.v_bus, 2);
            buf[15] = 'V';
            break;
        case SET_P:
            memcpy(buf, "P:", 2);
            PutUInt(buf + 5,  (uint32_t)(g_cfg.kp / 100000u), 5);
            buf[10] = '.';
            PutUInt(buf + 11, (uint32_t)(g_cfg.kp % 100000u), 5);
            break;
        case SET_I:
            memcpy(buf, "I:", 2);
            PutUInt(buf + 5,  (uint32_t)(g_cfg.ki / 100000u), 5);
            buf[10] = '.';
            PutUInt(buf + 11, (uint32_t)(g_cfg.ki % 100000u), 5);
            break;
        case SET_D:
            memcpy(buf, "D:", 2);
            PutUInt(buf + 5,  (uint32_t)(g_cfg.kd / 100000u), 5);
            buf[10] = '.';
            PutUInt(buf + 11, (uint32_t)(g_cfg.kd % 100000u), 5);
            break;
        case SET_OK:
            memcpy(buf + 14, "OK", 2);
            break;
    }
    buf[16] = '\0';
}

static void Render_Start(void)
{
    LCD1602_SetCursor(&lcd, 0, 0);
    LCD_Pad("       Start", 16);
    LCD1602_SetCursor(&lcd, 1, 0);
    LCD_Pad("", 16);
}

static void Render_Warn(void)
{
    LCD1602_SetCursor(&lcd, 0, 0);
    LCD_Pad("  Not setting!  ", 16);
    LCD1602_SetCursor(&lcd, 1, 0);
    LCD_Pad("", 16);
}

static void Render_Menu(void)
{
    const char *items[4] = {
        "    Setting_bldc",
        "   Configuration",
        "             Run",
        "       Shut down"
    };
    uint8_t top = WindowTop(g_menu_cursor, 4);

    for (uint8_t row = 0; row < 2; row++) {
        uint8_t idx = (uint8_t)(top + row);
        LCD1602_SetCursor(&lcd, row, 0);
        if (idx == g_menu_cursor) {
            if (g_blink) LCD_Pad(items[idx], 16);
            else         LCD_Pad("", 16);
        } else {
            LCD_Pad(items[idx], 16);
        }
    }
}

static void Render_Setting(void)
{
    uint8_t top = WindowTop(g_set_cursor, 8);

    for (uint8_t row = 0; row < 2; row++) {
        uint8_t idx = (uint8_t)(top + row);
        char buf[17];
        FormatSettingLine(idx, buf);
        LCD1602_SetCursor(&lcd, row, 0);
        if (idx == g_set_cursor) {
            if (g_blink) LCD_Pad(buf, 16);
            else         LCD_Pad("", 16);
        } else {
            LCD_Pad(buf, 16);
        }
    }
}

static void Render_SettingEdit(void)
{
    uint8_t top = WindowTop(g_set_cursor, 8);

    for (uint8_t row = 0; row < 2; row++) {
        uint8_t idx = (uint8_t)(top + row);
        char buf[17];
        FormatSettingLine(idx, buf);
        if (idx == g_set_cursor) {
            uint8_t col = Edit_Col(g_edit_kind, g_edit_digit);
            if (!g_blink) buf[col] = ' ';
        }
        LCD1602_SetCursor(&lcd, row, 0);
        LCD_Pad(buf, 16);
    }
}

static void Render_Config(void)
{
    uint8_t top = WindowTop(g_cfg_cursor, 7);

    for (uint8_t row = 0; row < 2; row++) {
        uint8_t idx = (uint8_t)(top + row);
        char buf[17];
        FormatSettingLine(idx, buf);
        LCD1602_SetCursor(&lcd, row, 0);
        LCD_Pad(buf, 16);
    }
}

static void BuildRunLines(char *l1, char *l2, int16_t vt)
{
    const char *st = AS5600_StatusStr(foc.encoder.status);
    uint8_t len = 0;
    uint8_t col;

    while (st[len] && len < 9) len++;

    memset(l1, ' ', 16);
    memcpy(l1, st, len);

    col = (uint8_t)(len + 1);
    if ((uint8_t)(col + 4) <= 16) {
        memcpy(l1 + col, "vel:", 4);
        PutFloat1(l1 + col + 4, foc.velocity_filtered, (uint8_t)(16 - (col + 4)));
    }

    memset(l2, ' ', 16);
    memcpy(l2, "Vmx:", 4);
    PutFloat1(l2 + 4, Vmax_RadS(), 5);
    l2[9]  = ' ';
    l2[10] = 't';
    l2[11] = ':';
    l2[12] = (vt < 0) ? '-' : '+';
    PutUInt(l2 + 13, (uint32_t)(vt < 0 ? -vt : vt), 3);
}

static void Render_Run(void)
{
    char l1[17], l2[17];
    BuildRunLines(l1, l2, g_vel_tar);
    LCD1602_SetCursor(&lcd, 0, 0);
    LCD_Pad(l1, 16);
    LCD1602_SetCursor(&lcd, 1, 0);
    LCD_Pad(l2, 16);
}

static void Render_RunEdit(void)
{
    char l1[17], l2[17];
    BuildRunLines(l1, l2, g_vel_tar_edit);

    uint8_t col = (g_edit_digit == 3) ? 12u : (uint8_t)(15u - g_edit_digit);
    if (!g_blink) l2[col] = ' ';

    LCD1602_SetCursor(&lcd, 0, 0);
    LCD_Pad(l1, 16);
    LCD1602_SetCursor(&lcd, 1, 0);
    LCD_Pad(l2, 16);
}

static void App_Loop(void)
{
    uint32_t now = HAL_GetTick();

    uint8_t blink = (uint8_t)((now / BLINK_MS) & 1u);
    if (blink != g_last_blink) {
        g_last_blink = blink;
        g_blink = blink;
        g_need_render = 1;
    }

    int8_t b1 = Btn_Process(0, BTN_B1);
    int8_t b2 = Btn_Process(1, BTN_B2);
    int8_t b3 = Btn_Process(2, BTN_B3);
    int8_t b4 = Btn_Process(3, BTN_B4);

    switch (g_state) {

    case ST_OFF:
        if (Btn_HeldMs(0) >= HOLD_MS) {
            if (g_lcd_ok) LCD1602_Backlight(&lcd, 1);
            g_state = ST_START;
            g_start_tick = now;
            g_need_render = 1;
        }
        break;

    case ST_START:
        if (now - g_start_tick >= 1000u) {
            g_state = ST_MENU;
            g_menu_cursor = MENU_SETTING;
            g_need_render = 1;
        }
        break;

    case ST_WARN:
        if (now - g_warn_tick >= 1000u) {
            g_state = ST_MENU;
            g_menu_cursor = MENU_RUN;
            g_need_render = 1;
        }
        break;

    case ST_MENU:
        if (b1 == 1) {
            switch (g_menu_cursor) {
                case MENU_SETTING:
                    g_state = ST_SETTING;
                    g_set_cursor = SET_POLEPAIRS;
                    break;
                case MENU_CONFIG:
                    g_state = ST_CONFIG;
                    g_cfg_cursor = 0;
                    break;
                case MENU_RUN:
                    if (g_cfg.pole_pairs == 0 || g_cfg.alpha == 0 || g_cfg.v_bus == 0) {
                        g_state = ST_WARN;
                        g_warn_tick = now;
                    } else {
                        Motor_EnterRun();
                        g_state = ST_RUN;
                    }
                    break;
                case MENU_SHUTDOWN:
                    if (g_lcd_ok) { LCD1602_Backlight(&lcd, 0); LCD1602_Clear(&lcd); }
                    g_state = ST_OFF;
                    break;
            }
            g_need_render = 1;
        } else if (b4 == 1) {
            g_menu_cursor = (uint8_t)((g_menu_cursor + 1) & 3);
            g_need_render = 1;
        } else if (b3 == 1) {
            g_menu_cursor = (uint8_t)((g_menu_cursor + 3) & 3);
            g_need_render = 1;
        }
        break;

    case ST_SETTING:
        if (b1 == 1) {
            if (g_set_cursor == SET_OK) {
                g_state = ST_MENU;
            } else {
                g_edit_kind = g_set_cursor;
                g_edit_digit = 0;
                g_state = ST_SETTING_EDIT;
            }
            g_need_render = 1;
        } else if (b4 == 1) {
            g_set_cursor = (uint8_t)((g_set_cursor + 1) % 8);
            g_need_render = 1;
        } else if (b3 == 1) {
            g_set_cursor = (uint8_t)((g_set_cursor + 7) % 8);
            g_need_render = 1;
        }
        break;

    case ST_SETTING_EDIT:
        if (b1 == 1) {
            g_state = ST_SETTING;
            g_need_render = 1;
        } else if (b2 == 1) {
            g_edit_digit = (uint8_t)((g_edit_digit + 1) % Edit_NumDigits(g_edit_kind));
            g_need_render = 1;
        } else if (b3 == 1) {
            Edit_SetDigit(g_edit_kind, g_edit_digit,
                          (uint8_t)((Edit_GetDigit(g_edit_kind, g_edit_digit) + 1) % 10));
            g_need_render = 1;
        } else if (b4 == 1) {
            Edit_SetDigit(g_edit_kind, g_edit_digit,
                          (uint8_t)((Edit_GetDigit(g_edit_kind, g_edit_digit) + 9) % 10));
            g_need_render = 1;
        }
        break;

    case ST_CONFIG:
        if (b1 == 1) {
            g_state = ST_MENU;
            g_need_render = 1;
        } else if (b4 == 1) {
            g_cfg_cursor = (uint8_t)((g_cfg_cursor + 1) % 7);
            g_need_render = 1;
        } else if (b3 == 1) {
            g_cfg_cursor = (uint8_t)((g_cfg_cursor + 6) % 7);
            g_need_render = 1;
        }
        break;

    case ST_RUN:
        if (Btn_HeldMs(0) >= HOLD_MS) {
            Motor_ExitRun();
            g_state = ST_MENU;
            g_menu_cursor = MENU_RUN;
            g_need_render = 1;
        }
        else if (Btn_HeldMs(1) >= HOLD_MS) {
            g_edit_kind = EDIT_VELTAR;
            g_edit_digit = 0;
            g_vel_tar_edit = g_vel_tar;
            g_state = ST_RUN_EDIT;
            g_need_render = 1;
        }
        else if (b2 == -1) {
            if (g_motor_running) Motor_Stop();
            else Motor_Start();
            g_need_render = 1;
        }
        break;

    case ST_RUN_EDIT:
        if (b1 == 1) {
            int32_t vmax = Vmax_RadS_Int();
            if (g_vel_tar_edit >  vmax) g_vel_tar_edit = (int16_t)vmax;
            if (g_vel_tar_edit < -vmax) g_vel_tar_edit = (int16_t)(-vmax);
            g_vel_tar = g_vel_tar_edit;
            if (!g_motor_running) Motor_Start();
            g_state = ST_RUN;
            g_need_render = 1;
        } else if (b2 == 1) {
            g_edit_digit = (uint8_t)((g_edit_digit + 1) % 4);
            g_need_render = 1;
        } else if (b3 == 1) {
            if (g_edit_digit == 3) g_vel_tar_edit = (int16_t)(-g_vel_tar_edit);
            else Edit_SetDigit(EDIT_VELTAR, g_edit_digit,
                               (uint8_t)((Edit_GetDigit(EDIT_VELTAR, g_edit_digit) + 1) % 10));
            g_need_render = 1;
        } else if (b4 == 1) {
            if (g_edit_digit == 3) g_vel_tar_edit = (int16_t)(-g_vel_tar_edit);
            else Edit_SetDigit(EDIT_VELTAR, g_edit_digit,
                               (uint8_t)((Edit_GetDigit(EDIT_VELTAR, g_edit_digit) + 9) % 10));
            g_need_render = 1;
        }
        break;

    default:
        break;
    }

    if (g_state == ST_RUN || g_state == ST_RUN_EDIT) {
        if (now - g_last_run_refresh >= 200u) {
            g_last_run_refresh = now;
            g_need_render = 1;
        }
    }

    if (g_need_render && g_lcd_ok) {
        g_need_render = 0;
        switch (g_state) {
            case ST_START:        Render_Start(); break;
            case ST_WARN:         Render_Warn(); break;
            case ST_MENU:         Render_Menu(); break;
            case ST_SETTING:      Render_Setting(); break;
            case ST_SETTING_EDIT: Render_SettingEdit(); break;
            case ST_CONFIG:       Render_Config(); break;
            case ST_RUN:          Render_Run(); break;
            case ST_RUN_EDIT:     Render_RunEdit(); break;
            default: break;
        }
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM1) {
        float sp   = g_motor_running ? (float)g_vel_tar : 0.0f;
        float err  = sp - foc.target_velocity;
        float step = RAMP_RATE * foc.dt;
        if (err > step)        foc.target_velocity += step;
        else if (err < -step)  foc.target_velocity -= step;
        else                   foc.target_velocity = sp;

        Foc_Loop_PID(&foc, MODE_VELOCITY);
    }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_I2C2_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */

  {
    uint8_t lcd_addr = LCD_FindAddr(&hi2c2);
    g_lcd_ok = (lcd_addr != 0);
    if (g_lcd_ok) {
        LCD1602_Init(&lcd, &hi2c2, lcd_addr);
        LCD1602_Backlight(&lcd, 0);
        LCD1602_Clear(&lcd);
    }
    g_state = ST_OFF;
  }

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    App_Loop();
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 400000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 100000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 71;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 499;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED1;
  htim2.Init.Period = 1799;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pins : PB12 PB13 PB14 PB15 */
  GPIO_InitStruct.Pin = GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
