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
#include "FOC.h"      /* Thu vien Mydrivers: FOC + DRV8313 + AS5600 + PID */
#include <string.h>   /* memset, memcpy                                      */

/* Foc_Align() co trong Mydrivers/Src/FOC.c nhung KHONG duoc khai bao trong
   FOC.h, nen khai bao lai o day de goi duoc ma khong phai sua thu vien. */
void Foc_Align(Foc_t *foc);
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* Trang thai 1 nut nhan (co chong doi + tu lap lai khi giu) */
typedef struct
{
  uint16_t pin;        /* chan GPIO tren GPIOB                     */
  uint8_t  stable;     /* 1 = dang duoc nhan (da chong doi)        */
  uint8_t  raw_last;   /* mau doc truoc do (chong doi)             */
  uint32_t t_change;   /* thoi diem mau doc doi trang thai         */
  uint8_t  event;      /* 1 = vua co su kien nhan moi             */
  uint32_t t_repeat;   /* thoi diem duoc phep lap lai             */
} btn_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* ==========================================================================
 *  DADL - Dieu khien dong co BLDC (SimpleFOC Mini / DRV8313) + encoder AS5600
 *  ---------------------------------------------------------------------------
 *  So do chan lay truc tiep tu KiCad (Hardware_dadl.kicad_sch -> netlist):
 *
 *    PA0 -> TIM2_CH1 -> IN1  |  PA1 -> TIM2_CH2 -> IN2  |  PA2 -> TIM2_CH3 -> IN3
 *    PB6/PB7   = I2C1 (400 kHz) -> AS5600 (encoder tu truong)
 *    PB10/PB11 = I2C2 (100 kHz) -> LCD1602 qua backpack PCF8574
 *    BUTTON1 = PB12   BUTTON2 = PB13   BUTTON3 = PB14   BUTTON4 = PB15
 *    (tat ca nut: GPIO input pull-up -> NHAN = muc 0)
 *    TIM1 = nhip vong dieu khien FOC, da bat ngat TIM1_UP trong
 *           HAL_TIM_Base_MspInit().
 *
 *  ---------------------------------------------------------------------------
 *  CHUC NANG 4 NUT:
 *    BUTTON1 (PB12) = ENTER : chot gia tri dang nhap va cho dong co chay.
 *                             Luc chua an nut nay dong co KHONG duoc cap dien ap.
 *    BUTTON2 (PB13) = +1    : cong 1 vao CHU SO dang duoc chon (khong nho sang
 *                             hang khac: 12349 -> 12340).
 *    BUTTON3 (PB14) = CHON  : di chuyen vi tri chon tu phai sang trai, di het
 *                             chu so ngoai cung ben trai thi quay ve hang don vi.
 *    BUTTON4 (PB15) = DIR   : dao chieu quay.
 *
 *  ---------------------------------------------------------------------------
 *  LCD1602 (16x2):
 *    Dong 1: "A:12345  S:12345"
 *             |         |
 *             |         +-- S = toc do DAT (chinh duoc, chu so dang chon nhap nhay)
 *             +------------ A = toc do THUC do duoc (khong chinh duoc)
 *    Dong 2: "RUN FWD MOD E:OK"
 *             |   |   |   +-- trang thai AS5600 (OK / ER)
 *             |   |   +------ MOD = gia tri dang nhap khac gia tri da chot
 *             |   +---------- chieu quay (FWD / REV)
 *             +-------------- RUN = da an BUTTON1, STP = chua chay
 *  Don vi toc do: RPM (vong/phut).
 * ========================================================================== */

/* ------------------------- THONG SO CAN CHINH ---------------------------- */

/* Dien ap nguon dong co (V). Board KiCad dung nguon 24V cho SimpleFOC Mini.
   PHAI sua cho dung voi nguon thuc te, neu khong toc do se sai ti le. */
#define V_BUS_VOLT             24.0f

/* So cap cuc (pole pairs) cua dong co BLDC.
   Gimbal 2208/2804 thuong la 7; dong co 12N14P (7 cap cuc) cung la 7.
   Neu dong co chay giat / khong quay -> thu cac gia tri 4, 5, 6, 7, 8, 11. */
#define MOTOR_POLE_PAIRS       7u

/* Chieu cam bien: 1.0f hoac -1.0f.
   Neu Foc_Align() xong ma dong co van giat / khong quay duoc -> doi dau gia tri nay. */
#define SENSOR_DIR             1.0f

/* Goc offset dien (rad). Chi dung khi ALIGN_ON_BOOT = 0 (offset da do san). */
#define ZERO_OFFSET_ELEC_RAD   0.0f

/* 1 = tu can chinh goc dien luc khoi dong (khoa rotor ~1.5s roi do offset).
   Day la cach chac chan nhat de FOC chay dung.          */
#define ALIGN_ON_BOOT          1

/* Nhip vong dieu khien FOC (Hz). TIM1: PSC = 71 -> 1 MHz, ARR = FOC_LOOP_HZ-1 */
#define FOC_LOOP_HZ            1000.0f
#define FOC_DT                 (1.0f / FOC_LOOP_HZ)

/* He so loc thong thap cho toc do (0.0 .. 1.0). Nho = muot nhung tre. */
#define VEL_LPF_ALPHA          0.05f

/* Tham so PID vong toc do - dung theo ghi chu trong Mydrivers/Inc/FOC.h
   (Kp = 0.0002; Ki = 0.04; Kd = 0).
   Neu dong co quay qua cham hoac khong giu duoc toc do, tang VEL_KP len
   khoang 0.002 .. 0.01 (giu nguyen Ki), hoac giam VEL_KI neu bi rung. */
#define VEL_KP                 0.0002f
#define VEL_KI                 0.04f
#define VEL_KD                 0.0f

/* Tham so PID vong vi tri (hien tai main.c chi dung MODE_VELOCITY,
   nhung Foc_Loop_PID() van reset pid_pos khi loi encoder nen phai khoi tao). */
#define POS_KP                 0.5f
#define POS_KI                 0.0f
#define POS_KD                 0.0f

/* Doi don vi: toc do trong thu vien FOC la do/giay (deg/s)          */
#define RPM_TO_DPS             (360.0f / 60.0f)   /* 1 vong/phut = 6 do/giay */
#define DPS_TO_RPM             (60.0f / 360.0f)

/* Giao dien nhap toc do tren LCD */
#define SETPOINT_DIGITS        5u
#define SETPOINT_DEFAULT_RPM   0u
#define BLINK_PERIOD_MS        250u    /* chu so dang chon nhap nhay moi 250 ms */
#define UI_REFRESH_MS          100u    /* cap nhat LCD 10 lan/giay            */

/* Nut nhan */
#define BTN_DEBOUNCE_MS        20u
#define BTN_REPEAT_DELAY_MS    600u    /* giu 600 ms thi bat dau tu lap lai   */
#define BTN_REPEAT_PERIOD_MS   120u    /* sau do lap lai moi 120 ms           */

/* Gioi han toc do tang (slew-rate) cho setpoint, do/giay^2.
   Bao ve driver khoi soc dong khi doi toc do / dao chieu.
   Dat TARGET_SLEW_ENABLE = 0 neu muon ap dung setpoint tuc thi. */
#define TARGET_SLEW_ENABLE     1
#define TARGET_SLEW_DPS2       8000.0f

/* Dia chi 7-bit cua backpack I2C PCF8574 gan sau LCD1602 (thu lan luot) */
#define LCD_I2C_ADDR_PRIMARY   0x27u
#define LCD_I2C_ADDR_ALT       0x3Fu

#define LCD_COLS               16u
#define LCD_ROWS               2u

/* Bit cua PCF8574 noi voi LCD: P0=RS, P1=RW, P2=E, P3=BL, P4..P7=D4..D7 */
#define LCD_BIT_RS             0x01u
#define LCD_BIT_RW             0x02u
#define LCD_BIT_EN             0x04u
#define LCD_BIT_BL             0x08u

/* Chi so nut nhan trong mang g_btn[] */
#define BTN_ENTER              0u   /* BUTTON1 - PB12 */
#define BTN_UP                 1u   /* BUTTON2 - PB13 */
#define BTN_SEL                2u   /* BUTTON3 - PB14 */
#define BTN_DIR                3u   /* BUTTON4 - PB15 */
#define BTN_COUNT              4u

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

/* --------------------- Doi tuong dieu khien dong co ---------------------- */
static Foc_t foc;                        /* FOC cua Mydrivers           */

/* ------------------------- Trang thai giao dien -------------------------- */
static volatile uint32_t g_rpm_edit      = SETPOINT_DEFAULT_RPM;  /* so dang hien tren LCD    */
static volatile uint32_t g_rpm_committed = SETPOINT_DEFAULT_RPM;  /* so da an BUTTON1         */
static volatile uint8_t  g_cursor        = 0u;   /* 0 = hang don vi ... 4 = hang chuc nghin */
static volatile int8_t   g_dir           = 1;    /* +1 = thuan, -1 = nghich */
static volatile uint8_t  g_run           = 0u;   /* 0 = chua an BUTTON1 -> khong cap dien ap */
static volatile uint8_t  g_reset_req     = 0u;   /* yeu cau reset PID trong ngat */
static volatile uint8_t  g_enc_ok        = 0u;   /* trang thai AS5600 de hien thi */
static volatile float    g_vel_dps       = 0.0f; /* toc do do duoc (do/giay)  */
static float             g_target_dps    = 0.0f; /* setpoint sau khi qua ramp  */
static float             g_angle_prev    = 0.0f; /* goc truoc, dung khi chua chay */

/* ---------------------------- Trang thai LCD ----------------------------- */
static I2C_HandleTypeDef *lcd_i2c   = NULL;
static uint8_t            lcd_addr8 = 0u;    /* dia chi 8-bit (7-bit << 1)  */
static uint8_t            lcd_ok    = 0u;    /* 1 = tim thay backpack       */
static uint8_t            lcd_bl    = LCD_BIT_BL;
static char               lcd_shadow[LCD_ROWS][LCD_COLS];

/* ---------------------------- Trang thai nut ----------------------------- */
static btn_t g_btn[BTN_COUNT] =
{
  { GPIO_PIN_12, 0u, 0u, 0u, 0u, 0u },   /* BUTTON1 - ENTER */
  { GPIO_PIN_13, 0u, 0u, 0u, 0u, 0u },   /* BUTTON2 - +1    */
  { GPIO_PIN_14, 0u, 0u, 0u, 0u, 0u },   /* BUTTON3 - CHON  */
  { GPIO_PIN_15, 0u, 0u, 0u, 0u, 0u }    /* BUTTON4 - DIR   */
};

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

/* ==========================================================================
 *                       I. DRIVER LCD1602 + PCF8574
 *  (Thu vien Mydrivers khong co driver LCD -> tu viet tai day)
 * ========================================================================== */

/** Gui 1 byte tho ra PCF8574 tren I2C2 */
static void lcd_write_byte(uint8_t data)
{
  (void)HAL_I2C_Master_Transmit(lcd_i2c, (uint16_t)lcd_addr8, &data, 1u, 10u);
}

/** Tao xung E (Enable): du lieu duoc chot o suon xuong cua E */
static void lcd_pulse_en(uint8_t data)
{
  uint8_t base = (uint8_t)(data & (uint8_t)(~LCD_BIT_EN));

  lcd_write_byte(base);                        /* du lieu on dinh, E = 0 */
  lcd_write_byte((uint8_t)(base | LCD_BIT_EN));/* E = 1                  */
  lcd_write_byte(base);                        /* E = 0 -> chot du lieu  */
}

/** Gui 4 bit (che do 4-bit) kem bit RS */
static void lcd_send_nibble(uint8_t nibble, uint8_t rs)
{
  uint8_t data = (uint8_t)((nibble & 0x0Fu) << 4);

  data |= lcd_bl;
  if (rs != 0u)
  {
    data |= LCD_BIT_RS;
  }
  lcd_pulse_en(data);
}

/** Gui 1 byte len LCD: RS = 0 -> lenh, RS = 1 -> du lieu */
static void lcd_send_byte(uint8_t value, uint8_t rs)
{
  lcd_send_nibble((uint8_t)(value >> 4), rs);          /* 4 bit cao truoc */
  lcd_send_nibble((uint8_t)(value & 0x0Fu), rs);       /* 4 bit thap sau  */
}

static void lcd_cmd(uint8_t cmd)  { lcd_send_byte(cmd, 0u); }
static void lcd_data(uint8_t dat) { lcd_send_byte(dat, 1u); }

/** Dat con tro ve (row, col) */
static void lcd_set_cursor(uint8_t row, uint8_t col)
{
  uint8_t addr = (row == 0u) ? 0x00u : 0x40u;

  lcd_cmd((uint8_t)(0x80u | (uint8_t)(addr + col)));
}

/**
  * @brief  Khoi tao LCD1602 qua backpack PCF8574.
  * @param  hi2c: I2C da khoi tao (o day la &hi2c2 - PB10/PB11)
  * @retval 1 = tim thay LCD, 0 = khong tim thay (van cho chuong trinh chay tiep)
  */
static uint8_t lcd_init(I2C_HandleTypeDef *hi2c)
{
  uint8_t  found = 0u;
  uint8_t  i;
  uint16_t addr7[2];

  addr7[0] = LCD_I2C_ADDR_PRIMARY;
  addr7[1] = LCD_I2C_ADDR_ALT;

  lcd_i2c = hi2c;
  lcd_bl  = LCD_BIT_BL;

  /* Do dia chi backpack: 0x27 hoac 0x3F */
  for (i = 0u; i < 2u; i++)
  {
    if (HAL_I2C_IsDeviceReady(hi2c, (uint16_t)(addr7[i] << 1), 3u, 50u) == HAL_OK)
    {
      lcd_addr8 = (uint8_t)(addr7[i] << 1);
      found     = 1u;
      break;
    }
  }
  if (found == 0u)
  {
    return 0u;
  }

  HAL_Delay(50u);   /* HD44780 can > 40 ms sau khi duoc cap nguon */

  /* Trinh tu khoi tao che do 4-bit theo datasheet HD44780 */
  lcd_send_nibble(0x03u, 0u); HAL_Delay(5u);
  lcd_send_nibble(0x03u, 0u); HAL_Delay(2u);
  lcd_send_nibble(0x03u, 0u); HAL_Delay(2u);
  lcd_send_nibble(0x02u, 0u); HAL_Delay(2u);   /* chuyen sang 4-bit */

  lcd_cmd(0x28u);   /* 4-bit, 2 dong, font 5x8            */
  lcd_cmd(0x08u);   /* tat hien thi                       */
  lcd_cmd(0x01u);   /* xoa man hinh                       */
  HAL_Delay(3u);
  lcd_cmd(0x06u);   /* tu dong tang dia chi, khong dich   */
  lcd_cmd(0x0Cu);   /* bat hien thi, tat con tro cua LCD  */

  memset(lcd_shadow, 0, sizeof(lcd_shadow));
  return 1u;
}

/**
  * @brief  Cap nhat 1 dong LCD, chi ghi nhung ky tu thuc su thay doi
  *         (nho do khong bi nhay man hinh).
  */
static void lcd_update_row(uint8_t row, const char *text)
{
  uint8_t i;

  if ((lcd_ok == 0u) || (row >= LCD_ROWS))
  {
    return;
  }

  for (i = 0u; i < LCD_COLS; i++)
  {
    if (lcd_shadow[row][i] != text[i])
    {
      lcd_set_cursor(row, i);
      lcd_data((uint8_t)text[i]);
      lcd_shadow[row][i] = text[i];
    }
  }
}

/* ==========================================================================
 *                    II. GIAO DIEN NHAP TOC DO TREN LCD
 * ========================================================================== */

/** Ghi n ky tu cua chuoi src vao dst, thieu thi dien khoang trang */
static void put_str(char *dst, const char *src, uint8_t n)
{
  uint8_t i;

  for (i = 0u; i < n; i++)
  {
    dst[i] = (src[i] != '\0') ? src[i] : ' ';
  }
}

/**
  * @brief  Dung dong 1 cua LCD: "A:xxxxx  S:xxxxx"
  *         Ben trai  (A) = toc do thuc do, khong chinh duoc.
  *         Ben phai  (S) = toc do dat, chu so dang chon se nhap nhay.
  */
static void ui_build_row0(char *out)
{
  static const uint32_t p10[SETPOINT_DIGITS] = { 1u, 10u, 100u, 1000u, 10000u };

  uint32_t act;
  uint32_t sp;
  uint8_t  i;
  uint8_t  blink_on;
  float    rpm_f;
  char     c;

  /* Nhap nhay: cu BLINK_PERIOD_MS thi dao trang thai 1 lan.
     blink_on = 1 -> hien chu so, 0 -> hien khoang trang (nhap nhay). */
  blink_on = (uint8_t)(1u - ((HAL_GetTick() / BLINK_PERIOD_MS) & 1u));

  memset(out, ' ', LCD_COLS);

  /* -------- Ben trai: toc do THUC (tri tuyet doi, RPM) -------- */
  rpm_f = g_vel_dps * DPS_TO_RPM;
  if (rpm_f < 0.0f)
  {
    rpm_f = -rpm_f;
  }
  act = (uint32_t)(rpm_f + 0.5f);
  if (act > 99999u)
  {
    act = 99999u;
  }

  out[0] = 'A';
  out[1] = ':';
  for (i = 0u; i < SETPOINT_DIGITS; i++)
  {
    out[6u - i] = (char)('0' + (int)((act / p10[i]) % 10u));
  }

  /* -------- Ben phai: toc do DAT (chinh duoc) -------- */
  sp = g_rpm_edit;
  if (sp > 99999u)
  {
    sp = 99999u;
  }

  out[9]  = 'S';
  out[10] = ':';
  for (i = 0u; i < SETPOINT_DIGITS; i++)
  {
    c = (char)('0' + (int)((sp / p10[i]) % 10u));

    /* Chu so dang duoc chon: nhap nhay (tat = hien khoang trang) */
    if ((i == g_cursor) && (blink_on == 0u))
    {
      c = ' ';
    }
    out[15u - i] = c;
  }
}

/**
  * @brief  Dung dong 2 cua LCD: "RUN FWD MOD E:OK"
  */
static void ui_build_row1(char *out)
{
  memset(out, ' ', LCD_COLS);

  put_str(&out[0], (g_run != 0u) ? "RUN" : "STP", 3u);
  put_str(&out[4], (g_dir > 0) ? "FWD" : "REV", 3u);
  put_str(&out[8], (g_rpm_edit != g_rpm_committed) ? "MOD" : "OK ", 3u);

  out[12] = 'E';
  out[13] = ':';
  put_str(&out[14], (g_enc_ok != 0u) ? "OK" : "ER", 2u);
}

/* ==========================================================================
 *                            III. NUT NHAN
 * ========================================================================== */

/** Doc trang thai 1 nut: 1 = dang nhan (muc 0), 0 = nha (muc 1) */
static uint8_t btn_read(uint16_t pin)
{
  return (HAL_GPIO_ReadPin(GPIOB, pin) == GPIO_PIN_RESET) ? 1u : 0u;
}

/** Quet + chong doi 4 nut, tao su kien "vua nhan" */
static void button_scan(void)
{
  uint32_t now = HAL_GetTick();
  uint8_t  i;
  uint8_t  raw;

  for (i = 0u; i < BTN_COUNT; i++)
  {
    raw = btn_read(g_btn[i].pin);

    if (raw != g_btn[i].raw_last)
    {
      /* Mau doc vua doi -> bat dau tinh thoi gian chong doi */
      g_btn[i].raw_last = raw;
      g_btn[i].t_change = now;
    }
    else if ((g_btn[i].stable != raw) &&
             ((now - g_btn[i].t_change) >= BTN_DEBOUNCE_MS))
    {
      /* Giu duoc 1 trang thai on dinh trong BTN_DEBOUNCE_MS -> chap nhan */
      g_btn[i].stable = raw;

      if (raw != 0u)
      {
        g_btn[i].event    = 1u;
        g_btn[i].t_repeat = now + BTN_REPEAT_DELAY_MS;
      }
    }
    else
    {
      /* khong lam gi */
    }
  }
}

/**
  * @brief  Xu ly 1 lan nhan nut.
  *         BUTTON2 va BUTTON3 duoc tu lap lai khi giu (cho de nhap so lon).
  */
static void button_action(uint8_t idx)
{
  static const uint32_t p10[SETPOINT_DIGITS] = { 1u, 10u, 100u, 1000u, 10000u };

  uint32_t v;
  uint32_t digit;

  switch (idx)
  {
    /* ---- BUTTON1 = ENTER: chot gia tri va cho dong co chay ---- */
    case BTN_ENTER:
      g_rpm_committed = g_rpm_edit;
      g_run           = 1u;
      g_reset_req     = 1u;      /* xoa tich phan PID de khong bi soc */
      break;

    /* ---- BUTTON2 = +1 tai dung chu so dang chon (khong nho sang) ---- */
    case BTN_UP:
      v     = g_rpm_edit;
      digit = (v / p10[g_cursor]) % 10u;
      digit = (digit + 1u) % 10u;                                   /* 9 -> 0 */
      v     = v - (((v / p10[g_cursor]) % 10u) * p10[g_cursor])
                + (digit * p10[g_cursor]);
      if (v > 99999u)
      {
        v = 99999u;
      }
      g_rpm_edit = v;
      break;

    /* ---- BUTTON3 = doi vi tri chon, phai -> trai roi vong lai ---- */
    case BTN_SEL:
      g_cursor = (uint8_t)((g_cursor + 1u) % SETPOINT_DIGITS);
      break;

    /* ---- BUTTON4 = dao chieu quay ---- */
    case BTN_DIR:
      g_dir       = (int8_t)(-g_dir);
      g_reset_req = 1u;
      break;

    default:
      break;
  }
}

/** Lay su kien nut (co xu ly tu lap lai) va thuc thi */
static void button_process(void)
{
  uint32_t now = HAL_GetTick();
  uint8_t  i;
  uint8_t  fire;

  for (i = 0u; i < BTN_COUNT; i++)
  {
    fire = 0u;

    if (g_btn[i].event != 0u)
    {
      g_btn[i].event = 0u;
      fire = 1u;
    }
    else if ((g_btn[i].stable != 0u) && ((i == BTN_UP) || (i == BTN_SEL)))
    {
      /* Tu lap lai khi giu nut: chi ap dung cho +1 va CHON */
      if ((int32_t)(now - g_btn[i].t_repeat) >= 0)
      {
        fire              = 1u;
        g_btn[i].t_repeat = now + BTN_REPEAT_PERIOD_MS;
      }
    }
    else
    {
      /* khong lam gi */
    }

    if (fire != 0u)
    {
      button_action(i);
    }
  }
}

/* ==========================================================================
 *                     IV. VONG DIEU KHIEN FOC (trong ngat TIM1)
 * ========================================================================== */

/**
  * @brief  Chay moi 1 ms (FOC_LOOP_HZ).
  *         - Chua an BUTTON1: khong cap dien ap cho dong co, chi do toc do.
  *         - Da an BUTTON1 : dung Foc_Loop_PID() cua Mydrivers o MODE_VELOCITY.
  */
static void foc_control_loop(void)
{
  float d;
  float raw;
  float target;

  /* Yeu cau reset PID (khi an ENTER hoac dao chieu) */
  if (g_reset_req != 0u)
  {
    g_reset_req = 0u;
    PID_Reset(&foc.pid_vel);
    PID_Reset(&foc.pid_pos);
  }

  /* ------------------ CHUA AN BUTTON1: dong co dung yen ------------------ */
  if (g_run == 0u)
  {
    if (AS5600_Read(&foc.encoder) == AS5600_OK)
    {
      g_enc_ok = 1u;

      /* Tu tinh toc do chi de hien thi (khong goi Foc_Loop_PID) */
      d = foc.encoder.current_angle - g_angle_prev;
      if (d > 180.0f)
      {
        d -= 360.0f;
      }
      else if (d < -180.0f)
      {
        d += 360.0f;
      }

      raw       = d * FOC_LOOP_HZ;                 /* = d / FOC_DT */
      g_vel_dps = (VEL_LPF_ALPHA * raw) + ((1.0f - VEL_LPF_ALPHA) * g_vel_dps);

      /* Dong bo goc cho Foc_t de lan chay dau tien khong bi soc toc do */
      foc.angle_prev = foc.encoder.current_angle;
    }
    else
    {
      g_enc_ok  = 0u;
      g_vel_dps = 0.0f;
    }

    g_angle_prev = foc.encoder.current_angle;

    /* Cat dien ap ra 3 pha */
    foc.svpwm.Vd = 0.0f;
    foc.svpwm.Vq = 0.0f;
    DRV8313_setPhaseVoltage(&foc.svpwm);
    return;
  }

  /* -------------------- DA AN BUTTON1: dieu khien kin -------------------- */
  target = (float)g_dir * ((float)g_rpm_committed * RPM_TO_DPS);

#if TARGET_SLEW_ENABLE
  {
    float step = TARGET_SLEW_DPS2 * FOC_DT;

    if (target > (g_target_dps + step))
    {
      g_target_dps += step;
    }
    else if (target < (g_target_dps - step))
    {
      g_target_dps -= step;
    }
    else
    {
      g_target_dps = target;
    }
  }
#else
  g_target_dps = target;
#endif

  foc.target_velocity = g_target_dps;

  /* Goi ham cua Mydrivers: doc AS5600 -> tinh toc do -> PID -> SVPWM */
  Foc_Loop_PID(&foc, MODE_VELOCITY);

  if (foc.encoder.status == AS5600_OK)
  {
    g_enc_ok  = 1u;
    g_vel_dps = foc.velocity_filtered;
  }
  else
  {
    g_enc_ok  = 0u;
    g_vel_dps = 0.0f;
  }

  g_angle_prev = foc.encoder.current_angle;
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* Khai bao o dau ham cho tuong thich C90 cua ARM Compiler 5 */
  uint32_t t_ui = 0u;              /* thoi diem cap nhat LCD lan truoc */
  char     row0[LCD_COLS];         /* buffer dong 1 cua LCD           */
  char     row1[LCD_COLS];         /* buffer dong 2 cua LCD           */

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

  /* ======================= KHOI TAO UNG DUNG ======================= */

  /* 1) TIM1 = nhip vong dieu khien FOC.
        MX_TIM1_Init() dat Prescaler = 71 -> TIM1 chay o 1 MHz.
        Doi ARR de co dung FOC_LOOP_HZ (1000 Hz -> ARR = 999). */
  __HAL_TIM_SET_AUTORELOAD(&htim1, (uint32_t)FOC_LOOP_HZ - 1u);
  __HAL_TIM_SET_COUNTER(&htim1, 0u);

  /* 2) Khoi tao doi tuong FOC cua Mydrivers
        (TIM2 = 3 kenh PWM PA0/PA1/PA2, I2C1 = AS5600)              */
  Foc_Init(&foc,
           MOTOR_POLE_PAIRS,
           &htim2,
           V_BUS_VOLT,
           &hi2c1,
           SENSOR_DIR,
           ZERO_OFFSET_ELEC_RAD);

  /* 3) Cac tham so ma Foc_Init() khong thiet lap -> PHAI tu dien o day,
        neu khong PID se chay sai (gain = 0, dt = 0).               */
  foc.dt                = FOC_DT;
  foc.alpha             = VEL_LPF_ALPHA;
  foc.mode              = MODE_VELOCITY;
  foc.velocity_filtered = 0.0f;
  foc.target_velocity   = 0.0f;
  foc.target_position   = 0.0f;

  PID_Init(&foc.pid_vel, VEL_KP, VEL_KI, VEL_KD, -V_BUS_VOLT, V_BUS_VOLT);
  PID_Init(&foc.pid_pos, POS_KP, POS_KI, POS_KD, -V_BUS_VOLT, V_BUS_VOLT);

  g_angle_prev = foc.encoder.current_angle;

  /* 4) Khoi tao LCD1602 (I2C2 - PB10/PB11). Khong tim thay thi van chay tiep. */
  lcd_ok = lcd_init(&hi2c2);

  /* 5) Can chinh goc dien: khoa rotor bang 4V trong ~1.5 s de do offset.
        Phai lam TRUOC khi bat ngat FOC.                             */
#if ALIGN_ON_BOOT
  Foc_Align(&foc);
#endif
  g_angle_prev = foc.encoder.current_angle;

  /* 6) Bat ngat TIM1 -> bat dau vong dieu khien FOC 1 kHz.
        Ngat nay goi HAL_TIM_PeriodElapsedCallback() o cuoi file.     */
  HAL_TIM_Base_Start_IT(&htim1);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    /* Doc nut nhan (khong dung ngat ngoai -> don gian, de go loi) */
    button_scan();
    button_process();

    /* Cap nhat LCD dinh ky */
    if ((HAL_GetTick() - t_ui) >= UI_REFRESH_MS)
    {
      t_ui = HAL_GetTick();

      if (lcd_ok != 0u)
      {
        ui_build_row0(row0);
        ui_build_row1(row1);
        lcd_update_row(0u, row0);
        lcd_update_row(1u, row1);
      }
    }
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
  htim1.Init.Period = 65535;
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

/**
  * @brief  Callback goi tu HAL_TIM_IRQHandler() khi TIM1 tran (moi 1 ms).
  *         Day la noi chay vong dieu khien FOC, khong can sua stm32f1xx_it.c.
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM1)
  {
    foc_control_loop();
  }
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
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
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
