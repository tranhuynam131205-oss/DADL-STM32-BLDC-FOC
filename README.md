# DADL — Bộ điều khiển động cơ BLDC (FOC) trên STM32F103

Đồ án môn học: điều khiển động cơ BLDC 3 pha bằng phương pháp **FOC** (Field-Oriented Control),
chạy trên STM32F103, có giao diện LCD1602 để chỉnh tham số tại chỗ.

> Báo cáo đồ án **không** đưa lên repo này (chỉ mã nguồn + thiết kế phần cứng).

## Phần cứng

| Khối | Linh kiện | Ghi chú |
|---|---|---|
| MCU | STM32F103xB | CubeMX project `DADL.ioc` |
| Driver 3 pha | DRV8313 | điều khiển 3 nửa cầu, PWM bổ sung |
| Cảm biến góc | AS5600 | encoder từ 12-bit, giao tiếp I²C |
| Hiển thị | LCD1602 + module I²C | menu cài đặt |
| Thiết kế mạch | KiCad | `Hardware/Hardware_dadl/` (schematic + PCB) |

## Chức năng

- **FOC** với SVPWM: điều khiển theo **vận tốc** hoặc **vị trí** (`MODE_VELOCITY` / `MODE_POSITION` ở `Mydrivers/Inc/FOC.h`).
- **PID** dùng chung cho cả vòng tốc độ (°/s) và vòng vị trí (°) — `Mydrivers/Src/PID.c`.
- **Máy trạng thái** giao diện: `OFF → START → WARN → MENU → SETTING → CONFIG → RUN` (`Core/Src/main.c`).
- **Tham số cấu hình**: số cặp cực, KV, alpha, điện áp bus, `Kp/Ki/Kd` (`Settings_t`).
- Đổi chiều cảm biến bằng `sensor_dir = ±1.0f` khi lắp cam biến bị ngược.

## Cấu trúc thư mục

```
Core/           # mã sinh bởi CubeMX + main.c (máy trạng thái, cấu hình)
Mydrivers/      # driver tự viết
  Inc|Src:
    FOC.c/h         # FOC + SVPWM, vòng tốc độ/vị trí
    PID.c/h         # bộ PID (deadband, chống tích phân bão hoà)
    DRV8313.c/h     # driver 3 pha
    AS5600.c/h      # đọc góc từ encoder
    LCD1602_I2C.c/h # hiển thị + menu
Drivers/        # STM32 HAL + CMSIS (vendor)
MDK-ARM/        # project Keil MDK (DADL.uvprojx)
Hardware/       # thiết kế KiCad (schematic, PCB)
csv/            # script MATLAB (.m) + dữ liệu đo + đồ thị đáp ứng bước
```

## Build

**Keil MDK (Windows):** mở `MDK-ARM/DADL.uvprojx` → Build.
**CubeMX:** mở `DADL.ioc` để xem/chỉnh cấu hình ngoại vi.

## Kết quả mô phỏng / thực nghiệm

`csv/` chứa script MATLAB và dữ liệu đo:

- `untitled.m`, `untitled1.m` — nhận dạng hàm truyền động cơ, mô phỏng đáp ứng bước.
- `motor_data_rad.csv` — dữ liệu đo thực tế.
- `plant_G_step.png`, `step_response_rad.png`, `pid_3V_response.png` — đồ thị.

## Ghi chú

- Toàn bộ phần `Drivers/CMSIS/{Lib,DSP,NN}` bị loại khỏi repo vì không dùng tới (không có
  `#include arm_math` trong code) — giảm ~48 MB.
- `MDK-ARM/*.axf|.hex|.lnp|.htm` là output biên dịch, không commit.
