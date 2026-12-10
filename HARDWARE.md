# Tổng Kết Phần Cứng & Linh Kiện — HRC 2026 Line Follower

Tài liệu tổng hợp cấu hình phần cứng, danh mục linh kiện (BOM), sơ đồ đấu nối, thông số cơ khí đã đo thực tế và danh mục các file thiết kế phần cứng của dự án xe dò line **HUST Robotics Competition 2026 (HRC 2026)** — đội **newBt4pc0de**.

Dự án hiện có **2 cấu hình phần cứng**:
1. **Bản thi đấu chính thức (`v5` — STM32F103C8T6 Blue Pill + BFD-1000):** Đang chạy thực tế và kết nối trực tiếp với trình mô phỏng 3D MuJoCo trong repo này.
2. **Bản thiết kế PCB tự chủ (`My_PCB` — STM32F411CEU6 BlackPill + 8+1 TCRT5000):** Đã đi dây 2 lớp chuẩn JLCPCB trên KiCad 10, lưu tại repo riêng [`FuchsSs/HRC_ROBOT_2026`](https://github.com/FuchsSs/HRC_ROBOT_2026).

---

## 1. Cấu Hình 1: Xe Thi Đấu Chính Thức (`v5` — Blue Pill)

### 1.1. Danh mục linh kiện (BOM)

| Khối chức năng | Linh kiện / Module | Thông số chính | Số lượng |
| :--- | :--- | :--- | :---: |
| **Vi điều khiển** | STM32F103C8T6 Blue Pill | ARM Cortex-M3 72 MHz, 20 KiB RAM, 64/128 KiB Flash | 01 |
| **Driver động cơ** | Module TB6612FNG | Cầu H kép, PWM 20 kHz (`TIM4`), chế độ Short-Brake & Standby | 01 |
| **Động cơ + Encoder** | Động cơ DC giảm tốc 6V 500 RPM + Encoder vuông góc | Kênh A/B (x4 phần cứng trên `TIM2`/`TIM3`), đo thực tế **`808 xung/vòng`** | 02 |
| **Cảm biến dò line** | Module BFD-1000 (9 chân) | 5 mắt IR TCRT5000 (`S1..S5`, `0 = vạch đen`, `1 = nền trắng`) + `SLP` (công tắc va chạm) + `NEAR` (tiệm cận trước) | 01 |
| **Cảm biến khoảng cách** | Laser ToF VL53L1X (TOF400C) | Giao tiếp `I2C2` (`0x29`), Short Mode, timing budget `15 ms` / chu kỳ `20 ms` | 01 |
| **Màn hình hiển thị** | OLED I2C (`0.96"` / `1.3"`, SSD1306/SH1106) | Giao tiếp `I2C2` (`0x3C`), hiển thị live sensor & ToF khi ở `IDLE` | 01 |
| **Nguồn & Hạ áp** | Pin LiPo 2S + Mạch Buck | LiPo 2S **7.4V** danh định (8.4V sạc đầy) + Buck **3.3V** cấp nguồn logic | 01 bộ |
| **Điều khiển & Khung** | Khung 2 bánh chủ động + bánh tự do | Bánh xe đường kính `40 mm`, công tắc nguồn tổng, nút nhấn Start/Stop (`PA2`), nạp qua ST-LINK/V2 | 01 bộ |

---

### 1.2. Thông số cơ khí & hiệu chuẩn thực tế

Trích từ [`HRC_2026_Official_Working_v5_4EyeLog/firmware_bluepill_f103c8/include/config.h`](./HRC_2026_Official_Working_v5_4EyeLog/firmware_bluepill_f103c8/include/config.h):

| Thông số | Giá trị đo / cấu hình | Ghi chú |
| :--- | :---: | :--- |
| Khoảng cách tâm 2 bánh (`ROBOT_TRACK_WIDTH_MM`) | `135.0 mm` | Trục bánh trái ↔ trục bánh phải |
| Bề rộng lớn nhất (`ROBOT_WIDTH_MM`) | `165.0 mm` | Đạt chuẩn ≤ 250 mm của BTC |
| Từ trục bánh → mép trước (`ROBOT_FRONT_FROM_AXLE`) | `145.0 mm` | — |
| Từ trục bánh → mép sau (`ROBOT_REAR_FROM_AXLE`) | `60.0 mm` | Tổng chiều dài xe `205.0 mm` (≤ 250 mm) |
| Tay đòn cảm biến (`SENSOR_FROM_AXLE_MM`) | `130.0 mm` | Từ trục bánh chủ động → hàng mắt BFD-1000 |
| Đường kính bánh xe (`CAL_WHEEL_DIAM_MM`) | `40.0 mm` | — |
| Độ phân giải Encoder (`CAL_ENC_CPR`) | `808 xung/vòng` | Chế độ x4 phần cứng (đo thực tế L=808, R=808) |
| Vùng chết PWM (`CAL_PWM_DEADZONE`) | `15.0 %` | % PWM tối thiểu để bánh bắt đầu quay |
| Giới hạn PWM tối đa (`DEFAULT_PWM_MAX_PERCENT`) | `78.0 %` | Giới hạn áp trung bình ~6V từ LiPo 2S (~350 RPM) |
| Quãng trượt phanh (`BRAKE_SLIDE_MM`) | `20.0 mm` | Quãng trượt sau Short-Brake ở tốc độ vào đích |
| Khoảng sáng gầm BFD-1000 mục tiêu | `>= 8–10 mm` | Tránh cạ gờ giảm tốc cao `6 mm` trên sân |

---

### 1.3. Sơ đồ khối nguồn & Bảng đấu nối STM32F103C8T6

![Sơ đồ đấu nối STM32F103C8T6 Blue Pill](./docs/hardware/so_do_dau_noi_bluepill.png)

#### Sơ đồ khối nguồn (nối chung `GND` toàn mạch)

```text
[PIN LIPO 2S 7.4V (8.4V sạc đầy)]
   | (+) ---> [Công tắc nguồn tổng] -+---> Buck 3.3V [IN+]
   |                                 +---> TB6612FNG [VM]
   | (-) ----------------------------+---> Buck 3.3V [IN-] / GND chung toàn mạch

[MẠCH BUCK 3.3V] (Đo kiểm đúng 3.3V trước khi cắm vào mạch!)
   OUT+ (3.3V) ---> STM32 Blue Pill [3.3]
               ---> TB6612FNG [VCC]
               ---> BFD-1000 [VCC]        (giữ logic 3.3V an toàn cho các chân không FT)
               ---> VL53L1X (TOF400C) [VIN]
               ---> OLED I2C [VCC]
               ---> Encoder Trái & Phải [VCC]
```

> **Lưu ý an toàn khi nạp code:** Khi cắm ST-LINK/V2 trong lúc đang bật nguồn từ Pin LiPo 2S + Buck 3.3V, chỉ cắm 3 dây `SWDIO`, `SWCLK`, `GND` và **rút dây `3.3V` của ST-LINK** để tránh xung đột nguồn.

#### Bảng quy hoạch chân (`pins.h`)

Trích từ [`HRC_2026_Official_Working_v5_4EyeLog/firmware_bluepill_f103c8/include/pins.h`](./HRC_2026_Official_Working_v5_4EyeLog/firmware_bluepill_f103c8/include/pins.h):

| Khối ngoại vi | Chân thiết bị | Chân STM32F103C8T6 | Chức năng / Ghi chú |
| :--- | :--- | :--- | :--- |
| **Hệ thống** | LED trạng thái | `PC13` | LED onboard (Active LOW) |
| | Nút Start/Stop | `PA2` | Kéo xuống `GND` (`INPUT_PULLUP`) |
| | UART Debug / CLI | `PA9` (TX), `PA10` (RX) | `USART1` @ 115200 baud |
| | Nạp & Debug SWD | `PA13` (SWDIO), `PA14` (SWCLK) | Cổng ST-LINK/V2 |
| | Chân giữ nguyên / Dự phòng | `PA11/12` (USB), `PA15/PB3/PB4` (JTAG), `PC14/15` (LSE), `PA3` | `PA3` để trống dự phòng (`XSHUT` / ADC pin) |
| **TB6612FNG** | `STBY` | `PB0` | `HIGH` = chạy, `LOW` = nghỉ |
| | `PWMA`, `AIN1`, `AIN2` | `PB6`, `PB12`, `PB13` | Động cơ Trái (`TIM4_CH1`, PWM 20 kHz) |
| | `PWMB`, `BIN1`, `BIN2` | `PB7`, `PB14`, `PB15` | Động cơ Phải (`TIM4_CH2`, PWM 20 kHz) |
| **Encoder (x4)** | Trái `C1`, `C2` | `PA0`, `PA1` | `TIM2_CH1`, `TIM2_CH2` |
| | Phải `C1`, `C2` | `PA6`, `PA7` | `TIM3_CH1`, `TIM3_CH2` |
| **BFD-1000** | `S1`, `S2`, `S3`, `S4`, `S5` | `PB5`, `PB8`, `PB9`, `PB10`, `PB11` | 5 mắt IR (chân 5V-tolerant `FT`) |
| | `SLP`, `NEAR` | `PA8`, `PB1` | Công tắc va chạm (`PA8`) & tiệm cận trước (`PB1`, 3.3V) |
| **Bus `I2C2` (400 kHz)** | `SCL`, `SDA` | `PB10`, `PB11` | Dùng chung cho VL53L1X (`0x29`) & OLED (`0x3C`) *(khi không dùng S4/S5 trên `PB10/PB11`, cấu hình chuyển S4/S5 sang `PA4/PA5`)* |

---

## 2. Cấu Hình 2: PCB Tự Thiết Kế (`My_PCB` — BlackPill KiCad 10)

Phiên bản PCB tích hợp chuyên nghiệp hơn được lưu ở repo riêng: **[`FuchsSs/HRC_ROBOT_2026`](https://github.com/FuchsSs/HRC_ROBOT_2026)**.

| Hạng mục | Thông số thiết kế trong `My_PCB` |
| :--- | :--- |
| **Vi điều khiển** | **STM32F411CEU6 BlackPill** |
| **Driver động cơ** | **TB6612FNG** (hỗ trợ 2 động cơ N20 kèm encoder) |
| **Nguồn & Hạ áp** | Pin LiPo 2S (7.4V) qua **XT30 (`J_BAT`)**, hạ áp **5V** qua module Buck **MP1584EN (`MP1`)** |
| **Cảm biến dò line** | Mảng **8+1 mắt hồng ngoại TCRT5000** bố trí cong (Kiểu 3), nối bo chính qua cáp 12 chân (`J_IR` ↔ `J_IR_BOARD`) |
| **Cảm biến bổ trợ** | IMU **MPU6050** (`J_MPU` - I2C), cảm biến khoảng cách **VL53L0X** (`J_TOF` - I2C + `XSHUT`), cổng debug `UART` |
| **File thiết kế KiCad 10** | `My_PCB.kicad_pro`, `My_PCB.kicad_sch`, `TCRT_sensors.kicad_sch`, `My_PCB.kicad_pcb` (2 lớp phủ đồng GND chuẩn JLCPCB), `My_PCB_unrouted_pro.kicad_pcb`, `customs.pretty/`, `schematic_perfect.pdf`, `pcb_routed_final.pdf` |

---

## 3. Danh Mục Các File Tham Khảo Nhanh Trong Repo Này

- **Sơ đồ đấu nối Blue Pill:** [`docs/hardware/so_do_dau_noi_bluepill.png`](./docs/hardware/so_do_dau_noi_bluepill.png)
- **Bảng chân STM32F103C8T6:** [`HRC_2026_Official_Working_v5_4EyeLog/firmware_bluepill_f103c8/include/pins.h`](./HRC_2026_Official_Working_v5_4EyeLog/firmware_bluepill_f103c8/include/pins.h)
- **Thông số cơ khí & hiệu chuẩn phần cứng:** [`HRC_2026_Official_Working_v5_4EyeLog/firmware_bluepill_f103c8/include/config.h`](./HRC_2026_Official_Working_v5_4EyeLog/firmware_bluepill_f103c8/include/config.h)
- **Tài liệu baseline firmware v5:** [`HRC_2026_Official_Working_v5_4EyeLog/README.md`](./HRC_2026_Official_Working_v5_4EyeLog/README.md)
- **Cấu hình build PlatformIO:** [`HRC_2026_Official_Working_v5_4EyeLog/firmware_bluepill_f103c8/platformio.ini`](./HRC_2026_Official_Working_v5_4EyeLog/firmware_bluepill_f103c8/platformio.ini)
- **Mô hình CAD mẫu cho giả lập 3D:** [`sim/assets/cad/test_sample_chassis.stl`](./sim/assets/cad/test_sample_chassis.stl)
- **Repo PCB KiCad 10 (BlackPill):** [`https://github.com/FuchsSs/HRC_ROBOT_2026`](https://github.com/FuchsSs/HRC_ROBOT_2026)
