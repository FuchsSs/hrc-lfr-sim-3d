# HRC 2026 — Bản Chính Thức `v5` (Baseline Phát Triển Tiếp)

**Đội**: `newBt4pc0de` | **MCU**: STM32F103C8T6 Blue Pill (`64 KiB Flash`, `20 KiB RAM`)  
**Trạng thái**: Đã hoàn thành & chốt làm bản gốc để phát triển nâng cao về sau.  
**Dung lượng build `[env:line_run_64k]`**: Flash `41,032 / 65,536 B` (**62.6%**), RAM `8,520 / 20,480 B` (**41.6%**).

---

## 1. Cấu hình phần cứng & Thông số chuẩn đã đo (`include/pins.h`, `include/config.h`)
- **Cảm biến BFD-1000 (5 mắt, `0 = vạch đen`, `1 = nền trắng`)**: `S1=PB5`, `S2=PB8`, `S3=PB9`, `S4=PB10`, `S5=PB11` (`CAL_LINE_ACTIVE_HIGH = false`).
- **TB6612FNG**: `STBY=PB0`, `PWMA=PB6 (TIM4_CH1)`, `AIN1/2=PB12/PB13`, `PWMB=PB7 (TIM4_CH2)`, `BIN1/2=PB14/PB15`.
- **Encoder x4**: Trái `PA0/PA1 (TIM2)`, Phải `PA6/PA7 (TIM3)` — **`808 xung / vòng`**, bánh **`40 mm`**, trục bánh **`135 mm`**, tay đòn cảm biến **`130 mm`**.
- **Thông số điều khiển `v5` (`src/main.cpp`)**:
  - `base_pwm = 12%`, `Kp = 8.5`, `Kd = 6.5`, `pivot_pwm = 11%` (phanh hãm bắt line `30 ms`)
  - PID vòng kín 2 bánh (`wheel_pid_enabled = true`, `wheel_kp = 0.12`, `wheel_ki = 1.40`, đồng bộ chéo Trái–Phải `sync = 0.06`, vùng chết `15%`)
  - Thoát ô Start 2 pha (`55 mm` đâm thẳng xuyên viền)
  - Ngã 3 nhánh giả ưu tiên đi thẳng (`Peek-Ahead 25 mm`)
  - Dừng chính giữa ô đích không cần viền dày: `finish_arm_mm = 5600 mm` → mất `S3 & S4` vào lòng trắng → tiến thẳng `220 mm` bằng Encoder (tự hủy nếu thấy lại vạch `< 150 mm`) → `STOP_FIN`
  - **Hộp đen hành trình (`src/flight_log.cpp`)**: ghi 500 mẫu (`250 ms/mẫu` = `125 giây` + mọi lần chuyển trạng thái) vào RAM, tự lưu vào Flash `0x0800F000` khi `STOP_FIN`.

---

## 2. Lệnh thao tác nhanh (từ `/home/fuchs/Documents/HRC_LINE_FOLLOWER`)
```bash
# Nạp nhanh bản v5 đã build sẵn:
./flash.sh v5

# Build lại sau khi chỉnh sửa code v5:
cd HRC_2026_Official_Working_v5_4EyeLog/firmware_bluepill_f103c8
pio run -e line_run_64k
cp .pio/build/line_run_64k/firmware.elf .pio/build/line_run_64k/firmware.bin ../binaries_ready_to_flash/

# Công cụ debug qua ST-LINK:
./debug.sh term     # Xem live & chỉnh nóng spd/kp/kd/piv/wtest/tl/tr
./debug.sh scan     # Quét nhanh 5 mắt cảm biến 150 mẫu @ 20 Hz
./debug.sh flight   # Đọc hộp đen hành trình (RAM/Flash) ra flight_log_dump.csv
```

---

## 3. Gợi ý hướng nâng cấp tiếp từ bản `v5`
1. **Tăng tốc độ thi đấu**: Nâng dần `base_pwm` từ `12%` → `15%` → `18%` (tăng tương ứng `Kp`/`Kd`, dùng `./debug.sh flight` kiểm tra lại độ bám cua `R80`).
2. **Mở rộng tính năng sa bàn mới**: Kích hoạt `route_plan` (`'S'/'L'/'R'`) cho ngã tư có chọn hướng, hoặc gắn thêm cảm biến khoảng cách `VL53L1X` né vật cản (`tof_enabled = true`, `obs_avoid_enabled = true`).
3. **Nâng cấp mạch nguồn**: Dùng module Buck áp cố định `5V` + diode chống ngược cực + header cắm rút cho mọi module.
