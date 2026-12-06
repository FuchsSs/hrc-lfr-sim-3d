# Feature Specification: HRC LFR Sim — MuJoCo 3D line-follower simulator

**Feature Branch**: `002-mujoco-lfr-sim`
**Created**: 2026-12-06
**Status**: Draft
**Input**: "Thiết kế phần mềm mô phỏng để test con mouse (xe dò line) của tôi: map tùy chỉnh (nét đứt, start/finish vạch mảnh), độ bóng bạt, ánh sáng môi trường, thêm/bớt chướng ngại vật, gờ giảm tốc… — các thử thách HRC 2026; viết code sát thực tế. Tham khảo rNest LFR Sim (https://fmfs.github.io/rnest-lfr-sim/) và các bản MuJoCo 3D. Không có CAD 3D → dựng theo thông số đã có."

## User Scenarios & Testing

### User Story 1 — Chạy firmware v5 thật trên sa bàn ảo (P1)
Phúc build firmware `HRC_2026_Official_Working_v5_4EyeLog` cho host, mở simulator, bấm Start: xe 3D chạy đúng state machine (FOLLOW, GAP_HOLD, CROSS_OR_FINISH, STOP_FINISH…) của code thật, dashboard hiển thị `S1..S5`, `err`, PWM L/R, `dist_mm`, state.

**Independent test**: Sa bàn mẫu oval + 1 nét đứt 60 mm + ô đích → xe về `STOP_FINISH` trong ô 300×300 mm.

**Acceptance**:
1. Given firmware v5 không sửa logic, When chạy sa bàn mẫu, Then chuỗi trạng thái trùng với log thật `flight_log_dump.csv` ở mức cùng thứ tự sự kiện.
2. Given `Kp/Kd/base_pwm` sửa trên UI, When Start lại, Then firmware nhận giá trị qua `g_cfg` không cần rebuild.

### User Story 2 — Trình soạn sa bàn thử thách HRC (P1)
Vẽ line (thẳng, cung R≥100, gấp khúc 60–80°, 90°), đặt nét đứt (dài/khoảng hở tùy chỉnh), vùng đảo màu, ngã ba/ngã tư/ngõ cụt, vạch Start/Finish mảnh hoặc ô đích (đặc / viền), lưu/mở JSON.

**Acceptance**: Vẽ xong → bấm Run → field raster 1 px = 1 mm và sàn 3D cập nhật; xuất/nhập JSON giữ nguyên 100 %.

### User Story 3 — Vật thể 3D: gờ giảm tốc, vật cản, vật trừ điểm (P1)
Đặt cụm 3 gờ `100×18×6 mm` cách 100 mm, trụ Ø20×50 / hộp 20×20×50 (vàng/trắng), vật nhỏ cách line 300 mm. Xe nảy qua gờ thật (MuJoCo), VL53L1X ảo đo được vật cản.

**Acceptance**: Khi qua gờ, độ cao thanh BFD-1000 dao động và có thể làm mắt mất line ngắn; khi gầm thấp hơn gờ → báo "cạ gầm". Va chạm vật trừ điểm được đếm.

### User Story 4 — Quang học: độ bóng bạt & ánh sáng môi trường (P2)
Slider: độ bóng bạt (mờ PVC → bóng), đèn chiếu (vị trí, cường độ, có thành phần IR như đèn halogen/nắng), ánh sáng môi trường, nhiễu, ngưỡng biến trở từng mắt BFD-1000, độ cao gầm cảm biến.

**Acceptance**: Tăng độ bóng + đèn chiếu đúng góc phản xạ → mắt trên nền đen có thể đọc nhầm "trắng" (lóa); tăng ánh sáng IR môi trường → ngưỡng bị trôi giống thực tế.

### User Story 5 — Chấm điểm theo thể lệ & chạy hàng loạt (P2)
Bộ chấm: thời gian, mất line ≥ 3 s, va vật, dừng trong ô đích (toàn bộ hình chiếu), kết quả lượt hợp lệ. CLI chạy N sa bàn × M bộ tham số, nhanh hơn thời gian thực, xuất CSV.

### User Story 6 — Hiệu chỉnh mô hình từ log thật (P3)
Nạp `motor_tune_log.csv` / `flight_log_dump.csv` → khớp hằng số động cơ (τ, vận tốc theo PWM, vùng chết) và ma sát bánh để sim bám sát xe thật.

### Edge Cases
- Firmware gọi hàm phần cứng chưa có stub → build host lỗi rõ tên hàm.
- Xe lật / văng khỏi sân → dừng lượt, ghi lý do.
- Mắt cảm biến nằm trên gờ (gờ trắng/đen?) → màu gờ cấu hình được.
- Sim chậm hơn thời gian thực → hiển thị hệ số realtime, không bỏ bước vật lý.

## Requirements

### Functional
- **FR-001** Chạy mã nguồn firmware v5 (`src/*.cpp`) biên dịch cho host qua lớp giả lập Arduino/STM32 (millis, digitalRead/Write, TIM2/3/4, RCC), không sửa logic firmware.
- **FR-002** Mô hình xe tham số (không cần CAD): trục bánh 135 mm, bánh Ø40 mm, encoder 808 CPR, tay đòn cảm biến 130 mm, 5 mắt BFD-1000, VL53L1X phía trước, bánh tự do, khối lượng/trọng tâm nhập tay.
- **FR-003** Động cơ DC + TB6612 + pin 2S: mô-men theo back-EMF, sụt áp pin, vùng chết, phanh ngắn/coast.
- **FR-004** Trình soạn sa bàn với các phần tử: line thường/nét đứt, cung, góc, đảo màu, ngã ba/tư, ngõ cụt, start/finish mảnh, ô đích đặc/viền.
- **FR-005** Vật thể 3D: gờ giảm tốc (kích thước/màu/số lượng/khoảng cách), vật cản trụ/hộp, vật trừ điểm.
- **FR-006** Mô hình quang học mắt IR: footprint theo độ cao, albedo field, phản xạ gương (độ bóng), ánh sáng IR môi trường, nhiễu, ngưỡng comparator từng mắt.
- **FR-007** VL53L1X ảo: raycast hình nón FoV/ROI, tần số 50 Hz, nhiễu, tầm tối đa.
- **FR-008** Giao diện web: soạn sa bàn 2D, xem 3D, dashboard telemetry, đồ thị, chỉnh tham số firmware (`g_cfg`).
- **FR-009** Bộ chấm điểm theo thể lệ HRC 2026; CLI headless chạy hàng loạt.
- **FR-010** Công cụ SysID từ CSV log.

### Key Entities
Track, TrackElement, Obstacle/SpeedBump, Lighting/Surface, RobotParams, MotorParams, SensorParams, RunConfig, RunResult, TelemetryFrame (chi tiết: `data-model.md`).

## Success Criteria
- **SC-001** Firmware v5 chạy trên sa bàn mẫu và kết thúc `STOP_FINISH` trong ô đích.
- **SC-002** Sim ≥ 1× thời gian thực có giao diện; ≥ 10× headless trên laptop hiện tại.
- **SC-003** Sau SysID: sai số vận tốc ổn định theo PWM ≤ 10 % so với log thật.
- **SC-004** Sa bàn đầy đủ 8 thử thách HRC dựng được trong ≤ 15 phút bằng editor.

## Assumptions
- Không có CAD: thân xe dựng bằng khối hình học đơn giản theo kích thước đo; cho phép thay mesh STL sau.
- BFD-1000 là ngõ ra số (comparator + biến trở) → sim xuất bit, không ADC.
- Thông số động cơ (6 V, 500 RPM, encoder 808 CPR tại bánh) dùng mặc định rồi hiệu chỉnh bằng SysID.
- Chạy trên Linux laptop (Python 3.12, gcc/g++, node có sẵn).
