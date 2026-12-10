# HRC 2026 — MuJoCo 3D Line Follower Simulator

Phần mềm mô phỏng xe dò line **HRC 2026** dựa trên vật lý 3D thực (**MuJoCo 4.1.0 + MuJoCo Studio**), biên dịch trực tiếp firmware STM32F103C8T6 (`HRC_2026_Official_Working_v5_4EyeLog`) sang thư viện `.so` để chạy vòng lặp điều khiển 1 kHz sát thực tế.

> **Tổng kết phần cứng & linh kiện:** Xem chi tiết BOM, sơ đồ đấu nối và thông số cơ khí tại [`HARDWARE.md`](./HARDWARE.md) (và repo PCB KiCad 10 tại [`HRC_ROBOT_2026`](https://github.com/FuchsSs/HRC_ROBOT_2026)).

## Tính năng chính
- **Mô phỏng vật lý 3D thực (MuJoCo 4.1.0):** Lực ly tâm, độ bám lốp ($\mu$), trượt bánh L/R, lực nén từng bánh, góc nghiêng Roll/Pitch/Yaw, cạ gầm, gờ giảm tốc 3D, vật cản + cảm biến laser ToF VL53L1X (50 Hz).
- **Chạy trực tiếp firmware STM32 C++ (`libhrc_v5_fw.so`):** Hỗ trợ đầy đủ FSM, PID, đảo màu nền đen/trắng, nét đứt, tránh vật cản, đọc/chỉnh tham số `g_cfg` trực tiếp khi xe đang chạy.
- **Cầm & đặt robot bất kỳ đâu (Move Robot):** Click-kéo trên bản đồ Radar trong MuJoCo Studio hoặc công cụ **R (Move Robot)** trên Web 2D Editor để đặt vị trí & hướng mũi xe.
- **Upload CAD `.STEP` / `.STL` & Thiết kế Robot/Cảm biến:** Import trực tiếp file `.step/.stp/.stl/.obj` (tự quy đổi đơn vị sang mét) hoặc thiết kế dáng thân (`box`, `rounded`, `delta`, `circle`) và dãy **3–16 mắt cảm biến** (`line`, `arc`, `v`, hoặc kéo thả `custom` với Mirror L/R).
- **Sensor Sensitivity Lab:** Quét ngang qua line trong MuJoCo 3D để đo `Min/Max (0..1023)`, `Contrast`, `SNR (dB)`, độ nhạy biên (`/mm`), cảnh báo chói `GLARE_RISK` và gợi ý ngưỡng tối ưu.
- **Web 2D Field Editor (port `8766`):** Vẽ đường line, cung tròn $R \ge 100\text{ mm}$, đoạn đứt nét, vùng đảo màu, vạch Start/Finish, gờ giảm tốc, vật cản, đèn IR và độ bóng bạt PVC; lưu là tự động hot-reload vào MuJoCo 3D.

---

## Cài đặt nhanh (Linux / WSL2 / macOS)

### 1. Tạo môi trường Python & cài thư viện
```bash
python3 -m venv sim/.venv
sim/.venv/bin/pip install --upgrade pip
sim/.venv/bin/pip install -r sim/requirements.txt
```

### 2. Biên dịch cầu nối Firmware STM32 (`libhrc_v5_fw.so`)
Yêu cầu `g++` (hỗ trợ C++17):
```bash
bash sim/scripts/build_fw_bridge.sh
```

### 3. Chạy kiểm thử (tuỳ chọn)
```bash
sim/.venv/bin/python -m pytest -v sim/tests/
```

---

## Khởi chạy phần mềm

Mở 2 terminal tại thư mục gốc repo:

1. **Khởi chạy MuJoCo Studio 3D (Web Viewer tại `http://127.0.0.1:8080`):**
   ```bash
   bash sim/scripts/launch_studio.sh
   ```

2. **Khởi chạy Web 2D Field Editor & CAD/Sensor Lab (`http://127.0.0.1:8766`):**
   ```bash
   bash sim/scripts/launch_editor.sh
   ```

### Chạy mô phỏng Batch / System ID (CLI)
```bash
# Chạy headless một sa bàn và xuất điểm số HRC 2026
sim/.venv/bin/python -m sim.cli batch --track sim/tracks/oval_basic.json --duration 20

# Khớp thông số động cơ từ log thực tế
sim/.venv/bin/python -m sim.cli sysid --log motor_tune_log.csv
```
