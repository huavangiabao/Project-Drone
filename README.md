# QuadX_FC — Firmware Flight Controller ESP32-S3

Firmware điều khiển bay Quadcopter X4 chạy trên **ESP32-S3** với vòng lặp điều khiển **400 Hz trên Core 1** và tác vụ cảm biến phụ + màn hình OLED + LED + Serial CLI trên **Core 0**, không cần cài thư viện bên ngoài.

---

## 1. Sơ đồ chân GPIO (đối chiếu [QuadX_FC/config.h](file:///d:/Project%20Drone/QuadX_FC/config.h))

| Thiết bị | Bus / Giao tiếp | GPIO ESP32-S3 | Ghi chú phần cứng |
|---|---|---|---|
| **MPU6050 + QMC5883P + BMP280** | `I2C0` (`Wire`, `400 kHz`, Mutex) | `GPIO1` (`SDA`), `GPIO2` (`SCL`) | Nguồn `3V3`, `MPU AD0 -> GND` (`0x68`), `QMC=0x2C`, `BMP=0x76/0x77` |
| **GPS NEO-6M** | `UART1` (`9600 baud`) | `GPIO16` (`RX`), `GPIO15` (`TX`) | Đấu chéo: `GPS TX -> GPIO16`, `GPS RX <- GPIO15` |
| **RX MC7RE V2 (SBUS)** | `UART2 RX` (`100000 8E2`) | `GPIO17` | Đảo cực phần cứng bên trong UART2 (`RX_SBUS_INVERT = 1`) |
| **4 ESC QuadX** | PWM `400 Hz` (`1000–2000 µs`) | `GPIO7` (`FL`), `GPIO12` (`FR`), `GPIO6` (`BL`), `GPIO13` (`BR`) | `FL/BR` quay **`CW`**, `FR/BL` quay **`CCW`** |
| **OLED 0.96" 128×64** | `Wire1` riêng (`400 kHz`) | `GPIO9` (`SDA`), `GPIO8` (`SCL`) | Cấp nguồn **`3V3`** *(KHÔNG dùng 5V)* |
| **3 Nút Menu Calib** | `INPUT_PULLUP` | `GPIO4` (`UP`), `GPIO5` (`DOWN`), `GPIO21` (`OK`) | Chân còn lại của mỗi nút nối về `GND` |
| **LED RGB WS2812** | Onboard | `GPIO48` | Báo trạng thái ARM, lỗi, và từng bước hiệu chỉnh |

---

## 2. Tính năng đã tích hợp

- **PID 2 vòng (Cascade PID):**
  - Vòng ngoài **Angle PID** (`Roll`, `Pitch`, và `Yaw Heading Hold`) tính góc nghiêng mục tiêu → tốc độ góc mong muốn (`deg/s`).
  - Vòng trong **Rate PID** (`P`, `I`, `D` trên phép đo + bộ lọc thông thấp **Biquad LPF** cho Gyro & D-term + chống bão hòa tích phân anti-windup).
  - Bộ trộn **QuadX Mixer** có cân bằng chống bão hòa (Airmode anti-saturation).
- **TPA (Throttle PID Attenuation):** Tự động giảm `P` và `D` của Roll/Pitch tuyến tính khi mức ga vượt ngưỡng `tpaBreakUs` (mặc định `1350 µs`, giảm tối đa `40%` ở `2000 µs`).
- **Hiệu chỉnh Gyro, Mặt phẳng, La bàn lưu Flash NVS (`Preferences`):**
  - Toàn bộ kết quả **Gyro Bias**, **Level Trim (Mặt phẳng)**, **La bàn QMC5883P 3D (Hard-Iron Offset & Soft-Iron Scale + Hướng lắp)** cùng thông số **PID / TPA / RC** được lưu vĩnh viễn vào **NVS Flash** (namespace `quadx_pd`) và tự động nạp lại mỗi lần cấp nguồn.
- **Giao diện Menu hiệu chỉnh trực tiếp trên màn hình OLED 0.96" (3 nút `UP / DOWN / OK`):**
  - **3 màn hình chính** (bấm `UP` / `DOWN` để chuyển trang khi Disarmed):
    1. *Tổng quan:* Trạng thái `GY / LV / MG` đã lưu NVS chưa, trạng thái cảm biến `MPU / BMP / GPS / RX`, góc `R / P / Y`, hướng la bàn, lý do khóa ARM.
    2. *La bàn & Cảm biến:* Kim la bàn đồ họa + góc độ (`0–359°`), hướng `N/NE/E...`, độ cao Baro, trạng thái GPS.
    3. *SBUS RC & PID/TPA:* Giá trị xung `CH1..CH6`, thông số PID & TPA, tần số vòng lặp.
  - **Menu Calib** (bấm `OK` khi đang Disarmed — tự động khóa khi `ARMED`):
    1. `Calib Gyro (NVS)` — Cân zero Gyro 400 mẫu có kiểm tra chống rung và tự lưu Flash NVS.
    2. `Calib Mat Phang` — Cân bằng mặt phẳng 250 mẫu có kiểm tra tĩnh và tự lưu Flash NVS.
    3. `Calib La Ban 30s` — Xoay 3D 3 trục (ngang / dọc / nghiêng) giải cầu + elipsoid lọc nhiễu và tự lưu Flash NVS.
    4. `Calib Tat Ca (All)` — Chạy tuần tự `Gyro -> La bàn 30s -> Mặt phẳng` và lưu tất cả vào NVS.
    5. `Chinh Huong La Ban` — Chọn hướng lắp PCB QMC5883P (`0..11`, mặc định `8`) xem trực tiếp kim la bàn và lưu NVS.
    6. `Zero Yaw & Baro` — Đặt gốc Yaw và độ cao tương đối về `0`.
    7. `Xem NVS & PID/TPA` — Xem trực tiếp các offset Gyro/Level/Mag và thông số PID/TPA đang lưu trong Flash NVS.
    8. `Reset NVS Mac Dinh` — Có bước xác nhận trước khi xóa Flash NVS.
- **Web UI Dashboard qua Wi-Fi AP (`http://192.168.4.1/`):**
  - Tự phát Wi-Fi tên **`QuadX-FC-S3`** (mật khẩu: **`12345678`**), phục vụ giao diện HTML trực tiếp từ [QuadX_FC/web_ui.h](file:///d:/Project%20Drone/QuadX_FC/web_ui.h) trên Core 0 (không cần thư viện ngoài).
  - **5 tab chức năng:**
    1. *Tổng quan & HUD:* Chân trời nhân tạo, La bàn QMC5883P, sơ đồ 4 motor QuadX, 2 cần SBUS, cảm biến MPU6050/BMP280/GPS.
    2. *Hiệu chuẩn (NVS):* Theo dõi trạng thái lưu NVS của Gyro / Mặt phẳng / La bàn, chạy Combo hoặc từng bước calib (tự lưu Flash NVS), đổi hướng lắp la bàn và quét bus `I2C0 / I2C1`.
    3. *Tuning PID & TPA:* Chỉnh trực tiếp Angle PID, Rate PID, Yaw PID, TPA, LPF, Deadband/Expo, SBUS Map/Invert, dấu trục IMU/RC, tần số Blackbox và lưu vào Flash NVS.
    4. *Motor & Calib ESC:* Thử từng motor (`FL/FR/BL/BR`) hoặc cả 4 motor khi Disarmed (có khóa xác nhận tháo cánh, giới hạn `1550 µs`, tự ngắt sau `3s`); đồng thời hiệu chỉnh hành trình ga ESC (`1000–2000 µs`) theo 3 cách: Auto Live (`8s MAX → 3.5s MIN`), Thủ công 2 bước (`MAX`/`MIN`), hoặc Hẹn Boot Calib 1 lần khi cắm pin LiPo (`NVS`).
    5. *Blackbox Log:* Xem danh sách chuyến bay, xem đồ thị ngay trên trình duyệt, tải file `.csv` hoặc xóa log.
- **Đọc thông tin & cấu hình qua USB UART (`115200 baud`):**
  - **Giao diện PC Web Monitor (USB UART + Wi-Fi):** Chạy [web_monitor/start_web_monitor.bat](file:///d:/Project%20Drone/web_monitor/start_web_monitor.bat) (mở Chrome/Edge tại `http://localhost:8080/`), chọn **USB UART (Web Serial 115200)** → **Kết nối** để xem HUD trực tiếp, chỉnh PID/TPA, hiệu chuẩn cảm biến, xem Terminal UART và tải log Blackbox trực tiếp qua dây USB.
  - **Serial CLI:** Gõ `help` qua UART0 (`115200 baud`) để xem thông số (`status`), bật telemetry text (`t 1`) hoặc JSON (`j 1`), xem danh sách log (`logs`) hoặc xuất CSV (`logcsv`).
- **Blackbox ghi toàn bộ cảm biến & chuyển động (`QBX3`):**
  - Khi **ARM**, Core 1 ghi toàn bộ góc nghiêng (`Roll/Pitch/Yaw` + mục tiêu), Gyro + Accel 6 trục, PID, TPA, La bàn QMC5883P (`Heading`, `X/Y/Z`), BMP280 (`Alt/Vel/hPa/Temp`), GPS NEO-6M (`Lat/Lon/Speed/Sats`), 6 kênh SBUS và 4 ESC vào bộ đệm **PSRAM/RAM** (`50/100/200/400 Hz`, mặc định `100 Hz`) — không chạm Flash khi đang bay.
  - Ngay khi **DISARM**, Core 0 tự động lưu chuyến bay vào **LittleFS Flash** (`/bb_XXXX.bin`).
  - **Cắm máy tính lấy log:** Dùng [web_monitor/start_web_monitor.bat](file:///d:/Project%20Drone/web_monitor/start_web_monitor.bat) (Web Serial), hoặc chạy [get_log_usb.bat](file:///d:/Project%20Drone/get_log_usb.bat) / [get_log_usb.py](file:///d:/Project%20Drone/get_log_usb.py) (tải nhị phân kiểm tra CRC32 lưu thành `.csv` trong `flight_logs/`), hoặc tải qua Wi-Fi `http://192.168.4.1/`.

---

## 3. Cách mở, biên dịch và nạp firmware

### Cách 1: Dùng Arduino IDE
1. Mở file [QuadX_FC/QuadX_FC.ino](file:///d:/Project%20Drone/QuadX_FC/QuadX_FC.ino).
2. Vào **Tools** và chọn:
   - **Board:** `ESP32S3 Dev Module`
   - **USB CDC On Boot:** `Disabled` *(dùng cổng UART CH340/CP2102)*
   - **Upload Speed:** `460800`
3. Không cần cài thêm thư viện ngoài — bấm **Verify / Upload**.

### Cách 2: Dùng PlatformIO
Mở thư mục `d:\Project Drone` trong VS Code (hoặc terminal tại `d:\Project Drone`) và chạy:
```powershell
pio run
pio run -t upload
```
