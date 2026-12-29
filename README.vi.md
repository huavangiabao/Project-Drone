<div align="center">

# QuadX_FC — Bộ Điều Khiển Bay Drone ESP32-S3 Tự Thiết Kế

**Firmware Flight Controller Quadcopter X4 Dual-Core FreeRTOS Viết Hoàn Toàn Từ Đầu**

**Ngôn ngữ:** [🇺🇸 English](README.md) · 🇻🇳 **Tiếng Việt**

[![MCU](https://img.shields.io/badge/MCU-ESP32--S3--DevKitC--1--N8-0284c7?style=for-the-badge&logo=espressif&logoColor=white)](QuadX_FC/config.h)
[![Loop](https://img.shields.io/badge/Vòng%20lặp%20bay-400%20Hz%20Dual--Core-16a34a?style=for-the-badge)](#2-kiến-trúc-2-nhân--luồng-điều-khiển)
[![Zero Libs](https://img.shields.io/badge/Thư%20viện-Không%20cần%20cài%20ngoài-d97706?style=for-the-badge)](#6-biên-dịch-và-nạp-firmware)
[![Web GCS](https://img.shields.io/badge/Web%20GCS-Song%20ngữ%20VI%20%2F%20EN%20%2B%20Map%20GPS-7c3aed?style=for-the-badge)](#4-web-monitor-song-ngữ-vi--en--hộp-đen-blackbox)

[Hình ảnh thực tế](#-hình-ảnh-phần-cứng--bay-thử-thực-tế) · [Sơ đồ đấu nối](#-sơ-đồ-đấu-nối-phần-cứng) · [Bảng chân GPIO](#-1-sơ-đồ-chân-gpio--linh-kiện) · [Kiến trúc hệ thống](#-2-kiến-trúc-2-nhân--luồng-điều-khiển) · [Web GCS & Blackbox](#-4-web-monitor-song-ngữ-vi--en--hộp-đen-blackbox) · [Biên dịch & Nạp](#-6-biên-dịch-và-nạp-firmware)

</div>

---

## Tổng quan dự án

**QuadX_FC** là bộ firmware điều khiển bay (Flight Controller) cho Quadcopter cấu hình chữ X viết hoàn toàn từ đầu cho **ESP32-S3** chỉ dùng lõi Arduino ESP32 tiêu chuẩn — **không phụ thuộc bất kỳ thư viện bên thứ ba nào**. Firmware kết hợp vòng lặp bay thời gian thực **400 Hz trên Core 1** (Cascade PID, lọc Biquad LPF, TPA, Quad-X anti-saturation mixer, GPS Position Hold & RTH) với nhân **Core 0** xử lý cảm biến phụ, Menu OLED 3 nút, lưu Flash NVS, hộp đen Blackbox PSRAM/LittleFS, đèn LED định hướng ngoài, Serial CLI và hệ thống **Web Monitor PC/Mobile song ngữ (`VI / EN`)**.

<table>
  <tr>
    <td align="center" width="25%"><b>Core 1 @ 400 Hz</b><br><sub>Chu kỳ thực 2500 µs<br>Cascade Angle/Rate PID + TPA</sub></td>
    <td align="center" width="25%"><b>GPS PosHold &amp; RTH</b><br><sub>Vòng lặp Vị trí / Vận tốc 2D<br>Đồng bộ track Wi-Fi 1024 điểm</sub></td>
    <td align="center" width="25%"><b>Flash NVS + OLED UI</b><br><sub>Gyro / Mặt phẳng / La bàn 3D<br>Hiệu chuẩn ngoài trời không cần PC</sub></td>
    <td align="center" width="25%"><b>Blackbox QBX3 &amp; GCS</b><br><sub>Ghi 10–400 Hz PSRAM/LittleFS<br>PC USB &amp; Mobile Wi-Fi VI/EN</sub></td>
  </tr>
</table>

---

## 📸 Hình ảnh Phần cứng & Bay thử thực tế

<table align="center">
  <tr>
    <td align="center" width="33.3%">
      <img src="docs/photos/drone_hardware_closeup.jpg" alt="Cận cảnh mạch điều khiển ESP32-S3 QuadX" width="100%"/><br>
      <sub><b>Mạch Flight Controller ESP32-S3</b><br>ESP32-S3, MPU6050, QMC5883P, BMP280 (bọc mút cản gió), trụ GPS NEO-6M &amp; OLED 0.96"</sub>
    </td>
    <td align="center" width="33.3%">
      <img src="docs/photos/drone_tx_setup.jpg" alt="Drone F450 và tay cầm Microzone 6C" width="100%"/><br>
      <sub><b>Tổng thể khung F450 &amp; Tay cầm RX</b><br>Khung Quad-X 450mm + Tay cầm Microzone 6C / Bộ thu MC7RE SBUS (UART2 đảo cực)</sub>
    </td>
    <td align="center" width="33.3%">
      <img src="docs/photos/drone_flight_hover.jpg" alt="Bay thử nghiệm thực tế ngoài trời" width="100%"/><br>
      <sub><b>Bay thử nghiệm thực tế ngoài trời</b><br>Kiểm thử ổn định góc Angle, giữ vị trí GPS PosHold &amp; tự quay về Home (RTH)</sub>
    </td>
  </tr>
</table>

---

## 🔌 Sơ đồ đấu nối phần cứng

### Sơ đồ đấu nối linh kiện thực tế

![Sơ đồ đấu nối linh kiện thực tế ESP32-S3 QuadX](docs/wiring_diagram_realistic.png)

<details open>
<summary><b>Xem thêm Sơ đồ khối logic &amp; tuyến tín hiệu (Vector Schematic)</b></summary>
<br>

![Sơ đồ khối ESP32-S3 QuadX](docs/wiring_diagram.png)

> File vector SVG tự chứa cũng được lưu tại [`docs/wiring_diagram_realistic.svg`](docs/wiring_diagram_realistic.svg) và [`docs/wiring_diagram.svg`](docs/wiring_diagram.svg).

</details>

---

## 📋 1. Sơ đồ chân GPIO & Linh kiện

Mọi định nghĩa chân phần cứng được quản lý tập trung tại [`QuadX_FC/config.h`](QuadX_FC/config.h):

| Thành phần | Linh kiện / Thông số | Bus / Giao tiếp | GPIO ESP32-S3 | Ghi chú phần cứng |
|---|---|---|---|---|
| **Cảm biến IMU 6 trục** | `MPU6050` (GY-521) | `I2C0` (`Wire @ 400 kHz`, Mutex) | `GPIO1` (`SDA`), `GPIO2` (`SCL`) | Nguồn **`3.3V`** · `AD0 -> GND` (`0x68`, fallback `0x69`) |
| **La bàn 3 trục** | `QMC5883P` (GY-271) | `I2C0` (Dùng chung Mutex) | `GPIO1` (`SDA`), `GPIO2` (`SCL`) | Nguồn **`3.3V`** · Địa chỉ `0x2C` · Hướng mặc định `8` (Đảo Y) |
| **Áp kế độ cao** | `BMP280` (HW-611) | `I2C0` (Dùng chung Mutex) | `GPIO1` (`SDA`), `GPIO2` (`SCL`) | Nguồn **`3.3V`** · `SDO -> GND` (`0x76`), `CSB -> 3V3` · Bọc mút giảm nhiễu gió |
| **Định vị GPS** | `u-blox NEO-6M` | `UART1` (`9600 baud`) | `GPIO16` (`RX1`), `GPIO15` (`TX1`) | Đấu chéo: `GPS TX -> GPIO16` · `GPS RX <- GPIO15` |
| **Bộ thu sóng RC** | `MC7RE V2` / `MC7RB` | `UART2 RX` (`SBUS 100k 8E2`) | `GPIO17` | Đảo cực phần cứng bên trong UART2 (`RX_SBUS_INVERT = 1`) |
| **4× Động cơ & ESC** | `30A ESC` + `2212` + `1045` | `PWM 400 Hz`, `14-bit` (`1000–2000 µs`) | `GPIO7` (`FL`), `GPIO12` (`FR`), `GPIO6` (`BL`), `GPIO13` (`BR`) | `FL/BR` quay **`CW`**, `FR/BL` quay **`CCW`** · Idle `1050 µs` · **Chỉ cấp 1 dây BEC 5V -> VIN** |
| **Màn hình OLED** | `0.96" 128×64` (`SSD1306`) | `Wire1` riêng (`400 kHz`) | `GPIO9` (`SDA`), `GPIO8` (`SCL`) | **CHỈ DÙNG `3.3V`** *(Không cắm vào 5V)* · Địa chỉ `0x3C` |
| **3 Nút Menu Calib** | `3× Nút nhấn nhả` | `INPUT_PULLUP` (Active LOW) | `GPIO4` (`UP`), `GPIO5` (`DOWN`), `GPIO21` (`OK`) | Chân còn lại của mỗi nút nối về `GND` |
| **LED RGB Onboard** | `WS2812` trên mạch | Onboard ESP32-S3 | `GPIO48` | Báo trạng thái ARM, lỗi và từng bước hiệu chuẩn |
| **Đèn báo hiệu ngoài** | Trước / Sau / Strobe | GPIO (`Active HIGH`) | `GPIO10` (`Trước`), `GPIO11` (`Sau`), `GPIO14` (`Strobe`) | Nối qua trở hạn dòng (`< 15 mA`), âm chung về `GND` |

---

## 🧠 2. Kiến trúc 2 nhân & Luồng điều khiển

```mermaid
flowchart LR
    subgraph CORE1["Core 1 — Vòng lặp bay thời gian thực (400 Hz / 2500 us)"]
        IMU["MPU6050 Raw + Bias/Trim"] --> LPF["Biquad Gyro & D-Term LPF"]
        LPF --> ATT["Ước lượng góc & La bàn"]
        NAV["Vòng GPS PosHold / RTH"] --> PID
        ATT --> PID["Cascade Angle + Rate PID + TPA"]
        SBUS["SBUS CH1-CH6"] --> PID
        PID --> MIX["Quad-X Anti-Saturation Mixer"]
        MIX --> PWM["Xuất PWM 4 ESC (400 Hz)"]
        PID --> BBRAM["Bộ đệm Blackbox PSRAM/RAM"]
    end

    subgraph CORE0["Core 0 — Tác vụ cảm biến phụ, UI & Lưu trữ"]
        SENS["QMC5883P + BMP280 + NEO-6M GPS"] -->|"FreeRTOS Mutex"| ATT
        SENS -->|"Tọa độ & Hướng"| NAV
        OLED["OLED 0.96 + Menu 3 Nút"] --> NVS["Flash NVS (quadx_pd)"]
        BBRAM -->|"Tự lưu khi DISARM"| LFS["LittleFS Flash (/bb_XXXX.bin)"]
        LED["Đèn Nav LED ngoài + RGB"]
        HTTP["Wi-Fi AP QuadX-FC-S3 (192.168.4.1)"]
        CLI["USB UART0 CLI (115200)"]
    end

    HTTP <-->|"JSON Telemetry /api/t + /api/track"| GCS["Web Monitor PC & Mobile (VI / EN)"]
    CLI <-->|"Web Serial / Python CRC32"| GCS
```

### Đặc điểm điều khiển & Chế độ bay
- **Cascade PID + Airmode chống bão hòa:** Vòng ngoài **Angle PID** (`Roll`, `Pitch`, `Yaw Heading Hold`) kết hợp vòng trong **Rate PID** (`P`, `I`, `D` trên phép đo kèm Biquad LPF & Anti-windup) và bộ trộn **Quad-X Mixer**.
- **TPA (Throttle PID Attenuation):** Giảm tuyến tính `P` và `D` của Roll/Pitch khi ga vượt `tpaBreakUs` (mặc định `1350 µs`, giảm tối đa `40%` ở `2000 µs`) để chống rung lắc ở ga cao.
- **Công tắc kênh `CH5` & `CH6`:**
  - **`CH6 > 1700 µs`:** ARM / DISARM kèm khóa an toàn (có RX, IMU OK, ga ≤ `1050 µs`, nghiêng `< 25°`, không trong Calib).
  - **`CH5 < 1250 µs`:** **Angle Mode** (cân bằng góc tự động, ga trực tiếp kiểu FPV).
  - **`CH5 1250–1749 µs`:** **GPS Position Hold** (vòng ngoài Position P -> Velocity PID -> góc nghiêng bù trôi/bù gió; gạt cần R/P vẫn điều khiển trực tiếp và tự khóa lại vị trí mới khi thả cần).
  - **`CH5 >= 1750 µs`:** **Return-to-Home (RTH)** tự động bay về điểm Home đã khóa với tốc độ `rth_sp`.

---

## 🧭 3. Menu OLED độc lập & Hiệu chuẩn lưu Flash NVS

Ngay ngoài sân bay không cần mang máy tính, bấm **`OK` (`GPIO21`)** khi đang **Disarmed** để mở Menu hiệu chuẩn trên màn hình OLED 0.96" (mọi giá trị tự lưu vào Flash NVS namespace `quadx_pd`):

| Mục Menu OLED | Chức năng |
|---|---|
| `1. Calib Gyro (NVS)` | Cân zero Gyro 400 mẫu có kiểm tra chống rung và tự lưu NVS |
| `2. Calib Mat Phang` | Cân bằng mặt phẳng 250 mẫu có kiểm tra đứng yên |
| `3. Calib La Ban 30s` | Xoay 3D 3 trục giải cầu/elipsoid (Hard-Iron Offset & Soft-Iron Scale) |
| `4. Calib Tat Ca (All)` | Chạy chuỗi tự động: `Gyro -> La bàn 30s -> Mặt phẳng -> Lưu NVS` |
| `5. Chinh Huong La Ban` | Chọn hướng lắp PCB (`0..11`, mặc định `8`) xem trực tiếp kim la bàn |
| `6. Zero Yaw & Baro` | Đặt gốc Yaw và độ cao tương đối về `0` |
| `7. Xem NVS & PID/TPA` | Xem trực tiếp thông số Offset và PID/TPA lưu trong Flash NVS |
| `8. Reset NVS Mac Dinh` | Xóa Flash NVS và khôi phục mặc định (có bước xác nhận) |

---

## 🌐 4. Web Monitor song ngữ (VI / EN) & Hộp đen Blackbox

Mọi giao diện Web đều có nút chọn **Tiếng Việt / English** trực tiếp trên thanh tiêu đề (tự ghi nhớ qua `localStorage`), đổi ngôn ngữ tức thì không làm mất dữ liệu đang theo dõi:

| Công cụ | Kết nối | Tính năng nổi bật |
|---|---|---|
| **PC Web Monitor** ([`web_monitor/index.html`](web_monitor/index.html)) | **USB UART** (Web Serial `115200`) & **Wi-Fi HTTP** | 7 tab: HUD & Gợi ý Deadband, Calib NVS & Quét I2C, Tuning PID/TPA/GPS, Test Motor & Calib ESC 3 chế độ, Test Đèn ngoài, Đồ thị/CSV Blackbox, UART Terminal và **Bản đồ GPS & RTH** |
| **Mobile Web Monitor** ([`web_monitor/quadx_mobile.html`](web_monitor/quadx_mobile.html)) | **Wi-Fi AP** (`QuadX-FC-S3` / `12345678`) | Giao diện tối ưu cho điện thoại (6 tab) để chỉnh Deadband, Calib, Tuning PID/GPS, ESC/Motor, Blackbox và **Bản đồ GPS** ngoài sân |
| **Web UI nhúng ESP32** ([`QuadX_FC/web_ui.h`](QuadX_FC/web_ui.h)) | **Flash ESP32-S3** (`http://192.168.4.1/`) | Truy cập trực tiếp qua trình duyệt sau khi bắt Wi-Fi của drone mà không cần file ngoài |
| **Tool tải log USB** ([`get_log_usb.py`](get_log_usb.py) / [`.bat`](get_log_usb.bat)) | **USB UART0** | Tải nhị phân kiểm tra **CRC32** siêu nhanh, tự xuất file `.csv` lưu trong `flight_logs/` |

### Điểm nhấn Bản đồ GPS & Blackbox `QBX3`
- **Đồng bộ quỹ đạo GPS 1024 điểm (`/api/track`):** Tự động đồng bộ bù lại đoạn đường bay bị sót ngay khi Wi-Fi kết nối lại sau khi mất sóng tạm thời.
- **2 chế độ Bản đồ:** Hoạt động hoàn toàn **Offline** (Radar lưới mét, vòng khoảng cách `2m / 10m / 25m`, điểm Home/PosHold, vệt màu theo chế độ bay: Xanh lá=Angle, Xanh dương=PosHold, Cam=RTH) và hỗ trợ lớp **Online** (Vệ tinh Esri / OSM) + mở file `.csv` tua lại đường bay.
- **Hộp đen `QBX3`:** Khi **ARM**, ghi đầy đủ góc bay, Gyro/Accel 6 trục, PID, TPA, La bàn, Baro, GPS, 6 kênh SBUS và 4 ESC ở `10–400 Hz` vào RAM/PSRAM; khi **DISARM**, tự động lưu thành `/bb_XXXX.bin` trong Flash LittleFS.

---

## ⚠️ 5. Lưu ý an toàn phần cứng

1. **Tháo toàn bộ 4 cánh quạt** trước khi thử motor trên bàn (`tối đa 1550 µs`, tự tắt sau 3s, chỉ chạy khi DISARMED) hoặc hiệu chỉnh hành trình ga ESC (`1000–2000 µs`).
2. **Mức điện áp:** OLED SSD1306 và toàn bộ cảm biến `I2C0` chỉ dùng **`3.3V`**. Chỉ cấp nguồn `5V` vào chân `VIN` của ESP32-S3 từ **duy nhất 1 ESC có BEC 5V** (hoặc 1 mạch BEC ngoài) và đấu chung điểm `GND`.
3. **Chống nhiễu Baro:** Bọc `BMP280` bằng mút xốp thoáng khí (như ảnh thực tế ở trên) để chắn luồng gió từ cánh quạt mà vẫn cân bằng được áp suất khí quyển.

---

## 🛠️ 6. Biên dịch và nạp firmware

Không cần cài đặt thêm thư viện bên ngoài — biên dịch trực tiếp trên **ESP32 Arduino Core**.

### Cách 1: Dùng PlatformIO (Khuyên dùng)
```powershell
pio run
pio run -t upload
```

### Cách 2: Dùng Arduino IDE
1. Mở file [`QuadX_FC/QuadX_FC.ino`](QuadX_FC/QuadX_FC.ino).
2. Trong mục **Tools**, chọn:
   - **Board:** `ESP32S3 Dev Module`
   - **USB CDC On Boot:** `Disabled` *(dùng cổng UART0 CH340/CP2102)*
   - **Upload Speed:** `460800`
3. Bấm **Verify / Upload**.

---

## 📁 7. Cấu trúc thư mục

```text
├── QuadX_FC/                 # Mã nguồn Firmware ESP32-S3 Dual-Core (C++/Arduino)
│   ├── QuadX_FC.ino          # Khởi tạo tác vụ FreeRTOS trên Core 0 & Core 1
│   ├── config.h              # Cấu hình chân GPIO, tần số bus & ngưỡng an toàn
│   ├── fc_control.cpp/h      # Vòng lặp bay 400 Hz, Cascade PID, TPA, PosHold & RTH
│   ├── fc_system.cpp/h       # Wi-Fi AP WebServer, OLED UI, Nav LED & Serial CLI
│   ├── fc_storage.cpp/h      # Lưu/đọc cấu hình & calib trong Flash NVS
│   ├── blackbox.cpp/h        # Bộ đệm PSRAM/RAM & hộp đen LittleFS chuẩn QBX3
│   ├── sensor_*.cpp/h        # Driver MPU6050, QMC5883P, BMP280, NEO-6M GPS
│   ├── oled_ssd1306.cpp/h    # Driver OLED SSD1306 trên Wire1
│   └── web_ui.h              # Giao diện HTML nhúng trực tiếp ở 192.168.4.1 (VI/EN)
├── web_monitor/              # Web Monitor cho PC & Điện thoại (VI/EN + Bản đồ GPS)
├── docs/                     # Sơ đồ đấu nối (PNG/SVG), ảnh linh kiện & ảnh bay thực tế
├── get_log_usb.py / .bat     # Script tải log Blackbox kiểm tra CRC32 qua USB UART
├── platformio.ini            # Cấu hình biên dịch PlatformIO
├── README.md                 # Tài liệu Tiếng Anh
└── README.vi.md              # Tài liệu Tiếng Việt
```
