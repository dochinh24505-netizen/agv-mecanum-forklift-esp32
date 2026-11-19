<div align="center">

# 🤖 AGV Mecanum Forklift – ESP32 Autonomous Warehouse Robot

### *Thiết kế và xây dựng xe tự hành vận chuyển hàng sử dụng ESP32 và điều khiển qua ứng dụng điện thoại*

[![Platform](https://img.shields.io/badge/MCU-ESP32%20DevKit%20V1%20(38--Pin)-0078D7?style=for-the-badge&logo=espressif&logoColor=white)](https://www.espressif.com/)
[![Framework](https://img.shields.io/badge/Firmware-Arduino%20%7C%20PlatformIO-00979D?style=for-the-badge&logo=platformio&logoColor=white)](firmware/)
[![Android](https://img.shields.io/badge/App-Android%20Java%20(CYBER--OS%205.0)-3DDC84?style=for-the-badge&logo=android&logoColor=white)](android-app/)
[![Wi-Fi](https://img.shields.io/badge/Control-Wi--Fi%20SoftAP%20HTTP%2FJSON-6D28D9?style=for-the-badge&logo=wifi&logoColor=white)](#5-giao-thức-điều-khiển-http-rest-api)
[![License](https://img.shields.io/badge/License-MIT-F59E0B?style=for-the-badge)](LICENSE)

**Đồ án 2 – Khoa Điện tử – Trường Đại học Kinh tế – Kỹ thuật Công nghiệp (UNETI)**  
*Lớp: DHDT17A1HN | Năm học: 2026*

[📥 Tải Ứng dụng Android (APK)](releases/AGVForkliftController_V5.0_DoLine5Mat_NeVatCan.apk) ·
[📄 Đọc Báo cáo Hoàn chỉnh (.docx)](docs/Bao_Cao_Do_An_2_Hoan_Chinh.docx) ·
[🔌 Sơ đồ đấu nối phần cứng](hardware/WIRING_GUIDE.md) ·
[💻 Mã nguồn ESP32](firmware/platformio/src/main.cpp)

</div>

---

## 📌 1. Tổng quan dự án

**AGV Mecanum Forklift** là nguyên mẫu xe nâng tự hành vận chuyển hàng hóa (Automated Guided Vehicle) sử dụng vi điều khiển trung tâm **ESP32 DevKit V1 (38 chân)**, kết hợp khung gầm **4 bánh đa hướng Mecanum**, **thanh cảm biến bám vạch hồng ngoại 5 mắt TCRT5000L**, **cụm Radar siêu âm HC-SR04 xoay 3 hướng bằng Servo SG90**, **cơ cấu trục vít me T8 nâng hạ tự hãm (JGY-370 + BTS7960 43A)** và **ứng dụng điều khiển Android (CYBER-OS 5.0)** kết nối qua Wi-Fi SoftAP.

### ✨ Tính năng kỹ thuật nổi bật
- **Di chuyển đa hướng 10 chế độ (4 bánh Mecanum):** Tiến, lùi, trượt ngang trái/phải, đi chéo 45° và xoay tâm tại chỗ giúp xe xoay xở linh hoạt trong các lối đi kho hẹp.
- **Tự động bám vạch băng dính đen 5 mắt (`TCRT5000L`):** Lấy mẫu siêu nhanh chu kỳ `6 ms`, tự động nhận diện cực tính băng dính đen (nhóm thiểu số 1–2 mắt), khóa tâm vào mắt giữa `S3 (GPIO21)`, tự xoay phục hồi mất vạch trong `750 ms` và hỗ trợ cài đặt hành trình theo mét (`1 m – vô hạn`).
- **Radar siêu âm 3 hướng chống va chạm (`HC-SR04` + `Servo SG90`):** Quét liên tục chu kỳ `45 ms` (không có điểm mù gần `< 2 cm`); phanh dừng tức thời ở cự ly `≤ 28 cm`, xoay quét **Phải (30°) → Trái (150°) → Giữa (90°)**, chủ động lùi `300 ms` lấy góc rồi rẽ né sang bên trống (`> 34 cm`) và quay lại vạch, hoặc tự động lùi `650 ms` tìm lối thoát nếu bị bao quanh cả 3 phía.
- **Cơ cấu nâng hạ trục vít me T8 tự hãm (`JGY-370` + `BTS7960 43A`):** Nâng tải `1,0 kg` cao `15 cm` trong `5,1 giây`, tự khóa tải cơ khí khi ngắt điện, hỗ trợ nhấn giữ, nhích bước `0,3 giây` và bảo vệ phần mềm tự ngắt sau `12 giây`.
- **Giải thuật Eco-Power chống sụt áp BMS 3S:** Giới hạn xung `Max PWM = 190`, khởi động mềm (`RAMP_STEP_UP = 14`), trễ đảo chiều chống dòng ngược `85 ms`, khởi động so le 4 bánh `14 ms` và tự ngắt xung giữ Servo sau `360 ms`.
- **Ứng dụng Android CYBER-OS 5.0 (Java):** 3 màn hình chuyên biệt (*Cruise lái tay & Radar*, *Cài đặt & Giám sát Dò line 5 mắt*, *Forklift nâng hạ*), độ trễ điều khiển `30 – 60 ms`, tự dừng an toàn khi mất sóng (`Watchdog Failsafe`) kèm giao diện Web UI dự phòng nhúng sẵn trên ESP32.

---

## 🏗️ 2. Kiến trúc hệ thống & Sơ đồ nguyên lý

### Sơ đồ khối tổng thể
<p align="center">
  <img src="docs/images/Hinh_3_1_So_Do_Khoi_He_Thong.png" alt="Sơ đồ khối tổng thể hệ thống" width="90%">
</p>

### Sơ đồ nguyên lý đấu nối tín hiệu (ESP32 38 chân)
<p align="center">
  <img src="docs/images/Hinh_3_2_So_Do_Nguyen_Ly_Tin_Hieu.png" alt="Sơ đồ nguyên lý đấu nối ESP32 38 chân" width="92%">
</p>

### Sơ đồ phân phối nguồn động lực 12V, nguồn logic 5V/3,3V & tách nhánh GND
<p align="center">
  <img src="docs/images/Hinh_3_3_So_Do_Nguyen_Ly_Nguon.png" alt="Sơ đồ phân phối nguồn 12V 5V 3.3V" width="90%">
</p>

---

## 🔌 3. Bảng phân công chân ESP32 (38 chân)

| Module / Thiết bị | Chân trên Module | Chân ESP32 | Vai trò & Ghi chú kỹ thuật |
| :--- | :--- | :---: | :--- |
| **L298N #1 (Phía cột nâng)** | `IN1`, `IN2` / `IN3`, `IN4` | `GPIO13`, `12` / `GPIO27`, `14` | Bánh sau trái (`BL`) & sau phải (`BR`), giữ jumper `ENA/ENB`, PWM LEDC 1 kHz |
| **L298N #2 (Phía đầu line)** | `IN1`, `IN2` / `IN3`, `IN4` | `GPIO26`, `25` / `GPIO33`, `32` | Bánh trước trái (`FL`) & trước phải (`FR`), giữ jumper `ENA/ENB`, PWM LEDC 1 kHz |
| **BTS7960 43A (Nâng hạ)** | `RPWM`, `LPWM`, `R_EN/L_EN` | `GPIO18`, `GPIO19`, `3V3` | `GPIO18` nâng càng, `GPIO19` hạ càng; kéo động cơ tự hãm `JGY-370` + vít me `T8` |
| **HC-SR04 (Siêu âm)** | `TRIG` / `ECHO` | `GPIO5` / `GPIO17` | `ECHO` bắt buộc qua cầu chia áp **`1,8 kΩ / 3,3 kΩ`** hạ từ `5V` xuống **`3,23V`** |
| **Servo SG90 / MG90S** | `Signal` | `GPIO15` | PWM phần cứng `50 Hz` (16-bit, kênh 10), tự ngắt xung giữ sau `360 ms` |
| **TCRT5000L (5 mắt line)** | `OUT1` → `OUT5` | `GPIO34`, `35`, `21`, `22`, `23` | `S1` (trái ngoài) → `S3` (`GPIO21` khóa tâm) → `S5` (phải ngoài) |

> Chi tiết cách hàn bo xanh 2 hàng rào cái `1×19`, phân tách nguồn động lực và cầu chia áp xem tại [hardware/WIRING_GUIDE.md](hardware/WIRING_GUIDE.md) và [hardware/pinout_esp32_38pin.csv](hardware/pinout_esp32_38pin.csv).

---

## 🧠 4. Thuật toán cốt lõi & Giao diện điều khiển

<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs/images/Hinh_3_5_Luu_Do_Do_Line_5_Mat.png" alt="Lưu đồ bám băng dính đen 5 mắt" width="100%">
      <br><sub><b>Lưu đồ thuật toán bám vạch băng dính đen 5 mắt (TCRT5000L)</b></sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/images/Hinh_3_6_Luu_Do_Radar_Ne_Vat_Can.png" alt="Lưu đồ Radar siêu âm quét 3 hướng" width="100%">
      <br><sub><b>Lưu đồ Radar siêu âm 3 hướng & tự lùi khi bị bao quanh</b></sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="docs/images/Hinh_3_8_Giao_Dien_App_Cruise.png" alt="Giao diện Android Cruise và Dò line" width="100%">
      <br><sub><b>Ứng dụng Android CYBER-OS – Màn hình Di chuyển đa hướng & Radar</b></sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/images/Hinh_3_9_Giao_Dien_App_Forklift.png" alt="Giao diện Android Forklift Nâng hạ" width="100%">
      <br><sub><b>Ứng dụng Android CYBER-OS – Màn hình Nâng hạ hàng hóa (BTS7960)</b></sub>
    </td>
  </tr>
</table>

---

## 📡 5. Giao thức điều khiển HTTP REST API

ESP32 tự phát mạng Wi-Fi ở chế độ **SoftAP** (không cần Internet):
- **SSID:** `AGV_FORKLIFT_ROBOT`
- **IP Gateway:** `http://192.168.4.1` (Cổng `80`)

| Endpoint | Tham số / Lệnh | Chức năng |
| :--- | :--- | :--- |
| `GET /` | *(Không)* | Mở giao diện Web UI dự phòng trực tiếp trên trình duyệt |
| `GET /control?cmd=...` | `F`, `B`, `SL`, `SR`, `FL`, `FR`, `BL`, `BR`, `TL`, `TR`, `S` | Điều khiển 10 hướng Mecanum & dừng |
| `GET /control?cmd=...` | `U`, `D`, `SU`, `FJU`, `FJD` | Nâng/hạ giữ tay, dừng càng, nhích bước `0,3 s` |
| `GET /control?cmd=...` | `MODE_CRUISE`, `MODE_LINE`, `MODE_FORK` | Chuyển đổi chế độ & tự động đảo quy ước đầu xe |
| `GET /control?cmd=...` | `LINE_START:<mét>:<tốc_độ>:<pol>:<obs>`, `LINE_STOP` | Chạy / dừng bám băng dính đen tự động |
| `GET /control?cmd=...` | `SERVO:<góc>`, `SERVO_SCAN`, `SPEED:<20..100>`, `TRIM:<60..120>` | Xoay Servo, quét Radar 3 hướng, chỉnh tốc độ & cân lái |
| `GET /control?cmd=...` | `ESTOP`, `PING` | Dừng khẩn cấp toàn xe / duy trì nhịp tim Watchdog |
| `GET /status` | *(Trả về JSON)* | Đọc trạng thái 5 mắt `s:[s1..s5]`, khoảng cách `dist`, `distL`, `distR`, `lineDist` |

---

## 📊 6. Kết quả thực nghiệm đạt được

| Hạng mục kiểm nghiệm | Kết quả đo thực tế | Đánh giá |
| :--- | :--- | :---: |
| **Bám vạch băng dính đen (50% PWM)** | `10/10` đạt trên đường thẳng 3 m, cua trái & cua phải (`R ≥ 30 cm`); `9/10` trên đoạn đứt vạch | ✅ Đạt |
| **Phát hiện & xử lý vật cản (HC-SR04)** | Sai số đo `0 – 1 cm`; dừng tức thời ở `≤ 28 cm`; tự né hướng trống hoặc lùi khi bị bao quanh | ✅ Đạt |
| **Cơ cấu nâng hạ (JGY-370 + BTS7960)** | Nâng tải `1,0 kg` cao `15 cm` trong `5,1 s` (hạ `4,3 s`), tự hãm giữ tải không tụt | ✅ Đạt |
| **Điều khiển qua Wi-Fi App Android** | Lệnh lái `46/46`, nâng hạ `23/23`, đổi chế độ `17/17`, dừng an toàn mất sóng `20/20` (độ trễ `30–60 ms`) | ✅ Đạt |
| **Thời gian hoạt động Pin 3S2P** | `65 phút` chạy không tải liên tục; `48 phút` hỗn hợp có tải `1 kg` + nâng hạ + dò line | ✅ Đạt |

---

## 📁 7. Cấu trúc thư mục mã nguồn

```text
agv-mecanum-forklift-esp32/
├── firmware/
│   ├── platformio/                     # Dự án PlatformIO (VS Code) cho ESP32 38 chân
│   │   ├── platformio.ini
│   │   └── src/main.cpp
│   └── arduino-ide/
│       └── AGVForklift_ESP32/
│           └── AGVForklift_ESP32.ino   # Bản đồng bộ nạp nhanh bằng Arduino IDE
├── android-app/                        # Mã nguồn ứng dụng Android CYBER-OS 5.0 (Java / Gradle)
├── hardware/
│   ├── pinout_esp32_38pin.csv          # Bảng chân GPIO chuẩn CSV
│   └── WIRING_GUIDE.md                 # Hướng dẫn đấu nối & phân tách nguồn 12V/5V/3,3V
├── docs/
│   ├── Bao_Cao_Do_An_2_Hoan_Chinh.docx # Quyển Báo cáo Đồ án 2 hoàn chỉnh (48 trang)
│   └── images/                         # Toàn bộ sơ đồ khối, sơ đồ nguyên lý, lưu đồ & ảnh App
├── releases/
│   └── AGVForkliftController_V5.0_DoLine5Mat_NeVatCan.apk
├── LICENSE
└── README.md
```

---

## 🚀 8. Hướng dẫn nạp code & cài đặt nhanh

### Nạp Firmware cho ESP32 (38 chân)
> ⚠️ **Lưu ý quan trọng:** Trước khi cắm cáp USB nạp code từ máy tính, hãy tắt công tắc pin và rút cách ly nguồn VIN/tải 5 V trên bo xanh để tránh lỗi quá dòng cổng USB (`Code 43`).

- **Cách 1 – PlatformIO (VS Code):**
  ```bash
  cd firmware/platformio
  pio run --target upload
  pio device monitor -b 115200
  ```
- **Cách 2 – Arduino IDE:**
  1. Mở tệp `firmware/arduino-ide/AGVForklift_ESP32/AGVForklift_ESP32.ino`.
  2. Chọn bo mạch: **ESP32 Dev Module** và cổng `COM` tương ứng.
  3. Nhấn **Upload** để nạp chương trình.

### Cài đặt & biên dịch ứng dụng Android
- **Cài đặt nhanh:** Tải và cài trực tiếp tệp [AGVForkliftController_V5.0_DoLine5Mat_NeVatCan.apk](releases/AGVForkliftController_V5.0_DoLine5Mat_NeVatCan.apk) lên điện thoại Android.
- **Biên dịch từ mã nguồn:** Mở thư mục `android-app/` bằng **Android Studio** hoặc chạy:
  ```bash
  cd android-app
  ./gradlew assembleDebug
  ```
- **Kết nối xe:** Bật công tắc nguồn xe → trên điện thoại kết nối Wi-Fi **`AGV_FORKLIFT_ROBOT`** → mở ứng dụng **AGV Forklift** (địa chỉ mặc định `192.168.4.1:80`).

---

## 👥 9. Nhóm thực hiện & Thông tin học phần

- **Trường:** Đại học Kinh tế – Kỹ thuật Công nghiệp (UNETI) – Khoa Điện tử
- **Học phần:** Đồ án 2 | **Lớp:** `DHDT17A1HN`
- **Giảng viên hướng dẫn:** ThS. Trần Thị Thu Hường
- **Nhóm sinh viên thực hiện:**
  1. **Bùi Đức Minh Châu**
  2. **Đỗ Văn Chỉnh**
  3. **Bùi Đức Anh**

---

<div align="center">
  <sub>Phát hành theo giấy phép <a href="LICENSE">MIT License</a> © 2026 – Nhóm Đồ án 2 DHDT17A1HN (UNETI).</sub>
</div>
