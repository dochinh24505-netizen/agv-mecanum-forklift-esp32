<div align="center">

<img src="docs/images/app_logo.png" alt="AGV Mecanum Forklift App Logo" width="120">

# 🤖 AGV Mecanum Forklift – ESP32 Autonomous Warehouse Robot

### *Thiết kế và xây dựng xe tự hành vận chuyển hàng sử dụng ESP32 và điều khiển qua ứng dụng điện thoại*

[![Platform](https://img.shields.io/badge/MCU-ESP32%20DevKit%20V1%20(38--Pin)-0078D7?style=for-the-badge&logo=espressif&logoColor=white)](https://www.espressif.com/)
[![Framework](https://img.shields.io/badge/Firmware-Arduino%20%7C%20PlatformIO-00979D?style=for-the-badge&logo=platformio&logoColor=white)](firmware/)
[![Android](https://img.shields.io/badge/App-Android%20Java%20(V10.0)-3DDC84?style=for-the-badge&logo=android&logoColor=white)](android-app/)
[![Wi-Fi](https://img.shields.io/badge/Control-Wi--Fi%20SoftAP%20HTTP%2FJSON-6D28D9?style=for-the-badge&logo=wifi&logoColor=white)](#5-giao-thức-điều-khiển-http-rest-api)
[![License](https://img.shields.io/badge/License-MIT-F59E0B?style=for-the-badge)](LICENSE)

**Đồ án 2 – Khoa Điện tử và Kỹ thuật máy tính – Trường Đại học Kinh tế – Kỹ thuật Công nghiệp (UNETI)**  
*Lớp: DHDT17A1HN | Năm học: 2026*

[📥 Tải Ứng dụng Android (APK V10.0)](releases/AGVForkliftController_V10.0_Hang.apk) ·
[📄 Báo cáo Đồ án 2 Nhóm 2 (.docx)](docs/Bao_Cao_Do_An_2_Nhom_2.docx) ·
[🔌 Sơ đồ đấu nối phần cứng](hardware/WIRING_GUIDE.md) ·
[💻 Mã nguồn ESP32](firmware/platformio/src/main.cpp)

</div>

---

## 📌 1. Tổng quan dự án

**AGV Mecanum Forklift** là nguyên mẫu xe nâng tự hành vận chuyển hàng hóa sử dụng vi điều khiển **ESP32 DevKit V1 (38 chân)** đặt trên khung hợp kim nhôm, kết hợp **bốn bánh đa hướng Mecanum**, **thanh cảm biến bám vạch hồng ngoại năm mắt TCRT5000L**, **cụm Radar siêu âm HC-SR04 gắn trên động cơ Servo MG90S**, **cơ cấu nâng hạ trục vít me T8 qua khớp nối Cardan** (động cơ tự hãm **Aslong JGY-370** + mạch công suất **BTS7960 43A**), và **ứng dụng điều khiển Android** kết nối trực tiếp qua Wi-Fi SoftAP.

### ✨ Tính năng kỹ thuật chính
- **Di chuyển đa hướng 10 chế độ:** Tiến, lùi, trượt ngang trái/phải, đi chéo 4 hướng và xoay tại chỗ trên bốn bánh Mecanum góc con lăn `45°` dẫn động bởi hai mạch cầu H **L298N**. Đi thẳng/lùi giữ 4 bánh cân bằng `100%` (`PWM ≥ 130–142`, `max 248`); riêng **khi trượt ngang (`SL`/`SR`) tự tăng xung 2 bánh đầu dò line (`M2/M3 = 248 PWM`) so với đầu nâng (`M0/M1 = 215–224 PWM`)** để kéo đồng bộ đối trọng cân bằng xe; lái thủ công hoàn toàn tự do không bị khóa bởi cảm biến vật cản.
- **Tự động bám vạch dẫn đường PID & Chu trình nâng hạ tự động (`TCRT5000L` 5 mắt):** Lấy mẫu cảm biến `1.000 Hz` (lọc đa số 5 mẫu), điều khiển PID `200 Hz` (`Kp = 58`, `Ki = 3,5`, `Kd = 26`). Khi gặp **vạch ngang 5 mắt (`11111`)** tự động **xoay `180°`** tới khi bắt lại vạch $\rightarrow$ **hạ càng chạm công tắc DƯỚI (`GPIO16`)** $\rightarrow$ **lùi xỏ càng vào pallet** $\rightarrow$ **nâng chạm công tắc TRÊN (`GPIO21`)** $\rightarrow$ bám line chở hàng về điểm đầu $\rightarrow$ tự **hạ chạm DƯỚI (`GPIO16`)** và tiến rút càng kết thúc hành trình.
- **Radar siêu âm 5 góc chống góc khuất & Né vật cản Side-Step (`HC-SR04` + `Servo MG90S`):** Khi gặp vật cản `≤ 28 cm` tự dừng cảnh báo **2 giây** (kêu còi + nháy 2 đèn đỏ `GPIO4`), quét **5 góc** (**Phải `20°/55°` → Trái `125°/160°` → Giữa `90°`**) kèm xác minh bên chọn (`> 38 cm`), ưu tiên tuyệt đối hướng trống thực sự; nếu vướng góc trong lúc né tự lùi thẳng ra tìm góc trống mới rồi trượt ngang `Side-Step` về đúng tâm `S3`.
- **Cơ cấu nâng hạ trục vít me `T8` tự hãm (`JGY-370` + `BTS7960 43A`):** Đạt **tải trọng thực tế ổn định `0,7 kg`** trên chiều cao nâng `15 cm` trong `5,2 giây` (so với mục tiêu thiết kế ban đầu `1,0 kg`), khởi động mềm `PWM 135 → 238`, tự hãm cơ khí giữ tải khi ngắt điện, tự ngắt bảo vệ sau `18 giây` và trang bị **2 công tắc hành trình KW12-3** ở hai đầu trên/dưới (`GPIO21` / `GPIO16`, `INPUT_PULLUP`, lọc dội `20 ms`) tự động dừng và khóa chiều chạm đỉnh/đáy trong khi vẫn cho phép chạy chiều ngược lại.
- **Tách biệt nhánh nguồn động lực và điều khiển (Star-GND):** Dùng **hai bộ pin 3S** riêng biệt (mỗi bộ 3 cell `18650 – 2.600 mAh` + mạch bảo vệ `BMS 3S 20A`): bộ số 1 cấp riêng `+12 V` cho bốn bánh xe, bộ số 2 cấp **BTS7960** và mạch hạ áp **XL4016 (`5,00 VDC`)** nuôi khối điều khiển; đường âm `GND` nối chung tại một điểm chuẩn hình sao.
- **Học và phát lại hành trình lưu Flash NVS (`Train Hybrid`) & App Android:** Lưu tối đa `3 Slot` (tối đa `50 bước/slot`) trong bộ nhớ Flash NVS ESP32; ứng dụng Android Java điều khiển qua HTTP với 6 cấp tốc độ (`20% – 100%`), nút dừng khẩn cấp `ESTOP` và cơ chế tự dừng khi mất kết nối.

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

### Sơ đồ tách nhánh nguồn động lực 12V, nguồn điều khiển 5V/3,3V & Mass hình sao
<p align="center">
  <img src="docs/images/Hinh_3_3_So_Do_Nguyen_Ly_Nguon.png" alt="Sơ đồ phân phối nguồn 12V 5V 3.3V" width="90%">
</p>

---

## 🔌 3. Bảng phân công chân ESP32 (38 chân)

| Module / Thiết bị | Chân trên Module | Chân ESP32 | Vai trò & Ghi chú kỹ thuật |
| :--- | :--- | :---: | :--- |
| **L298N #1 (Phía cột nâng)** | `IN1`, `IN2` / `IN3`, `IN4` | `GPIO12`, `13` / `GPIO27`, `14` | Bánh sau trái (`BL`) & sau phải (`BR`), giữ jumper `ENA/ENB`, PWM `1 kHz` |
| **L298N #2 (Phía đầu line)** | `IN1`, `IN2` / `IN3`, `IN4` | `GPIO26`, `25` / `GPIO33`, `32` | Bánh trước trái (`FL`) & trước phải (`FR`), giữ jumper `ENA/ENB`, PWM `1 kHz` |
| **BTS7960 43A (Nâng hạ)** | `RPWM`, `LPWM`, `R_EN/L_EN` | `GPIO18`, `GPIO19`, `3V3` | `GPIO18` nâng càng, `GPIO19` hạ càng; kéo trục vít me `T8` qua **JGY-370** |
| **Công tắc hành trình (Nâng hạ)** | `C` / `NO` (`KW12-3`) | `GPIO21` (Trên) / `GPIO16` (Dưới) | `INPUT_PULLUP` (chạm = `LOW`, chống dội `20 ms`); tự dừng & khóa chiều chạm đỉnh/đáy |
| **HC-SR04 (Siêu âm)** | `TRIG` / `ECHO` | `GPIO5` / `GPIO17` | `ECHO` qua cầu chia áp **`1 kΩ / 2 kΩ`** hạ từ `5 V` xuống **`~3,33 V`** |
| **Servo MG90S (Radar)** | `Signal` | `GPIO15` | PWM phần cứng `50 Hz` (16-bit, kênh 10), tự ngắt xung giữ sau `360 ms` |
| **TCRT5000L (5 mắt line)** | `OUT1` → `OUT5` | `GPIO34`, `35`, `36 (SP)`, `22`, `23` | `S1` (trái ngoài) → `S3` (`GPIO36/SP` khóa tâm) → `S5` (phải ngoài) |
| **Còi cảnh báo & Đèn** | `Buzzer (+)` / `LED (+)` | `GPIO4` / `GPIO2` | Cảnh báo khi phanh vật cản và chiếu sáng |

> Chi tiết đấu nối và phân tách nhánh nguồn xem tại [hardware/WIRING_GUIDE.md](hardware/WIRING_GUIDE.md) và [hardware/pinout_esp32_38pin.csv](hardware/pinout_esp32_38pin.csv).

---

## 🧠 4. Lưu đồ thuật toán & Giao diện điều khiển

<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs/images/Hinh_3_5_Luu_Do_Do_Line_5_Mat.png" alt="Lưu đồ bám vạch PID 5 mắt" width="100%">
      <br><sub><b>Lưu đồ thuật toán bám vạch PID 3 khâu với 5 mắt TCRT5000L</b></sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/images/Hinh_3_6_Luu_Do_Radar_Ne_Vat_Can.png" alt="Lưu đồ Radar né vật cản vòng cung" width="100%">
      <br><sub><b>Lưu đồ Radar siêu âm quét 3 hướng & né vật cản vòng cung</b></sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="docs/images/Hinh_3_8_Giao_Dien_App_Cruise.png" alt="Giao diện Android Cruise" width="100%">
      <br><sub><b>Ứng dụng Android – Chế độ lái đa hướng & giám sát Radar</b></sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/images/Hinh_3_9_Giao_Dien_App_Forklift.png" alt="Giao diện Android Forklift" width="100%">
      <br><sub><b>Ứng dụng Android – Chế độ nâng hạ hàng hóa BTS7960</b></sub>
    </td>
  </tr>
</table>

---

## 📡 5. Giao thức điều khiển HTTP REST API

ESP32 phát Wi-Fi ở chế độ **SoftAP** độc lập:
- **SSID:** `AGV_FORKLIFT_ROBOT`
- **Địa chỉ Gateway:** `http://192.168.4.1` (Cổng `80`)

| Endpoint | Tham số / Lệnh | Chức năng |
| :--- | :--- | :--- |
| `GET /` | *(Không)* | Mở giao diện Web UI dự phòng trên trình duyệt |
| `GET /control?cmd=...` | `F`, `B`, `SL`, `SR`, `FL`, `FR`, `BL`, `BR`, `TL`, `TR`, `S` | Điều khiển 10 hướng Mecanum và dừng |
| `GET /control?cmd=...` | `U`, `D`, `SU`, `FJU`, `FJD`, `INV_FORK` | Nâng/hạ giữ tay, dừng giữ tải, nhích bước `0,3 s`, đảo chiều logic |
| `GET /control?cmd=...` | `MODE_CRUISE`, `MODE_LINE`, `MODE_FORK`, `MODE_TRAIN` | Chuyển đổi 4 chế độ và đảo quy ước đầu xe |
| `GET /control?cmd=...` | `LINE_START:<mét>:<tốc_độ>:<pol>:<obs>`, `LINE_STOP`, `LINE_PID:<kp>:<ki>:<kd>` | Chạy/dừng bám vạch PID và tinh chỉnh trực tuyến hệ số PID |
| `GET /control?cmd=...` | `SERVO:<góc>`, `SERVO_SCAN`, `SPEED:<20..100>`, `POWER:<0..2>`, `HORN`, `LIGHT` | Điều khiển Radar Servo, tốc độ, mức lực `ECO/3KG/TURBO`, còi, đèn |
| `GET /control?cmd=...` | `TRAIN_SLOT:<1..3>`, `TRAIN_REC_START/STOP`, `TRAIN_SAVE`, `TRAIN_PLAY`, `TRAIN_CLEAR` | Ghi, lưu và phát lại chu trình tự hành trong bộ nhớ Flash NVS |
| `GET /control?cmd=...` | `ESTOP`, `PING` | Dừng khẩn cấp toàn hệ thống / duy trì nhịp tim Watchdog |
| `GET /status` | *(JSON)* | Đọc trạng thái 5 mắt line, khoảng cách siêu âm, góc Servo, quãng đường và trạng thái 2 công tắc hành trình (`limUp`, `limDn`) |

---

## 📊 6. Kết quả thực nghiệm đạt được

| Hạng mục kiểm nghiệm | Kết quả đo thực tế | Đánh giá |
| :--- | :--- | :---: |
| **Bám vạch PID 5 mắt (50 lượt)** | `10/10` đạt ở tốc độ `20%` và `35%` (thẳng `3 m` và cua `R ≥ 30 cm`); `9/10` ở tốc độ `50%` (tỉ lệ chung `98%`) | ✅ Đạt |
| **Phát hiện & né vật cản (HC-SR04)** | Sai số đo `±0,5 – 0,8 cm`; phanh ở `≤ 28 cm`, quét 3 hướng và đi vòng cung né hoặc tự lùi thoát góc hẹp | ✅ Đạt |
| **Cơ cấu nâng hạ (JGY-370 + BTS7960)** | Mục tiêu thiết kế `1,0 kg`; **đạt thực tế ổn định `0,7 kg`** nâng cao `15 cm` trong `5,2 s` (hạ `4,4 s`), tự hãm giữ tải | ✅ Đạt `0,7 kg` |
| **Độ trễ Wi-Fi App Android (RTT)** | Đo qua `System.nanoTime()`: `28 – 56 ms` (trung bình `34 – 44 ms` ở `≤ 18 m`); mất kết nối tự dừng trong `< 0,3 s` | ✅ Đạt |
| **Thời gian chạy 2 bộ pin 3S tách nhánh** | `65 phút` chạy cơ bản không tải (`1,4 A`); `48 phút` vận hành hỗn hợp có tải `0,7 kg` (`1,9 A`) | ✅ Đạt |
| **Train Hybrid lưu Flash NVS (3 Slot)** | `5/5` đạt ở mỗi kịch bản (14–22 bước), giữ nguyên dữ liệu sau khi tắt nguồn hoàn toàn `5 phút` | ✅ Đạt |

---

## 📁 7. Cấu trúc thư mục mã nguồn

```text
agv-mecanum-forklift-esp32/
├── firmware/
│   ├── platformio/                      # Dự án PlatformIO cho ESP32 DevKit V1 (38 chân)
│   │   ├── platformio.ini
│   │   └── src/main.cpp
│   └── arduino-ide/
│       └── AGVForklift_ESP32/
│           └── AGVForklift_ESP32.ino    # Mã nguồn đồng bộ biên dịch bằng Arduino IDE
├── android-app/                         # Mã nguồn ứng dụng Android (Java / Gradle)
├── hardware/
│   ├── pinout_esp32_38pin.csv           # Bảng phân công chân GPIO định dạng CSV
│   └── WIRING_GUIDE.md                  # Hướng dẫn đấu nối phần cứng & tách nhánh nguồn
├── docs/
│   ├── Bao_Cao_Do_An_2_Nhom_2.docx      # Quyển Báo cáo Đồ án 2 hoàn chỉnh sau chỉnh sửa
│   └── images/                          # Sơ đồ khối, sơ đồ nguyên lý, lưu đồ thuật toán & App
├── releases/
│   └── AGVForkliftController_V10.0_Hang.apk
├── LICENSE
└── README.md
```

---

## 🚀 8. Hướng dẫn nạp firmware & cài đặt ứng dụng

### Nạp firmware cho ESP32 DevKit V1 (38 chân)
> ⚠️ **Lưu ý:** Trước khi cắm cáp USB nạp chương trình, hãy tắt cả hai công tắc pin và rút ESP32 khỏi tải ngoài (hoặc ngắt nguồn `VIN 5 V`) để tránh sụt áp cổng USB; giữ nút **BOOT** khoảng 2 giây nếu nạp chưa nhận bo.

- **Cách 1 — PlatformIO (VS Code):**
  ```bash
  cd firmware/platformio
  pio run --target upload
  pio device monitor -b 115200
  ```
- **Cách 2 — Arduino IDE:**
  1. Mở tệp `firmware/arduino-ide/AGVForklift_ESP32/AGVForklift_ESP32.ino`.
  2. Chọn bo mạch **ESP32 Dev Module** và đúng cổng `COM`.
  3. Nhấn **Upload** để nạp firmware.

### Cài đặt ứng dụng Android
- **Cài nhanh từ APK:** Tải và cài đặt tệp [AGVForkliftController_V10.0_Hang.apk](releases/AGVForkliftController_V10.0_Hang.apk).
- **Biên dịch từ mã nguồn:** Mở thư mục `android-app/` bằng **Android Studio** hoặc chạy:
  ```bash
  cd android-app
  ./gradlew assembleDebug
  ```
- **Kết nối vận hành:** Bật công tắc nguồn xe → kết nối điện thoại vào Wi-Fi **`AGV_FORKLIFT_ROBOT`** → mở ứng dụng **AGV Forklift** (mặc định `192.168.4.1:80`).

---

## 👥 9. Nhóm thực hiện & Thông tin học phần

- **Trường:** Đại học Kinh tế – Kỹ thuật Công nghiệp (UNETI) – **Khoa Điện tử và Kỹ thuật máy tính**
- **Học phần:** Đồ án 2 | **Lớp:** `DHDT17A1HN`
- **Giảng viên hướng dẫn:** TS. Trần Thị Thu Hường
- **Nhóm sinh viên thực hiện:**
  1. **Bùi Đức Minh Châu**
  2. **Đỗ Văn Chỉnh**
  3. **Bùi Đức Anh**

---

<div align="center">
  <sub>Phát hành theo giấy phép <a href="LICENSE">MIT License</a> © 2026 – Nhóm Đồ án 2 DHDT17A1HN (UNETI).</sub>
</div>
