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
*Lớp: DHDT17A1HN | Hà Nội, tháng 11 năm 2026*

[📥 Tải Ứng dụng Android (APK mới nhất)](releases/AGVForkliftController_V10.0_Hang.apk) ·
[📄 Báo cáo Đồ án 2 Nhóm 2 (.docx)](docs/Bao_Cao_Do_An_2_Nhom_2.docx) ·
[🔌 Sơ đồ đấu nối phần cứng](hardware/WIRING_GUIDE.md) ·
[💻 Mã nguồn ESP32](firmware/platformio/src/main.cpp)

</div>

---

## 📌 1. Tổng quan dự án

**AGV Mecanum Forklift** là nguyên mẫu xe nâng tự hành vận chuyển hàng hóa sử dụng vi điều khiển **ESP32 DevKit V1 (38 chân)** đặt trên khung hợp kim nhôm, kết hợp **bốn bánh đa hướng Mecanum** dẫn động bởi **bốn động cơ giảm tốc DC 9V** qua hai mạch cầu H **L298N**, **thanh cảm biến bám vạch hồng ngoại năm mắt TCRT5000L**, **cụm Radar siêu âm HC-SR04 gắn trên động cơ Servo MG90S**, **cơ cấu nâng hạ trục vít me T8 qua khớp nối Cardan** (động cơ tự hãm **Aslong JGY-370** + mạch công suất **BTS7960 43A** + hai công tắc hành trình **KW11-N**), **còi Buzzer 5V chủ động**, và **ứng dụng điều khiển Android** kết nối trực tiếp qua Wi-Fi SoftAP.

<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs/images/Hinh_4_1_Mo_Hinh_Xe_1.png" alt="Mô hình xe AGV góc chính diện cột nâng" width="85%">
      <br><sub><b>Mô hình xe tự hành hoàn chỉnh – Góc chính diện cột nâng</b></sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/images/Hinh_4_1_Mo_Hinh_Xe_2.png" alt="Mô hình xe AGV góc ngang thân xe" width="85%">
      <br><sub><b>Mô hình xe tự hành hoàn chỉnh – Góc ngang thân xe & bánh Mecanum</b></sub>
    </td>
  </tr>
</table>

### ✨ Tính năng kỹ thuật chính
- **Di chuyển đa hướng 10 chế độ & 3 mức cân bằng lực bánh (`POWER_1 / 2 / 3`):** Tiến, lùi, trượt ngang trái/phải, đi chéo 4 hướng và xoay tại chỗ trên 4 bánh Mecanum góc con lăn `45°` (4× động cơ giảm tốc **DC 9V** qua 2× **L298N**, 8 kênh LEDC PWM `1.000 Hz`). Hỗ trợ chọn nhanh **3 mức cân bằng lực**:
  - **Mức 1 (`POWER_1`):** 2 bánh phía đầu dò line (`M2, M3`) siêu mạnh (`248 PWM`), 2 bánh đầu nâng bình thường.
  - **Mức 2 (`POWER_2` – mặc định):** Cả 4 bánh quay lực đều nhau `100%`.
  - **Mức 3 (`POWER_3`):** 2 bánh phía đầu nâng hạ (`M0, M1`) siêu mạnh (`248 PWM`), 2 bánh đầu dò line bình thường.
- **Tự động bám vạch PID 5 mắt & Chu trình tự hành nâng/trả hàng 180° (`Đến nơi → Nâng hàng → Trả hàng`):**
  - Lấy mẫu 5 mắt **TCRT5000L** tần số `1.000 Hz` (lọc đa số 5 mẫu), điều khiển PID ba khâu `200 Hz` (`Kp = 58`, `Ki = 3,5`, `Kd = 26`), vừa bám line vừa ghi nhớ quãng đường hành trình.
  - Tới cuối line chạm **vạch ngang 5 mắt (`S1..S5 = 1`)** → xe **tự nhận diện trạm lấy hàng và tự động quay chậm `180°`**, vừa bắt lại line lập tức dừng đợi xếp hàng và cho phép người lái điều khiển tay xỏ càng vào pallet (đồng thời vẫn có thể chủ động bấm **`Đến nơi` (`LINE_ARRIVED`)** trên App bất kỳ lúc nào).
  - Bấm **`Nâng hàng` (`LINE_LIFT_GO`)** → nâng liên tục chạm công tắc hành trình trên (`GPIO21`) → tự động chuyển đầu cảm biến bám line về điểm đầu (bỏ qua vạch ngang 5 mắt khi đang chở hàng).
  - Tới điểm đầu bấm **`Trả hàng` (`LINE_UNLOAD_GO`)** → quay chậm `180°` gặp line dừng → hạ càng chạm công tắc hành trình dưới (`GPIO16`) → tự động lùi rút càng `~0,5 m` kết thúc hành trình.
- **Radar siêu âm né vật cản theo quỹ đạo vòng cung (`HC-SR04` + `Servo MG90S`):** Phát hiện vật cản `≤ 28 cm` (xác nhận 2 mẫu liên tiếp sau lọc trung vị 3 mẫu) → dừng cảnh báo **2 giây** kèm còi **Buzzer 5V chủ động (`GPIO4`)** → nếu vật cản rời đi (`> 28 cm`) thì đi tiếp; nếu vẫn chắn đường thì Servo quét hai bên rộng (`20°` Phải / `160°` Trái) tìm hướng thông thoáng (`> 28 cm`) → **di chuyển theo quỹ đạo vòng cung xoay 4 bánh chủ động (`driveObsPivot`)** vượt qua vật cản rồi cắt chéo tìm lại vạch đen, căn tâm `S3` tiếp tục bám line PID *(duy trì siêu âm `90°` bảo vệ chống đâm tường `≤ 18 cm` xuyên suốt mọi pha tiến)*.
- **Cơ cấu nâng hạ trục vít me `T8` tự hãm (`JGY-370 90 RPM` + `BTS7960 43A` + `KW11-N`):** Nâng **ổn định tải trọng `1,0 kg`** trên chiều cao `15 cm` trong **`15,0 giây`** (hạ **`14,0 giây`**; không tải `12,5 s / 12,0 s`), khởi động mềm LEDC `PWM 225 → 255` (nâng) / `190 → 250` (hạ), tự hãm cơ khí giữ tải chắc chắn khi ngắt điện, bảo vệ bằng **2 công tắc hành trình KW11-N** (`GPIO21` Trên / `GPIO16` Dưới, lọc chống dội `20 ms`) và giới hạn bảo vệ thời gian `35 giây`.
- **Tách biệt 2 khối pin 3S & Mass chung hình sao (Star-GND):** Dùng **hai bộ pin 3S** riêng biệt (`3 × 18650 – 2.600 mAh` + `BMS 3S 20A CA-3S-20A`): bộ số 1 cấp riêng `+12 V` cho 4 bánh xe (`2×L298N`), bộ số 2 cấp **BTS7960** và mạch hạ áp **XL4016 (`5,00 VDC`)** nuôi ESP32/cảm biến; đạt `65 phút` chạy cơ bản và `48 phút` vận hành hỗn hợp có tải `1,0 kg` không sụt áp reset ESP32.
- **Học và phát lại hành trình lưu Flash NVS (`Train Hybrid`) & App Android:** Lưu bền vững `3 Slot` (tối đa `50 bước/slot`) trong bộ nhớ Flash NVS ESP32; ứng dụng Android Java điều khiển qua HTTP (`192.168.4.1:80`, RTT `34–44 ms`), nút `Đến nơi / Nâng hàng / Trả hàng`, chọn 3 mức lực bánh, `ESTOP`, dừng chủ động `< 0,3 s` và Watchdog Failsafe tự ngắt toàn bộ xung PWM sau **`2 s`** khi mất sóng Wi-Fi đột ngột.

---

## 🏗️ 2. Kiến trúc hệ thống & Sơ đồ nguyên lý

### Sơ đồ khối tổng thể 4 tầng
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
| **L298N #1 (Phía cột nâng)** | `IN1`, `IN2` / `IN3`, `IN4` | `GPIO12`, `13` / `GPIO27`, `14` | Bánh sau trái (`BL`) & sau phải (`BR`), 4× DC 9V, giữ jumper `ENA/ENB`, PWM `1 kHz` |
| **L298N #2 (Phía đầu line)** | `IN1`, `IN2` / `IN3`, `IN4` | `GPIO26`, `25` / `GPIO33`, `32` | Bánh trước trái (`FL`) & trước phải (`FR`), giữ jumper `ENA/ENB`, PWM `1 kHz` |
| **BTS7960 43A (Nâng hạ)** | `RPWM`, `LPWM`, `VCC/R_EN/L_EN` | `GPIO18`, `GPIO19`, `3V3` | `GPIO18` nâng càng, `GPIO19` hạ càng; kéo trục vít me `T8` qua **JGY-370** |
| **Công tắc hành trình (`KW11-N`)** | `1 (COM)` / `3 (NO)` | `GPIO21` (Trên) / `GPIO16` (Dưới) | `INPUT_PULLUP` (chạm = `LOW`, chống dội `20 ms`); tự dừng & khóa chiều chạm đỉnh/đáy |
| **HC-SR04 (Siêu âm)** | `TRIG` / `ECHO` | `GPIO5` / `GPIO17` | `ECHO` qua cầu chia áp **`1 kΩ / 2 kΩ`** hạ từ `5 V` xuống **`~3,33 V`** |
| **Servo MG90S (Radar)** | `Signal` | `GPIO15` | PWM phần cứng `50 Hz` (16-bit, kênh 10), tự ngắt xung giữ sau `360 ms` |
| **TCRT5000L (5 mắt line)** | `OUT1` → `OUT5` | `GPIO34`, `35`, `36 (SP)`, `22`, `23` | `S1` (trái ngoài) → `S3` (`GPIO36/SP` khóa tâm) → `S5` (phải ngoài) |
| **Còi Buzzer 5V chủ động & Đèn LED** | `Buzzer (+)` / `LED (+)` | `GPIO4` / `GPIO2` | Khóa `LOW` khi khởi động; cảnh báo vật cản/E-STOP và chiếu sáng |

> Chi tiết đấu nối và phân tách nhánh nguồn xem tại [hardware/WIRING_GUIDE.md](hardware/WIRING_GUIDE.md) và [hardware/pinout_esp32_38pin.csv](hardware/pinout_esp32_38pin.csv).

---

## 🧠 4. Lưu đồ thuật toán & Giao diện điều khiển

<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs/images/Hinh_3_4_Luu_Do_Chuong_Trinh_Chinh.png" alt="Lưu đồ chương trình chính ESP32" width="100%">
      <br><sub><b>Hình 3.4. Lưu đồ thuật toán chương trình chính trên ESP32</b></sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/images/Hinh_3_5_Luu_Do_Do_Line_5_Mat.png" alt="Lưu đồ bám vạch PID 5 mắt" width="100%">
      <br><sub><b>Hình 3.5. Lưu đồ thuật toán bám line PID 5 mắt TCRT5000L</b></sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="docs/images/Hinh_3_6_Luu_Do_Radar_Ne_Vat_Can.png" alt="Lưu đồ né vật cản và tự hành 180 độ" width="100%">
      <br><sub><b>Hình 3.6. Lưu đồ tránh vật cản & tự hành nâng trả hàng 180°</b></sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/images/Hinh_3_7_Luu_Do_Nang_Ha.png" alt="Lưu đồ điều khiển cơ cấu nâng hạ" width="100%">
      <br><sub><b>Hình 3.7. Lưu đồ điều khiển cơ cấu nâng hạ (BTS7960 & KW11-N)</b></sub>
    </td>
  </tr>
  <tr>
    <td align="center" colspan="2">
      <img src="docs/images/Hinh_3_8_Luu_Do_Train_Hybrid.png" alt="Lưu đồ Học và Phát lại hành trình lưu Flash" width="75%">
      <br><sub><b>Hình 3.8. Lưu đồ hệ thống học và phát lại hành trình lưu Flash NVS (Train Hybrid)</b></sub>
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
| `GET /control?cmd=...` | `LINE_START:<mét>:<tốc_độ>:<pol>:<obs>`, `LINE_STOP`, `KP/KI/KD:<val>` | Chạy/dừng bám vạch PID và tinh chỉnh trực tuyến hệ số PID |
| `GET /control?cmd=...` | `LINE_ARRIVED`, `LINE_LIFT_GO`, `LINE_UNLOAD_GO`, `CARGO_CANCEL` | Chu trình tự hành `Đến nơi (180°)` → `Nâng hàng (D21 & về đầu)` → `Trả hàng (D16 & lùi 0,5 m)` |
| `GET /control?cmd=...` | `POWER_1`, `POWER_2`, `POWER_3`, `SPEED:<20..100>`, `SERVO_SCAN`, `HORN`, `LIGHT` | Chọn 3 mức cân bằng bánh xe, 6 cấp tốc độ, quét Radar, còi D4, đèn D2 |
| `GET /control?cmd=...` | `TRAIN_START:<1..3>`, `TRAIN_LINE_GO`, `TRAIN_SAVE`, `TRAIN_PLAY:<1..3>`, `TRAIN_CLEAR:<1..3>` | Ghi, lưu và phát lại chu trình tự hành trong bộ nhớ Flash NVS |
| `GET /control?cmd=...` | `ESTOP`, `PING` | Dừng khẩn cấp toàn hệ thống / duy trì nhịp tim Watchdog |
| `GET /status` | *(JSON)* | Trả về trạng thái 5 mắt line, khoảng cách siêu âm, góc Servo, `missionStage`, `savedDist`, `returnDist`, `powerLevel`, `limUp`, `limDn` |

---

## 📊 6. Kết quả thực nghiệm đạt được

| Hạng mục kiểm nghiệm | Kết quả đo thực tế | Đánh giá |
| :--- | :--- | :---: |
| **Bám vạch PID 5 mắt (50 lượt)** | `10/10` đạt ở tốc độ `20%` và `35%` (thẳng `3 m` và cua `R ≥ 30 cm`); `9/10` ở tốc độ `50%` (tỉ lệ chung `98%`) | ✅ Đạt |
| **Phát hiện & né vật cản (HC-SR04)** | `30/30` đạt (`100%`), sai số đo `±0,5 – 0,8 cm` (`15–50 cm`); dừng tại `≤ 28 cm`, quét `20°/160°` tìm hướng `> 28 cm` đi vòng cung né vật cản | ✅ Đạt |
| **Cơ cấu nâng hạ (JGY-370 90 RPM + BTS7960)** | `30/30` chu kỳ đạt (`100%`), **nâng ổn định `1,0 kg`** lên `15 cm` (sai số `≤ ±0,2 cm`) trong **`15,0 s`** (hạ `14,0 s`), tự hãm giữ tải & khóa biên `KW11-N` | ✅ Đạt |
| **Độ trễ Wi-Fi App Android (RTT)** | `28 – 56 ms` (trung bình `34 – 44 ms` trong bán kính `≤ 18 m`); dừng chủ động `< 0,3 s` và Watchdog mất sóng ngắt sau **`2 s`** | ✅ Đạt |
| **Thời gian chạy 2 bộ pin 3S tách nhánh** | `65 phút` chạy cơ bản không tải (`1,4 A`); `48 phút` vận hành hỗn hợp có tải `1,0 kg` (`1,9 A`) — nằm gọn trong chỉ tiêu `45 – 75 phút` | ✅ Đạt |
| **Train Hybrid lưu Flash NVS (3 Slot)** | `5/5` đạt ở mỗi kịch bản (14–22 bước), giữ nguyên dữ liệu sau khi tắt nguồn hoàn toàn `5 phút` | ✅ Đạt |
| **Tổng hợp sai số thực nghiệm (Mục 4.2.7)** | `109/110` lượt đạt (`99,1%`); độ lệch tâm `±3,2–4,8 mm`, sai số cự ly `±0,55 cm`, sai số hành trình nâng `≤ ±0,2 cm` (chênh lệch không đáng kể) | ✅ Đạt |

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
│   ├── Bao_Cao_Do_An_2_Nhom_2.docx      # Quyển Báo cáo Đồ án 2 hoàn chỉnh mới nhất
│   └── images/                          # Ảnh xe thực tế, sơ đồ khối, sơ đồ nguyên lý & lưu đồ thuật toán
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
- **Cách 2 — Arduino IDE (hỗ trợ cả ESP32 Core 2.x và Core 3.x / 4.x):**
  1. Mở tệp `firmware/arduino-ide/AGVForklift_ESP32/AGVForklift_ESP32.ino`.
  2. Chọn bo mạch **DOIT ESP32 DEVKIT V1** (hoặc **ESP32 Dev Module**) và đúng cổng `COM`.
  3. Nhấn **Upload** (giữ nút **BOOT** vài giây khi hiện `Connecting...`) để nạp firmware.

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
- **Nhóm sinh viên thực hiện (Nhóm 2):**
  1. **Bùi Đức Anh** (`23104400047`)
  2. **Bùi Đức Minh Châu** (`23104400040`)
  3. **Đỗ Văn Chỉnh** (`23104400043`)

---

<div align="center">
  <sub>Phát hành theo giấy phép <a href="LICENSE">MIT License</a> © 2026 – Nhóm 2 Đồ án 2 DHDT17A1HN (UNETI).</sub>
</div>
