# 🔌 Hướng dẫn đấu nối phần cứng & Phân tách nhánh nguồn (ESP32 38 chân)

Tài liệu này mô tả chính xác sơ đồ đấu nối và phân phối nguồn đã kiểm nghiệm thực tế trên nguyên mẫu **AGV Mecanum Forklift**, đồng bộ với mã nguồn [main.cpp](../firmware/platformio/src/main.cpp) và báo cáo [Bao_Cao_Do_An_2_Nhom_2.docx](../docs/Bao_Cao_Do_An_2_Nhom_2.docx).

---

## 1. Sơ đồ nguyên lý tín hiệu & nguồn

![Sơ đồ nguyên lý tín hiệu](../docs/images/Hinh_3_2_So_Do_Nguyen_Ly_Tin_Hieu.png)

![Sơ đồ phân phối nguồn](../docs/images/Hinh_3_3_So_Do_Nguyen_Ly_Nguon.png)

---

## 2. Cấu trúc tách biệt nhánh nguồn động lực & điều khiển (Star-GND)

Hệ thống sử dụng **hai bộ pin Lithium-ion 3S riêng biệt** (mỗi bộ ghép nối tiếp 3 cell `18650 – 2.600 mAh` kèm mạch bảo vệ `BMS 3S 12V–20A CA-3S-20A`), tách biệt nhánh nguồn dương nhưng **nối chung mass (GND) tại một điểm chuẩn hình sao**:

1. **Bộ pin 3S số 1 — Nhánh nguồn động lực 4 bánh xe (`+12 V`):**
   - Qua công tắc tổng số 1, đi dây tiết diện lớn nối trực tiếp tới cọc công suất `VS (+12 V)` của **L298N #1** (bánh sau `BL`, `BR`) và **L298N #2** (bánh trước `FL`, `FR`).
   - Dòng khởi động lớn của bốn động cơ bánh xe không đi qua bo cắm tín hiệu và không gây sụt áp sang nhánh vi điều khiển.
2. **Bộ pin 3S số 2 — Nhánh nguồn nâng hạ & điều khiển (`+12 V` → `+5 V` / `+3,3 V`):**
   - Qua công tắc tổng số 2 cấp điện áp `11,1 – 12,6 VDC` cho cọc `B+` của mạch **BTS7960 43A** (kéo động cơ trục vít tự hãm **Aslong JGY-370**) và đầu vào mạch hạ áp **XL4016** (hiệu chỉnh cố định đầu ra **`5,00 VDC`**).
   - Đường `+5,00 V` từ XL4016 cấp cho chân `VIN` của **ESP32 DevKit V1**, cảm biến siêu âm **HC-SR04**, **Servo MG90S** và chân logic `VSS` của hai mạch L298N.
   - Thanh `+3,3 V` từ ổn áp trên bo ESP32 cấp cho thanh cảm biến **TCRT5000L**, chân `VCC/R_EN/L_EN` của **BTS7960**, còi báo động (**GPIO4**) và đèn (**GPIO2**).
3. **Điểm nối chung Mass hình sao (Star-GND):**
   - Toàn bộ dây âm `GND` công suất từ hai mạch L298N, BTS7960 và nhánh `GND` tín hiệu từ ESP32, XL4016, cảm biến được gom chung về một điểm chuẩn hình sao tại cực âm sau mạch BMS để thống nhất mức điện thế tham chiếu `0 V` cho tín hiệu xung `PWM` và hạn chế nhiễu vòng đất.

---

## 3. Bốn lưu ý đấu nối phần cứng quan trọng

### 3.1. Cầu chia áp cho chân ECHO của cảm biến HC-SR04
Chân `ECHO` của HC-SR04 xuất xung mức `5 V`, cần qua cầu chia áp `1 kΩ / 2 kΩ` để hạ xuống **`~3,33 V`** an toàn cho chân **GPIO17** của ESP32:
```text
HC-SR04 ECHO (5V) ──── [ R1 = 1 kΩ ] ──┬──► ESP32 GPIO17 (~3,33 V an toàn)
                                       │
                                 [ R2 = 2 kΩ ]
                                       │
                                      GND
```

### 3.2. Cấu hình hai mạch cầu H L298N & BTS7960
- Giữ nguyên jumper `ENA` và `ENB` trên cả hai mạch L298N vì ESP32 xuất xung `LEDC PWM 1 kHz` trực tiếp vào tám chân `IN1 – IN4` điều khiển 4 động cơ giảm tốc **DC 9V**.
- Trên mạch công suất **BTS7960 43A (IBT_2)** điều khiển cơ cấu nâng hạ trục vít me `T8` qua khớp nối trục **Cardan**: đấu `VCC`, `R_EN` và `L_EN` chung mức `+3,3 V` (khớp logic 3,3 V của IC đệm `74HC244` và mở sẵn hai chiều cầu H), điều khiển `RPWM` (**GPIO18**) và `LPWM` (**GPIO19**) khởi động mềm `PWM 135 → 238`, nâng ổn định tải trọng **`1,0 kg`**, giới hạn bảo vệ an toàn **`35 giây`**.

### 3.3. Đấu nối 2 công tắc hành trình cột nâng (KW11-N)
- **Công tắc TRÊN (`LIMIT_UP`):** `1 (COM)` → `GND`, `3 (NO)` → **`GPIO21`** (`INPUT_PULLUP`, chạm = `LOW`, chống dội `20 ms`, tự dừng & khóa chiều NÂNG, vẫn cho phép HẠ).
- **Công tắc DƯỚI (`LIMIT_DOWN`):** `1 (COM)` → `GND`, `3 (NO)` → **`GPIO16`** (`INPUT_PULLUP`, chạm = `LOW`, chống dội `20 ms`, tự dừng & khóa chiều HẠ, vẫn cho phép NÂNG).
- **Dời chân mắt dò line giữa `S3` (`OUT3`):** chuyển từ `GPIO21` sang **`GPIO36 (SP)`** (`Input-Only`) để nhường chân `GPIO21` có trở kéo lên nội bộ cho công tắc hành trình TRÊN.
- **Còi cảnh báo & Đèn:** Còi **Buzzer 5V chủ động** nối **`GPIO4`**, đèn LED trắng nối **`GPIO2`** (khóa cứng `LOW 0 V` khi khởi động).

### 3.4. Quy trình nạp firmware an toàn qua USB (Tránh lỗi Boot / USB Code 43)
- Bo mở rộng xanh hàn hai hàng rào cái `1×19` để tháo lắp ESP32 38 chân thuận tiện.
- Vì **GPIO12**, **GPIO15** và **GPIO2** là chân strapping trên ESP32, hãy tắt cả hai công tắc pin và rút mạch khỏi tải ngoài (hoặc ngắt nguồn `VIN 5 V`) khi cắm cáp USB nạp code; nếu trình nạp báo chờ kết nối, nhấn giữ nút **BOOT** trên bo khoảng 2 giây.
