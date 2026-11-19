# 🔌 Hướng dẫn đấu nối phần cứng & Phân phối nguồn (ESP32 38 chân)

Tài liệu này đặc tả chính xác sơ đồ đấu nối đã kiểm nghiệm thực tế trên xe **AGV Mecanum Forklift**, khớp 100% với tệp mã nguồn [main.cpp](../firmware/platformio/src/main.cpp).

---

## 1. Sơ đồ nguyên lý tín hiệu & nguồn

![Sơ đồ nguyên lý tín hiệu](../docs/images/Hinh_3_2_So_Do_Nguyen_Ly_Tin_Hieu.png)

![Sơ đồ phân phối nguồn](../docs/images/Hinh_3_3_So_Do_Nguyen_Ly_Nguon.png)

---

## 2. Quy tắc phân tách nguồn sống còn (Chống sập BMS & cháy chân răm)

1. **Nhánh nguồn động lực `+12V` (Pin 3S2P → BMS 3S → Công tắc tổng):**
   - Dùng dây tiết diện lớn nối **trực tiếp** tới cọc nguồn `VS (+12V)` của **L298N #1**, **L298N #2** và cọc `B+` của **BTS7960**.
   - **Tuyệt đối không** cho dòng động cơ đi qua hàng chân răm `2,54 mm` trên bo xanh.
2. **Nhánh nguồn điều khiển `+5V` (Mạch hạ áp XL4016):**
   - Hạ từ `11,1 – 12,6 V` xuống ổn áp `5,0 V` dòng cao cấp vào hàng nguồn `5V` trên bo xanh (nuôi chân `VIN` của ESP32, `HC-SR04`, `Servo SG90` và logic `VSS` của 2 bo L298N).
3. **Nhánh nguồn `+3,3V` (Từ chân 3V3 của ESP32):**
   - Cấp cho `VCC`, `R_EN`, `L_EN` của `BTS7960` và nguồn thanh cảm biến 5 mắt `TCRT5000L`.
4. **Đấu nối Mass hình sao (Star-GND):**
   - Nhánh `GND Công suất` (L298N, BTS7960) và nhánh `GND Tín hiệu` (ESP32, XL4016, cảm biến) đi dây riêng biệt rồi nối chung tại cực âm `(-)` sau mạch BMS 3S.

---

## 3. Ba kết nối cần lưu ý đặc biệt

### 3.1. Cầu chia áp cho chân ECHO của cảm biến HC-SR04
Chân `ECHO` của HC-SR04 xuất mức `5V`, cần hạ xuống `~3,23V` để bảo vệ chân `GPIO17` của ESP32:
```text
HC-SR04 ECHO (5V) ──── [ R1 = 1,8 kΩ ] ──┬──► ESP32 GPIO17 (3,23 V an toàn)
                                         │
                                  [ R2 = 3,3 kΩ ]
                                         │
                                        GND
```

### 3.2. Cấu hình 2 mạch cầu H L298N
- **Giữ nguyên jumper `ENA` và `ENB`** trên cả hai module L298N vì ESP32 xuất xung PWM trực tiếp vào các chân `IN1 – IN4`.
- Nếu thiết kế mạch in nguyên lý theo IC L298N rời, bắt buộc nối `SENSE_A` (chân 1) và `SENSE_B` (chân 15) xuống `GND`, đồng thời nối `ENA/ENB` lên `+5V (VSS)`.

### 3.3. Quy trình nạp code an toàn (Tránh lỗi USB Code 43)
- Bo mở rộng xanh hàn **2 hàng rào cái `1×19`** giúp cắm/rút ESP32 38 chân dễ dàng.
- Khi cần nạp lại firmware qua cáp USB từ máy tính: **tắt nguồn pin và rút ESP32 ra khỏi bo xanh (hoặc ngắt đường nguồn VIN 5V)** để tránh tụ trên XL4016 và cảm biến kéo quá dòng cổng USB.
