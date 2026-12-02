/*
 * =============================================================================
 * ĐỒ ÁN 2: HỆ THỐNG ĐIỀU KHIỂN XE AGV MECANUM FORKLIFT
 * PHIÊN BẢN CHuyên SÂU: BÁM BĂNG DÍNH ĐEN 5 MẮT + RADAR HC-SR04 CHỐNG VA CHẠM
 * =============================================================================
 * 1. BÁM BĂNG DÍNH ĐEN (TCRT5000L 5 MẮT: D34, D35, D36(SP), D22, D23):
 *    - Tự động nhận diện chuẩn mức logic băng dính đen (Mặc định TCRT5000L:
 *      Băng dính đen = HIGH (1), Nền gạch/trắng = LOW (0), kèm thuật toán tự
 *      nhận diện nhóm thiểu số 1-2 mắt đè vạch để không bao giờ bị ngược).
 *    - Khi lệch sang mắt S2/S1 (Trái) hoặc S4/S5 (Phải), xe xoay tâm tại chỗ
 *      đưa mắt giữa S3 (D36/SP) về đúng băng dính đen rồi mới tiến -> Không bao
 *      giờ bị văng khỏi băng dính đen.
 *
 * 2. SIÊU ÂM HC-SR04 SIÊU NHẠY (QUÉT 45ms/LẦN) & CHU TRÌNH NÉ VẬT CẢN CHUẨN:
 *    - Khi gặp vật cản <= 28cm:
 *      + Bước 1: Phanh dừng xe ngay lập tức 1 nhịp (450ms), tuyệt đối không đâm tường.
 *      + Bước 2: Servo (D15) xoay HC-SR04 quét 1 vòng: PHẢI (30°) -> TRÁI (150°) -> GIỮA (90°).
 *      + Bước 3:
 *        * Nếu bao quanh (Phải, Trái, Giữa) đều có vật cản (<= 32cm): Xe tự động LÙI LẠI
 *          (650ms), dừng 1 nhịp rồi quét lại vòng mới cho tới khi tìm được lối thoát.
 *        * Nếu bên Phải hoặc Trái trống: Xe lùi nhẹ lấy góc (320ms), rẽ sang hướng trống,
 *          đi qua vật cản (trong lúc đi vẫn bắn HC-SR04 liên tục chống đâm tường),
 *          sau đó quay đầu về lại băng dính đen để bám line đi tiếp.
 * =============================================================================
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <esp_wifi.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"
#if __has_include(<esp_arduino_version.h>)
  #include <esp_arduino_version.h>
#endif

#include "driver/gpio.h"
#if __has_include("driver/dac.h") && !(defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3))
  #include "driver/dac.h"
  #define AGV_HAS_LEGACY_DAC_API 1
#endif
#include "driver/rtc_io.h"

// -----------------------------------------------------------------------------
// 1. CẤU HÌNH WI-FI & WEB SERVER
// -----------------------------------------------------------------------------
const char* ssid     = "AGV_FORKLIFT_ROBOT";
const char* password = "";
WebServer server(80);

// -----------------------------------------------------------------------------
// 2. SƠ ĐỒ CHÂN KẾT NỐI PHẦN CỨNG ESP32
// -----------------------------------------------------------------------------
// Bo L298N #1: PHÍA CỘT NÂNG FOMEX (Bánh sau khi dò line)
#define MOTOR_FOMEX_L_IN1 12 // Motor 0 (bl): GPIO12 Tiến, GPIO13 Lùi (đã đảo khớp dây vật lý 12<->13)
#define MOTOR_FOMEX_L_IN2 13
#define MOTOR_FOMEX_R_IN3 27 // Motor 1 (br): GPIO27 Tiến, GPIO14 Lùi
#define MOTOR_FOMEX_R_IN4 14

// Bo L298N #2: PHÍA ĐẦU CẢM BIẾN DÒ LINE & SIÊU ÂM (Đầu xe khi dò line)
#define MOTOR_SENS_L_IN5  26 // Motor 2 (fl): GPIO26 Tiến, GPIO25 Lùi
#define MOTOR_SENS_L_IN6  25
#define MOTOR_SENS_R_IN7  33 // Motor 3 (fr): GPIO33 Tiến, GPIO32 Lùi
#define MOTOR_SENS_R_IN8  32

const int MOTOR_PINS[4][2] = {
  {MOTOR_FOMEX_L_IN1, MOTOR_FOMEX_L_IN2}, // Index 0: bl
  {MOTOR_FOMEX_R_IN3, MOTOR_FOMEX_R_IN4}, // Index 1: br
  {MOTOR_SENS_L_IN5,  MOTOR_SENS_L_IN6},  // Index 2: fl
  {MOTOR_SENS_R_IN7,  MOTOR_SENS_R_IN8}   // Index 3: fr
};

// Driver BTS7960: Cần NÂNG HẠ HÀNG JGY-370
#define FORK_UP_PIN   18 // RPWM: Nâng càng (GPIO18)
#define FORK_DOWN_PIN 19 // LPWM: Hạ càng   (GPIO19)

// Công tắc hành trình 2 đầu cột nâng (KW12-3: C -> GND, NO -> GPIO, INPUT_PULLUP -> Chạm = LOW)
#define FORK_LIMIT_UP_PIN   21 // Công tắc hành trình TRÊN (GPIO21) - chạm = dừng & khóa NÂNG
#define FORK_LIMIT_DOWN_PIN 16 // Công tắc hành trình DƯỚI (GPIO16) - chạm = dừng & khóa HẠ

// Cảm biến Siêu âm HC-SR04 & Động cơ Servo Quét Radar
#define TRIG_PIN   5  // GPIO5
#define ECHO_PIN   17 // GPIO17 (qua chia áp)
#define SERVO_PIN  15 // GPIO15

// Cảm biến Dò Line 5 Mắt TCRT5000L
#define LINE_S1_PIN 34 // OUT1 – Trái ngoài (GPIO34)
#define LINE_S2_PIN 35 // OUT2 – Trái giữa  (GPIO35)
#define LINE_S3_PIN 36 // OUT3 – Chính giữa (GPIO36 / SP - dời từ D21 để nhường cho công tắc hành trình TRÊN)
#define LINE_S4_PIN 22 // OUT4 – Phải giữa  (GPIO22)
#define LINE_S5_PIN 23 // OUT5 – Phải ngoài (GPIO23)

const int LINE_PINS[5] = {LINE_S1_PIN, LINE_S2_PIN, LINE_S3_PIN, LINE_S4_PIN, LINE_S5_PIN};

// Chân phụ trợ khóa 0V
#define BUZZER_PIN 4
#define LIGHT_PIN  2

// -----------------------------------------------------------------------------
// 3. QUẢN LÝ XUNG PWM ĐỒNG BỘ 100% CẢ 4 BÁNH XE (1000Hz CHUẨN) & SERVO 50Hz
// -----------------------------------------------------------------------------
const int PWM_FREQ     = 1000; // Khôi phục chuẩn 1000Hz nguyên bản đã chạy ổn định cả 4 bánh
const int PWM_RES_BITS = 8;

const int MOTOR_PWM_CH[4][2] = {
  {0, 1}, // Motor 0 (bl)
  {2, 3}, // Motor 1 (br)
  {4, 5}, // Motor 2 (fl)
  {6, 7}  // Motor 3 (fr)
};

// Kênh LEDC PWM khởi động mềm riêng cho càng nâng BTS7960 (giảm sốc dòng 50% chống sập BMS 3S!)
const int FORK_UP_PWM_CH     = 8;
const int FORK_DOWN_PWM_CH   = 9;

const int SERVO_PWM_CH       = 10;
const int SERVO_PWM_FREQ     = 50;
const int SERVO_PWM_RES_BITS = 16;

int actualMotorSpeed[4] = {0, 0, 0, 0};
int targetMotorSpeed[4] = {0, 0, 0, 0};
int motorDir[4]         = {0, 0, 0, 0};
int lastPhysicalDir[4]  = {0, 0, 0, 0};
int appliedMotorDir[4]  = {0, 0, 0, 0};
int appliedMotorPwm[4]  = {0, 0, 0, 0};
unsigned long lastSpinTime[4]       = {0, 0, 0, 0};
unsigned long motorDeadTimeUntil[4] = {0, 0, 0, 0};
unsigned long rearKickUntil[4]      = {0, 0, 0, 0}; // Xung bứt phá 145ms cho 4 bánh thắng ma sát tĩnh!
bool          wheelNeedsKick[4]     = {false, false, false, false};
int           kickMotorPwm[4]       = {248, 248, 248, 248};
unsigned long globalMotorDeadTimeUntil = 0; // Đồng bộ thời gian chờ chung cho CẢ 4 BÁNH — KHÔNG BAO GIỜ bánh chạy trước bánh chạy sau!

// Hệ số bù 4 bánh mặc định 100% (đã cân bằng gạch ở đầu dò line cho đi thẳng/lùi; riêng trượt ngang tự tăng xung M2/M3)
const uint8_t DEFAULT_WHEEL_GAIN_PCT[4] = {100, 100, 100, 100};
float wheelGain[4] = {1.00f, 1.00f, 1.00f, 1.00f};
const unsigned long REAR_KICK_MS = 145; // 145ms kick đồng bộ CẢ 4 BÁNH thắng ma sát tĩnh & quán tính xe 3kg!

// Thông số FINAL 4 bánh cho xe nặng ~3kg (3S EVE 25P):
// powerLevel: 0 = MỨC 1 (Đầu dò line M2/M3 siêu mạnh, nâng hạ M0/M1 bình thường)
//             1 = MỨC 2 (4 bánh quay đều nhau 100% - Mặc định)
//             2 = MỨC 3 (Đầu nâng hạ M0/M1 siêu mạnh, đầu dò line M2/M3 bình thường)
int powerLevel                        = 1;
const int START_MIN_PWM               = 128;  // Thắng ma sát tĩnh đồng thời CẢ 4 BÁNH trên khung 3kg!
const int RAMP_STEP_UP                = 28;   // Tăng đồng bộ cả 4 bánh (~30ms đạt tốc chuẩn) vừa khỏe vừa êm nguồn 3S
const int RAMP_STEP_DOWN              = 22;   // Hạ êm sau xung kick 145ms để bánh chở gạch không bị sụt áp khựng lại
const unsigned long REV_DEADTIME_MS   = 55;   // Đồng bộ nghỉ 55ms cả 4 bánh khi đảo chiều chống Back-EMF
const unsigned long INERTIA_MEMORY_MS = 220;

// Cân bằng tuyệt đối 1.00 cho cả 4 bánh (khi đi thẳng F/B/SL/SR/TL/TR -> 4 bánh nhận PWM giống hệt nhau 100%!)
float trimLeft  = 1.00f;
float trimRight = 1.00f;

int getMaxMotorPwm() {
  return 248; // Giới hạn an toàn 248 tránh tràn 256 LEDC ESP32 ở cả 3 mức
}

int calculatePWM(int percent) {
  percent = constrain(percent, 15, 100);
  // Xe ~3kg + L298N (sụt áp nội ~2V): sàn tối thiểu 132 PWM để 4 bánh lăn đồng đều
  if (percent <= 25) return map(percent, 15, 25, 132, 144);
  else if (percent <= 40) return map(percent, 25, 40, 144, 162);
  else if (percent <= 70) return map(percent, 40, 70, 162, 215);
  else return map(percent, 70, 100, 215, 248);
}

int manualSpeedPercent  = 85;
int currentSpeedPercent = 85;
int currentSpeed        = 232;
String currentMotion = "S";
unsigned long lastHeartbeat = 0;
const unsigned long WATCHDOG_TIMEOUT = 10000;

const int CMD_QUEUE_SIZE = 8;
String        cmdQueue[CMD_QUEUE_SIZE];
unsigned long cmdQueueTime[CMD_QUEUE_SIZE];
int           cmdQueueHead = 0;
int           cmdQueueTail = 0;
const unsigned long WIFI_TX_GUARD_MS = 12;
bool isLineScreenActive = false;

bool hasQueuedCommand() {
  return cmdQueueHead != cmdQueueTail;
}

void clearCommandQueue() {
  cmdQueueHead = 0;
  cmdQueueTail = 0;
}

void enqueueCommand(const String& c) {
  int nextTail = (cmdQueueTail + 1) % CMD_QUEUE_SIZE;
  if (nextTail == cmdQueueHead) {
    cmdQueueHead = (cmdQueueHead + 1) % CMD_QUEUE_SIZE;
  }
  cmdQueue[cmdQueueTail] = c;
  cmdQueueTime[cmdQueueTail] = millis();
  cmdQueueTail = nextTail;
}

// Trạng thái Chế độ lái & Càng nâng BTS7960 (khởi động mềm LEDC nhanh khỏe cho tải 1kg)
bool isForkliftMode = false;
// Đảo mặc định true để khớp 100% chiều quay thực tế JGY-370 trên xe:
// Lệnh U (Nâng) -> D19 = PWM (Nâng càng lên) | Lệnh D (Hạ) -> D18 = PWM (Hạ càng xuống)
bool isForkInverted = true;
unsigned long forkStartTime = 0;
bool isForkMoving = false;
int currentForkDir = 0;
int actualForkPwm = 0;
int targetForkPwm = 0;
unsigned long lastForkRampTime = 0;
unsigned long forkJogUntil = 0;
const unsigned long FORK_MAX_RUN_MS = 35000;
const unsigned long FORK_JOG_MS     = 300;

// Trạng thái công tắc hành trình 2 đầu nâng hạ (có lọc chống nhiễu / chống dội 20ms)
bool          forkLimitUpHit         = false;
bool          forkLimitDownHit       = false;
bool          forkLimitUpRawPrev     = false;
bool          forkLimitDownRawPrev   = false;
unsigned long forkLimitUpChangedAt   = 0;
unsigned long forkLimitDownChangedAt = 0;
unsigned long lastForkLimitBeepMs    = 0;
const unsigned long FORK_LIMIT_DEBOUNCE_MS = 20;

// Còi cảnh báo Buzzer (GPIO4) kêu BÍP-BÍP & Đèn LED (GPIO2) nhấp nháy đồng bộ theo nhịp còi
unsigned long buzzerShortBeepUntil = 0;
unsigned long manualHornUntil      = 0;   // Timeout an toàn khi giữ nút Còi trên App
bool          manualHornOn         = false;
// Đèn trạng thái thông minh (GPIO2) + còi phản hồi (GPIO4) như AGV công nghiệp
unsigned long hazardUntil     = 0;   // Đèn nháy Hazard cho tới mốc thời gian này (E-STOP / vật cản)
unsigned long hazardBeepUntil = 0;   // Còi BÍP-BÍP cho tới mốc thời gian này
void triggerHazard(unsigned long ledMs, unsigned long beepMs) {
  unsigned long now = millis();
  hazardUntil     = now + ledMs;
  hazardBeepUntil = now + beepMs;
}
bool   lastMotionForkMode = false;   // Chế độ (Cruise/Forklift) của lệnh di chuyển gần nhất đã thực thi
bool   buzzerAlarmActive  = false;
bool   isLightOn          = false;
String driverHeldMoveCmd  = "";      // Lưu lệnh tiến người lái đang giữ khi bị phanh bởi vật cản (trống đường tự đi tiếp)

// Kiểm tra xem lệnh di chuyển thủ công có đang hướng về phía đầu cảm biến siêu âm HC-SR04 hay không
bool isManualMoveTowardSensor(const String& moveCmd, bool forkMode) {
  if (!forkMode) {
    // Chế độ Cruise (Đầu tiến = Đầu cảm biến HC-SR04)
    return (moveCmd == "F" || moveCmd == "FL" || moveCmd == "FR");
  } else {
    // Chế độ Forklift (Đầu tiến = Đầu càng nâng -> Lùi mới là về phía cảm biến HC-SR04)
    return (moveCmd == "B" || moveCmd == "BL" || moveCmd == "BR");
  }
}

// -----------------------------------------------------------------------------
// 3B. HỆ THỐNG TRAIN HYBRID (DÒ LINE TỰ ĐỘNG + CAN THIỆP TAY + LƯU FLASH 3 SLOT)
// -----------------------------------------------------------------------------
Preferences trainPrefs;
const int MAX_TRAIN_STEPS = 50;

struct TrainStep {
  uint8_t  mode;       // 0 = CRUISE, 1 = FORKLIFT, 2 = AUTO_LINE
  char     cmd[6];     // "F","B","SL","SR","TL","TR","FL","FR","BL","BR","S","U","D","SU","LINE"
  uint8_t  speedPct;   // Tốc độ % lúc train
  uint8_t  flags;      // Với "LINE": bit 0 = 1 nếu tự dừng khi hết vạch / vạch ngang dừng
  uint32_t durationMs; // Thời gian thực hiện (ms)
};

TrainStep trainBuf[MAX_TRAIN_STEPS];
int trainBufCount = 0;
int activeTrainSlot = 1; // Slot 1..3
int savedSlotCounts[3] = {0, 0, 0};

bool isTraining = false;
bool trainHasCurrentAction = false;
uint8_t trainCurMode = 0;
String trainCurCmd = "S";
uint8_t trainCurSpdPct = 70;
uint8_t trainCurFlags = 0;
unsigned long trainCurStartMs = 0;

// Chế độ Hybrid Dò Line ngay trong khi Train:
bool trainAutoCatchLine = true;       // Khi xoay quay đầu tìm thấy line (S3) -> TỰ ĐỘNG bám line & ghi nhớ!
bool isTrainLineRecActive = false;    // Đang tự động dò line trong phiên ghi Train
unsigned long trainLineAllBlackSince = 0;
unsigned long trainCatchCooldownUntil = 0;
unsigned long trainLinePauseAccumMs = 0;

// Chế độ Phát lại (Replay) + Phanh khẩn & Kêu BÍP-BÍP khi có vật cản:
bool isTrainPlaying = false;
bool trainPlayLoop = false;
int trainPlayIdx = 0;
unsigned long trainPlayStepStartMs = 0;
bool trainPlayCushionActive = false;
unsigned long trainPlayCushionUntil = 0;

bool trainObsPaused = false;          // true = Đang phanh khẩn + kêu BÍP-BÍP vì có vật cản trước mặt!
unsigned long trainObsPauseStartMs = 0;
unsigned long trainObsClearSinceMs = 0;

String trainStatusText = "Sẵn sàng Train Hybrid (Dò Line + Nâng hạ + Lưu Flash 3 Slot)";
String trainListSummary = "Chưa có chương trình";

// -----------------------------------------------------------------------------
// 4. BIẾN TRẠNG THÁI RADAR HC-SR04, SERVO & DÒ LINE BĂNG DÍNH ĐEN 5 MẮT
// -----------------------------------------------------------------------------
int currentServoAngle   = 90;
long currentDistanceCm  = 999;
long sonarRing[3]       = {999, 999, 999}; // Bộ lọc trung vị 3 mẫu trượt khử 100% nhiễu EMI HC-SR04!
int  sonarRingIdx       = 0;
long distLeft           = 999;
long distCenter         = 999;
long distRight          = 999;
bool isObstacleDetected = false;
int obstacleConfirmCount = 0;
int manualObsConfirmCount = 0;

unsigned long lastSonarCheckTime = 0;
unsigned long sonarHistorySeq    = 0;
String lastRadarLog = "";

// Ngưỡng phát hiện vật cản cực nhạy để xe dừng sớm không bao giờ chạm tường
const long OBSTACLE_STOP_CM  = 28; // <= 28cm là dừng ngay lập tức
const long OBSTACLE_CLEAR_CM = 38; // > 38cm mới coi là hướng trống an toàn để né

enum AutoLineState {
  LINE_IDLE = 0,
  LINE_FOLLOWING,            // Đang bám vạch PID (chiều đi hoặc chiều chở hàng về)
  LINE_WAIT_ON_LINE,         // Đang chờ đặt xe lên băng dính đen
  LINE_WAIT_ARRIVE_CMD,      // Đã đi hết vạch / tới cuối đường -> đứng đợi bấm "Đến nơi"
  LINE_TURN_180_PICKUP,      // Xoay từ từ 180° đưa đầu nâng về pallet -> gặp line dừng ngay!
  LINE_WAIT_MANUAL_LOAD,     // Dừng đợi người xếp hàng & lái xỏ pallet -> đợi bấm "Nâng hàng"
  LINE_AUTO_LIFT_TO_TOP,     // Nâng càng liên tục tới công tắc TRÊN (D21) -> tự bám line về
  LINE_RETURN_ACQUIRE,       // Đưa mắt dò bắt lại line sau khi xỏ/nâng xong
  LINE_WAIT_UNLOAD_CMD,      // Đã chở hàng về điểm đầu -> đứng đợi bấm "Trả hàng"
  LINE_TURN_180_UNLOAD,      // Xoay từ từ 180° hướng càng về vị trí trả -> gặp line dừng ngay!
  LINE_AUTO_LOWER_TO_BOTTOM, // Hạ càng liên tục tới công tắc DƯỚI (D16)
  LINE_EXTRACT_50CM,         // Lùi rút càng ~0,5m (tiến hướng cảm biến 2500ms) -> kết thúc!
  // ---- Tránh vật cản Bug2 (Servo nhìn hông vật cản) + Né vòng cung chữ S tìm lại line ----
  LINE_OBS_STOP_WAIT,        // Gặp vật cản -> Dừng cảnh báo & kêu còi 2s
  LINE_OBS_SCAN_3WAY,        // Servo quét 5 góc tìm hướng trống thực sự
  LINE_OBS_SURROUND_BACK,    // Vướng góc/bao quanh -> Lùi thẳng thoát góc
  LINE_OBS_SURROUND_WAIT,    // Dừng 1 nhịp sau khi lùi rồi quét lại
  LINE_OBS_PRE_BACK,         // Vật cản sát mũi (<20cm) -> Lùi nhẹ lấy khoảng hở trước khi bẻ cung
  LINE_OBS_ARC_OUT,          // Nửa đầu chữ S: rẽ cung thoát vật cản (tự đo bugTurnOutMs) -> tiến chéo -> trả lái song song
  LINE_OBS_BUG2_PASS,        // Bug2: xoay Servo nhìn hông vật cản, đi thẳng đến khi vượt hết đuôi vật cản
  LINE_OBS_S_RETURN,         // Nửa sau chữ S: rẽ cung cắt chéo 35-40° về vạch & tiến chậm bắt lại line (1000Hz)
  LINE_OBS_ZIGZAG_FIND,      // Dự phòng: quét chữ S biên độ nhỏ nếu cắt chéo chưa chạm line
  LINE_OBS_S_ALIGN,          // Nhập làn chữ S mượt về mắt giữa S3 rồi giao lại cho PID
  LINE_SEEK
};

AutoLineState lineState = LINE_IDLE;
bool isAutoLineRunning = false;
bool lineObstacleAvoidEnabled = true;

// Polarity: Trên mạch TCRT5000L, khi đè lên băng dính đen (hấp thụ tia hồng ngoại)
// thường xuất mức HIGH (1), nền gạch trắng phản xạ tia xuất mức LOW (0).
// Chế độ 2 (Tự động - Mặc định) sẽ tự nhận diện vạch băng dính đen (nhóm thiểu số 1-2 mắt)
// nên dù mạch của bạn xuất HIGH hay LOW cho băng dính đen đều bắt chuẩn 100%!
int linePolarityMode = 2; // 0: Đen=LOW(0), 1: Đen=HIGH(1), 2: Tự động (khóa lúc bắt đầu chạy)
bool activeBlackIsHigh = true;
bool linePolarityLocked = false;
bool lineSteerInverted = false;

int lineSensorVal[5] = {0, 0, 0, 0, 0}; // 1 = Đang đè lên băng dính đen, 0 = Nền sàn
int lineRawVal[5]    = {0, 0, 0, 0, 0};
int lastLineDeviation = 0; // -2 (S1), -1 (S2), 0 (S3 Giữa), +1 (S4), +2 (S5)
unsigned long lastLineSeenTime = 0;
unsigned long lineStateStartTime = 0;
unsigned long lastLineSampleTime = 0;

// Bộ điều khiển PID Dò Line TCRT5000L 5 mắt FINAL (Kết hợp chuẩn công thức code mẫu + PID 3 khâu P-I-D 200Hz):
float lineKp = 58.0f;             // Khâu P (Tỷ lệ): kéo mũi xe nhanh và nhạy về mắt giữa S3
float lineKi = 3.5f;              // Khâu I (Tích phân): Triệt tiêu độ lệch tĩnh, giữ xe khóa cứng giữa tâm S3
float lineKd = 26.0f;             // Khâu D (Vi phân): Phanh giảm chấn chống văng lố, diệt sạch hiện tượng lắc đuôi!
float adaptiveBaseF = 0.0f;       // Tốc độ nền thích nghi (Adaptive Cruise PID) - 0 = chưa khởi tạo
unsigned long centerLockSince = 0; // Mốc bắt đầu S3 khóa tâm thẳng liên tục
float lineErrFilt = 0.0f;         // Sai số vị trí đã lọc thông thấp (PID mượt, ưu tiên đi thẳng)
int   pendingStrafe = 0;          // Thành phần trượt ngang hỗ trợ bám line (+ = trượt Trái), motorControlLine tự tiêu thụ
bool  lineStrafeAssist = false;   // Tắt trộn trượt ngang khi đang chạy thẳng PID -> mũi xe thẳng tắp, không lắc đuôi!
const float LINE_STRAFE_GAIN = 40.0f;

// ===== MISSION: NHỚ HÀNH TRÌNH / ĐẾN NƠI (QUAY 180° ĐỢI XẾP HÀNG) / NÂNG HÀNG (VỀ ĐẦU) / TRẢ HÀNG =====
bool cargoArmed    = false;
bool cargoCarrying = false;
unsigned long cargoCarryStartMs = 0;
long pkDistCm = 25;
int  sideDir = 1;                 // Hướng né: +1 = trượt PHẢI, -1 = trượt TRÁI
bool turnLost = false;
unsigned long turnTouchMs = 0;
unsigned long missionT = 0;
bool missionLiftStarted = false;
bool pkPreLowerStarted  = false;
unsigned long pkTurnStuck5Ms = 0;
uint8_t       pkTurnPhase        = 0; // 0: phanh 150ms, 1: rời vạch 1, 2: quay chậm bắt vạch 2, 3: phanh ngược dừng ngay!
unsigned long pkTurnClearSince   = 0;
int8_t        pkAlignLastDir     = 1;
unsigned long pkAlignCenterSince = 0;
unsigned long ssClearSince = 0;
unsigned long ssMarginUntil = 0;
unsigned long ssTouchMs = 0;
unsigned long obsClearDuringWaitSince = 0;
unsigned long stationCrossSinceMs     = 0;
unsigned long lineAutoStartMs         = 0;
// Nhớ hành trình đi & về + trạng thái né vật cản đa bước
float         savedJourneyMeters      = 0.0f;
unsigned long outboundActiveMs        = 0;
float         returnMeters            = 0.0f;
int           obsSidestepSteps        = 0;
int           obsFwdPassCount         = 0;
bool          obsSlidePhaseB          = false;
// Biến điều khiển thuật toán né vật cản Bug2 + Vòng cung chữ S (miễn nhiễm tải nặng & chiều dài vật cản)
uint8_t       bugSubPhase             = 0;
unsigned long bugSubStartMs           = 0;
unsigned long bugTurnOutMs            = 560; // Thời gian mở cung thực tế đo được -> tự cân bằng trả lái theo tải & pin!
bool          bugSawFlank             = false;
unsigned long bugFlankClearSince      = 0;
int           bugFlankSeenCount       = 0;
unsigned long bugFrontRecheckMs       = 0;
bool isWaitingManualStage() {
  return isAutoLineRunning &&
         (lineState == LINE_WAIT_ARRIVE_CMD ||
          lineState == LINE_WAIT_MANUAL_LOAD ||
          lineState == LINE_WAIT_UNLOAD_CMD);
}
// Tham số hiệu chỉnh tại sân (lưu Flash, chỉnh bằng lệnh TUNE:<KHOÁ>:<GIÁ TRỊ>)
int tunePassMs     = 2200;        // PASS : thời gian tiến thẳng vượt vật cản (ms)
int tuneSideMs     = 750;         // SIDE : biên trượt thêm sau khi HC-SR04 thoáng (ms)
int tuneReachCm    = 12;          // REACH: quãng lùi thêm để càng xỏ sâu vào pallet (cm)
int tuneLiftMs     = 9000;        // LIFT : thời gian nâng hàng (ms) - hạ = LIFT + 800ms
int tuneDecisionMs = 2000;        // DEC  : thời gian dừng cảnh báo 2s (còi + đèn đỏ) khi gặp vật cản (ms)
int dodgeMode      = 0;           // DODGE: 0 = trượt ngang Side-Step (mặc định), 1 = vòng cung Arc cũ
float currentLineError = 0.0f;    // Độ lệch 9 mức liên tục từ 5 mắt [-2.0 .. +2.0]
float lastLineError = 0.0f;       // Độ lệch bước trước cho khâu D & phát hiện qua điểm 0
float lineIntegral = 0.0f;        // Tích lũy sai số khâu I (kèm Anti-Windup & xả nhanh khi qua tâm S3)
float lastNonZeroError = 0.0f;    // Lưu hướng lệch cuối phục vụ tự căn chỉnh về tâm S3 & cua gấp
float lineDerivative = 0.0f;      // Đạo hàm sai số đã lọc thông thấp cho khâu D
int lastValidLeftSpeed = 120;     // Duy trì xung PID mượt khi vạch đi qua khe hở giữa 2 mắt TCRT5000L
int lastValidRightSpeed = 120;
unsigned long lastLineControlTime = 0;
unsigned long outerEdgeSinceMs = 0;
unsigned long lastLineDebugPrintMs = 0;

int lineSpeedPercent = 35; // Mặc định 35% (Chậm ~120 PWM — bám line cực chắc, ổn định và qua cua êm!)
float lineTargetMeters = 0.0f;
float lineTraveledMeters = 0.0f;
unsigned long lastMeterUpdateTime = 0;
int avoidDirection = 1; // 1 = Phải, -1 = Trái
int surroundBackRetries = 0;
String lineStatusText = "Sẵn sàng dò line TCRT5000L FINAL (Siêu nhạy & Lọc nhiễu)";

// -----------------------------------------------------------------------------
// 5. CÁC HÀM CƠ BẢN VÀ KHỞI TẠO PHẦN CỨNG
// -----------------------------------------------------------------------------
void hardLockPinLow(int pin) {
  if (pin < 0 || pin >= 40) return;
  gpio_num_t g = (gpio_num_t)pin;
  gpio_reset_pin(g); // Tách ngay chức năng JTAG/MTMS/MTDI khỏi GPIO14/12/13/15 về GPIO thường!
  gpio_pullup_dis(g);
  gpio_pulldown_en(g);
  gpio_set_direction(g, GPIO_MODE_OUTPUT);
  gpio_set_level(g, 0);
  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);
  gpio_set_level(g, 0);
}

void drivePinFullHigh(int pin) {
  if (pin < 0 || pin >= 40) return;
  gpio_pulldown_dis((gpio_num_t)pin);
  gpio_pullup_en((gpio_num_t)pin);
  gpio_set_drive_capability((gpio_num_t)pin, GPIO_DRIVE_CAP_3);
  pinMode(pin, OUTPUT);
  digitalWrite(pin, HIGH);
  gpio_set_level((gpio_num_t)pin, 1);
}

void updateBuzzerAlarm();
void triggerShortBeep(unsigned long ms = 120);

void smartDelay(unsigned long ms) {
  unsigned long start = millis();
  while (millis() - start < ms) {
    server.handleClient();
    updateBuzzerAlarm();
    delay(2);
  }
}

void setServoAngle(int angle, unsigned long waitMs = 360) {
  angle = constrain(angle, 15, 165);
  currentServoAngle = angle;
  uint32_t pulseUs = 500 + (angle * 2000) / 180;
  uint32_t duty = (pulseUs * 65536) / 20000;

  #if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcWrite(SERVO_PIN, duty);
  #else
    ledcWrite(SERVO_PWM_CH, duty);
  #endif

  unsigned long holdTime = (waitMs > 0) ? waitMs : 260;
  smartDelay(holdTime);

  // Tự ngắt xung giữ sau khi Servo quay xong để chống gồng/rè và tiết kiệm nguồn 5V
  #if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcWrite(SERVO_PIN, 0);
  #else
    ledcWrite(SERVO_PWM_CH, 0);
  #endif
}

void initAllChannels() {
  // Ngắt hẳn DAC1 (GPIO25 = M2 Lùi) & DAC2 (GPIO26 = M2 Tiến) trên ESP32 Core 2.x để D25/D26 chỉ chạy số/PWM sạch
  #ifdef AGV_HAS_LEGACY_DAC_API
    dac_output_disable(DAC_CHANNEL_1);
    dac_output_disable(DAC_CHANNEL_2);
  #endif

  // Gắn kênh LEDC PWM khởi động mềm cho BTS7960 (D18 & D19) chống dòng sốc làm sập BMS 3S!
  hardLockPinLow(FORK_UP_PIN);
  hardLockPinLow(FORK_DOWN_PIN);
  #if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcAttach(FORK_UP_PIN, PWM_FREQ, PWM_RES_BITS);
    ledcAttach(FORK_DOWN_PIN, PWM_FREQ, PWM_RES_BITS);
    ledcWrite(FORK_UP_PIN, 0);
    ledcWrite(FORK_DOWN_PIN, 0);
  #else
    ledcSetup(FORK_UP_PWM_CH, PWM_FREQ, PWM_RES_BITS);
    ledcAttachPin(FORK_UP_PIN, FORK_UP_PWM_CH);
    ledcWrite(FORK_UP_PWM_CH, 0);
    ledcSetup(FORK_DOWN_PWM_CH, PWM_FREQ, PWM_RES_BITS);
    ledcAttachPin(FORK_DOWN_PIN, FORK_DOWN_PWM_CH);
    ledcWrite(FORK_DOWN_PWM_CH, 0);
  #endif

  #if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    for (int i = 0; i < 4; i++) {
      for (int p = 0; p < 2; p++) {
        int pin = MOTOR_PINS[i][p];
        hardLockPinLow(pin);
        gpio_pulldown_dis((gpio_num_t)pin);
        gpio_pullup_dis((gpio_num_t)pin);
        gpio_set_drive_capability((gpio_num_t)pin, GPIO_DRIVE_CAP_3);
        ledcAttach(pin, PWM_FREQ, PWM_RES_BITS);
        ledcWrite(pin, 0);
      }
      appliedMotorDir[i] = 0;
      appliedMotorPwm[i] = 0;
    }
  #else
    // Vòng 1: Giải phóng RTC GPIO (D12/D13/D14/D25/D26/D27/D32/D33), khóa LOW & cấu hình trước cả 4 timer LEDC
    for (int i = 0; i < 4; i++) {
      for (int p = 0; p < 2; p++) {
        int pin = MOTOR_PINS[i][p];
        int ch  = MOTOR_PWM_CH[i][p];
        if (rtc_gpio_is_valid_gpio((gpio_num_t)pin)) {
          rtc_gpio_deinit((gpio_num_t)pin);
        }
        hardLockPinLow(pin);
        ledcSetup(ch, PWM_FREQ, PWM_RES_BITS);
        ledcWrite(ch, 0);
      }
      appliedMotorDir[i] = 0;
      appliedMotorPwm[i] = 0;
    }
    // Vòng 2: Bỏ pull/thêm drive mạnh & gắn chân sau khi timer đã ổn định (không reset timer sau khi gắn chân)
    for (int i = 0; i < 4; i++) {
      for (int p = 0; p < 2; p++) {
        int pin = MOTOR_PINS[i][p];
        int ch  = MOTOR_PWM_CH[i][p];
        gpio_pulldown_dis((gpio_num_t)pin);
        gpio_pullup_dis((gpio_num_t)pin);
        gpio_set_drive_capability((gpio_num_t)pin, GPIO_DRIVE_CAP_3);
        ledcAttachPin(pin, ch);
        ledcWrite(ch, 0);
      }
    }
  #endif

  #if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcAttach(SERVO_PIN, SERVO_PWM_FREQ, SERVO_PWM_RES_BITS);
    ledcWrite(SERVO_PIN, 0);
  #else
    ledcSetup(SERVO_PWM_CH, SERVO_PWM_FREQ, SERVO_PWM_RES_BITS);
    ledcAttachPin(SERVO_PIN, SERVO_PWM_CH);
    ledcWrite(SERVO_PWM_CH, 0);
  #endif
}

void configureSonarPins() {
  pinMode(TRIG_PIN, OUTPUT);
  digitalWrite(TRIG_PIN, LOW);
  pinMode(ECHO_PIN, INPUT_PULLDOWN);
}

void configureLinePins() {
  pinMode(LINE_S1_PIN, INPUT);
  pinMode(LINE_S2_PIN, INPUT);
  pinMode(LINE_S3_PIN, INPUT);
  pinMode(LINE_S4_PIN, INPUT);
  pinMode(LINE_S5_PIN, INPUT);
}

void configureForkLimitPins() {
  pinMode(FORK_LIMIT_UP_PIN, INPUT_PULLUP);
  pinMode(FORK_LIMIT_DOWN_PIN, INPUT_PULLUP);
  delayMicroseconds(100);
  bool rawUp = (digitalRead(FORK_LIMIT_UP_PIN) == LOW);
  bool rawDn = (digitalRead(FORK_LIMIT_DOWN_PIN) == LOW);
  forkLimitUpHit = forkLimitUpRawPrev = rawUp;
  forkLimitDownHit = forkLimitDownRawPrev = rawDn;
  unsigned long now = millis();
  forkLimitUpChangedAt = now;
  forkLimitDownChangedAt = now;
}

void updateForkLimitSwitches() {
  unsigned long now = millis();
  bool rawUp = (digitalRead(FORK_LIMIT_UP_PIN) == LOW);
  bool rawDn = (digitalRead(FORK_LIMIT_DOWN_PIN) == LOW);

  if (rawUp != forkLimitUpRawPrev) {
    forkLimitUpRawPrev = rawUp;
    forkLimitUpChangedAt = now;
  } else if (rawUp != forkLimitUpHit && (now - forkLimitUpChangedAt >= FORK_LIMIT_DEBOUNCE_MS)) {
    forkLimitUpHit = rawUp;
    Serial.printf("[HÀNH TRÌNH] Công tắc TRÊN (D%d): %s\n", FORK_LIMIT_UP_PIN, forkLimitUpHit ? "CHẠM ĐỈNH (KHÓA NÂNG)" : "NHẢ");
  }

  if (rawDn != forkLimitDownRawPrev) {
    forkLimitDownRawPrev = rawDn;
    forkLimitDownChangedAt = now;
  } else if (rawDn != forkLimitDownHit && (now - forkLimitDownChangedAt >= FORK_LIMIT_DEBOUNCE_MS)) {
    forkLimitDownHit = rawDn;
    Serial.printf("[HÀNH TRÌNH] Công tắc DƯỚI (D%d): %s\n", FORK_LIMIT_DOWN_PIN, forkLimitDownHit ? "CHẠM ĐÁY (KHÓA HẠ)" : "NHẢ");
  }
}

bool isForkAtTop() {
  updateForkLimitSwitches();
  return forkLimitUpHit;
}

bool isForkAtBottom() {
  updateForkLimitSwitches();
  return forkLimitDownHit;
}

// Đọc siêu âm HC-SR04 siêu nhạy (cho phép rút ngắn timeout khi đang dò line để không làm trễ vòng PD)
long readSinglePingCm(unsigned long timeoutUs = 18000) {
  if (digitalRead(ECHO_PIN) == HIGH) {
    // Chờ tối đa 500us cho sườn xung cũ xả hết
    unsigned long t0 = micros();
    while (digitalRead(ECHO_PIN) == HIGH && (micros() - t0 < 500)) {}
    if (digitalRead(ECHO_PIN) == HIGH) return 999;
  }

  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, timeoutUs);

  // Vật cản rất gần (< 3cm, xung 60..179us) vẫn trả 3cm (KHÔNG bỏ qua thành 999!)
  if (duration >= 60 && duration < 180) {
    return 3;
  }
  if (duration >= 180 && duration <= (long)(timeoutUs - 200)) {
    long dist = (duration * 34) / 2000;
    return constrain(dist, 3, 250);
  }
  return 999;
}

long median3Long(long a, long b, long c) {
  if ((a >= b && a <= c) || (a <= b && a >= c)) return a;
  if ((b >= a && b <= c) || (b <= a && b >= c)) return b;
  return c;
}

long pushSonarMedianSample(long sampleCm) {
  sonarRing[sonarRingIdx] = sampleCm;
  sonarRingIdx = (sonarRingIdx + 1) % 3;
  return median3Long(sonarRing[0], sonarRing[1], sonarRing[2]);
}

void resetSonarFilter(long initVal = 999) {
  sonarRing[0] = initVal;
  sonarRing[1] = initVal;
  sonarRing[2] = initVal;
  sonarRingIdx = 0;
  obstacleConfirmCount = 0;
  manualObsConfirmCount = 0;
}

long readUltrasonicDistance() {
  long a = readSinglePingCm(14000);
  delay(8);
  long b = readSinglePingCm(14000);
  delay(8);
  long c = readSinglePingCm(14000);
  return median3Long(a, b, c);
}

// Đo kỹ 1 hướng khi Servo dừng lại quét: bắn 5 lần, nếu >= 2 lần thấy vật cản (< 250cm)
// thì lấy trung vị thấp của các mẫu thấy vật (tránh góc tường phản xạ xiên làm báo 999 "trống giả"!)
long readScannedDirectionDistance() {
  long valid[5];
  int validCount = 0;
  for (int k = 0; k < 5; k++) {
    long d = readSinglePingCm(18000);
    if (d < 250) {
      valid[validCount++] = d;
    }
    if (k < 4) smartDelay(22);
  }
  if (validCount >= 2) {
    // Sắp xếp tăng dần các mẫu bắt được vật cản
    for (int i = 0; i < validCount - 1; i++) {
      for (int j = i + 1; j < validCount; j++) {
        if (valid[j] < valid[i]) {
          long tmp = valid[i];
          valid[i] = valid[j];
          valid[j] = tmp;
        }
      }
    }
    return (validCount == 2) ? valid[0] : valid[validCount / 2];
  }
  return 250; // Hướng thực sự trống (giới hạn sạch tại 250cm để so sánh hai bên chuẩn xác)
}

// Quét Radar 180° khi bấm nút Quét trên App
void scanRadarFan180() {
  Serial.println("\n[RADAR 180°] Quét Phải -> Trái -> Giữa...");

  setServoAngle(30, 380);
  distRight = readScannedDirectionDistance();

  setServoAngle(150, 420);
  distLeft = readScannedDirectionDistance();

  setServoAngle(90, 350);
  distCenter = readScannedDirectionDistance();
  currentDistanceCm = distCenter;

  String advice = "";
  if (distLeft >= 250 && distCenter >= 250 && distRight >= 250) {
    advice = "✅ Cả 3 hướng đều thoáng (>2.5m)";
  } else if (distCenter <= OBSTACLE_STOP_CM) {
    if (distLeft <= OBSTACLE_CLEAR_CM && distRight <= OBSTACLE_CLEAR_CM) {
      advice = "⛔ BAO QUANH ĐỀU VƯỚNG -> CẦN LÙI LẠI!";
    } else if (distLeft > distRight) {
      advice = "↩️ BÊN TRÁI TRỐNG -> RẼ TRÁI!";
    } else {
      advice = "↪️ BÊN PHẢI TRỐNG -> RẼ PHẢI!";
    }
  } else {
    if (distLeft >= distRight) advice = "✅ Đường thoáng (Trái rộng hơn)";
    else advice = "✅ Đường thoáng (Phải rộng hơn)";
  }

  sonarHistorySeq++;
  lastRadarLog = "👁️ [QUÉT 3 HƯỚNG #" + String(sonarHistorySeq) + "] P:" +
                 String(distRight < 250 ? String(distRight) + "cm" : "Trống") +
                 " | T:" + String(distLeft < 250 ? String(distLeft) + "cm" : "Trống") +
                 " | G:" + String(distCenter < 250 ? String(distCenter) + "cm" : "Trống") +
                 " -> " + advice;
  Serial.println(lastRadarLog);
}

// -----------------------------------------------------------------------------
// 6. ĐIỀU KHIỂN ĐỘNG CƠ 4 BÁNH XE MECANUM
// -----------------------------------------------------------------------------
void applyHardwarePWM(int idx, int dir, int pwmVal) {
  // Giới hạn tối đa 248 (KHÔNG dùng 255 vì esp32-hal-ledc.c cộng tràn thành 256 dễ làm kẹt kênh 0/2!)
  pwmVal = constrain(pwmVal, 0, 248);
  int effDir = (dir == 0 || pwmVal == 0) ? 0 : ((dir > 0) ? 1 : -1);
  int effPwm = (effDir == 0) ? 0 : pwmVal;

  // Chỉ gọi ledcWrite khi hướng hoặc xung thực sự đổi (không spam ghi lại PWM mỗi 10ms)
  if (appliedMotorDir[idx] == effDir && appliedMotorPwm[idx] == effPwm && effDir != 0) {
    lastSpinTime[idx] = millis();
    return;
  }

  int chFwd = MOTOR_PWM_CH[idx][0];
  int chRev = MOTOR_PWM_CH[idx][1];

  #if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    int pinFwd = MOTOR_PINS[idx][0];
    int pinRev = MOTOR_PINS[idx][1];
    if (effDir > 0) {
      if (appliedMotorDir[idx] != 1) {
        ledcWrite(pinRev, 0);
        delayMicroseconds(20);
      }
      ledcWrite(pinFwd, effPwm);
      lastPhysicalDir[idx] = 1;
      lastSpinTime[idx] = millis();
    } else if (effDir < 0) {
      if (appliedMotorDir[idx] != -1) {
        ledcWrite(pinFwd, 0);
        delayMicroseconds(20);
      }
      ledcWrite(pinRev, effPwm);
      lastPhysicalDir[idx] = -1;
      lastSpinTime[idx] = millis();
    } else {
      ledcWrite(pinFwd, 0);
      ledcWrite(pinRev, 0);
    }
  #else
    if (effDir > 0) {
      if (appliedMotorDir[idx] != 1) {
        ledcWrite(chRev, 0);
        delayMicroseconds(20);
      }
      ledcWrite(chFwd, effPwm);
      lastPhysicalDir[idx] = 1;
      lastSpinTime[idx] = millis();
    } else if (effDir < 0) {
      if (appliedMotorDir[idx] != -1) {
        ledcWrite(chFwd, 0);
        delayMicroseconds(20);
      }
      ledcWrite(chRev, effPwm);
      lastPhysicalDir[idx] = -1;
      lastSpinTime[idx] = millis();
    } else {
      ledcWrite(chFwd, 0);
      ledcWrite(chRev, 0);
    }
  #endif

  appliedMotorDir[idx] = effDir;
  appliedMotorPwm[idx] = effPwm;
}

void stopAllMotors() {
  unsigned long now = millis();
  for (int i = 0; i < 4; i++) {
    if (actualMotorSpeed[i] > 0) {
      lastSpinTime[i] = now;
    }
    targetMotorSpeed[i] = 0;
    actualMotorSpeed[i] = 0;
    motorDir[i] = 0;
    motorDeadTimeUntil[i] = 0;
    rearKickUntil[i] = 0;
    wheelNeedsKick[i] = false;
    applyHardwarePWM(i, 0, 0);
  }
}

void updateMotionRamping() {
  // Khi đang chạy Auto-Line tự động hoàn toàn hoặc Train Line, motorControlLine()/state machine điều khiển trực tiếp 4 bánh;
  // Riêng khi đứng chờ thao tác (Đợi bấm Đến nơi / Đợi xếp hàng xỏ càng / Đợi bấm Trả hàng) vẫn cho phép lái tay bình thường!
  bool inDirectPDLine = (isAutoLineRunning && !isWaitingManualStage()) ||
                        (isTraining && isTrainLineRecActive && !trainObsPaused) ||
                        (isTrainPlaying && !trainObsPaused && !trainPlayCushionActive &&
                         trainPlayIdx < trainBufCount && String(trainBuf[trainPlayIdx].cmd) == "LINE");
  if (inDirectPDLine) return;

  static unsigned long lastRampTime = 0;
  unsigned long now = millis();
  if (now - lastRampTime < 10) return; // 100Hz đồng bộ mượt cả 4 bánh
  lastRampTime = now;

  // Đang trong nhịp nghỉ đồng bộ khi đảo chiều -> giữ CẢ 4 BÁNH = 0 rồi xuất phát cùng 1 thời điểm!
  if (now < globalMotorDeadTimeUntil) {
    for (int i = 0; i < 4; i++) {
      if (actualMotorSpeed[i] != 0) {
        actualMotorSpeed[i] = 0;
        applyHardwarePWM(i, 0, 0);
      }
    }
    return;
  }

  for (int i = 0; i < 4; i++) {
    if (targetMotorSpeed[i] == 0 || motorDir[i] == 0) {
      if (actualMotorSpeed[i] > 0) {
        actualMotorSpeed[i] = 0;
        rearKickUntil[i] = 0;
        wheelNeedsKick[i] = false;
        applyHardwarePWM(i, 0, 0);
      }
      continue;
    }

    // Bứt phá tức thì 85ms đồng bộ theo kickMotorPwm[i] (trượt ngang ưu tiên M2/M3=248, M0/M1=222)!
    if (wheelNeedsKick[i]) {
      wheelNeedsKick[i] = false;
      rearKickUntil[i] = now + REAR_KICK_MS;
      actualMotorSpeed[i] = kickMotorPwm[i];
      applyHardwarePWM(i, motorDir[i], kickMotorPwm[i]);
      continue;
    }
    if (rearKickUntil[i] != 0) {
      if (now < rearKickUntil[i]) {
        applyHardwarePWM(i, motorDir[i], kickMotorPwm[i]);
        continue;
      } else {
        rearKickUntil[i] = 0;
        // Rơi xuống nhánh actualMotorSpeed[i] > targetMotorSpeed[i] để giảm dần êm theo RAMP_STEP_DOWN (22),
        // tránh tụt xung đột ngột làm khựng bánh đang gánh gạch cân bằng!
      }
    }

    if (actualMotorSpeed[i] < targetMotorSpeed[i]) {
      if (actualMotorSpeed[i] < START_MIN_PWM) {
        actualMotorSpeed[i] = min(START_MIN_PWM, targetMotorSpeed[i]);
      } else {
        actualMotorSpeed[i] = min(actualMotorSpeed[i] + RAMP_STEP_UP, targetMotorSpeed[i]);
      }
      applyHardwarePWM(i, motorDir[i], actualMotorSpeed[i]);
    } else if (actualMotorSpeed[i] > targetMotorSpeed[i]) {
      actualMotorSpeed[i] = max(actualMotorSpeed[i] - RAMP_STEP_DOWN, targetMotorSpeed[i]);
      applyHardwarePWM(i, motorDir[i], actualMotorSpeed[i]);
    }
  }
}

void setTargetMecanumIndividual(int8_t flDir, int flSpd, int8_t frDir, int frSpd,
                                int8_t blDir, int blSpd, int8_t brDir, int brSpd) {
  unsigned long now = millis();
  int dirs[4] = { blDir, brDir, flDir, frDir };
  int spds[4] = { blSpd, brSpd, flSpd, frSpd };

  int maxPwm = getMaxMotorPwm();
  unsigned long revDead = isAutoLineRunning ? 35 : REV_DEADTIME_MS;

  bool anyWheelReversing = false;
  for (int i = 0; i < 4; i++) {
    int newDir = dirs[i];
    int reqSpd = min(spds[i], maxPwm);
    if (newDir != 0 && reqSpd > 0) {
      bool revActive  = (motorDir[i] != 0 && motorDir[i] != newDir && actualMotorSpeed[i] > 0);
      bool revInertia = (lastPhysicalDir[i] != 0 && lastPhysicalDir[i] != newDir &&
                         (now - lastSpinTime[i] < INERTIA_MEMORY_MS));
      if (revActive || revInertia) {
        anyWheelReversing = true;
        break;
      }
    }
  }

  if (anyWheelReversing) {
    globalMotorDeadTimeUntil = now + revDead;
    for (int i = 0; i < 4; i++) {
      actualMotorSpeed[i] = 0;
      rearKickUntil[i] = 0;
      applyHardwarePWM(i, 0, 0);
    }
  }

  for (int i = 0; i < 4; i++) {
    int newDir = dirs[i];
    int reqSpd = min(spds[i], maxPwm);
    // Đã tách 2 pack pin 3S độc lập (4 bánh L298N | BTS7960 cột nâng, chung Star-GND) -> BỎ giới hạn dòng cũ (145 PWM)

    if (newDir == 0 || reqSpd <= 0) {
      if (actualMotorSpeed[i] > 0) lastSpinTime[i] = now;
      targetMotorSpeed[i] = 0;
      actualMotorSpeed[i] = 0;
      motorDir[i] = 0;
      rearKickUntil[i] = 0;
      wheelNeedsKick[i] = false;
      applyHardwarePWM(i, 0, 0);
    } else {
      bool wasStopped = (actualMotorSpeed[i] == 0);
      motorDir[i] = newDir;
      float calcF = (float)reqSpd * wheelGain[i];
      if (i == 0 || i == 3) calcF *= trimLeft;
      else calcF *= trimRight;
      targetMotorSpeed[i] = constrain((int)roundf(calcF), 0, 248);

      // Kích bứt phá thắng ma sát tĩnh đồng thời CẢ 4 BÁNH theo 3 mức lực phân bổ đầu/đuôi:
      // Mức 1 (powerLevel == 0): 2 bánh đầu dò line (M2/M3) 248, đầu nâng (M0/M1) 220
      // Mức 2 (powerLevel == 1): cả 4 bánh đều nhau 248 (100% cân bằng)
      // Mức 3 (powerLevel == 2): 2 bánh đầu nâng hạ (M0/M1) 248, đầu dò line (M2/M3) 220
      bool shouldKick = true;
      int baseKick = 248;
      if (powerLevel == 0)      baseKick = (i >= 2) ? 248 : 220;
      else if (powerLevel == 2) baseKick = (i < 2)  ? 248 : 220;
      else                      baseKick = 248;
      kickMotorPwm[i] = constrain((int)roundf((float)baseKick * wheelGain[i]), 0, 248);
      if (wasStopped) {
        if (!anyWheelReversing && now >= globalMotorDeadTimeUntil) {
          if (shouldKick) {
            rearKickUntil[i] = now + REAR_KICK_MS;
            wheelNeedsKick[i] = false;
            actualMotorSpeed[i] = kickMotorPwm[i];
            applyHardwarePWM(i, motorDir[i], kickMotorPwm[i]);
          } else {
            actualMotorSpeed[i] = min(START_MIN_PWM, targetMotorSpeed[i]);
            applyHardwarePWM(i, motorDir[i], actualMotorSpeed[i]);
          }
        } else {
          wheelNeedsKick[i] = shouldKick;
        }
      }
    }
  }

  Serial.printf("[PWM 4 BÁNH] BL=%d(%+d) | BR=%d(%+d) | FL=%d(%+d) | FR=%d(%+d)\n",
                targetMotorSpeed[0], motorDir[0],
                targetMotorSpeed[1], motorDir[1],
                targetMotorSpeed[2], motorDir[2],
                targetMotorSpeed[3], motorDir[3]);
}

void setTargetMecanum(int8_t fl, int8_t fr, int8_t bl, int8_t br, int spd) {
  setTargetMecanumIndividual(fl, spd, fr, spd, bl, spd, br, spd);
}

void setMotion(int8_t fl, int8_t fr, int8_t bl, int8_t br, String motionCode) {
  if (motionCode == "S") {
    stopAllMotors();
    currentMotion = "S";
    return;
  }
  int maxPwm = getMaxMotorPwm();
  currentMotion = motionCode;

  int effSpd = currentSpeed;
  if (motionCode == "SL" || motionCode == "SR") {
    effSpd = max(currentSpeed, 226);
  } else if (motionCode == "FL" || motionCode == "FR" || motionCode == "BL" || motionCode == "BR") {
    effSpd = currentSpeed + 35;
  } else if (motionCode == "TL" || motionCode == "TR") {
    effSpd = currentSpeed + 25;
  } else if (abs(fl) == 1 && abs(fr) == 1 && abs(bl) == 1 && abs(br) == 1) {
    effSpd = max(currentSpeed, 185);
  }
  effSpd = constrain(effSpd, 135, maxPwm);

  if (powerLevel == 0) {
    // Mức 1: 2 bánh chiều dò line (M2=FL, M3=FR) siêu mạnh, 2 bánh nâng hạ (M0=BL, M1=BR) bình thường
    int frontSpd = 248;
    int rearSpd  = constrain(effSpd, 135, 200);
    setTargetMecanumIndividual(fl, frontSpd, fr, frontSpd, bl, rearSpd, br, rearSpd);
  } else if (powerLevel == 2) {
    // Mức 3: 2 bánh đầu nâng hạ (M0=BL, M1=BR) siêu mạnh, 2 bánh dò line (M2=FL, M3=FR) bình thường
    int rearSpd  = 248;
    int frontSpd = constrain(effSpd, 135, 200);
    setTargetMecanumIndividual(fl, frontSpd, fr, frontSpd, bl, rearSpd, br, rearSpd);
  } else {
    // Mức 2: cả 4 bánh quay đều nhau 100%
    setTargetMecanum(fl, fr, bl, br, effSpd);
  }
}

void executeMotion(String cmd) {
  if (cmd == "S") {
    stopAllMotors();
    currentMotion = "S";
    return;
  }

  lastMotionForkMode = isForkliftMode;
  if (!isForkliftMode) {
    // CHẾ ĐỘ 1: BÊN DÒ LINE / ĐI BÌNH THƯỜNG (CRUISE MODE - ĐẦU CẢM BIẾN)
    if (cmd == "F")       setMotion( 1,  1,  1,  1, "F");
    else if (cmd == "B")  setMotion(-1, -1, -1, -1, "B");
    else if (cmd == "SL") setMotion( 1, -1,  1, -1, "SL");
    else if (cmd == "SR") setMotion(-1,  1, -1,  1, "SR");
    else if (cmd == "TL") setMotion( 1, -1, -1,  1, "TL");
    else if (cmd == "TR") setMotion(-1,  1,  1, -1, "TR");
    else if (cmd == "FL") setMotion( 1,  0,  0,  1, "FL");
    else if (cmd == "FR") setMotion( 0,  1,  1,  0, "FR");
    else if (cmd == "BL") setMotion(-1,  0,  0, -1, "BL");
    else if (cmd == "BR") setMotion( 0, -1, -1,  0, "BR");
  } else {
    // CHẾ ĐỘ 2: BÊN NÂNG HẠ (FORKLIFT MODE - ĐẦU CỘT NÂNG)
    if (cmd == "F")       setMotion(-1, -1, -1, -1, "F");
    else if (cmd == "B")  setMotion( 1,  1,  1,  1, "B");
    else if (cmd == "SL") setMotion(-1,  1, -1,  1, "SL");
    else if (cmd == "SR") setMotion( 1, -1,  1, -1, "SR");
    else if (cmd == "TL") setMotion( 1, -1, -1,  1, "TL");
    else if (cmd == "TR") setMotion(-1,  1,  1, -1, "TR");
    else if (cmd == "FL") setMotion( 0, -1, -1,  0, "FL");
    else if (cmd == "FR") setMotion(-1,  0,  0, -1, "FR");
    else if (cmd == "BL") setMotion( 0,  1,  1,  0, "BL");
    else if (cmd == "BR") setMotion( 1,  0,  0,  1, "BR");
  }
}

// -----------------------------------------------------------------------------
// 7. THUẬT TOÁN BÁM LINE PID (P + I + D) TCRT5000L 5 MẮT FINAL (1000Hz + LỌC NHIỄU)
// -----------------------------------------------------------------------------
void resetLinePDState() {
  currentLineError = 0.0f;
  lastLineError = 0.0f;
  lineIntegral = 0.0f;
  lineDerivative = 0.0f;
  outerEdgeSinceMs = 0;
  obstacleConfirmCount = 0;
  lastLineControlTime = 0;
  lineErrFilt = 0.0f;
  pendingStrafe = 0;
  adaptiveBaseF = 0.0f;
  centerLockSince = 0;
  int initSpd = calculatePWM(lineSpeedPercent);
  lastValidLeftSpeed = initSpd;
  lastValidRightSpeed = initSpd;
}

// Tính sai số vị trí error từ 5 mắt TCRT5000L theo đúng chuẩn dấu của code mẫu:
// - Vạch đen ở bên TRÁI (S1/S2: xe đang chệch sang Phải) -> error > 0 (+0.5 .. +2.0) -> leftSpeed = base - corr (giảm), rightSpeed = base + corr (tăng) -> Rẽ Trái về tâm S3!
// - Vạch đen ở bên PHẢI (S4/S5: xe đang chệch sang Trái) -> error < 0 (-0.5 .. -2.0) -> leftSpeed = base - corr (tăng), rightSpeed = base + corr (giảm) -> Rẽ Phải về tâm S3!
// - Vạch đen ở CHÍNH GIỮA (S3)                           -> error = 0.0              -> leftSpeed = rightSpeed = baseSpeed -> Đi thẳng chính giữa line!
float computeLinePositionError(int s1, int s2, int s3, int s4, int s5, int activeCount) {
  if (activeCount <= 0 || activeCount >= 5) return 0.0f;
  if (s3 == 1 && s1 == 0 && s2 == 0 && s4 == 0 && s5 == 0) return  0.00f; // Chính giữa S3
  if (s2 == 1 && s3 == 1 && s1 == 0 && s4 == 0 && s5 == 0) return  0.50f; // Chớm lệch Trái (S2+S3)
  if (s3 == 1 && s4 == 1 && s1 == 0 && s2 == 0 && s5 == 0) return -0.50f; // Chớm lệch Phải (S3+S4)
  if (s2 == 1 && s1 == 0 && s3 == 0 && s4 == 0 && s5 == 0) return  1.00f; // Lệch Trái vừa (S2 - giống hệt error = +1 của code mẫu!)
  if (s4 == 1 && s1 == 0 && s2 == 0 && s3 == 0 && s5 == 0) return -1.00f; // Lệch Phải vừa (S4 - giống hệt error = -1 của code mẫu!)
  if (s1 == 1 && s2 == 1 && s3 == 0 && s4 == 0 && s5 == 0) return  1.50f; // Lệch Trái nhiều (S1+S2)
  if (s4 == 1 && s5 == 1 && s1 == 0 && s2 == 0 && s3 == 0) return -1.50f; // Lệch Phải nhiều (S4+S5)
  if (s1 == 1 && s2 == 0 && s3 == 0 && s4 == 0 && s5 == 0) return  2.00f; // Mép ngoài cùng Trái (S1)
  if (s5 == 1 && s1 == 0 && s2 == 0 && s3 == 0 && s4 == 0) return -2.00f; // Mép ngoài cùng Phải (S5)
  float weightedSum = (s1 * 2.0f) + (s2 * 1.0f) + (s4 * -1.0f) + (s5 * -2.0f);
  return weightedSum / (float)activeCount;
}

// Bộ điều khiển PID 3 khâu (P + I + D) áp dụng chuẩn công thức code mẫu + bù vùng chết L298N giúp bám line siêu chuẩn cả khi đi chậm:
//   correction = Kp * error + Ki * integral + Kd * derivative
//   leftSpeed  = baseSpeed - correction
//   rightSpeed = baseSpeed + correction
void computeLinePIDSpeeds(int s1, int s2, int s3, int s4, int s5,
                          float error, int baseSpeed, int maxPwm, unsigned long now,
                          int &outLeftSpeed, int &outRightSpeed) {
  // ===== PID BÁM LINE V2: ƯU TIÊN ĐI THẲNG, ÍT LẮC, TỰ NẮN KHI LỆCH NHẸ =====
  // 1. LỌC SAI SỐ: lọc thông thấp khi lệch nhẹ (khử giật 0.5 nấc của 5 mắt số), bỏ lọc khi cua gắt để phản ứng tức thì
  float rawAbs = fabs(error);
  float alpha  = (rawAbs >= 1.4f) ? 1.0f : 0.40f;
  lineErrFilt += (error - lineErrFilt) * alpha;
  float e  = lineErrFilt;
  float ae = fabs(e);

  // 2. VÙNG CHẾT MỀM (|e| <= 0.12 coi như đúng tâm -> 2 bên bằng nhau, đi thẳng tuyệt đối)
  const float DB = 0.12f;
  float eEff = 0.0f;
  if (ae > DB) eEff = (e > 0.0f) ? (ae - DB) : -(ae - DB);

  // 3. KHÂU I (TÍCH PHÂN) KÈM ANTI-WINDUP & XẢ NHANH KHI ĐÃ VÀO TÂM S3 (bù lệch tĩnh khi xe bị nghiêng đều 1 bên)
  if (ae < 0.05f || (e * lastLineError < 0.0f)) {
    lineIntegral *= 0.25f;
    if (fabs(lineIntegral) < 0.02f) lineIntegral = 0.0f;
  } else if (ae <= 1.8f) {
    lineIntegral = constrain(lineIntegral + (e * 0.05f), -6.0f, 6.0f);
  }

  // 4. KHÂU D (VI PHÂN) TRÊN SAI SỐ ĐÃ LỌC, LỌC THÔNG THẤP CHỐNG LẮC ĐUÔI
  float deltaErr = e - lastLineError;
  lastLineError = e;
  if (fabs(deltaErr) > 0.005f) {
    lineDerivative = constrain((lineDerivative * 0.74f) + (deltaErr * 1.20f), -2.5f, 2.5f);
  } else {
    lineDerivative *= 0.84f;
    if (fabs(lineDerivative) < 0.02f) lineDerivative = 0.0f;
  }

  // 5. GAIN SCHEDULING: lệch nhẹ -> Kp chỉ ~60% (êm, không lắc); lệch lớn -> 100% (bẻ lái dứt khoát)
  float spdScale = constrain((float)baseSpeed / 135.0f, 0.72f, 1.25f);
  float kpSched  = 0.60f + 0.40f * fminf(1.0f, ae / 1.5f);
  float correction = (lineKp * spdScale * kpSched * eEff) + (lineKi * lineIntegral) + ((lineKd * spdScale) * lineDerivative);

  // 6. MECANUM STRAFE ASSIST: lệch nhẹ (<= 1.2) -> phần lớn dùng TRƯỢT NGANG kéo thân xe về tâm line,
  //    giảm bẻ lái 35% => mũi xe giữ thẳng, không lắc lư. (e > 0: line nằm bên TRÁI -> trượt Trái)
  pendingStrafe = 0;
  if (lineStrafeAssist && ae > DB && ae <= 1.2f) {
    float st = LINE_STRAFE_GAIN * constrain(e, -1.2f, 1.2f);
    if (lineSteerInverted) st = -st;
    pendingStrafe = (int)roundf(st);
    correction *= 0.65f;
  }
  if (lineSteerInverted) correction = -correction;

  // Khi vào cua lệch >= 1.0 (mắt S2/S4 hoặc S1/S5), hạ nhẹ tốc độ tâm cua để xe không văng khỏi line
  int dynamicBase = baseSpeed;
  if (fabs(error) >= 0.9f) {
    dynamicBase = max(min(baseSpeed, 120), baseSpeed - (int)roundf(fabs(error) * 8.0f));
  }

  // 4. CÔNG THỨC VI SAI CHUẨN CODE MẪU:
  //    leftSpeed  = dynamicBase - correction
  //    rightSpeed = dynamicBase + correction
  int leftSpeed  = dynamicBase - (int)roundf(correction);
  int rightSpeed = dynamicBase + (int)roundf(correction);

  // 5. BÙ VÙNG CHẾT CẦU H L298N ĐỂ XE ĐI CHẬM VẪN CĂN GIỮA LINE CỰC NHẠY:
  //    - Khi chớm lệch nhẹ (|error| <= 0.55): giữ cả 2 bên tiến >= 78 PWM để 4 bánh cùng lăn mượt đưa S3 về giữa vạch.
  //    - Khi lệch hẳn sang mắt ngoài (|error| >= 1.4) mà bánh trong cần đảo chiều (< 0): cấp tối thiểu -92 PWM để thắng ma sát xoay mũi xe ngay!
  //    (CẬP NHẬT: ngưỡng quay thực tế của xe 3kg qua L298N là ~120 PWM -> KHÔNG BAO GIỜ để bánh trong rơi vào vùng chết 0..120:
  //     hoặc lăn >= 120, hoặc dừng hẳn (0), hoặc đảo chiều >= -120 -> hết hiện tượng bánh trong bị kéo lê!)
  const int MIN_ROLL_PWM = 120;
  if (fabs(error) <= 0.55f) {
    leftSpeed  = constrain(leftSpeed,  MIN_ROLL_PWM, maxPwm);
    rightSpeed = constrain(rightSpeed, MIN_ROLL_PWM, maxPwm);
  } else {
    if (leftSpeed < 0 && leftSpeed > -MIN_ROLL_PWM)   leftSpeed  = (fabs(error) >= 1.4f) ? -MIN_ROLL_PWM : 0;
    if (rightSpeed < 0 && rightSpeed > -MIN_ROLL_PWM) rightSpeed = (fabs(error) >= 1.4f) ? -MIN_ROLL_PWM : 0;
    if (leftSpeed > 0 && leftSpeed < MIN_ROLL_PWM)    leftSpeed  = 0;
    if (rightSpeed > 0 && rightSpeed < MIN_ROLL_PWM)  rightSpeed = 0;
  }

  leftSpeed  = constrain(leftSpeed,  -maxPwm, maxPwm);
  rightSpeed = constrain(rightSpeed, -maxPwm, maxPwm);

  outLeftSpeed  = leftSpeed;
  outRightSpeed = rightSpeed;
  lastValidLeftSpeed  = leftSpeed;
  lastValidRightSpeed = rightSpeed;
}

void motorControlLine(int leftSpeed, int rightSpeed, String code);

// Khi 5 mắt không thấy vạch đen (activeCount == 0):
// - Trong thời gian rất ngắn (< 220ms khi đi thẳng, hoặc < 550ms khi đang ôm cua ở mắt ngoài S1/S5): giữ góc lái PID để vượt qua khe hở giữa 2 mắt cảm biến.
// - Nếu quá thời gian trên mà vẫn KHÔNG tìm thấy line -> Trả về false để xe DỪNG HẲN LẠI (hết line thì không tự đi nữa!).
bool handlePIDLineGapOrRecovery(int baseSpeed, int maxPwm, unsigned long now, String &outStatus) {
  unsigned long lostDuration = now - lastLineSeenTime;

  // Trường hợp 1: Trước đó đang đi thẳng ở tâm line (|lastNonZeroError| <= 0.6f):
  // Chỉ duy trì qua khe mắt tối đa 220ms; nếu quá 220ms không có vạch -> ĐÃ HẾT LINE -> DỪNG XE!
  if (fabs(lastNonZeroError) <= 0.6f) {
    if (lostDuration < 220) {
      motorControlLine(baseSpeed, baseSpeed, "LINE_F");
      outStatus = "🎯 PID Đang tiến thẳng bám tâm line...";
      return true;
    }
    return false;
  }

  // Trường hợp 2: Trước đó vạch vừa chạm mắt ngoài (đang vào cua) -> cho phép kéo mũi xe tối đa 550ms để bắt khúc cua;
  // Nếu quá 550ms vẫn không tìm thấy line -> ĐÃ HẾT LINE -> DỪNG XE!
  if (lostDuration < 550) {
    float errHold = lastNonZeroError;
    int outerSpd = min(maxPwm, baseSpeed + 38);
    int innerSpd = -120;
    if (lineSteerInverted) errHold = -errHold;
    if (errHold > 0) {
      motorControlLine(innerSpd, outerSpd, "LINE_TL");
      outStatus = "↩️ Xe chệch Phải -> PID tự căn Trái bắt lại tâm line...";
    } else {
      motorControlLine(outerSpd, innerSpd, "LINE_TR");
      outStatus = "↪️ Xe chệch Trái -> PID tự căn Phải bắt lại tâm line...";
    }
    return true;
  }

  return false;
}

// Đọc 5 mắt cảm biến TCRT5000L siêu nhạy 1000Hz (1ms/lần) kèm lọc đa số 5 mẫu (~12µs) diệt sạch nhiễu PWM motor!
void readLineSensors() {
  unsigned long now = millis();
  if (now - lastLineSampleTime < 1) return;
  lastLineSampleTime = now;

  int highCount = 0;
  for (int i = 0; i < 5; i++) {
    int p = LINE_PINS[i];
    int sum = (digitalRead(p) == HIGH) + (digitalRead(p) == HIGH) +
              (digitalRead(p) == HIGH) + (digitalRead(p) == HIGH) + (digitalRead(p) == HIGH);
    lineRawVal[i] = (sum >= 3) ? 1 : 0;
    if (lineRawVal[i] == 1) highCount++;
  }

  if (linePolarityMode == 2) {
    if (!isAutoLineRunning || !linePolarityLocked) {
      if (highCount == 1 || highCount == 2) {
        activeBlackIsHigh = true;
      } else if (highCount == 3 || highCount == 4) {
        activeBlackIsHigh = false;
      }
    }
  } else if (linePolarityMode == 1) {
    activeBlackIsHigh = true;
  } else {
    activeBlackIsHigh = false;
  }

  for (int i = 0; i < 5; i++) {
    lineSensorVal[i] = activeBlackIsHigh ? lineRawVal[i] : (1 - lineRawVal[i]);
  }
}

// Điều khiển trực tiếp đồng bộ 4 bánh khi dò line (học hỏi đúng cấu trúc motorControl(leftSpeed, rightSpeed) của code mẫu):
// Left = {bl(0), fr(3)}, Right = {br(1), fl(2)} -> Khi đi thẳng (leftSpeed == rightSpeed), CẢ 4 BÁNH xuất PWM tức thì bằng nhau 100%!
void motorControlLine(int leftSpeed, int rightSpeed, String code) {
  unsigned long now = millis();
  int maxPwm = getMaxMotorPwm();
  leftSpeed  = constrain(leftSpeed,  -maxPwm, maxPwm);
  rightSpeed = constrain(rightSpeed, -maxPwm, maxPwm);

  int st = pendingStrafe;   // thành phần trượt ngang hỗ trợ (+ = trượt Trái), dùng 1 lần
  pendingStrafe = 0;
  int signedSpds[4] = {
    leftSpeed  + st,   // [0] BL
    rightSpeed - st,   // [1] BR
    rightSpeed + st,   // [2] FL (tên code, thực tế Trước-Phải)
    leftSpeed  - st    // [3] FR (tên code, thực tế Trước-Trái)
  };
  for (int i = 0; i < 4; i++) {
    int v = signedSpds[i];
    if (st != 0) {   // tránh vùng chết L298N: <60 -> dừng, 60..120 -> 120
      int av = abs(v);
      if (av > 0 && av < 120) v = (av >= 60) ? ((v > 0) ? 120 : -120) : 0;
    }
    signedSpds[i] = constrain(v, -maxPwm, maxPwm);
  }

  for (int i = 0; i < 4; i++) {
    int rawSpd = signedSpds[i];
    int newDir = (rawSpd > 0) ? 1 : ((rawSpd < 0) ? -1 : 0);
    int magSpd = abs(rawSpd);

    if (newDir == 0 || magSpd == 0) {
      if (actualMotorSpeed[i] > 0) lastSpinTime[i] = now;
      targetMotorSpeed[i] = 0;
      actualMotorSpeed[i] = 0;
      motorDir[i] = 0;
      applyHardwarePWM(i, 0, 0);
      continue;
    }

    float pwrScale = 1.0f;
    if (powerLevel == 0 && i >= 2)      pwrScale = 1.28f; // Mức 1: 2 bánh đầu dò line (M2/M3) siêu mạnh
    else if (powerLevel == 2 && i < 2)  pwrScale = 1.28f; // Mức 3: 2 bánh đầu nâng hạ (M0/M1) siêu mạnh
    float scaled = (float)magSpd * pwrScale * wheelGain[i];
    if (i == 0 || i == 3) scaled *= trimLeft;
    else scaled *= trimRight;
    int reqPwm = constrain((int)roundf(scaled), 0, 248);

    motorDir[i] = newDir;
    targetMotorSpeed[i] = reqPwm;
    actualMotorSpeed[i] = reqPwm;
    applyHardwarePWM(i, newDir, reqPwm);
  }

  currentMotion = code;
}

void stopAutoLine(String reason);
void stopTrainPlayback(String reason);
void stopForklift();
void liftUp();
void liftDown();

// ---- LƯU BỀN VỮNG PID (Kp, Ki, Kd) + MỨC LỰC (powerLevel) VÀO FLASH NVS ----
bool cfgDirty = false;
unsigned long cfgDirtyAt = 0;
void markCfgDirty() { cfgDirty = true; cfgDirtyAt = millis(); }

void loadConfigFromFlash() {
  Preferences cfg;
  cfg.begin("agv_cfg", true);
  lineKp = constrain(cfg.getFloat("kp", lineKp), 5.0f, 120.0f);
  lineKi = constrain(cfg.getFloat("ki", lineKi), 0.0f, 50.0f);
  lineKd = constrain(cfg.getFloat("kd", lineKd), 0.0f, 120.0f);
  powerLevel = constrain((int)cfg.getUChar("pwr", (uint8_t)powerLevel), 0, 2);
  tunePassMs     = constrain(cfg.getInt("pass",  tunePassMs),     300, 8000);
  tuneSideMs     = constrain(cfg.getInt("side",  tuneSideMs),     0,   3000);
  tuneReachCm    = constrain(cfg.getInt("reach", tuneReachCm),    -40, 80);
  tuneLiftMs     = constrain(cfg.getInt("lift",  tuneLiftMs),     1000, 16000);
  tuneDecisionMs = constrain(cfg.getInt("dec",   tuneDecisionMs), 0,   10000);
  dodgeMode      = constrain(cfg.getInt("dg",    dodgeMode),      0,   1);
  lineStrafeAssist = cfg.getBool("sa", lineStrafeAssist);
  cfg.end();
  Serial.printf("[NVS] Đã nạp cấu hình: Kp=%.1f Ki=%.2f Kd=%.1f | powerLevel=%d\n", lineKp, lineKi, lineKd, powerLevel);
}

// Ghi Flash trễ 2s sau lần chỉnh cuối (chống mòn Flash khi kéo thanh trượt) và KHÔNG ghi khi xe đang tự chạy line
void saveConfigIfNeeded() {
  if (!cfgDirty || millis() - cfgDirtyAt < 2000 || isAutoLineRunning) return;
  cfgDirty = false;
  Preferences cfg;
  cfg.begin("agv_cfg", false);
  cfg.putFloat("kp", lineKp);
  cfg.putFloat("ki", lineKi);
  cfg.putFloat("kd", lineKd);
  cfg.putUChar("pwr", (uint8_t)powerLevel);
  cfg.putInt("pass", tunePassMs);
  cfg.putInt("side", tuneSideMs);
  cfg.putInt("reach", tuneReachCm);
  cfg.putInt("lift", tuneLiftMs);
  cfg.putInt("dec", tuneDecisionMs);
  cfg.putInt("dg", dodgeMode);
  cfg.putBool("sa", lineStrafeAssist);
  cfg.end();
  Serial.printf("[NVS] 💾 Đã lưu Flash: Kp=%.1f Ki=%.2f Kd=%.1f | powerLevel=%d\n", lineKp, lineKi, lineKd, powerLevel);
}

void loadWheelGainsFromFlash() {
  trainPrefs.begin("agv_whl_v2", true);
  for (int i = 0; i < 4; i++) {
    String key = "wg" + String(i);
    int pct = trainPrefs.getUChar(key.c_str(), DEFAULT_WHEEL_GAIN_PCT[i]);
    wheelGain[i] = constrain(pct, 70, 140) / 100.0f;
  }
  trainPrefs.end();
}

void saveWheelGainsToFlash() {
  trainPrefs.begin("agv_whl_v2", false);
  for (int i = 0; i < 4; i++) {
    String key = "wg" + String(i);
    int pct = constrain((int)roundf(wheelGain[i] * 100.0f), 70, 140);
    trainPrefs.putUChar(key.c_str(), (uint8_t)pct);
  }
  trainPrefs.end();
}

// Hàm kiểm tra trực tiếp từng bánh riêng lẻ (chẩn đoán ngay bánh nào phía càng nâng không quay!)
void runSingleWheelDiagnostic(int wheelIdx) {
  const char* names[4] = {
    "M0: BL Sau-Trái phía càng nâng (D12/D13)",
    "M1: BR Sau-Phải phía càng nâng (D27/D14)",
    "M2: FL Trước-Phải phía cảm biến (D26/D25)",
    "M3: FR Trước-Trái phía cảm biến (D33/D32)"
  };
  if (isAutoLineRunning) stopAutoLine("Chạy kiểm tra động cơ");
  if (isTrainPlaying) stopTrainPlayback("Chạy kiểm tra động cơ");
  stopAllMotors();
  stopForklift();

  int startIdx = (wheelIdx >= 0 && wheelIdx < 4) ? wheelIdx : 0;
  int endIdx   = (wheelIdx >= 0 && wheelIdx < 4) ? wheelIdx : 3;

  for (int i = startIdx; i <= endIdx; i++) {
    Serial.printf("[TEST BÁNH] Đang quay TIẾN 200 PWM -> %s\n", names[i]);
    applyHardwarePWM(i, 1, 200);
    smartDelay(700);
    applyHardwarePWM(i, 0, 0);
    smartDelay(200);
    Serial.printf("[TEST BÁNH] Đang quay LÙI  200 PWM -> %s\n", names[i]);
    applyHardwarePWM(i, -1, 200);
    smartDelay(700);
    applyHardwarePWM(i, 0, 0);
    smartDelay(250);
  }
  stopAllMotors();
  sonarHistorySeq++;
  lastRadarLog = (wheelIdx >= 0 && wheelIdx < 4)
    ? ("🔧 [TEST] Đã chạy kiểm tra " + String(names[wheelIdx]))
    : "🔧 [TEST] Đã quay kiểm tra lần lượt cả 4 bánh (M0->M3)!";
  Serial.println(lastRadarLog);
}

// Điều khiển cặp bánh Trái / Phải trực tiếp qua motorControlLine cho các bước vòng cung né vật cản:
// dirLeftPair (+1/-1) * spdLeftPair -> Cụm bánh Trái {BL(0), FR(3)}
// dirRightPair (+1/-1) * spdRightPair -> Cụm bánh Phải {BR(1), FL(2)}
void driveLineSteer(int8_t dirLeftPair, int spdLeftPair,
                    int8_t dirRightPair, int spdRightPair, String code) {
  int leftSigned  = (int)dirLeftPair  * spdLeftPair;
  int rightSigned = (int)dirRightPair * spdRightPair;
  if (lineSteerInverted) {
    motorControlLine(rightSigned, leftSigned, code);
  } else {
    motorControlLine(leftSigned, rightSigned, code);
  }
}

// Rẽ vòng cung mượt tiến tới (dùng cho dự phòng quét Zig-Zag chữ S khi tìm line)
void driveArcSteer(int8_t turnDir, int outerPwm, int innerSignedPwm, const char* code) {
  int8_t inDir = (innerSignedPwm > 0) ? 1 : ((innerSignedPwm < 0) ? -1 : 0);
  int    inSpd = abs(innerSignedPwm);
  if (turnDir > 0) {
    driveLineSteer(1, outerPwm, inDir, inSpd, code);
  } else {
    driveLineSteer(inDir, inSpd, 1, outerPwm, code);
  }
}

// =============================================================================
// MISSION: TRƯỢT NGANG NÉ VẬT CẢN / NHẬN DIỆN HÀNG / NÂNG - HẠ PALLET
// Chỉ số bánh: [0]=BL, [1]=BR, [2]=FL(tên code), [3]=FR(tên code). dir +1 = hướng tiến của ĐẦU CẢM BIẾN.
//   Tiến {1,1,1,1} | Lùi {-1,-1,-1,-1} | Trượt Trái {1,-1,1,-1} | Trượt Phải {-1,1,-1,1}
//   Xoay Trái {-1,1,1,-1} | Xoay Phải {1,-1,-1,1}   (đúng bảng executeMotion chế độ Cruise)
// =============================================================================
void driveWheelsPairPwm(int8_t d0, int8_t d1, int8_t d2, int8_t d3, int rearPwm, int frontPwm, const char* code) {
  int8_t dirs[4] = {d0, d1, d2, d3};
  int pwms[4]    = {rearPwm, rearPwm, frontPwm, frontPwm};
  unsigned long now = millis();
  for (int i = 0; i < 4; i++) {
    int p = constrain(pwms[i], 0, 248);
    if (dirs[i] == 0 || p == 0) {
      if (actualMotorSpeed[i] > 0) lastSpinTime[i] = now;
      targetMotorSpeed[i] = 0;
      actualMotorSpeed[i] = 0;
      motorDir[i] = 0;
      applyHardwarePWM(i, 0, 0);
      continue;
    }
    float scaled = (float)p * wheelGain[i];
    scaled *= (i == 0 || i == 3) ? trimLeft : trimRight;
    int req = constrain((int)roundf(scaled), 0, 248);
    motorDir[i] = dirs[i];
    targetMotorSpeed[i] = req;
    actualMotorSpeed[i] = req;
    applyHardwarePWM(i, dirs[i], req);
  }
  currentMotion = String(code);
}

void driveWheelsDirect(int8_t d0, int8_t d1, int8_t d2, int8_t d3, int pwm, const char* code) {
  driveWheelsPairPwm(d0, d1, d2, d3, pwm, pwm, code);
}

// Xoay tâm đối xứng 4 bánh phục vụ né vật cản Bug2 + Vòng cung chữ S
// (dùng cùng cơ cấu xoay 4 bánh đối xứng đã kiểm chứng khỏe & đều ở bước quay 180° — KHÔNG bị chết bánh trong vùng chết L298N!)
// turnDir > 0: xoay PHẢI (TR: BL+1, BR-1, FL-1, FR+1) | turnDir < 0: xoay TRÁI (TL: BL-1, BR+1, FL+1, FR-1)
void driveObsPivot(int8_t turnDir, int pwm, const char* code) {
  int p = constrain(pwm, 130, 248);
  if (turnDir > 0) {
    driveWheelsPairPwm( 1, -1, -1,  1, p, p, code);
  } else {
    driveWheelsPairPwm(-1,  1,  1, -1, p, p, code);
  }
}

// Trượt ngang trực tiếp ưu tiên lực đầu dò line (M2/M3 = frontPwm, M0/M1 = rearPwm) để cân gạch khi né vật cản
void driveStrafeDirect(int8_t dirRight, int rearPwm, int frontPwm, const char* code) {
  driveWheelsPairPwm(
    (int8_t)((dirRight > 0) ? -1 :  1), // [0] BL
    (int8_t)((dirRight > 0) ?  1 : -1), // [1] BR
    (int8_t)((dirRight > 0) ? -1 :  1), // [2] FL (trên đầu dò line)
    (int8_t)((dirRight > 0) ?  1 : -1), // [3] FR (trên đầu dò line)
    rearPwm, frontPwm, code
  );
}

String getMissionStageCode() {
  if (!isAutoLineRunning) return "IDLE";
  switch (lineState) {
    case LINE_WAIT_ON_LINE:         return "WAIT_LINE";
    case LINE_FOLLOWING:            return cargoCarrying ? "RETURNING" : "GOING";
    case LINE_WAIT_ARRIVE_CMD:      return "WAIT_ARRIVE";
    case LINE_TURN_180_PICKUP:      return "TURNING_PICK";
    case LINE_WAIT_MANUAL_LOAD:     return "WAIT_LOAD";
    case LINE_AUTO_LIFT_TO_TOP:
    case LINE_RETURN_ACQUIRE:       return "LIFTING";
    case LINE_WAIT_UNLOAD_CMD:      return "WAIT_UNLOAD";
    case LINE_TURN_180_UNLOAD:
    case LINE_AUTO_LOWER_TO_BOTTOM:
    case LINE_EXTRACT_50CM:         return "UNLOADING";
    default:                        return "AVOID_OBS";
  }
}

void triggerArriveTurn180() {
  stopAllMotors();
  stopForklift();
  if (lineTraveledMeters > savedJourneyMeters) savedJourneyMeters = lineTraveledMeters;
  isAutoLineRunning = true;
  isForkliftMode = false;
  cargoArmed = false;
  cargoCarrying = false;
  pkTurnPhase = 0;
  turnTouchMs = 0;
  pkTurnClearSince = 0;
  pkTurnStuck5Ms = 0;
  obsSidestepSteps = 0;
  lineState = LINE_TURN_180_PICKUP;
  lineStateStartTime = millis();
  triggerShortBeep(180);
  triggerHazard(1500, 350);
  lineStatusText = "🔄 ĐẾN NƠI -> Quay từ từ 180° chuyển đầu nâng hạ tới khi bắt line!";
  sonarHistorySeq++;
  lastRadarLog = "📦 [ĐẾN NƠI] Quay 180° chuyển đầu nâng (gặp line là dừng ngay) -> Đợi xếp hàng & xỏ pallet!";
  Serial.println(lastRadarLog);
}

void triggerLiftAndReturn() {
  stopAllMotors();
  isAutoLineRunning = true;
  cargoArmed = false;
  missionLiftStarted = false;
  forkJogUntil = 0;
  obsSidestepSteps = 0;
  lineState = LINE_AUTO_LIFT_TO_TOP;
  lineStateStartTime = millis();
  triggerShortBeep(140);
  lineStatusText = "⬆️ NÂNG HÀNG: Đang nâng càng liên tục tới công tắc trên (D21)...";
  sonarHistorySeq++;
  lastRadarLog = "⬆️ [NÂNG HÀNG] Nâng liên tục tới D21 -> Tự bám line về điểm đầu!";
  Serial.println(lastRadarLog);
}

void triggerUnloadAndRetract() {
  stopAllMotors();
  stopForklift();
  isAutoLineRunning = true;
  cargoArmed = false;
  pkTurnPhase = 0;
  turnTouchMs = 0;
  pkTurnClearSince = 0;
  pkTurnStuck5Ms = 0;
  obsSidestepSteps = 0;
  lineState = LINE_TURN_180_UNLOAD;
  lineStateStartTime = millis();
  triggerShortBeep(180);
  triggerHazard(1500, 350);
  lineStatusText = "🔄 TRẢ HÀNG -> Quay từ từ 180° -> Hạ càng chạm D16 -> Lùi rút 0,5m!";
  sonarHistorySeq++;
  lastRadarLog = "⬇️ [TRẢ HÀNG] Quay 180° gặp line dừng -> Hạ càng D16 -> Rút càng 0,5m!";
  Serial.println(lastRadarLog);
}

void beginPalletPickup() {
  triggerArriveTurn180();
}

void beginCargoDrop(String reason) {
  triggerUnloadAndRetract();
}

void abortMission(String reason) {
  stopForklift();
  stopAutoLine(reason);
  triggerHazard(3000, 1500);
}

void stopAutoLine(String reason) {
  isAutoLineRunning = false;
  linePolarityLocked = false;
  if (lineState == LINE_AUTO_LIFT_TO_TOP || lineState == LINE_AUTO_LOWER_TO_BOTTOM) stopForklift();
  lineState = LINE_IDLE;
  stopAllMotors();
  // Khôi phục lại tốc độ lái tay ban đầu (không để bị kẹt tốc độ chậm của dò line!)
  currentSpeedPercent = manualSpeedPercent;
  currentSpeed = calculatePWM(manualSpeedPercent);
  lineStatusText = reason;
  sonarHistorySeq++;
  lastRadarLog = "⏹ [DÒ LINE] " + reason;
  Serial.println(lastRadarLog);
}

// Kích hoạt dừng phản xạ tức thì 2s (kèm còi + nháy đèn đỏ) khi gặp vật cản trên line
void triggerObstacleStopReaction() {
  obsClearDuringWaitSince = 0;
  stationCrossSinceMs = 0;
  triggerHazard(2500, 2000); // Còi bíp-bíp + nháy 2 đèn đỏ suốt 2 giây cảnh báo
  stopAllMotors();
  currentMotion = "S";
  surroundBackRetries = 0;
  obsFwdPassCount = 0;
  lineState = LINE_OBS_STOP_WAIT;
  lineStateStartTime = millis();
  lineStatusText = "🚨 Vật cản (" + String(currentDistanceCm) + "cm) -> Dừng cảnh báo & kêu còi 2s!";
  sonarHistorySeq++;
  lastRadarLog = "🚨 [VẬT CẢN " + String(currentDistanceCm) + "cm] Ngừng 2s kêu (nếu đi -> đi tiếp; chắn đường -> quét tìm lối trống)!";
  Serial.println(lastRadarLog);
}

// Khi đang đi né vật cản mà lại gặp vật cản mới hoặc kẹt góc -> DỪNG, LÙI RA & QUÉT LẠI ĐƯỜNG TRỐNG!
void triggerAvoidBackupAndRescan(String reason) {
  stopAllMotors();
  if (currentServoAngle != 90) setServoAngle(90, 200);
  triggerHazard(1600, 800);
  surroundBackRetries++;
  if (surroundBackRetries > 4) {
    stopAutoLine("⛔ Gặp vật cản liên tiếp khi né (hết góc thoát) -> Tự động dừng an toàn!");
    return;
  }
  driveWheelsDirect(-1, -1, -1, -1, 180, "B");
  lineState = LINE_OBS_SURROUND_BACK;
  lineStateStartTime = millis();
  lineStatusText = "⬇️ " + reason;
  sonarHistorySeq++;
  lastRadarLog = "🚨 [VƯỚNG KHI NÉ] " + reason;
  Serial.println(lastRadarLog);
}

void startAutoLine(float meters, int speedPct) {
  isForkliftMode = false; // Đầu cảm biến HC-SR04 & 5 mắt TCRT5000L là đầu tiến
  stopAllMotors();
  stopForklift();
  setServoAngle(90, 260);

  lineTargetMeters = (meters > 0.0f) ? meters : 0.0f;
  lineSpeedPercent = constrain(speedPct, 15, 100);
  lineTraveledMeters = 0.0f;
  savedJourneyMeters = 0.0f;
  outboundActiveMs = 0;
  returnMeters = 0.0f;
  obsSidestepSteps = 0;
  obsFwdPassCount = 0;
  obsSlidePhaseB = false;
  lastMeterUpdateTime = millis();
  lastLineDeviation = 0;
  lastNonZeroError = 0.0f;
  surroundBackRetries = 0;
  obstacleConfirmCount = 0;
  stationCrossSinceMs = 0;
  obsClearDuringWaitSince = 0;
  cargoCarrying = false;
  cargoArmed = false;
  resetLinePDState();

  // Nhận diện và KHÓA cực tính 1 lần duy nhất lúc khởi hành (chỉ khi người dùng chọn Tự động = 2)
  linePolarityLocked = false;
  lastLineSampleTime = 0;
  readLineSensors();
  if (linePolarityMode == 2) {
    int hc = 0;
    for (int i = 0; i < 5; i++) if (lineRawVal[i] == 1) hc++;
    if (hc == 1 || hc == 2) {
      activeBlackIsHigh = true;
      linePolarityLocked = true;
    } else if (hc == 3 || hc == 4) {
      activeBlackIsHigh = false;
      linePolarityLocked = true;
    }
    for (int i = 0; i < 5; i++) {
      lineSensorVal[i] = activeBlackIsHigh ? lineRawVal[i] : (1 - lineRawVal[i]);
    }
  } else {
    linePolarityLocked = true;
  }

  currentDistanceCm = readUltrasonicDistance();
  resetSonarFilter(currentDistanceCm);

  int initActive = lineSensorVal[0] + lineSensorVal[1] + lineSensorVal[2] + lineSensorVal[3] + lineSensorVal[4];
  isAutoLineRunning = true;
  lineStateStartTime = millis();
  lastLineSeenTime = millis();
  lineAutoStartMs = millis();

  // Nếu lúc bấm Bắt đầu mà xe chưa đặt lên line (0 hoặc 5 mắt): chờ 3s đặt lên vạch!
  if (initActive == 0 || initActive == 5) {
    stopAllMotors();
    lineState = LINE_WAIT_ON_LINE;
    buzzerShortBeepUntil = millis() + 150;
    digitalWrite(BUZZER_PIN, HIGH);
    lineStatusText = "⏳ Chưa thấy vạch -> Hãy đặt xe lên băng dính đen (tự hủy sau 3s)!";
    sonarHistorySeq++;
    lastRadarLog = "⏳ [CHỜ ĐẶT LÊN LINE] Chưa thấy vạch đen -> chờ 3s đặt xe lên vạch.";
    Serial.println(lastRadarLog);
    return;
  }

  lineState = LINE_FOLLOWING;
  String distDesc = (lineTargetMeters > 0.0f) ? (String(lineTargetMeters, 1) + "m") : "Nhớ hành trình";
  lineStatusText = "⚡ Đang bám line & nhớ hành trình (" + distDesc + " | " + String(lineSpeedPercent) + "%) -> Tới nơi bấm [ĐẾN NƠI]";
  sonarHistorySeq++;
  lastRadarLog = "🚀 [BẮT ĐẦU BÁM LINE & NHỚ HÀNH TRÌNH] Cự ly: " + distDesc + " | Tốc độ: " + String(lineSpeedPercent) +
                 "% | Kp=" + String(lineKp, 0) + " Ki=" + String(lineKi, 1) + " Kd=" + String(lineKd, 0);
  Serial.println(lastRadarLog);
}

float getEstimatedMetersPerSec(int spdPct) {
  if (spdPct <= 25) return 0.12f;
  if (spdPct <= 40) return 0.17f;
  if (spdPct <= 55) return 0.24f;
  if (spdPct <= 70) return 0.31f;
  return 0.38f;
}

void updateAutoLineEngine() {
  readLineSensors();
  if (!isAutoLineRunning) return;

  unsigned long now = millis();

  int s1 = lineSensorVal[0]; // Trái ngoài (GPIO34)
  int s2 = lineSensorVal[1]; // Trái giữa  (GPIO35)
  int s3 = lineSensorVal[2]; // Chính giữa (GPIO36 / SP)
  int s4 = lineSensorVal[3]; // Phải giữa  (GPIO22)
  int s5 = lineSensorVal[4]; // Phải ngoài (GPIO23)
  int activeCount = s1 + s2 + s3 + s4 + s5;

  // Tính & ghi nhớ quãng đường hành trình (chiều đi lẫn chiều về)
  if (lastMeterUpdateTime == 0) lastMeterUpdateTime = now;
  unsigned long dtMs = now - lastMeterUpdateTime;
  lastMeterUpdateTime = now;

  if (lineState == LINE_FOLLOWING && activeCount > 0 && activeCount < 5 && dtMs < 200) {
    float stepM = (dtMs / 1000.0f) * getEstimatedMetersPerSec(lineSpeedPercent);
    if (!cargoCarrying) {
      lineTraveledMeters += stepM;
      savedJourneyMeters = lineTraveledMeters;
      outboundActiveMs += dtMs;
      if (lineTargetMeters > 0.0f && lineTraveledMeters >= lineTargetMeters) {
        stopAllMotors();
        lineState = LINE_WAIT_ARRIVE_CMD;
        lineStateStartTime = now;
        triggerShortBeep(160);
        lineStatusText = "🏁 Đã đi đủ " + String(savedJourneyMeters, 2) + "m -> Bấm [ĐẾN NƠI] để quay 180°!";
        sonarHistorySeq++;
        lastRadarLog = lineStatusText;
        Serial.println(lastRadarLog);
        return;
      }
    } else {
      returnMeters += stepM;
      lineTraveledMeters = returnMeters;
      if (lineTargetMeters > 0.0f && returnMeters >= lineTargetMeters) {
        stopAllMotors();
        lineState = LINE_WAIT_UNLOAD_CMD;
        lineStateStartTime = now;
        triggerShortBeep(160);
        lineStatusText = "🏁 Đã chở hàng về điểm đầu (" + String(returnMeters, 2) + "m) -> Bấm [TRẢ HÀNG]!";
        sonarHistorySeq++;
        lastRadarLog = lineStatusText;
        Serial.println(lastRadarLog);
        return;
      }
    }
  }

  switch (lineState) {

    // =========================================================================
    // 1. DÒ LINE PID 5 MẮT TCRT5000L (VỪA ĐI VỪA NHỚ HÀNH TRÌNH)
    // =========================================================================
    case LINE_FOLLOWING: {
      int maxPwm    = getMaxMotorPwm();
      int baseSpeed = constrain(calculatePWM(lineSpeedPercent), 126, maxPwm - 8);

      // Kiểm tra vạch ngang trạm 5 mắt (hoặc 4 mắt ngoài S1+S5)
      bool isStationMark = (activeCount == 5) || (activeCount == 4 && s1 == 1 && s5 == 1);
      if (isStationMark) {
        if (cargoCarrying) {
          // Chiều về có hàng: bỏ qua vạch ngang 5 mắt, giữ PID thẳng về điểm đầu
          stationCrossSinceMs = 0;
          lastLineSeenTime = now;
          motorControlLine(baseSpeed, baseSpeed, "LINE_F");
          lineStatusText = "🚚 Đang chở hàng về điểm đầu (" + String(returnMeters, 2) + "m / " + String(savedJourneyMeters, 2) + "m)...";
          return;
        }
        if (stationCrossSinceMs == 0) stationCrossSinceMs = now;
        if (now - stationCrossSinceMs >= 60) {
          stationCrossSinceMs = 0;
          if (now - lineAutoStartMs < 800) {
            motorControlLine(baseSpeed, baseSpeed, "LINE_F");
            return;
          }
          // Chạm vạch ngang 5 mắt ở chiều đi -> TỰ ĐỘNG nhận diện trạm lấy/nâng hàng!
          // Tự quay 180° đưa đầu càng nâng về phía pallet -> dừng vào LINE_WAIT_MANUAL_LOAD
          // (người dùng vẫn tự lái tay xỏ pallet & bấm [NÂNG HÀNG] hoặc điều khiển nâng/hạ tự do trên App!)
          triggerArriveTurn180();
          lineStatusText = "🏁 [VẠCH 5 MẮT] Tự nhận diện trạm nâng hàng (" + String(savedJourneyMeters, 2) +
                           "m) -> Tự quay 180° chờ xỏ càng & nâng!";
          lastRadarLog = "📦 [PHÁT HIỆN VẠCH 5 MẮT] Tự quay 180° chuẩn bị nâng hàng (vẫn điều khiển tự do trên App)!";
          Serial.println(lastRadarLog);
          return;
        }
        motorControlLine(baseSpeed, baseSpeed, "LINE_F");
        return;
      } else {
        stationCrossSinceMs = 0;
      }

      // Kiểm tra vật cản phía trước <= 28cm (2 mẫu liên tiếp) -> Dừng 2s kêu!
      if (lineObstacleAvoidEnabled && currentDistanceCm >= 4 && currentDistanceCm <= OBSTACLE_STOP_CM) {
        obstacleConfirmCount++;
        if (obstacleConfirmCount >= 2) {
          obstacleConfirmCount = 0;
          triggerObstacleStopReaction();
          return;
        }
      } else {
        obstacleConfirmCount = 0;
      }

      // Chu kỳ điều khiển PID 5ms (200Hz)
      if (now - lastLineControlTime < 5) return;
      lastLineControlTime = now;

      // Khi 5 mắt ra khỏi vạch (activeCount == 0): vượt khe ngắn (<220ms thẳng / <550ms cua), quá hạn -> tới điểm cuối/đầu
      if (activeCount == 0) {
        outerEdgeSinceMs = 0;
        String recStatus = "";
        if (handlePIDLineGapOrRecovery(baseSpeed, maxPwm, now, recStatus)) {
          lineStatusText = recStatus;
          return;
        }
        stopAllMotors();
        if (cargoCarrying && (now - cargoCarryStartMs) > 1500) {
          lineState = LINE_WAIT_UNLOAD_CMD;
          lineStateStartTime = now;
          triggerShortBeep(160);
          lineStatusText = "🏁 Đã về tới điểm đầu (" + String(returnMeters, 2) + "m) -> Bấm [TRẢ HÀNG] để hạ & rút 0,5m!";
          sonarHistorySeq++;
          lastRadarLog = "🏁 [ĐIỂM ĐẦU] Đã về tới đầu line -> Chờ bấm [TRẢ HÀNG].";
          Serial.println(lastRadarLog);
        } else if (cargoCarrying) {
          lineState = LINE_SEEK;
          lineStateStartTime = now;
          lineStatusText = "🔍 Vừa xuất phát chiều về lệch mép -> Quét bắt lại tâm line...";
        } else {
          lineState = LINE_WAIT_ARRIVE_CMD;
          lineStateStartTime = now;
          triggerShortBeep(160);
          lineStatusText = "🏁 Hết vạch cuối tuyến (" + String(savedJourneyMeters, 2) + "m) -> Bấm [ĐẾN NƠI] để quay 180°!";
          sonarHistorySeq++;
          lastRadarLog = "🏁 [CUỐI LINE] Đã nhớ " + String(savedJourneyMeters, 2) + "m -> Chờ bấm [ĐẾN NƠI].";
          Serial.println(lastRadarLog);
        }
        return;
      }

      if (linePolarityMode == 2 && !linePolarityLocked) {
        linePolarityLocked = true;
      }
      lastLineSeenTime = now;

      // Tính sai số vị trí [-2.0 .. +2.0] & chạy PID 3 khâu (P + I + D)
      float error = computeLinePositionError(s1, s2, s3, s4, s5, activeCount);
      currentLineError = error;

      if (fabs(error) > 0.1f) {
        lastNonZeroError = error;
        lastLineDeviation = (error > 0) ? ((error >= 1.5f) ? -2 : -1) : ((error <= -1.5f) ? 2 : 1);
      } else {
        lastLineDeviation = 0;
      }

      if (fabs(error) < 0.05f) { if (centerLockSince == 0) centerLockSince = now; }
      else centerLockSince = 0;
      float targetBase = (float)baseSpeed;
      if (centerLockSince != 0 && (now - centerLockSince) > 400) {
        targetBase = min((float)(maxPwm - 8), baseSpeed * 1.10f);
      } else if (fabs(error) >= 1.4f) {
        targetBase = min((float)baseSpeed, max(120.0f, baseSpeed * 0.88f));
      }
      if (adaptiveBaseF < 1.0f) adaptiveBaseF = (float)baseSpeed;
      adaptiveBaseF += (targetBase - adaptiveBaseF) * 0.10f;
      int adaptBase = (int)roundf(adaptiveBaseF);

      int leftSpeed = adaptBase, rightSpeed = adaptBase;
      computeLinePIDSpeeds(s1, s2, s3, s4, s5, error, adaptBase, maxPwm, now, leftSpeed, rightSpeed);

      String motionTag = "LINE_F";
      if (!cargoCarrying) {
        if (error >= 1.2f)       motionTag = "LINE_TL";
        else if (error > 0.15f)  motionTag = "LINE_FL";
        else if (error <= -1.2f) motionTag = "LINE_TR";
        else if (error < -0.15f) motionTag = "LINE_FR";
        lineStatusText = "🧭 Bám line & nhớ hành trình (" + String(savedJourneyMeters, 2) + "m) | err=" + String(error, 1);
      } else {
        if (error >= 1.2f)       motionTag = "LINE_TL";
        else if (error > 0.15f)  motionTag = "LINE_FL";
        else if (error <= -1.2f) motionTag = "LINE_TR";
        else if (error < -0.15f) motionTag = "LINE_FR";
        lineStatusText = "🚚 Chở hàng bám line về đầu (" + String(returnMeters, 2) + "m / " + String(savedJourneyMeters, 2) + "m)";
      }

      motorControlLine(leftSpeed, rightSpeed, motionTag);

      if (now - lastLineDebugPrintMs >= 250) {
        lastLineDebugPrintMs = now;
        Serial.printf("[LINE PID] DET:[%d%d%d%d%d] err=%.2f L=%d R=%d dist=%ldcm mem=%.2fm ret=%.2fm pwr=%d\n",
                      s1, s2, s3, s4, s5, error, leftSpeed, rightSpeed, currentDistanceCm,
                      savedJourneyMeters, returnMeters, powerLevel + 1);
      }
      break;
    }

    // =========================================================================
    // 2. CÁC TRẠNG THÁI CHỜ THAO TÁC (CHO PHÉP LÁI TAY XỎ PALLET TỰ DO)
    // =========================================================================
    case LINE_WAIT_ARRIVE_CMD:
    case LINE_WAIT_MANUAL_LOAD:
    case LINE_WAIT_UNLOAD_CMD: {
      // Tuyệt đối không gọi stopAllMotors() ở đây để người dùng lái tay xỏ pallet bình thường!
      break;
    }

    // =========================================================================
    // 3. QUAY TỪ TỪ 180° (CẢ ĐẾN NƠI LẪN TRẢ HÀNG) -> THẤY LINE LÀ DỪNG LẬP TỨC!
    // =========================================================================
    case LINE_TURN_180_PICKUP:
    case LINE_TURN_180_UNLOAD: {
      unsigned long el = now - lineStateStartTime;
      bool isUnload = (lineState == LINE_TURN_180_UNLOAD);

      if (activeCount == 5) {
        if (pkTurnStuck5Ms == 0) pkTurnStuck5Ms = now;
        else if (now - pkTurnStuck5Ms >= 1600) {
          abortMission("⚠️ Xe bị nhấc khỏi sàn trong lúc xoay 180° -> Tự dừng an toàn!");
          break;
        }
      } else {
        pkTurnStuck5Ms = 0;
      }

      // Pha 0: Hãm dừng hẳn quán tính ban đầu (150ms)
      if (pkTurnPhase == 0) {
        stopAllMotors();
        if (el >= 150) {
          pkTurnPhase = 1;
          pkTurnClearSince = 0;
        }
        break;
      }

      // Pha 1: Xoay chậm rời hẳn khỏi vị trí line ban đầu (tối thiểu 700ms & 0 mắt >= 90ms)
      if (pkTurnPhase == 1) {
        int rPwm = isUnload ? 158 : 148;
        int fPwm = isUnload ? 150 : 156;
        if (el < 260) { rPwm = 200; fPwm = 205; }
        else if (el > 2200) {
          int boost = ((int)((el - 2200) / 900)) * 10;
          rPwm = min(185, rPwm + boost);
          fPwm = min(185, fPwm + boost);
        }
        driveWheelsPairPwm(1, -1, -1, 1, rPwm, fPwm, "TR");
        if (el >= 700 && activeCount == 0) {
          if (pkTurnClearSince == 0) pkTurnClearSince = now;
          if (now - pkTurnClearSince >= 90) {
            pkTurnPhase = 2;
            turnTouchMs = 0;
            lineStatusText = isUnload
              ? "🔄 Đang quay từ từ 180° hướng đầu trả hàng (tìm vạch)..."
              : "🔄 Đang quay từ từ 180° hướng đầu nâng hạ (tìm vạch)...";
          }
        } else {
          pkTurnClearSince = 0;
        }
        if (el >= 8000) {
          abortMission("⚠️ Quá 8s xoay 180° chưa thoát được góc ban đầu -> Tự dừng an toàn!");
        }
        break;
      }

      // Pha 2: Xoay từ từ tìm bắt vạch line phía 180° -> chạm tâm S3 là DỪNG NGAY LẬP TỨC!
      if (pkTurnPhase == 2) {
        int rPwm = isUnload ? 154 : 144;
        int fPwm = isUnload ? 146 : 152;
        if (turnTouchMs != 0) {
          rPwm = 136; fPwm = 142; // Giảm siêu chậm khi mép mắt vừa chạm vạch để S3 dừng chính xác!
        } else if (el > 3400) {
          int boost = ((int)((el - 3400) / 900)) * 10;
          rPwm = min(180, rPwm + boost);
          fPwm = min(180, fPwm + boost);
        }
        driveWheelsPairPwm(1, -1, -1, 1, rPwm, fPwm, "TR");

        if (activeCount >= 1 && activeCount <= 4) {
          if (turnTouchMs == 0) turnTouchMs = now;
          if (s3 == 1 || (now - turnTouchMs >= 160)) {
            pkTurnPhase = 3;
            turnTouchMs = now;
            driveWheelsPairPwm(-1, 1, 1, -1, 162, 162, "TL"); // Phanh ngược dập quán tính xoay tức thì
          }
        } else if (el >= 8000) {
          abortMission("⚠️ Quá 8s xoay 180° chưa thấy line -> Tự dừng an toàn!");
        }
        break;
      }

      // Pha 3: Giữ phanh ngược 45ms -> dừng hẳn 85ms -> Chuyển bước tiếp theo!
      unsigned long bEl = now - turnTouchMs;
      if (bEl < 45) {
        driveWheelsPairPwm(-1, 1, 1, -1, 162, 162, "TL");
      } else if (bEl < 130) {
        stopAllMotors();
      } else {
        stopAllMotors();
        if (!isUnload) {
          isForkliftMode = true; // Đã xoay đầu nâng hạ về đúng chiều -> chuyển điều khiển theo đầu càng nâng!
          triggerShortBeep(180);
          lineState = LINE_WAIT_MANUAL_LOAD;
          lineStateStartTime = now;
          lineStatusText = "✅ Đã quay 180° đúng chiều! Hãy xếp hàng & lái xỏ pallet, xong bấm [NÂNG HÀNG]!";
          sonarHistorySeq++;
          lastRadarLog = "✅ [ĐÃ CHUYỂN ĐẦU 180°] Ngừng quay lập tức -> Đợi bốc hàng & xỏ pallet -> Bấm [NÂNG HÀNG].";
          Serial.println(lastRadarLog);
        } else {
          isForkliftMode = false;
          forkJogUntil = 0;
          triggerShortBeep(160);
          lineState = LINE_AUTO_LOWER_TO_BOTTOM;
          lineStateStartTime = now;
          lineStatusText = "✅ Đã quay 180° -> Đang hạ càng tới công tắc hành trình DƯỚI (D16)...";
          sonarHistorySeq++;
          lastRadarLog = "⬇️ [TRẢ HÀNG] Đã quay 180° -> Hạ càng chạm D16 rồi lùi rút 0,5m!";
          Serial.println(lastRadarLog);
        }
      }
      break;
    }

    // =========================================================================
    // 4. BẤM "NÂNG HÀNG" -> NÂNG LIÊN TỤC TỚI D21 -> BẮT LẠI LINE VỀ ĐIỂM ĐẦU
    // =========================================================================
    case LINE_AUTO_LIFT_TO_TOP: {
      stopAllMotors();
      unsigned long el = now - lineStateStartTime;
      if (el < 120) break;
      if (isForkAtTop()) {
        stopForklift();
        cargoCarrying = true;
        cargoCarryStartMs = now;
        returnMeters = 0.0f;
        missionLiftStarted = false;
        isForkliftMode = false; // Đầu cảm biến dẫn đường về điểm đầu!
        obsSidestepSteps = 0;
        obsFwdPassCount = 0;
        setServoAngle(90, 160);
        triggerShortBeep(180);
        lineState = LINE_RETURN_ACQUIRE;
        lineStateStartTime = now;
        lineStatusText = "✅ Đã nâng chạm công tắc TRÊN (D21) -> Bắt line chở hàng về điểm đầu!";
        sonarHistorySeq++;
        lastRadarLog = "🚚 [NÂNG XONG D21] Bám line đi về điểm đầu (hành trình đi đã nhớ: " + String(savedJourneyMeters, 2) + "m)!";
        Serial.println(lastRadarLog);
        break;
      }
      if (!missionLiftStarted || !isForkMoving || currentForkDir != 1) {
        forkJogUntil = 0;
        liftUp();
        missionLiftStarted = true;
      }
      if (el >= 35000UL) {
        abortMission("⚠️ Nâng hàng quá 35s chưa chạm công tắc trên (D21) -> Dừng an toàn!");
      }
      break;
    }

    case LINE_RETURN_ACQUIRE: {
      unsigned long el = now - lineStateStartTime;
      if (el < 280) {
        stopAllMotors();
        break;
      }
      if (activeCount >= 1 && activeCount <= 4) {
        stopAllMotors();
        long fDist = readSinglePingCm(10000);
        currentDistanceCm = fDist;
        resetSonarFilter(fDist);
        lastLineSeenTime = now;
        stationCrossSinceMs = 0;
        resetLinePDState();
        lastNonZeroError = 0.0f;
        lineState = LINE_FOLLOWING;
        lineStatusText = "🚚 Đang chở hàng bám line về điểm đầu (bỏ qua vạch 5 mắt)...";
        break;
      }
      unsigned long ep = el - 280;
      if (ep < 3000) {
        // Khi người lái vừa xỏ pallet hơi tiến lố khỏi vạch, đi thẳng chậm hướng đầu cảm biến để bắt lại vạch
        int p = (ep < 110) ? 198 : 158;
        driveWheelsDirect(1, 1, 1, 1, p, "F");
        lineStatusText = "🎯 Đang tiến nhẹ đưa mắt cảm biến bắt lại line về điểm đầu...";
      } else {
        // Không thấy ngay phía trước -> lắc Smart Seek tìm lại vạch
        stopAllMotors();
        lineState = LINE_SEEK;
        lineStateStartTime = now;
        lineStatusText = "🔍 Đang quét nhẹ tìm lại vạch line quay về...";
      }
      break;
    }

    // =========================================================================
    // 5. TRẢ HÀNG: HẠ TỚI D16 -> LÙI ~0,5M RÚT CÀNG RA -> KẾT THÚC HÀNH TRÌNH
    // =========================================================================
    case LINE_AUTO_LOWER_TO_BOTTOM: {
      stopAllMotors();
      unsigned long el = now - lineStateStartTime;
      if (el < 220) break;
      if (isForkAtBottom()) {
        stopForklift();
        cargoCarrying = false;
        triggerShortBeep(160);
        lineState = LINE_EXTRACT_50CM;
        lineStateStartTime = now;
        lineStatusText = "⬇️ Đã hạ hàng chạm đáy (D16) -> Lùi rút càng ~0,5m ra khỏi pallet!";
        sonarHistorySeq++;
        lastRadarLog = "↗️ [HẠ XONG D16] Bắt đầu lùi rút càng ~0,5m khỏi pallet!";
        Serial.println(lastRadarLog);
        break;
      }
      if (!isForkMoving || currentForkDir != -1) {
        forkJogUntil = 0;
        liftDown();
      }
      if (el >= 35000UL) {
        abortMission("⚠️ Hạ hàng quá 35s chưa chạm công tắc dưới (D16) -> Dừng an toàn!");
      }
      break;
    }

    case LINE_EXTRACT_50CM: {
      unsigned long el = now - lineStateStartTime;
      if (el < 300) {
        stopAllMotors();
        break;
      }
      unsigned long eo = el - 300;
      // Rút càng khỏi pallet ~0,5m (di chuyển hướng đầu cảm biến = +1,+1,+1,+1 ~2500ms ở 180 PWM)
      int p = (eo < 130) ? 225 : 180;
      driveWheelsDirect(1, 1, 1, 1, p, "F");
      if (eo >= 2500) {
        stopAllMotors();
        triggerHazard(1000, 450);
        stopAutoLine("✅ ĐÃ HẠ HÀNG & LÙI RÚT CÀNG 0,5M -> KẾT THÚC HÀNH TRÌNH!");
      }
      break;
    }

    // =========================================================================
    // 6. NÉ VẬT CẢN BUG2 (SERVO NHÌN HÔNG VẬT CẢN) + VÒNG CUNG CHỮ S TÌM LẠI LINE
    //    - Không phụ thuộc sức nặng / tải hàng / chiều dài vật cản!
    //    - Dùng lực tiến + rẽ cung (mô-men khỏe gấp ~2x trượt ngang, không khựng bánh).
    //    - Tự đo bugTurnOutMs để trả lái cân bằng theo tải thực tế & điện áp pin.
    //    - Bám hông bằng Servo chĩa ngang -> chỉ quay về sau khi vượt hẳn đuôi vật cản.
    //    - Cắt chéo + Quét chữ S + Nhập làn S3 ở 1000Hz đảm bảo bắt lại line mượt mà!
    // =========================================================================
    case LINE_OBS_STOP_WAIT: {
      stopAllMotors();
      // Nếu vật cản tự rời đi (> 28cm ổn định 400ms) trong lúc dừng 2s -> đi bám line tiếp ngay!
      if (currentDistanceCm >= 900 || currentDistanceCm > OBSTACLE_STOP_CM) {
        if (obsClearDuringWaitSince == 0) obsClearDuringWaitSince = now;
        if (now - obsClearDuringWaitSince >= 400) {
          obsClearDuringWaitSince = 0;
          hazardBeepUntil = 0;
          hazardUntil = 0;
          updateBuzzerAlarm();
          lastLineSeenTime = now;
          resetLinePDState();
          lineState = LINE_FOLLOWING;
          lineStatusText = "✅ Vật cản đã đi khỏi đường -> Tiếp tục bám line!";
          sonarHistorySeq++;
          lastRadarLog = "✅ [HẾT VẬT CẢN TRONG 2S] Đường đã trống -> Tiếp tục bám line!";
          Serial.println(lastRadarLog);
          break;
        }
      } else {
        obsClearDuringWaitSince = 0;
      }

      unsigned long waitDur = max(2000UL, (unsigned long)tuneDecisionMs);
      unsigned long waitEl  = now - lineStateStartTime;
      if (waitEl >= waitDur) {
        obsClearDuringWaitSince = 0;
        hazardBeepUntil = 0;
        hazardUntil = 0;
        updateBuzzerAlarm();
        lineState = LINE_OBS_SCAN_3WAY;
        lineStateStartTime = now;
      } else {
        lineStatusText = "🚨 Vật cản " + String(currentDistanceCm) + "cm -> Dừng kêu 2s (" +
                         String((waitDur - waitEl + 999) / 1000) + "s)";
      }
      break;
    }

    case LINE_OBS_SCAN_3WAY: {
      stopAllMotors();
      lineStatusText = "🔍 [BUG2] Quét 2 bên rộng (Phải 20° / Trái 160° / Giữa 90°)...";

      // CHỈ QUÉT 2 GÓC NGANG RỘNG (20° & 160°) ĐỂ CHÙM TIA ±15° KHÔNG BAO GIỜ ĐẬP VÀO MÉP HỘP PHÍA TRƯỚC!
      setServoAngle(20, 320);
      distRight = readScannedDirectionDistance();

      setServoAngle(160, 380);
      distLeft = readScannedDirectionDistance();

      setServoAngle(90, 320);
      distCenter = readScannedDirectionDistance();
      currentDistanceCm = distCenter;
      resetSonarFilter(distCenter);

      if (!isAutoLineRunning) return;

      sonarHistorySeq++;
      lastRadarLog = "👁️ [BUG2 QUÉT #" + String(sonarHistorySeq) + "] P(20°)=" + String(distRight) +
                     "cm | T(160°)=" + String(distLeft) + "cm | G(90°)=" + String(distCenter) + "cm";
      Serial.println(lastRadarLog);

      // Trường hợp A: Vật cản phía trước thực sự đã biến mất!
      // CHÚ Ý: Nếu vừa lùi ra (surroundBackRetries > 0), KHÔNG được nhảy về bám line chỉ vì hộp xa ra 40cm
      // (phải > 65cm mới coi là vật cản đã rời đi, tránh lặp vô hạn lùi -> tiến -> đụng hộp)!
      bool centerTrulyGone = (surroundBackRetries == 0) ? (distCenter > 36) : (distCenter > 65);
      if (centerTrulyGone) {
        if (obsSidestepSteps == 0) {
          lastLineSeenTime = millis();
          surroundBackRetries = 0;
          resetLinePDState();
          lineState = LINE_FOLLOWING;
          lineStatusText = "✅ Vật cản đã đi (" + String(distCenter) + "cm) -> Tiếp tục bám line!";
        } else {
          // Đang ở ngoài đường line -> giữ Servo 90° nhìn thẳng bảo vệ chống tường, tiếp tục bước vượt!
          ssClearSince = 0;
          bugSubPhase = 0;
          bugSubStartMs = millis();
          lineState = LINE_OBS_BUG2_PASS;
          lineStateStartTime = millis();
          lineStatusText = "⬆️ Đường trước thoáng -> Tiếp tục đi thẳng vượt vật cản!";
        }
        return;
      }

      bool rightClear = (distRight > 28);
      bool leftClear  = (distLeft  > 28);

      // Trường hợp B: Cả hai bên ngang rộng 20° & 160° đều bị tường chắn sát (<= 28cm) -> Lùi ra 650ms quét lại
      if (!rightClear && !leftClear) {
        surroundBackRetries++;
        if (surroundBackRetries > 3) {
          stopAutoLine("⛔ Cả 3 hướng đều bị chắn -> Tự dừng an toàn!");
          return;
        }
        driveWheelsDirect(-1, -1, -1, -1, cargoCarrying ? 192 : 180, "B");
        lineState = LINE_OBS_SURROUND_BACK;
        lineStateStartTime = millis();
        lineStatusText = "⬇️ Cả Trái & Phải đều chắn -> Lùi lại quét tìm lối trống...";
        return;
      }

      // Trường hợp C: ĐÃ CÓ BÊN TRỐNG -> CHỐT HƯỚNG RỘNG NHẤT & VÀO CHU TRÌNH 7 BƯỚC NÉ VẬT CẢN AN TOÀN!
      if (leftClear && !rightClear)       avoidDirection = -1;
      else if (rightClear && !leftClear)  avoidDirection = 1;
      else                                avoidDirection = (distLeft > distRight) ? -1 : 1;

      sideDir = (avoidDirection > 0) ? 1 : -1;
      surroundBackRetries = 0;
      ssClearSince = 0;
      bugSubPhase = 0;
      bugSubStartMs = millis();
      bugTurnOutMs = 520; // Góc rẽ cố định kiểm soát chặt (~45-50° ở 160 PWM như quay 180°), KHÔNG bao giờ quay lố mất hướng!
      bugSawFlank = false;
      bugFlankClearSince = 0;
      bugFlankSeenCount = 0;
      bugFrontRecheckMs = millis();

      // Bước 1 (giống code mẫu: lùi nhẹ 250ms -> dừng 150ms tạo khoảng hở trước khi xoay góc)
      lineState = LINE_OBS_PRE_BACK;
      lineStateStartTime = millis();
      lineStatusText = (sideDir > 0)
        ? "↪️ [NÉ PHẢI] Bên PHẢI trống (" + String(distRight) + "cm) -> Lùi nhẹ lấy góc rồi vòng né!"
        : "↩️ [NÉ TRÁI] Bên TRÁI trống (" + String(distLeft) + "cm) -> Lùi nhẹ lấy góc rồi vòng né!";
      break;
    }

    case LINE_OBS_SURROUND_BACK: {
      driveWheelsDirect(-1, -1, -1, -1, cargoCarrying ? 185 : 172, "B");
      if (now - lineStateStartTime >= 600) {
        stopAllMotors();
        currentMotion = "S";
        lineState = LINE_OBS_SURROUND_WAIT;
        lineStateStartTime = now;
      }
      break;
    }

    case LINE_OBS_SURROUND_WAIT: {
      if (now - lineStateStartTime >= 240) {
        lineState = LINE_OBS_SCAN_3WAY;
        lineStateStartTime = now;
      }
      break;
    }

    // ---- BƯỚC 1: LÙI NHẸ 250ms -> DỪNG 150ms TẠO KHOẢNG HỞ ----
    case LINE_OBS_PRE_BACK: {
      unsigned long el = now - lineStateStartTime;
      int loadBoost = cargoCarrying ? 12 : 0;
      if (el < 250) {
        motorControlLine(-(175 + loadBoost), -(175 + loadBoost), "B");
      } else if (el < 400) {
        stopAllMotors();
      } else {
        stopAllMotors();
        ssClearSince = 0;
        bugSubPhase = 0;
        bugSubStartMs = now;
        lineState = LINE_OBS_ARC_OUT;
        lineStateStartTime = now;
        lineStatusText = (sideDir > 0)
          ? "↪️ [BƯỚC 2/7] Xoay 4 bánh sang PHẢI 480ms tách khỏi vật cản..."
          : "↩️ [BƯỚC 2/7] Xoay 4 bánh sang TRÁI 480ms tách khỏi vật cản...";
      }
      break;
    }

    // ---- BƯỚC 2 -> 3 -> 4: XOAY 4 BÁNH TÁCH 480ms -> TIẾN CHÉO 720ms -> XOAY NGƯỢC 4 BÁNH 480ms SONG SONG HỘP ----
    case LINE_OBS_ARC_OUT: {
      int loadBoost = cargoCarrying ? 12 : 0;
      unsigned long subEl = now - bugSubStartMs;

      if (bugSubPhase == 0) {
        // Bước 2: Xoay 4 bánh đối xứng tách sang bên trống (480ms) -> dừng 100ms
        if (subEl < 480) {
          driveObsPivot(sideDir, min(235, 185 + loadBoost), (sideDir > 0) ? "TR" : "TL");
        } else if (subEl < 580) {
          stopAllMotors();
        } else {
          stopAllMotors();
          ssClearSince = 0;
          bugSubPhase = 1;
          bugSubStartMs = now;
          lineStatusText = "↗️ [BƯỚC 3/7] Tiến chéo 720ms tách hẳn sang bên cạnh hộp...";
        }
        break;
      }

      if (bugSubPhase == 1) {
        // Bước 3: Đi thẳng chéo 720ms sang bên cạnh hộp + khóa an toàn tường <= 16cm
        if (subEl < 720) {
          if (currentDistanceCm >= 4 && currentDistanceCm <= 16) {
            if (ssClearSince == 0) ssClearSince = now;
            if (now - ssClearSince >= 110) {
              stopAllMotors();
              triggerHazard(1600, 700);
              stopAutoLine("🛑 [AN TOÀN] Sát tường/vật cản (" + String(currentDistanceCm) + "cm) -> Phanh khẩn!");
              return;
            }
          } else {
            ssClearSince = 0;
          }
          int fwdP = min(235, 180 + loadBoost);
          motorControlLine(fwdP, fwdP, "F");
        } else if (subEl < 820) {
          stopAllMotors();
        } else {
          stopAllMotors();
          ssClearSince = 0;
          bugSubPhase = 2;
          bugSubStartMs = now;
          lineStatusText = (sideDir > 0)
            ? "↩️ [BƯỚC 4/7] Xoay ngược 4 bánh sang TRÁI 480ms cho song song hộp..."
            : "↪️ [BƯỚC 4/7] Xoay ngược 4 bánh sang PHẢI 480ms cho song song hộp...";
        }
        break;
      }

      // Bước 4: Xoay ngược 4 bánh đối xứng (-sideDir) CÙNG 185 PWM & CÙNG 480ms -> đưa thân xe thẳng song song 0°!
      if (subEl < 480) {
        driveObsPivot((int8_t)(-sideDir), min(235, 185 + loadBoost), (sideDir > 0) ? "TL" : "TR");
      } else if (subEl < 580) {
        stopAllMotors();
      } else {
        stopAllMotors();
        ssClearSince = 0;
        obsSidestepSteps++;
        bugSubPhase = 0;
        bugSubStartMs = now;
        lineState = LINE_OBS_BUG2_PASS;
        lineStateStartTime = now;
        lineStatusText = "⬆️ [BƯỚC 5/7] Đi thẳng song song 800ms vượt qua hết thân hộp...";
        sonarHistorySeq++;
        lastRadarLog = lineStatusText;
        Serial.println(lastRadarLog);
      }
      break;
    }

    // ---- BƯỚC 5: ĐI THẲNG SONG SONG 800ms VƯỢT QUA HẾT THÂN HỘP ----
    case LINE_OBS_BUG2_PASS: {
      int loadBoost = cargoCarrying ? 12 : 0;
      unsigned long el = now - lineStateStartTime;

      if (el >= 200 && activeCount >= 1 && activeCount <= 4) {
        stopAllMotors();
        lineState = LINE_OBS_S_ALIGN;
        lineStateStartTime = now;
        lineStatusText = "✅ Đã chạm vạch đen -> Căn thẳng tâm S3 đi tiếp!";
        return;
      }

      if (el < 800) {
        if (currentDistanceCm >= 4 && currentDistanceCm <= 16) {
          if (ssClearSince == 0) ssClearSince = now;
          if (now - ssClearSince >= 110) {
            stopAllMotors();
            triggerHazard(1600, 700);
            stopAutoLine("🛑 [AN TOÀN] Sát tường/vật cản (" + String(currentDistanceCm) + "cm) -> Phanh khẩn!");
            return;
          }
        } else {
          ssClearSince = 0;
        }
        int fwdP = min(235, 182 + loadBoost);
        motorControlLine(fwdP, fwdP, "F");
      } else if (el < 900) {
        stopAllMotors();
      } else {
        stopAllMotors();
        ssClearSince = 0;
        bugSubPhase = 0;
        bugSubStartMs = now;
        lineState = LINE_OBS_S_RETURN;
        lineStateStartTime = now;
        lineStatusText = (sideDir > 0)
          ? "↩️ [BƯỚC 6/7] Xoay ngược 4 bánh sang TRÁI 460ms hướng thẳng về vạch đen..."
          : "↪️ [BƯỚC 6/7] Xoay ngược 4 bánh sang PHẢI 460ms hướng thẳng về vạch đen...";
        sonarHistorySeq++;
        lastRadarLog = lineStatusText;
        Serial.println(lastRadarLog);
      }
      break;
    }

    // ---- BƯỚC 6 & 7: XOAY NGƯỢC 4 BÁNH 460ms HƯỚNG VỀ LINE -> ĐI THẲNG CHẬM CHẠM MẮT LINE BÁM TIẾP! ----
    case LINE_OBS_S_RETURN: {
      int loadBoost = cargoCarrying ? 12 : 0;
      unsigned long el = now - lineStateStartTime;
      unsigned long subEl = now - bugSubStartMs;

      // Chạm bất kỳ 1..4 mắt dò line -> DỪNG & BÁM LINE ĐI TIẾP NGAY!
      if (el >= 120 && activeCount >= 1 && activeCount <= 4) {
        stopAllMotors();
        lineState = LINE_OBS_S_ALIGN;
        lineStateStartTime = now;
        lineStatusText = "✅ [BƯỚC 7/7] Đã bắt lại vạch đen -> Căn thẳng S3 bám line tiếp!";
        return;
      }

      if (bugSubPhase == 0) {
        // Bước 6: Xoay 4 bánh đối xứng hướng về phía vạch đen (-sideDir) 460ms -> dừng 100ms
        if (subEl < 460) {
          driveObsPivot((int8_t)(-sideDir), min(235, 185 + loadBoost), (sideDir > 0) ? "TL" : "TR");
        } else if (subEl < 560) {
          stopAllMotors();
        } else {
          stopAllMotors();
          ssClearSince = 0;
          bugSubPhase = 1;
          bugSubStartMs = now;
          lineStatusText = "🎯 [BƯỚC 7/7] Đang tiến chậm cắt ngang tìm vạch đen...";
        }
        break;
      }

      // Bước 7: Đi thẳng chậm tìm vạch đen (có bảo vệ tường <= 18cm, tối đa 2200ms dừng an toàn)
      if (currentDistanceCm >= 4 && currentDistanceCm <= 18) {
        if (ssClearSince == 0) ssClearSince = now;
        if (now - ssClearSince >= 110) {
          stopAllMotors();
          triggerHazard(1600, 700);
          stopAutoLine("🛑 [AN TOÀN] Gặp tường/vật cản (" + String(currentDistanceCm) + "cm) khi tìm line -> Phanh khẩn!");
          return;
        }
      } else {
        ssClearSince = 0;
      }

      int searchP = min(230, 162 + loadBoost);
      motorControlLine(searchP, searchP, "F");

      if (subEl >= 2200) {
        stopAllMotors();
        triggerHazard(1200, 450);
        stopAutoLine("⏹ Đã đi tìm vạch 2.2s nhưng chưa chạm line -> Tự dừng an toàn!");
      }
      break;
    }

    // ---- GIỮ ENUM TƯƠNG THÍCH ----
    case LINE_OBS_ZIGZAG_FIND: {
      stopAllMotors();
      stopAutoLine("⏹ Dừng an toàn sau khi vượt vật cản.");
      break;
    }

    // ---- NHẬP LÀN MƯỢT VỀ TÂM S3 -> GIAO LẠI CHO PID ĐI TIẾP ----
    case LINE_OBS_S_ALIGN: {
      int loadBoost = cargoCarrying ? 12 : 0;
      unsigned long el = now - lineStateStartTime;

      if (el < 45) {
        // Phanh ngược cực ngắn 45ms dập quán tính để xe không vọt qua bên kia vạch đen
        motorControlLine(-145, -145, "STOP");
        break;
      }

      // Xoay nhẹ mũi xe ngược chiều cắt chéo (+sideDir) tối thiểu 100ms rồi khóa khi S3 == 1 (tối đa 350ms)
      bool centered = (el >= 100 && s3 == 1);
      if (centered || el >= 350) {
        stopAllMotors();
        long fDist = readSinglePingCm(10000);
        currentDistanceCm = fDist;
        resetSonarFilter(fDist);
        obsSidestepSteps = 0;
        obsFwdPassCount = 0;
        surroundBackRetries = 0;
        stationCrossSinceMs = 0;
        lastLineSeenTime = millis();
        resetLinePDState();
        lastNonZeroError = (sideDir > 0) ? -0.6f : 0.6f;
        lineState = LINE_FOLLOWING;
        lineStatusText = "✅ Đã né xong vật cản & bắt lại vạch đen -> Tiếp tục bám line PID!";
        sonarHistorySeq++;
        lastRadarLog = "✅ [NÉ VẬT CẢN HOÀN TẤT] Đã vòng qua hộp & bám line đi tiếp!";
        Serial.println(lastRadarLog);
        return;
      }

      int alignP = min(220, 165 + loadBoost);
      driveObsPivot(sideDir, alignP, (sideDir > 0) ? "TR" : "TL");
      break;
    }

    case LINE_SEEK: {
      if (activeCount >= 1 && activeCount <= 4) {
        stopAllMotors();
        lastLineSeenTime = now;
        resetLinePDState();
        lineState = LINE_FOLLOWING;
        lineStatusText = "✅ Smart Seek đã bắt được line -> Tiếp tục bám vạch PID!";
        sonarHistorySeq++;
        lastRadarLog = "✅ [SMART SEEK] Đã bắt lại vạch line!";
        Serial.println(lastRadarLog);
        break;
      }
      unsigned long el = now - lineStateStartTime;
      if (el >= 3600) {
        stopAutoLine("⚠️ Smart Seek không thấy vạch line -> Tự dừng an toàn!");
        break;
      }
      unsigned long ph = el % 1800;
      int seekPwm = 165;
      if (ph < 450 || ph >= 1350) motorControlLine(-seekPwm, seekPwm, "TL");
      else                         motorControlLine(seekPwm, -seekPwm, "TR");
      break;
    }

    case LINE_WAIT_ON_LINE: {
      stopAllMotors();
      if (activeCount >= 1 && activeCount <= 4) {
        lastLineSeenTime = now;
        lineAutoStartMs = now;
        stationCrossSinceMs = 0;
        resetLinePDState();
        lineState = LINE_FOLLOWING;
        lineStatusText = "⚡ Đã bắt được vạch -> Đang bám line & nhớ hành trình!";
      } else if (now - lineStateStartTime >= 3000) {
        stopAutoLine("⚠️ Không tìm thấy vạch line dưới gầm xe -> Đã tự dừng an toàn!");
      }
      break;
    }

    default:
      break;
  }
}

// -----------------------------------------------------------------------------
// 8. ĐIỀU KHIỂN CÀNG NÂNG BTS7960 (KHỎE, NHẠY CHO TẢI 1KG) & CÒI BÍP-BÍP (GPIO4)
// -----------------------------------------------------------------------------
void triggerShortBeep(unsigned long ms) {
  buzzerShortBeepUntil = millis() + ms;
  digitalWrite(BUZZER_PIN, HIGH);
}

// Kiểm tra trạng thái cảnh báo vật cản tự động trên chân GPIO4 (Còi + 2 LED Đỏ hàn chung 1 Transistor):
//  - CHỈ KÊU BÍP-BÍP & NHÁY 2 LED ĐỎ ở CHẾ ĐỘ TỰ HÀNH (Dò Line / Chạy Train) khi gặp vật cản!
//  - Lái thủ công KHÔNG BAO GIỜ tự khóa phanh hay hú còi cản trở người lái.
bool isAutoObstacleAlarmActive(unsigned long now) {
  bool autoLineObs = isAutoLineRunning &&
                     (lineState == LINE_OBS_STOP_WAIT || lineState == LINE_OBS_SCAN_3WAY ||
                      lineState == LINE_OBS_SURROUND_BACK || lineState == LINE_OBS_SURROUND_WAIT);
  return buzzerAlarmActive || autoLineObs || (now < hazardBeepUntil);
}

void updateBuzzerAlarm() {
  unsigned long now = millis();
  if (manualHornOn && now >= manualHornUntil) {
    manualHornOn = false;
  }

  // 1. Ưu tiên nút Còi thủ công trên App (bấm giữ kêu liên tục)
  if (manualHornOn) {
    digitalWrite(BUZZER_PIN, HIGH);
    return;
  }

  // 2. Cơ chế tự động: Khi gặp vật cản -> Kêu BÍP - BÍP (150ms kêu / 150ms nghỉ) đồng bộ nhịp với Đèn LED!
  if (isAutoObstacleAlarmActive(now)) {
    bool syncOn = (((now / 150) % 2) == 0);
    digitalWrite(BUZZER_PIN, syncOn ? HIGH : LOW);
    return;
  }

  // 3. Tiếng bíp ngắn phản hồi thao tác
  if (buzzerShortBeepUntil != 0) {
    if (now >= buzzerShortBeepUntil) {
      buzzerShortBeepUntil = 0;
      digitalWrite(BUZZER_PIN, LOW);
    } else {
      digitalWrite(BUZZER_PIN, HIGH);
    }
    return;
  }

  digitalWrite(BUZZER_PIN, LOW);
}

// Điều khiển 2 Đèn LED Trắng chiếu sáng pha đầu xe (GPIO2 - D2):
// Chỉ dùng để BẬT / TẮT chủ động độc lập theo nút ĐÈN trên App / Web (không bị nháy theo còi)
void updateStatusLight() {
  pinMode(LIGHT_PIN, OUTPUT);
  digitalWrite(LIGHT_PIN, isLightOn ? HIGH : LOW);
}

void applyForkPwmRaw(int upPwm, int dnPwm) {
  upPwm = constrain(upPwm, 0, 255);
  dnPwm = constrain(dnPwm, 0, 255);
  #if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcWrite(FORK_UP_PIN, upPwm);
    ledcWrite(FORK_DOWN_PIN, dnPwm);
  #else
    ledcWrite(FORK_UP_PWM_CH, upPwm);
    ledcWrite(FORK_DOWN_PWM_CH, dnPwm);
  #endif
}

void stopForklift() {
  applyForkPwmRaw(0, 0);
  actualForkPwm = 0;
  targetForkPwm = 0;
  isForkMoving = false;
  currentForkDir = 0;
  forkJogUntil = 0;
  Serial.println("[BTS7960] ⏹ DỪNG CÀNG NÂNG (D18 = 0V | D19 = 0V)");
}

void liftUp() {
  if (isForkAtTop()) {
    stopForklift();
    unsigned long now = millis();
    if (now - lastForkLimitBeepMs > 600) {
      lastForkLimitBeepMs = now;
      triggerShortBeep(90);
    }
    Serial.println("[HÀNH TRÌNH] 🛑 Đã chạm công tắc TRÊN (D21) -> KHÓA chiều NÂNG! (Vẫn hạ xuống được)");
    return;
  }
  if (currentForkDir == -1) {
    applyForkPwmRaw(0, 0);
    actualForkPwm = 0;
    delay(30);
  }
  forkStartTime = millis();
  isForkMoving = true;
  currentForkDir = 1;
  // NÂNG MẠNH: dùng tối đa 100% xung (đã tách pin riêng cho BTS7960), xuất phát 225 PWM thắng ma sát tĩnh vít me
  targetForkPwm = (powerLevel == 0) ? 248 : 255;
  if (actualForkPwm < 225) actualForkPwm = 225;
  lastForkRampTime = millis();

  if (isForkInverted) applyForkPwmRaw(0, actualForkPwm);
  else applyForkPwmRaw(actualForkPwm, 0);
  Serial.printf("[BTS7960] ▲ ĐANG NÂNG CÀNG (LỆNH U): Pin D%d = PWM -> %d\n",
                isForkInverted ? FORK_DOWN_PIN : FORK_UP_PIN, targetForkPwm);
}

void liftDown() {
  if (isForkAtBottom()) {
    stopForklift();
    unsigned long now = millis();
    if (now - lastForkLimitBeepMs > 600) {
      lastForkLimitBeepMs = now;
      triggerShortBeep(90);
    }
    Serial.println("[HÀNH TRÌNH] 🛑 Đã chạm công tắc DƯỚI (D16) -> KHÓA chiều HẠ! (Vẫn nâng lên được)");
    return;
  }
  if (currentForkDir == 1) {
    applyForkPwmRaw(0, 0);
    actualForkPwm = 0;
    delay(30);
  }
  forkStartTime = millis();
  isForkMoving = true;
  currentForkDir = -1;
  targetForkPwm = (powerLevel == 0) ? 230 : 250;
  if (actualForkPwm < 190) actualForkPwm = 190;
  lastForkRampTime = millis();

  if (isForkInverted) applyForkPwmRaw(actualForkPwm, 0);
  else applyForkPwmRaw(0, actualForkPwm);
  Serial.printf("[BTS7960] ▼ ĐANG HẠ CÀNG (LỆNH D): Pin D%d = PWM -> %d\n",
                isForkInverted ? FORK_UP_PIN : FORK_DOWN_PIN, targetForkPwm);
}

void updateForkliftRamping() {
  updateForkLimitSwitches();
  if (isForkMoving && currentForkDir == 1 && forkLimitUpHit) {
    stopForklift();
    unsigned long now = millis();
    if (now - lastForkLimitBeepMs > 500) {
      lastForkLimitBeepMs = now;
      triggerShortBeep(120);
    }
    Serial.println("[HÀNH TRÌNH] 🛑 Chạm đỉnh (D21) -> TỰ ĐỘNG DỪNG NÂNG!");
    return;
  }
  if (isForkMoving && currentForkDir == -1 && forkLimitDownHit) {
    stopForklift();
    unsigned long now = millis();
    if (now - lastForkLimitBeepMs > 500) {
      lastForkLimitBeepMs = now;
      triggerShortBeep(120);
    }
    Serial.println("[HÀNH TRÌNH] 🛑 Chạm đáy (D16) -> TỰ ĐỘNG DỪNG HẠ!");
    return;
  }

  if (!isForkMoving || currentForkDir == 0) {
    if (actualForkPwm != 0) {
      actualForkPwm = 0;
      applyForkPwmRaw(0, 0);
    }
    return;
  }
  unsigned long now = millis();
  if (now - lastForkRampTime < 15) return;
  lastForkRampTime = now;

  if (actualForkPwm < targetForkPwm) {
    actualForkPwm = min(actualForkPwm + 45, targetForkPwm);
    bool driveUpPin = (currentForkDir == 1 && !isForkInverted) || (currentForkDir == -1 && isForkInverted);
    if (driveUpPin) applyForkPwmRaw(actualForkPwm, 0);
    else applyForkPwmRaw(0, actualForkPwm);
  }
}

void forkJog(int dir) {
  if (dir > 0) liftUp();
  else liftDown();
  if (isForkMoving) forkJogUntil = millis() + FORK_JOG_MS;
}

// -----------------------------------------------------------------------------
// 8B. HỆ THỐNG TRAIN HYBRID (DÒ LINE TỰ ĐỘNG + CAN THIỆP TAY + PHANH VẬT CẢN BÍP-BÍP)
// -----------------------------------------------------------------------------
String trainCmdLabel(const char* cmd, uint8_t mode, uint8_t flags = 0) {
  String c = String(cmd);
  if (c == "LINE") return (flags & 1) ? "⚡Dò Line(hết vạch)" : "⚡Dò Line";
  String prefix = (mode == 1) ? "[Nâng]" : "";
  if (c == "F")  return prefix + "Tiến";
  if (c == "B")  return prefix + "Lùi";
  if (c == "SL") return prefix + "Trượt-T";
  if (c == "SR") return prefix + "Trượt-P";
  if (c == "TL") return "Xoay-T";
  if (c == "TR") return "Xoay-P";
  if (c == "FL") return prefix + "Tiến-T";
  if (c == "FR") return prefix + "Tiến-P";
  if (c == "BL") return prefix + "Lùi-T";
  if (c == "BR") return prefix + "Lùi-P";
  if (c == "U")  return "▲Nâng";
  if (c == "D")  return "▼Hạ";
  if (c == "S" || c == "SU") return "Nghỉ";
  return c;
}

float getTrainTotalSec() {
  unsigned long totalMs = 0;
  for (int i = 0; i < trainBufCount; i++) totalMs += trainBuf[i].durationMs;
  return totalMs / 1000.0f;
}

void rebuildTrainSummary() {
  if (trainBufCount <= 0) {
    trainListSummary = "Slot " + String(activeTrainSlot) + ": Trống (Chưa có chương trình)";
    return;
  }
  String s = "";
  int showN = min(trainBufCount, 14);
  for (int i = 0; i < showN; i++) {
    if (i > 0) s += " -> ";
    s += String(i + 1) + "." + trainCmdLabel(trainBuf[i].cmd, trainBuf[i].mode, trainBuf[i].flags) +
         "(" + String(trainBuf[i].durationMs / 1000.0f, 1) + "s)";
  }
  if (trainBufCount > showN) s += " ... (+" + String(trainBufCount - showN) + " bước)";
  trainListSummary = s;
}

void refreshSavedSlotCounts() {
  trainPrefs.begin("agv_train", true);
  for (int s = 1; s <= 3; s++) {
    String kCnt = "v2c" + String(s);
    savedSlotCounts[s - 1] = trainPrefs.getUChar(kCnt.c_str(), 0);
  }
  trainPrefs.end();
}

bool loadTrainSlotFromFlash(int slot) {
  slot = constrain(slot, 1, 3);
  activeTrainSlot = slot;
  trainPrefs.begin("agv_train", true);
  String kCnt = "v2c" + String(slot);
  String kDat = "v2d" + String(slot);
  int cnt = trainPrefs.getUChar(kCnt.c_str(), 0);
  if (cnt > MAX_TRAIN_STEPS) cnt = MAX_TRAIN_STEPS;
  if (cnt > 0) {
    size_t expected = (size_t)cnt * sizeof(TrainStep);
    size_t got = trainPrefs.getBytes(kDat.c_str(), trainBuf, expected);
    trainBufCount = (got == expected) ? cnt : 0;
  } else {
    trainBufCount = 0;
  }
  trainPrefs.end();
  rebuildTrainSummary();
  return trainBufCount > 0;
}

void saveTrainSlotToFlash(int slot) {
  slot = constrain(slot, 1, 3);
  activeTrainSlot = slot;
  trainPrefs.begin("agv_train", false);
  String kCnt = "v2c" + String(slot);
  String kDat = "v2d" + String(slot);
  trainPrefs.putUChar(kCnt.c_str(), (uint8_t)trainBufCount);
  if (trainBufCount > 0) {
    trainPrefs.putBytes(kDat.c_str(), trainBuf, (size_t)trainBufCount * sizeof(TrainStep));
  } else {
    trainPrefs.remove(kDat.c_str());
  }
  trainPrefs.end();
  savedSlotCounts[slot - 1] = trainBufCount;
  rebuildTrainSummary();
}

// Hàm dò line TCRT5000L 5 mắt FINAL dùng chung cho Train Hybrid (Ghi & Phát lại)
// Trả về: 0 = Đang bám vạch | 1 = Hết vạch đen (>420ms) | 2 = Chạm vạch ngang dừng (5 mắt đen >120ms)
int runHybridPDLineTick(int spdPct, unsigned long now) {
  readLineSensors();
  int s1 = lineSensorVal[0];
  int s2 = lineSensorVal[1];
  int s3 = lineSensorVal[2];
  int s4 = lineSensorVal[3];
  int s5 = lineSensorVal[4];
  int activeCount = s1 + s2 + s3 + s4 + s5;

  if (now - lastLineControlTime < 5) return 0;
  lastLineControlTime = now;

  int maxPwm    = getMaxMotorPwm();
  int baseSpeed = constrain(calculatePWM(spdPct), 130, maxPwm - 8);

  if (activeCount == 5) {
    if (trainLineAllBlackSince == 0) trainLineAllBlackSince = now;
    if (now - trainLineAllBlackSince >= 120) {
      stopAllMotors();
      return 2;
    }
    motorControlLine(baseSpeed, baseSpeed, "LINE_F");
    return 0;
  } else {
    trainLineAllBlackSince = 0;
  }

  if (activeCount == 0) {
    outerEdgeSinceMs = 0;
    String dummyStatus = "";
    if (handlePIDLineGapOrRecovery(baseSpeed, maxPwm, now, dummyStatus)) {
      return 0;
    } else {
      stopAllMotors();
      return 1;
    }
  }

  lastLineSeenTime = now;
  float error = computeLinePositionError(s1, s2, s3, s4, s5, activeCount);
  currentLineError = error;

  if (fabs(error) > 0.1f) lastNonZeroError = error;

  int leftSpeed = baseSpeed, rightSpeed = baseSpeed;
  computeLinePIDSpeeds(s1, s2, s3, s4, s5, error, baseSpeed, maxPwm, now, leftSpeed, rightSpeed);

  motorControlLine(leftSpeed, rightSpeed, "LINE_F");
  return 0;
}

void commitCurrentTrainAction(unsigned long now, uint8_t overrideFlags = 0) {
  if (!isTraining || !trainHasCurrentAction) return;
  unsigned long rawDur = (now >= trainCurStartMs) ? (now - trainCurStartMs) : 0;
  unsigned long dur = (rawDur > trainLinePauseAccumMs) ? (rawDur - trainLinePauseAccumMs) : rawDur;
  trainLinePauseAccumMs = 0;

  if (dur >= 120 && trainBufCount < MAX_TRAIN_STEPS) {
    bool isIdle = (trainCurCmd == "S" || trainCurCmd == "SU");
    if (!isIdle || dur >= 220) {
      TrainStep &st = trainBuf[trainBufCount++];
      st.mode = trainCurMode;
      strncpy(st.cmd, trainCurCmd.c_str(), sizeof(st.cmd) - 1);
      st.cmd[sizeof(st.cmd) - 1] = '\0';
      st.speedPct = trainCurSpdPct;
      st.flags = (overrideFlags != 0) ? overrideFlags : trainCurFlags;
      unsigned long maxDur = (trainCurCmd == "LINE") ? 120000UL : 20000UL;
      st.durationMs = min(dur, maxDur);
    }
  }
  trainHasCurrentAction = false;
  trainCurFlags = 0;
  rebuildTrainSummary();
}

void trainRecordAction(const String& cmd, uint8_t mode) {
  if (!isTraining || isTrainPlaying) return;
  unsigned long now = millis();
  bool isIdle = (cmd == "S" || cmd == "SU");

  // Nếu người dùng can thiệp thủ công khi xe đang tự Dò Line trong Train -> Chốt bước LINE trước!
  if (isTrainLineRecActive && cmd != "LINE") {
    isTrainLineRecActive = false;
    trainObsPaused = false;
    buzzerAlarmActive = false;
    trainCatchCooldownUntil = now + 1800; // Chống tự bắt line lại ngay lập tức khi vừa chủ động dừng
    commitCurrentTrainAction(now, 0);     // flags=0: người dùng tự can thiệp ngắt line
    stopAllMotors();
  }

  if (!trainHasCurrentAction && isIdle && trainBufCount == 0) return;
  if (trainHasCurrentAction && trainCurCmd == cmd && trainCurMode == mode) return;

  commitCurrentTrainAction(now);

  if (trainBufCount >= MAX_TRAIN_STEPS) {
    trainStatusText = "⚠️ Đã đạt tối đa 50 bước -> Hãy bấm LƯU CHƯƠNG TRÌNH!";
    return;
  }

  trainHasCurrentAction = true;
  trainCurMode = mode;
  trainCurCmd = cmd;
  trainCurFlags = 0;
  trainLinePauseAccumMs = 0;
  trainCurSpdPct = (uint8_t)constrain((cmd == "LINE") ? lineSpeedPercent : currentSpeedPercent, 25, 100);
  trainCurStartMs = now;
  trainStatusText = "🔴 ĐANG TRAIN Slot " + String(activeTrainSlot) +
                    " (Bước " + String(trainBufCount + 1) + "): " + trainCmdLabel(cmd.c_str(), mode);
}

// Bắt đầu bước TỰ ĐỘNG DÒ LINE ngay bên trong phiên Train (dùng nút ⚡ DÒ LINE hoặc Tự bắt line khi quay đầu!)
void startTrainLineFollow(bool fromAutoCatch) {
  if (!isTraining || isTrainPlaying) return;
  unsigned long now = millis();

  // Khóa cực tính nếu đang ở chế độ Tự động
  linePolarityLocked = false;
  lastLineSampleTime = 0;
  readLineSensors();
  if (linePolarityMode == 2) {
    int hc = 0;
    for (int i = 0; i < 5; i++) if (lineRawVal[i] == 1) hc++;
    if (hc == 1 || hc == 2) activeBlackIsHigh = true;
    else if (hc == 3 || hc == 4) activeBlackIsHigh = false;
    linePolarityLocked = true;
    for (int i = 0; i < 5; i++) lineSensorVal[i] = activeBlackIsHigh ? lineRawVal[i] : (1 - lineRawVal[i]);
  } else {
    linePolarityLocked = true;
  }

  isForkliftMode = false; // Đầu cảm biến là đầu tiến khi dò line
  stopForklift();
  setServoAngle(90, 180);
  resetLinePDState();
  lastLineSeenTime = now;
  trainLineAllBlackSince = 0;
  trainObsPaused = false;
  buzzerAlarmActive = false;

  // Chốt bước cũ (ví dụ bước Xoay 180° quay đầu) và mở bước ghi "LINE"
  trainRecordAction("LINE", 2);
  isTrainLineRecActive = true;
  triggerShortBeep(100);

  trainStatusText = fromAutoCatch
    ? ("🎯 TỰ BẮT ĐƯỢC LINE! Xe đang tự bám vạch & ghi nhớ (Bước " + String(trainBufCount + 1) + ")...")
    : ("⚡ TRAIN DÒ LINE: Xe đang tự bám vạch & ghi nhớ (Bước " + String(trainBufCount + 1) + ")...");
  sonarHistorySeq++;
  lastRadarLog = "⚡ [TRAIN HYBRID] " + trainStatusText;
  Serial.println(lastRadarLog);
}

void updateTrainRecordingEngine() {
  if (!isTraining || isTrainPlaying) return;
  unsigned long now = millis();
  readLineSensors();

  int s1 = lineSensorVal[0], s2 = lineSensorVal[1], s3 = lineSensorVal[2], s4 = lineSensorVal[3], s5 = lineSensorVal[4];
  int activeCount = s1 + s2 + s3 + s4 + s5;

  // 1. TỰ ĐỘNG BẮT LINE KHI QUAY ĐẦU TRONG LÚC TRAIN!
  //    Khi người dùng giữ Xoay Trái/Phải > 450ms để quay đầu 180°, ngay khi mắt giữa S3 quét trúng vạch đen:
  //    Xe tự động khóa vạch, tự chạy bám line quay về điểm đầu VÀ tự ghi nhớ luôn!
  if (trainAutoCatchLine && !isTrainLineRecActive && now >= trainCatchCooldownUntil) {
    bool isRotating = (trainHasCurrentAction && (trainCurCmd == "TL" || trainCurCmd == "TR"));
    if (isRotating && (now - trainCurStartMs >= 450)) {
      if (s3 == 1 && activeCount >= 1 && activeCount <= 3) {
        startTrainLineFollow(true);
        return;
      }
    }
  }

  // 2. NẾU ĐANG TỰ DÒ LINE TRONG PHIÊN GHI TRAIN:
  if (isTrainLineRecActive) {
    // 2a. Kiểm tra vật cản phía trước -> PHANH NGAY + KÊU BÍP BÍP + TẠM DỪNG ĐỒNG HỒ GHI!
    if (trainObsPaused) {
      stopAllMotors();
      buzzerAlarmActive = true;
      trainStatusText = "🚨 [TRAIN] VẬT CẢN " + String(currentDistanceCm) + "cm -> PHANH & BÍP BÍP! Chờ đường trống...";
      if (currentDistanceCm > OBSTACLE_CLEAR_CM) {
        if (trainObsClearSinceMs == 0) trainObsClearSinceMs = now;
        if (now - trainObsClearSinceMs >= 750) {
          trainObsPaused = false;
          buzzerAlarmActive = false;
          trainLinePauseAccumMs += (now - trainObsPauseStartMs);
          lastLineSeenTime = now;
          resetLinePDState();
          trainStatusText = "✅ Đường trống -> Tiếp tục tự dò line & ghi nhớ!";
        }
      } else {
        trainObsClearSinceMs = 0;
      }
      return;
    }

    if (currentDistanceCm >= 2 && currentDistanceCm <= OBSTACLE_STOP_CM) {
      delayMicroseconds(1500);
      long cfm = readSinglePingCm(6500);
      if (cfm >= 2 && cfm <= OBSTACLE_STOP_CM) {
        currentDistanceCm = min(currentDistanceCm, cfm);
        stopAllMotors();
        trainObsPaused = true;
        trainObsPauseStartMs = now;
        trainObsClearSinceMs = 0;
        buzzerAlarmActive = true;
        trainStatusText = "🚨 [TRAIN] VẬT CẢN " + String(currentDistanceCm) + "cm -> PHANH KHẨN & BÍP BÍP!";
        return;
      }
    }

    // 2b. Chạy bước PD bám vạch 200Hz
    int res = runHybridPDLineTick(lineSpeedPercent, now);
    if (res == 1 || res == 2) {
      // Đã đi hết vạch đen (hoặc chạm vạch ngang dừng cuối trạm) -> Tự dừng & chốt bước LINE (flags=1)!
      isTrainLineRecActive = false;
      commitCurrentTrainAction(now, 1); // flags=1: nhớ tự dừng khi hết vạch/vạch ngang!
      stopAllMotors();
      triggerShortBeep(200);
      trainStatusText = (res == 2)
        ? "🏁 CHẠM VẠCH DỪNG! Đã ghi bước Dò Line -> Mời bạn thao tác Nâng/Hạ hoặc Quay đầu!"
        : "🏁 HẾT VẠCH ĐEN! Đã ghi bước Dò Line -> Mời bạn thao tác Nâng/Hạ hoặc Quay đầu!";
      sonarHistorySeq++;
      lastRadarLog = "🏁 [TRAIN] " + trainStatusText;
      Serial.println(lastRadarLog);
    } else {
      float sec = (now - trainCurStartMs - trainLinePauseAccumMs) / 1000.0f;
      trainStatusText = "⚡ ĐANG TRAIN DÒ LINE (" + String(sec, 1) + "s) – Tự bám vạch & ghi nhớ...";
    }
  }
}

void stopTrainPlayback(String reason) {
  if (isTrainPlaying || trainObsPaused) {
    isTrainPlaying = false;
    trainPlayCushionActive = false;
    trainObsPaused = false;
    buzzerAlarmActive = false;
    digitalWrite(BUZZER_PIN, LOW);
    stopAllMotors();
    stopForklift();
    currentMotion = "S";
    trainStatusText = reason;
    sonarHistorySeq++;
    lastRadarLog = "⏹ [TRAIN] " + reason;
    Serial.println(lastRadarLog);
  }
}

void startTraining(int slot) {
  if (isAutoLineRunning) stopAutoLine("Chuyển sang chế độ Train");
  if (isTrainPlaying) stopTrainPlayback("Dừng phát lại để Train mới");
  stopAllMotors();
  stopForklift();

  activeTrainSlot = constrain(slot, 1, 3);
  trainBufCount = 0;
  isTraining = true;
  isTrainLineRecActive = false;
  trainObsPaused = false;
  buzzerAlarmActive = false;
  trainHasCurrentAction = false;
  trainCurCmd = "S";
  trainCurFlags = 0;
  trainLinePauseAccumMs = 0;
  trainCatchCooldownUntil = 0;
  trainListSummary = "Sẵn sàng ghi! Bấm ⚡ DÒ LINE hoặc lái tay & nâng hạ...";
  trainStatusText = "🔴 ĐANG TRAIN (Slot " + String(activeTrainSlot) + ") -> Bấm ⚡ DÒ LINE hoặc điều khiển xe, xong bấm LƯU!";
  triggerShortBeep(120);
  sonarHistorySeq++;
  lastRadarLog = "🔴 [BẮT ĐẦU TRAIN HYBRID SLOT " + String(activeTrainSlot) + "] Hỗ trợ tự Dò Line + Can thiệp tay!";
  Serial.println(lastRadarLog);
}

void saveTraining() {
  if (!isTraining) {
    trainStatusText = "ℹ️ Chưa bật Train. Hãy bấm BẮT ĐẦU TRAIN trước!";
    return;
  }
  unsigned long now = millis();
  isTrainLineRecActive = false;
  trainObsPaused = false;
  buzzerAlarmActive = false;
  commitCurrentTrainAction(now);
  isTraining = false;
  stopAllMotors();
  stopForklift();

  while (trainBufCount > 0) {
    String lastC = String(trainBuf[trainBufCount - 1].cmd);
    if (lastC == "S" || lastC == "SU") trainBufCount--;
    else break;
  }

  saveTrainSlotToFlash(activeTrainSlot);
  triggerShortBeep(180);
  if (trainBufCount > 0) {
    trainStatusText = "✅ ĐÃ LƯU Slot " + String(activeTrainSlot) + " (" +
                      String(trainBufCount) + " bước | " + String(getTrainTotalSec(), 1) + "s) vào Flash!";
  } else {
    trainStatusText = "⚠️ Chưa có hành động nào được ghi để lưu vào Slot " + String(activeTrainSlot);
  }
  sonarHistorySeq++;
  lastRadarLog = "💾 [TRAIN] " + trainStatusText;
  Serial.println(lastRadarLog);
}

void cancelTraining() {
  isTraining = false;
  isTrainLineRecActive = false;
  trainObsPaused = false;
  buzzerAlarmActive = false;
  trainHasCurrentAction = false;
  stopAllMotors();
  stopForklift();
  loadTrainSlotFromFlash(activeTrainSlot);
  trainStatusText = "✖ Đã hủy phiên Train (Giữ nguyên dữ liệu cũ Slot " + String(activeTrainSlot) + ")";
}

void clearTrainSlot(int slot) {
  if (isTraining) { isTraining = false; isTrainLineRecActive = false; }
  if (isTrainPlaying) stopTrainPlayback("Xóa chương trình");
  activeTrainSlot = constrain(slot, 1, 3);
  trainBufCount = 0;
  saveTrainSlotToFlash(activeTrainSlot);
  trainStatusText = "🗑️ Đã xóa sạch chương trình Slot " + String(activeTrainSlot);
}

void executeTrainStepHardware(const struct TrainStep& st) {
  String c = String(st.cmd);
  currentSpeedPercent = constrain(st.speedPct, 25, 100);
  currentSpeed = calculatePWM(currentSpeedPercent);

  if (c == "LINE") {
    isForkliftMode = false;
    stopForklift();
    setServoAngle(90, 150);
    resetLinePDState();
    lastLineSeenTime = millis();
    trainLineAllBlackSince = 0;
    linePolarityLocked = true;
    currentMotion = "LINE_F";
  } else if (c == "U") {
    isForkliftMode = true;
    stopAllMotors();
    forkJogUntil = 0;
    liftUp();
  } else if (c == "D") {
    isForkliftMode = true;
    stopAllMotors();
    forkJogUntil = 0;
    cargoCarrying = false;   // người dùng tự hạ càng -> coi như đã hết hàng
    liftDown();
  } else if (c == "S" || c == "SU") {
    stopAllMotors();
    stopForklift();
    currentMotion = "S";
  } else {
    isForkliftMode = (st.mode == 1);
    stopForklift();
    executeMotion(c);
  }
}

void startTrainPlayback(int slot, bool loopMode) {
  if (isAutoLineRunning) stopAutoLine("Chuyển sang chạy chương trình Train");
  if (isTraining) saveTraining();
  stopAllMotors();
  stopForklift();

  slot = constrain(slot, 1, 3);
  if (!loadTrainSlotFromFlash(slot)) {
    trainStatusText = "⚠️ Slot " + String(slot) + " chưa có chương trình! Hãy Train và Lưu trước.";
    return;
  }

  isTrainPlaying = true;
  trainPlayLoop = loopMode;
  trainPlayIdx = 0;
  trainPlayCushionActive = false;
  trainObsPaused = false;
  buzzerAlarmActive = false;
  trainPlayStepStartMs = millis();

  executeTrainStepHardware(trainBuf[0]);
  triggerShortBeep(120);
  trainStatusText = "▶ CHẠY Slot " + String(activeTrainSlot) + " | Bước 1/" + String(trainBufCount) +
                    ": " + trainCmdLabel(trainBuf[0].cmd, trainBuf[0].mode, trainBuf[0].flags);
  sonarHistorySeq++;
  lastRadarLog = "▶ [CHẠY CHƯƠNG TRÌNH SLOT " + String(activeTrainSlot) + "] " +
                 String(trainBufCount) + " bước (" + String(getTrainTotalSec(), 1) + "s)";
  Serial.println(lastRadarLog);
}

void advanceTrainPlaybackStep(unsigned long now, const struct TrainStep& finishedStep) {
  trainPlayIdx++;
  if (trainPlayIdx >= trainBufCount) {
    if (trainPlayLoop) {
      trainPlayIdx = 0;
      stopAllMotors();
      stopForklift();
      trainPlayCushionActive = true;
      trainPlayCushionUntil = now + 350;
      return;
    } else {
      triggerShortBeep(250);
      stopTrainPlayback("✅ Hoàn thành toàn bộ chương trình Slot " + String(activeTrainSlot) +
                        " (" + String(trainBufCount) + " bước)!");
      return;
    }
  }

  String prevC = String(finishedStep.cmd);
  String nextC = String(trainBuf[trainPlayIdx].cmd);
  bool needCushion = (prevC != "S" && prevC != "SU" && nextC != "S" && nextC != "SU" && prevC != nextC);
  if (needCushion) {
    stopAllMotors();
    stopForklift();
    trainPlayCushionActive = true;
    trainPlayCushionUntil = now + 150;
  } else {
    trainPlayStepStartMs = now;
    executeTrainStepHardware(trainBuf[trainPlayIdx]);
  }
}

void updateTrainPlaybackEngine() {
  if (!isTrainPlaying) return;
  unsigned long now = millis();

  if (trainPlayCushionActive) {
    if (now >= trainPlayCushionUntil) {
      trainPlayCushionActive = false;
      trainPlayStepStartMs = now;
      executeTrainStepHardware(trainBuf[trainPlayIdx]);
    }
    return;
  }

  const TrainStep& cur = trainBuf[trainPlayIdx];
  String curCmdStr = String(cur.cmd);

  // Kiểm tra xem bước hiện tại có đang tiến về phía đầu cảm biến HC-SR04 hay không
  bool movingTowardSensor = (curCmdStr == "LINE") ||
                            (cur.mode == 0 && (curCmdStr == "F" || curCmdStr == "FL" || curCmdStr == "FR"));

  // 1. NẾU ĐANG PHANH KHẨN VÌ VẬT CẢN -> GIỮ PHANH, KÊU BÍP-BÍP, CHỜ ĐƯỜNG TRỐNG > 34cm RỒI CHẠY TIẾP!
  if (trainObsPaused) {
    stopAllMotors();
    buzzerAlarmActive = true;
    trainStatusText = "🚨 VẬT CẢN " + String(currentDistanceCm) + "cm -> ĐÃ PHANH & KÊU BÍP BÍP! Chờ đường trống...";
    if (currentDistanceCm > OBSTACLE_CLEAR_CM) {
      if (trainObsClearSinceMs == 0) trainObsClearSinceMs = now;
      if (now - trainObsClearSinceMs >= 750) {
        trainObsPaused = false;
        buzzerAlarmActive = false;
        // Cộng bù đúng thời gian tạm dừng để bước hiện tại chạy đủ thời lượng còn lại!
        trainPlayStepStartMs += (now - trainObsPauseStartMs);
        executeTrainStepHardware(cur);
        sonarHistorySeq++;
        lastRadarLog = "✅ [TRAIN] Vật cản đã đi khỏi -> Tự động chạy tiếp Bước " + String(trainPlayIdx + 1) + "!";
        Serial.println(lastRadarLog);
      }
    } else {
      trainObsClearSinceMs = 0;
    }
    return;
  }

  // 2. PHÁT HIỆN VẬT CẢN TRƯỚC MẶT <= 28cm -> PHANH NGAY LẬP TỨC & BẬT CÒI BÍP-BÍP!
  if (movingTowardSensor && currentDistanceCm >= 2 && currentDistanceCm <= OBSTACLE_STOP_CM) {
    delayMicroseconds(1500);
    long cfm = readSinglePingCm(6500);
    if (cfm >= 2 && cfm <= OBSTACLE_STOP_CM) {
      currentDistanceCm = min(currentDistanceCm, cfm);
      stopAllMotors();
      trainObsPaused = true;
      trainObsPauseStartMs = now;
      trainObsClearSinceMs = 0;
      buzzerAlarmActive = true;
      trainStatusText = "🚨 PHÁT HIỆN VẬT CẢN " + String(currentDistanceCm) + "cm -> PHANH NGAY & KÊU BÍP BÍP!";
      sonarHistorySeq++;
      lastRadarLog = "🚨 [TRAIN AN TOÀN] Phanh khẩn & kêu BÍP BÍP do vật cản cách " + String(currentDistanceCm) + "cm!";
      Serial.println(lastRadarLog);
      return;
    }
  }

  unsigned long elapsed = now - trainPlayStepStartMs;

  // 3. THỰC THI BƯỚC "LINE" (TỰ ĐỘNG BÁM VẠCH ĐEN PD 200Hz TRONG CHƯƠNG TRÌNH TRAIN!)
  if (curCmdStr == "LINE") {
    int lineRes = runHybridPDLineTick(cur.speedPct, now);
    bool stopByEndRule = (cur.flags & 1) != 0;

    // Nếu bước LINE lúc train kết thúc bằng Hết vạch / Vạch ngang dừng:
    if (stopByEndRule) {
      unsigned long minGuardMs = min((unsigned long)(cur.durationMs / 2), 1200UL);
      unsigned long maxSafetyMs = cur.durationMs + 4500UL;
      if ((elapsed >= minGuardMs && (lineRes == 1 || lineRes == 2)) || elapsed >= maxSafetyMs) {
        stopAllMotors();
        advanceTrainPlaybackStep(now, cur);
        return;
      }
      trainStatusText = "⚡ CHẠY Slot " + String(activeTrainSlot) + " | Bước " +
                        String(trainPlayIdx + 1) + "/" + String(trainBufCount) +
                        ": Tự Dò Line tới cuối vạch (" + String(elapsed / 1000.0f, 1) + "s)";
    } else {
      // Nếu bước LINE lúc train do người dùng chủ động ngắt giữa đường -> chạy đúng thời gian đã train (hoặc hết vạch sớm)
      if (elapsed >= cur.durationMs || (elapsed >= 800 && (lineRes == 1 || lineRes == 2))) {
        stopAllMotors();
        advanceTrainPlaybackStep(now, cur);
        return;
      }
      float remainSec = (cur.durationMs - elapsed) / 1000.0f;
      trainStatusText = "⚡ CHẠY Slot " + String(activeTrainSlot) + " | Bước " +
                        String(trainPlayIdx + 1) + "/" + String(trainBufCount) +
                        ": Tự Dò Line (còn " + String(remainSec, 1) + "s)";
    }
    return;
  }

  // 4. THỰC THI CÁC BƯỚC ĐIỀU KHIỂN TAY / NÂNG HẠ THEO ĐÚNG THỜI GIAN ĐÃ TRAIN
  if (elapsed < cur.durationMs) {
    float remainSec = (cur.durationMs - elapsed) / 1000.0f;
    trainStatusText = "▶ Slot " + String(activeTrainSlot) + " | Bước " +
                      String(trainPlayIdx + 1) + "/" + String(trainBufCount) + ": " +
                      trainCmdLabel(cur.cmd, cur.mode, cur.flags) + " (còn " + String(remainSec, 1) + "s)";
    return;
  }

  advanceTrainPlaybackStep(now, cur);
}

// -----------------------------------------------------------------------------
// 9. XỬ LÝ LỆNH TỔNG HỢP (APP ANDROID & WEB UI)
// -----------------------------------------------------------------------------
void processCommand(String cmd) {
  lastHeartbeat = millis();

  if (cmd == "MODE_LINE") {
    if (isAutoLineRunning && !isWaitingManualStage()) stopAutoLine("Chuyển sang màn hình Dò line");
    isForkliftMode = false;
    isLineScreenActive = true;
    stopAllMotors();
    if (!isWaitingManualStage()) {
      lineStatusText = "🎯 Sẵn sàng bám băng dính đen (Đầu xe = Cảm biến)";
    }
    sonarHistorySeq++;
    lastRadarLog = "⚡ [CHẾ ĐỘ DÒ LINE] Đầu cảm biến HC-SR04 & 5 mắt TCRT5000L làm chuẩn.";
    Serial.println(lastRadarLog);
    return;
  }
  else if (cmd.startsWith("LINE_START")) {
    float meters = 0.0f;
    int spdPct = 50;
    int firstColon = cmd.indexOf(':');
    if (firstColon != -1) {
      int secondColon = cmd.indexOf(':', firstColon + 1);
      if (secondColon != -1) {
        meters = cmd.substring(firstColon + 1, secondColon).toFloat();
        int thirdColon = cmd.indexOf(':', secondColon + 1);
        if (thirdColon != -1) {
          spdPct = cmd.substring(secondColon + 1, thirdColon).toInt();
          int fourthColon = cmd.indexOf(':', thirdColon + 1);
          if (fourthColon != -1) {
            int reqPol = cmd.substring(thirdColon + 1, fourthColon).toInt();
            // Cho phép Tự động nhận diện nếu người dùng chưa bấm đổi thủ công
            linePolarityMode = constrain(reqPol, 0, 2);
            lineObstacleAvoidEnabled = (cmd.substring(fourthColon + 1).toInt() != 0);
          }
        } else {
          spdPct = cmd.substring(secondColon + 1).toInt();
        }
      } else {
        meters = cmd.substring(firstColon + 1).toFloat();
      }
    }
    // Tôn trọng lựa chọn cực tính của người dùng (chỉ tự nhận diện khi linePolarityMode == 2)
    startAutoLine(meters, spdPct);
    return;
  }
  else if (cmd == "LINE_STOP") {
    stopAutoLine("Đã dừng dò line theo lệnh người dùng.");
    return;
  }
  else if (cmd == "LINE_POL_LOW") {
    linePolarityMode = 0;
    linePolarityLocked = true;
    lastLineSampleTime = 0;
    readLineSensors();
    return;
  }
  else if (cmd == "LINE_POL_HIGH") {
    linePolarityMode = 1;
    linePolarityLocked = true;
    lastLineSampleTime = 0;
    readLineSensors();
    return;
  }
  else if (cmd == "LINE_POL_AUTO") {
    linePolarityMode = 2;
    linePolarityLocked = false;
    lastLineSampleTime = 0;
    readLineSensors();
    return;
  }
  else if (cmd == "LINE_STEER_INV") {
    lineSteerInverted = !lineSteerInverted;
    return;
  }
  else if (cmd.startsWith("KP:")) {
    lineKp = constrain(cmd.substring(3).toFloat(), 5.0f, 120.0f);
    Serial.printf("[PID LINE] Đã cập nhật Kp = %.1f\n", lineKp);
    markCfgDirty();
    return;
  }
  else if (cmd.startsWith("KI:")) {
    lineKi = constrain(cmd.substring(3).toFloat(), 0.0f, 50.0f);
    lineIntegral = 0.0f;
    Serial.printf("[PID LINE] Đã cập nhật Ki = %.2f\n", lineKi);
    markCfgDirty();
    return;
  }
  else if (cmd.startsWith("KD:")) {
    lineKd = constrain(cmd.substring(3).toFloat(), 0.0f, 120.0f);
    Serial.printf("[PID LINE] Đã cập nhật Kd = %.1f\n", lineKd);
    markCfgDirty();
    return;
  }
  else if (cmd == "CARGO" || cmd == "LINE_ARRIVED" || cmd == "LINE_LIFT_GO" || cmd == "LINE_UNLOAD_GO") {
    if (cmd == "LINE_ARRIVED") {
      triggerArriveTurn180();
    } else if (cmd == "LINE_LIFT_GO") {
      triggerLiftAndReturn();
    } else if (cmd == "LINE_UNLOAD_GO") {
      triggerUnloadAndRetract();
    } else {
      // Nút HÀNG tương thích ngược: tự chọn đúng công đoạn theo ngữ cảnh
      if (isAutoLineRunning && lineState == LINE_WAIT_MANUAL_LOAD) {
        triggerLiftAndReturn();
      } else if (cargoCarrying || (isAutoLineRunning && lineState == LINE_WAIT_UNLOAD_CMD)) {
        triggerUnloadAndRetract();
      } else {
        triggerArriveTurn180();
      }
    }
    return;
  }
  else if (cmd == "CARGO_DROP") {
    triggerUnloadAndRetract();
    return;
  }
  else if (cmd == "CARGO_CANCEL") {
    cargoArmed = false;
    cargoCarrying = false;
    if (isAutoLineRunning && lineState != LINE_FOLLOWING) {
      stopForklift();
      stopAutoLine("Đã hủy nhiệm vụ tự hành.");
    }
    return;
  }
  else if (cmd.startsWith("TUNE:")) {
    int c2 = cmd.indexOf(':', 5);
    String key = (c2 > 0) ? cmd.substring(5, c2) : cmd.substring(5);
    int val = (c2 > 0) ? cmd.substring(c2 + 1).toInt() : 0;
    key.toUpperCase();
    if      (key == "PASS")   tunePassMs     = constrain(val, 300, 8000);
    else if (key == "SIDE")   tuneSideMs     = constrain(val, 0, 3000);
    else if (key == "REACH")  tuneReachCm    = constrain(val, -40, 80);
    else if (key == "LIFT")   tuneLiftMs     = constrain(val, 1000, 16000);
    else if (key == "DEC")    tuneDecisionMs = constrain(val, 0, 10000);
    else if (key == "DODGE")  dodgeMode      = constrain(val, 0, 1);
    else if (key == "ASSIST") lineStrafeAssist = (val != 0);
    markCfgDirty();
    Serial.printf("[TUNE] PASS=%d SIDE=%d REACH=%d LIFT=%d DEC=%d DODGE=%d ASSIST=%d\n",
                  tunePassMs, tuneSideMs, tuneReachCm, tuneLiftMs, tuneDecisionMs, dodgeMode, lineStrafeAssist ? 1 : 0);
    return;
  }
  else if (cmd == "POWER_1" || cmd == "POWER_ECO") {
    powerLevel = 0;
    currentSpeed = calculatePWM(currentSpeedPercent);
    markCfgDirty();
    if (currentMotion != "S" && (!isAutoLineRunning || isWaitingManualStage())) executeMotion(currentMotion);
    sonarHistorySeq++;
    lastRadarLog = "⚡ [MỨC 1] 2 bánh đầu dò line siêu mạnh, 2 bánh nâng hạ bình thường.";
    Serial.println(lastRadarLog);
    return;
  }
  else if (cmd == "POWER_2" || cmd == "POWER_STD") {
    powerLevel = 1;
    currentSpeed = calculatePWM(currentSpeedPercent);
    markCfgDirty();
    if (currentMotion != "S" && (!isAutoLineRunning || isWaitingManualStage())) executeMotion(currentMotion);
    sonarHistorySeq++;
    lastRadarLog = "⚖️ [MỨC 2] Cả 4 bánh quay lực đều nhau 100%.";
    Serial.println(lastRadarLog);
    return;
  }
  else if (cmd == "POWER_3" || cmd == "POWER_TURBO") {
    powerLevel = 2;
    currentSpeed = calculatePWM(currentSpeedPercent);
    markCfgDirty();
    if (currentMotion != "S" && (!isAutoLineRunning || isWaitingManualStage())) executeMotion(currentMotion);
    sonarHistorySeq++;
    lastRadarLog = "🏗️ [MỨC 3] 2 bánh đầu nâng hạ siêu mạnh, 2 bánh dò line bình thường.";
    Serial.println(lastRadarLog);
    return;
  }
  else if (cmd == "POWER_TOGGLE") {
    powerLevel = (powerLevel + 1) % 3;
    currentSpeed = calculatePWM(currentSpeedPercent);
    markCfgDirty();
    if (currentMotion != "S" && (!isAutoLineRunning || isWaitingManualStage())) executeMotion(currentMotion);
    sonarHistorySeq++;
    lastRadarLog = (powerLevel == 0) ? "⚡ [MỨC 1] Đầu dò line siêu mạnh, đầu nâng bình thường."
                 : (powerLevel == 2) ? "🏗️ [MỨC 3] Đầu nâng hạ siêu mạnh, đầu line bình thường."
                                     : "⚖️ [MỨC 2] Cả 4 bánh quay đều nhau 100%.";
    Serial.println(lastRadarLog);
    return;
  }

  // ---- CÁC LỆNH TRAIN HYBRID (TỰ DÒ LINE + CAN THIỆP TAY + PHANH VẬT CẢN BÍP-BÍP) ----
  if (cmd.startsWith("TRAIN_START")) {
    int slot = activeTrainSlot;
    int col = cmd.indexOf(':');
    if (col != -1) slot = cmd.substring(col + 1).toInt();
    startTraining(slot);
    return;
  }
  else if (cmd == "TRAIN_LINE_GO") {
    // Nếu chưa bấm Bắt đầu Train mà bấm thẳng Dò Line trong màn hình Train -> Tự mở Train luôn!
    if (!isTraining) startTraining(activeTrainSlot);
    startTrainLineFollow(false);
    return;
  }
  else if (cmd == "TRAIN_LINE_STOP") {
    if (isTraining && isTrainLineRecActive) {
      trainRecordAction("S", 0); // Tự chốt bước LINE & dừng bánh
    }
    return;
  }
  else if (cmd == "TRAIN_CATCH_TOGGLE") {
    trainAutoCatchLine = !trainAutoCatchLine;
    trainStatusText = trainAutoCatchLine
      ? "🎯 Tự bắt Line khi quay đầu: ĐANG BẬT (Xoay trúng S3 -> tự bám line về điểm đầu!)"
      : "⚪ Tự bắt Line khi quay đầu: ĐANG TẮT (Bấm nút ⚡ Dò Line thủ công)";
    return;
  }
  else if (cmd == "TRAIN_SAVE") {
    saveTraining();
    return;
  }
  else if (cmd == "TRAIN_CANCEL") {
    cancelTraining();
    return;
  }
  else if (cmd.startsWith("TRAIN_CLEAR")) {
    int slot = activeTrainSlot;
    int col = cmd.indexOf(':');
    if (col != -1) slot = cmd.substring(col + 1).toInt();
    clearTrainSlot(slot);
    return;
  }
  else if (cmd.startsWith("TRAIN_INFO")) {
    int slot = activeTrainSlot;
    int col = cmd.indexOf(':');
    if (col != -1) slot = cmd.substring(col + 1).toInt();
    if (!isTraining && !isTrainPlaying) {
      loadTrainSlotFromFlash(slot);
      trainStatusText = (trainBufCount > 0)
        ? ("📁 Slot " + String(activeTrainSlot) + ": " + String(trainBufCount) + " bước (" + String(getTrainTotalSec(), 1) + "s) – Sẵn sàng chạy!")
        : ("📁 Slot " + String(activeTrainSlot) + ": Chưa có chương trình đã lưu.");
    }
    return;
  }
  else if (cmd.startsWith("TRAIN_PLAY")) {
    int slot = activeTrainSlot;
    bool loopMode = false;
    int col1 = cmd.indexOf(':');
    if (col1 != -1) {
      int col2 = cmd.indexOf(':', col1 + 1);
      if (col2 != -1) {
        slot = cmd.substring(col1 + 1, col2).toInt();
        loopMode = (cmd.substring(col2 + 1).toInt() != 0);
      } else {
        slot = cmd.substring(col1 + 1).toInt();
      }
    }
    startTrainPlayback(slot, loopMode);
    return;
  }
  else if (cmd == "TRAIN_STOP") {
    stopTrainPlayback("⏹ Đã dừng chương trình Train theo lệnh người dùng.");
    return;
  }

  if (cmd == "MODE_CRUISE" || cmd == "MODE_MAN") {
    if (isAutoLineRunning && !isWaitingManualStage()) stopAutoLine("Chuyển về chế độ Lái tay");
    if (isTrainPlaying) stopTrainPlayback("Ngắt chương trình Train");
    isForkliftMode = false;
    isLineScreenActive = false;
    stopAllMotors();
    manualSpeedPercent = 85;
    currentSpeedPercent = 85;
    currentSpeed = calculatePWM(currentSpeedPercent);
    sonarHistorySeq++;
    lastRadarLog = "🚗 [CHẾ ĐỘ CRUISE] Đầu cảm biến HC-SR04 làm chuẩn.";
    Serial.println(lastRadarLog);
    return;
  }
  else if (cmd == "MODE_FORK") {
    if (isAutoLineRunning && !isWaitingManualStage()) stopAutoLine("Chuyển sang chế độ Nâng hạ");
    if (isTrainPlaying) stopTrainPlayback("Ngắt chương trình Train");
    isForkliftMode = true;
    isLineScreenActive = false;
    stopAllMotors();
    manualSpeedPercent = 70;
    currentSpeedPercent = 70;
    currentSpeed = calculatePWM(currentSpeedPercent);
    sonarHistorySeq++;
    lastRadarLog = "🏗️ [CHẾ ĐỘ FORKLIFT] Đầu tiến = Đầu có cần nâng!";
    Serial.println(lastRadarLog);
    return;
  }

  // Hỗ trợ lệnh di chuyển có tiền tố rõ chế độ (FK_F = Tiến đầu cần nâng, CR_F = Tiến đầu cảm biến)
  // -> Tuyệt đối KHÔNG BAO GIỜ bị ngược chiều ở chế độ Nâng hạ kể cả sau khi mất kết nối / reboot!
  String baseMoveCmd = cmd;
  if (cmd.startsWith("FK_")) {
    isForkliftMode = true;
    isLineScreenActive = false;
    baseMoveCmd = cmd.substring(3);
  } else if (cmd.startsWith("CR_")) {
    isForkliftMode = false;
    isLineScreenActive = false;
    baseMoveCmd = cmd.substring(3);
  }

  if (baseMoveCmd == "F" || baseMoveCmd == "B" || baseMoveCmd == "SL" || baseMoveCmd == "SR" ||
      baseMoveCmd == "TL" || baseMoveCmd == "TR" || baseMoveCmd == "FL" || baseMoveCmd == "FR" ||
      baseMoveCmd == "BL" || baseMoveCmd == "BR" || baseMoveCmd == "S") {
    if (isAutoLineRunning && !isWaitingManualStage() && baseMoveCmd != "S") {
      stopAutoLine("Ngắt dò line do người dùng lái tay");
    }
    if (isTrainPlaying && baseMoveCmd != "S") {
      stopTrainPlayback("Ngắt chạy chương trình do người dùng lái tay");
    }
    if (baseMoveCmd == "S") {
      driverHeldMoveCmd = "";
      hazardBeepUntil = 0;
      updateBuzzerAlarm();
    } else {
      // Lái thủ công tự do 100%: dù có vật cản trước cảm biến cũng KHÔNG tự phanh chặn người lái
      driverHeldMoveCmd = baseMoveCmd;
      isLineScreenActive = false;
      if (!isTrainPlaying) {
        currentSpeedPercent = manualSpeedPercent;
        currentSpeed = calculatePWM(manualSpeedPercent);
      }
    }
    if (isTraining) {
      trainRecordAction(baseMoveCmd, isForkliftMode ? 1 : 0);
    }
    // Chỉ bỏ qua lệnh lặp khi CÙNG hướng VÀ CÙNG chế độ (Cruise/Forklift) -> đổi chế độ nhanh vẫn thực thi đúng chiều!
    if (baseMoveCmd == currentMotion && baseMoveCmd != "S" && lastMotionForkMode == isForkliftMode) {
      return;
    }
    executeMotion(baseMoveCmd);
    return;
  }

  if (cmd == "U") {
    if (isTrainPlaying) stopTrainPlayback("Ngắt chương trình do người dùng bấm nâng");
    if (isTraining) trainRecordAction("U", 1);
    forkJogUntil = 0;
    liftUp();
  }
  else if (cmd == "D") {
    if (isTrainPlaying) stopTrainPlayback("Ngắt chương trình do người dùng bấm hạ");
    if (isTraining) trainRecordAction("D", 1);
    forkJogUntil = 0;
    if (!isAutoLineRunning) cargoCarrying = false; // Trong nhiệm vụ tự hành chỉ tắt cờ hàng khi hoàn thành trả hàng
    liftDown();
  }
  else if (cmd == "SU") {
    if (isTraining) trainRecordAction("SU", 1);
    stopForklift();
  }
  else if (cmd == "FJU") {
    forkJog(1);
  }
  else if (cmd == "FJD") {
    forkJog(-1);
  }
  else if (cmd == "HOLD_U") {
    liftUp();
    if (isForkMoving) forkJogUntil = millis() + 5000;
  }
  else if (cmd == "HOLD_D") {
    liftDown();
    if (isForkMoving) forkJogUntil = millis() + 5000;
  }
  else if (cmd == "INV_FORK") {
    isForkInverted = !isForkInverted;
    stopForklift();
  }
  else if (cmd == "HORN_ON") {
    manualHornOn = true;
    manualHornUntil = millis() + 5000;
    digitalWrite(BUZZER_PIN, HIGH);
  }
  else if (cmd == "HORN_OFF") {
    manualHornOn = false;
    buzzerShortBeepUntil = 0;
    updateBuzzerAlarm();
  }
  else if (cmd == "HORN_SHORT") {
    triggerShortBeep(180);
  }
  else if (cmd == "HORN_TOGGLE") {
    manualHornOn = !manualHornOn;
    if (manualHornOn) manualHornUntil = millis() + 10000;
    updateBuzzerAlarm();
  }
  else if (cmd == "LIGHT_ON") {
    isLightOn = true;
    updateStatusLight();
    sonarHistorySeq++;
    lastRadarLog = "💡 [ĐÈN LED D2] -> ĐÃ BẬT (GPIO2 = HIGH 3.3V)";
    Serial.println(lastRadarLog);
  }
  else if (cmd == "LIGHT_OFF") {
    isLightOn = false;
    updateStatusLight();
    sonarHistorySeq++;
    lastRadarLog = "🌑 [ĐÈN LED D2] -> ĐÃ TẮT (GPIO2 = LOW 0V)";
    Serial.println(lastRadarLog);
  }
  else if (cmd == "LIGHT_TOGGLE" || cmd == "LIGHT") {
    isLightOn = !isLightOn;
    updateStatusLight();
    sonarHistorySeq++;
    lastRadarLog = isLightOn ? "💡 [ĐÈN LED D2] -> ĐÃ BẬT (GPIO2 = HIGH 3.3V)"
                             : "🌑 [ĐÈN LED D2] -> ĐÃ TẮT (GPIO2 = LOW 0V)";
    Serial.println(lastRadarLog);
  }
  else if (cmd == "TEST_M0")     { runSingleWheelDiagnostic(0); }
  else if (cmd == "TEST_M1")     { runSingleWheelDiagnostic(1); }
  else if (cmd == "TEST_M2")     { runSingleWheelDiagnostic(2); }
  else if (cmd == "TEST_M3")     { runSingleWheelDiagnostic(3); }
  else if (cmd == "TEST_WHEELS") { runSingleWheelDiagnostic(-1); }
  else if (cmd == "WHEEL_RESET") {
    for (int i = 0; i < 4; i++) wheelGain[i] = DEFAULT_WHEEL_GAIN_PCT[i] / 100.0f;
    saveWheelGainsToFlash();
    Serial.println("[WHEEL] Đã đặt lại hệ số cân bằng 4 bánh về 100%!");
  }
  else if (cmd.startsWith("WHEEL_GAIN:")) {
    // Cú pháp: WHEEL_GAIN:<0..3>:<70..140>  (0=BL D12/13, 1=BR D27/14, 2=FL D26/25, 3=FR D33/32)
    int c1 = cmd.indexOf(':');
    int c2 = cmd.indexOf(':', c1 + 1);
    if (c1 != -1 && c2 != -1) {
      int idx = cmd.substring(c1 + 1, c2).toInt();
      int pct = constrain(cmd.substring(c2 + 1).toInt(), 70, 140);
      if (idx >= 0 && idx < 4) {
        wheelGain[idx] = pct / 100.0f;
        saveWheelGainsToFlash();
        Serial.printf("[WHEEL] Đã lưu bù bánh M%d = %d%% vào Flash!\n", idx, pct);
      }
    }
  }
  else if (cmd.startsWith("SERVO:")) {
    int angle = cmd.substring(6).toInt();
    setServoAngle(angle, 380);
    long d = readScannedDirectionDistance();
    currentDistanceCm = d;
    if (angle >= 120) distLeft = d;
    else if (angle <= 60) distRight = d;
    else distCenter = d;

    sonarHistorySeq++;
    lastRadarLog = "🎯 [SERVO " + String(currentServoAngle) + "° #" + String(sonarHistorySeq) +
                   "] HC-SR04: " + (d < 999 ? String(d) + " cm" : "Chưa cắm cảm biến");
    Serial.println(lastRadarLog);
  }
  else if (cmd == "SERVO_LEFT") {
    setServoAngle(135, 380);
    distLeft = readScannedDirectionDistance();
    currentDistanceCm = distLeft;
    sonarHistorySeq++;
    lastRadarLog = "⬅️ [SERVO TRÁI 135° #" + String(sonarHistorySeq) + "] HC-SR04: " +
                   (distLeft < 999 ? String(distLeft) + " cm" : "Chưa cắm cảm biến");
    Serial.println(lastRadarLog);
  }
  else if (cmd == "SERVO_CENTER") {
    setServoAngle(90, 380);
    distCenter = readScannedDirectionDistance();
    currentDistanceCm = distCenter;
    sonarHistorySeq++;
    lastRadarLog = "⬆️ [SERVO THẲNG 90° #" + String(sonarHistorySeq) + "] HC-SR04: " +
                   (distCenter < 999 ? String(distCenter) + " cm" : "Chưa cắm cảm biến");
    Serial.println(lastRadarLog);
  }
  else if (cmd == "SERVO_RIGHT") {
    setServoAngle(45, 380);
    distRight = readScannedDirectionDistance();
    currentDistanceCm = distRight;
    sonarHistorySeq++;
    lastRadarLog = "➡️ [SERVO PHẢI 45° #" + String(sonarHistorySeq) + "] HC-SR04: " +
                   (distRight < 999 ? String(distRight) + " cm" : "Chưa cắm cảm biến");
    Serial.println(lastRadarLog);
  }
  else if (cmd == "SERVO_SCAN") {
    scanRadarFan180();
  }
  else if (cmd.startsWith("LINE_SPEED:")) {
    int val = constrain(cmd.substring(11).toInt(), 15, 90);
    lineSpeedPercent = val;
    Serial.printf("[PID LINE] Cập nhật tốc độ dò line = %d%%\n", lineSpeedPercent);
  }
  else if (cmd.startsWith("SPEED:")) {
    int val = constrain(cmd.substring(6).toInt(), 15, 100);
    if (isAutoLineRunning || isLineScreenActive) {
      lineSpeedPercent = constrain(val, 15, 90);
      Serial.printf("[PID LINE] Cập nhật tốc độ dò line (SPEED) = %d%%\n", lineSpeedPercent);
    } else {
      manualSpeedPercent = val;
      currentSpeedPercent = val;
      currentSpeed = calculatePWM(val);
      if (currentMotion != "S") executeMotion(currentMotion);
    }
  }
  else if (cmd.startsWith("TRIM:")) {
    int val = cmd.substring(5).toInt();
    trimLeft = constrain(val / 100.0f, 0.60f, 1.20f);
    if (!isAutoLineRunning && currentMotion != "S") executeMotion(currentMotion);
  }
  else if (cmd == "ESTOP") {
    isAutoLineRunning = false;
    lineState = LINE_IDLE;
    cargoArmed = false;
    cargoCarrying = false;
    isTraining = false;
    isTrainLineRecActive = false;
    trainHasCurrentAction = false;
    isTrainPlaying = false;
    trainPlayCushionActive = false;
    trainObsPaused = false;
    buzzerAlarmActive = false;
    digitalWrite(BUZZER_PIN, LOW);
    triggerHazard(4000, 1500); // E-STOP: nháy Hazard 4s + còi BÍP-BÍP 1.5s
    stopAllMotors();
    stopForklift();
    sonarHistorySeq++;
    lastRadarLog = "🚨 [E-STOP #" + String(sonarHistorySeq) + "] ĐÃ DỪNG KHẨN CẤP TOÀN BỘ XE!";
    Serial.println(lastRadarLog);
  }
}

// -----------------------------------------------------------------------------
// 10. ROUTE PHỤC VỤ APP ANDROID & WEB UI
// -----------------------------------------------------------------------------
String jsonEscape(const String& s) {
  String out = "";
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '"' || c == '\\') out += '\\';
    if (c != '\n' && c != '\r') out += c;
  }
  return out;
}

String buildStatusJson() {
  readLineSensors();
  updateForkLimitSwitches();
  String json = "{";
  json += "\"mode\":\"" + String(isForkliftMode ? "FORKLIFT" : "CRUISE") + "\",";
  json += "\"speed\":" + String(currentSpeed) + ",";
  json += "\"motion\":\"" + currentMotion + "\",";
  json += "\"fork\":\"" + String(isForkMoving ? "MOVING" : "IDLE") + "\",";
  json += "\"limUp\":" + String(forkLimitUpHit ? "true" : "false") + ",";
  json += "\"limDn\":" + String(forkLimitDownHit ? "true" : "false") + ",";
  json += "\"trim\":" + String((int)(trimLeft * 100)) + ",";
  json += "\"dist\":" + String(currentDistanceCm) + ",";
  json += "\"obstacle\":" + String(isObstacleDetected ? "true" : "false") + ",";
  json += "\"distL\":" + String(distLeft) + ",";
  json += "\"distR\":" + String(distRight) + ",";
  json += "\"servo\":" + String(currentServoAngle) + ",";
  json += "\"radarMsg\":\"" + jsonEscape(lastRadarLog) + "\",";
  json += "\"lineRun\":" + String(isAutoLineRunning ? "true" : "false") + ",";
  json += "\"lineState\":\"" + jsonEscape(lineStatusText) + "\",";
  json += "\"lineDist\":" + String(lineTraveledMeters, 2) + ",";
  json += "\"lineTarget\":" + String(lineTargetMeters, 1) + ",";
  json += "\"linePol\":" + String(linePolarityMode) + ",";
  json += "\"kp\":" + String(lineKp, 1) + ",";
  json += "\"kd\":" + String(lineKd, 1) + ",";
  json += "\"err\":" + String(currentLineError, 2) + ",";
  json += "\"eco\":" + String(powerLevel == 0 ? "true" : "false") + ",";
  json += "\"powerLevel\":" + String(powerLevel) + ",";
  json += "\"light\":" + String(isLightOn ? "true" : "false") + ",";
  json += "\"cargoArmed\":" + String(cargoArmed ? "true" : "false") + ",";
  json += "\"cargoCarrying\":" + String(cargoCarrying ? "true" : "false") + ",";
  json += "\"missionStage\":\"" + getMissionStageCode() + "\",";
  json += "\"savedDist\":" + String(savedJourneyMeters, 2) + ",";
  json += "\"returnDist\":" + String(returnMeters, 2) + ",";
  json += "\"trainRec\":" + String(isTraining ? "true" : "false") + ",";
  json += "\"trainLineRec\":" + String(isTrainLineRecActive ? "true" : "false") + ",";
  json += "\"trainAutoCatch\":" + String(trainAutoCatchLine ? "true" : "false") + ",";
  json += "\"trainPlay\":" + String(isTrainPlaying ? "true" : "false") + ",";
  json += "\"trainObsPaused\":" + String(trainObsPaused ? "true" : "false") + ",";
  json += "\"trainSlot\":" + String(activeTrainSlot) + ",";
  json += "\"trainSteps\":" + String(trainBufCount) + ",";
  json += "\"trainSec\":" + String(getTrainTotalSec(), 1) + ",";
  json += "\"trainStatus\":\"" + jsonEscape(trainStatusText) + "\",";
  json += "\"trainList\":\"" + jsonEscape(trainListSummary) + "\",";
  json += "\"slotCounts\":[" + String(savedSlotCounts[0]) + "," + String(savedSlotCounts[1]) + "," + String(savedSlotCounts[2]) + "],";
  json += "\"s\":[" + String(lineSensorVal[0]) + "," +
                      String(lineSensorVal[1]) + "," +
                      String(lineSensorVal[2]) + "," +
                      String(lineSensorVal[3]) + "," +
                      String(lineSensorVal[4]) + "]";
  json += "}";
  return json;
}

void handleStatus() {
  server.sendHeader("Connection", "close");
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(200, "application/json", buildStatusJson());
}

void handleAppControl() {
  server.sendHeader("Connection", "close");
  server.sendHeader("Access-Control-Allow-Origin", "*");

  if (!server.hasArg("cmd")) {
    server.send(400, "text/plain", "Missing cmd");
    return;
  }

  String cmd = server.arg("cmd");
  lastHeartbeat = millis();

  if (cmd == "PING") {
    server.send(200, "text/plain", "PONG");
    return;
  }

  if (cmd == "STATUS" || cmd == "GET_STATUS") {
    server.send(200, "application/json", buildStatusJson());
    return;
  }

  // Thực thi TỨC THÌ các lệnh đổi chế độ, dừng khẩn, tốc độ, PID, nâng hạ, Train và nguồn ECO (không chờ 12ms!)
  if (cmd == "S" || cmd == "SU" || cmd == "ESTOP" || cmd == "LINE_STOP" ||
      cmd == "LINE_ARRIVED" || cmd == "LINE_LIFT_GO" || cmd == "LINE_UNLOAD_GO" ||
      cmd == "U" || cmd == "D" || cmd == "FJU" || cmd == "FJD" ||
      cmd == "HOLD_U" || cmd == "HOLD_D" || cmd == "INV_FORK" ||
      cmd == "MODE_FORK" || cmd == "MODE_CRUISE" || cmd == "MODE_LINE" || cmd == "MODE_MAN" ||
      cmd.startsWith("SPEED:") || cmd.startsWith("LINE_SPEED:") || cmd.startsWith("TRIM:") ||
      cmd.startsWith("WHEEL_") || cmd.startsWith("KP:") || cmd.startsWith("KI:") || cmd.startsWith("KD:") ||
      cmd.startsWith("LINE_POL_") || cmd == "LINE_STEER_INV" ||
      cmd.startsWith("TRAIN_") || cmd.startsWith("POWER_") ||
      cmd.startsWith("HORN_") || cmd.startsWith("LIGHT") ||
      cmd.startsWith("CARGO") || cmd.startsWith("TUNE:")) {
    if (cmd == "S" || cmd == "ESTOP" || cmd == "LINE_STOP") {
      clearCommandQueue(); // Xóa mọi lệnh di chuyển cũ còn kẹt trong hàng đợi để không chạy lại sau khi Dừng!
    }
    processCommand(cmd);
    server.send(200, "text/plain", "OK");
    return;
  }

  enqueueCommand(cmd);
  server.send(200, "text/plain", "OK");
}

void handleWebRoot() {
  server.sendHeader("Connection", "close");
  String html = R"rawliteral(
  <!DOCTYPE html><html><head><meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1,user-select=no,maximum-scale=1">
  <title>AGV MECANUM FORKLIFT</title>
  <style>
    * { box-sizing: border-box; -webkit-touch-callout: none; -webkit-user-select: none; user-select: none; }
    body { font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
           background: #090d16; color: #00f0ff; text-align: center; padding: 10px; margin: 0; touch-action: manipulation; }
    h2 { color: #00f0ff; margin: 4px 0; font-size: 20px; text-shadow: 0 0 10px rgba(0,240,255,0.4); }
    .status-bar { font-size: 11px; color: #22c55e; margin-bottom: 8px; font-weight: bold; }
    .mode-switch { display: flex; justify-content: center; gap: 8px; max-width: 340px; margin: 0 auto 8px auto; }
    .btn-mode { flex: 1; padding: 10px 6px; border-radius: 8px; border: 1px solid #334155; background: #1e293b; color: #94a3b8; font-weight: bold; font-size: 12px; cursor: pointer; }
    .btn-mode.active-cruise { border-color: #00f0ff; background: #083344; color: #00f0ff; }
    .btn-mode.active-fork { border-color: #c084fc; background: #3b0764; color: #e9d5ff; }
    .btn { border: 1px solid #00f0ff; border-radius: 10px; background: #121824; color: #00f0ff;
           font-size: 14px; font-weight: bold; cursor: pointer; touch-action: none; transition: background 0.08s; }
    .btn:active { background: #00f0ff; color: #000; }
    .grid-move { display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; max-width: 320px; margin: 8px auto; }
    .btn-m { height: 52px; }
    .btn-fork-up { background: #166534; color: #fff; border: 1px solid #22c55e; height: 52px; font-size: 16px; font-weight: bold; width: 100%; margin: 6px auto; display: block; border-radius: 10px; touch-action: none; }
    .btn-fork-up:active { background: #22c55e; color: #000; }
    .btn-fork-dn { background: #1e40af; color: #fff; border: 1px solid #3b82f6; height: 52px; font-size: 16px; font-weight: bold; width: 100%; margin: 6px auto; display: block; border-radius: 10px; touch-action: none; }
    .btn-fork-dn:active { background: #3b82f6; color: #000; }
    .btn-stop { background: #991b1b; color: #fff; border: 1px solid #ef4444; height: 44px; font-size: 15px; font-weight: bold; width: 92%; max-width: 340px; margin: 8px auto; display: block; border-radius: 10px; }
    .card { background: #121824; border: 1px solid #1e293b; border-radius: 12px; padding: 10px; max-width: 340px; margin: 8px auto; }
    .radar-box { background: #050811; border: 1px solid #0284c7; border-radius: 8px; padding: 8px; margin-bottom: 8px; font-family: monospace; }
  </style>
  <script>
    function send(c) {
      fetch('/control?cmd=' + c).catch(function(){});
    }
    function setMode(m) {
      send(m);
      var bC = document.getElementById('bmCruise');
      var bF = document.getElementById('bmFork');
      if (m === 'MODE_CRUISE') {
        bC.className = 'btn-mode active-cruise';
        bF.className = 'btn-mode';
      } else {
        bC.className = 'btn-mode';
        bF.className = 'btn-mode active-fork';
      }
    }
    function bindControl(id, pressCmd, releaseCmd) {
      var el = document.getElementById(id);
      if(!el) return;
      var active = false;
      function handleStart(e) {
        if(e.cancelable) e.preventDefault();
        if(active) return;
        active = true;
        send(pressCmd);
      }
      function handleEnd(e) {
        if(e.cancelable) e.preventDefault();
        if(!active) return;
        active = false;
        send(releaseCmd);
      }
      if (window.PointerEvent) {
        el.addEventListener('pointerdown', handleStart);
        el.addEventListener('pointerup',   handleEnd);
        el.addEventListener('pointercancel', handleEnd);
        el.addEventListener('pointerleave',  handleEnd);
      } else {
        el.addEventListener('touchstart', handleStart, {passive: false});
        el.addEventListener('touchend',   handleEnd,   {passive: false});
        el.addEventListener('mousedown',  handleStart);
        el.addEventListener('mouseup',    handleEnd);
      }
    }
    window.onload = function() {
      bindControl('mFL', 'FL', 'S');
      bindControl('mF',  'F',  'S');
      bindControl('mFR', 'FR', 'S');
      bindControl('mSL', 'SL', 'S');
      bindControl('mSR', 'SR', 'S');
      bindControl('mBL', 'BL', 'S');
      bindControl('mB',  'B',  'S');
      bindControl('mBR', 'BR', 'S');
      bindControl('mTL', 'TL', 'S');
      bindControl('mTR', 'TR', 'S');
      bindControl('btnUp', 'U', 'SU');
      bindControl('btnDn', 'D', 'SU');
      setInterval(function(){
        fetch('/status').then(function(r){return r.json();}).then(function(j){
          var dTxt = (j.dist < 999) ? (j.dist + ' CM') : 'CHƯA CẮM CẢM BIẾN';
          document.getElementById('rdDist').innerText = '📡 HC-SR04: ' + dTxt + ' (Góc ' + j.servo + '°)';
          document.getElementById('rdLog').innerText = j.lineState || j.radarMsg || '';
          var cg = document.getElementById('cgStat');
          if (cg) {
            var stMap = {
              IDLE: '⚪ Chờ bắt đầu dò line',
              GOING: '🧭 Đang bám line & nhớ hành trình (' + (j.savedDist || 0).toFixed(2) + 'm)',
              WAIT_ARRIVE: '🏁 Đã tới điểm cuối -> Bấm [ĐẾN NƠI]',
              TURNING_PICK: '🔄 Đang quay từ từ 180° bắt line...',
              WAIT_LOAD: '📦 Đã quay 180°! Hãy xếp hàng & lái xỏ càng -> Bấm [NÂNG HÀNG]',
              LIFTING: '⬆️ Đang nâng tới D21 & bắt line về...',
              RETURNING: '🚚 Chở hàng bám line về đầu (' + (j.returnDist || 0).toFixed(2) + '/' + (j.savedDist || 0).toFixed(2) + 'm)',
              WAIT_UNLOAD: '🏁 Đã về điểm đầu -> Bấm [TRẢ HÀNG]',
              UNLOADING: '⬇️ Đang quay 180° / hạ D16 / rút 0,5m...',
              AVOID_OBS: '🚧 Đang né vật cản tìm lại line...'
            };
            cg.innerText = stMap[j.missionStage] || (j.lineState || '⚪ Chờ lệnh');
          }
          var fl = document.getElementById('fkLim');
          if (fl) fl.innerText = 'Hành trình: TRÊN(D21)=' + (j.limUp ? '🔴 CHẠM ĐỈNH' : '🟢 HỞ') + ' | DƯỚI(D16)=' + (j.limDn ? '🔴 CHẠM ĐÁY' : '🟢 HỞ');
          if (j.s && j.s.length === 5) {
            var eyes = j.s.map(function(v){ return v ? '■' : '□'; }).join(' ');
            document.getElementById('lnEyes').innerText = '5 Mắt: [ ' + eyes + ' ] | err=' + (j.err || 0);
          }
          if (j.trainStatus) document.getElementById('trStat').innerText = j.trainStatus;
          if (j.trainList) document.getElementById('trList').innerText = j.trainList;
          var btnEco = document.getElementById('btnEcoWeb');
          if (btnEco) {
            if (j.powerLevel === 0) btnEco.innerText = '⚡ MỨC 1: Đầu Dò Line siêu mạnh | Nâng hạ BT';
            else if (j.powerLevel === 2) btnEco.innerText = '🏗️ MỨC 3: Đầu Nâng Hạ siêu mạnh | Dò Line BT';
            else btnEco.innerText = '⚖️ MỨC 2: Cả 4 bánh quay lực ĐỀU NHAU (100%)';
          }
          var btnLt = document.getElementById('btnLightWeb');
          if (btnLt) {
            btnLt.innerText = j.light ? '💡 ĐÈN TRẮNG (D2): ĐANG BẬT' : '💡 BẬT / TẮT ĐÈN TRẮNG (D2)';
            btnLt.style.borderColor = j.light ? '#fde047' : '#38bdf8';
            btnLt.style.color       = j.light ? '#fde047' : '#38bdf8';
          }
        }).catch(function(){});
      }, 650);
    }
    var webTrainSlot = 1;
    function pickSlot(s) {
      webTrainSlot = s;
      send('TRAIN_INFO:' + s);
      for (var i=1;i<=3;i++) {
        var b = document.getElementById('sl'+i);
        if (b) b.style.borderColor = (i===s) ? '#fbbf24' : '#334155';
      }
    }
    function startLineWeb() {
      var spd = document.getElementById('lnSpd').value;
      send('LINE_START:0:' + spd + ':2:1');
    }
    function setPDWeb() {
      var kp = document.getElementById('lnKp').value;
      var ki = document.getElementById('lnKi').value;
      var kd = document.getElementById('lnKd').value;
      send('KP:' + kp);
      setTimeout(function(){ send('KI:' + ki); }, 55);
      setTimeout(function(){ send('KD:' + kd); }, 110);
    }
    function saveWheelWeb() {
      for (var i = 0; i < 4; i++) {
        (function(idx){
          var v = document.getElementById('wg' + idx).value;
          setTimeout(function(){ send('WHEEL_GAIN:' + idx + ':' + v); }, idx * 60);
        })(i);
      }
      alert('Đã lưu hệ số bù 4 bánh vào Flash!');
    }
  </script>
  </head><body>
    <h2>⚡ AGV MECANUM FORKLIFT ⚡</h2>
    <div class="status-bar">● TRAIN HYBRID (DÒ LINE + NÂNG HẠ) + PHANH VẬT CẢN BÍP-BÍP + CHUẨN 3KG</div>

    <div style="max-width:340px;margin:0 auto 6px auto">
      <button id="btnEcoWeb" class="btn" style="width:100%;padding:7px;font-size:11.5px;border-color:#22c55e;color:#4ade80" onclick="send('POWER_TOGGLE')">⚖️ MỨC 2: Cả 4 bánh quay lực ĐỀU NHAU (100%)</button>
      <div style="display:flex;gap:4px;margin-top:5px">
        <button class="btn" style="flex:1;padding:6px 0;font-size:10.5px;border-color:#38bdf8;color:#38bdf8" onclick="send('POWER_1')">M1: Line mạnh</button>
        <button class="btn" style="flex:1;padding:6px 0;font-size:10.5px;border-color:#22c55e;color:#4ade80" onclick="send('POWER_2')">M2: 4 Bánh đều</button>
        <button class="btn" style="flex:1;padding:6px 0;font-size:10.5px;border-color:#c084fc;color:#e9d5ff" onclick="send('POWER_3')">M3: Nâng mạnh</button>
      </div>
      <button id="btnLightWeb" class="btn" style="width:100%;margin-top:6px;padding:7px;font-size:12px;border-color:#38bdf8;color:#38bdf8" onclick="send('LIGHT_TOGGLE')">💡 BẬT / TẮT ĐÈN TRẮNG (D2)</button>
    </div>

    <div class="mode-switch">
      <button id="bmCruise" class="btn-mode active-cruise" onclick="setMode('MODE_CRUISE')">🚗 ĐẦU CẢM BIẾN (CRUISE)</button>
      <button id="bmFork" class="btn-mode" onclick="setMode('MODE_FORK')">🏗️ ĐẦU CẦN NÂNG (FORKLIFT)</button>
    </div>

    <div class="card">
      <div style="font-size:13px;color:#fbbf24;font-weight:bold;margin-bottom:6px">🎓 TRAIN HYBRID (DÒ LINE + TAY) &amp; PHÁT LẠI FLASH</div>
      <div style="display:flex;gap:6px;margin-bottom:6px">
        <button id="sl1" class="btn" style="flex:1;padding:6px 0;font-size:12px;border-color:#fbbf24" onclick="pickSlot(1)">Slot 1</button>
        <button id="sl2" class="btn" style="flex:1;padding:6px 0;font-size:12px;border-color:#334155" onclick="pickSlot(2)">Slot 2</button>
        <button id="sl3" class="btn" style="flex:1;padding:6px 0;font-size:12px;border-color:#334155" onclick="pickSlot(3)">Slot 3</button>
      </div>
      <div id="trStat" style="font-size:11px;color:#fde047;margin-bottom:4px">Sẵn sàng Train Hybrid &amp; Lưu chương trình</div>
      <div id="trList" style="font-size:10px;color:#94a3b8;background:#050811;padding:6px;border-radius:6px;margin-bottom:6px;font-family:monospace">Chưa có chương trình</div>
      <div style="display:flex;gap:6px;margin-bottom:6px">
        <button class="btn" style="flex:1;padding:8px 0;font-size:11.5px;border-color:#ef4444;color:#f87171" onclick="send('TRAIN_START:'+webTrainSlot)">🔴 Bắt đầu Train</button>
        <button class="btn" style="flex:1;padding:8px 0;font-size:11.5px;border-color:#00ff9d;color:#00ff9d" onclick="send('TRAIN_LINE_GO')">⚡ Tự Dò Line</button>
        <button class="btn" style="flex:0.8;padding:8px 0;font-size:11.5px;border-color:#38bdf8;color:#38bdf8" onclick="send('TRAIN_SAVE')">💾 Lưu</button>
      </div>
      <div style="display:flex;gap:6px">
        <button class="btn" style="flex:1.4;padding:10px 0;font-size:13px;background:#14532d;border-color:#22c55e;color:#fff" onclick="send('TRAIN_PLAY:'+webTrainSlot)">▶ CHẠY CHƯƠNG TRÌNH</button>
        <button class="btn" style="flex:0.8;padding:10px 0;font-size:13px;background:#7f1d1d;border-color:#ef4444;color:#fff" onclick="send('TRAIN_STOP')">⏹ DỪNG</button>
      </div>
    </div>

    <div class="card">
      <div style="font-size:13px;color:#00ff9d;font-weight:bold;margin-bottom:6px">🎯 DÒ LINE PID 3 KHÂU (P+I+D) 5 MẮT TCRT5000L</div>
      <div id="lnEyes" style="font-family:monospace;font-size:13px;color:#fde047;margin-bottom:6px">5 Mắt: [ □ □ □ □ □ ] | err=0</div>
      <div style="display:flex;gap:8px;margin-bottom:8px">
        <button class="btn" style="flex:1;padding:10px 0;border-color:#22c55e;color:#4ade80" onclick="startLineWeb()">▶ BẮT ĐẦU DÒ LINE</button>
        <button class="btn" style="flex:1;padding:10px 0;border-color:#ef4444;color:#f87171" onclick="send('LINE_STOP')">⏹ DỪNG LINE</button>
      </div>
      <div style="font-size:12px;color:#94a3b8">Tốc độ Dò Line: <b id="lnSpdVal" style="color:#00f0ff">35%</b></div>
      <input id="lnSpd" type="range" min="15" max="85" value="35" style="width:95%" oninput="document.getElementById('lnSpdVal').innerText=this.value+'%';send('LINE_SPEED:'+this.value)">
      <div style="display:flex;gap:4px;align-items:center;justify-content:center;margin-top:6px;font-size:11.5px">
        Kp:<input id="lnKp" type="number" value="58" step="1" style="width:44px;background:#090d16;color:#00ff9d;border:1px solid #334155;border-radius:6px;padding:4px;text-align:center">
        Ki:<input id="lnKi" type="number" value="4.5" step="0.5" style="width:44px;background:#090d16;color:#00ff9d;border:1px solid #334155;border-radius:6px;padding:4px;text-align:center">
        Kd:<input id="lnKd" type="number" value="24" step="1" style="width:44px;background:#090d16;color:#00ff9d;border:1px solid #334155;border-radius:6px;padding:4px;text-align:center">
        <button class="btn" style="padding:5px 8px;font-size:11.5px" onclick="setPDWeb()">Lưu PID</button>
        <button class="btn" style="padding:5px 6px;font-size:11.5px;border-color:#fbbf24;color:#fbbf24" onclick="send('LINE_STEER_INV')">Đảo lái</button>
      </div>
    </div>

    <div class="card">
      <div style="font-size:13px;color:#38bdf8;font-weight:bold;margin-bottom:6px">📡 RADAR SIÊU ÂM HC-SR04 & SERVO (D15)</div>
      <div class="radar-box">
        <div id="rdDist" style="font-size:16px;font-weight:bold;color:#00ff9d">📡 HC-SR04: -- CM (Góc 90°)</div>
        <div id="rdLog" style="font-size:11px;color:#94a3b8;margin-top:4px">Đang chờ dữ liệu...</div>
      </div>
      <div style="display:flex;gap:6px;margin-bottom:6px">
        <button class="btn" style="flex:1;padding:9px 0" onclick="send('SERVO:135')">⬅️ Trái 135°</button>
        <button class="btn" style="flex:1;padding:9px 0" onclick="send('SERVO:90')">⬆️ Thẳng 90°</button>
        <button class="btn" style="flex:1;padding:9px 0" onclick="send('SERVO:45')">➡️ Phải 45°</button>
      </div>
      <button class="btn" style="width:100%;padding:9px 0;border-color:#fbbf24;color:#fbbf24" onclick="send('SERVO_SCAN')">🔄 QUÉT RADAR 3 HƯỚNG (PHẢI - TRÁI - GIỮA)</button>
    </div>

    <div class="card">
      <div style="font-size:13px;color:#38bdf8;font-weight:bold;margin-bottom:6px">🕹️ ĐIỀU KHIỂN BÁNH XE TOÀN HƯỚNG</div>
      <div class="grid-move">
        <button id="mFL" class="btn btn-m">↖ Tiến-T</button>
        <button id="mF"  class="btn btn-m">▲ Tiến</button>
        <button id="mFR" class="btn btn-m">↗ Tiến-P</button>
        <button id="mSL" class="btn btn-m">◀ Trượt-T</button>
        <button onclick="send('S')" class="btn btn-m" style="background:#ef4444;color:#fff">■ DỪNG</button>
        <button id="mSR" class="btn btn-m">Trượt-P ▶</button>
        <button id="mBL" class="btn btn-m">↙ Lùi-T</button>
        <button id="mB"  class="btn btn-m">▼ Lùi</button>
        <button id="mBR" class="btn btn-m">↘ Lùi-P</button>
      </div>
      <div style="display:flex;justify-content:center;gap:10px;margin-top:6px">
        <button id="mTL" class="btn" style="padding:10px 18px">⟲ Xoay Trái</button>
        <button id="mTR" class="btn" style="padding:10px 18px">⟳ Xoay Phải</button>
      </div>
    </div>

    <div class="card">
      <div style="font-size:13px;color:#fbbf24;font-weight:bold;margin-bottom:6px">🔧 TEST &amp; BÙ TỐC ĐỘ TỪNG BÁNH (LƯU FLASH)</div>
      <div style="display:flex;gap:4px;margin-bottom:6px">
        <button class="btn" style="flex:1;padding:6px 0;font-size:10.5px" onclick="send('TEST_M0')">M0 BL<br>D12/13</button>
        <button class="btn" style="flex:1;padding:6px 0;font-size:10.5px" onclick="send('TEST_M1')">M1 BR<br>D27/14</button>
        <button class="btn" style="flex:1;padding:6px 0;font-size:10.5px" onclick="send('TEST_M2')">M2 FL<br>D26/25</button>
        <button class="btn" style="flex:1;padding:6px 0;font-size:10.5px" onclick="send('TEST_M3')">M3 FR<br>D33/32</button>
      </div>
      <div style="display:flex;gap:4px;align-items:center;justify-content:center;font-size:11px;margin-bottom:6px">
        M0:<input id="wg0" type="number" value="100" min="70" max="140" style="width:44px;background:#090d16;color:#00ff9d;border:1px solid #334155;border-radius:5px;padding:3px;text-align:center">
        M1:<input id="wg1" type="number" value="100" min="70" max="140" style="width:44px;background:#090d16;color:#00ff9d;border:1px solid #334155;border-radius:5px;padding:3px;text-align:center">
        M2:<input id="wg2" type="number" value="100" min="70" max="140" style="width:44px;background:#090d16;color:#00ff9d;border:1px solid #334155;border-radius:5px;padding:3px;text-align:center">
        M3:<input id="wg3" type="number" value="100" min="70" max="140" style="width:44px;background:#090d16;color:#00ff9d;border:1px solid #334155;border-radius:5px;padding:3px;text-align:center">
      </div>
      <div style="display:flex;gap:6px">
        <button class="btn" style="flex:1.3;padding:7px 0;font-size:11.5px;border-color:#22c55e;color:#4ade80" onclick="saveWheelWeb()">💾 Lưu bù 4 bánh (%)</button>
        <button class="btn" style="flex:0.8;padding:7px 0;font-size:11.5px" onclick="send('WHEEL_RESET')">Reset 100%</button>
      </div>
    </div>

    <div class="card">
      <div style="font-size:13px;color:#4ade80;font-weight:bold;margin-bottom:6px">🏗️ CƠ CẤU NÂNG HẠ HÀNG (BTS7960)</div>
      <div id="fkLim" style="font-size:11px;color:#94a3b8;margin-bottom:6px">Hành trình: TRÊN(D21)=-- | DƯỚI(D16)=--</div>
      <button id="btnUp" class="btn-fork-up">▲ NÂNG CÀNG LÊN (D19)</button>
      <button id="btnDn" class="btn-fork-dn">▼ HẠ CÀNG XUỐNG (D18)</button>
      <div style="display:flex;gap:8px;margin-top:6px">
        <button class="btn" style="flex:1;padding:10px 0" onclick="send('FJU')">⇡ Nhích Nâng (0.3s)</button>
        <button class="btn" style="flex:1;padding:10px 0" onclick="send('FJD')">⇣ Nhích Hạ (0.3s)</button>
      </div>
      <button class="btn" style="width:100%;margin-top:8px;padding:8px 0;border-color:#ef4444;color:#ef4444" onclick="send('SU')">■ DỪNG CÀNG NÂNG</button>
    </div>

    <div class="card">
      <div style="font-size:13px;color:#fbbf24;font-weight:bold;margin-bottom:6px">📦 TỰ HÀNH NHỚ HÀNH TRÌNH (ĐẾN NƠI → NÂNG → TRẢ)</div>
      <div id="cgStat" style="font-size:11px;color:#fde047;margin-bottom:6px">⚪ Chờ bắt đầu dò line</div>
      <div style="display:flex;gap:6px;margin-bottom:6px">
        <button class="btn" style="flex:1;padding:11px 0;font-size:12.5px;border-color:#38bdf8;color:#38bdf8" onclick="send('LINE_ARRIVED')">📍 ĐẾN NƠI</button>
        <button class="btn" style="flex:1;padding:11px 0;font-size:12.5px;border-color:#22c55e;color:#4ade80" onclick="send('LINE_LIFT_GO')">⬆️ NÂNG HÀNG</button>
        <button class="btn" style="flex:1;padding:11px 0;font-size:12.5px;border-color:#fbbf24;color:#fbbf24" onclick="send('LINE_UNLOAD_GO')">⬇️ TRẢ HÀNG</button>
      </div>
      <button class="btn" style="width:100%;padding:7px 0;font-size:12px;border-color:#ef4444;color:#ef4444" onclick="send('CARGO_CANCEL')">✖ Hủy nhiệm vụ</button>
    </div>

    <button class="btn-stop" onclick="send('ESTOP')">🚨 DỪNG KHẨN CẤP (E-STOP)</button>
  </body></html>
  )rawliteral";
  server.send(200, "text/html", html);
}

// -----------------------------------------------------------------------------
// 11. KHỞI TẠO HỆ THỐNG (KHÓA CHÂN MOTOR SỚM NHẤT TRONG constructor(101) + initVariant + SETUP)
// -----------------------------------------------------------------------------
static void lockAllMotorPinsLowImmediate() {
  const int bootLowPins[] = {
    MOTOR_FOMEX_L_IN1, MOTOR_FOMEX_L_IN2,
    MOTOR_FOMEX_R_IN3, MOTOR_FOMEX_R_IN4,
    MOTOR_SENS_L_IN5,  MOTOR_SENS_L_IN6,
    MOTOR_SENS_R_IN7,  MOTOR_SENS_R_IN8,
    FORK_UP_PIN, FORK_DOWN_PIN, BUZZER_PIN, LIGHT_PIN
  };
  for (int i = 0; i < (int)(sizeof(bootLowPins) / sizeof(bootLowPins[0])); i++) {
    gpio_num_t g = (gpio_num_t)bootLowPins[i];
    if (rtc_gpio_is_valid_gpio(g)) rtc_gpio_deinit(g);
    gpio_reset_pin(g);
    gpio_pullup_dis(g);
    gpio_pulldown_en(g);
    gpio_set_direction(g, GPIO_MODE_OUTPUT);
    gpio_set_level(g, 0);
  }
}

// Chạy NGAY TRONG quá trình khởi động C++ (trước cả app_main / FreeRTOS / setup) để cắt tối đa xung trên GPIO14 (MTMS)
__attribute__((constructor(101))) static void earlyBootLockMotors(void) {
  lockAllMotorPinsLowImmediate();
}

extern "C" void initVariant(void) {
  lockAllMotorPinsLowImmediate();
}

void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);

  initAllChannels();
  stopAllMotors();
  stopForklift();

  hardLockPinLow(BUZZER_PIN);
  hardLockPinLow(LIGHT_PIN);
  gpio_pulldown_dis((gpio_num_t)LIGHT_PIN);
  gpio_set_drive_capability((gpio_num_t)LIGHT_PIN, GPIO_DRIVE_CAP_3);
  pinMode(LIGHT_PIN, OUTPUT);
  digitalWrite(LIGHT_PIN, LOW);

  configureSonarPins();
  configureLinePins();
  configureForkLimitPins();

  Serial.begin(115200);
  delay(100);

  Serial.println("\n=======================================================");
  Serial.println("  AGV FORKLIFT - BÁM BĂNG DÍNH ĐEN & RADAR CHỐNG VA CHẠM");
  Serial.println("=======================================================");

  setServoAngle(90, 300);

  // Nạp các chương trình đã Train & hệ số bù 4 bánh từ bộ nhớ Flash NVS
  loadWheelGainsFromFlash();
  loadConfigFromFlash();
  refreshSavedSlotCounts();
  loadTrainSlotFromFlash(1);
  currentSpeed = calculatePWM(currentSpeedPercent);

  currentDistanceCm = 999;
  distCenter = 999;
  distLeft = 999;
  distRight = 999;
  lastRadarLog = "";

  WiFi.mode(WIFI_AP);
  WiFi.softAP(ssid, password, 1, 0, 4);
  esp_wifi_set_ps(WIFI_PS_NONE);
  // Công suất phát Wi-Fi 17dBm: tầm phủ sóng cực mạnh, chống nhiễu xuyên tường trong hội trường/phòng thí nghiệm
  WiFi.setTxPower(WIFI_POWER_17dBm);
  WiFi.setSleep(false);

  server.on("/", handleWebRoot);
  server.on("/control", handleAppControl);
  server.on("/status", handleStatus);
  server.on("/start", []() {
    server.sendHeader("Connection", "close");
    startAutoLine(0.0f, lineSpeedPercent);
    server.send(200, "text/plain", "Started");
  });
  server.on("/stop", []() {
    server.sendHeader("Connection", "close");
    stopAutoLine("Dừng từ /stop");
    server.send(200, "text/plain", "Stopped");
  });
  server.on("/speed", []() {
    server.sendHeader("Connection", "close");
    if (server.hasArg("value")) {
      int v = constrain(server.arg("value").toInt(), 15, 255);
      // Hỗ trợ cả kiểu % (15..100) lẫn kiểu PWM trực tiếp (101..255) như code mẫu!
      lineSpeedPercent = (v <= 100) ? v : map(v, 100, 255, 15, 100);
      currentSpeedPercent = lineSpeedPercent;
      currentSpeed = calculatePWM(lineSpeedPercent);
    }
    server.send(200, "text/plain", "Speed=" + String(lineSpeedPercent) + "%");
  });
  server.on("/kp", []() {
    server.sendHeader("Connection", "close");
    if (server.hasArg("value")) { lineKp = constrain(server.arg("value").toFloat(), 5.0f, 120.0f); markCfgDirty(); }
    server.send(200, "text/plain", "Kp=" + String(lineKp, 1));
  });
  server.on("/ki", []() {
    server.sendHeader("Connection", "close");
    if (server.hasArg("value")) {
      lineKi = constrain(server.arg("value").toFloat(), 0.0f, 50.0f);
      lineIntegral = 0.0f;
      markCfgDirty();
    }
    server.send(200, "text/plain", "Ki=" + String(lineKi, 2));
  });
  server.on("/kd", []() {
    server.sendHeader("Connection", "close");
    if (server.hasArg("value")) { lineKd = constrain(server.arg("value").toFloat(), 0.0f, 120.0f); markCfgDirty(); }
    server.send(200, "text/plain", "Kd=" + String(lineKd, 1));
  });
  server.on("/ping", []() {
    server.sendHeader("Connection", "close");
    server.send(200, "text/plain", "PONG");
  });
  server.begin();

  lastHeartbeat = millis();
  readLineSensors();
  long initDist = readUltrasonicDistance();
  currentDistanceCm = initDist;
  resetSonarFilter(initDist);
  triggerShortBeep(150); // Bíp 1 tiếng ngắn báo hiệu ESP32 đã khởi động thành công vào code!
  Serial.printf("[WI-FI] Soft-AP Sẵn Sàng: %s\n", ssid);
  Serial.printf("[WEB UI] Địa chỉ IP: http://%s/\n", WiFi.softAPIP().toString().c_str());
  Serial.printf("[PID LINE] Kp=%.1f | Ki=%.2f | Kd=%.1f | Speed=%d%%\n", lineKp, lineKi, lineKd, lineSpeedPercent);
  Serial.printf("[WHEEL] Hệ số bù: M0=%.0f%% | M1=%.0f%% | M2=%.0f%% | M3=%.0f%%\n",
                wheelGain[0] * 100.0f, wheelGain[1] * 100.0f,
                wheelGain[2] * 100.0f, wheelGain[3] * 100.0f);
  Serial.printf("[5 MẮT TCRT5000L] RAW=[%d %d %d %d %d] | DET=[%d %d %d %d %d] | HC-SR04=%ld cm\n",
                lineRawVal[0], lineRawVal[1], lineRawVal[2], lineRawVal[3], lineRawVal[4],
                lineSensorVal[0], lineSensorVal[1], lineSensorVal[2], lineSensorVal[3], lineSensorVal[4],
                currentDistanceCm);
  Serial.printf("[HÀNH TRÌNH] TRÊN(D%d)=%s | DƯỚI(D%d)=%s | LINE S3=GPIO%d(SP)\n\n",
                FORK_LIMIT_UP_PIN, forkLimitUpHit ? "CHẠM" : "HỞ",
                FORK_LIMIT_DOWN_PIN, forkLimitDownHit ? "CHẠM" : "HỞ",
                LINE_S3_PIN);
}

// -----------------------------------------------------------------------------
// 12. VÒNG LẶP CHÍNH (LOOP)
// -----------------------------------------------------------------------------
void loop() {
  server.handleClient();

  bool hasPendingCmd = hasQueuedCommand();
  if (hasPendingCmd && (millis() - cmdQueueTime[cmdQueueHead] >= WIFI_TX_GUARD_MS)) {
    String cmdToRun = cmdQueue[cmdQueueHead];
    cmdQueueHead = (cmdQueueHead + 1) % CMD_QUEUE_SIZE;
    processCommand(cmdToRun);
    hasPendingCmd = hasQueuedCommand();
  }

  unsigned long now = millis();

  // 1. ĐO SIÊU ÂM HC-SR04 KÈM BỘ LỌC TRUNG VỊ 3 MẪU (KHỬ 100% NHIỄU EMI MOTOR):
  // Tắt pulseIn() CHỈ khi xoay tại chỗ (quay 180°, căn tâm S3); mọi pha chạy tiến né vật cản & tìm line VẪN BẬT HC-SR04 siêu nhanh (3.5ms) chống đâm tường 100%!
  bool skipSonarForLine = isAutoLineRunning &&
                          (lineState == LINE_TURN_180_PICKUP || lineState == LINE_TURN_180_UNLOAD ||
                           lineState == LINE_OBS_S_ALIGN || lineState == LINE_RETURN_ACQUIRE);
  bool inPDLine = (isAutoLineRunning && (lineState == LINE_FOLLOWING ||
                                         lineState == LINE_OBS_ARC_OUT ||
                                         lineState == LINE_OBS_BUG2_PASS ||
                                         lineState == LINE_OBS_S_RETURN)) ||
                  (isTraining && isTrainLineRecActive) ||
                  (isTrainPlaying && trainPlayIdx < trainBufCount && String(trainBuf[trainPlayIdx].cmd) == "LINE");
  unsigned long sonarInterval = inPDLine ? 55 : 45;
  unsigned long sonarTimeout  = inPDLine ? 3500 : 14000;
  if (!hasPendingCmd && !skipSonarForLine && (now - lastSonarCheckTime >= sonarInterval)) {
    lastSonarCheckTime = now;
    long rawPing = readSinglePingCm(sonarTimeout);
    currentDistanceCm = pushSonarMedianSample(rawPing);

    // Cập nhật cờ vật cản HC-SR04 cho hiển thị trạng thái (Hysteresis: <= 28cm bật, >= 32cm tắt)
    // Chỉ phục vụ hiển thị & chế độ tự hành — KHÔNG phanh/chặn khi người dùng đang lái thủ công!
    if (currentDistanceCm >= 4 && currentDistanceCm <= OBSTACLE_STOP_CM) {
      if (manualObsConfirmCount < 10) manualObsConfirmCount++;
      if (manualObsConfirmCount >= 2) {
        isObstacleDetected = true;
      }
    } else if (currentDistanceCm >= 32) {
      manualObsConfirmCount = 0;
      isObstacleDetected = false;
    }
  }

  // 2. CẬP NHẬT BỘ DÒ BĂNG DÍNH ĐEN & QUÉT 3 HƯỚNG NÉ VẬT CẢN
  updateAutoLineEngine();

  static unsigned long lastIdleTelemetryMs = 0;
  if (!isAutoLineRunning && (now - lastIdleTelemetryMs >= 1500)) {
    lastIdleTelemetryMs = now;
    Serial.printf("[ESP32 LIVE] 5-MẮT RAW:[%d %d %d %d %d] DET:[%d %d %d %d %d] | LIM[U:%d D:%d] | HC-SR04:%ldcm | PID(Kp=%.0f,Ki=%.1f,Kd=%.0f) | Mode:%s\n",
                  lineRawVal[0], lineRawVal[1], lineRawVal[2], lineRawVal[3], lineRawVal[4],
                  lineSensorVal[0], lineSensorVal[1], lineSensorVal[2], lineSensorVal[3], lineSensorVal[4],
                  forkLimitUpHit ? 1 : 0, forkLimitDownHit ? 1 : 0,
                  currentDistanceCm, lineKp, lineKi, lineKd,
                  isForkliftMode ? "NANG_HA" : "DIEU_KHIEN");
  }

  // 2B. CẬP NHẬT TRAIN HYBRID (GHI TỰ DÒ LINE / TỰ BẮT LINE + PHÁT LẠI + PHANH VẬT CẢN BÍP-BÍP)
  updateTrainRecordingEngine();
  updateTrainPlaybackEngine();
  updateBuzzerAlarm();
  updateStatusLight();
  saveConfigIfNeeded();

  // 3. CẬP NHẬT XUNG ĐỘNG CƠ 4 BÁNH & KHỞI ĐỘNG MỀM CÀNG NÂNG BTS7960
  updateMotionRamping();
  updateForkliftRamping();

  // 4. KIỂM TRA BẢO VỆ CÀNG NÂNG BTS7960
  if (isForkMoving) {
    unsigned long nowFork = millis();
    if (forkJogUntil != 0 && nowFork >= forkJogUntil) {
      stopForklift();
    } else if (nowFork - forkStartTime > FORK_MAX_RUN_MS) {
      Serial.println("[BẢO VỆ] Quá 35s -> Tự ngắt nâng hạ!");
      stopForklift();
    }
  } else {
    applyForkPwmRaw(0, 0);
  }

  if (Serial.available() > 0) {
    char ch = Serial.read();
    if (ch == 'w' || ch == 'W') processCommand("F");
    else if (ch == 's' || ch == 'S') processCommand("B");
    else if (ch == 'a' || ch == 'A') processCommand("SL");
    else if (ch == 'd' || ch == 'D') processCommand("SR");
    else if (ch == 'q' || ch == 'Q') processCommand("TL");
    else if (ch == 'e' || ch == 'E') processCommand("TR");
    else if (ch == ' ' || ch == 'x' || ch == 'X') processCommand("S");
    else if (ch == 'u' || ch == 'U') processCommand("U");
    else if (ch == 'j' || ch == 'J') processCommand("D");
    else if (ch == 'k' || ch == 'K') processCommand("SU");
    else if (ch == 'l' || ch == 'L') processCommand("LINE_START:0:65");
    else if (ch == 'p' || ch == 'P') processCommand("LINE_STOP");
    else if (ch == 'm' || ch == 'M') processCommand("TEST_WHEELS");
    else if (ch == '1') processCommand("SERVO_RIGHT");
    else if (ch == '2') processCommand("SERVO_CENTER");
    else if (ch == '3') processCommand("SERVO_LEFT");
    else if (ch == 'r' || ch == 'R') processCommand("SERVO_SCAN");
    else if (ch == 't' || ch == 'T') processCommand("INV_FORK");
  }

  if ((!isAutoLineRunning || isWaitingManualStage()) && !isTrainPlaying && currentMotion != "S" && (millis() - lastHeartbeat > WATCHDOG_TIMEOUT)) {
    stopAllMotors();
    currentMotion = "S";
    stopForklift();
  }
}
