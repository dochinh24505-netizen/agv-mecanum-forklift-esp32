/*
 * =============================================================================
 * ĐỒ ÁN 2: HỆ THỐNG ĐIỀU KHIỂN XE AGV MECANUM FORKLIFT
 * PHIÊN BẢN CHuyên SÂU: BÁM BĂNG DÍNH ĐEN 5 MẮT + RADAR HC-SR04 CHỐNG VA CHẠM
 * =============================================================================
 * 1. BÁM BĂNG DÍNH ĐEN (TCRT5000L 5 MẮT: D34, D35, D21, D22, D23):
 *    - Tự động nhận diện chuẩn mức logic băng dính đen (Mặc định TCRT5000L:
 *      Băng dính đen = HIGH (1), Nền gạch/trắng = LOW (0), kèm thuật toán tự
 *      nhận diện nhóm thiểu số 1-2 mắt đè vạch để không bao giờ bị ngược).
 *    - Khi lệch sang mắt S2/S1 (Trái) hoặc S4/S5 (Phải), xe xoay tâm tại chỗ
 *      đưa mắt giữa S3 (D21) về đúng băng dính đen rồi mới tiến -> Không bao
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
#include <esp_wifi.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"
#include "driver/gpio.h"

#if __has_include(<esp_arduino_version.h>)
  #include <esp_arduino_version.h>
#endif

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
#define MOTOR_FOMEX_L_IN1 13 // Motor 0 (bl): GPIO13 Tiến, GPIO12 Lùi
#define MOTOR_FOMEX_L_IN2 12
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

// Cảm biến Siêu âm HC-SR04 & Động cơ Servo Quét Radar
#define TRIG_PIN   5  // GPIO5
#define ECHO_PIN   17 // GPIO17 (qua chia áp)
#define SERVO_PIN  15 // GPIO15

// Cảm biến Dò Line 5 Mắt TCRT5000L
#define LINE_S1_PIN 34 // OUT1 – Trái ngoài (GPIO34)
#define LINE_S2_PIN 35 // OUT2 – Trái giữa  (GPIO35)
#define LINE_S3_PIN 21 // OUT3 – Chính giữa (GPIO21)
#define LINE_S4_PIN 22 // OUT4 – Phải giữa  (GPIO22)
#define LINE_S5_PIN 23 // OUT5 – Phải ngoài (GPIO23)

const int LINE_PINS[5] = {LINE_S1_PIN, LINE_S2_PIN, LINE_S3_PIN, LINE_S4_PIN, LINE_S5_PIN};

// Chân phụ trợ khóa 0V
#define BUZZER_PIN 4
#define LIGHT_PIN  2

// -----------------------------------------------------------------------------
// 3. QUẢN LÝ XUNG PWM 4 BÁNH XE (CHỐNG SẬP NGUỒN BMS) & SERVO 50Hz
// -----------------------------------------------------------------------------
const int PWM_FREQ     = 1000;
const int PWM_RES_BITS = 8;

const int MOTOR_PWM_CH[4][2] = {
  {0, 1}, // Motor 0 (bl)
  {2, 3}, // Motor 1 (br)
  {4, 5}, // Motor 2 (fl)
  {6, 7}  // Motor 3 (fr)
};

const int SERVO_PWM_CH       = 10;
const int SERVO_PWM_FREQ     = 50;
const int SERVO_PWM_RES_BITS = 16;

int actualMotorSpeed[4] = {0, 0, 0, 0};
int targetMotorSpeed[4] = {0, 0, 0, 0};
int motorDir[4]         = {0, 0, 0, 0};
int lastPhysicalDir[4]  = {0, 0, 0, 0};
unsigned long lastSpinTime[4]       = {0, 0, 0, 0};
unsigned long motorDeadTimeUntil[4] = {0, 0, 0, 0};

const int START_MIN_PWM               = 58;
const int RAMP_STEP_UP                = 14;
const int RAMP_STEP_DOWN              = 55;
const unsigned long REV_DEADTIME_MS   = 85;
const unsigned long INERTIA_MEMORY_MS = 280;

float trimLeft  = 0.88f;
float trimRight = 1.00f;

int calculatePWM(int percent) {
  percent = constrain(percent, 20, 100);
  if (percent <= 40) return map(percent, 20, 40, 108, 125);
  else if (percent <= 70) return map(percent, 40, 70, 125, 155);
  else return map(percent, 70, 100, 155, 190);
}

int currentSpeed = 155;
String currentMotion = "S";
unsigned long lastHeartbeat = 0;
const unsigned long WATCHDOG_TIMEOUT = 10000;

String pendingCommand = "";
bool hasPendingCommand = false;
unsigned long cmdReceivedTime = 0;
const unsigned long WIFI_TX_GUARD_MS = 12;

// Trạng thái Chế độ lái & Càng nâng BTS7960
bool isForkliftMode = false;
bool isForkInverted = false;
unsigned long forkStartTime = 0;
bool isForkMoving = false;
int currentForkDir = 0;
unsigned long forkJogUntil = 0;
const unsigned long FORK_MAX_RUN_MS = 12000;
const unsigned long FORK_JOG_MS     = 300;

// -----------------------------------------------------------------------------
// 4. BIẾN TRẠNG THÁI RADAR HC-SR04, SERVO & DÒ LINE BĂNG DÍNH ĐEN 5 MẮT
// -----------------------------------------------------------------------------
int currentServoAngle   = 90;
long currentDistanceCm  = 999;
long distLeft           = 999;
long distCenter         = 999;
long distRight          = 999;
bool isObstacleDetected = false;
int obstacleConfirmCount = 0;

unsigned long lastSonarCheckTime = 0;
unsigned long sonarHistorySeq    = 0;
String lastRadarLog = "";

// Ngưỡng phát hiện vật cản cực nhạy để xe dừng sớm không bao giờ chạm tường
const long OBSTACLE_STOP_CM  = 28; // <= 28cm là dừng ngay lập tức
const long OBSTACLE_CLEAR_CM = 34; // >= 34cm mới coi là hướng trống an toàn

enum AutoLineState {
  LINE_IDLE = 0,
  LINE_FOLLOWING,         // Đang bám băng dính đen
  LINE_WAIT_ON_LINE,      // Đang chờ đặt xe lên băng dính đen
  LINE_OBS_STOP_WAIT,     // Gặp vật cản -> Dừng lại 1 nhịp (450ms)
  LINE_OBS_SCAN_3WAY,     // Servo quét 1 vòng: Phải -> Trái -> Giữa
  LINE_OBS_SURROUND_BACK, // Bao quanh đều vướng -> Lùi xe lại (650ms)
  LINE_OBS_SURROUND_WAIT, // Dừng 1 nhịp sau khi lùi rồi quét lại
  LINE_OBS_PRE_TURN_BACK, // Lùi nhẹ 1 nhịp (300ms) trước khi rẽ để không quệt mũi xe
  LINE_OBS_PRE_TURN_WAIT, // Nghỉ 250ms sau khi lùi nhẹ
  LINE_OBS_TURN_OUT,      // Xoay đầu sang hướng trống (Phải hoặc Trái)
  LINE_OBS_BYPASS_FWD,    // Đi thẳng qua vật cản (vẫn bắn HC-SR04 liên tục)
  LINE_OBS_TURN_IN,       // Xoay đầu hướng ngược lại về phía băng dính đen
  LINE_OBS_FIND_LINE      // Tiến chậm tìm lại băng dính đen (vẫn bắn HC-SR04 liên tục)
};

AutoLineState lineState = LINE_IDLE;
bool isAutoLineRunning = false;
bool lineObstacleAvoidEnabled = true;

// Polarity: Trên mạch TCRT5000L, khi đè lên băng dính đen (hấp thụ tia hồng ngoại)
// thường xuất mức HIGH (1), nền gạch trắng phản xạ tia xuất mức LOW (0).
// Chế độ 2 (Tự động - Mặc định) sẽ tự nhận diện vạch băng dính đen (nhóm thiểu số 1-2 mắt)
// nên dù mạch của bạn xuất HIGH hay LOW cho băng dính đen đều bắt chuẩn 100%!
int linePolarityMode = 2; // 0: Đen=LOW(0), 1: Đen=HIGH(1), 2: Tự động (Mặc định)
bool activeBlackIsHigh = true;
bool lineSteerInverted = false;

int lineSensorVal[5] = {0, 0, 0, 0, 0}; // 1 = Đang đè lên băng dính đen, 0 = Nền sàn
int lineRawVal[5]    = {0, 0, 0, 0, 0};
int lastLineDeviation = 0; // -2 (S1), -1 (S2), 0 (S3 Giữa), +1 (S4), +2 (S5)
unsigned long lastLineSeenTime = 0;
unsigned long lineStateStartTime = 0;
unsigned long lastLineSampleTime = 0;

int lineSpeedPercent = 50; // Tốc độ chuẩn bám băng dính đen ổn định nhất
float lineTargetMeters = 0.0f;
float lineTraveledMeters = 0.0f;
unsigned long lastMeterUpdateTime = 0;
int avoidDirection = 1; // 1 = Phải, -1 = Trái
int surroundBackRetries = 0;
String lineStatusText = "Sẵn sàng bám băng dính đen";

// -----------------------------------------------------------------------------
// 5. CÁC HÀM CƠ BẢN VÀ KHỞI TẠO PHẦN CỨNG
// -----------------------------------------------------------------------------
void hardLockPinLow(int pin) {
  if (pin < 0 || pin >= 40) return;
  gpio_pullup_dis((gpio_num_t)pin);
  gpio_pulldown_en((gpio_num_t)pin);
  gpio_set_direction((gpio_num_t)pin, GPIO_MODE_OUTPUT);
  gpio_set_level((gpio_num_t)pin, 0);
  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);
  gpio_set_level((gpio_num_t)pin, 0);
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

void smartDelay(unsigned long ms) {
  unsigned long start = millis();
  while (millis() - start < ms) {
    server.handleClient();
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
  hardLockPinLow(FORK_UP_PIN);
  hardLockPinLow(FORK_DOWN_PIN);

  for (int i = 0; i < 4; i++) {
    for (int p = 0; p < 2; p++) {
      int pin = MOTOR_PINS[i][p];
      int ch  = MOTOR_PWM_CH[i][p];
      hardLockPinLow(pin);
      #if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
        ledcAttach(pin, PWM_FREQ, PWM_RES_BITS);
        ledcWrite(pin, 0);
      #else
        ledcSetup(ch, PWM_FREQ, PWM_RES_BITS);
        ledcAttachPin(pin, ch);
        ledcWrite(ch, 0);
      #endif
    }
  }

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

// Đọc siêu âm HC-SR04 siêu nhạy (bắt được cả vật cản sát < 2cm, không bị điểm mù)
long readSinglePingCm() {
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

  long duration = pulseIn(ECHO_PIN, HIGH, 15000); // Timeout 15ms (~255cm)

  // Nếu vật cản sát mặt cảm biến (< 2cm, duration từ 15..114us) -> trả về 2cm (KHÔNG trả về 999!)
  if (duration >= 15 && duration < 115) {
    return 2;
  }
  if (duration >= 115 && duration <= 14800) {
    long dist = (duration * 34) / 2000;
    return constrain(dist, 2, 250);
  }
  return 999;
}

long readUltrasonicDistance() {
  long d1 = readSinglePingCm();
  // Nếu phát hiện vật cản gần (<= 35cm), đo bồi thêm 1 nhịp cực nhanh để lấy số đo chắc chắn nhất
  if (d1 <= 35) {
    delayMicroseconds(1500);
    long d2 = readSinglePingCm();
    if (d2 < 999) return min(d1, d2);
  }
  return d1;
}

// Đo kỹ 1 hướng khi Servo dừng lại quét (lấy giá trị nhỏ nhất của 2 lần bắn sóng để không sót tường)
long readScannedDirectionDistance() {
  long a = readSinglePingCm();
  smartDelay(25);
  long b = readSinglePingCm();
  return min(a, b);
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
  if (distLeft >= 999 && distCenter >= 999 && distRight >= 999) {
    advice = "⚠️ CHƯA CẮM CẢM BIẾN HC-SR04 (D5/D17)";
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
                 String(distRight < 999 ? String(distRight) + "cm" : "Trống") +
                 " | T:" + String(distLeft < 999 ? String(distLeft) + "cm" : "Trống") +
                 " | G:" + String(distCenter < 999 ? String(distCenter) + "cm" : "Trống") +
                 " -> " + advice;
  Serial.println(lastRadarLog);
}

// -----------------------------------------------------------------------------
// 6. ĐIỀU KHIỂN ĐỘNG CƠ 4 BÁNH XE MECANUM
// -----------------------------------------------------------------------------
void applyHardwarePWM(int idx, int dir, int pwmVal) {
  pwmVal = constrain(pwmVal, 0, 255);
  int chFwd = MOTOR_PWM_CH[idx][0];
  int chRev = MOTOR_PWM_CH[idx][1];

  #if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    int pinFwd = MOTOR_PINS[idx][0];
    int pinRev = MOTOR_PINS[idx][1];
    if (dir > 0 && pwmVal > 0) {
      ledcWrite(pinRev, 0);
      delayMicroseconds(15);
      ledcWrite(pinFwd, pwmVal);
      lastPhysicalDir[idx] = 1;
      lastSpinTime[idx] = millis();
    } else if (dir < 0 && pwmVal > 0) {
      ledcWrite(pinFwd, 0);
      delayMicroseconds(15);
      ledcWrite(pinRev, pwmVal);
      lastPhysicalDir[idx] = -1;
      lastSpinTime[idx] = millis();
    } else {
      ledcWrite(pinFwd, 0);
      ledcWrite(pinRev, 0);
    }
  #else
    if (dir > 0 && pwmVal > 0) {
      ledcWrite(chRev, 0);
      delayMicroseconds(15);
      ledcWrite(chFwd, pwmVal);
      lastPhysicalDir[idx] = 1;
      lastSpinTime[idx] = millis();
    } else if (dir < 0 && pwmVal > 0) {
      ledcWrite(chFwd, 0);
      delayMicroseconds(15);
      ledcWrite(chRev, pwmVal);
      lastPhysicalDir[idx] = -1;
      lastSpinTime[idx] = millis();
    } else {
      ledcWrite(chFwd, 0);
      ledcWrite(chRev, 0);
    }
  #endif
}

void stopAllMotors() {
  for (int i = 0; i < 4; i++) {
    if (actualMotorSpeed[i] > 0) {
      lastSpinTime[i] = millis();
    }
    targetMotorSpeed[i] = 0;
    actualMotorSpeed[i] = 0;
    motorDir[i] = 0;
    applyHardwarePWM(i, 0, 0);
  }
}

void updateMotionRamping() {
  static unsigned long lastRampTime = 0;
  unsigned long now = millis();
  // Khi đang dò line, chu kỳ cập nhật nhanh hơn (10ms) để xe bắt băng dính đen nhạy tức thì
  unsigned long interval = isAutoLineRunning ? 10 : 16;
  if (now - lastRampTime < interval) return;
  lastRampTime = now;

  int stepUp = isAutoLineRunning ? 28 : RAMP_STEP_UP;

  for (int i = 0; i < 4; i++) {
    if (now < motorDeadTimeUntil[i]) {
      actualMotorSpeed[i] = 0;
      applyHardwarePWM(i, 0, 0);
      continue;
    }

    if (targetMotorSpeed[i] == 0 || motorDir[i] == 0) {
      if (actualMotorSpeed[i] > 0) {
        actualMotorSpeed[i] = 0;
        applyHardwarePWM(i, 0, 0);
      }
    } else if (actualMotorSpeed[i] < targetMotorSpeed[i]) {
      if (actualMotorSpeed[i] < START_MIN_PWM) {
        actualMotorSpeed[i] = min(START_MIN_PWM, targetMotorSpeed[i]);
      } else {
        actualMotorSpeed[i] = min(actualMotorSpeed[i] + stepUp, targetMotorSpeed[i]);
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

  // Khi dò line ở tốc độ vừa phải, deadtime ngắn hơn (30ms) để xoay tâm bắt vạch đen ngay lập tức
  unsigned long revDead = isAutoLineRunning ? 30 : REV_DEADTIME_MS;
  unsigned long stagger = isAutoLineRunning ? 5  : 14;

  for (int i = 0; i < 4; i++) {
    int newDir = dirs[i];
    int reqSpd = min(spds[i], 195);
    if (isForkMoving) reqSpd = min(reqSpd, 130);

    if (newDir == 0 || reqSpd <= 0) {
      if (actualMotorSpeed[i] > 0) lastSpinTime[i] = now;
      targetMotorSpeed[i] = 0;
      actualMotorSpeed[i] = 0;
      motorDir[i] = 0;
      applyHardwarePWM(i, 0, 0);
    } else {
      bool isReversingActive = (motorDir[i] != 0 && motorDir[i] != newDir && actualMotorSpeed[i] > 0);
      bool isReversingInertia = (lastPhysicalDir[i] != 0 && lastPhysicalDir[i] != newDir &&
                                 (now - lastSpinTime[i] < INERTIA_MEMORY_MS));

      if (isReversingActive || isReversingInertia) {
        actualMotorSpeed[i] = 0;
        applyHardwarePWM(i, 0, 0);
        motorDeadTimeUntil[i] = now + revDead + (i * stagger);
      } else if (actualMotorSpeed[i] == 0 && targetMotorSpeed[i] == 0) {
        motorDeadTimeUntil[i] = now + (i * stagger);
      }

      motorDir[i] = newDir;
      int calcSpd = reqSpd;
      if (i == 0 || i == 2) calcSpd = (int)(calcSpd * trimLeft);
      else calcSpd = (int)(calcSpd * trimRight);
      targetMotorSpeed[i] = constrain(calcSpd, 0, 195);
    }
  }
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
  setTargetMecanum(fl, fr, bl, br, currentSpeed);
  currentMotion = motionCode;
}

void executeMotion(String cmd) {
  if (cmd == "S") {
    stopAllMotors();
    currentMotion = "S";
    return;
  }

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
// 7. THUẬT TOÁN BÁM BĂNG DÍNH ĐEN 5 MẮT & QUÉT 3 HƯỚNG NÉ VẬT CẢN / LÙI KHI BỊ VÂY
// -----------------------------------------------------------------------------
// Nhận diện thông minh băng dính đen:
// Băng dính đen rộng ~1.8cm -> Chỉ 1 hoặc 2 mắt đè lên băng dính đen, 3 hoặc 4 mắt còn lại nhìn nền sàn!
void readLineSensors() {
  unsigned long now = millis();
  if (now - lastLineSampleTime < 6) return; // Quét 5 mắt siêu nhanh mỗi 6ms
  lastLineSampleTime = now;

  int highCount = 0;
  for (int i = 0; i < 5; i++) {
    lineRawVal[i] = (digitalRead(LINE_PINS[i]) == HIGH) ? 1 : 0;
    if (lineRawVal[i] == 1) highCount++;
  }

  // Nếu ở chế độ Tự động (2): Tự động khóa theo nhóm thiểu số (1 hoặc 2 mắt đè băng dính đen)
  if (linePolarityMode == 2) {
    if (highCount == 1 || highCount == 2) {
      activeBlackIsHigh = true;  // 1-2 mắt là HIGH -> Băng dính đen là HIGH (chuẩn TCRT5000L)
    } else if (highCount == 3 || highCount == 4) {
      activeBlackIsHigh = false; // 1-2 mắt là LOW  -> Băng dính đen là LOW
    }
  } else if (linePolarityMode == 1) {
    activeBlackIsHigh = true;
  } else {
    activeBlackIsHigh = false;
  }

  for (int i = 0; i < 5; i++) {
    if (activeBlackIsHigh) {
      lineSensorVal[i] = (lineRawVal[i] == 1) ? 1 : 0;
    } else {
      lineSensorVal[i] = (lineRawVal[i] == 0) ? 1 : 0;
    }
  }
}

// Điều khiển cặp bánh bám băng dính đen theo đúng ma trận thực tế của xe:
// - Rẽ Trái (FL / TL): cặp (fl, br) tiến (+1), cặp (fr, bl) dừng (0) hoặc lùi (-1)
// - Rẽ Phải (FR / TR): cặp (fr, bl) tiến (+1), cặp (fl, br) dừng (0) hoặc lùi (-1)
void driveLineSteer(int8_t dirLeftPair, int spdLeftPair,
                    int8_t dirRightPair, int spdRightPair, String code) {
  if (lineSteerInverted) {
    setTargetMecanumIndividual(dirRightPair, spdRightPair,
                               dirLeftPair,  spdLeftPair,
                               dirLeftPair,  spdLeftPair,
                               dirRightPair, spdRightPair);
  } else {
    setTargetMecanumIndividual(dirLeftPair,  spdLeftPair,
                               dirRightPair, spdRightPair,
                               dirRightPair, spdRightPair,
                               dirLeftPair,  spdLeftPair);
  }
  currentMotion = code;
}

void stopAutoLine(String reason) {
  isAutoLineRunning = false;
  lineState = LINE_IDLE;
  stopAllMotors();
  lineStatusText = reason;
  sonarHistorySeq++;
  lastRadarLog = "⏹ [DÒ LINE] " + reason;
  Serial.println(lastRadarLog);
}

// Kích hoạt dừng phản xạ tức thì khi gặp vật cản để không bao giờ đâm vào tường
void triggerObstacleStopReaction() {
  stopAllMotors();
  currentMotion = "S";
  surroundBackRetries = 0;
  lineState = LINE_OBS_STOP_WAIT;
  lineStateStartTime = millis();
  lineStatusText = "🚨 Vật cản " + String(currentDistanceCm) + "cm -> Dừng lại 1 nhịp!";
  sonarHistorySeq++;
  lastRadarLog = "🚨 [PHÁT HIỆN VẬT CẢN " + String(currentDistanceCm) + "cm] Dừng 1 nhịp & chuẩn bị quét Phải - Trái - Giữa!";
  Serial.println(lastRadarLog);
}

void startAutoLine(float meters, int speedPct) {
  isForkliftMode = false; // Đầu cảm biến HC-SR04 & 5 mắt TCRT5000L là đầu tiến
  stopAllMotors();
  setServoAngle(90, 260);

  lineTargetMeters = (meters > 0.0f) ? meters : 0.0f;
  lineSpeedPercent = constrain(speedPct, 30, 85);
  currentSpeed = calculatePWM(lineSpeedPercent);
  lineTraveledMeters = 0.0f;
  lastMeterUpdateTime = millis();
  lastLineDeviation = 0;
  surroundBackRetries = 0;
  obstacleConfirmCount = 0;

  readLineSensors();
  currentDistanceCm = readUltrasonicDistance();

  isAutoLineRunning = true;
  lineState = LINE_FOLLOWING;
  lineStateStartTime = millis();
  lastLineSeenTime = millis();

  String distDesc = (lineTargetMeters > 0.0f) ? (String(lineTargetMeters, 1) + "m") : "Vô hạn";
  lineStatusText = "⚡ Đang bám băng dính đen (" + distDesc + " | " + String(lineSpeedPercent) + "%)";
  sonarHistorySeq++;
  lastRadarLog = "🚀 [BẮT ĐẦU BÁM BĂNG DÍNH ĐEN] Cự ly: " + distDesc + " | Tốc độ: " + String(lineSpeedPercent) + "%";
  Serial.println(lastRadarLog);
}

float getEstimatedMetersPerSec(int spdPct) {
  if (spdPct <= 40) return 0.18f;
  if (spdPct <= 55) return 0.25f;
  if (spdPct <= 70) return 0.32f;
  return 0.38f;
}

void updateAutoLineEngine() {
  readLineSensors();
  if (!isAutoLineRunning) return;

  unsigned long now = millis();
  // Tốc độ đi thẳng trên băng dính đen vừa phải để mắt đọc không bao giờ trượt qua vạch
  int straightPWM  = constrain(calculatePWM(lineSpeedPercent) - 8, 108, 155);
  int gentleTurnPWM = constrain(straightPWM + 16, 122, 170);
  int pivotTurnPWM  = constrain(straightPWM + 22, 128, 178);

  int s1 = lineSensorVal[0]; // Trái ngoài (GPIO34)
  int s2 = lineSensorVal[1]; // Trái giữa  (GPIO35)
  int s3 = lineSensorVal[2]; // Chính giữa (GPIO21)
  int s4 = lineSensorVal[3]; // Phải giữa  (GPIO22)
  int s5 = lineSensorVal[4]; // Phải ngoài (GPIO23)
  int activeCount = s1 + s2 + s3 + s4 + s5;

  // Tính số mét quãng đường đã đi
  if (lastMeterUpdateTime == 0) lastMeterUpdateTime = now;
  unsigned long dtMs = now - lastMeterUpdateTime;
  lastMeterUpdateTime = now;

  if (lineState == LINE_FOLLOWING && activeCount > 0 && activeCount < 5 && dtMs < 200) {
    lineTraveledMeters += (dtMs / 1000.0f) * getEstimatedMetersPerSec(lineSpeedPercent);
    if (lineTargetMeters > 0.0f && lineTraveledMeters >= lineTargetMeters) {
      currentMotion = "LINE_COMPLETE";
      stopAutoLine("✅ Hoàn thành hành trình " + String(lineTargetMeters, 1) + "m!");
      return;
    }
  }

  switch (lineState) {

    // =========================================================================
    // TRẠNG THÁI 1: ĐANG BÁM BĂNG DÍNH ĐEN 5 MẮT
    // =========================================================================
    case LINE_FOLLOWING: {
      // 1. Kiểm tra vật cản phía trước liên tục (<= 28cm là phanh ngay lập tức!)
      if (lineObstacleAvoidEnabled && currentDistanceCm >= 2 && currentDistanceCm <= OBSTACLE_STOP_CM) {
        triggerObstacleStopReaction();
        return;
      }

      // 2. Không có mắt nào thấy băng dính đen (hoặc tất cả 5 mắt cùng = 1 khi nhấc xe lên)
      if (activeCount == 0 || activeCount == 5) {
        unsigned long lostDuration = now - lastLineSeenTime;
        // Trong 750ms đầu sau khi tuột khỏi mép băng dính đen: Xoay tại chỗ theo hướng lệch cuối để bắt lại vạch!
        if (activeCount == 0 && lostDuration < 750) {
          if (lastLineDeviation < 0) {
            // Vạch vừa tuột về bên Trái -> Xoay Trái tại chỗ (TL) tìm lại băng dính đen
            driveLineSteer(1, pivotTurnPWM, -1, pivotTurnPWM, "LINE_TL");
            lineStatusText = "↩️ Đang xoay Trái bắt lại băng dính đen...";
          } else if (lastLineDeviation > 0) {
            // Vạch vừa tuột về bên Phải -> Xoay Phải tại chỗ (TR) tìm lại băng dính đen
            driveLineSteer(-1, pivotTurnPWM, 1, pivotTurnPWM, "LINE_TR");
            lineStatusText = "↪️ Đang xoay Phải bắt lại băng dính đen...";
          } else {
            driveLineSteer(1, straightPWM, 1, straightPWM, "LINE_F");
          }
        } else {
          // Quá 750ms chưa thấy băng dính đen -> Dừng chờ (Đặt lên băng dính đen là tự chạy tiếp!)
          stopAllMotors();
          currentMotion = "LINE_WAIT";
          lineState = LINE_WAIT_ON_LINE;
          lineStatusText = "⏳ Chờ băng dính đen (Đặt mắt giữa S3-D21 lên băng dính đen)";
        }
        return;
      }

      // Có mắt nhìn thấy băng dính đen
      lastLineSeenTime = now;

      // 3. CĂN CHỈNH CHÍNH XÁC ĐỂ MẮT GIỮA S3 (GPIO21) LUÔN NẰM TRÊN BĂNG DÍNH ĐEN:
      if (s3 == 1 && s2 == 0 && s4 == 0 && s1 == 0 && s5 == 0) {
        // Băng dính đen nằm chuẩn dưới mắt giữa S3 -> Tiến thẳng đều!
        lastLineDeviation = 0;
        driveLineSteer(1, straightPWM, 1, straightPWM, "LINE_F");
        lineStatusText = "🎯 Đang bám chuẩn giữa băng dính đen (S3 - D21)";
      }
      else if (s2 == 1 && s3 == 1 && s1 == 0) {
        // Băng dính đen hơi lệch nhẹ sang Trái (S2 + S3) -> Cua nhẹ sang Trái (FL)
        lastLineDeviation = -1;
        driveLineSteer(1, gentleTurnPWM, 0, 0, "LINE_FL");
        lineStatusText = "↖ Hơi lệch Trái (S2+S3) -> Căn nhẹ về giữa";
      }
      else if (s4 == 1 && s3 == 1 && s5 == 0) {
        // Băng dính đen hơi lệch nhẹ sang Phải (S3 + S4) -> Cua nhẹ sang Phải (FR)
        lastLineDeviation = 1;
        driveLineSteer(0, 0, 1, gentleTurnPWM, "LINE_FR");
        lineStatusText = "↗ Hơi lệch Phải (S3+S4) -> Căn nhẹ về giữa";
      }
      else if (s2 == 1 && s1 == 0) {
        // Mắt giữa S3 đã rời băng dính đen, băng dính đang ở S2 (Trái giữa):
        // Xoay Trái tại chỗ (TL) đưa mắt S3 quay lại băng dính đen ngay mà không lao lố!
        lastLineDeviation = -1;
        driveLineSteer(1, gentleTurnPWM, -1, straightPWM, "LINE_TL");
        lineStatusText = "⬅️ Lệch Trái (S2) -> Đang xoay căn mắt giữa S3 vào vạch";
      }
      else if (s4 == 1 && s5 == 0) {
        // Mắt giữa S3 đã rời băng dính đen, băng dính đang ở S4 (Phải giữa):
        // Xoay Phải tại chỗ (TR) đưa mắt S3 quay lại băng dính đen ngay!
        lastLineDeviation = 1;
        driveLineSteer(-1, straightPWM, 1, gentleTurnPWM, "LINE_TR");
        lineStatusText = "➡️ Lệch Phải (S4) -> Đang xoay căn mắt giữa S3 vào vạch";
      }
      else if (s1 == 1) {
        // Băng dính đen ra tận mắt ngoài cùng bên Trái (S1 - D34) -> Xoay Trái dứt khoát (TL)
        lastLineDeviation = -2;
        driveLineSteer(1, pivotTurnPWM, -1, pivotTurnPWM, "LINE_TL");
        lineStatusText = "↩️ Lệch sát mép Trái (S1) -> Xoay Trái kéo tâm xe về vạch";
      }
      else if (s5 == 1) {
        // Băng dính đen ra tận mắt ngoài cùng bên Phải (S5 - D23) -> Xoay Phải dứt khoát (TR)
        lastLineDeviation = 2;
        driveLineSteer(-1, pivotTurnPWM, 1, pivotTurnPWM, "LINE_TR");
        lineStatusText = "↪️ Lệch sát mép Phải (S5) -> Xoay Phải kéo tâm xe về vạch";
      }
      else {
        driveLineSteer(1, straightPWM, 1, straightPWM, "LINE_F");
      }
      break;
    }

    // =========================================================================
    // TRẠNG THÁI 2: CHỜ ĐẶT XE LÊN BĂNG DÍNH ĐEN
    // =========================================================================
    case LINE_WAIT_ON_LINE: {
      if (activeCount >= 1 && activeCount <= 3) {
        lastLineSeenTime = now;
        lineState = LINE_FOLLOWING;
        lineStatusText = "⚡ Đã bắt được băng dính đen -> Bắt đầu bám line!";
      }
      break;
    }

    // =========================================================================
    // TRẠNG THÁI 3: GẶP VẬT CẢN -> DỪNG LẠI 1 NHỊP (450ms)
    // =========================================================================
    case LINE_OBS_STOP_WAIT: {
      stopAllMotors();
      if (now - lineStateStartTime >= 450) {
        lineState = LINE_OBS_SCAN_3WAY;
        lineStateStartTime = now;
      }
      break;
    }

    // =========================================================================
    // TRẠNG THÁI 4: MẮT HC-SR04 QUÉT 1 VÒNG PHẢI -> TRÁI -> GIỮA
    // =========================================================================
    case LINE_OBS_SCAN_3WAY: {
      stopAllMotors();
      lineStatusText = "🔍 Đang quét 1 vòng: Phải (30°) -> Trái (150°) -> Giữa (90°)...";

      // 1. Quay sang PHẢI (30°)
      setServoAngle(30, 380);
      distRight = readScannedDirectionDistance();

      // 2. Quay sang TRÁI (150°)
      setServoAngle(150, 440);
      distLeft = readScannedDirectionDistance();

      // 3. Quay về GIỮA (90°)
      setServoAngle(90, 360);
      distCenter = readScannedDirectionDistance();
      currentDistanceCm = distCenter;

      if (!isAutoLineRunning) return;

      sonarHistorySeq++;
      lastRadarLog = "👁️ [QUÉT PHẢI-TRÁI-GIỮA #" + String(sonarHistorySeq) + "] Phải:" +
                     String(distRight < 999 ? String(distRight) + "cm" : "Trống") +
                     " | Trái:" + String(distLeft < 999 ? String(distLeft) + "cm" : "Trống") +
                     " | Giữa:" + String(distCenter < 999 ? String(distCenter) + "cm" : "Trống");
      Serial.println(lastRadarLog);

      // TRƯỜNG HỢP A: Nếu ở Giữa đã trống trải (> 38cm) -> Đi thẳng tiếp!
      if (distCenter > 38) {
        lastLineSeenTime = millis();
        lineState = LINE_FOLLOWING;
        lineStatusText = "✅ Phía trước đã trống (" + String(distCenter) + "cm) -> Đi thẳng tiếp!";
        return;
      }

      // TRƯỜNG HỢP B: Nếu BAO QUANH ĐỀU CÓ VẬT CẢN (Phải <= 34cm, Trái <= 34cm, Giữa <= 34cm) -> XE LÙI LẠI!
      if (distRight <= OBSTACLE_CLEAR_CM && distLeft <= OBSTACLE_CLEAR_CM) {
        surroundBackRetries++;
        if (surroundBackRetries > 3) {
          stopAutoLine("⛔ Đã lùi 3 nhịp nhưng bao quanh vẫn kín vật cản -> Dừng an toàn!");
          return;
        }
        int backPWM = calculatePWM(45);
        setTargetMecanum(-1, -1, -1, -1, backPWM); // Cho xe LÙI LẠI
        currentMotion = "B";
        lineState = LINE_OBS_SURROUND_BACK;
        lineStateStartTime = millis();
        lineStatusText = "⬇️ Bao quanh đều có vật cản -> Xe đang LÙI LẠI tìm lối thoát (Lần " + String(surroundBackRetries) + ")...";
        sonarHistorySeq++;
        lastRadarLog = "⬇️ [BAO QUANH ĐỀU VƯỚNG] Phải:" + String(distRight) + "cm, Trái:" + String(distLeft) + "cm -> Xe LÙI LẠI!";
        Serial.println(lastRadarLog);
        return;
      }

      // TRƯỜNG HỢP C: Có ít nhất 1 bên Phải hoặc Trái trống (> 34cm)
      // Chọn bên trống rộng hơn:
      if (distRight >= distLeft) {
        avoidDirection = 1;  // Đi bên Phải
        lineStatusText = "↪️ Bên Phải trống (" + String(distRight) + "cm) -> Lùi nhẹ lấy góc rồi rẽ Phải!";
      } else {
        avoidDirection = -1; // Đi bên Trái
        lineStatusText = "↩️ Bên Trái trống (" + String(distLeft) + "cm) -> Lùi nhẹ lấy góc rồi rẽ Trái!";
      }

      // Lùi nhẹ 1 nhịp 300ms trước khi xoay đầu để mũi xe không bao giờ quệt vào tường
      int preBackPWM = calculatePWM(42);
      setTargetMecanum(-1, -1, -1, -1, preBackPWM);
      currentMotion = "B";
      lineState = LINE_OBS_PRE_TURN_BACK;
      lineStateStartTime = millis();
      break;
    }

    // =========================================================================
    // TRẠNG THÁI 5: BAO QUANH ĐỀU VƯỚNG -> LÙI XE LẠI 650ms RỒI QUÉT LẠI
    // =========================================================================
    case LINE_OBS_SURROUND_BACK: {
      if (now - lineStateStartTime >= 650) {
        stopAllMotors();
        currentMotion = "S";
        lineState = LINE_OBS_SURROUND_WAIT;
        lineStateStartTime = now;
      }
      break;
    }

    case LINE_OBS_SURROUND_WAIT: {
      // Dừng 1 nhịp 350ms sau khi lùi, rồi quét lại 1 vòng Phải - Trái - Giữa!
      if (now - lineStateStartTime >= 350) {
        lineState = LINE_OBS_SCAN_3WAY;
        lineStateStartTime = now;
      }
      break;
    }

    // =========================================================================
    // TRẠNG THÁI 6: LÙI NHẸ LẤY GÓC (300ms) -> XOAY ĐẦU SANG HƯỚNG TRỐNG
    // =========================================================================
    case LINE_OBS_PRE_TURN_BACK: {
      if (now - lineStateStartTime >= 300) {
        stopAllMotors();
        currentMotion = "S";
        lineState = LINE_OBS_PRE_TURN_WAIT;
        lineStateStartTime = now;
      }
      break;
    }

    case LINE_OBS_PRE_TURN_WAIT: {
      if (now - lineStateStartTime >= 250) {
        int turnOutPWM = calculatePWM(52);
        if (avoidDirection > 0) {
          driveLineSteer(-1, turnOutPWM, 1, turnOutPWM, "TR"); // Xoay Phải
        } else {
          driveLineSteer(1, turnOutPWM, -1, turnOutPWM, "TL"); // Xoay Trái
        }
        lineState = LINE_OBS_TURN_OUT;
        lineStateStartTime = now;
        lineStatusText = (avoidDirection > 0) ? "↪️ Đang xoay sang hướng Phải trống..." : "↩️ Đang xoay sang hướng Trái trống...";
      }
      break;
    }

    // =========================================================================
    // TRẠNG THÁI 7: XOAY ĐẦU (520ms) -> ĐI THẲNG QUA VẬT CẢN (LUÔN BẮN HC-SR04!)
    // =========================================================================
    case LINE_OBS_TURN_OUT: {
      if (now - lineStateStartTime >= 520) {
        // Kiểm tra ngay trước mặt sau khi xoay xem có tường không!
        long frontCheck = readUltrasonicDistance();
        currentDistanceCm = frontCheck;
        if (frontCheck >= 2 && frontCheck <= OBSTACLE_STOP_CM) {
          triggerObstacleStopReaction();
          return;
        }
        int passPWM = calculatePWM(48);
        driveLineSteer(1, passPWM, 1, passPWM, "F");
        lineState = LINE_OBS_BYPASS_FWD;
        lineStateStartTime = millis();
        lineStatusText = "⬆️ Đang đi qua khoảng trống (HC-SR04 đang canh phía trước)...";
      }
      break;
    }

    case LINE_OBS_BYPASS_FWD: {
      // TRONG LÚC ĐI VƯỢT QUA: Nếu phía trước lại có tường/vật cản <= 28cm -> DỪNG NGAY LẬP TỨC!
      if (currentDistanceCm >= 2 && currentDistanceCm <= OBSTACLE_STOP_CM) {
        triggerObstacleStopReaction();
        return;
      }
      // Nếu vô tình chạm lại băng dính đen trên đường đi -> Bám line luôn!
      if (activeCount >= 1 && activeCount <= 3 && (now - lineStateStartTime >= 350)) {
        lastLineSeenTime = now;
        lineState = LINE_FOLLOWING;
        lineStatusText = "✅ Đã bắt lại băng dính đen!";
        return;
      }
      // Đi thẳng vượt vật cản trong 800ms rồi xoay đầu hướng về lại line
      if (now - lineStateStartTime >= 800) {
        int turnInPWM = calculatePWM(52);
        if (avoidDirection > 0) {
          driveLineSteer(1, turnInPWM, -1, turnInPWM, "TL"); // Đã né Phải -> Giờ xoay Trái về line
        } else {
          driveLineSteer(-1, turnInPWM, 1, turnInPWM, "TR"); // Đã né Trái -> Giờ xoay Phải về line
        }
        lineState = LINE_OBS_TURN_IN;
        lineStateStartTime = now;
        lineStatusText = "🔄 Đang xoay đầu hướng về lại băng dính đen...";
      }
      break;
    }

    // =========================================================================
    // TRẠNG THÁI 8: XOAY VỀ HƯỚNG LINE & TIẾN CHẬM BẮT LẠI BĂNG DÍNH ĐEN
    // =========================================================================
    case LINE_OBS_TURN_IN: {
      if (activeCount >= 1 && activeCount <= 3 && (now - lineStateStartTime >= 220)) {
        lastLineSeenTime = now;
        lineState = LINE_FOLLOWING;
        lineStatusText = "✅ Đã bắt lại băng dính đen, tiếp tục hành trình!";
        return;
      }
      if (now - lineStateStartTime >= 560) {
        long frontCheck = readUltrasonicDistance();
        currentDistanceCm = frontCheck;
        if (frontCheck >= 2 && frontCheck <= OBSTACLE_STOP_CM) {
          triggerObstacleStopReaction();
          return;
        }
        int findPWM = calculatePWM(42);
        driveLineSteer(1, findPWM, 1, findPWM, "F");
        lineState = LINE_OBS_FIND_LINE;
        lineStateStartTime = millis();
        lineStatusText = "🎯 Đang tiến chậm tìm lại băng dính đen...";
      }
      break;
    }

    case LINE_OBS_FIND_LINE: {
      // Trong lúc tiến tìm lại line: Nếu gặp tường <= 28cm -> Dừng ngay và quét lại!
      if (currentDistanceCm >= 2 && currentDistanceCm <= OBSTACLE_STOP_CM) {
        triggerObstacleStopReaction();
        return;
      }
      if (activeCount >= 1 && activeCount <= 3) {
        lastLineSeenTime = now;
        lineState = LINE_FOLLOWING;
        lineStatusText = "✅ Đã trở lại băng dính đen thành công!";
        sonarHistorySeq++;
        lastRadarLog = "✅ [ĐÃ VỀ LẠI LINE] Bắt lại băng dính đen thành công, tiếp tục đi!";
        Serial.println(lastRadarLog);
        return;
      }
      if (now - lineStateStartTime >= 1500) {
        lastLineSeenTime = now;
        lineState = LINE_FOLLOWING;
      }
      break;
    }

    default:
      break;
  }
}

// -----------------------------------------------------------------------------
// 8. ĐIỀU KHIỂN CÀNG NÂNG BTS7960 (GIỮ NGUYÊN 100%)
// -----------------------------------------------------------------------------
void stopForklift() {
  hardLockPinLow(FORK_UP_PIN);
  hardLockPinLow(FORK_DOWN_PIN);
  isForkMoving = false;
  currentForkDir = 0;
  forkJogUntil = 0;
  Serial.println("[BTS7960] ⏹ DỪNG CÀNG NÂNG (D18 = 0V | D19 = 0V)");
}

void liftUp() {
  int upPin = isForkInverted ? FORK_DOWN_PIN : FORK_UP_PIN;
  int dnPin = isForkInverted ? FORK_UP_PIN : FORK_DOWN_PIN;

  hardLockPinLow(dnPin);
  if (currentForkDir == -1) {
    delay(25);
  } else {
    delayMicroseconds(50);
  }

  drivePinFullHigh(upPin);
  forkStartTime = millis();
  isForkMoving = true;
  currentForkDir = 1;
  Serial.printf("[BTS7960] ▲ ĐANG NÂNG CÀNG (LỆNH U): Pin D%d = HIGH (3.3V) | Pin D%d = LOW (0V)\n", upPin, dnPin);
}

void liftDown() {
  int upPin = isForkInverted ? FORK_DOWN_PIN : FORK_UP_PIN;
  int dnPin = isForkInverted ? FORK_UP_PIN : FORK_DOWN_PIN;

  hardLockPinLow(upPin);
  if (currentForkDir == 1) {
    delay(25);
  } else {
    delayMicroseconds(50);
  }

  drivePinFullHigh(dnPin);
  forkStartTime = millis();
  isForkMoving = true;
  currentForkDir = -1;
  Serial.printf("[BTS7960] ▼ ĐANG HẠ CÀNG (LỆNH D): Pin D%d = HIGH (3.3V) | Pin D%d = LOW (0V)\n", dnPin, upPin);
}

void forkJog(int dir) {
  if (dir > 0) liftUp();
  else liftDown();
  forkJogUntil = millis() + FORK_JOG_MS;
}

// -----------------------------------------------------------------------------
// 9. XỬ LÝ LỆNH TỔNG HỢP (APP ANDROID & WEB UI)
// -----------------------------------------------------------------------------
void processCommand(String cmd) {
  lastHeartbeat = millis();

  if (cmd == "MODE_LINE") {
    isForkliftMode = false;
    stopAllMotors();
    lineStatusText = "🎯 Sẵn sàng bám băng dính đen (Đầu xe = Cảm biến)";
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
    // Luôn ưu tiên kiểm tra nhóm thiểu số 1-2 mắt đè băng dính đen lúc khởi hành để không bao giờ bị ngược!
    int highCnt = 0;
    for (int i = 0; i < 5; i++) {
      if (digitalRead(LINE_PINS[i]) == HIGH) highCnt++;
    }
    if (highCnt == 1 || highCnt == 2) {
      activeBlackIsHigh = true;
      linePolarityMode = 2;
    } else if (highCnt == 3 || highCnt == 4) {
      activeBlackIsHigh = false;
      linePolarityMode = 2;
    }
    startAutoLine(meters, spdPct);
    return;
  }
  else if (cmd == "LINE_STOP") {
    stopAutoLine("Đã dừng dò line theo lệnh người dùng.");
    return;
  }
  else if (cmd == "LINE_POL_LOW") {
    linePolarityMode = 0;
    readLineSensors();
    return;
  }
  else if (cmd == "LINE_POL_HIGH") {
    linePolarityMode = 1;
    readLineSensors();
    return;
  }
  else if (cmd == "LINE_POL_AUTO") {
    linePolarityMode = 2;
    readLineSensors();
    return;
  }
  else if (cmd == "LINE_STEER_INV") {
    lineSteerInverted = !lineSteerInverted;
    return;
  }

  if (cmd == "MODE_CRUISE" || cmd == "MODE_MAN") {
    if (isAutoLineRunning) stopAutoLine("Chuyển về chế độ Lái tay");
    isForkliftMode = false;
    stopAllMotors();
    currentSpeed = calculatePWM(70);
    sonarHistorySeq++;
    lastRadarLog = "🚗 [CHẾ ĐỘ CRUISE] Đầu cảm biến HC-SR04 làm chuẩn.";
    Serial.println(lastRadarLog);
    return;
  }
  else if (cmd == "MODE_FORK") {
    if (isAutoLineRunning) stopAutoLine("Chuyển sang chế độ Nâng hạ");
    isForkliftMode = true;
    stopAllMotors();
    currentSpeed = calculatePWM(55);
    sonarHistorySeq++;
    lastRadarLog = "🏗️ [CHẾ ĐỘ FORKLIFT] Đầu càng nâng làm chuẩn.";
    Serial.println(lastRadarLog);
    return;
  }

  if (cmd == "F" || cmd == "B" || cmd == "SL" || cmd == "SR" ||
      cmd == "TL" || cmd == "TR" || cmd == "FL" || cmd == "FR" ||
      cmd == "BL" || cmd == "BR" || cmd == "S") {
    if (isAutoLineRunning && cmd != "S") {
      stopAutoLine("Ngắt dò line do người dùng lái tay");
    }
    if (cmd == currentMotion && cmd != "S") {
      return;
    }
    executeMotion(cmd);
    return;
  }

  if (cmd == "U") {
    forkJogUntil = 0;
    liftUp();
  }
  else if (cmd == "D") {
    forkJogUntil = 0;
    liftDown();
  }
  else if (cmd == "SU") {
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
    forkJogUntil = millis() + 5000;
  }
  else if (cmd == "HOLD_D") {
    liftDown();
    forkJogUntil = millis() + 5000;
  }
  else if (cmd == "INV_FORK") {
    isForkInverted = !isForkInverted;
    stopForklift();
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
  else if (cmd.startsWith("SPEED:")) {
    int val = cmd.substring(6).toInt();
    currentSpeed = calculatePWM(val);
    if (isAutoLineRunning) lineSpeedPercent = constrain(val, 30, 85);
    else if (currentMotion != "S") executeMotion(currentMotion);
  }
  else if (cmd.startsWith("TRIM:")) {
    int val = cmd.substring(5).toInt();
    trimLeft = constrain(val / 100.0f, 0.60f, 1.20f);
    if (!isAutoLineRunning && currentMotion != "S") executeMotion(currentMotion);
  }
  else if (cmd == "ESTOP") {
    isAutoLineRunning = false;
    lineState = LINE_IDLE;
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
  String json = "{";
  json += "\"mode\":\"" + String(isForkliftMode ? "FORKLIFT" : "CRUISE") + "\",";
  json += "\"speed\":" + String(currentSpeed) + ",";
  json += "\"motion\":\"" + currentMotion + "\",";
  json += "\"fork\":\"" + String(isForkMoving ? "MOVING" : "IDLE") + "\",";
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

  if (cmd == "S" || cmd == "SU" || cmd == "ESTOP" || cmd == "LINE_STOP" ||
      cmd == "U" || cmd == "D" || cmd == "FJU" || cmd == "FJD" ||
      cmd == "HOLD_U" || cmd == "HOLD_D" || cmd == "INV_FORK") {
    hasPendingCommand = false;
    processCommand(cmd);
    server.send(200, "text/plain", "OK");
    return;
  }

  pendingCommand = cmd;
  hasPendingCommand = true;
  cmdReceivedTime = millis();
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
        }).catch(function(){});
      }, 650);
    }
  </script>
  </head><body>
    <h2>⚡ AGV MECANUM FORKLIFT ⚡</h2>
    <div class="status-bar">● BÁM BĂNG DÍNH ĐEN 5 MẮT + QUÉT 3 HƯỚNG NÉ TƯỜNG</div>

    <div class="mode-switch">
      <button id="bmCruise" class="btn-mode active-cruise" onclick="setMode('MODE_CRUISE')">🚗 BÊN DÒ LINE (CRUISE)</button>
      <button id="bmFork" class="btn-mode" onclick="setMode('MODE_FORK')">🏗️ BÊN NÂNG HẠ (FORKLIFT)</button>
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
      <div style="font-size:13px;color:#4ade80;font-weight:bold;margin-bottom:6px">🏗️ CƠ CẤU NÂNG HẠ HÀNG (BTS7960)</div>
      <button id="btnUp" class="btn-fork-up">▲ NÂNG CÀNG LÊN (D18)</button>
      <button id="btnDn" class="btn-fork-dn">▼ HẠ CÀNG XUỐNG (D19)</button>
      <div style="display:flex;gap:8px;margin-top:6px">
        <button class="btn" style="flex:1;padding:10px 0" onclick="send('FJU')">⇡ Nhích Nâng (0.3s)</button>
        <button class="btn" style="flex:1;padding:10px 0" onclick="send('FJD')">⇣ Nhích Hạ (0.3s)</button>
      </div>
      <button class="btn" style="width:100%;margin-top:8px;padding:8px 0;border-color:#ef4444;color:#ef4444" onclick="send('SU')">■ DỪNG CÀNG NÂNG</button>
    </div>

    <button class="btn-stop" onclick="send('ESTOP')">🚨 DỪNG KHẨN CẤP (E-STOP)</button>
  </body></html>
  )rawliteral";
  server.send(200, "text/html", html);
}

// -----------------------------------------------------------------------------
// 11. KHỞI TẠO HỆ THỐNG (SETUP)
// -----------------------------------------------------------------------------
void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);

  initAllChannels();
  stopAllMotors();
  stopForklift();

  hardLockPinLow(BUZZER_PIN);
  hardLockPinLow(LIGHT_PIN);

  configureSonarPins();
  configureLinePins();

  Serial.begin(115200);
  delay(100);

  Serial.println("\n=======================================================");
  Serial.println("  AGV FORKLIFT - BÁM BĂNG DÍNH ĐEN & RADAR CHỐNG VA CHẠM");
  Serial.println("=======================================================");

  setServoAngle(90, 300);

  currentDistanceCm = 999;
  distCenter = 999;
  distLeft = 999;
  distRight = 999;
  lastRadarLog = "";

  WiFi.mode(WIFI_AP);
  WiFi.softAP(ssid, password, 1, 0, 4);
  esp_wifi_set_ps(WIFI_PS_NONE);
  WiFi.setTxPower(WIFI_POWER_15dBm);
  WiFi.setSleep(false);

  server.on("/", handleWebRoot);
  server.on("/control", handleAppControl);
  server.on("/status", handleStatus);
  server.on("/ping", []() {
    server.sendHeader("Connection", "close");
    server.send(200, "text/plain", "PONG");
  });
  server.begin();

  lastHeartbeat = millis();
  Serial.printf("[WI-FI] Soft-AP Sẵn Sàng: %s\n", ssid);
  Serial.printf("[WEB UI] Địa chỉ IP: http://%s/\n\n", WiFi.softAPIP().toString().c_str());
}

// -----------------------------------------------------------------------------
// 12. VÒNG LẶP CHÍNH (LOOP)
// -----------------------------------------------------------------------------
void loop() {
  server.handleClient();

  if (hasPendingCommand && (millis() - cmdReceivedTime >= WIFI_TX_GUARD_MS)) {
    String cmdToRun = pendingCommand;
    hasPendingCommand = false;
    processCommand(cmdToRun);
  }

  unsigned long now = millis();

  // 1. ĐO SIÊU ÂM HC-SR04 SIÊU NHẠY MỖI 45ms TRƯỚC KHI CẬP NHẬT BÁNH XE!
  //    Đảm bảo phát hiện tường/vật cản tức thì để phanh ngay không bao giờ va chạm!
  if (!hasPendingCommand && (now - lastSonarCheckTime >= 45)) {
    lastSonarCheckTime = now;
    currentDistanceCm = readSinglePingCm();

    // Khi đang lái tay tiến về phía đầu cảm biến (F, FL, FR) ở chế độ Cruise:
    if (!isAutoLineRunning && !isForkliftMode &&
        (currentMotion == "F" || currentMotion == "FL" || currentMotion == "FR")) {
      if (currentDistanceCm >= 2 && currentDistanceCm <= 25) {
        if (!isObstacleDetected) {
          isObstacleDetected = true;
          stopAllMotors();
          currentMotion = "S";
          sonarHistorySeq++;
          lastRadarLog = "🚨 [PHANH CHỐNG VA CHẠM #" + String(sonarHistorySeq) +
                         "] Vật cản cách " + String(currentDistanceCm) + " cm! Xe đã tự phanh.";
          Serial.println(lastRadarLog);
        }
      } else if (currentDistanceCm > 30) {
        isObstacleDetected = false;
      }
    } else {
      isObstacleDetected = (currentDistanceCm >= 2 && currentDistanceCm <= OBSTACLE_STOP_CM);
    }
  }

  // 2. CẬP NHẬT BỘ DÒ BĂNG DÍNH ĐEN & QUÉT 3 HƯỚNG NÉ VẬT CẢN
  updateAutoLineEngine();

  // 3. CẬP NHẬT XUNG ĐỘNG CƠ 4 BÁNH
  updateMotionRamping();

  // 4. KIỂM TRA BẢO VỆ CÀNG NÂNG BTS7960
  if (isForkMoving) {
    unsigned long nowFork = millis();
    if (forkJogUntil != 0 && nowFork >= forkJogUntil) {
      stopForklift();
    } else if (nowFork - forkStartTime > FORK_MAX_RUN_MS) {
      Serial.println("[BẢO VỆ] Quá 12s -> Tự ngắt nâng hạ!");
      stopForklift();
    }
  } else {
    digitalWrite(FORK_UP_PIN, LOW);
    digitalWrite(FORK_DOWN_PIN, LOW);
    gpio_set_level((gpio_num_t)FORK_UP_PIN, 0);
    gpio_set_level((gpio_num_t)FORK_DOWN_PIN, 0);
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
    else if (ch == 'l' || ch == 'L') processCommand("LINE_START:0:50");
    else if (ch == 'p' || ch == 'P') processCommand("LINE_STOP");
    else if (ch == '1') processCommand("SERVO_RIGHT");
    else if (ch == '2') processCommand("SERVO_CENTER");
    else if (ch == '3') processCommand("SERVO_LEFT");
    else if (ch == 'r' || ch == 'R') processCommand("SERVO_SCAN");
    else if (ch == 't' || ch == 'T') processCommand("INV_FORK");
  }

  if (!isAutoLineRunning && currentMotion != "S" && (millis() - lastHeartbeat > WATCHDOG_TIMEOUT)) {
    stopAllMotors();
    currentMotion = "S";
    stopForklift();
  }
}
