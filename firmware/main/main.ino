#include <QTRSensors.h>
#include <EEPROM.h>

/* ================== CẤU HÌNH PHẦN CỨNG ================== */
#define NUM_SENSORS 8
QTRSensors qtr;
const uint8_t qtrPins[NUM_SENSORS] = {A0, A1, A2, A3, A4, A5, A6, A7};
uint16_t sVal[NUM_SENSORS];
int thr[NUM_SENSORS];

#define AIN1 7
#define AIN2 8
#define PWMA 9
#define BIN1 11
#define BIN2 12
#define PWMB 10

#define BTN_START 13
#define BTN_RUN    6
bool started = false;

/* ================== THAM SỐ ĐIỀU KHIỂN ================== */
float Ki      = 0.00f;
float Kp_base = 0.06f;
float Kd_base = 4.8f;

float Kp_turn_boost = 1.3f;
float Kd_turn_boost = 1.5f;

int   baseSpeed_nominal = 210;
int   baseSpeed_min     = 50;
int   maxPWM            = 255;

int   accel_step        = 6;
int   leftPWM_cur = 0, rightPWM_cur = 0;

long  error = 0, lastError = 0;
long  integral = 0;
const long INTEGRAL_MAX = 2500;

const bool readLineBlack = true;
bool calibrated = false;

/* ============ GAP & NGÃ BA/NGÃ TƯ ============ */
const int GAP_MM_MAX = 30;
float robot_speed_mm_s = 532.0f;
unsigned long TGAP_MS;

bool gapMode = false;
unsigned long tGapStart = 0;

const int JUNCTION_BLACK_COUNT = 5;
const int BAIT_CHECK_MS = 150;

/* ============ PHÁT HIỆN VẠCH ĐÍCH (caro) ============ */
static bool finishState = false;
static int  finishToggleCnt = 0;
static unsigned long lastToggleMs = 0;
const unsigned long FINISH_WINDOW_MS = 280;
const unsigned long FINISH_TOGGLE_GAP_MS = 70;
const int           FINISH_TOGGLE_N = 8;
const int           FINISH_ERR_THRESH = 500;

/* ================== EEPROM LƯU HIỆU CHUẨN ================== */
const uint32_t CALIB_MAGIC = 0x51545231UL;
bool eepromHasCalib = false;

void recomputeThresholdsFromCalibration();

struct CalibStore {
  uint32_t magic;
  uint16_t minVals[NUM_SENSORS];
  uint16_t maxVals[NUM_SENSORS];
  uint16_t checksum;
};

uint16_t calcChecksum(const uint16_t *mins, const uint16_t *maxs) {
  uint32_t s = 0;
  for (int i=0;i<NUM_SENSORS;i++){ s += mins[i]; s += maxs[i]; }
  s = (s & 0xFFFF) + (s >> 16);
  return (uint16_t)s;
}

void eepromClearCalib() {
  CalibStore cs; memset(&cs, 0xFF, sizeof(cs));
  EEPROM.put(0, cs);
  eepromHasCalib = false;
}

bool eepromLoadCalib(bool applyToQTR) {
  CalibStore cs; EEPROM.get(0, cs);
  if (cs.magic != CALIB_MAGIC) return false;
  if (cs.checksum != calcChecksum(cs.minVals, cs.maxVals)) return false;

  if (applyToQTR) {
    qtr.resetCalibration();
    qtr.calibrate();
    for (int i=0;i<NUM_SENSORS;i++){
      qtr.calibrationOn.minimum[i] = cs.minVals[i];
      qtr.calibrationOn.maximum[i] = cs.maxVals[i];
    }
    recomputeThresholdsFromCalibration();
  }
  return true;
}

void eepromSaveCalibFromQTR() {
  CalibStore cs;
  cs.magic = CALIB_MAGIC;
  for (int i=0;i<NUM_SENSORS;i++){
    cs.minVals[i] = qtr.calibrationOn.minimum[i];
    cs.maxVals[i] = qtr.calibrationOn.maximum[i];
  }
  cs.checksum = calcChecksum(cs.minVals, cs.maxVals);
  EEPROM.put(0, cs);
  eepromHasCalib = true;
  Serial.println(F(">> Đã lưu hiệu chuẩn QTR vào EEPROM."));
}

/* ================== MÁY TRẠNG THÁI ================== */
enum RunState {
  WAIT_FOR_SCAN_PRESS = 0,
  WAIT_FOR_AUTOSCAN_PRESS,
  SCANNING,
  WAIT_FOR_RUN_PRESS,
  RUNNING
};
RunState runState = WAIT_FOR_SCAN_PRESS;

static int scanPhase = 0;
static int scanCycles = 0;
const int SCAN_CYCLES_TARGET = 5;
static unsigned long scanT0 = 0;

/* ================== NÚT BẤM ================== */
bool startPressedEdge() {
  static bool last = false;
  bool cur = (digitalRead(BTN_START) == LOW);
  bool pressed = (cur && !last);
  last = cur;
  return pressed;
}
bool runPressedEdge() {
  static bool last = false;
  bool cur = (digitalRead(BTN_RUN) == LOW);
  bool pressed = (cur && !last);
  last = cur;
  return pressed;
}

/* ================== ĐỘNG CƠ ================== */
void motorCoastAll() {
  analogWrite(PWMA, 0);
  analogWrite(PWMB, 0);
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);
  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, LOW);
}

void motorsStandby(bool enable) {}

void motorRaw(int l, int r) {
  l = constrain(l, -255, 255);
  r = constrain(r, -255, 255);

  if (l >= 0) { digitalWrite(AIN1,HIGH); digitalWrite(AIN2,LOW);  }
  else        { digitalWrite(AIN1,LOW);  digitalWrite(AIN2,HIGH); }
  analogWrite(PWMA, abs(l));

  if (r >= 0) { digitalWrite(BIN1,HIGH); digitalWrite(BIN2,LOW);  }
  else        { digitalWrite(BIN1,LOW);  digitalWrite(BIN2,HIGH); }
  analogWrite(PWMB, abs(r));
}

void motorRampTo(int l_target, int r_target) {
  if (l_target>0 && l_target<baseSpeed_min) l_target = baseSpeed_min;
  if (r_target>0 && r_target<baseSpeed_min) r_target = baseSpeed_min;
  l_target = constrain(l_target, 0, maxPWM);
  r_target = constrain(r_target, 0, maxPWM);

  if (l_target > leftPWM_cur)  leftPWM_cur  = min(leftPWM_cur + accel_step, l_target);
  else                         leftPWM_cur  = max(leftPWM_cur - accel_step, l_target);
  if (r_target > rightPWM_cur) rightPWM_cur = min(rightPWM_cur + accel_step, r_target);
  else                         rightPWM_cur = max(rightPWM_cur - accel_step, r_target);

  motorRaw(leftPWM_cur, rightPWM_cur);
}

void setupTB6612() {
  pinMode(AIN1,OUTPUT); pinMode(AIN2,OUTPUT); pinMode(PWMA,OUTPUT);
  pinMode(BIN1,OUTPUT); pinMode(BIN2,OUTPUT); pinMode(PWMB,OUTPUT);
}

/* ================== QTR / CẢM BIẾN ================== */
void recomputeThresholdsFromCalibration() {
  uint16_t* mins = qtr.calibrationOn.minimum;
  uint16_t* maxs = qtr.calibrationOn.maximum;

  Serial.println(F("Calib min/max (auto):"));
  for (int i=0;i<NUM_SENSORS;i++){
    Serial.print(mins[i]); Serial.print('/');
    Serial.print(maxs[i]); Serial.print('\t');
    thr[i] = (mins[i] + maxs[i]) / 2;
  }
  Serial.println();

  Serial.println(F("Thresholds (auto):"));
  for (int i=0;i<NUM_SENSORS;i++){
    Serial.print(thr[i]);
    Serial.print(i==NUM_SENSORS-1?'\n':'\t');
  }
  calibrated = true;
}

void calibrateQTR() {
  motorCoastAll();
  for (int i=0;i<200;i++) {
    qtr.calibrate();
    delay(10);
  }
  recomputeThresholdsFromCalibration();
}

bool onLineNow() {
  for (int i=0;i<NUM_SENSORS;i++) {
    if ((int)sVal[i] > thr[i]) return true;
  }
  return false;
}

int blackCountNow() {
  int c=0;
  for (int i=0;i<NUM_SENSORS;i++) {
    if ((int)sVal[i] > thr[i]) c++;
  }
  return c;
}

/* ================== SETUP/LOOP ================== */
void setup() {
  Serial.begin(115200);
  setupTB6612();
  qtr.setTypeAnalog();
  qtr.setSensorPins(qtrPins, NUM_SENSORS);

  pinMode(BTN_START, INPUT);
  pinMode(BTN_RUN,   INPUT);

  delay(400);

  TGAP_MS = (unsigned long)(1000.0f * GAP_MM_MAX / robot_speed_mm_s * 1.30f);

  if (eepromLoadCalib(true)) {
    eepromHasCalib = true;
    Serial.println(F(">> Tìm thấy hiệu chuẩn QTR trong EEPROM."));
    Serial.println(F("   Nhấn D6 để RUN ngay bằng dữ liệu EEPROM."));
    Serial.println(F("   Hoặc nhấn D13 để XOÁ dữ liệu cũ và quét lại rồi lưu."));
    runState = WAIT_FOR_RUN_PRESS;
  } else {
    eepromHasCalib = false;
    Serial.println(F(">> EEPROM trống. Nhấn D13 để bắt đầu quét hiệu chuẩn."));
    runState = WAIT_FOR_SCAN_PRESS;
  }

  motorCoastAll();
}

void loop() {
  if (runState == WAIT_FOR_SCAN_PRESS) {
    motorCoastAll();
    if (startPressedEdge()) {
      Serial.println(F("==> Moving car to scan (quét thủ công, tự lăn xe)"));
      calibrateQTR();
      Serial.println(F("Done! Nhấn D13 để AUTOSCAN (tiến/lùi)."));
      scanPhase = 0;
      scanCycles = 0;
      runState = WAIT_FOR_AUTOSCAN_PRESS;
    }
    return;
  }

  if (runState == WAIT_FOR_AUTOSCAN_PRESS) {
    motorCoastAll();
    if (startPressedEdge()) {
      Serial.println(F("==> SCAN MODE START (forward/back without line-follow) <=="));
      scanPhase = 0;
      scanCycles = 0;
      scanT0 = millis();
      runState = SCANNING;
    }
    return;
  }

  if (runState == SCANNING) {
    qtr.calibrate();

    if (scanPhase == 0) {
      motorRaw(0,0);
      if (millis() - scanT0 >= 150) { scanPhase = 1; scanT0 = millis(); }
      return;
    }
    if (scanPhase == 1) {
      int v = 101;
      motorRaw(v, v);
      if (millis() - scanT0 >= 300) { scanPhase = 2; scanT0 = millis(); }
      return;
    }
    if (scanPhase == 2) {
      motorRaw(0,0);
      if (millis() - scanT0 >= 150) { scanPhase = 3; scanT0 = millis(); }
      return;
    }
    if (scanPhase == 3) {
      int v = 101;
      motorRaw(-v, -v);
      if (millis() - scanT0 >= 300) {
        scanCycles++;
        if (scanCycles >= SCAN_CYCLES_TARGET) {
          motorRaw(0,0);
          recomputeThresholdsFromCalibration();
          eepromSaveCalibFromQTR();
          Serial.println(F("==> SCAN DONE & SAVED."));
          Serial.println(F("   Nhấn D6 để RUN bằng dữ liệu vừa lưu."));
          Serial.println(F("   Hoặc nhấn D13 để XOÁ và quét lại."));
          runState = WAIT_FOR_RUN_PRESS;
        } else {
          scanPhase = 0;
        }
        scanT0 = millis();
      }
      return;
    }
    return;
  }

  if (runState == WAIT_FOR_RUN_PRESS) {
    motorCoastAll();

    static bool d6Held = false;
    static unsigned long d6PressStart = 0;
    const unsigned long HOLD_TO_CLEAR_MS = 3000;

    bool d6Now = (digitalRead(BTN_RUN) == LOW);
    static bool d6Last = false;

    if (d6Now && !d6Last) {
      d6PressStart = millis();
      d6Held = false;
    } 
    else if (d6Now && !d6Held && millis() - d6PressStart >= HOLD_TO_CLEAR_MS) {
      d6Held = true;
      Serial.println(F(">> Giữ D6 >=3s -> xoá toàn bộ EEPROM..."));
      eepromClearCalib();
      calibrated = false;
      motorCoastAll();
      delay(200);
      Serial.println(F(">> Đã xoá toàn bộ dữ liệu EEPROM theo yêu cầu."));
      Serial.println(F("   Nhấn D13 để quét hiệu chuẩn mới."));
      runState = WAIT_FOR_SCAN_PRESS;
      return;
    } 
    else if (!d6Now && d6Last && !d6Held) {
      if (!calibrated) {
        if (!eepromLoadCalib(true)) {
          Serial.println(F("!! Không thể load EEPROM. Nhấn D13 để quét hiệu chuẩn."));
          runState = WAIT_FOR_SCAN_PRESS;
          return;
        }
      }
      Serial.println(F("==> START RUN (EEPROM) <=="));
      started = true;
      runState = RUNNING;
      leftPWM_cur = rightPWM_cur = 0;
      gapMode = false;
      integral = 0;
      finishToggleCnt = 0;
      return;
    }
    d6Last = d6Now;

    if (startPressedEdge()) {
      if (eepromHasCalib) {
        Serial.println(F(">> Xoá hiệu chuẩn cũ trong EEPROM và quét lại..."));
        eepromClearCalib();
        calibrated = false;
      }
      Serial.println(F("==> Moving car to scan (quét thủ công, tự lăn xe)"));
      calibrateQTR();
      Serial.println(F("Done! Nhấn D13 để AUTOSCAN (tiến/lùi)."));
      scanPhase = 0;
      scanCycles = 0;
      runState = WAIT_FOR_AUTOSCAN_PRESS;
    }
    return;
  }

  /* ======== NHÁNH CHẠY DÒ LINE GỐC ======== */
  if (runState == RUNNING) {
    if (!started) { motorCoastAll(); return; }
    if (!calibrated) return;

    uint16_t pos = readLineBlack ? qtr.readLineBlack(sVal) : qtr.readLineWhite(sVal);
    error = (long)pos - 3500;

    bool nowOnLine = onLineNow();
    unsigned long now = millis();

    if (nowOnLine != finishState) {
      if (now - lastToggleMs <= FINISH_TOGGLE_GAP_MS) finishToggleCnt++;
      else                                             finishToggleCnt = 1;
      finishState = nowOnLine;
      lastToggleMs = now;
    }
    if (now - lastToggleMs > FINISH_WINDOW_MS) finishToggleCnt = 0;

    if (finishToggleCnt >= FINISH_TOGGLE_N && abs(error) < FINISH_ERR_THRESH) {
      motorCoastAll();
      Serial.println("==> FINISH <==");
      while (1);
    }

    int blackCnt = blackCountNow();
    if (blackCnt >= JUNCTION_BLACK_COUNT) {
      finishToggleCnt = 0;
      unsigned long t0 = millis();
      int baseSlow = max(baseSpeed_min, (int)(baseSpeed_nominal*0.6f));
      motorRampTo(baseSlow, baseSlow);
      while (millis()-t0 < BAIT_CHECK_MS) {
        qtr.readCalibrated(sVal);
      }
      bool baitLeft  = (sVal[0] > thr[0]) || (sVal[1] > thr[1]);
      bool baitRight = (sVal[7] > thr[7]) || (sVal[6] > thr[6]);

      if (baitLeft && !baitRight) {
        motorRaw(baseSlow*0.35, baseSlow*0.95); delay(280);
      } else if (baitRight && !baitLeft) {
        motorRaw(baseSlow*0.95, baseSlow*0.35); delay(280);
      } else {
        motorRampTo(baseSlow, baseSlow); delay(200);
      }
      return;
    }

    if (!nowOnLine) {
      finishToggleCnt = 0;

      static int saved_accel_step = 6;
      const int GAP_ACCEL_STEP = 3;
      const float GAP_SPEED_FACTOR = 0.6f;

      if (!gapMode) {
        gapMode = true;
        tGapStart = millis();
        integral = 0;
        saved_accel_step = accel_step;
        accel_step = GAP_ACCEL_STEP;
      }

      if (millis() - tGapStart < TGAP_MS) {
        int baseSlow = max(baseSpeed_min, (int)(baseSpeed_nominal * GAP_SPEED_FACTOR));
        motorRampTo(baseSlow, baseSlow);
        return;
      } else {
        accel_step = saved_accel_step;
        int spin = max(baseSpeed_min + 20, 140);
        if (lastError >= 0) motorRaw(spin, 0);
        else                motorRaw(0, spin);
        return;
      }
    } else {
      gapMode = false;
    }

    float Kp = Kp_base;
    float Kd = Kd_base;
    int   baseSp = baseSpeed_nominal;

    long absErr = labs(error);
    if (absErr > 900) {
      Kp *= 1.5f;
      Kd *= 1.6f;
      baseSp = (int)(baseSp * 0.6f);
      accel_step = 12;
    } else if (absErr > 450) {
      Kd *= 1.2f;
      baseSp = (int)(baseSp * 0.75f);
      accel_step = 9;
    } else {
      accel_step = 6;
    }

    static float dFilt = 0;
    float dRaw = (float)(error - lastError);
    dFilt = 0.6f * dFilt + 0.4f * dRaw;

    integral += error;
    if (integral > INTEGRAL_MAX)  integral = INTEGRAL_MAX;
    if (integral < -INTEGRAL_MAX) integral = -INTEGRAL_MAX;

    float corr_f = Kp*error + Kd*dFilt + Ki*integral;
    lastError = error;

    int leftTarget  = baseSp + (int)corr_f;
    int rightTarget = baseSp - (int)corr_f;

    motorRampTo(constrain(leftTarget,0,maxPWM),
                constrain(rightTarget,0,maxPWM));
    return;
  }
}