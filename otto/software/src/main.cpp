#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include "BluetoothSerial.h"

#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error Bluetooth is not enabled in this build
#endif
BluetoothSerial SerialBT;

// ---------- I2C (PCA9685) ----------
static const uint8_t SDA_PIN = 21;
static const uint8_t SCL_PIN = 22;
Adafruit_PWMServoDriver pca(0x40);

static const float SERVO_FREQ_HZ = 50.0f;

// Otto servo indexleri
enum ServoIdx { L_LEG=0, R_LEG=1, L_FOOT=2, R_FOOT=3 };
static const uint8_t CH[4] = {0, 1, 2, 3};

// Montaja göre ters olabilir
bool   INVERT[4]   = { false, true,  false, true };
int8_t TRIM_DEG[4] = { 0,     0,     0,     0    };

// Servo pulse limitleri (kalibre et)
uint16_t SERVO_MIN_US[4] = { 500, 500, 500, 500 };
uint16_t SERVO_MAX_US[4] = { 2500,2500,2500,2500 };

static inline int clampi(int v, int lo, int hi){ return (v<lo)?lo:(v>hi)?hi:v; }

// PCA9685 12-bit tick 0..4095
static inline uint16_t usToTicks(uint16_t us, float freq_hz) {
  float t = (us * freq_hz * 4096.0f) / 1000000.0f;
  if (t < 0) t = 0;
  if (t > 4095) t = 4095;
  return (uint16_t)(t + 0.5f);
}

void writeServoDeg(uint8_t idx, int deg) {
  deg = clampi(deg, 0, 180);
  if (INVERT[idx]) deg = 180 - deg;
  deg += TRIM_DEG[idx];
  deg = clampi(deg, 0, 180);

  uint16_t us  = map(deg, 0, 180, SERVO_MIN_US[idx], SERVO_MAX_US[idx]);
  uint16_t off = usToTicks(us, SERVO_FREQ_HZ);
  pca.setPWM(CH[idx], 0, off);
}

// ---------- HC-SR04 ----------
static const uint8_t TRIG_PIN = 5;
static const uint8_t ECHO_PIN = 18;

float readDistanceCm(uint32_t timeout_us = 30000) {
  // HC-SR04: TRIG en az 10us HIGH, menzil 2cm-400cm :contentReference[oaicite:2]{index=2}
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  uint32_t dur = pulseIn(ECHO_PIN, HIGH, timeout_us);
  if (dur == 0) return -1.0f;

  return (float)dur / 58.0f; // yaygın dönüşüm
}

// ---------- App Komutları ----------
enum Action : uint8_t {
  ACT_NONE=0,
  ACT_STOP,       // '0'
  ACT_MOONWALK,   // '1'
  ACT_WIGGLE,     // '2'
  ACT_RIGHT_LEG,  // '3'
  ACT_LEFT_LEG,   // '4'
  ACT_ZERO,       // '5'
  ACT_DEMO        // '6'
};

enum Mode : uint8_t {
  MODE_IDLE=0,
  MODE_DEMO
};

volatile bool stopRequested = false;
volatile Action pendingAction = ACT_NONE;
Mode mode = MODE_IDLE;

void requestStop() { stopRequested = true; pendingAction = ACT_NONE; mode = MODE_IDLE; }

void pollBt() {
  while (SerialBT.available()) {
    char c = (char)SerialBT.read();
    if (c=='\n' || c=='\r' || c==' ' || c=='\t') continue;

    switch (c) {
      case '0': pendingAction = ACT_STOP; break;
      case '1': pendingAction = ACT_MOONWALK; break;
      case '2': pendingAction = ACT_WIGGLE; break;
      case '3': pendingAction = ACT_RIGHT_LEG; break;
      case '4': pendingAction = ACT_LEFT_LEG; break;
      case '5': pendingAction = ACT_ZERO; break;
      case '6': pendingAction = ACT_DEMO; break;
      default: break;
    }
  }
}

// Hareket sırasında: STOP veya yeni komut geldiyse hemen kes
bool shouldAbort() {
  pollBt();
  if (pendingAction == ACT_STOP) { requestStop(); return true; }
  if (pendingAction != ACT_NONE) return true; // yeni komut -> hareketi kes
  return stopRequested;
}

bool delayAbortable(uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    if (shouldAbort()) return false;
    delay(5);
  }
  return true;
}

// ---------- Motion core ----------
void movePose(int lLeg, int rLeg, int lFoot, int rFoot, int duration_ms, int steps = 25) {
  static int cur[4] = {90, 90, 90, 90};
  int tgt[4] = {lLeg, rLeg, lFoot, rFoot};

  for (int s=1; s<=steps; s++) {
    if (shouldAbort()) return;

    for (int i=0; i<4; i++) {
      int v = cur[i] + (tgt[i] - cur[i]) * s / steps;
      writeServoDeg(i, v);
    }
    delay(duration_ms / steps);
  }
  for (int i=0; i<4; i++) cur[i] = tgt[i];
}

void home(int ms=250) { movePose(90,90,90,90,ms); }

// ---------- Moves ----------
void moonwalker(int steps, int T, int h, int dir) {
  h   = clampi(h, 10, 45);
  dir = (dir >= 0) ? 1 : -1;
  stopRequested = false;

  for (int i=0; i<steps; i++) {
    if (shouldAbort()) return;
    movePose(90 + h, 90 - h, 90,     90 - h, T/2);
    if (shouldAbort()) return;
    movePose(90 - h, 90 + h, 90 - h, 90,     T/2);
    if (shouldAbort()) return;
    movePose(90 + dir*(h/3), 90 - dir*(h/3), 90, 90, T/2);
  }
  home(T/2);
}

void wiggle(int steps, int T, int h) {
  h = clampi(h, 10, 40);
  stopRequested = false;

  for (int i=0; i<steps; i++) {
    if (shouldAbort()) return;
    movePose(90 - h, 90 + h, 90, 90, T/2);
    if (shouldAbort()) return;
    movePose(90 + h, 90 - h, 90, 90, T/2);
  }
  home(T/2);
}

void turnLeftOnce(int ms=180){
  stopRequested = false;
  movePose(85, 95, 75, 90, ms);
  movePose(70,110, 75, 90, ms);
  home(ms);
}
void turnRightOnce(int ms=180){
  stopRequested = false;
  movePose(95, 85, 90, 75, ms);
  movePose(110,70, 90, 75, ms);
  home(ms);
}

void shakeFeet(int steps, int T, int h){
  h = clampi(h, 8, 25);
  stopRequested = false;
  for(int i=0;i<steps;i++){
    if (shouldAbort()) return;
    movePose(90,90, 90-h, 90+h, T/2);
    if (shouldAbort()) return;
    movePose(90,90, 90+h, 90-h, T/2);
  }
  home(T/2);
}

void bow(int ms=420){
  stopRequested = false;
  movePose(120,120,80,80,ms);
  delayAbortable(120);
  home(ms);
}

void rightLegTest() {
  stopRequested = false;
  movePose(90, 90, 90, 90, 150);
  movePose(90, 120, 90, 90, 220);
  movePose(90, 60,  90, 90, 220);
  home(200);
}
void leftLegTest() {
  stopRequested = false;
  movePose(90, 90, 90, 90, 150);
  movePose(120,90, 90, 90, 220);
  movePose(60, 90, 90, 90, 220);
  home(200);
}

// DEMO: her çağrıda 1 adet rastgele hareket yap (mode DEMO iken loop tekrar tekrar çağırır)
void demoDanceOnce(){
  stopRequested = false;
  int r = random(0, 6);
  switch(r){
    case 0: moonwalker(2, 420, 28, (random(0,2)==0)?+1:-1); break;
    case 1: wiggle(5, 260, 20); break;
    case 2: turnLeftOnce(180); break;
    case 3: turnRightOnce(180); break;
    case 4: shakeFeet(5, 180, 14); break;
    default: bow(420); break;
  }
}

// ---------- Davranış ----------
static const float THRESH_CM = 2.0f;
static uint32_t lastAutoMs = 0;

void setup() {
  Serial.begin(115200);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);

  pca.begin();
  pca.setPWMFreq((int)SERVO_FREQ_HZ);

  SerialBT.begin("OTTO"); // SPP cihaz adı :contentReference[oaicite:3]{index=3}

  randomSeed((uint32_t)ESP.getEfuseMac()); // demo karışık olsun
  home(500);

  Serial.println("Ready: OTTO + PCA9685 + HC-SR04 + BT");
}

void loop() {
  pollBt();

  // Sensör override: 2cm altı (HC-SR04 min sınırına yakın) :contentReference[oaicite:4]{index=4}
  float d = readDistanceCm();
  if (d > 0 && d < THRESH_CM) {
    if (millis() - lastAutoMs > 700) {
      lastAutoMs = millis();
      pendingAction = ACT_MOONWALK;
      mode = MODE_IDLE; // demo dahil her şeyi override et
    }
  }

  // Yeni komut geldiyse modu belirle
  Action act = pendingAction;
  if (act != ACT_NONE) pendingAction = ACT_NONE;

  if (act == ACT_DEMO) {
    mode = MODE_DEMO;
    SerialBT.println("STATE=DEMO");
  } else if (act != ACT_NONE) {
    mode = MODE_IDLE;
    switch (act) {
      case ACT_STOP:
        requestStop();
        home(200);
        SerialBT.println("STATE=STOP");
        break;
      case ACT_ZERO:
        stopRequested = false;
        home(300);
        SerialBT.println("STATE=ZERO");
        break;
      case ACT_MOONWALK:
        SerialBT.println("STATE=MOONWALK");
        moonwalker(3, 420, 28, +1);
        break;
      case ACT_WIGGLE:
        SerialBT.println("STATE=WIGGLE");
        wiggle(6, 250, 20);
        break;
      case ACT_RIGHT_LEG:
        SerialBT.println("STATE=RIGHT_LEG");
        rightLegTest();
        break;
      case ACT_LEFT_LEG:
        SerialBT.println("STATE=LEFT_LEG");
        leftLegTest();
        break;
      default: break;
    }
  }

  // DEMO modunda: durmadan karışık dans (STOP veya başka komut gelene kadar)
  if (mode == MODE_DEMO && !stopRequested) {
    demoDanceOnce(); // shouldAbort() yeni komut görünce hemen çıkacak
  }

  delay(20);
}
