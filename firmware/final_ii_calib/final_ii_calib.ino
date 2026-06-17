// ===================== HARDWARE SERIAL ======================
#include <HardwareSerial.h>

HardwareSerial HoverSerial(1);

#define HOVER_RX 20
#define HOVER_TX 19

#define SERIAL_BAUD 115200
#define HOVER_BAUD  115200

#define START_FRAME 0xABCD
#define MAX_PWR     1000
#define SEND_HZ     50
// ============================================================


// ===================== DATA STRUCTS =========================
struct __attribute__((packed)) SerialCommand {
  uint16_t start;
  int16_t  steer;
  int16_t  speed;
  uint16_t checksum;
};
SerialCommand Command;

struct __attribute__((packed)) SerialFeedback {
  uint16_t start;
  int16_t  cmd1;
  int16_t  cmd2;
  int16_t  speedR_meas;
  int16_t  speedL_meas;
  int16_t  batVoltage;
  int16_t  boardTemp;
  uint16_t cmdLed;
  uint16_t checksum;
};
SerialFeedback Feedback;
SerialFeedback NewFeedback;

uint8_t  rxIdx = 0;
uint16_t bufStartFrame = 0;
uint8_t *rxPtr;
uint8_t  inByte = 0, prevByte = 0;
// ============================================================


// ===================== TIMERS ================================
const unsigned long SEND_INTERVAL_MS      = 1000UL / SEND_HZ;
const unsigned long ENC_PRINT_INTERVAL_MS = 100;

unsigned long lastSendMs = 0;
unsigned long lastEncMs  = 0;
// ============================================================


// ===================== MOTOR TARGETS & RAMP =================
int16_t tgtR = 0;
int16_t tgtL = 0;
int16_t curR = 0;
int16_t curL = 0;

const int16_t rampStep = 20;
// ============================================================


// ===================== ENCODERS =============================
#define ENC_L_A 36
#define ENC_L_B 37
#define ENC_R_A 16
#define ENC_R_B 17

volatile long leftPos  = 0;
volatile long rightPos = 0;

// [THEIRS] quadrature state machine — correct, noise-immune
volatile uint8_t leftEncState  = 0;
volatile uint8_t rightEncState = 0;
const int8_t enc_table[16] = {0, 1, -1, 0, -1, 0, 0, 1, 1, 0, 0, -1, 0, -1, 1, 0};
// ============================================================


// ===================== [CALIB] VELOCITY PARAMS ==============
// Edit these to match your robot
const float WHEEL_RADIUS    = 0.08f;  // meters
const float WHEEL_BASE      = 0.60f;  // meters (distance between wheels)
const long  TICKS_PER_REV_L = 875;   // left encoder ticks per revolution
const long  TICKS_PER_REV_R = 798;   // right encoder ticks per revolution

// [MINE] pre-calculated in setup() — avoids repeating PI multiply every loop
// [THEIRS] x4 factor baked in: CHANGE on 2 pins = 4 edges per revolution
float METERS_PER_TICK_L = 0.0f;
float METERS_PER_TICK_R = 0.0f;

// [MINE] separate velocity timestamp — independent from print timer
long          prevLeftPos  = 0;
long          prevRightPos = 0;
unsigned long prevVelMs    = 0;

// [MINE] 3-sample moving average
#define VEL_AVG_N 3
float velL_buf[VEL_AVG_N] = {0, 0, 0};
float velR_buf[VEL_AVG_N] = {0, 0, 0};
int   velBufIdx = 0;

// [MINE] last command for CMD echo
int16_t lastCmdR = 0;
int16_t lastCmdL = 0;

float pushAvg(float* buf, float newVal) {
  buf[velBufIdx % VEL_AVG_N] = newVal;
  float sum = 0;
  for (int i = 0; i < VEL_AVG_N; i++) sum += buf[i];
  return sum / VEL_AVG_N;
}
// ============================================================


// ===================== HELPERS ==============================
static inline int16_t clampPwr(int32_t v) {
  if (v >  MAX_PWR) v =  MAX_PWR;
  if (v < -MAX_PWR) v = -MAX_PWR;
  return (int16_t)v;
}

void SendRaw(int16_t uSteer, int16_t uSpeed) {
  Command.start    = START_FRAME;
  Command.steer    = uSteer;
  Command.speed    = uSpeed;
  Command.checksum = Command.start ^ Command.steer ^ Command.speed;
  HoverSerial.write((uint8_t*)&Command, sizeof(Command));
}

void SEND_R_L(int16_t PWR_R, int16_t PWR_L) {
  int32_t speed = ((int32_t)PWR_L + (int32_t)PWR_R) / 2;
  int32_t steer = ((int32_t)PWR_R - (int32_t)PWR_L) / 2;
  SendRaw(clampPwr(steer), clampPwr(speed));
}
// ============================================================


// ===================== PC COMMAND ===========================
void readPcCommand() {
  if (Serial.available() > 0) {
    int16_t cmdR = (int16_t)Serial.parseInt();
    int16_t cmdL = (int16_t)Serial.parseInt();

    if (Serial.available()) Serial.read();

    cmdR = constrain(cmdR, -250, 250);
    cmdL = constrain(cmdL, -250, 250);

    tgtR = clampPwr((long)cmdR * MAX_PWR / 250);
    tgtL = clampPwr((long)cmdL * MAX_PWR / 250);

    // [MINE] store for CMD echo
    lastCmdR = cmdR;
    lastCmdL = cmdL;
  }
}
// ============================================================


// ===================== ENCODER ISRs =========================
// [THEIRS] state machine lookup — immune to double-counting noise
void IRAM_ATTR onLeftChange() {
  uint8_t state = (digitalRead(ENC_L_A) << 1) | digitalRead(ENC_L_B);
  leftEncState  = ((leftEncState << 2) | state) & 0x0F;
  leftPos      += enc_table[leftEncState];
}

void IRAM_ATTR onRightChange() {
  uint8_t state  = (digitalRead(ENC_R_A) << 1) | digitalRead(ENC_R_B);
  rightEncState  = ((rightEncState << 2) | state) & 0x0F;
  rightPos      += enc_table[rightEncState];
}
// ============================================================


// ===================== SETUP ================================
void setup() {
  Serial.begin(SERIAL_BAUD);
  Serial.setTimeout(10);

  HoverSerial.begin(HOVER_BAUD, SERIAL_8N1, HOVER_RX, HOVER_TX);

  pinMode(ENC_L_A, INPUT_PULLUP);
  pinMode(ENC_L_B, INPUT_PULLUP);
  pinMode(ENC_R_A, INPUT_PULLUP);
  pinMode(ENC_R_B, INPUT_PULLUP);

  // [THEIRS] one shared ISR per wheel, handles both A and B pins
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), onLeftChange, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_L_B), onLeftChange, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), onRightChange, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_B), onRightChange, CHANGE);

  leftPos  = 0;  rightPos  = 0;
  prevLeftPos = 0; prevRightPos = 0;

  // [MINE] pre-calculate once — (2*PI*R) / (TICKS_PER_REV * 4)
  METERS_PER_TICK_L = (2.0f * PI * WHEEL_RADIUS) / (TICKS_PER_REV_L * 4.0f);
  METERS_PER_TICK_R = (2.0f * PI * WHEEL_RADIUS) / (TICKS_PER_REV_R * 4.0f);

  delay(100);
  prevVelMs = millis();
  lastEncMs = millis();

  Serial.println("\n[ESP32] Hoverboard + Encoders READY  [CALIB MODE]");
  Serial.println("Send: <right_cmd> <left_cmd>   e.g. 50 50");
}
// ============================================================


// ===================== LOOP =================================
void loop() {
  readPcCommand();

  unsigned long now = millis();

  // ── Motor ramp & send (50 Hz) ─────────────────────────────
  if (now - lastSendMs >= SEND_INTERVAL_MS) {
    lastSendMs = now;

    int16_t dR = constrain(tgtR - curR, -rampStep, rampStep);
    int16_t dL = constrain(tgtL - curL, -rampStep, rampStep);
    curR += dR;
    curL += dL;

    SEND_R_L(curR, curL);
  }

  // ── Velocity print (10 Hz) ────────────────────────────────
  if (now - lastEncMs >= ENC_PRINT_INTERVAL_MS) {
    lastEncMs = now;

    // [MINE] use dedicated prevVelMs — not coupled to print timer
    unsigned long dt_ms = now - prevVelMs;

    // [MINE] dt guard — skip and wait if interval too short
    if (dt_ms >= 50) {
      float dt_s = dt_ms / 1000.0f;

      // atomic read
      long L, R;
      noInterrupts();
      L = leftPos;
      R = rightPos;
      interrupts();

      long deltaL = L - prevLeftPos;
      long deltaR = R - prevRightPos;

      prevLeftPos  = L;
      prevRightPos = R;
      prevVelMs    = now;

      // [THEIRS] x4 in METERS_PER_TICK  [MINE] no repeated PI multiply
      float rawVL = (deltaL * METERS_PER_TICK_L) / dt_s;
      float rawVR = (deltaR * METERS_PER_TICK_R) / dt_s;

      // [MINE] 3-sample moving average
      float smoothVL = pushAvg(velL_buf, rawVL);
      float smoothVR = pushAvg(velR_buf, rawVR);
      velBufIdx++;

      // [MINE] clean output with CMD echo
      Serial.print("CMD: ");
      Serial.print(lastCmdR);
      Serial.print(" ");
      Serial.print(lastCmdL);
      Serial.print(" | VL: ");
      Serial.print(smoothVL, 3);
      Serial.print(" m/s | VR: ");
      Serial.print(smoothVR, 3);
      Serial.println(" m/s");
    }
  }
}
// ============================================================
