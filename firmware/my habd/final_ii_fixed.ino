// ===================== IMU ======================
#include <Wire.h>
#include <MPU9250_WE.h>

#define MPU9250_ADDR 0x68
#define DEG_TO_RAD 0.01745329251

MPU9250_WE imu = MPU9250_WE(MPU9250_ADDR);

float gx, gy, gz;
float ax, ay, az;

float gx_bias = 7.368673;
float gy_bias = -5.246443;
float gz_bias = 0.654472;

unsigned long lastIMUMs = 0;
const unsigned long IMU_INTERVAL_MS = 10;

// ===== IMU AVERAGING =====
float sum_gx = 0, sum_gy = 0, sum_gz = 0;
float sum_ax = 0, sum_ay = 0, sum_az = 0;
int imu_count = 0;
// ===================================================


// ===================== ORIGINAL CODE ======================
#include <HardwareSerial.h>

HardwareSerial HoverSerial(1);

#define HOVER_RX 20
#define HOVER_TX 19

#define SERIAL_BAUD 115200
#define HOVER_BAUD  115200

#define START_FRAME 0xABCD
#define MAX_PWR     1000
#define SEND_HZ     50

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

uint8_t rxIdx = 0;
uint16_t bufStartFrame = 0;
uint8_t *rxPtr;
uint8_t inByte = 0, prevByte = 0;

const unsigned long SEND_INTERVAL_MS = 1000UL / SEND_HZ;
unsigned long lastSendMs = 0;

int16_t tgtR = 0;
int16_t tgtL = 0;
int16_t curR = 0;
int16_t curL = 0;

const int16_t rampStep = 20;

// ===== ENCODERS =====
#define ENC_L_A 36
#define ENC_L_B 37
#define ENC_R_A 16
#define ENC_R_B 17

volatile long leftPos  = 0;
volatile long rightPos = 0;

unsigned long lastEncMs = 0;
const unsigned long ENC_PRINT_INTERVAL_MS = 100;
// ===================================================


// ===================== HELPERS ======================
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
// ===================================================


// ======================================================================
// FIX 3: ROBUST QUADRATURE ENCODER DECODING (16-state lookup table)
// ----------------------------------------------------------------------
// WHY: The original digitalRead() ISR approach reads pin states sequentially,
//      not atomically. On a fast encoder, both pins can change before the
//      second digitalRead() executes, causing missed ticks, double-counts,
//      and noise amplification — especially at speed.
//
// FIX: Use a 16-entry lookup table indexed by [prevState<<2 | currState].
//      Each ISR captures both pins in one PORT read (atomic), computes the
//      2-bit state, and looks up the correct ±1/0 action.
//      Invalid transitions (noise/bounce) map to 0 — silently ignored.
//
// IMPORTANT — METERS_PER_TICK divisor:
//   CHANGE interrupts fire on BOTH edges of BOTH channels → 4 counts per
//   physical encoder cycle. TICKS_PER_REV already counts electrical cycles,
//   so we divide by 4 here to keep the metres/tick consistent.
// ======================================================================

// === FIXED === 16-state quadrature lookup: index = (prev<<2)|curr
// Values: +1 (forward), -1 (backward), 0 (invalid/no-change)
static const int8_t QEM[16] = {
  0, -1,  1,  0,   // prev=00: curr=00,01,10,11
  1,  0,  0, -1,   // prev=01
 -1,  0,  0,  1,   // prev=10
  0,  1, -1,  0    // prev=11
};

// === FIXED === Per-encoder previous 2-bit state (A=bit1, B=bit0)
volatile uint8_t encL_prevState = 0;  // === FIXED ===
volatile uint8_t encR_prevState = 0;  // === FIXED ===

// === FIXED === LEFT encoder ISR — called on CHANGE of either L_A or L_B
void IRAM_ATTR onLeftEncoder() {
  // Read both pins atomically via direct GPIO register access
  // gpio_input_get() returns all 32 GPIO states in one instruction — no race condition
  uint32_t pins = GPIO.in;                                    // === FIXED ===
  uint8_t a = (pins >> ENC_L_A) & 1;                         // === FIXED ===
  uint8_t b = (pins >> ENC_L_B) & 1;                         // === FIXED ===
  uint8_t currState = (a << 1) | b;                          // === FIXED ===
  uint8_t idx = (encL_prevState << 2) | currState;           // === FIXED ===
  leftPos += QEM[idx];                                        // === FIXED ===
  encL_prevState = currState;                                 // === FIXED ===
}

// === FIXED === RIGHT encoder ISR — called on CHANGE of either R_A or R_B
void IRAM_ATTR onRightEncoder() {
  uint32_t pins = GPIO.in;                                    // === FIXED ===
  uint8_t a = (pins >> ENC_R_A) & 1;                         // === FIXED ===
  uint8_t b = (pins >> ENC_R_B) & 1;                         // === FIXED ===
  uint8_t currState = (a << 1) | b;                          // === FIXED ===
  uint8_t idx = (encR_prevState << 2) | currState;           // === FIXED ===
  rightPos += QEM[idx];                                       // === FIXED ===
  encR_prevState = currState;                                 // === FIXED ===
}
// ===================================================


// ======================================================================
// CLOSED-LOOP VELOCITY CONTROL — DECLARATIONS
// ----------------------------------------------------------------------
// Controller gains (safe starting values per spec)
// ======================================================================

// === FIXED === Reduced gains — previous values (Kp=20, Kb=10) were too
//              aggressive and caused oscillation at low speeds.
float Kp = 10.0f;   // === FIXED === proportional velocity gain (PWM / (m/s))
float Kb =  3.0f;   // === FIXED === wheel-balancing gain

// Wheel physical constants
const float WHEEL_RADIUS      = 0.1f;     // metres
const float TICKS_PER_REV_L   = 875.0f;  // left encoder electrical cycles/rev
const float TICKS_PER_REV_R   = 798.0f;  // right encoder electrical cycles/rev

// === FIXED === Divide by 4 because CHANGE interrupts on both channels
//              fire 4 times per electrical cycle (both edges, both pins).
//              Without this, velocity is overestimated by 4×.
const float METERS_PER_TICK_L = (2.0f * PI * WHEEL_RADIUS) / (TICKS_PER_REV_L * 4.0f); // === FIXED ===
const float METERS_PER_TICK_R = (2.0f * PI * WHEEL_RADIUS) / (TICKS_PER_REV_R * 4.0f); // === FIXED ===

// Measured wheel velocities (m/s) — written by velocity block, read by controller
float VL = 0.0f;
float VR = 0.0f;

// Target velocities derived from ROS2 command (m/s)
float target_VL = 0.0f;
float target_VR = 0.0f;

// === FIXED === Velocity is now computed at 50 Hz inside the motor block.
//              These replace the old 10 Hz prevLeftPos/prevRightPos.
//              They track the encoder snapshot taken each motor tick.
long prevLeftPos_ctrl  = 0;  // === FIXED ===
long prevRightPos_ctrl = 0;  // === FIXED ===

// Safety: maximum absolute correction the controller may apply
const float MAX_CORR = 200.0f;  // ±200 PWM units

// ======================================================================
// FIX 4A: NON-BLOCKING SERIAL RECEIVE BUFFER
// ----------------------------------------------------------------------
// WHY: Serial.parseInt() blocks until timeout (up to Serial.setTimeout ms).
//      On a 50 Hz loop this introduces up to 10 ms stalls every call, which
//      disrupts motor timing and IMU sampling.
//
// FIX: Accumulate bytes into a char buffer; parse only when '\n' arrives.
//      No blocking whatsoever — each loop() call drains only what is already
//      in the UART FIFO.
// ======================================================================

// === FIXED === Non-blocking serial parse buffer
static char  pcBuf[32];        // === FIXED === raw byte accumulation buffer
static uint8_t pcBufIdx = 0;   // === FIXED === write index into pcBuf

// ======================================================================
// FIX 4B: COMMAND WATCHDOG
// ----------------------------------------------------------------------
// WHY: If ROS2 crashes or the serial cable is unplugged, the robot keeps
//      driving at the last commanded speed — a safety hazard.
//
// FIX: Track the timestamp of the last valid command. If more than
//      WATCHDOG_MS milliseconds pass without a new command, zero all targets.
// ======================================================================

// === FIXED === Watchdog constants and state
const unsigned long WATCHDOG_MS = 500;      // === FIXED === 500 ms timeout
unsigned long lastCmdMs = 0;                // === FIXED === timestamp of last valid command

// Max wheel speed at full PWM — used to map PWM target → m/s target.
// Tune this once to match your robot's actual top speed.
const float MAX_WHEEL_VEL_MS = 2.0f;


// ======================================================================
// FIX 4A: REPLACEMENT readPcCommand() — non-blocking, '\n'-terminated
// ======================================================================

// === FIXED === Replaces the blocking Serial.parseInt() version.
void readPcCommand() {

  // --- Watchdog check (runs every loop iteration) ---
  // === FIXED === If no command has arrived within WATCHDOG_MS, stop the robot.
  if ((millis() - lastCmdMs) > WATCHDOG_MS) {
    tgtL = 0;           // === FIXED === zero PWM target
    tgtR = 0;           // === FIXED ===
    target_VL = 0.0f;   // === FIXED === zero velocity target for controller
    target_VR = 0.0f;   // === FIXED ===
  }

  // --- Drain whatever bytes are currently in the UART FIFO (non-blocking) ---
  while (Serial.available() > 0) {                      // === FIXED ===
    char c = (char)Serial.read();                       // === FIXED ===

    if (c == '\n' || c == '\r') {                       // === FIXED === end of message
      if (pcBufIdx > 0) {                               // === FIXED === ignore empty lines
        pcBuf[pcBufIdx] = '\0';                         // === FIXED === null-terminate

        // --- Parse "left right" from the accumulated buffer ---
        // === FIXED === sscanf is safe here — buffer is null-terminated and bounded.
        int rawL = 0, rawR = 0;                         // === FIXED ===
        if (sscanf(pcBuf, "%d %d", &rawL, &rawR) == 2) { // === FIXED ===

          // Clamp to allowed range (matches original constrain logic)
          rawL = constrain(rawL, -250, 250);            // === FIXED ===
          rawR = constrain(rawR, -250, 250);            // === FIXED ===

          // Scale to PWM (matches original formula exactly)
          tgtL = clampPwr((long)rawL * MAX_PWR / 250); // === FIXED ===
          tgtR = clampPwr((long)rawR * MAX_PWR / 250); // === FIXED ===

          // Derive target velocity for the closed-loop controller
          target_VL = ((float)tgtL / (float)MAX_PWR) * MAX_WHEEL_VEL_MS; // === FIXED ===
          target_VR = ((float)tgtR / (float)MAX_PWR) * MAX_WHEEL_VEL_MS; // === FIXED ===

          lastCmdMs = millis();  // === FIXED === reset watchdog on valid parse
        }
      }
      pcBufIdx = 0;  // === FIXED === reset buffer regardless (clears bad frames too)

    } else {
      // Accumulate character; guard against overflow
      if (pcBufIdx < (sizeof(pcBuf) - 1)) {            // === FIXED ===
        pcBuf[pcBufIdx++] = c;                          // === FIXED ===
      } else {
        pcBufIdx = 0;  // === FIXED === overflow — discard and restart
      }
    }
  }
}
// ===================================================


// ===================== SETUP ======================
void setup() {
  Serial.begin(SERIAL_BAUD);
  // === FIXED === Remove Serial.setTimeout() — no longer needed because
  //              readPcCommand() is fully non-blocking (no parseInt calls).
  // Serial.setTimeout(10);  ← intentionally removed

  HoverSerial.begin(HOVER_BAUD, SERIAL_8N1, HOVER_RX, HOVER_TX);

  pinMode(ENC_L_A, INPUT_PULLUP);
  pinMode(ENC_L_B, INPUT_PULLUP);
  pinMode(ENC_R_A, INPUT_PULLUP);
  pinMode(ENC_R_B, INPUT_PULLUP);

  // === FIXED === Capture initial encoder pin states before enabling interrupts.
  //              Without this, the first ISR call sees prevState=0 which may be
  //              wrong and inject a spurious ±1 tick.
  encL_prevState = (digitalRead(ENC_L_A) << 1) | digitalRead(ENC_L_B); // === FIXED ===
  encR_prevState = (digitalRead(ENC_R_A) << 1) | digitalRead(ENC_R_B); // === FIXED ===

  // === FIXED === Each encoder now uses ONE ISR per encoder (not four).
  //              A single ISR reads both pins atomically — no per-pin ISR needed.
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), onLeftEncoder,  CHANGE); // === FIXED ===
  attachInterrupt(digitalPinToInterrupt(ENC_L_B), onLeftEncoder,  CHANGE); // === FIXED ===
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), onRightEncoder, CHANGE); // === FIXED ===
  attachInterrupt(digitalPinToInterrupt(ENC_R_B), onRightEncoder, CHANGE); // === FIXED ===

  // ===== IMU INIT =====
  Wire.begin(8, 9);

  if (!imu.init()) {
    Serial.println("IMU NOT CONNECTED!");
    while (1);
  }

  imu.setAccRange(MPU9250_ACC_RANGE_2G);
  imu.setGyrRange(MPU9250_GYRO_RANGE_250);

  delay(1000);

  // === FIXED === Initialise watchdog timestamp so robot doesn't instantly
  //              e-stop before the first ROS2 command arrives after boot.
  lastCmdMs = millis();  // === FIXED ===

  Serial.println("SYSTEM READY");
}
// ===================================================


// ===================== LOOP ======================
void loop() {
  readPcCommand();   // non-blocking, includes watchdog

  unsigned long now = millis();

  // ===== MOTOR + CLOSED-LOOP CONTROLLER (50 Hz) =====
  if (now - lastSendMs >= SEND_INTERVAL_MS) {
    lastSendMs = now;

    // --- Ramp motor commands toward targets (unchanged original logic) ---
    int16_t dR = constrain(tgtR - curR, -rampStep, rampStep);
    int16_t dL = constrain(tgtL - curL, -rampStep, rampStep);

    curR += dR;
    curL += dL;

    // ======================================================================
    // FIX 2: VELOCITY COMPUTATION MOVED TO 50 Hz (same rate as motor loop)
    // ----------------------------------------------------------------------
    // WHY: Computing VL/VR at 10 Hz while the controller runs at 50 Hz means
    //      the controller uses data that is up to 100 ms stale — 5 control
    //      cycles old. This makes the P controller effectively an integrator
    //      because it keeps correcting with the same old error.
    //
    // FIX: Read encoder deltas here, every motor tick (20 ms), and compute
    //      fresh VL/VR immediately before applying the controller.
    //      dt is now exactly SEND_INTERVAL_MS (20 ms = 0.020 s).
    //
    //      The 10 Hz encoder block below retains the L/R snapshot for
    //      telemetry printing only — it no longer drives VL/VR.
    // ======================================================================

    // --- Atomic encoder snapshot ---
    long L_now, R_now;
    noInterrupts();                          // === FIXED ===
    L_now = leftPos;                         // === FIXED ===
    R_now = rightPos;                        // === FIXED ===
    interrupts();                            // === FIXED ===

    // --- Tick deltas since last motor tick ---
    long deltaL = L_now - prevLeftPos_ctrl;  // === FIXED ===
    long deltaR = R_now - prevRightPos_ctrl; // === FIXED ===
    prevLeftPos_ctrl = L_now;                // === FIXED ===
    prevRightPos_ctrl = R_now;               // === FIXED ===

    // --- Convert ticks to m/s using the 50 Hz dt ---
    // dt = SEND_INTERVAL_MS / 1000 = 0.020 s
    const float dt_ctrl = (float)SEND_INTERVAL_MS / 1000.0f;  // === FIXED ===
    VL = ((float)deltaL * METERS_PER_TICK_L) / dt_ctrl;       // === FIXED ===
    VR = ((float)deltaR * METERS_PER_TICK_R) / dt_ctrl;       // === FIXED ===

    // ======================================================================
    // FIX 1: PURE PROPORTIONAL CONTROLLER (no accumulation)
    // ----------------------------------------------------------------------
    // WHY: The previous implementation used corr += Kp * error each tick.
    //      Because corr persisted across ticks and was never reset per cycle,
    //      this was mathematically identical to an integrator:
    //        corr(t) = corr(t-1) + Kp*error(t)   ← pure I term, not P
    //      An integrator without windup limiting causes exponential buildup
    //      and oscillation, especially with low velocities and noisy encoders.
    //
    // FIX: Recompute corr from scratch every tick — pure P:
    //        corr = Kp * error           (no memory of previous corr)
    //      The balance term is also stateless and applied in the same step.
    //      This guarantees stability proportional to error magnitude only.
    // ======================================================================

    // --- Velocity errors (m/s) ---
    float error_L = target_VL - VL;   // === FIXED === left  wheel velocity error
    float error_R = target_VR - VR;   // === FIXED === right wheel velocity error

    // --- Pure proportional correction (no accumulation — see WHY above) ---
    float corr_L = Kp * error_L;      // === FIXED === recomputed each tick, not accumulated
    float corr_R = Kp * error_R;      // === FIXED ===

    // --- Balancing term: corrects left/right mismatch during straight motion ---
    // balance_error > 0 → left is faster → slow left, speed up right
    float balance_error = VL - VR;            // === FIXED ===
    corr_L -= Kb * balance_error;             // === FIXED ===
    corr_R += Kb * balance_error;             // === FIXED ===

    // --- Clamp corrections (prevents large spikes from noisy velocity) ---
    corr_L = constrain(corr_L, -MAX_CORR, MAX_CORR);  // === FIXED ===
    corr_R = constrain(corr_R, -MAX_CORR, MAX_CORR);  // === FIXED ===

    // --- When fully stopped, force corrections to zero ---
    // Avoids applying noise-driven corrections when the robot should be still.
    if (target_VL == 0.0f && target_VR == 0.0f) {  // === FIXED ===
      corr_L = 0.0f;                                // === FIXED ===
      corr_R = 0.0f;                                // === FIXED ===
    }

    // --- Apply correction to ramped commands and send ---
    int16_t adjL = clampPwr((int32_t)curL + (int32_t)corr_L);  // === FIXED ===
    int16_t adjR = clampPwr((int32_t)curR + (int32_t)corr_R);  // === FIXED ===

    SEND_R_L(adjR, adjL);
  }

  // ===== IMU (100 Hz) =====
  if (now - lastIMUMs >= IMU_INTERVAL_MS) {
    lastIMUMs = now;

    xyzFloat g = imu.getGyrValues();
    xyzFloat a = imu.getAccRawValues();

    float _gx = (g.x - gx_bias) * DEG_TO_RAD;
    float _gy = (g.y - gy_bias) * DEG_TO_RAD;
    float _gz = (g.z - gz_bias) * DEG_TO_RAD;

    float _ax = (a.x / 16384.0) * 9.81;
    float _ay = (a.y / 16384.0) * 9.81;
    float _az = (a.z / 16384.0) * 9.81;

    sum_gx += _gx;
    sum_gy += _gy;
    sum_gz += _gz;

    sum_ax += _ax;
    sum_ay += _ay;
    sum_az += _az;

    imu_count++;
  }

  // ===== OUTPUT / TELEMETRY (10 Hz) =====
  // NOTE: VL and VR are now computed in the 50 Hz motor block above.
  //       This block only reads encoder positions for telemetry printing.
  //       It no longer drives any control logic.
  if (now - lastEncMs >= ENC_PRINT_INTERVAL_MS) {
    lastEncMs = now;

    // Read encoder positions for telemetry (snapshot already taken in motor block)
    long L, R;
    noInterrupts();
    L = leftPos;
    R = rightPos;
    interrupts();

    float out_gx = gx, out_gy = gy, out_gz = gz;
    float out_ax = ax, out_ay = ay, out_az = az;

    if (imu_count > 0) {
      out_gx = sum_gx / imu_count;
      out_gy = sum_gy / imu_count;
      out_gz = sum_gz / imu_count;

      out_ax = sum_ax / imu_count;
      out_ay = sum_ay / imu_count;
      out_az = sum_az / imu_count;
    }

    // reset accumulators
    sum_gx = sum_gy = sum_gz = 0;
    sum_ax = sum_ay = sum_az = 0;
    imu_count = 0;

    Serial.print("ENC ");
    Serial.print(L);
    Serial.print(" ");
    Serial.print(R);

    Serial.print(" IMU ");
    Serial.print(out_gx, 4); Serial.print(" ");
    Serial.print(out_gy, 4); Serial.print(" ");
    Serial.print(out_gz, 4); Serial.print(" ");
    Serial.print(out_ax, 3); Serial.print(" ");
    Serial.print(out_ay, 3); Serial.print(" ");
    Serial.println(out_az, 3);
  }
}
