// =============================================================================
//  DIFFERENTIAL DRIVE ROBOT — ESP32 FIRMWARE
//  Hoverboard motors | Quadrature encoders | MPU9250 IMU | ROS2 serial input
//
//  MERGE LOG — what came from where and why:
//
//  FROM my version (final_ii_fixed):
//    ✔ GPIO.in atomic pin read in ISR          (prevents race condition)
//    ✔ Initial prevState capture before ISR    (prevents spurious first tick)
//    ✔ Simple unnormalised balance term        (predictable at all speeds)
//    ✔ Linear PWM→velocity mapping             (smooth, portable, Nav2-friendly)
//    ✔ Non-blocking serial + watchdog          (safety-critical)
//    ✔ Pure P controller (local corr variable) (no accumulation / no windup)
//
//  FROM user version (document 1):
//    ✔ Inline state-machine encoder decode     (cleaner, no separate prevState var)
//    ✔ Real measured dt (now - lastSendMs)     (handles millis() jitter correctly)
//    ✔ Velocity + command telemetry output     (far more useful for debugging)
//    ✔ Cleaner code section ordering           (helpers before ISR, logical flow)
// =============================================================================


// ===================== IMU ======================
#include <Wire.h>
#include <MPU9250_WE.h>

#define MPU9250_ADDR 0x68
#define DEG_TO_RAD   0.01745329251f

MPU9250_WE imu = MPU9250_WE(MPU9250_ADDR);

float gx_bias =  7.368673f;
float gy_bias = -5.246443f;
float gz_bias =  0.654472f;

unsigned long lastIMUMs = 0;
const unsigned long IMU_INTERVAL_MS = 10;   // 100 Hz

// IMU averaging accumulators (reset each telemetry cycle)
float sum_gx = 0, sum_gy = 0, sum_gz = 0;
float sum_ax = 0, sum_ay = 0, sum_az = 0;
int   imu_count = 0;
// ===================================================


// ===================== HOVERBOARD SERIAL ======================
#include <HardwareSerial.h>

HardwareSerial HoverSerial(1);

#define HOVER_RX    20
#define HOVER_TX    19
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

const unsigned long SEND_INTERVAL_MS = 1000UL / SEND_HZ;  // 20 ms
unsigned long lastSendMs = 0;

// Ramped motor commands (PWM units, ±MAX_PWR)
int16_t tgtR = 0, tgtL = 0;   // targets received from ROS2
int16_t curR = 0, curL = 0;   // current ramped values

const int16_t rampStep = 20;   // max PWM change per 20 ms tick
// ===================================================


// ===================== ENCODERS ======================
#define ENC_L_A 36
#define ENC_L_B 37
#define ENC_R_A 16
#define ENC_R_B 17

volatile long leftPos  = 0;
volatile long rightPos = 0;

// ---------------------------------------------------------------------------
// ENCODER DECODING STRATEGY — merged best of both versions
//
// STATE MACHINE  ← from user version (cleaner than separate prevState vars):
//   The 4-bit index (prevAB << 2 | currAB) into enc_table gives ±1 or 0.
//   The state variable itself encodes history; no separate prevState needed.
//
// ATOMIC PIN READ  ← from my version (fixes the critical race condition):
//   GPIO.in reads all 32 GPIO levels in a single 32-bit register load.
//   Two sequential digitalRead() calls allow the second pin to change
//   between reads, corrupting the quadrature decode at high speed.
//
// METERS_PER_TICK divisor of 4:
//   CHANGE interrupts on BOTH channels fire 4 counts per encoder cycle
//   (rising+falling × 2 pins). TICKS_PER_REV counts cycles, so ÷4 is needed.
// ---------------------------------------------------------------------------

// Quadrature decode table: index = (prevAB<<2 | currAB), value = ±1 or 0
// 0 entries = invalid transition (noise/glitch) — silently ignored
static const int8_t enc_table[16] = {
  0,  1, -1,  0,   // prev=00 → curr 00,01,10,11
 -1,  0,  0,  1,   // prev=01
  1,  0,  0, -1,   // prev=10
  0, -1,  1,  0    // prev=11
};

// State variables — upper 2 bits = prev AB, lower 2 bits = curr AB
// Initialised to real pin state in setup() to prevent spurious first tick
volatile uint8_t leftEncState  = 0;
volatile uint8_t rightEncState = 0;

// LEFT encoder ISR — triggered by CHANGE on either ENC_L_A or ENC_L_B
void IRAM_ATTR onLeftEncoder() {
  // Atomic read: both pin levels captured in one 32-bit register load (GPIO.in)
  // This eliminates the race condition where pin B changes between two digitalRead() calls
  uint32_t pins = GPIO.in;
  uint8_t  ab   = ((pins >> ENC_L_A) & 1) << 1 |   // A → bit 1
                  ((pins >> ENC_L_B) & 1);           // B → bit 0
  // Shift old state up, insert new state in low 2 bits, keep only 4 bits
  leftEncState = ((leftEncState << 2) | ab) & 0x0F;
  leftPos += enc_table[leftEncState];
}

// RIGHT encoder ISR — triggered by CHANGE on either ENC_R_A or ENC_R_B
void IRAM_ATTR onRightEncoder() {
  uint32_t pins = GPIO.in;
  uint8_t  ab   = ((pins >> ENC_R_A) & 1) << 1 |
                  ((pins >> ENC_R_B) & 1);
  rightEncState = ((rightEncState << 2) | ab) & 0x0F;
  rightPos += enc_table[rightEncState];
}

unsigned long lastEncMs = 0;
const unsigned long ENC_PRINT_INTERVAL_MS = 100;  // telemetry at 10 Hz
// ===================================================


// ===================== VELOCITY & CONTROL ======================
// ---------------------------------------------------------------------------
// GAINS — tuned conservatively for stability at low speeds
//   Kp: proportional velocity gain  [PWM / (m/s)]
//   Kb: wheel-balancing gain        [PWM / (m/s mismatch)]
//   Keep Kp small — hoverboard motors have significant deadband and lag.
// ---------------------------------------------------------------------------
float Kp = 8.0f;
float Kb = 2.0f;

const float WHEEL_RADIUS    = 0.1f;    // metres
const float TICKS_PER_REV_L = 875.0f; // electrical cycles per revolution, left
const float TICKS_PER_REV_R = 798.0f; // electrical cycles per revolution, right

// ÷4 because CHANGE on both channels = 4 ISR fires per encoder cycle
const float METERS_PER_TICK_L = (2.0f * PI * WHEEL_RADIUS) / (TICKS_PER_REV_L * 4.0f);
const float METERS_PER_TICK_R = (2.0f * PI * WHEEL_RADIUS) / (TICKS_PER_REV_R * 4.0f);

// Measured velocities (m/s) — updated every 50 Hz motor tick
float VL = 0.0f;
float VR = 0.0f;

// Target velocities (m/s) — set by readPcCommand() from ROS2 input
float target_VL = 0.0f;
float target_VR = 0.0f;

// Encoder snapshots for 50 Hz velocity delta calculation
long prevLeftPos  = 0;
long prevRightPos = 0;

const float MAX_CORR = 200.0f;  // clamp: controller correction bounded to ±200 PWM

// ---------------------------------------------------------------------------
// PWM → VELOCITY MAPPING  ← linear, from my version
//
// WHY NOT the step-function from the user version:
//   A step-function (if p<200 → 0.2, if p<400 → 0.35, ...) causes sudden
//   jumps in target_VL/VR. The P controller sees these as large instantaneous
//   errors and fires large correction spikes. It also encodes one robot's
//   battery voltage and motor wear — silently wrong on any other unit.
//
// Linear mapping is:
//   • Smooth (no discontinuities in target velocity)
//   • Portable (only MAX_WHEEL_VEL_MS needs tuning per robot)
//   • Proportional (Nav2 expects cmd_vel → velocity to be monotonic)
//
// Tune MAX_WHEEL_VEL_MS by driving the robot at full PWM and measuring speed.
// ---------------------------------------------------------------------------
const float MAX_WHEEL_VEL_MS = 2.0f;  // robot's true top speed at MAX_PWR (m/s)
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


// ===================== NON-BLOCKING SERIAL + WATCHDOG ======================
// ---------------------------------------------------------------------------
// Non-blocking parse  ← both versions agreed; kept here
//   Bytes are accumulated into serialBuf[]; parse fires only on '\n'.
//   No Serial.parseInt(), no blocking, no loop stalls.
//
// Watchdog  ← both versions agreed; kept here
//   If no valid command arrives within WATCHDOG_TIMEOUT_MS, zero all targets.
//   Critical for safety: robot stops if ROS2 crashes or cable disconnects.
// ---------------------------------------------------------------------------

char     serialBuf[32];
uint8_t  bufIdx = 0;

unsigned long lastCmdMs = 0;
const unsigned long WATCHDOG_TIMEOUT_MS = 500;

// Cached last command for telemetry display
int16_t lastCmdR = 0;
int16_t lastCmdL = 0;

void readPcCommand() {

  // --- Watchdog: zero targets if ROS2 goes silent ---
  if ((millis() - lastCmdMs) > WATCHDOG_TIMEOUT_MS) {
    tgtR = 0;  tgtL = 0;
    target_VR = 0.0f;  target_VL = 0.0f;
  }

  // --- Drain UART FIFO without blocking ---
  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    if (c == '\n' || c == '\r') {
      if (bufIdx > 0) {
        serialBuf[bufIdx] = '\0';

        int rawL = 0, rawR = 0;
        if (sscanf(serialBuf, "%d %d", &rawL, &rawR) == 2) {

          // Clamp input range (matches original logic)
          rawL = constrain(rawL, -250, 250);
          rawR = constrain(rawR, -250, 250);

          // Scale to PWM (matches original formula)
          tgtL = clampPwr((long)rawL * MAX_PWR / 250);
          tgtR = clampPwr((long)rawR * MAX_PWR / 250);

          // Linear velocity targets for the P controller
          // Smooth and proportional — no step discontinuities
          target_VL = ((float)tgtL / (float)MAX_PWR) * MAX_WHEEL_VEL_MS;
          target_VR = ((float)tgtR / (float)MAX_PWR) * MAX_WHEEL_VEL_MS;

          lastCmdL  = rawL;
          lastCmdR  = rawR;
          lastCmdMs = millis();  // reset watchdog
        }
      }
      bufIdx = 0;  // reset buffer on any newline (valid or not)

    } else {
      if (bufIdx < (sizeof(serialBuf) - 1)) {
        serialBuf[bufIdx++] = c;
      } else {
        bufIdx = 0;  // overflow — discard and restart
      }
    }
  }
}
// ===================================================


// ===================== SETUP ======================
void setup() {
  Serial.begin(SERIAL_BAUD);
  // No Serial.setTimeout() needed — readPcCommand() is fully non-blocking

  HoverSerial.begin(HOVER_BAUD, SERIAL_8N1, HOVER_RX, HOVER_TX);

  // Encoder pin modes
  pinMode(ENC_L_A, INPUT_PULLUP);
  pinMode(ENC_L_B, INPUT_PULLUP);
  pinMode(ENC_R_A, INPUT_PULLUP);
  pinMode(ENC_R_B, INPUT_PULLUP);

  // Capture real pin state BEFORE attaching interrupts.
  // Without this, the first ISR call sees leftEncState=0 regardless of actual
  // pin levels, injecting a spurious ±1 tick into the position counter.
  // Build initial state as (AB << 2 | AB) so prev==curr → enc_table returns 0.
  uint8_t initL = ((digitalRead(ENC_L_A) << 1) | digitalRead(ENC_L_B)) & 0x03;
  uint8_t initR = ((digitalRead(ENC_R_A) << 1) | digitalRead(ENC_R_B)) & 0x03;
  leftEncState  = (initL << 2) | initL;   // prev=curr → no tick on first ISR
  rightEncState = (initR << 2) | initR;

  // Attach interrupts — one shared ISR per encoder reads both pins atomically
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), onLeftEncoder,  CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_L_B), onLeftEncoder,  CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), onRightEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_B), onRightEncoder, CHANGE);

  // IMU init
  Wire.begin(8, 9);

  if (!imu.init()) {
    Serial.println("IMU NOT CONNECTED!");
    while (1);
  }

  imu.setAccRange(MPU9250_ACC_RANGE_2G);
  imu.setGyrRange(MPU9250_GYRO_RANGE_250);

  delay(1000);

  // Initialise timestamps — prevents false watchdog e-stop and zero dt on first tick
  lastSendMs = millis();
  lastCmdMs  = millis();

  Serial.println("SYSTEM READY");
}
// ===================================================


// ===================== LOOP ======================
void loop() {
  readPcCommand();  // non-blocking drain + watchdog check

  unsigned long now = millis();

  // ===========================================================================
  // MOTOR + CLOSED-LOOP VELOCITY CONTROLLER  (50 Hz)
  // ===========================================================================
  if (now - lastSendMs >= SEND_INTERVAL_MS) {

    // -------------------------------------------------------------------------
    // REAL dt MEASUREMENT  ← from user version
    //
    // WHY: millis() jitter means the loop doesn't fire at exactly 20 ms every
    //      tick. Using a fixed constant (0.020 s) accumulates small dt errors
    //      into velocity bias over time. Measuring actual elapsed time is more
    //      accurate and self-correcting.
    // -------------------------------------------------------------------------
    float dt = (float)(now - lastSendMs) / 1000.0f;  // actual elapsed seconds
    lastSendMs = now;

    // Guard against dt=0 (should never happen, but prevents division by zero)
    if (dt <= 0.0f) dt = (float)SEND_INTERVAL_MS / 1000.0f;

    // --- Watchdog: also checked here to guarantee tgt=0 even if readPcCommand
    //     hasn't been called recently (e.g. IMU blocking longer than expected)
    if ((now - lastCmdMs) > WATCHDOG_TIMEOUT_MS) {
      tgtR = 0;  tgtL = 0;
      target_VR = 0.0f;  target_VL = 0.0f;
    }

    // --- Velocity computation at 50 Hz ---
    // Atomic encoder snapshot
    long L_now, R_now;
    noInterrupts();
    L_now = leftPos;
    R_now = rightPos;
    interrupts();

    long deltaL = L_now - prevLeftPos;
    long deltaR = R_now - prevRightPos;
    prevLeftPos  = L_now;
    prevRightPos = R_now;

    // Convert tick delta to linear velocity (m/s) using real dt
    VL = ((float)deltaL * METERS_PER_TICK_L) / dt;
    VR = ((float)deltaR * METERS_PER_TICK_R) / dt;

    // --- Ramp motor commands toward ROS2 targets (original ramp logic intact) ---
    curR += constrain(tgtR - curR, -rampStep, rampStep);
    curL += constrain(tgtL - curL, -rampStep, rampStep);

    // -------------------------------------------------------------------------
    // PURE PROPORTIONAL CONTROLLER
    //
    // corr is a LOCAL variable — recomputed from scratch every tick.
    // There is NO accumulation across ticks, so there is NO integral windup.
    //
    // BALANCE TERM  ← simple unnormalised form from my version
    //
    // WHY NOT normalised (÷ max(0.1, |target_VL|)) as in user version:
    //   When target_VL is large, the denominator grows and the balance
    //   correction shrinks toward zero — suppressing straight-line correction
    //   exactly when it's most needed (cruising speed). The simple form keeps
    //   Kb constant and predictable at all speeds.
    // -------------------------------------------------------------------------
    float error_L = target_VL - VL;
    float error_R = target_VR - VR;

    float corr_L = Kp * error_L;   // pure P — no memory of previous corr
    float corr_R = Kp * error_R;

    // Balance: if left is faster than right, nudge left down and right up
    float balance_error = VL - VR;
    corr_L -= Kb * balance_error;
    corr_R += Kb * balance_error;

    // Clamp: prevent large velocity spikes (e.g. encoder glitch) from
    //        slamming the motors to full power
    corr_L = constrain(corr_L, -MAX_CORR, MAX_CORR);
    corr_R = constrain(corr_R, -MAX_CORR, MAX_CORR);

    // When commanded to stop, force corrections to zero.
    // Prevents encoder noise from causing creep when the robot should be still.
    if (target_VL == 0.0f && target_VR == 0.0f) {
      corr_L = 0.0f;
      corr_R = 0.0f;
    }

    // Apply closed-loop correction to ramped command and send
    // curL/curR are unchanged — ramp state is preserved for next cycle
    int16_t adjL = clampPwr((int32_t)curL + (int32_t)corr_L);
    int16_t adjR = clampPwr((int32_t)curR + (int32_t)corr_R);

    SEND_R_L(adjR, adjL);
  }


  // ===========================================================================
  // IMU SAMPLING  (100 Hz)
  // ===========================================================================
  if (now - lastIMUMs >= IMU_INTERVAL_MS) {
    lastIMUMs = now;

    xyzFloat g = imu.getGyrValues();
    xyzFloat a = imu.getAccRawValues();

    sum_gx += (g.x - gx_bias) * DEG_TO_RAD;
    sum_gy += (g.y - gy_bias) * DEG_TO_RAD;
    sum_gz += (g.z - gz_bias) * DEG_TO_RAD;

    sum_ax += (a.x / 16384.0f) * 9.81f;
    sum_ay += (a.y / 16384.0f) * 9.81f;
    sum_az += (a.z / 16384.0f) * 9.81f;

    imu_count++;
  }


  // ===========================================================================
  // TELEMETRY OUTPUT  (10 Hz)  ← format from user version (more useful)
  //
  // Prints: commanded velocities, measured velocities, averaged IMU values.
  // Velocity + command side-by-side makes it easy to observe tracking error
  // and tune Kp/Kb in real time via serial monitor.
  // ===========================================================================
  if (now - lastEncMs >= ENC_PRINT_INTERVAL_MS) {
    lastEncMs = now;

    // Average IMU samples accumulated since last print
    float out_gx = 0, out_gy = 0, out_gz = 0;
    float out_ax = 0, out_ay = 0, out_az = 0;

    if (imu_count > 0) {
      out_gx = sum_gx / imu_count;
      out_gy = sum_gy / imu_count;
      out_gz = sum_gz / imu_count;
      out_ax = sum_ax / imu_count;
      out_ay = sum_ay / imu_count;
      out_az = sum_az / imu_count;

      sum_gx = sum_gy = sum_gz = 0;
      sum_ax = sum_ay = sum_az = 0;
      imu_count = 0;
    }

    // --- Velocity tracking line (from user version — useful for Kp/Kb tuning) ---
    Serial.print("CMD ");
    Serial.print(lastCmdL);
    Serial.print(" ");
    Serial.print(lastCmdR);
    Serial.print(" | tgt ");
    Serial.print(target_VL, 3);
    Serial.print(" ");
    Serial.print(target_VR, 3);
    Serial.print(" | meas ");
    Serial.print(VL, 3);
    Serial.print(" ");
    Serial.print(VR, 3);

    // --- IMU line ---
    Serial.print(" | IMU ");
    Serial.print(out_gx, 4); Serial.print(" ");
    Serial.print(out_gy, 4); Serial.print(" ");
    Serial.print(out_gz, 4); Serial.print(" ");
    Serial.print(out_ax, 3); Serial.print(" ");
    Serial.print(out_ay, 3); Serial.print(" ");
    Serial.println(out_az, 3);
  }
}
