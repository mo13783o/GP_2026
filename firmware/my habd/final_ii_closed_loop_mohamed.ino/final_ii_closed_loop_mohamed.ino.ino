// ======================================================================
// FIRMWARE: AUTONOMOUS MOBILE ROBOT - CLOSED LOOP VELOCITY CONTROL
// PURPOSE: Interfaces with a Hoverboard motor controller via Serial, 
//          reads quadrature encoders using atomic ESP32 register access, 
//          and applies a non-linear Proportional closed-loop controller.
//          Outputs telemetry (Encoders + IMU) for ROS2/Nav2 Odometry.
// ======================================================================

// ===================== IMU CONFIGURATION ======================
#include <Wire.h>
#include <MPU9250_WE.h>

#define MPU9250_ADDR 0x68
#define DEG_TO_RAD 0.01745329251

MPU9250_WE imu = MPU9250_WE(MPU9250_ADDR);

// Raw IMU variables
float gx, gy, gz;
float ax, ay, az;

// Static calibration biases to remove steady-state error
float gx_bias = 7.368673;
float gy_bias = -5.246443;
float gz_bias = 0.654472;

unsigned long lastIMUMs = 0;
const unsigned long IMU_INTERVAL_MS = 10; // Read IMU at 100 Hz

// ===== IMU AVERAGING BUFFERS =====
// Accumulators to average out high-frequency noise between telemetry prints
float sum_gx = 0, sum_gy = 0, sum_gz = 0;
float sum_ax = 0, sum_ay = 0, sum_az = 0;
int imu_count = 0;
// ===================================================


// ===================== HOVERBOARD UART ======================
#include <HardwareSerial.h>

HardwareSerial HoverSerial(1); // Use UART1 for Hoverboard comms

#define HOVER_RX 20
#define HOVER_TX 19

#define SERIAL_BAUD 115200 // PC/ROS2 Communication speed
#define HOVER_BAUD  115200 // Hoverboard Motherboard speed

#define START_FRAME 0xABCD // Hoverboard protocol start bytes
#define MAX_PWR     1000   // Hoverboard maximum accepted PWM
#define SEND_HZ     50     // 50 Hz motor control loop (20ms interval)

// Packed structures ensure data aligns exactly with the Hoverboard's memory map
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

const unsigned long SEND_INTERVAL_MS = 1000UL / SEND_HZ;
unsigned long lastSendMs = 0;

// Motor state variables
int16_t tgtR = 0, tgtL = 0; // Target PWM commands
int16_t curR = 0, curL = 0; // Current Ramped PWM commands

const int16_t rampStep = 20; // Limits acceleration to prevent sudden jerks
// ===================================================


// ===================== ENCODERS (STATE MACHINE) ======================
// Left encoder pins (ESP32 High Pins)
#define ENC_L_A 36
#define ENC_L_B 37
// Right encoder pins (ESP32 Low Pins)
#define ENC_R_A 16
#define ENC_R_B 17

volatile long leftPos  = 0;
volatile long rightPos = 0;

unsigned long lastEncMs = 0;
const unsigned long ENC_PRINT_INTERVAL_MS = 100; // 10 Hz telemetry output

// 16-state Quadrature Encoder Matrix (QEM).
// Index is created by shifting the previous 2-bit state left by 2, 
// then OR-ing with the current 2-bit state.
// +1 / -1 indicate valid rotation. 0 indicates noise/invalid transition.
static const int8_t QEM[16] = {
  0, -1,  1,  0,   
  1,  0,  0, -1,   
 -1,  0,  0,  1,   
  0,  1, -1,  0    
};

volatile uint8_t encL_prevState = 0;  
volatile uint8_t encR_prevState = 0;  

// ---------------------------------------------------------
// ISR: Atomic Register Reads
// Using standard ESP32 REG_READ macros instead of GPIO struct
// to ensure compatibility across all ESP32 core versions.
// ---------------------------------------------------------
void IRAM_ATTR onLeftEncoder() {
  // Read all ESP32 pins from 32-39 atomically in one CPU cycle
  uint32_t pins = REG_READ(GPIO_IN1_REG);                              
  uint8_t a = (pins >> (ENC_L_A - 32)) & 1;                 
  uint8_t b = (pins >> (ENC_L_B - 32)) & 1;                 
  uint8_t currState = (a << 1) | b;                          
  uint8_t idx = (encL_prevState << 2) | currState;           
  leftPos += QEM[idx];                                        
  encL_prevState = currState;                                 
}

void IRAM_ATTR onRightEncoder() {
  // Read all ESP32 pins from 0-31 atomically in one CPU cycle
  uint32_t pins = REG_READ(GPIO_IN_REG);                                    
  uint8_t a = (pins >> ENC_R_A) & 1;                         
  uint8_t b = (pins >> ENC_R_B) & 1;                         
  uint8_t currState = (a << 1) | b;                          
  uint8_t idx = (encR_prevState << 2) | currState;           
  rightPos += QEM[idx];                                       
  encR_prevState = currState;                                 
}
// ===================================================


// ===================== VELOCITY & CONTROL CONSTANTS ======================
// Tuned gains for smooth, precise indoor navigation. Crucial for stability
// when carrying payloads or mounted manipulators.
float Kp = 8.0f;   // Proportional gain: How aggressively to correct speed error
float Kb = 5.0f;   // Balancing gain: Corrects drift to ensure straight paths

const float WHEEL_RADIUS      = 0.08f;   // Physical wheel radius in meters
const float TICKS_PER_REV_L   = 875.0f;  // Electrical cycles per wheel revolution (Left)
const float TICKS_PER_REV_R   = 798.0f;  // Electrical cycles per wheel revolution (Right)

// Pre-calculate physical distance per encoder tick.
// Divided by 4.0f because the CHANGE interrupts trigger on both rising
// and falling edges of both A and B channels (4 edges per electrical cycle).
const float METERS_PER_TICK_L = (2.0f * PI * WHEEL_RADIUS) / (TICKS_PER_REV_L * 4.0f); 
const float METERS_PER_TICK_R = (2.0f * PI * WHEEL_RADIUS) / (TICKS_PER_REV_R * 4.0f); 

float VL = 0.0f; // Actual Left Velocity (m/s)
float VR = 0.0f; // Actual Right Velocity (m/s)

float target_VL = 0.0f; // Commanded Left Velocity
float target_VR = 0.0f; // Commanded Right Velocity

long prevLeftPos_ctrl  = 0;  
long prevRightPos_ctrl = 0;  

const float MAX_CORR = 200.0f; // Hard limit on PID output to prevent violent swings 
// ===================================================



// ===================== NON-LINEAR MAPPING ======================
// Translates abstract PWM commands into expected physical velocities (m/s).
// Hoverboard motors exhibit dead-zones and non-linear power curves; 
// this mapping bridges the gap for the closed-loop controller.
float pwmToVelocity(int16_t pwm) {
  float p = abs(pwm);
  float vel = 0.0f;

  if (p < 25)       vel = 0.0f;  // Deadzone (Tuned to actual hardware)
  else if (p < 200) vel = 0.2f;
  else if (p < 400) vel = 0.35f;
  else if (p < 700) vel = 0.5f;
  else              vel = 0.6f;  // Capped max speed for safe indoor operation

  // Restore the direction (forward/reverse)
  return (pwm < 0) ? -vel : vel;
}
// ===================================================
// ===================================================


// ===================== PC COMMAND & WATCHDOG ======================
// ===================== PC COMMAND & WATCHDOG ======================

static char  pcBuf[32];        
static uint8_t pcBufIdx = 0;   

const unsigned long WATCHDOG_MS = 500;     
unsigned long lastCmdMs = 0;                

void readPcCommand() {

  // 🛑 WATCHDOG
  if ((millis() - lastCmdMs) > WATCHDOG_MS) {
    target_VL = 0.0f;
    target_VR = 0.0f;
    tgtL = 0;
    tgtR = 0;
  }

  // 📥 READ SERIAL (NON-BLOCKING)
  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    if (c == '\n' || c == '\r') {
      if (pcBufIdx > 0) {
        pcBuf[pcBufIdx] = '\0';

        // =========================
        // ✅ NEW FLOAT INPUT
        // =========================
        float r = 0.0f, l = 0.0f;

        if (sscanf(pcBuf, "%f %f", &r, &l) == 2) {

          // clamp velocities (m/s)
          target_VL = constrain(l, -1.0f, 1.0f);
          target_VR = constrain(r, -1.0f, 1.0f);

          lastCmdMs = millis();
        }
      }

      pcBufIdx = 0;

    } else {
      if (pcBufIdx < (sizeof(pcBuf) - 1)) {
        pcBuf[pcBufIdx++] = c;
      } else {
        pcBufIdx = 0;
      }
    }
  }
}


// ===================== HELPERS ======================
// Helper to clamp values strictly to ±1000
static inline int16_t clampPwr(int32_t v) {
  if (v >  MAX_PWR) v =  MAX_PWR;
  if (v < -MAX_PWR) v = -MAX_PWR;
  return (int16_t)v;
}

// Packages steer/speed variables and sends them via hardware UART
void SendRaw(int16_t uSteer, int16_t uSpeed) {
  Command.start    = START_FRAME;
  Command.steer    = uSteer;
  Command.speed    = uSpeed;
  Command.checksum = Command.start ^ Command.steer ^ Command.speed; // Simple XOR checksum
  HoverSerial.write((uint8_t*)&Command, sizeof(Command));
}

// Converts Left/Right power commands into Steer/Speed protocol needed by Hoverboard
void SEND_R_L(int16_t PWR_R, int16_t PWR_L) {
  int32_t speed = ((int32_t)PWR_L + (int32_t)PWR_R) / 2;
  int32_t steer = ((int32_t)PWR_R - (int32_t)PWR_L) / 2;

  SendRaw(clampPwr(steer), clampPwr(speed));
}
// ===================================================


// ===================== SETUP ======================
void setup() {
  Serial.begin(SERIAL_BAUD);

  HoverSerial.begin(HOVER_BAUD, SERIAL_8N1, HOVER_RX, HOVER_TX);

  pinMode(ENC_L_A, INPUT_PULLUP);
  pinMode(ENC_L_B, INPUT_PULLUP);
  pinMode(ENC_R_A, INPUT_PULLUP);
  pinMode(ENC_R_B, INPUT_PULLUP);

  // Initialize state machine with current pin values to prevent a false first tick
  encL_prevState = (digitalRead(ENC_L_A) << 1) | digitalRead(ENC_L_B); 
  encR_prevState = (digitalRead(ENC_R_A) << 1) | digitalRead(ENC_R_B); 

  // Attach interrupts for all 4 encoder lines
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), onLeftEncoder,  CHANGE); 
  attachInterrupt(digitalPinToInterrupt(ENC_L_B), onLeftEncoder,  CHANGE); 
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), onRightEncoder, CHANGE); 
  attachInterrupt(digitalPinToInterrupt(ENC_R_B), onRightEncoder, CHANGE); 

  // ===== IMU INIT =====
  Wire.begin(8, 9);

  if (!imu.init()) {
    Serial.println("IMU NOT CONNECTED!");
    while (1);
  }

  imu.setAccRange(MPU9250_ACC_RANGE_2G);
  imu.setGyrRange(MPU9250_GYRO_RANGE_250);

  delay(1000);

  lastCmdMs = millis(); // Boot watchdog 

  Serial.println("SYSTEM READY - OPTIMIZED NAV2 FIRMWARE");
}
// ===================================================


// ===================== MAIN LOOP ======================
void loop() {
  readPcCommand(); // Non-blocking check for new commands   

  unsigned long now = millis();

  // ===== MOTOR + CLOSED-LOOP CONTROLLER (Runs precisely at 50 Hz) =====
if (now - lastSendMs >= SEND_INTERVAL_MS) {
  lastSendMs = now;

  // =========================
  // ✅ ADD THIS HERE
  // =========================
  tgtL = (int16_t)(target_VL * 700.0f);
  tgtR = (int16_t)(target_VR * 700.0f);

  // =========================
  // 1. RAMP GENERATOR
  // =========================
  int16_t dR = constrain(tgtR - curR, -rampStep, rampStep);
  int16_t dL = constrain(tgtL - curL, -rampStep, rampStep);
  curR += dR;
  curL += dL;

    // 2. ATOMIC ENCODER READ: Freeze interrupts momentarily to read cleanly
    long L_now, R_now;
    noInterrupts();                          
    L_now = leftPos;                         
    R_now = rightPos;                        
    interrupts();                            

    // Calculate ticks since last 50Hz cycle
    long deltaL = L_now - prevLeftPos_ctrl;  
    long deltaR = R_now - prevRightPos_ctrl; 
    prevLeftPos_ctrl = L_now;                
    prevRightPos_ctrl = R_now;               

    // 3. VELOCITY CALCULATION (Instantaneous 50Hz speed)
    const float dt_ctrl = (float)SEND_INTERVAL_MS / 1000.0f;  
    VL = ((float)deltaL * METERS_PER_TICK_L) / dt_ctrl;       
    VR = ((float)deltaR * METERS_PER_TICK_R) / dt_ctrl;       

    // 4. PROPORTIONAL CONTROLLER
    float error_L = target_VL - VL;   
    float error_R = target_VR - VR;   

    // Pure proportional term (no accumulation/integral windup)
    float corr_L = Kp * error_L;      
    float corr_R = Kp * error_R;      

    // 5. NORMALIZED BALANCE ERROR
    // Ensures the robot doesn't drift sideways. Divided by max() to prevent 
    // dividing by zero and to soften the correction at extremely low speeds.
    float balance_error = (VL - VR) / max(0.1f, abs(target_VL));            
    corr_L -= Kb * balance_error;             
    corr_R += Kb * balance_error;             

    // Clamp total correction
    corr_L = constrain(corr_L, -MAX_CORR, MAX_CORR);  
    corr_R = constrain(corr_R, -MAX_CORR, MAX_CORR);  

    // Silence corrections if target is absolute zero (prevents jittering in place)
    if (target_VL == 0.0f && target_VR == 0.0f) {  
      corr_L = 0.0f;                                
      corr_R = 0.0f;                                
    }

    // 6. APPLY CORRECTION & SEND
    int16_t adjL = clampPwr((int32_t)curL + (int32_t)corr_L);  
    int16_t adjR = clampPwr((int32_t)curR + (int32_t)corr_R);  

    SEND_R_L(adjR, adjL);
  }

  // ===== IMU READ (Runs at 100 Hz) =====
  if (now - lastIMUMs >= IMU_INTERVAL_MS) {
    lastIMUMs = now;

    xyzFloat g = imu.getGyrValues();
    xyzFloat a = imu.getAccRawValues();

    // Remove static biases and convert to Radians/sec
    float _gx = (g.x - gx_bias) * DEG_TO_RAD;
    float _gy = (g.y - gy_bias) * DEG_TO_RAD;
    float _gz = (g.z - gz_bias) * DEG_TO_RAD;

    // Convert raw accelerometer data to m/s^2
    float _ax = (a.x / 16384.0) * 9.81;
    float _ay = (a.y / 16384.0) * 9.81;
    float _az = (a.z / 16384.0) * 9.81;

    // Accumulate for averaging
    sum_gx += _gx;
    sum_gy += _gy;
    sum_gz += _gz;

    sum_ax += _ax;
    sum_ay += _ay;
    sum_az += _az;

    imu_count++;
  }

  // ===== OUTPUT / TELEMETRY (Runs at 10 Hz) =====
  // This section feeds Odometry data to ROS2/Nav2
  if (now - lastEncMs >= ENC_PRINT_INTERVAL_MS) {
    lastEncMs = now;

    long L, R;
    noInterrupts();
    L = leftPos;
    R = rightPos;
    interrupts();

    float out_gx = gx, out_gy = gy, out_gz = gz;
    float out_ax = ax, out_ay = ay, out_az = az;

    // Output average IMU readings to reduce noise spikes
    if (imu_count > 0) {
      out_gx = sum_gx / imu_count;
      out_gy = sum_gy / imu_count;
      out_gz = sum_gz / imu_count;

      out_ax = sum_ax / imu_count;
      out_ay = sum_ay / imu_count;
      out_az = sum_az / imu_count;
    }

    // Reset accumulators
    sum_gx = sum_gy = sum_gz = 0;
    sum_ax = sum_ay = sum_az = 0;
    imu_count = 0;

    // Print Odometry string (Parsed by Python/C++ driver on ROS2 PC)
    // Print Odometry string (Velocity instead of raw ticks)
    // Serial.print("VEL ");
    // Serial.print(VL, 3); // 3 decimal places for m/s precision
    // Serial.print(" ");
    // Serial.print(VR, 3);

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