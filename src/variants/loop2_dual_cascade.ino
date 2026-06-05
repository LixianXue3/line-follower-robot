/*
 * loop2_dual_cascade.ino
 * =======================
 * Version B — 独立双环：编码器位置P外环 + 速度PI内环 + PD巡线差速（仅运动控制）
 *
 * 控制架构：
 *
 *   位置目标(路程) ─→[P]─┐
 *   编码器位置(反馈)─→[P]─┼→ baseSpeed → 目标速度(mm/s) ─→[速度PI内环] → PWM
 *   巡线lineError ──→[PD]─┘  (差速±diff)                        ↑
 *                                                        编码器反馈(counts/10ms)
 *
 * 双闭环说明：
 *   ① 位置外环：编码器累计路程跟踪目标位置，P控制修正基础速度
 *   ② 速度内环：增量式PI控制，使实际速度跟随目标
 *   ③ 巡线PD：作为前馈差速叠加，不单独构成闭环
 *
 * 使用说明：上电即巡线，串口输出状态
 */
#include <MsTimer2.h>

// ======================== 引脚定义 ========================
#define PIN_MOTOR_L1  9
#define PIN_MOTOR_L2  6
#define PIN_MOTOR_R1  10
#define PIN_MOTOR_R2  5

#define PIN_ENC_L_A  7
#define PIN_ENC_L_B  2
#define PIN_ENC_R_A  8
#define PIN_ENC_R_B  3

#define PIN_LINE1  11
#define PIN_LINE2  12
#define PIN_LINE3  A1
#define PIN_LINE4  A0

#define PIN_TRIG  A3
#define PIN_ECHO  A4

// ======================== 物理参数 ========================
const float SENSOR_POS[4] = {-40.15, -7.25, 7.25, 40.15};
const float WHEEL_DIAM = 67.65;
const int ENC_CPR = 1560;
const float MM_PER_COUNT = PI * WHEEL_DIAM / ENC_CPR;

// ======================== 控制参数 ========================
// 基础速度
const float SPEED_STRAIGHT = 22.0;        // mm/s，直线目标速度
const float SPEED_OFFLINE = 9.0;          // mm/s，离线寻线速度
const float TURN_RATIO = 0.4f;

// ========== 外环参数（位置环·P） ==========
const float POS_KP = 0.08f;               // 位置比例增益
const float POS_MAX_CORR = 8.0f;          // 位置补偿限幅 mm/s

// ========== 巡线转向参数（PD差速） ==========
const float TURN_KP = 0.50f;
const float TURN_KD = 0.70f;
const float TURN_MAX_DIFF = 6.0f;
const float TURN_MIN_INNER = 5.0f;
const float LINE_ERR_DB = 6.0f;
const float LINE_ALPHA = 0.15f;
const float PEAK_DECAY = 0.92f;
const float INNER_SPEED_CAP = 0.24f;
const float CENTERED_SPEED_CAP = 0.22f;
const float SPEED_ALPHA = 0.20f;
const float MAX_SPEED_CHANGE = 1.5f;

// ========== 内环参数（速度环·增量式PI） ==========
const float VEL_KP = 6.0f;
const float VEL_KI = 0.8f;
const float VEL_KD = 0.0f;
const int PWM_MAX = 220;
const int PWM_FWD_DZ = 28;
const int PWM_REV_DZ = 35;
const float VEL_FILT_ALPHA = 0.20f;

// ========== 超声波参数 ==========
const float STOP_DIST = 20.0f;
const float RESUME_DIST = 35.0f;
const int US_MEDIAN_WIN = 5;
const float US_EMA_ALPHA = 0.30f;
const float US_MAX_CHANGE = 100.0f;

// ======================== 增量式PID结构体 ========================
typedef struct {
  float Kp, Ki, Kd;
  float e1, e2;
  float output;
  float outputLimit;
} PID_Inc;

void PID_Inc_Init(PID_Inc *pid, float Kp, float Ki, float Kd, float limit) {
  pid->Kp = Kp; pid->Ki = Ki; pid->Kd = Kd;
  pid->e1 = 0; pid->e2 = 0;
  pid->output = 0;
  pid->outputLimit = limit;
}

int PID_Inc_Update(PID_Inc *pid, float target, float actual) {
  float e = target - actual;
  float dU = pid->Kp * (e - pid->e1)
           + pid->Ki * e
           + pid->Kd * (e - 2*pid->e1 + pid->e2);
  pid->e2 = pid->e1;
  pid->e1 = e;
  pid->output += dU;
  if (pid->output > pid->outputLimit) pid->output = pid->outputLimit;
  if (pid->output < -pid->outputLimit) pid->output = -pid->outputLimit;
  return (int)pid->output;
}

void PID_Inc_Reset(PID_Inc *pid) {
  pid->e1 = 0; pid->e2 = 0;
  pid->output = 0;
}

// ======================== 全局状态 ========================
volatile int encRaw_L = 0, encRaw_R = 0;
volatile int encVel_L = 0, encVel_R = 0;
volatile long encTotal_L = 0, encTotal_R = 0;

float targetVel_L = 0, targetVel_R = 0;
float filtVel_L = 0, filtVel_R = 0;

PID_Inc pidL, pidR;

// 巡线
int lineState[4] = {0};
volatile float lineError = 0;
float lineErrorFilt = 0;
volatile bool onLine = false;
bool wasOffLine = false;

// === 位置外环状态 ===
float posTarget_L = 0, posTarget_R = 0;    // 位置目标(mm)

// 超声波
volatile float obstacleDist = -1;
float obstacleFilt = -1;
float usRawBuf[5];
int usBufIdx = 0;
int usBufCount = 0;
bool obstacleStop = false;

int debugCounter = 0;

// ============================================================
void setup() {
  Serial.begin(115200);
  Serial.println("=== Version B: Position P + Velocity PI + PD Steering ===");
  Serial.println("On track → auto-start.");

  int pins[] = {PIN_MOTOR_L1, PIN_MOTOR_L2, PIN_MOTOR_R1, PIN_MOTOR_R2,
                PIN_ENC_L_A, PIN_ENC_L_B, PIN_ENC_R_A, PIN_ENC_R_B,
                PIN_LINE1, PIN_LINE2, PIN_LINE3, PIN_LINE4};
  for (int i = 0; i < 4; i++) pinMode(pins[i], OUTPUT);
  for (int i = 4; i < 12; i++) pinMode(pins[i], INPUT);

  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);

  PID_Inc_Init(&pidL, VEL_KP, VEL_KI, VEL_KD, PWM_MAX);
  PID_Inc_Init(&pidR, VEL_KP, VEL_KI, VEL_KD, PWM_MAX);
  pidL.output = PWM_FWD_DZ - 10;
  pidR.output = PWM_FWD_DZ - 10;

  MsTimer2::set(10, control);
  MsTimer2::start();

  attachInterrupt(0, encIsr_L, CHANGE);
  attachInterrupt(1, encIsr_R, CHANGE);
}

// ============================================================
void loop() {
  noInterrupts();
  readLineSensors();
  calcLineError();
  interrupts();

  updateUltrasonic();
  filterUltrasonic();

  if (++debugCounter >= 10) {
    debugCounter = 0;
    float pL = (float)encTotal_L * MM_PER_COUNT;
    float pR = (float)encTotal_R * MM_PER_COUNT;
    Serial.print("S:");
    Serial.print(lineState[0]); Serial.print(lineState[1]);
    Serial.print(lineState[2]); Serial.print(lineState[3]);
    Serial.print(" | Err:"); Serial.print(lineError, 1);
    Serial.print(" | TVel:"); Serial.print(targetVel_L, 1);
    Serial.print(","); Serial.print(targetVel_R, 1);
    Serial.print(" | AVel:"); Serial.print(Get_Speed_L(), 0);
    Serial.print(","); Serial.print(Get_Speed_R(), 0);
    Serial.print(" | Pos:"); Serial.print(pL, 1);
    Serial.print(","); Serial.print(pR, 1);
    Serial.print("mm | Dist:");
    if (obstacleFilt > 0) Serial.print(obstacleFilt, 1); else Serial.print("---");
    Serial.print(" | PWM:"); Serial.print((int)pidL.output);
    Serial.print(","); Serial.println((int)pidR.output);
  }
  delay(10);
}

// ============================================================
//  control() — 10ms 中断
// ============================================================
void control() {
  readEncoderSpeed();
  encTotal_L += encVel_L;
  encTotal_R += encVel_R;
  filtVel_L = (1.0f - VEL_FILT_ALPHA) * filtVel_L + VEL_FILT_ALPHA * encVel_L;
  filtVel_R = (1.0f - VEL_FILT_ALPHA) * filtVel_R + VEL_FILT_ALPHA * encVel_R;

  handleMotion();   // 双环控制
}

void readEncoderSpeed() {
  noInterrupts();
  encVel_L = encRaw_L;  encRaw_L = 0;
  encVel_R = encRaw_R;  encRaw_R = 0;
  interrupts();
}

// ============================================================
//  ★ 双环运动控制
//
//  位置外环（P）：编码器累计路程 vs 位置目标
//  速度内环（PI）：目标速度 vs 实际速度
//  PD巡线：差速叠加
//
//  信号流：
//    posTarget(递增) → ┐
//    posActual(编码器) → [P] → baseSpeed → targetVel(mm/s) → [PI] → PWM
//    lineError ───────→ [PD] → ±diff ────┘                    ↑
//                                                         filtVel(cnt/10ms)
// ============================================================
void handleMotion() {
  // 障碍物停车
  if (obstacleFilt > 0) {
    if (obstacleFilt < STOP_DIST)       obstacleStop = true;
    else if (obstacleFilt > RESUME_DIST) obstacleStop = false;
  }
  if (obstacleStop) { motorStop(); return; }

  // ── 1. 更新位置目标 —— 每10ms递增目标路程 ──
  float desiredSpeed = onLine ? SPEED_STRAIGHT : SPEED_OFFLINE;
  posTarget_L += desiredSpeed * 0.01f;   // mm/s × 0.01s = mm
  posTarget_R += desiredSpeed * 0.01f;

  // ── 2. 【位置外环】P控制：位置误差 → 基础速度补偿 ──
  float posActualL = (float)encTotal_L * MM_PER_COUNT;
  float posActualR = (float)encTotal_R * MM_PER_COUNT;
  float posErrL = posTarget_L - posActualL;
  float posErrR = posTarget_R - posActualR;

  float posCorrL = constrain(POS_KP * posErrL, -POS_MAX_CORR, POS_MAX_CORR);
  float posCorrR = constrain(POS_KP * posErrR, -POS_MAX_CORR, POS_MAX_CORR);

  float baseL = desiredSpeed + posCorrL;
  float baseR = desiredSpeed + posCorrR;

  // ── 3. 离线/在线 巡线PD差速 ──
  float diff = 0;
  if (onLine) {
    if (wasOffLine) { wasOffLine = false; }
    diff = calcSteeringPD();
  } else {
    if (!wasOffLine) { wasOffLine = true; }
  }

  float rawL = baseL + diff;
  float rawR = baseR - diff;
  if (rawL < TURN_MIN_INNER) rawL = TURN_MIN_INNER;
  if (rawR < TURN_MIN_INNER) rawR = TURN_MIN_INNER;
  if (rawL > SPEED_STRAIGHT + POS_MAX_CORR) rawL = SPEED_STRAIGHT + POS_MAX_CORR;
  if (rawR > SPEED_STRAIGHT + POS_MAX_CORR) rawR = SPEED_STRAIGHT + POS_MAX_CORR;

  // ── 4. 速度平滑 ──
  targetVel_L = (1.0f - SPEED_ALPHA) * targetVel_L + SPEED_ALPHA * rawL;
  targetVel_R = (1.0f - SPEED_ALPHA) * targetVel_R + SPEED_ALPHA * rawR;
  {
    static float lastTgtL = SPEED_OFFLINE, lastTgtR = SPEED_OFFLINE;
    float dt = MAX_SPEED_CHANGE;
    if (targetVel_L - lastTgtL > dt) targetVel_L = lastTgtL + dt;
    else if (lastTgtL - targetVel_L > dt) targetVel_L = lastTgtL - dt;
    if (targetVel_R - lastTgtR > dt) targetVel_R = lastTgtR + dt;
    else if (lastTgtR - targetVel_R > dt) targetVel_R = lastTgtR - dt;
    lastTgtL = targetVel_L; lastTgtR = targetVel_R;
  }

  // ── 5. 【速度内环】增量式PI → PWM ──
  float tgtCntL = targetVel_L / (100.0f * MM_PER_COUNT);
  float tgtCntR = targetVel_R / (100.0f * MM_PER_COUNT);
  int pwm_L = PID_Inc_Update(&pidL, tgtCntL, filtVel_L);
  int pwm_R = PID_Inc_Update(&pidR, tgtCntR, filtVel_R);
  writeMotor(PIN_MOTOR_L1, PIN_MOTOR_L2, pwm_L);
  writeMotor(PIN_MOTOR_R1, PIN_MOTOR_R2, pwm_R);
}

// ============================================================
//  ★ PD巡线转向计算
// ============================================================
float calcSteeringPD() {
  static float lastErrForD = 0;
  static float peakAbsErr = 0;

  lineErrorFilt = (1.0f - LINE_ALPHA) * lineErrorFilt + LINE_ALPHA * lineError;
  float err = lineErrorFilt;
  if (fabs(err) < LINE_ERR_DB) err = 0;
  float absErr = fabs(err);

  float errDeriv = err - lastErrForD;
  lastErrForD = err;

  peakAbsErr = max(absErr, peakAbsErr * PEAK_DECAY);
  if (peakAbsErr < LINE_ERR_DB * 0.5f) peakAbsErr = 0;

  float diff = err * TURN_KP + errDeriv * TURN_KD;
  if (diff > TURN_MAX_DIFF) diff = TURN_MAX_DIFF;
  if (diff < -TURN_MAX_DIFF) diff = -TURN_MAX_DIFF;
  return diff;
}

// ======================== 传感器 ========================
void readLineSensors() {
  lineState[0] = !digitalRead(PIN_LINE1);
  lineState[1] = !digitalRead(PIN_LINE2);
  lineState[2] = !digitalRead(PIN_LINE3);
  lineState[3] = !digitalRead(PIN_LINE4);
}

void calcLineError() {
  int sum = 0, n = 0;
  for (int i = 0; i < 4; i++) {
    if (lineState[i]) { sum += SENSOR_POS[i]; n++; }
  }
  if (n == 0) { onLine = false; lineError = 0; return; }
  if (n == 4) { onLine = false; lineError = 0; return; }
  onLine = true;
  lineError = (float)sum / n;
}

// ======================== 编码器中断 ========================
void encIsr_L() {
  encRaw_L += (digitalRead(PIN_ENC_L_A) == digitalRead(PIN_ENC_L_B)) ? -1 : 1;
}
void encIsr_R() {
  encRaw_R += (digitalRead(PIN_ENC_R_A) != digitalRead(PIN_ENC_R_B)) ? -1 : 1;
}

// ======================== 速度/角度读取 ========================
float Get_Speed_L() { return (float)encVel_L * 100.0f * MM_PER_COUNT; }
float Get_Speed_R() { return (float)encVel_R * 100.0f * MM_PER_COUNT; }
float Get_Angle_L() { return (float)encTotal_L * 360.0f / ENC_CPR; }
float Get_Angle_R() { return (float)encTotal_R * 360.0f / ENC_CPR; }
float Get_Dist_L()  { return (float)encTotal_L * MM_PER_COUNT; }
float Get_Dist_R()  { return (float)encTotal_R * MM_PER_COUNT; }

// ======================== 超声波 ========================
void updateUltrasonic() {
  static enum { US_IDLE, US_WAIT_HIGH, US_WAIT_LOW } state = US_IDLE;
  static unsigned long tStart = 0;
  switch (state) {
    case US_IDLE:
      digitalWrite(PIN_TRIG, LOW); delayMicroseconds(2);
      digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10);
      digitalWrite(PIN_TRIG, LOW);
      tStart = micros(); state = US_WAIT_HIGH;
      break;
    case US_WAIT_HIGH:
      if (digitalRead(PIN_ECHO) == HIGH) { tStart = micros(); state = US_WAIT_LOW; }
      else if (micros() - tStart > 5000UL) { state = US_IDLE; }
      break;
    case US_WAIT_LOW:
      if (digitalRead(PIN_ECHO) == LOW) {
        unsigned long duration = micros() - tStart;
        obstacleDist = (duration < 25000UL) ? duration * 0.01715f : -1;
        state = US_IDLE;
      } else if (micros() - tStart > 25000UL) {
        obstacleDist = -1; state = US_IDLE;
      }
      break;
  }
}

static float sortBuf[5];
float medianFilter() {
  memcpy(sortBuf, usRawBuf, usBufCount * sizeof(float));
  for (int i = 1; i < usBufCount; i++) {
    float key = sortBuf[i];
    int j = i - 1;
    while (j >= 0 && sortBuf[j] > key) { sortBuf[j+1] = sortBuf[j]; j--; }
    sortBuf[j+1] = key;
  }
  return sortBuf[usBufCount / 2];
}

void filterUltrasonic() {
  float raw = obstacleDist;
  if (raw < 0 || raw > 400) return;
  usRawBuf[usBufIdx] = raw;
  usBufIdx = (usBufIdx + 1) % US_MEDIAN_WIN;
  if (usBufCount < US_MEDIAN_WIN) usBufCount++;
  if (usBufCount < 3) { obstacleFilt = raw; return; }
  float median = medianFilter();
  if (obstacleFilt > 0 && fabs(median - obstacleFilt) > US_MAX_CHANGE) return;
  if (obstacleFilt < 0) obstacleFilt = median;
  else obstacleFilt = (1.0f - US_EMA_ALPHA) * obstacleFilt + US_EMA_ALPHA * median;
}

// ======================== 电机控制 ========================
void writeMotor(int pinFwd, int pinRev, int pwm) {
  if (pwm > 0) {
    pwm = min(pwm + PWM_FWD_DZ, PWM_MAX);
    analogWrite(pinFwd, pwm); digitalWrite(pinRev, 0);
  } else if (pwm < 0) {
    pwm = min(-pwm + PWM_REV_DZ, PWM_MAX);
    analogWrite(pinRev, pwm); digitalWrite(pinFwd, 0);
  } else {
    digitalWrite(pinFwd, 0); digitalWrite(pinRev, 0);
  }
}

void motorStop() {
  digitalWrite(PIN_MOTOR_L1, 0); digitalWrite(PIN_MOTOR_L2, 0);
  digitalWrite(PIN_MOTOR_R1, 0); digitalWrite(PIN_MOTOR_R2, 0);
}

void motorWrite(int pwm0, int pwm1) {
  writeMotor(PIN_MOTOR_L1, PIN_MOTOR_L2, pwm0);
  writeMotor(PIN_MOTOR_R1, PIN_MOTOR_R2, pwm1);
}
