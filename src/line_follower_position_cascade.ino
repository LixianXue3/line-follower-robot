/*
 * loop2_position_cascade.ino
 * ===========================
 * 外环位置式PID + 内环增量式PI 串级控制（仅运动控制）
 *
 * 控制架构（参考Gitee smartcar项目思路，适配连续巡线场景）：
 *
 *   前馈速度 ──────────────────────────→ ┐
 *   位置目标 ──→[位置式PID校正]──→ ±限幅 ─┼→ speedTarget ──→ [增量式PI内环] ──→ PWM
 *   编码器反馈 ──↑                        │       ↑                               ↑
 *                                巡线PD差速 ─→ ±diff                          编码器反馈
 *
 * 特点：
 *   ① 前馈=desiredSpeed确保起步即有速度，不停车
 *   ② 位置式PID提供±POS_MAX_SPEED范围内的精细校正
 *   ③ 大位置误差→PID饱和→恒速；接近→PID微调→精确跟踪
 *   ④ 内环增量式PI：Δu=Kp*(e-e₁)+Ki*e，天然抗积分饱和
 *   ⑤ 巡线PD作为前馈差速叠加，不影响速度闭环
 *
 * 使用说明：上电即巡线，串口输出状态
 *   s<mm/s>  — 设定目标速度(如 s121)
 *   p<val> — 调外环位置KP
 *   i<val> — 调外环位置KI
 *   d<val> — 调外环位置KD
 *   vp<val> — 调内环速度KP
 *   vi<val> — 调内环速度KI
 *   r — 复位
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
#define PIN_BUTTON A6
// ======================== 物理参数 ========================
const float SENSOR_POS[4] = {-40.15, -7.25, 7.25, 40.15};
const float WHEEL_DIAM = 66.5f;                 // 实测轮径 mm
const int ENC_CPR = 1560;
const float MM_PER_COUNT = PI * WHEEL_DIAM / ENC_CPR;
const float DT = 0.01f;                    // 控制周期 10ms
// ======================== 控制参数 ========================
// 基础速度
float SPEED_STRAIGHT = 103.0f;            // mm/s，直线目标速度 (121×85%)
const float SPEED_OFFLINE = 9.0f;          // mm/s，离线寻线速度
// ========== 外环参数（位置式PID） ==========
//  位置式：u(k)=Kp*e(k) + Ki*Σe(k)*T + Kd*[e(k)-e(k-1)]/T
//  输出单位 = mm/s，经限幅后作为内环目标
float POS_KP = 0.6f;                       // 位置比例增益（降低避免直道抖动）
float POS_KI = 0.05f;                      // 位置积分增益（消除静差）
float POS_KD = 0.3f;                       // 位置微分增益（阻尼）
const float POS_MAX_SPEED = 15.0f;         // 位置环输出限幅 mm/s（校正量）
const float POS_MAX_INTEGRAL = 500.0f;     // 积分限幅（防深度饱和）
const float POS_ERR_DB = 8.0f;             // 位置误差死区(mm)，8mm≈60编码器计数，吸收噪声和轻微滑差
// ========== 巡线转向参数（v.ino轮速分配 + 微分前馈） ==========
const float TURN_RATIO = 0.9f;               // 弯道外侧轮 = base×RATIO
const float TURN_KD = 1.5f;                  // 微分前馈：误差增大→提前增加差速
const float TURN_MIN_INNER = 5.0f;           // 内侧轮最低速度(mm/s)
const float TURN_FACTOR = 3.0f;              // 误差×FACTOR→内侧减速(mm/s)，3.0确保内传感器时有20mm/s+差速
const float LINE_ERR_DB = 5.0f;
const float LINE_ALPHA = 0.15f;
const float SPEED_ALPHA = 0.20f;
const float MAX_SPEED_CHANGE = 5.0f;         // 每周期最大速度变化(mm/s)
// ========== 内环参数（速度环·增量式PI） ==========
float VEL_KP = 6.0f;
float VEL_KI = 0.8f;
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
// ========== 任务参数 ==========
const int STOP_CROSS_COUNT = 1;             // 第几次十字线停车 (0=起点线不计, 第1次=终点)
const int US_SAMPLES_PER_WALL = 11;          // 每面墙采集样本数
const float TURN_ARC_MM = 64.4f;             // 90°点转（实测补偿：编码器↔距离偏差2x，理论128.8÷2）
const float TURN_ARC_180 = 128.8f;           // 180°点转（实测补偿：257.6÷2）
const float STOP_VEL_THRESHOLD = 10.0f;      // 停车判定速度阈值 mm/s
const float TURN_SPEED = 80.0f;              // 点转最大速度 mm/s
const float TURN_RAMP_FACTOR = 1.5f;         // 点转减速系数 speed = remain × factor
// ======================== 增量式PID结构体（内环速度用） ========================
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
// ======================== 位置式PID结构体（外环位置用） ========================
// 使用C++方法（而非外部函数）以避免Arduino自动生成前向声明时的类型可见性问题
struct PID_Positional {
  float Kp, Ki, Kd;
  float integral;        // 积分累计 ∫e·dt
  float e_prev;          // 上一拍误差
  float output;
  float maxOutput;       // 输出限幅
  float maxIntegral;     // 积分限幅（抗深度饱和）
  void Init(float p, float i, float d, float maxOut, float maxInt) {
    Kp = p; Ki = i; Kd = d;
    integral = 0; e_prev = 0; output = 0;
    maxOutput = maxOut; maxIntegral = maxInt;
  }
  float Update(float target, float actual, float dt) {
    float e = target - actual;
    // 死区：小误差归零+清e_prev防微分跳变，避免编码器噪声引起直道抖动
    if (fabs(e) < POS_ERR_DB) { e = 0; e_prev = 0; }
    integral += e * dt;
    if (integral > maxIntegral) integral = maxIntegral;
    if (integral < -maxIntegral) integral = -maxIntegral;
    float deriv = (e - e_prev) / dt;
    e_prev = e;
    float u = Kp * e + Ki * integral + Kd * deriv;
    if (u > maxOutput) u = maxOutput;
    if (u < -maxOutput) u = -maxOutput;
    output = u;
    return u;
  }
  void Reset() {
    integral = 0;
    e_prev = 0;
    output = 0;
  }
};
// ======================== 全局状态 ========================
volatile int encRaw_L = 0, encRaw_R = 0;
volatile int encVel_L = 0, encVel_R = 0;
volatile long encTotal_L = 0, encTotal_R = 0;
float targetVel_L = 0, targetVel_R = 0;
float filtVel_L = 0, filtVel_R = 0;
PID_Inc pidL, pidR;                        // 内环速度增量式PI
PID_Positional posPidL, posPidR;           // 外环位置式PID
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
// ========== 任务状态 ==========
enum MissionPhase {
  PHASE_IDLE,
  PHASE_FOLLOW,
  PHASE_STOP_BRAKE,
  PHASE_MEASURE_WALL1,
  PHASE_TURN_90,
  PHASE_MEASURE_WALL2,
  PHASE_TURN_180,
  PHASE_MEASURE_WALL3,
  PHASE_DONE
};
MissionPhase mission = PHASE_IDLE;
int crossCount = 0;
bool crossRising = false;
bool startCleared = false;
// 测距
float usMeasBuf[11];
int usMeasIdx = 0;
float wall1Dist = -1, wall2Dist = -1, wall3Dist = -1;
// ============================================================
void setup() {
  Serial.begin(9600);
  Serial.println("=== Position-PID Outer + Incremental-PI Inner Cascade ===");
  Serial.println("Press button (A6) to start.");
  Serial.println("Cmds: s<speed> p<posKp> i<posKi> d<posKd> vp<velKp> vi<velKi> r");
  int pins[] = {PIN_MOTOR_L1, PIN_MOTOR_L2, PIN_MOTOR_R1, PIN_MOTOR_R2,
                PIN_ENC_L_A, PIN_ENC_L_B, PIN_ENC_R_A, PIN_ENC_R_B,
                PIN_LINE1, PIN_LINE2, PIN_LINE3, PIN_LINE4};
  for (int i = 0; i < 4; i++) pinMode(pins[i], OUTPUT);
  for (int i = 4; i < 12; i++) pinMode(pins[i], INPUT);
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  // 内环速度增量式PI
  PID_Inc_Init(&pidL, VEL_KP, VEL_KI, VEL_KD, PWM_MAX);
  PID_Inc_Init(&pidR, VEL_KP, VEL_KI, VEL_KD, PWM_MAX);
  pidL.output = PWM_FWD_DZ;                // 预加载=死区阈值，起步即有PWM
  pidR.output = PWM_FWD_DZ;
  // 外环位置式PID
  posPidL.Init(POS_KP, POS_KI, POS_KD, POS_MAX_SPEED, POS_MAX_INTEGRAL);
  posPidR.Init(POS_KP, POS_KI, POS_KD, POS_MAX_SPEED, POS_MAX_INTEGRAL);
  MsTimer2::set(10, control);
  MsTimer2::start();
  attachInterrupt(0, encIsr_L, CHANGE);
  attachInterrupt(1, encIsr_R, CHANGE);
}
// ============================================================
void loop() {
  // A6按键启动（A6仅支持模拟读取，按键按下→电压≈0）
  if (mission == PHASE_IDLE) {
    if (analogRead(PIN_BUTTON) < 500) {
      delay(50);  // 消抖
      if (analogRead(PIN_BUTTON) < 500) {
        // 复位编码器/位置/PID，确保干净启动
        noInterrupts();
        encTotal_L = 0; encTotal_R = 0;
        interrupts();
        posTarget_L = 0; posTarget_R = 0;
        posPidL.Reset(); posPidR.Reset();
        PID_Inc_Reset(&pidL); PID_Inc_Reset(&pidR);
        pidL.output = PWM_FWD_DZ; pidR.output = PWM_FWD_DZ;
        startCleared = false;
        crossCount = 0;
        mission = PHASE_FOLLOW;
        Serial.println(">>> Started!");
      }
    }
    delay(10);
    return;
  }

  noInterrupts();
  readLineSensors();
  calcLineError();
  interrupts();
  if (mission == PHASE_MEASURE_WALL1 || mission == PHASE_MEASURE_WALL2 || mission == PHASE_MEASURE_WALL3) {
    // 测距阶段：阻塞式pulseIn读取，绕过有bug的非阻塞状态机
    float dist = readUltrasonicBlocking();
    if (dist > 0 && dist < 400) {
      usMeasBuf[usMeasIdx++] = dist;
      if (usMeasIdx >= US_SAMPLES_PER_WALL) {
        float median = bufMedian(usMeasBuf, US_SAMPLES_PER_WALL);
        switch (mission) {
          case PHASE_MEASURE_WALL1:
            wall1Dist = median;
            mission = PHASE_TURN_90;
            Serial.print(">>> Wall1 = "); Serial.print(median, 1); Serial.println(" cm");
            break;
          case PHASE_MEASURE_WALL2:
            wall2Dist = median;
            mission = PHASE_TURN_180;
            Serial.print(">>> Wall2 = "); Serial.print(median, 1); Serial.println(" cm");
            break;
          case PHASE_MEASURE_WALL3:
            wall3Dist = median;
            mission = PHASE_DONE;
            Serial.print(">>> Wall3 = "); Serial.print(median, 1); Serial.println(" cm");
            break;
        }
        usMeasIdx = 0;
      }
    }
  } else {
    // 非测距阶段：非阻塞超声波（用于巡线时的障碍物检测）
    updateUltrasonic();
    filterUltrasonic();
  }
  if (++debugCounter >= 10) {
    debugCounter = 0;
    // 测距阶段: 不输出调试信息
    if (!(mission == PHASE_MEASURE_WALL1 || mission == PHASE_MEASURE_WALL2 || mission == PHASE_MEASURE_WALL3)) {
      float pL = (float)encTotal_L * MM_PER_COUNT;
      float pR = (float)encTotal_R * MM_PER_COUNT;
      Serial.print("S:");
      Serial.print(lineState[0]); Serial.print(lineState[1]);
      Serial.print(lineState[2]); Serial.print(lineState[3]);
      Serial.print(" | Err:"); Serial.print(lineError, 1);
      Serial.print(" | pTgt:");
      if (posPidL.output >= POS_MAX_SPEED) { Serial.print("SAT"); }
      else { Serial.print(posPidL.output, 1); }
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
  }
  // 串口命令
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd.length() > 1) {
      char prefix = cmd.charAt(0);
      float val = cmd.substring(1).toFloat();
      switch (prefix) {
        case 's': SPEED_STRAIGHT = constrain(val, 20, 250); Serial.print("SPEED="); Serial.println(SPEED_STRAIGHT); break;
        case 'p': POS_KP = val; posPidL.Kp = POS_KP; posPidR.Kp = POS_KP; Serial.print("POS_KP="); Serial.println(POS_KP); break;
        case 'i': POS_KI = val; posPidL.Ki = POS_KI; posPidR.Ki = POS_KI; Serial.print("POS_KI="); Serial.println(POS_KI); break;
        case 'd': POS_KD = val; posPidL.Kd = POS_KD; posPidR.Kd = POS_KD; Serial.print("POS_KD="); Serial.println(POS_KD); break;
        case 'v': if (cmd.charAt(1)=='p') { VEL_KP=val; pidL.Kp=VEL_KP; pidR.Kp=VEL_KP; Serial.print("VEL_KP="); Serial.println(VEL_KP); }
                  else if (cmd.charAt(1)=='i') { VEL_KI=val; pidL.Ki=VEL_KI; pidR.Ki=VEL_KI; Serial.print("VEL_KI="); Serial.println(VEL_KI); } break;
        case 'r':
          encTotal_L = 0; encTotal_R = 0;
          posTarget_L = 0; posTarget_R = 0;
          posPidL.Reset(); posPidR.Reset();
          PID_Inc_Reset(&pidL); PID_Inc_Reset(&pidR);
          pidL.output = PWM_FWD_DZ; pidR.output = PWM_FWD_DZ;
          filtVel_L = 0; filtVel_R = 0;
          wasOffLine = false;
          Serial.println(">>> Reset"); break;
      }
    }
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
  handleMotion();   // 串级双环控制
}
void readEncoderSpeed() {
  noInterrupts();
  encVel_L = encRaw_L;  encRaw_L = 0;
  encVel_R = encRaw_R;  encRaw_R = 0;
  interrupts();
}
// ============================================================
//  ★ 串级双环运动控制
//
//  外环：位置式PID + 前馈 → baseSpeed(mm/s)
//  内环：增量式PI → PWM
//  轮速分配：仿v.ino，弯道中外侧轮=baseSpeed×TURN_RATIO(固定)，内侧轮略慢
// ============================================================
void handleMotion() {
  // ======================== 任务状态机 ========================
  // ── IDLE：等待按键启动 ──
  if (mission == PHASE_IDLE) {
    motorStop(); return;
  }

  // ── DONE：输出结果，电机停 ──
  if (mission == PHASE_DONE) {
    static bool printed = false;
    if (!printed) {
      printed = true;
      Serial.println("=== MISSION COMPLETE ===");
      Serial.print("Wall1: "); Serial.print(wall1Dist, 1); Serial.println(" cm");
      Serial.print("Wall2: "); Serial.print(wall2Dist, 1); Serial.println(" cm");
      Serial.print("Wall3: "); Serial.print(wall3Dist, 1); Serial.println(" cm");
    }
    motorStop(); return;
  }
  // ── 测距阶段：电机停，数据在 loop() 中采集 ──
  if (mission == PHASE_MEASURE_WALL1 || mission == PHASE_MEASURE_WALL2 || mission == PHASE_MEASURE_WALL3) {
    motorStop(); return;
  }
  // ── 刹车阶段 ──
  if (mission == PHASE_STOP_BRAKE) {
    static int brakeCnt = 0;
    brakeCnt++;
    // 直接强反转刹车（不经过PI逐步减速），最大反转PWM确保快速停稳
    writeMotor(PIN_MOTOR_L1, PIN_MOTOR_L2, -PWM_MAX);
    writeMotor(PIN_MOTOR_R1, PIN_MOTOR_R2, -PWM_MAX);
    // 条件：刹车≥30ms后判稳(速度<阈值) 或 超时200ms强制停
    if ((brakeCnt >= 3 && abs(filtVel_L) < STOP_VEL_THRESHOLD && abs(filtVel_R) < STOP_VEL_THRESHOLD) || brakeCnt >= 20) {
      motorStop();
      brakeCnt = 0;
      mission = PHASE_MEASURE_WALL1;
      usMeasIdx = 0;
      Serial.println(">>> Stopped. Measuring Wall1...");
    }
    return;
  }
  // ── 点转90°（逆时针：左轮反转+右轮正转） ──
  if (mission == PHASE_TURN_90) {
    static bool turnStarted = false;
    static float turnTargetL = 0, turnTargetR = 0;
    if (!turnStarted) {
      turnStarted = true;
      // 逆时针：L反转(距离减少)、R正转(距离增加)，各走 TURN_ARC_MM
      turnTargetL = Get_Dist_L() - TURN_ARC_MM;  // 左轮目标 < 当前位置
      turnTargetR = Get_Dist_R() + TURN_ARC_MM;  // 右轮目标 > 当前位置
      // 复位PID，L反转预加载+R正转预加载
      PID_Inc_Reset(&pidL); pidL.output = -PWM_REV_DZ;  // 负值=左反转
      PID_Inc_Reset(&pidR); pidR.output = PWM_FWD_DZ;   // 正值=右正转
      targetVel_L = 0; targetVel_R = 0;
      Serial.println(">>> Turning 90° CCW...");
    }
    // remainL = 当前位置 - 目标位置（L反转→dist减小→差值递减到0）
    // remainR = 目标位置 - 当前位置（R正转→dist增大→差值递减到0）
    float remainL = Get_Dist_L() - turnTargetL;
    float remainR = turnTargetR - Get_Dist_R();
    if (remainL <= 0 || remainR <= 0) {
      motorStop();
      turnStarted = false;
      mission = PHASE_MEASURE_WALL2;
      usMeasIdx = 0;
      Serial.println(">>> Turn done. Measuring Wall2...");
      return;
    }
    // 速度随剩余路程递减
    float speed = constrain(min(remainL, remainR) * TURN_RAMP_FACTOR, 25.0f, TURN_SPEED);
    targetVel_L = -speed;  // 左轮反转
    targetVel_R = speed;   // 右轮正转
    float tgtCntL = targetVel_L / (100.0f * MM_PER_COUNT);
    float tgtCntR = targetVel_R / (100.0f * MM_PER_COUNT);
    int pwm_L = PID_Inc_Update(&pidL, tgtCntL, filtVel_L);
    int pwm_R = PID_Inc_Update(&pidR, tgtCntR, filtVel_R);
    writeMotor(PIN_MOTOR_L1, PIN_MOTOR_L2, pwm_L);
    writeMotor(PIN_MOTOR_R1, PIN_MOTOR_R2, pwm_R);
    return;
  }
  // ── 点转180°（逆时针：左轮反转+右轮正转） ──
  if (mission == PHASE_TURN_180) {
    static bool turnStarted = false;
    static float turnTargetL = 0, turnTargetR = 0;
    if (!turnStarted) {
      turnStarted = true;
      turnTargetL = Get_Dist_L() - TURN_ARC_180;
      turnTargetR = Get_Dist_R() + TURN_ARC_180;
      PID_Inc_Reset(&pidL); pidL.output = -PWM_REV_DZ;
      PID_Inc_Reset(&pidR); pidR.output = PWM_FWD_DZ;
      targetVel_L = 0; targetVel_R = 0;
      Serial.println(">>> Turning 180° CCW...");
    }
    float remainL = Get_Dist_L() - turnTargetL;
    float remainR = turnTargetR - Get_Dist_R();
    if (remainL <= 0 || remainR <= 0) {
      motorStop();
      turnStarted = false;
      mission = PHASE_MEASURE_WALL3;
      usMeasIdx = 0;
      Serial.println(">>> Turn 180 done. Measuring Wall3...");
      return;
    }
    float speed = constrain(min(remainL, remainR) * TURN_RAMP_FACTOR, 25.0f, TURN_SPEED);
    targetVel_L = -speed;
    targetVel_R = speed;
    float tgtCntL = targetVel_L / (100.0f * MM_PER_COUNT);
    float tgtCntR = targetVel_R / (100.0f * MM_PER_COUNT);
    int pwm_L = PID_Inc_Update(&pidL, tgtCntL, filtVel_L);
    int pwm_R = PID_Inc_Update(&pidR, tgtCntR, filtVel_R);
    writeMotor(PIN_MOTOR_L1, PIN_MOTOR_L2, pwm_L);
    writeMotor(PIN_MOTOR_R1, PIN_MOTOR_R2, pwm_R);
    return;
  }
  // ======================== PHASE_FOLLOW：巡线 ========================
  // 障碍物停车（仅在FOLLOW阶段生效）
  if (obstacleFilt > 0) {
    if (obstacleFilt < STOP_DIST)       obstacleStop = true;
    else if (obstacleFilt > RESUME_DIST) obstacleStop = false;
  }
  if (obstacleStop) { motorStop(); return; }
  // ── 1. 线误差滤波 ──
  lineErrorFilt = (1.0f - LINE_ALPHA) * lineErrorFilt + LINE_ALPHA * lineError;
  float absErr = fabs(lineErrorFilt);
  // ── 2. 离线→在线跳变处理 ──
  if (onLine && wasOffLine) {
    wasOffLine = false;
    float posActualL = (float)encTotal_L * MM_PER_COUNT;
    float posActualR = (float)encTotal_R * MM_PER_COUNT;
    posTarget_L = posActualL;
    posTarget_R = posActualR;
    posPidL.Reset();
    posPidR.Reset();
    lineErrorFilt = 0;
    absErr = 0;
  }
  wasOffLine = !onLine;
  // ── 3. 目标速度 ──
  float desiredSpeed = SPEED_STRAIGHT;
  // ── 4. 【外环】位置式PID ──
  float posActualL = (float)encTotal_L * MM_PER_COUNT;
  float posActualR = (float)encTotal_R * MM_PER_COUNT;
  float baseL = desiredSpeed + posPidL.Update(posTarget_L, posActualL, DT);
  float baseR = desiredSpeed + posPidR.Update(posTarget_R, posActualR, DT);
  if (baseL < 0) baseL = 0;
  if (baseR < 0) baseR = 0;
  if (baseL > desiredSpeed + POS_MAX_SPEED) baseL = desiredSpeed + POS_MAX_SPEED;
  if (baseR > desiredSpeed + POS_MAX_SPEED) baseR = desiredSpeed + POS_MAX_SPEED;
  // ── 5. 轮速分配 ──
  float tL, tR;
  if (!onLine || absErr < 0.1f) {
    tL = baseL;
    tR = baseR;
  } else {
    float err = lineErrorFilt;
    static float lastAbsErr = 0;
    float absErrDeriv = absErr - lastAbsErr;
    if (absErrDeriv < 0) absErrDeriv = 0;
    lastAbsErr = absErr;
    float outerL = baseL * TURN_RATIO;
    float outerR = baseR * TURN_RATIO;
    float diff = absErr * TURN_FACTOR + absErrDeriv * TURN_KD;
    float maxDiff = min(outerL, outerR) * 0.5f;
    if (diff > maxDiff) diff = maxDiff;
    float innerL = outerL - diff;
    float innerR = outerR - diff;
    if (innerL < TURN_MIN_INNER) innerL = TURN_MIN_INNER;
    if (innerR < TURN_MIN_INNER) innerR = TURN_MIN_INNER;
    if (err > 0) { tL = outerL; tR = innerR; }
    else         { tL = innerL; tR = outerR; }
  }
  if (tL < 0) tL = 0;
  if (tR < 0) tR = 0;
  // ── posTarget跟踪实际轮速 ──
  posTarget_L += tL * DT;
  posTarget_R += tR * DT;
  // ── 6. 速度平滑 ──
  targetVel_L = (1.0f - SPEED_ALPHA) * targetVel_L + SPEED_ALPHA * tL;
  targetVel_R = (1.0f - SPEED_ALPHA) * targetVel_R + SPEED_ALPHA * tR;
  {
    static float lastTgtL = SPEED_OFFLINE, lastTgtR = SPEED_OFFLINE;
    float dt = MAX_SPEED_CHANGE;
    if (targetVel_L - lastTgtL > dt) targetVel_L = lastTgtL + dt;
    else if (lastTgtL - targetVel_L > dt) targetVel_L = lastTgtL - dt;
    if (targetVel_R - lastTgtR > dt) targetVel_R = lastTgtR + dt;
    else if (lastTgtR - targetVel_R > dt) targetVel_R = lastTgtR - dt;
    lastTgtL = targetVel_L; lastTgtR = targetVel_R;
  }
  // ── 7. 【内环】增量式PI ──
  float tgtCntL = targetVel_L / (100.0f * MM_PER_COUNT);
  float tgtCntR = targetVel_R / (100.0f * MM_PER_COUNT);
  int pwm_L = PID_Inc_Update(&pidL, tgtCntL, filtVel_L);
  int pwm_R = PID_Inc_Update(&pidR, tgtCntR, filtVel_R);
  writeMotor(PIN_MOTOR_L1, PIN_MOTOR_L2, pwm_L);
  writeMotor(PIN_MOTOR_R1, PIN_MOTOR_R2, pwm_R);
  // ── 8. 十字线计数 → 立即反转刹车 ──
  if (crossCount >= STOP_CROSS_COUNT) {
    mission = PHASE_STOP_BRAKE;
    targetVel_L = 0; targetVel_R = 0;
    posPidL.Reset(); posPidR.Reset();
    PID_Inc_Reset(&pidL); PID_Inc_Reset(&pidR);
    // 当周期立即输出反转PWM，不等下一周期STOP_BRAKE
    writeMotor(PIN_MOTOR_L1, PIN_MOTOR_L2, -PWM_MAX);
    writeMotor(PIN_MOTOR_R1, PIN_MOTOR_R2, -PWM_MAX);
    Serial.print(">>> Cross count=");
    Serial.print(crossCount);
    Serial.println(" -> BRAKE");
  }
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
  if (n == 4) {
    // 十字线检测（上升沿计数）
    if (!crossRising) {
      crossRising = true;
      if (startCleared) {  // 跳过起点线，从第二条十字线开始计数
        if (mission == PHASE_FOLLOW) crossCount++;
      } else {
        startCleared = true;
        Serial.println(">>> Start line cleared");
      }
    }
    lineError = 0; return;
  }
  crossRising = false;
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
// ======================== 速度/角度/距离读取 ========================
float Get_Speed_L() { return (float)encVel_L * 100.0f * MM_PER_COUNT; }
float Get_Speed_R() { return (float)encVel_R * 100.0f * MM_PER_COUNT; }
float Get_Angle_L() { return (float)encTotal_L * 360.0f / ENC_CPR; }
float Get_Angle_R() { return (float)encTotal_R * 360.0f / ENC_CPR; }
float Get_Dist_L()  { return (float)encTotal_L * MM_PER_COUNT; }
float Get_Dist_R()  { return (float)encTotal_R * MM_PER_COUNT; }
// ======================== 超声波 ========================
// 阻塞式超声波读取（用于测距阶段，100%可靠）
float readUltrasonicBlocking() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long duration = pulseIn(PIN_ECHO, HIGH, 25000);
  if (duration == 0) return -1;
  return duration * 0.01715f;
}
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
// 通用中值函数（用于任务测距）
float bufMedian(float* buf, int len) {
  float tmp[11];  // 最大支持11个样本
  memcpy(tmp, buf, len * sizeof(float));
  for (int i = 1; i < len; i++) {
    float key = tmp[i];
    int j = i - 1;
    while (j >= 0 && tmp[j] > key) { tmp[j+1] = tmp[j]; j--; }
    tmp[j+1] = key;
  }
  return tmp[len / 2];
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
