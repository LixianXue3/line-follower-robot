# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project: Line-Follower Car (Arduino)

Arduino-based line-follower robot for a university course final project (`智能传感与信号处理`). Uses 4 IR line sensors, encoder-equipped motors, and an ultrasonic distance sensor. Course requirements: position+velocity dual closed-loop control, 3+ sensor types, and a measurement mission (stop at cross line, measure distances to 3 walls).

## Commands

```bash
# Compile
arduino-cli compile --fqbn arduino:avr:uno loop2/loop2_position_cascade/loop2_position_cascade.ino

# Upload (replace COM3 with actual port)
arduino-cli upload -p COM3 --fqbn arduino:avr:uno loop2/loop2_position_cascade/loop2_position_cascade.ino

# List connected boards
arduino-cli board list
```

If upload shows `not in sync: resp=0x00`, press the Arduino Reset button immediately when `attempt 1 of 10` appears.

## Code Organization

Each `.ino` sketch is self-contained. The primary variant follows this internal structure:

```
1. Header comment       — architecture diagram, serial commands reference
2. #include <MsTimer2.h>
3. Pin #defines         — MOTOR, ENC, LINE, TRIG, ECHO
4. Physical constants   — SENSOR_POS, WHEEL_DIAM (66.5mm), ENC_CPR (1560), MM_PER_COUNT
5. Control parameters   — SPEED_STRAIGHT (103), POS_KP/KI/KD, VEL_KP/KI, TURN params
6. Mission parameters   — STOP_CROSS_COUNT, TURN_ARC_MM (64.4), TURN_ARC_180 (128.8)
7. PID structs          — PID_Inc (增量式, C function), PID_Positional (位置式, C++ methods)
8. Global state         — encRaw/encVel/encTotal, filtVel, lineState/lineError, mission phase
9. setup()              — pin modes, MsTimer2::set(10, control), attachInterrupt(CHANGE)
10. loop()              — readLineSensors+calcLineError, mission measurement collection,
                          serial commands, delay(10). Non-blocking ultrasonic during FOLLOW.
11. control() ISR       — 10ms timer: readEncoderSpeed → encTotal/filtVel → handleMotion()
12. handleMotion()      — 8-phase mission state machine + position/velocity cascade control
13. Sensor functions    — readLineSensors, calcLineError, readUltrasonicBlocking (for MEASURE),
                          updateUltrasonic (non-blocking for FOLLOW), filterUltrasonic
14. ISRs                — encIsr_L, encIsr_R (CHANGE edge, quadrature decoding)
15. Motor functions     — writeMotor (dead-zone compensation), motorStop
```

## Active Variant: position_cascade

`loop2/loop2_position_cascade/` (754 lines). Implements a **position-velocity cascade** with **v.ino-style wheel speed distribution** and a **8-phase mission state machine** (3-wall ultrasonic measurement).

### Control Architecture

```
前馈速度(SPEED_STRAIGHT) ──────────────────→ ┐
位置目标 ──→[位置式PID校正]──→ ±限幅 ────────┼→ baseSpeed ──→[轮速分配]──→ tL/tR
编码器反馈 ──↑ (posTarget tracks t)           │                              │
                                         ┌────┘                              │
                                         ↓                                   ↓
                                    targetVel(mm/s) ─→ [增量式PI内环] ─→ PWM
                                                           ↑
                                                     encoder counts/10ms
```

- **Outer loop**: Positional PID (`PID_Positional`). Tracks posTarget vs actual encoder distance. Output is a speed correction (±POS_MAX_SPEED=15 mm/s).
- **Feed-forward**: `baseSpeed = SPEED_STRAIGHT + posPidCorrection` ensures immediate startup.
- **posTarget tracking**: `posTarget += tL×DT` (commanded actual wheel speed, not desired speed). Prevents position PID from fighting intentional speed reduction in curves.
- **Wheel distribution**: Straight→both=baseSpeed. Curve→outer=base×TURN_RATIO(0.9), inner=outer-absErr×TURN_FACTOR(3.0)+deriv boost(TURN_KD=1.5).
- **Inner loop**: Incremental PI (`PID_Inc`). `Δu = Kp(e-e₁) + Ki·e + Kd(e-2e₁+e₂)`, output accumulates. Units: counts/10ms.

### Mission State Machine (8 phases)

```
FOLLOW ──(2nd cross line)──→ STOP_BRAKE ──(vel≈0)──→ MEASURE_WALL1
  ↑                                                      ↓
  │                                                  TURN_90°
  │                                          (L↘ R↗ CCW, arc=64.4mm)
  │                                                      ↓
  │                                               MEASURE_WALL2
  │                                                      ↓
  │                                                 TURN_180°
  │                                          (L↘ R↗ CCW, arc=128.8mm)
  │                                                      ↓
  │                                               MEASURE_WALL3
  │                                                      ↓
  └──────────────────── DONE ──── Serial ────────────────┘
```

| Phase | Behavior |
|-------|----------|
| FOLLOW | Cascade PID line follow at SPEED_STRAIGHT=103 mm/s. Cross line: n==4 rising edge, 1st=start(ignored), 2nd=stop. |
| STOP_BRAKE | Direct `-PWM_MAX` reverse braking (not PI). Transitions when filtVel < 10mm/s or 200ms timeout. |
| MEASURE_WALL1/2/3 | Motor stopped. `readUltrasonicBlocking()` (blocking pulseIn, not non-blocking state machine) collects 11 samples → `bufMedian()`. |
| TURN_90/180 | CCW point turn (L reverse, R forward). Encoder targets based on TURN_ARC_MM/TURN_ARC_180. Speed = remain×1.5 (25~80 mm/s). |
| DONE | Outputs wall1Dist, wall2Dist, wall3Dist via Serial once. |

### Key Parameters

| Param | Value | Note |
|-------|-------|------|
| WHEEL_DIAM | 66.5 mm | Measured |
| ENC_CPR | 1560 | Encoder counts per revolution (empirical 2x distance factor — see below) |
| MM_PER_COUNT | 0.1339 mm | π×66.5/1560 |
| SPEED_STRAIGHT | 103.0 mm/s | Feed-forward cruise speed |
| POS_KP / POS_KI / POS_KD | 0.6 / 0.05 / 0.3 | Positional PID gains |
| POS_ERR_DB | 8.0 mm | Deadband with e_prev zeroing |
| POS_MAX_SPEED | 15.0 mm/s | Position PID output limit |
| VEL_KP / VEL_KI | 6.0 / 0.8 | Incremental PI gains (counts/10ms domain) |
| PWM_MAX | 220 | — |
| PWM_FWD_DZ | 28 | Forward deadzone threshold |
| PWM_REV_DZ | 35 | Reverse deadzone threshold |
| TURN_RATIO | 0.9 | Curve outer wheel factor |
| TURN_FACTOR | 3.0 | Curve inner wheel reduction (mm/s per absErr) |
| TURN_KD | 1.5 | Derivative cornering boost |
| TURN_ARC_MM | 64.4 mm | 90° turn (compensated: theory=128.8, 2x encoder factor) |
| TURN_ARC_180 | 128.8 mm | 180° turn (compensated: theory=257.6) |
| TURN_SPEED | 80 mm/s | Max point-turn speed |
| STOP_VEL_THRESHOLD | 10 mm/s | Brake-done判定 |
| US_SAMPLES_PER_WALL | 11 | Median sample count per wall |

### ⚠️ Empirical 2x Factor in Distance Tracking

The rotation is empirically 2x the theoretical value:
- TURN_ARC_MM=64.4mm (theoretical 128.8mm = 164mm track × π/4) produces ~90° turn
- TURN_ARC_180=128.8mm (theoretical 257.6mm) produces ~180° turn

This 2x factor likely comes from the encoder/distance conversion (ENC_CPR, wheel diameter, or wheel track measurement). The factor is consistent across all turns and is compensated in the arc constants. If the root cause is later fixed, restore the theoretical values.

### Unique Features

| Feature | What | Why |
|---------|------|-----|
| **posTarget tracks actual wheel speed** | `posTarget += tL×DT` | Position PID doesn't fight intentional curve speed reduction |
| **Offline→full speed** | desiredSpeed=SPEED_STRAIGHT when onLine=false | No speed loss during brief line loss in curves |
| **Offline→online transition** | Syncs posTarget→posActual, clears position PID | Prevents integral windup after offline period |
| **Position deadband** | POS_ERR_DB=8mm, zeroes e and e_prev | Eliminates encoder quantization noise causing straight-line surging |
| **Derivative turn boost** | `diff += absErrDeriv×TURN_KD` | Preemptive diff increase at curve entry |
| **Turn speed ramp-down** | speed = remain×TURN_RAMP_FACTOR | Smooth stop at end of point turn |
| **Direct reverse braking** | `writeMotor(..., -PWM_MAX)` instead of PI | Aggressive stop at cross line, prevents overshoot |
| **Blocking ultrasonic during MEASURE** | `readUltrasonicBlocking()` uses pulseIn | Non-blocking state machine's 5ms timeout vs 10ms loop period caused unreliable readings |

## Other Variants

| Variant | Architecture | Status |
|---------|-------------|--------|
| `loop2/loop2_competition_edge/` | V-A: PD巡线 + PI速度内环 | Stripped, motion-only reference |
| `loop2/loop2_dual_cascade/` | V-B: 位置P外环 + PD巡线差速 + PI速度内环 | Stripped, motion-only reference |
| `loop2/great/great.ino` | Working snapshot of competition_edge v3 (positional PID) | Archived |

## Unit Conversion

| Conversion | Formula |
|-----------|---------|
| mm/s → counts/10ms | `cnt = mm_s / (100 × MM_PER_COUNT)` where MM_PER_COUNT = π×66.5/1560 ≈ 0.1339 |
| counts/10ms → mm/s | `mm_s = cnt × 100 × MM_PER_COUNT` |
| counts → mm | `mm = cnt × MM_PER_COUNT` |

**⚠️ CRITICAL**: Inner PI operates in **counts/10ms**. Outer loop targets are in **mm/s**. Always convert at the inner loop boundary.

## Important Notes

- All files are self-contained `.ino` sketches. Required library: `MsTimer2`
- Serial at 115200 baud for debug output and parameter tuning (`s<speed>`, `p/i/d` for position PID, `vp/vi` for velocity PI, `r` for reset)
- `noInterrupts()`/`interrupts()` guard shared data between `loop()` and timer ISR
- `PID_Inc` formula: `Δu = Kp(e-e₁) + Ki·e`, output accumulates (no Kd in current tuning)
- `PID_Positional` uses C++ methods inside struct (avoids Arduino auto-prototyping issues)
- Point turn: L reverse + R forward (CCW). Speed ramps down near end: `speed = remain×1.5`
- Measurement: 11 samples per wall via blocking `readUltrasonicBlocking()` (pulseIn), `bufMedian()` → stored
- The `loop2/loop2_position_cascade.ino` at root of loop2/ may be a stale copy; the active file is inside `loop2/loop2_position_cascade/`
- For cross-line detection: first all-4 event = start line (skipped), second = stop trigger

## Sensor System

- **Line sensors**: 4 IR digital sensors at `SENSOR_POS[-40.15, -7.25, 7.25, 40.15] mm`. Weighted centroid. `n==4` = cross line (rising edge counted, crossRising flag prevents double-count).
- **Encoders**: 1560 CPR, quadrature decoding via CHANGE interrupt on channel B, reading channel A for direction. Velocity every 10ms, low-pass filtered (VEL_FILT_ALPHA=0.20). Wheel diameter 66.5mm.
- **Ultrasonic**: Dual-mode operation:
  - FOLLOW/TURN phases: Non-blocking state machine (IDLE→WAIT_HIGH→WAIT_LOW) with 5-sample median + plausibility check + EMA(α=0.30). Reliability limited by 5ms timeout vs ~10ms loop period.
  - MEASURE phases: Blocking `readUltrasonicBlocking()` using `pulseIn(pin, HIGH, 25000)`, ensures 100% reliable readings.

## Key Files

| File | Description |
|------|-------------|
| `loop2/loop2_position_cascade/` | **Primary variant** (754 lines) — position-velocity cascade + 8-phase mission |
| `loop2/loop2_competition_edge/` | V-A reference — PD巡线+PI速度, motion-only |
| `loop2/loop2_dual_cascade/` | V-B reference — 位置P+PD+PI三环, motion-only |
| `loop2/great/great.ino` | Archived snapshot of competition_edge v3 |
| `smartcar/` | STM32 reference (Gitee), provided cascaded PID concept |
| `original/` | WHEELTEC base reference |
| `test/test_01_velocity_pi/` | Velocity PI tuning (悬空, serial commands) |
| `test/test_02_steering_pd/` | Steering PD tuning (on track) |
| `test/test_03_cascade_full/` | Full cascade test (on track, serial tuning) |
| `test/test_04_position_cascade/` | Position-velocity cascade test (仿CSDN) |

## Utility Scripts

- `extract_text.py` — Extracts text content from `.pptx` files.
