# Line-Follower Robot — Dual Closed-Loop PID

Arduino-based line-follower robot with **position-velocity cascade PID control**, developed for the *Smart Sensing and Signal Processing (SDM273)* course final project at Southern University of Science and Technology (SUSTech).

## Features

- **Position-Velocity Cascade Control**: Outer loop (positional PID) + inner loop (incremental PI) for precise speed tracking
- **3 Sensor Types**: 4 IR line sensors + encoder speed sensing + ultrasonic distance sensor
- **8-Phase Mission State Machine**: Autonomous line following → stop at cross line → measure 3 wall distances → output results
- **Non-blocking Ultrasonic**: EMA-filtered distance sensing during following; blocking high-precision median sampling during measurement
- **Serial Tuning Interface**: Real-time parameter adjustment via serial commands

## Hardware

| Component | Spec |
|-----------|------|
| MCU | Arduino Uno |
| Line Sensors | 4 × TCRT5000 (digital IR) at ±40.15mm, ±7.25mm |
| Encoders | 1560 CPR, quadrature decoding via CHANGE interrupt |
| Ultrasonic | HC-SR04 |
| Motors | DC motors with encoder, wheel diameter 66.5mm |
| Motor Driver | L298N (PWM control) |

## Control Architecture

```
Feed-forward Speed ──────────────────────→ ┐
Position Target ──→ [Positional PID] ──→ ±clamp ──┼→ baseSpeed ──→ [Wheel Distribution] ──→ tL/tR
Encoder Feedback ──↑ (posTarget tracks t)          │                                    │
                                               ┌────┘                                    │
                                               ↓                                         ↓
                                          targetVel(mm/s) ──→ [Incremental PI] ──→ PWM
                                                                             ↑
                                                                       encoder counts/10ms
```

- **Outer loop**: Positional PID (`PID_Positional`). Output: speed correction (±15 mm/s)
- **Inner loop**: Incremental PI (`PID_Inc`). Input/Output in counts/10ms domain
- **Wheel distribution**: Straight → both = baseSpeed; Curve → outer = base×0.9, inner = outer − |err|×3.0 + deriv boost

## Mission State Machine

```
FOLLOW ──(2nd cross line)──→ STOP_BRAKE ──(vel≈0)──→ MEASURE_WALL1
  ↑                                                        ↓
  │                                                    TURN_90°
  │                                            (CCW point turn, arc=64.4mm)
  │                                                        ↓
  │                                               MEASURE_WALL2
  │                                                        ↓
  │                                                 TURN_180°
  │                                            (CCW point turn, arc=128.8mm)
  │                                                        ↓
  │                                               MEASURE_WALL3
  │                                                        ↓
  └──────────────────── DONE ──── Serial ────────────────┘
```

## Key Parameters

| Param | Value | Description |
|-------|-------|-------------|
| `WHEEL_DIAM` | 66.5 mm | Measured wheel diameter |
| `ENC_CPR` | 1560 | Encoder counts per revolution |
| `MM_PER_COUNT` | 0.1339 mm | π×66.5/1560 |
| `SPEED_STRAIGHT` | 103.0 mm/s | Feed-forward cruise speed |
| `POS_KP / KI / KD` | 0.6 / 0.05 / 0.3 | Positional PID gains |
| `VEL_KP / KI` | 6.0 / 0.8 | Incremental PI gains |
| `PWM_MAX` | 220 | Max PWM output |
| `TURN_ARC_MM` | 64.4 mm | 90° turn arc (empirically compensated) |

## Serial Commands

| Command | Function |
|---------|----------|
| `s<speed>` | Set target speed (e.g. `s121`) |
| `p<val>` | Adjust outer loop position KP |
| `i<val>` | Adjust outer loop position KI |
| `d<val>` | Adjust outer loop position KD |
| `vp<val>` | Adjust inner loop velocity KP |
| `vi<val>` | Adjust inner loop velocity KI |
| `r` | Reset encoders and PID states |

## File Structure

```
src/
├── line_follower_position_cascade.ino   # Primary variant (711 lines)
└── variants/
    ├── loop2_competition_edge.ino        # V-A: PD steering + PI velocity
    └── loop2_dual_cascade.ino           # V-B: Positional P + PD + PI triple loop
```

## Build & Upload

```bash
# Compile
arduino-cli compile --fqbn arduino:avr:uno src/line_follower_position_cascade.ino

# Upload (replace COM3 with actual port)
arduino-cli upload -p COM3 --fqbn arduino:avr:uno src/line_follower_position_cascade.ino
```

Required library: `MsTimer2`

## Course

Smart Sensing and Signal Processing (SDM273), Southern University of Science and Technology, Spring 2026.

---
**Author**: Lixian Xue (薛力衔) — [LixianXue3](https://github.com/LixianXue3)  
**Student ID**: 12411409
