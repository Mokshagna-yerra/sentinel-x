# Firmware methodology

This document summarizes constants and behavior visible in the supplied machine-node firmware. It describes the implementation, not a claim that the selected thresholds are validated for a particular industrial machine.

## Sensor acquisition and preprocessing

| Input | Firmware behavior |
|---|---|
| MPU6050 | Raw I²C register access; reads the accelerometer, temperature and gyroscope register block |
| MPU sampling interval | 50 ms target interval (20 Hz) |
| IMU calibration | Collects up to 100 valid stationary samples; calibration is accepted at 80 or more samples within the attempt window |
| IMU filtering | Exponential moving average with `EMA_ALPHA = 0.20` for roll, pitch and acceleration magnitude |
| SW-420 | GPIO interrupt on CHANGE; pulses less than 4 ms apart are ignored |
| Vibration window | Pulse count is transferred/reset over a 1000 ms window |
| DHT11 | Temperature and humidity reads scheduled every 2000 ms |

The IMU processing derives roll and pitch from acceleration and computes acceleration magnitude. The firmware also reads gyroscope register values, but the current risk calculations use tilt change, acceleration-magnitude deviation, vibration-event count and temperature.

## Risk-score calculation

The firmware normalizes four sensor-derived values and combines them using weighted sensor fusion.

| Parameter | Weight | Normalization reference in source |
|---|---:|---|
| Tilt change | 30% | 15 degrees corresponds to 100% normalized tilt risk |
| Acceleration deviation | 30% | 0.50 g corresponds to 100% normalized acceleration risk |
| Vibration events | 25% | 20 events in the 1-second window corresponds to 100% normalized vibration risk |
| Temperature | 15% | 30 °C or below maps to 0%; 60 °C or above maps to 100% |

The source dynamically renormalizes the weighted sum when the MPU or DHT11 is unavailable/invalid. The resulting raw risk is clamped to 0–100 and then smoothed using the same EMA coefficient.

## State machine

The four severity states and score boundaries are defined in firmware:

| State evaluation | Threshold / condition |
|---|---|
| NORMAL → WATCH | Score at or above 25 |
| WATCH → WARNING | Score at or above 40 |
| Any non-critical state → CRITICAL by score | Score at or above 65 |
| Hysteresis margin | 5 score points |
| WATCH candidate confirmation | 500 ms |
| WARNING candidate confirmation | 700 ms |
| CRITICAL candidate confirmation | 700 ms |
| Recovery candidate confirmation | 1500 ms |
| Minimum state hold | 500 ms |

The source also defines multi-hazard emergency override conditions:
- At least 30 vibration events in the window together with tilt change of at least 12 degrees.
- Acceleration deviation of at least 0.70 g together with tilt change of at least 12 degrees.
- Tilt change of at least 25 degrees.
- Valid DHT11 temperature of at least 70 °C.

A confirmed CRITICAL state is latched. The serial reset command checks the filtered risk score against the CRITICAL score threshold before clearing the latch. This reset behavior should be reviewed further because the independent emergency-override conditions are not separately re-evaluated in that reset check. Do not treat the prototype latch as a certified safety interlock.

## Scheduled tasks

| Task | Firmware interval |
|---|---:|
| MPU processing and EMA | 50 ms |
| Risk evaluation and state machine | 100 ms |
| OLED refresh | 500 ms |
| LoRa telemetry transmission | 1000 ms |
| Serial diagnostics | 1000 ms |
| DHT11 acquisition | 2000 ms |
| SW-420 counting window | 1000 ms |

The control-room receiver uses a 3500 ms packet-timeout constant and reports link timeout warnings when packets stop arriving.

## Local outputs

The machine-node source maps states to local outputs:
- NORMAL: green LED, fan ON, buzzer OFF.
- WATCH: yellow LED, fan ON, buzzer OFF.
- WARNING: yellow LED, fan ON, intermittent buzzer.
- CRITICAL: red LED, fan OFF, continuous buzzer.

The control-room receiver is described in its source as a monitoring node; machine fan control remains on the machine node.

## Demo commands

The machine-node firmware accepts serial commands:
- `N`: demo NORMAL
- `W`: demo WATCH
- `Y`: demo WARNING
- `C`: demo CRITICAL
- `A`: return to automatic mode
- `R`: attempt to reset the critical latch
- `B`: recalibrate the IMU baseline

These commands are useful for exercising output/display states. Demo-mode behavior must be distinguished from automatic sensor-triggered behavior in any demonstration or test report.
