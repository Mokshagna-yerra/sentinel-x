# System architecture

Sentinel-X uses two ESP32 nodes and a host-side monitoring stack.

## 1. Machine node

The machine-node firmware is responsible for sensor acquisition, machine-state processing and local outputs. The supplied firmware references:
- MPU6050-compatible inertial sensing through raw I²C register access (physical module confirmed as MPU6050).
- SW-420 digital vibration input with interrupt-based pulse/event tracking.
- DHT11 temperature and humidity sensor.
- SSD1306 OLED over I²C.
- SX1278 LoRa radio over SPI.
- Status LEDs, buzzer and an L298N-driven DC fan.

## 2. Wireless link and control-room receiver

The machine node sends telemetry using LoRa. The second ESP32 runs the control-room receiver firmware and emits received telemetry over USB serial. The bridge source expects serial data at 115200 baud.

## 3. Host bridge and dashboard

```text
ESP32 machine node
    | LoRa / SX1278
ESP32 control-room receiver
    | USB serial, 115200 baud
backend/serial_bridge.py
    | WebSocket, default port 8765
frontend (browser)
```

The Python bridge reads serial telemetry, parses the receiver's JSON-line messages and broadcasts updates to WebSocket clients. The dashboard is a browser frontend split into interface, styling, application logic, charts, WebSocket handling, events and demo-mode modules.

## Safety boundary

The bridge is monitoring-only and does not send control commands to the machine node. The machine-side firmware contains local state and output logic. Treat this repository as a prototype, not a certified machine-safety system.

## Verification notes

The owner confirms full-system testing with physical hardware and live telemetry on the dashboard. The exact wiring diagram and all pin-level connections still need separate verification. The physical IMU is MPU6050; legacy MPU6500 wording remains in some firmware comments and identifiers.
