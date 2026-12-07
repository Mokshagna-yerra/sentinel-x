# Hardware implementation

## Prototype format

The supplied prototype photographs and owner confirmation establish that the current system is assembled on a breadboard with jumper wires. No custom PCB is used in this version.

## Identified components

| Component | Function / location |
|---|---|
| ESP32 development boards | Machine node and control-room receiver |
| MPU6050 | Accelerometer and gyroscope, I²C |
| SW-420 | Digital vibration event sensing |
| DHT11 | Temperature and humidity |
| SX1278 LoRa modules | Wireless node-to-receiver telemetry |
| SSD1306 OLED | Local status display |
| L298N | DC fan motor-driver interface |
| DC fan | Prototype actuator / load |
| LEDs and buzzer | Local indication and alerting |
| Breadboard and jumper wires | Prototype interconnections |

## Wiring documentation status

A complete pin-to-pin connection table and circuit schematic have not yet been independently verified. Do not infer wiring from the photographs alone; several connections are obscured. Use the GPIO definitions in the firmware as a starting point, then validate each connection against the physical prototype before publishing a definitive wiring diagram.

## IMU identification note

The owner confirms that the physical IMU module is MPU6050. Some comments and function names in the supplied firmware retain MPU6500 terminology. The source has not been silently changed.
