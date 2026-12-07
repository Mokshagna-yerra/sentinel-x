# Firmware GPIO assignments

The following GPIO assignments are copied from the supplied firmware definitions. They are **code-defined pin assignments**, not a claim that every physical jumper-wire connection has been independently traced. Some wiring is obscured in the prototype photographs; verify connections on the actual breadboard before rebuilding the circuit.

## Machine node (ESP32 #1)

| Interface / module | ESP32 GPIO | Firmware definition |
|---|---:|---|
| SW-420 digital output | 27 | `SW420_PIN` |
| I²C SDA (MPU6050 and OLED) | 21 | `I2C_SDA` |
| I²C SCL (MPU6050 and OLED) | 22 | `I2C_SCL` |
| DHT11 data | 4 | `DHT_PIN` |
| LoRa SCK | 18 | `LORA_SCK` |
| LoRa MISO | 19 | `LORA_MISO` |
| LoRa MOSI | 23 | `LORA_MOSI` |
| LoRa chip select (SS) | 5 | `LORA_SS` |
| LoRa reset | 14 | `LORA_RST` |
| LoRa DIO0 | 26 | `LORA_DIO0` |
| Green LED | 32 | `GREEN_LED` |
| Yellow LED | 33 | `YELLOW_LED` |
| Red LED | 25 | `RED_LED` |
| Buzzer | 13 | `BUZZER_PIN` |
| L298N motor input 1 | 16 | `MOTOR_IN1` |
| L298N motor input 2 | 17 | `MOTOR_IN2` |

The firmware sets the OLED I²C address to 0x3C and the MPU I²C address to 0x68.

## Control-room receiver (ESP32 #2)

| LoRa signal | ESP32 GPIO |
|---|---:|
| SCK | 18 |
| MISO | 19 |
| MOSI | 23 |
| SS | 5 |
| Reset | 14 |
| DIO0 | 26 |

## Radio configuration in source

| Parameter | Value |
|---|---|
| LoRa frequency | 433 MHz |
| Sync word | 0xF3 |
| Machine-node transmit power setting | 17 (library setting) |
| Receiver packet timeout constant | 3500 ms |
| Receiver USB serial baud rate | 115200 |

The machine-node firmware also initializes USB serial at 115200 baud.

## Electrical and wiring details to verify

The source constants do not fully specify power distribution, ground topology, module variants, antenna details, L298N supply arrangement, fan current, or protection components. These must be verified from the actual prototype and component datasheets before reproducing or modifying the hardware. Never infer these details solely from the GPIO table.
