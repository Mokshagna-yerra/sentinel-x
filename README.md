# SENTINEL-X
## Edge-Intelligent Machine Condition Monitoring System

Sentinel-X is a two-node embedded monitoring prototype that acquires machine-condition data, evaluates machine state locally, sends telemetry over LoRa, and presents the received data through a browser-based control-room dashboard.

**Hardware implementation:** breadboard prototype  
**System validation:** the project owner confirms that the complete system has been tested with physical hardware and that live hardware telemetry reaches the dashboard.

> This repository documents a prototype. It is not a certified industrial safety controller, and its risk score or state classification should not be treated as a substitute for validated protective equipment.

## System overview

```text
 MACHINE NODE                                      CONTROL ROOM
┌──────────────────────────┐                 ┌──────────────────────────┐
│ ESP32 #1                 │                 │ ESP32 #2                 │
│                          │                 │                          │
│ MPU6050 (I²C)             │   SX1278 LoRa   │ SX1278 LoRa receiver     │
│ SW-420 vibration input   │ ──────────────> │ Serial telemetry output  │
│ DHT11 temperature        │                 └────────────┬─────────────┘
│                          │                              │ USB serial
│ Local state / risk logic │                              │ 115200 baud
│ OLED + LEDs + buzzer     │                              v
│ L298N + DC fan           │                 ┌──────────────────────────┐
└──────────────────────────┘                 │ Python serial bridge     │
                                             │ JSON telemetry handling  │
                                             │ WebSocket server :8765   │
                                             └────────────┬─────────────┘
                                                          │ WebSocket
                                                          v
                                             ┌──────────────────────────┐
                                             │ Browser dashboard        │
                                             │ Status, risk, sensors,   │
                                             │ charts and event log     │
                                             └──────────────────────────┘
```

The Python bridge and browser dashboard are monitoring components. The bridge documentation and implementation state that it does not issue commands to the machine node; local machine-side logic handles the prototype's fan and alert behavior.

## Main capabilities represented in the source

- Machine-side acquisition from an MPU6050 IMU, SW-420 digital vibration sensor and DHT11.
- Local filtering, baseline handling and state/risk evaluation in the machine-node firmware.
- Local indications through an OLED, status LEDs and buzzer.
- Fan switching through an L298N motor driver.
- LoRa telemetry from the machine node to a control-room ESP32.
- Serial telemetry from the receiver to a Python bridge.
- WebSocket delivery to a browser dashboard.
- Dashboard panels for machine state, risk, confidence, sensor telemetry, charts and events.
- A separate demo mode for exercising the dashboard without live hardware.

## Hardware

The physical prototype is assembled on a breadboard using jumper wires. The following components are identified from the supplied firmware and project photographs:

| Component | Role |
|---|---|
| ESP32 development boards (two-node arrangement) | Machine node and control-room receiver |
| MPU6050 | Inertial measurement over I²C |
| SW-420 | Digital vibration event input |
| DHT11 | Temperature and humidity sensing |
| SX1278 LoRa transceivers | Wireless telemetry link |
| SSD1306 OLED | Local machine-node status display |
| L298N motor driver | DC fan control interface |
| DC fan | Prototype load / machine representation |
| LEDs and buzzer | Local state indication and alerting |
| Breadboard and jumper wires | Prototype interconnections |

The firmware contains raw I²C register access for the IMU and recognizes multiple device identity values, including the MPU6050 identity. Some source comments and internal function names still say “MPU6500”; the physical module used in this project is confirmed by the owner as **MPU6050**. The original firmware is retained as supplied; this naming discrepancy is documented for transparency.

Exact pin-to-pin wiring and complete supply specifications have not yet been separately verified. Refer to the firmware definitions and review the circuit before recreating the hardware.

## Repository layout

```text
firmware/
  machine_node/                 Machine-side ESP32 firmware
  control_room_receiver/        Control-room ESP32 firmware
backend/
  serial_bridge.py              Serial-to-WebSocket bridge
  requirements.txt              Python dependencies
frontend/
  index.html
  css/styles.css
  js/                            Dashboard modules
hardware/                        Hardware notes and diagrams
docs/                             Architecture, methodology and testing notes
media/                            Prototype and dashboard photographs
```

## Software requirements

- Arduino IDE or PlatformIO with an ESP32 development-board platform.
- Arduino libraries used by the machine firmware: LoRa, DHT sensor library, and Adafruit SSD1306 (with its required graphics dependency). The firmware uses the ESP32 Arduino core I²C/SPI APIs.
- Python 3.
- Python packages listed in [backend/requirements.txt](backend/requirements.txt).
- A modern browser.

Check the firmware's include statements and installed board-core version when setting up the Arduino build environment. Library versions and a reproducible build manifest have not yet been recorded.

## Running the control-room software

1. Connect the control-room ESP32 to the computer over USB.
2. Install the Python dependencies:

   ```bash
   cd backend
   python -m venv .venv
   # Windows:
   .venv\Scripts\activate
   # macOS / Linux:
   source .venv/bin/activate
   pip install -r requirements.txt
   ```

3. Start the bridge, allowing its serial-port auto-detection:

   ```bash
   python serial_bridge.py
   ```

   Or choose the receiver's serial port explicitly:

   ```bash
   python serial_bridge.py --port COM5
   ```

   Replace `COM5` with the actual port on your computer. The bridge source configures serial communication at 115200 baud and a WebSocket server on port 8765 by default.

4. Serve the `frontend/` directory using a local static web server (for example, VS Code Live Server) and open `index.html` through that server.
5. Confirm that the dashboard indicates the bridge and LoRa link are connected and that incoming telemetry is marked as live.

For dashboard-only demonstration, use the frontend's demo-mode feature. Demo telemetry is simulated and must not be presented as hardware measurements.

## Testing status

The project owner reports that:
- the complete system has been tested with physical hardware; and
- live hardware telemetry is received by the browser dashboard through the ESP32 receiver and Python/WebSocket bridge.

Photographs supplied with the project show a breadboard prototype, OLED status output and a dashboard session. The numeric values visible in those photographs are example observations from those captured sessions, not controlled benchmark results.

No independently repeatable test report, measured radio range, latency distribution, packet-loss rate, calibration accuracy or long-duration reliability data is currently included.

## Known limitations and work remaining

- The hardware is a breadboard prototype; there is no custom PCB in the current implementation.
- A complete verified pin-connection table and wiring schematic still need to be added.
- Source comments and internal IMU function names contain MPU6500 wording even though the physical module is MPU6050.
- Firmware dependency versions and a reproducible build/test procedure need to be recorded.
- Quantitative validation (radio range, telemetry latency, packet loss, sensor repeatability and fault-response timing) has not been documented.
- Risk classification and local fan/alert behavior require further systematic testing before any industrial deployment claim.
- This prototype should not be connected to safety-critical machinery without independent engineering review and appropriate certified protection.

## Future improvements

- Produce a verified circuit schematic and a cleaner, mechanically secure hardware assembly.
- Design a PCB after validating the breadboard circuit.
- Add repeatable test procedures and publish measured results with test conditions.
- Record firmware/library versions and automate available software checks.
- Improve fault handling, telemetry diagnostics and long-duration monitoring evidence.

## Project evidence

See the [media](media/) directory for photographs of the supplied prototype and dashboard. Architecture and test notes are in [docs/](docs/).

## Author

**Yerra Venkata Mokshagna**  
Electronics and Communication Engineering  
VNR Vignana Jyothi Institute of Engineering and Technology, Hyderabad  
GitHub: [Mokshagna-yerra](https://github.com/Mokshagna-yerra)

---

This repository is being organized from the project's supplied firmware, backend, frontend and owner-provided hardware evidence. Implementation details not yet verified are explicitly marked as pending rather than inferred.
