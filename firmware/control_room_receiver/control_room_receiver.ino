/*
 * =====================================================================================
 * PROJECT: SENTINEL-X
 * CONTROL ROOM RECEIVER & MONITORING DASHBOARD (REVISED)
 * 
 * Hardware Platform : ESP32 (Control Room Node)
 * Comms             : SX1278 LoRa Transceiver (SPI)
 * Output Interface  : USB Serial Monitor Dashboard (115200 baud)
 * 
 * SAFETY PARADIGM:
 * 1. Control room NEVER controls the machine fan directly.
 * 2. Protection is 100% autonomous at the machine node.
 * 3. Never assume missing or delayed LoRa packets indicate a NORMAL condition.
 * 4. Stale link warnings trigger automatically if telemetry heartbeat is interrupted.
 * =====================================================================================
 */

#include <SPI.h>
#include <LoRa.h>

// =====================================================================================
// 1. PIN CONFIGURATIONS
// =====================================================================================

// LoRa SX1278 (SPI)
#define LORA_SCK        18
#define LORA_MISO       19
#define LORA_MOSI       23
#define LORA_SS         5
#define LORA_RST        14
#define LORA_DIO0       26

// =====================================================================================
// 2. CONFIGURATION & TUNABLE PARAMETERS
// =====================================================================================

#define LORA_FREQUENCY          433E6   // 433 MHz carrier
#define PACKET_TIMEOUT_MS       3500    // Timeout for connection loss warning
#define DASHBOARD_REFRESH_MS    1000    // Refresh frequency for control dashboard

// =====================================================================================
// 3. TELEMETRY DATA STRUCTURE
// =====================================================================================

struct MachineTelemetry {
  char device[24];
  uint32_t sequence;
  char state[16];
  float riskScore;
  float confidence;
  float tiltChange;
  float accelDev;
  uint32_t vibrationEvents;
  float temperature;
  int humidity;
  char fanState[8];
  char mpuHealth[12];
  int rssi;
  float snr;
  bool validPacketReceived;
  uint32_t lastPacketTimestamp;
};

MachineTelemetry telemetry = {
  "UNKNOWN", 0, "UNKNOWN", 0.0f, 0.0f, 0.0f, 0.0f, 0, 0.0f, 0, "UNKNOWN", "UNKNOWN", 0, 0.0f, false, 0
};

bool loraInitialized = false;
uint32_t lastTimeoutAlert = 0;

// =====================================================================================
// 4. FORWARD DECLARATIONS
// =====================================================================================

void parseLoRaPacket(String packet);
void printControlDashboard();
void checkConnectionTimeout();

// =====================================================================================
// 5. ARDUINO SETUP
// =====================================================================================

void setup() {
  Serial.begin(115200);
  delay(500);

  Serial.println(F("\n=================================================="));
  Serial.println(F("     SENTINEL-X CONTROL ROOM RECEIVER ONLINE      "));
  Serial.println(F("=================================================="));

  // Initialize SX1278 LoRa Module
  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);
  if (LoRa.begin(LORA_FREQUENCY)) {
    loraInitialized = true;
    LoRa.setSyncWord(0xF3);
    Serial.println(F("[INIT] LoRa SX1278 Receiver: READY (433 MHz, Sync: 0xF3)"));
  } else {
    Serial.println(F("[FATAL] LoRa SX1278 Receiver initialization FAILED!"));
    Serial.println(F("Check SPI wiring, 3.3V power, and antenna connection."));
  }

  Serial.println(F("[READY] Awaiting live machine telemetry stream...\n"));
}

// =====================================================================================
// 6. MAIN EXECUTION LOOP
// =====================================================================================

void loop() {
  // Check for incoming LoRa packet non-blocking
  int packetSize = LoRa.parsePacket();
  if (packetSize) {
    String incomingPacket = "";
    while (LoRa.available()) {
      incomingPacket += (char)LoRa.read();
    }

    telemetry.rssi = LoRa.packetRssi();
    telemetry.snr  = LoRa.packetSnr();

    // Parse packet
    parseLoRaPacket(incomingPacket);

    // Print dashboard immediately upon reception
    printControlDashboard();
  }

  // Periodic link watchdog
  checkConnectionTimeout();
}

// =====================================================================================
// 7. PACKET PARSER
// =====================================================================================

void parseLoRaPacket(String packet) {
  // Expected format:
  // SENTINEL-X,SEQ:104,STATE:WARNING,RISK:48.2,CONF:86.0,TILT:7.2,ACC:0.21,VIB:12,TEMP:34.6,HUM:58,FAN:ON,MPU:OK

  packet.trim();
  if (packet.length() < 10) return;

  int startIdx = 0;
  int tokenIndex = 0;

  while (startIdx < packet.length()) {
    int commaIdx = packet.indexOf(',', startIdx);
    String token;
    if (commaIdx == -1) {
      token = packet.substring(startIdx);
      startIdx = packet.length();
    } else {
      token = packet.substring(startIdx, commaIdx);
      startIdx = commaIdx + 1;
    }

    token.trim();

    if (tokenIndex == 0) {
      token.toCharArray(telemetry.device, sizeof(telemetry.device));
    } else {
      int colonIdx = token.indexOf(':');
      if (colonIdx != -1) {
        String key = token.substring(0, colonIdx);
        String val = token.substring(colonIdx + 1);

        if (key.equalsIgnoreCase("SEQ")) {
          telemetry.sequence = val.toInt();
        } else if (key.equalsIgnoreCase("STATE")) {
          val.toCharArray(telemetry.state, sizeof(telemetry.state));
        } else if (key.equalsIgnoreCase("RISK")) {
          telemetry.riskScore = val.toFloat();
        } else if (key.equalsIgnoreCase("CONF")) {
          telemetry.confidence = val.toFloat();
        } else if (key.equalsIgnoreCase("TILT")) {
          telemetry.tiltChange = val.toFloat();
        } else if (key.equalsIgnoreCase("ACC")) {
          telemetry.accelDev = val.toFloat();
        } else if (key.equalsIgnoreCase("VIB")) {
          telemetry.vibrationEvents = val.toInt();
        } else if (key.equalsIgnoreCase("TEMP")) {
          telemetry.temperature = val.toFloat();
        } else if (key.equalsIgnoreCase("HUM")) {
          telemetry.humidity = val.toInt();
        } else if (key.equalsIgnoreCase("FAN")) {
          val.toCharArray(telemetry.fanState, sizeof(telemetry.fanState));
        } else if (key.equalsIgnoreCase("MPU")) {
          val.toCharArray(telemetry.mpuHealth, sizeof(telemetry.mpuHealth));
        }
      }
    }
    tokenIndex++;
  }

  telemetry.validPacketReceived = true;
  telemetry.lastPacketTimestamp = millis();
}

// =====================================================================================
// 8. CONTROL ROOM SERIAL DASHBOARD
// =====================================================================================

void printControlDashboard() {
  Serial.println(F("\n========================================"));
  Serial.println(F("        SENTINEL-X CONTROL ROOM         "));
  Serial.println(F("========================================"));
  Serial.print(F("Device       : ")); Serial.println(telemetry.device);
  Serial.print(F("Sequence     : ")); Serial.println(telemetry.sequence);
  Serial.print(F("Machine State: ")); Serial.println(telemetry.state);
  Serial.print(F("Risk Score   : ")); Serial.print(telemetry.riskScore, 1); Serial.println(F("/100"));
  Serial.print(F("Confidence   : ")); Serial.print(telemetry.confidence, 1); Serial.println(F(" %"));
  Serial.print(F("MPU Health   : ")); Serial.println(telemetry.mpuHealth);
  Serial.print(F("Tilt Change  : ")); Serial.print(telemetry.tiltChange, 1); Serial.println(F(" deg"));
  Serial.print(F("Accel Dev.   : ")); Serial.print(telemetry.accelDev, 2); Serial.println(F(" g"));
  Serial.print(F("Vibration    : ")); Serial.print(telemetry.vibrationEvents); Serial.println(F(" events"));
  Serial.print(F("Temperature  : ")); Serial.print(telemetry.temperature, 1); Serial.println(F(" C"));
  Serial.print(F("Humidity     : ")); Serial.print(telemetry.humidity); Serial.println(F(" %"));
  Serial.print(F("Fan          : ")); Serial.println(telemetry.fanState);
  Serial.print(F("LoRa Link    : CONNECTED (RSSI: "));
  Serial.print(telemetry.rssi);
  Serial.print(F(" dBm, SNR: "));
  Serial.print(telemetry.snr, 1);
  Serial.println(F(" dB)"));
  Serial.println(F("========================================"));

  if (strcmp(telemetry.state, "CRITICAL") == 0) {
    Serial.println(F("[EMERGENCY] >>> CRITICAL CONDITION CONFIRMED AT MACHINE <<<"));
    Serial.println(F("[STATUS] Machine fan has been isolated autonomously on-site."));
  }
}

// =====================================================================================
// 9. CONNECTION TIMEOUT WATCHDOG
// =====================================================================================

void checkConnectionTimeout() {
  uint32_t now = millis();

  if (telemetry.validPacketReceived && (now - telemetry.lastPacketTimestamp > PACKET_TIMEOUT_MS)) {
    if (now - lastTimeoutAlert >= 2000) {
      lastTimeoutAlert = now;

      Serial.println(F("\n**************************************************"));
      Serial.println(F(" WARNING: NO RECENT DATA FROM MACHINE NODE !       "));
      Serial.print(F(" Last packet received "));
      Serial.print((now - telemetry.lastPacketTimestamp) / 1000);
      Serial.println(F(" seconds ago."));
      Serial.println(F(" LoRa Link Status: DISCONNECTED / TIMED OUT      "));
      Serial.println(F(" IMPORTANT: Machine autonomous protection operates"));
      Serial.println(F(" locally on-site. DO NOT assume machine is safe!  "));
      Serial.println(F("**************************************************"));
    }
  }
}
