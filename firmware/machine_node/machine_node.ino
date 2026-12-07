/*
 * =====================================================================================
 * PROJECT: SENTINEL-X
 * AUTONOMOUS PREDICTIVE-MAINTENANCE AND AUTO-SHUTDOWN SENTINEL
 * 
 * Hardware Platform : ESP32 (Machine Node)
 * Sensors Used      : MPU6500-Compatible IMU (Raw I2C), SW-420 (Digital), DHT11 (Digital)
 * Actuator          : L298N Motor Driver driving a 12V DC Industrial Fan
 * Display & Comms   : SSD1306 0.96" OLED (I2C), SX1278 LoRa Transceiver (SPI)
 * Indicators        : Green LED, Yellow LED, Red LED, Active Buzzer
 * 
 * ARCHITECTURAL CORE:
 * Restores the proven Environmental Intelligence Network risk-processing engine:
 * 1. Accurate startup stationary baseline profiling (100 samples).
 * 2. Stable 0.20 EMA filtering on MPU magnitude, roll, pitch, and risk score.
 * 3. 1000 ms windowed SW-420 vibration accounting (eliminating transient noise).
 * 4. 4-tier explainable weighted sensor fusion: Tilt (30%), Accel (30%), Vib (25%), Temp (15%).
 * 5. Deterministic staged progression: NORMAL -> WATCH -> WARNING -> CRITICAL.
 * 6. Guaranteed Yellow LED activation in both WATCH and WARNING.
 * =====================================================================================
 */

#include <Wire.h>
#include <SPI.h>
#include <LoRa.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <DHT.h>
#include <math.h>

// =====================================================================================
// 1. PIN CONFIGURATIONS
// =====================================================================================

// SW-420 Vibration Sensor
#define SW420_PIN               27
#define SW420_ACTIVE_LEVEL      HIGH

// I2C Bus: MPU6500-compatible sensor & SSD1306 OLED
#define I2C_SDA                 21
#define I2C_SCL                 22

// DHT11 Temperature & Humidity Sensor
#define DHT_PIN                 4
#define DHT_TYPE                DHT11

// LoRa SX1278 (SPI)
#define LORA_SCK                18
#define LORA_MISO               19
#define LORA_MOSI               23
#define LORA_SS                 5
#define LORA_RST                14
#define LORA_DIO0               26

// Status Indicators
#define GREEN_LED               32
#define YELLOW_LED              33
#define RED_LED                 25
#define BUZZER_PIN              13
#define LED_ACTIVE_HIGH         true

// L298N Motor Driver (Fan Control)
#define MOTOR_IN1               16
#define MOTOR_IN2               17
#define MOTOR_DIR_INVERT        false

// =====================================================================================
// 2. MPU6500 RAW-I2C REGISTERS & CONSTANTS
// =====================================================================================

#define MPU_ADDR                0x68
#define MPU_WHO_AM_I            0x75
#define MPU_PWR_MGMT_1          0x6B
#define MPU_ACCEL_CONFIG        0x1C
#define MPU_GYRO_CONFIG         0x1B
#define MPU_ACCEL_XOUT_H        0x3B

// Scaling factors for ±2g and ±250 dps
#define ACCEL_SCALE_FACTOR      16384.0f  // LSB/g
#define GYRO_SCALE_FACTOR       131.0f    // LSB/dps

// =====================================================================================
// 3. SYSTEM CONFIGURATION & TUNABLE PARAMETERS
// =====================================================================================

#define DEVICE_NAME             "SENTINEL-X"
#define LORA_FREQUENCY          433E6
#define SCREEN_WIDTH            128
#define SCREEN_HEIGHT           64
#define OLED_RESET              -1
#define OLED_I2C_ADDRESS        0x3C

// EMA Filter Coefficient
#define EMA_ALPHA               0.20f

// Sensor Fusion Weights (Sum = 100)
#define WEIGHT_TILT             30.0f
#define WEIGHT_ACCEL            30.0f
#define WEIGHT_VIB              25.0f
#define WEIGHT_TEMP             15.0f

// Normalization Threshold Limits
#define NORM_TILT_MAX_DEG       15.0f     // 15 deg change = 100% tilt risk
#define NORM_ACCEL_MAX_G        0.50f     // 0.50g deviation = 100% accel risk
#define NORM_VIB_MAX_COUNT      20.0f     // 20 events/second = 100% vib risk
#define NORM_TEMP_MIN_C         30.0f     // 30 C or below = 0% temp risk
#define NORM_TEMP_MAX_C         60.0f     // 60 C or above = 100% temp risk

// Risk State Thresholds
#define SCORE_WATCH_THRESH      25.0f
#define SCORE_WARNING_THRESH    40.0f
#define SCORE_CRITICAL_THRESH   65.0f
#define HYSTERESIS_MARGIN       5.0f

// State Transition Confirmation Durations (ms)
const uint32_t WATCH_CONFIRMATION_MS    = 500;
const uint32_t WARNING_CONFIRMATION_MS  = 700;
const uint32_t CRITICAL_CONFIRMATION_MS = 700;
const uint32_t NORMAL_RECOVERY_MS       = 1500;
const uint32_t MIN_STATE_HOLD_MS        = 500;

// Non-blocking Timing Intervals (ms)
#define INTERVAL_MPU_PROC       50        // 20 Hz IMU acquisition & EMA filtering
#define INTERVAL_RISK_EVAL      100       // 10 Hz Risk fusion & state machine evaluation
#define INTERVAL_OLED_UPDATE    500       // 2 Hz OLED refresh
#define INTERVAL_SERIAL_LOG     1000      // 1 Hz Clean diagnostics print
#define INTERVAL_LORA_TX        1000      // 1 Hz Telemetry packet broadcast
#define INTERVAL_DHT_READ       2000      // 0.5 Hz DHT11 acquisition
#define WINDOW_VIB_MS           1000      // 1000 ms vibration counting window

// =====================================================================================
// 4. DATA TYPES & ENUMERATIONS
// =====================================================================================

enum SeverityLevel {
  NORMAL,
  WATCH,
  WARNING,
  CRITICAL
};

enum OperatingMode {
  MODE_AUTOMATIC,
  MODE_DEMO_NORMAL,
  MODE_DEMO_WATCH,
  MODE_DEMO_WARNING,
  MODE_DEMO_CRITICAL
};

struct MPUData {
  float accelX;
  float accelY;
  float accelZ;
  float gyroX;
  float gyroY;
  float gyroZ;
  float accelerationMagnitude;
  float roll;
  float pitch;
};

struct BaselineData {
  float baselineAccelerationMagnitude;
  float baselineRoll;
  float baselinePitch;
  bool isCalibrated;
};

// =====================================================================================
// 5. GLOBAL STATE & SENSOR OBJECTS
// =====================================================================================

Adafruit_SSD1306 oled(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
DHT dht(DHT_PIN, DHT_TYPE);

MPUData mpuData;
BaselineData baseline;
bool mpuAvailable = false;
uint32_t mpuReadErrors = 0;
uint8_t mpuWhoAmI = 0x00;

// Filtered MPU Metrics
float filteredRoll = 0.0f;
float filteredPitch = 0.0f;
float filteredAccelerationMagnitude = 1.0f;
float tiltChange = 0.0f;
float accelerationDeviation = 0.0f;

// SW-420 Vibration Tracking
volatile uint32_t isrPulseCounter = 0;
volatile uint32_t isrLastPulseMicros = 0;
uint32_t vibrationEvents = 0;
uint32_t lastVibrationWindowTime = 0;

// DHT11 Metrics
float temperatureC = 25.0f;
float humidityPercent = 50.0f;
bool dhtValid = false;
uint32_t dhtReadErrors = 0;

// Explainable Risk Metrics
float tiltRisk = 0.0f;
float accelRisk = 0.0f;
float vibRisk = 0.0f;
float tempRisk = 0.0f;
float rawRiskScore = 0.0f;
float filteredRiskScore = 0.0f;
float confidenceScore = 100.0f;

// State Machine
SeverityLevel currentState = NORMAL;
SeverityLevel candidateState = NORMAL;
uint32_t candidateStateSince = 0;
uint32_t lastStateChangeTime = 0;
bool criticalLatched = false;
bool cachedFanState = false;
OperatingMode currentMode = MODE_AUTOMATIC;
uint32_t packetSequence = 0;

// Subsystems
bool oledInitialized = false;
bool loraInitialized = false;

// Timers
uint32_t timerMpuProc    = 0;
uint32_t timerRiskEval   = 0;
uint32_t timerOledUpdate = 0;
uint32_t timerSerialLog  = 0;
uint32_t timerLoraTx     = 0;
uint32_t timerDhtRead    = 0;
uint32_t buzzerTimer     = 0;
bool buzzerPhase         = false;

// =====================================================================================
// 6. INTERRUPT SERVICE ROUTINES
// =====================================================================================

void IRAM_ATTR isrSW420() {
  uint32_t nowMicros = micros();
  // Hardware debounce: Ignore pulses within 4ms
  if (nowMicros - isrLastPulseMicros > 4000) {
    isrPulseCounter++;
    isrLastPulseMicros = nowMicros;
  }
}

// =====================================================================================
// 7. FORWARD DECLARATIONS
// =====================================================================================

bool writeRegister(uint8_t reg, uint8_t data);
uint8_t readRegister(uint8_t reg);
void initMPU6500();
void calibrateMPU();
void readMPU6500();
void processSW420Window();
void readDHT11();
void computeRiskScores();
void computeConfidence();
SeverityLevel calculateTargetSeverity(float score, SeverityLevel current);
void evaluateStateTransitions();
void applyStateOutputs(SeverityLevel state);
void writeLED(int pin, bool state);
void setFan(bool enable);
void fanOn();
void fanOff();
void updateOLED();
void sendLoRaTelemetry(bool forceImmediate = false);
void printSerialDiagnostics();
void handleSerialCommands();
void startupLEDTest();

// =====================================================================================
// 8. ARDUINO SETUP
// =====================================================================================

void setup() {
  Serial.begin(115200);
  delay(250);

  // Initialize GPIO outputs
  pinMode(GREEN_LED, OUTPUT);
  pinMode(YELLOW_LED, OUTPUT);
  pinMode(RED_LED, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(MOTOR_IN1, OUTPUT);
  pinMode(MOTOR_IN2, OUTPUT);

  // Safe initial output states
  writeLED(GREEN_LED, false);
  writeLED(YELLOW_LED, false);
  writeLED(RED_LED, false);
  digitalWrite(BUZZER_PIN, LOW);
  fanOff();

  // Startup LED diagnostic sequence (Green -> Yellow -> Red for 500 ms each)
  startupLEDTest();

  // Initialize SW-420 input
  pinMode(SW420_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(SW420_PIN), isrSW420, CHANGE);

  // Initialize I2C Bus on GPIO 21 (SDA) and GPIO 22 (SCL) at 100 kHz
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);

  // Initialize SSD1306 OLED Display
  if (oled.begin(SSD1306_SWITCHCAPVCC, OLED_I2C_ADDRESS)) {
    oledInitialized = true;
    oled.clearDisplay();
    oled.setTextColor(SSD1306_WHITE);
    oled.setTextSize(1);
    oled.setCursor(0, 10);
    oled.println(F("SENTINEL-X BOOTING"));
    oled.setCursor(0, 25);
    oled.println(F("Init MPU6500..."));
    oled.display();
  }

  // Initialize MPU6500 Raw-I2C Driver
  initMPU6500();

  // Perform 100-sample accurate stationary baseline calibration
  if (mpuAvailable) {
    calibrateMPU();
  } else {
    baseline.baselineAccelerationMagnitude = 1.0f;
    baseline.baselineRoll = 0.0f;
    baseline.baselinePitch = 0.0f;
    baseline.isCalibrated = false;
  }

  // Initialize DHT11 Sensor
  dht.begin();

  // Initialize LoRa SX1278 Transceiver
  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);
  if (LoRa.begin(LORA_FREQUENCY)) {
    loraInitialized = true;
    LoRa.setSyncWord(0xF3);
    LoRa.setTxPower(17);
  }

  // Initial State: NORMAL with Fan Running
  currentState = NORMAL;
  candidateState = NORMAL;
  candidateStateSince = millis();
  lastStateChangeTime = millis();
  applyStateOutputs(currentState);
}

// =====================================================================================
// 9. MAIN EXECUTION LOOP
// =====================================================================================

void loop() {
  uint32_t currentMillis = millis();

  // Handle Serial Demo & Calibration Commands
  handleSerialCommands();

  // 1. MPU Acquisition & Stable EMA Filtering (every 50 ms / 20 Hz)
  if (currentMillis - timerMpuProc >= INTERVAL_MPU_PROC) {
    timerMpuProc = currentMillis;
    if (mpuAvailable && baseline.isCalibrated) {
      readMPU6500();
    }
  }

  // 2. SW-420 Vibration Window Accounting (every 1000 ms)
  if (currentMillis - lastVibrationWindowTime >= WINDOW_VIB_MS) {
    lastVibrationWindowTime = currentMillis;
    processSW420Window();
  }

  // 3. DHT11 Thermal Read (every 2000 ms)
  if (currentMillis - timerDhtRead >= INTERVAL_DHT_READ) {
    timerDhtRead = currentMillis;
    readDHT11();
  }

  // 4. Weighted Risk Fusion & State Machine (every 100 ms)
  if (currentMillis - timerRiskEval >= INTERVAL_RISK_EVAL) {
    timerRiskEval = currentMillis;
    if (baseline.isCalibrated) {
      computeRiskScores();
      computeConfidence();
      evaluateStateTransitions();
    }
  }

  // 5. Apply Actuator and Indicator Outputs
  applyStateOutputs(currentState);

  // 6. OLED Display Refresh (every 500 ms)
  if (oledInitialized && (currentMillis - timerOledUpdate >= INTERVAL_OLED_UPDATE)) {
    timerOledUpdate = currentMillis;
    updateOLED();
  }

  // 7. LoRa Telemetry Broadcast (every 1000 ms)
  if (currentMillis - timerLoraTx >= INTERVAL_LORA_TX) {
    timerLoraTx = currentMillis;
    sendLoRaTelemetry(false);
  }

  // 8. Clean Serial Diagnostics Output (every 1000 ms)
  if (currentMillis - timerSerialLog >= INTERVAL_SERIAL_LOG) {
    timerSerialLog = currentMillis;
    if (baseline.isCalibrated) {
      printSerialDiagnostics();
    }
  }
}

// =====================================================================================
// 10. MPU6500 RAW-I2C DRIVER & ACCURATE CALIBRATION
// =====================================================================================

bool writeRegister(uint8_t reg, uint8_t data) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(data);
  return (Wire.endTransmission() == 0);
}

uint8_t readRegister(uint8_t reg) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) {
    return 0xFF;
  }
  Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)1);
  if (Wire.available()) {
    return Wire.read();
  }
  return 0xFF;
}

void initMPU6500() {
  mpuWhoAmI = readRegister(MPU_WHO_AM_I);

  // Accept MPU6500 (0x70), MPU6050 (0x68), MPU9250 (0x71)
  if (mpuWhoAmI == 0x70 || mpuWhoAmI == 0x68 || mpuWhoAmI == 0x71) {
    // Wake up chip (clear SLEEP bit in PWR_MGMT_1)
    if (!writeRegister(MPU_PWR_MGMT_1, 0x00)) {
      mpuAvailable = false;
      return;
    }
    delay(20);

    // Set accelerometer range to ±2g (ACCEL_CONFIG = 0x00)
    writeRegister(MPU_ACCEL_CONFIG, 0x00);

    // Set gyroscope range to ±250 dps (GYRO_CONFIG = 0x00)
    writeRegister(MPU_GYRO_CONFIG, 0x00);

    mpuAvailable = true;
    mpuReadErrors = 0;
  } else {
    mpuAvailable = false;
  }
}

void calibrateMPU() {
  Serial.println(F("\n========================================"));
  Serial.println(F("MPU6500 CALIBRATION STARTED"));
  Serial.println(F("Keep sensor still"));
  Serial.println(F("========================================"));

  if (oledInitialized) {
    oled.clearDisplay();
    oled.setCursor(0, 15);
    oled.println(F("MPU CALIBRATION"));
    oled.setCursor(0, 30);
    oled.println(F("Keep sensor still..."));
    oled.display();
  }

  // Wait for mechanical vibrations to settle
  delay(600);

  const int SAMPLES_NEEDED = 100;
  float sumMag = 0.0f;
  float sumRoll = 0.0f;
  float sumPitch = 0.0f;
  int validSamples = 0;
  uint32_t calibStart = millis();

  while (validSamples < SAMPLES_NEEDED && (millis() - calibStart < 6000)) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(MPU_ACCEL_XOUT_H);
    if (Wire.endTransmission(false) == 0) {
      if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14) == 14) {
        int16_t rawAX = (Wire.read() << 8) | Wire.read();
        int16_t rawAY = (Wire.read() << 8) | Wire.read();
        int16_t rawAZ = (Wire.read() << 8) | Wire.read();
        Wire.read(); Wire.read(); // Skip temp
        Wire.read(); Wire.read(); // Skip gyro X
        Wire.read(); Wire.read(); // Skip gyro Y
        Wire.read(); Wire.read(); // Skip gyro Z

        float ax = (float)rawAX / ACCEL_SCALE_FACTOR;
        float ay = (float)rawAY / ACCEL_SCALE_FACTOR;
        float az = (float)rawAZ / ACCEL_SCALE_FACTOR;

        float mag = sqrt(ax * ax + ay * ay + az * az);
        float r = atan2(ay, az) * 180.0f / (float)M_PI;
        float p = atan2(-ax, sqrt(ay * ay + az * az)) * 180.0f / (float)M_PI;

        sumMag += mag;
        sumRoll += r;
        sumPitch += p;
        validSamples++;
      }
    }
    delay(10);
  }

  if (validSamples >= 80) {
    baseline.baselineAccelerationMagnitude = sumMag / (float)validSamples;
    baseline.baselineRoll = sumRoll / (float)validSamples;
    baseline.baselinePitch = sumPitch / (float)validSamples;
    baseline.isCalibrated = true;

    // Reset all filtered values to the calibrated baseline
    filteredRoll = baseline.baselineRoll;
    filteredPitch = baseline.baselinePitch;
    filteredAccelerationMagnitude = baseline.baselineAccelerationMagnitude;
    tiltChange = 0.0f;
    accelerationDeviation = 0.0f;
    filteredRiskScore = 0.0f;

    Serial.print(F("Baseline acceleration magnitude: "));
    Serial.print(baseline.baselineAccelerationMagnitude, 4);
    Serial.println(F(" g"));
    Serial.print(F("Baseline roll                  : "));
    Serial.print(baseline.baselineRoll, 2);
    Serial.println(F(" deg"));
    Serial.print(F("Baseline pitch                 : "));
    Serial.print(baseline.baselinePitch, 2);
    Serial.println(F(" deg"));
    Serial.println(F("Calibration successful"));
    Serial.println(F("========================================\n"));

    if (oledInitialized) {
      oled.clearDisplay();
      oled.setCursor(0, 15);
      oled.println(F("CALIBRATION SUCCESS"));
      oled.setCursor(0, 30);
      oled.print(F("Base: "));
      oled.print(baseline.baselineAccelerationMagnitude, 2);
      oled.println(F("g"));
      oled.display();
      delay(400);
    }
  } else {
    Serial.println(F("Calibration failed! (Sensor read error)"));
    baseline.baselineAccelerationMagnitude = 1.0f;
    baseline.baselineRoll = 0.0f;
    baseline.baselinePitch = 0.0f;
    baseline.isCalibrated = true;
  }
}

void readMPU6500() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(MPU_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) {
    mpuReadErrors++;
    if (mpuReadErrors > 15) mpuAvailable = false;
    return;
  }

  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14) != 14) {
    mpuReadErrors++;
    if (mpuReadErrors > 15) mpuAvailable = false;
    return;
  }

  int16_t rawAX = (Wire.read() << 8) | Wire.read();
  int16_t rawAY = (Wire.read() << 8) | Wire.read();
  int16_t rawAZ = (Wire.read() << 8) | Wire.read();
  int16_t rawT  = (Wire.read() << 8) | Wire.read();
  (void)rawT;
  int16_t rawGX = (Wire.read() << 8) | Wire.read();
  int16_t rawGY = (Wire.read() << 8) | Wire.read();
  int16_t rawGZ = (Wire.read() << 8) | Wire.read();

  mpuAvailable = true;
  if (mpuReadErrors > 0) mpuReadErrors--;

  // Engineering unit conversion
  mpuData.accelX = (float)rawAX / ACCEL_SCALE_FACTOR;
  mpuData.accelY = (float)rawAY / ACCEL_SCALE_FACTOR;
  mpuData.accelZ = (float)rawAZ / ACCEL_SCALE_FACTOR;

  // Instantaneous acceleration magnitude
  mpuData.accelerationMagnitude = sqrt(
    mpuData.accelX * mpuData.accelX +
    mpuData.accelY * mpuData.accelY +
    mpuData.accelZ * mpuData.accelZ
  );

  // Roll and pitch estimation
  mpuData.roll = atan2(mpuData.accelY, mpuData.accelZ) * 180.0f / (float)M_PI;
  mpuData.pitch = atan2(
    -mpuData.accelX,
    sqrt(mpuData.accelY * mpuData.accelY + mpuData.accelZ * mpuData.accelZ)
  ) * 180.0f / (float)M_PI;

  // Stable EMA Filtering with EMA_ALPHA 0.20
  filteredRoll = (EMA_ALPHA * mpuData.roll) + ((1.0f - EMA_ALPHA) * filteredRoll);
  filteredPitch = (EMA_ALPHA * mpuData.pitch) + ((1.0f - EMA_ALPHA) * filteredPitch);
  filteredAccelerationMagnitude = (EMA_ALPHA * mpuData.accelerationMagnitude) +
                                  ((1.0f - EMA_ALPHA) * filteredAccelerationMagnitude);

  // Tilt change relative to calibrated baseline
  float rollChange = fabs(filteredRoll - baseline.baselineRoll);
  float pitchChange = fabs(filteredPitch - baseline.baselinePitch);
  tiltChange = max(rollChange, pitchChange);

  // Acceleration deviation relative to calibrated baseline
  accelerationDeviation = fabs(filteredAccelerationMagnitude - baseline.baselineAccelerationMagnitude);
}

// =====================================================================================
// 11. SW-420 VIBRATION & DHT11 SENSING
// =====================================================================================

void processSW420Window() {
  noInterrupts();
  vibrationEvents = isrPulseCounter;
  isrPulseCounter = 0;
  interrupts();
}

void readDHT11() {
  float t = dht.readTemperature();
  float h = dht.readHumidity();

  if (isnan(t) || isnan(h)) {
    dhtValid = false;
    dhtReadErrors++;
  } else {
    temperatureC = t;
    humidityPercent = h;
    dhtValid = true;
  }
}

// =====================================================================================
// 12. WEIGHTED SENSOR FUSION & CONFIDENCE CALCULATION
// =====================================================================================

void computeRiskScores() {
  // 1. Parameter Normalization
  tiltRisk = constrain(tiltChange / NORM_TILT_MAX_DEG, 0.0f, 1.0f);
  accelRisk = constrain(accelerationDeviation / NORM_ACCEL_MAX_G, 0.0f, 1.0f);
  vibRisk = constrain((float)vibrationEvents / NORM_VIB_MAX_COUNT, 0.0f, 1.0f);

  if (temperatureC <= NORM_TEMP_MIN_C) {
    tempRisk = 0.0f;
  } else if (temperatureC >= NORM_TEMP_MAX_C) {
    tempRisk = 1.0f;
  } else {
    tempRisk = (temperatureC - NORM_TEMP_MIN_C) / (NORM_TEMP_MAX_C - NORM_TEMP_MIN_C);
  }

  // 2. Dynamic Weight Renormalization
  float activeWeight = 0.0f;
  float weightedSum = 0.0f;

  if (mpuAvailable) {
    weightedSum += (tiltRisk * WEIGHT_TILT) + (accelRisk * WEIGHT_ACCEL);
    activeWeight += (WEIGHT_TILT + WEIGHT_ACCEL);
  }

  // SW-420 is digital and always counted
  weightedSum += (vibRisk * WEIGHT_VIB);
  activeWeight += WEIGHT_VIB;

  if (dhtValid) {
    weightedSum += (tempRisk * WEIGHT_TEMP);
    activeWeight += WEIGHT_TEMP;
  }

  // Raw weighted risk score (0 to 100)
  if (activeWeight > 0.0f) {
    rawRiskScore = (weightedSum / activeWeight) * 100.0f;
  } else {
    rawRiskScore = 0.0f;
  }
  rawRiskScore = constrain(rawRiskScore, 0.0f, 100.0f);

  // 3. Final Risk Score EMA Smoothing
  filteredRiskScore = (EMA_ALPHA * rawRiskScore) + ((1.0f - EMA_ALPHA) * filteredRiskScore);
  filteredRiskScore = constrain(filteredRiskScore, 0.0f, 100.0f);
}

void computeConfidence() {
  float conf = 100.0f;

  if (!mpuAvailable) conf -= 40.0f;
  if (!dhtValid) conf -= 20.0f;
  if (mpuReadErrors > 0) conf -= 15.0f;
  if (dhtReadErrors > 2) conf -= 10.0f;

  // Disagreement check: High tilt reported with zero acceleration deviation and zero vibration
  if (tiltChange > 10.0f && accelerationDeviation < 0.02f && vibrationEvents == 0) {
    conf -= 10.0f;
  }

  confidenceScore = constrain(conf, 10.0f, 99.0f);
}

// =====================================================================================
// 13. STAGED SEVERITY HYSTERESIS & STATE TRANSITIONS
// =====================================================================================

SeverityLevel calculateTargetSeverity(float score, SeverityLevel current) {
  switch (current) {
    case NORMAL:
      if (score >= SCORE_CRITICAL_THRESH) return CRITICAL;
      if (score >= SCORE_WARNING_THRESH)  return WARNING;
      if (score >= SCORE_WATCH_THRESH)    return WATCH;
      return NORMAL;

    case WATCH:
      if (score >= SCORE_CRITICAL_THRESH) return CRITICAL;
      if (score >= SCORE_WARNING_THRESH)  return WARNING;
      // Recovery to NORMAL only below 20 (25 - 5)
      if (score < (SCORE_WATCH_THRESH - HYSTERESIS_MARGIN)) return NORMAL;
      return WATCH;

    case WARNING:
      if (score >= SCORE_CRITICAL_THRESH) return CRITICAL;
      // Recovery to WATCH only below 35 (40 - 5)
      if (score < (SCORE_WARNING_THRESH - HYSTERESIS_MARGIN)) {
        if (score < (SCORE_WATCH_THRESH - HYSTERESIS_MARGIN)) return NORMAL;
        return WATCH;
      }
      return WARNING;

    case CRITICAL:
      return CRITICAL;
  }
  return NORMAL;
}

void evaluateStateTransitions() {
  // Manual Serial Demo Overrides
  if (currentMode != MODE_AUTOMATIC) {
    if (currentMode == MODE_DEMO_NORMAL)   currentState = NORMAL;
    if (currentMode == MODE_DEMO_WATCH)    currentState = WATCH;
    if (currentMode == MODE_DEMO_WARNING)  currentState = WARNING;
    if (currentMode == MODE_DEMO_CRITICAL) {
      criticalLatched = true;
      currentState = CRITICAL;
    }
    return;
  }

  // Critical state latched until manual reset command 'R'
  if (criticalLatched) {
    currentState = CRITICAL;
    return;
  }

  uint32_t now = millis();

  // Multi-Hazard Catastrophic Emergency Override
  bool emergencyOverride = false;
  if (vibrationEvents >= 30 && tiltChange >= 12.0f) emergencyOverride = true;
  if (accelerationDeviation >= 0.70f && tiltChange >= 12.0f) emergencyOverride = true;
  if (tiltChange >= 25.0f) emergencyOverride = true;
  if (dhtValid && temperatureC >= 70.0f) emergencyOverride = true;

  SeverityLevel targetLevel;
  if (emergencyOverride) {
    targetLevel = CRITICAL;
  } else {
    targetLevel = calculateTargetSeverity(filteredRiskScore, currentState);
  }

  // Minimum state hold duration
  if (now - lastStateChangeTime < MIN_STATE_HOLD_MS) {
    return;
  }

  // Candidate confirmation logic
  if (targetLevel != candidateState) {
    candidateState = targetLevel;
    candidateStateSince = now;
    return;
  }

  uint32_t timeInCandidate = now - candidateStateSince;

  // NORMAL -> WATCH: 500 ms
  if (candidateState == WATCH && currentState == NORMAL) {
    if (timeInCandidate >= WATCH_CONFIRMATION_MS) {
      currentState = WATCH;
      lastStateChangeTime = now;
      sendLoRaTelemetry(true);
    }
  }
  // WATCH -> WARNING: 700 ms
  else if (candidateState == WARNING && currentState != WARNING && currentState != CRITICAL) {
    if (timeInCandidate >= WARNING_CONFIRMATION_MS) {
      currentState = WARNING;
      lastStateChangeTime = now;
      sendLoRaTelemetry(true);
    }
  }
  // WARNING -> CRITICAL: 700 ms
  else if (candidateState == CRITICAL && currentState != CRITICAL) {
    if (timeInCandidate >= CRITICAL_CONFIRMATION_MS) {
      criticalLatched = true;
      currentState = CRITICAL;
      lastStateChangeTime = now;
      sendLoRaTelemetry(true);
    }
  }
  // WARNING -> WATCH Recovery: 700 ms (Score < 35)
  else if (candidateState == WATCH && currentState == WARNING) {
    if (timeInCandidate >= WARNING_CONFIRMATION_MS) {
      currentState = WATCH;
      lastStateChangeTime = now;
      sendLoRaTelemetry(true);
    }
  }
  // WATCH -> NORMAL Recovery: 1500 ms (Score < 20)
  else if (candidateState == NORMAL && (currentState == WATCH || currentState == WARNING)) {
    if (timeInCandidate >= NORMAL_RECOVERY_MS) {
      currentState = NORMAL;
      lastStateChangeTime = now;
      sendLoRaTelemetry(true);
    }
  }
}

// =====================================================================================
// 14. OUTPUT HARDWARE CONTROLLER
// =====================================================================================

void writeLED(int pin, bool on) {
  if (LED_ACTIVE_HIGH) {
    digitalWrite(pin, on ? HIGH : LOW);
  } else {
    digitalWrite(pin, on ? LOW : HIGH);
  }
}

void fanOn() {
  if (MOTOR_DIR_INVERT) {
    digitalWrite(MOTOR_IN1, LOW);
    digitalWrite(MOTOR_IN2, HIGH);
  } else {
    digitalWrite(MOTOR_IN1, HIGH);
    digitalWrite(MOTOR_IN2, LOW);
  }
}

void fanOff() {
  digitalWrite(MOTOR_IN1, LOW);
  digitalWrite(MOTOR_IN2, LOW);
}

void setFan(bool enable) {
  if (cachedFanState != enable) {
    cachedFanState = enable;
    if (enable) {
      fanOn();
    } else {
      fanOff();
    }
  }
}

void startupLEDTest() {
  writeLED(GREEN_LED, true);
  delay(500);
  writeLED(GREEN_LED, false);

  writeLED(YELLOW_LED, true);
  delay(500);
  writeLED(YELLOW_LED, false);

  writeLED(RED_LED, true);
  delay(500);
  writeLED(RED_LED, false);
}

void applyStateOutputs(SeverityLevel state) {
  uint32_t now = millis();

  switch (state) {
    case NORMAL:
      writeLED(GREEN_LED, true);
      writeLED(YELLOW_LED, false);
      writeLED(RED_LED, false);
      digitalWrite(BUZZER_PIN, LOW);
      setFan(true);
      break;

    case WATCH:
      // Green OFF, Yellow ON, Red OFF, Buzzer OFF, Fan ON
      writeLED(GREEN_LED, false);
      writeLED(YELLOW_LED, true);
      writeLED(RED_LED, false);
      digitalWrite(BUZZER_PIN, LOW);
      setFan(true);
      break;

    case WARNING:
      // Green OFF, Yellow ON, Red OFF, Buzzer intermittent, Fan ON
      writeLED(GREEN_LED, false);
      writeLED(YELLOW_LED, true);
      writeLED(RED_LED, false);
      setFan(true);

      if (buzzerPhase && (now - buzzerTimer >= 200)) {
        buzzerPhase = false;
        buzzerTimer = now;
        digitalWrite(BUZZER_PIN, LOW);
      } else if (!buzzerPhase && (now - buzzerTimer >= 800)) {
        buzzerPhase = true;
        buzzerTimer = now;
        digitalWrite(BUZZER_PIN, HIGH);
      }
      break;

    case CRITICAL:
      // Green OFF, Yellow OFF, Red ON, Continuous Buzzer, Fan OFF
      writeLED(GREEN_LED, false);
      writeLED(YELLOW_LED, false);
      writeLED(RED_LED, true);
      digitalWrite(BUZZER_PIN, HIGH);
      setFan(false);
      break;
  }
}

// =====================================================================================
// 15. OLED DASHBOARD
// =====================================================================================

void updateOLED() {
  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);

  // Line 0: Header & Mode
  oled.setTextSize(1);
  oled.setCursor(0, 0);
  oled.print(F("SENTINEL-X "));
  if (currentMode != MODE_AUTOMATIC) oled.print(F("[DEMO]"));
  else oled.print(F("[AUTO]"));

  // Line 1: State & Fan
  oled.setCursor(0, 10);
  oled.print(F("STATE: "));
  switch (currentState) {
    case NORMAL:   oled.print(F("NORMAL")); break;
    case WATCH:    oled.print(F("WATCH")); break;
    case WARNING:  oled.print(F("WARNING")); break;
    case CRITICAL: oled.print(F("CRITICAL")); break;
  }
  oled.setCursor(92, 10);
  oled.println(cachedFanState ? F("FAN:ON") : F("FAN:OFF"));

  // Line 2: Risk & Confidence
  oled.setCursor(0, 20);
  oled.print(F("RISK: "));
  oled.print((int)filteredRiskScore);
  oled.print(F("/100 CONF:"));
  oled.print((int)confidenceScore);
  oled.println(F("%"));

  if (currentState == CRITICAL) {
    oled.setCursor(0, 34);
    oled.println(F("!! FAN SHUTDOWN !!"));
    oled.setCursor(0, 46);
    oled.println(F("AUTONOMOUS INTERLOCK"));
    oled.setCursor(0, 56);
    oled.println(F("RESET REQ: SEND 'R'"));
  } else {
    // Line 3: Tilt
    oled.setCursor(0, 31);
    oled.print(F("TILT: "));
    oled.print(tiltChange, 1);
    oled.println(F(" deg"));

    // Line 4: Accel & Vib
    oled.setCursor(0, 42);
    oled.print(F("ACC: "));
    oled.print(accelerationDeviation, 2);
    oled.print(F("g  VIB: "));
    oled.println(vibrationEvents);

    // Line 5: Temp & Sensor Status
    oled.setCursor(0, 53);
    oled.print(F("T: "));
    if (dhtValid) oled.print(temperatureC, 1); else oled.print(F("--"));
    oled.print(F("C  MPU: "));
    oled.println(mpuAvailable ? F("OK") : F("ERR"));
  }

  oled.display();
}

// =====================================================================================
// 16. LORA TELEMETRY BROADCAST
// =====================================================================================

void sendLoRaTelemetry(bool forceImmediate) {
  if (!loraInitialized) return;

  packetSequence++;

  const char* stateStr = "NORMAL";
  if (currentState == WATCH)    stateStr = "WATCH";
  if (currentState == WARNING)  stateStr = "WARNING";
  if (currentState == CRITICAL) stateStr = "CRITICAL";

  char txBuffer[160];
  snprintf(txBuffer, sizeof(txBuffer),
    "%s,SEQ:%lu,STATE:%s,RISK:%.1f,CONF:%.1f,TILT:%.1f,ACC:%.2f,VIB:%lu,TEMP:%.1f,HUM:%d,FAN:%s,MPU:%s",
    DEVICE_NAME,
    (unsigned long)packetSequence,
    stateStr,
    filteredRiskScore,
    confidenceScore,
    tiltChange,
    accelerationDeviation,
    (unsigned long)vibrationEvents,
    temperatureC,
    (int)humidityPercent,
    cachedFanState ? "ON" : "OFF",
    mpuAvailable ? "OK" : "ERROR"
  );

  LoRa.beginPacket();
  LoRa.print(txBuffer);
  LoRa.endPacket();
}

// =====================================================================================
// 17. SERIAL DIAGNOSTICS & SIMULATION COMMANDS
// =====================================================================================

void printSerialDiagnostics() {
  const char* stateStr = "NORMAL";
  if (currentState == WATCH)    stateStr = "WATCH";
  if (currentState == WARNING)  stateStr = "WARNING";
  if (currentState == CRITICAL) stateStr = "CRITICAL";

  Serial.println(F("\n----------------------------------------"));
  Serial.print(F("TEMP: "));
  if (dhtValid) Serial.print(temperatureC, 1); else Serial.print(F("--"));
  Serial.println(F(" C"));

  Serial.print(F("VIBRATION: "));
  Serial.print(vibrationEvents);
  Serial.println(F(" events/s"));

  Serial.print(F("TILT CHANGE: "));
  Serial.print(tiltChange, 1);
  Serial.println(F(" deg"));

  Serial.print(F("ACCEL DEV: "));
  Serial.print(accelerationDeviation, 2);
  Serial.println(F(" g"));

  Serial.print(F("TILT RISK: "));
  Serial.println(tiltRisk, 2);

  Serial.print(F("ACCEL RISK: "));
  Serial.println(accelRisk, 2);

  Serial.print(F("VIB RISK: "));
  Serial.println(vibRisk, 2);

  Serial.print(F("TEMP RISK: "));
  Serial.println(tempRisk, 2);

  Serial.print(F("RAW RISK: "));
  Serial.println(rawRiskScore, 2);

  Serial.print(F("FILTERED RISK: "));
  Serial.println(filteredRiskScore, 2);

  Serial.print(F("CONFIDENCE: "));
  Serial.print(confidenceScore, 1);
  Serial.println(F(" %"));

  Serial.print(F("STATE: "));
  Serial.println(stateStr);
  Serial.println(F("----------------------------------------"));
}

void handleSerialCommands() {
  if (Serial.available() > 0) {
    char cmd = Serial.read();
    while (Serial.available() > 0 && (Serial.peek() == '\r' || Serial.peek() == '\n')) {
      Serial.read();
    }

    switch (cmd) {
      case 'N':
      case 'n':
        currentMode = MODE_DEMO_NORMAL;
        criticalLatched = false;
        currentState = NORMAL;
        candidateState = NORMAL;
        candidateStateSince = millis();
        applyStateOutputs(currentState);
        Serial.println(F("[COMMAND] Forced DEMO NORMAL state."));
        break;

      case 'W':
      case 'w':
        currentMode = MODE_DEMO_WATCH;
        criticalLatched = false;
        currentState = WATCH;
        candidateState = WATCH;
        candidateStateSince = millis();
        applyStateOutputs(currentState);
        Serial.println(F("[COMMAND] Forced DEMO WATCH state. Yellow LED ON."));
        break;

      case 'Y':
      case 'y':
        currentMode = MODE_DEMO_WARNING;
        criticalLatched = false;
        currentState = WARNING;
        candidateState = WARNING;
        candidateStateSince = millis();
        applyStateOutputs(currentState);
        Serial.println(F("[COMMAND] Forced DEMO WARNING state. Yellow LED ON, Intermittent Buzzer."));
        break;

      case 'C':
      case 'c':
        currentMode = MODE_DEMO_CRITICAL;
        criticalLatched = true;
        currentState = CRITICAL;
        candidateState = CRITICAL;
        candidateStateSince = millis();
        applyStateOutputs(currentState);
        sendLoRaTelemetry(true);
        Serial.println(F("[COMMAND] Forced DEMO CRITICAL state. Red LED ON, Fan OFF."));
        break;

      case 'A':
      case 'a':
        currentMode = MODE_AUTOMATIC;
        Serial.println(F("[COMMAND] Returned to AUTOMATIC sensor mode."));
        break;

      case 'R':
      case 'r':
        if (filteredRiskScore >= SCORE_CRITICAL_THRESH) {
          Serial.println(F("[SAFETY LOCK] Cannot reset! Risk remains CRITICAL."));
        } else {
          criticalLatched = false;
          currentMode = MODE_AUTOMATIC;
          currentState = NORMAL;
          candidateState = NORMAL;
          candidateStateSince = millis();
          applyStateOutputs(currentState);
          Serial.println(F("[COMMAND] Critical latch reset. Machine safe. Fan resumed."));
        }
        break;

      case 'B':
      case 'b':
        Serial.println(F("[COMMAND] Recalibrating MPU baseline..."));
        calibrateMPU();
        break;

      default:
        break;
    }
  }
}
