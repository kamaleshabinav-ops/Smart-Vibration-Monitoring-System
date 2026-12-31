#include <Wire.h>
#include <math.h>

// ---------------- Pin assignments (do not change) ----------------
const uint8_t PIN_ENA = 9;   // PWM speed2
const uint8_t PIN_IN1 = 8;   // direction
const uint8_t PIN_IN2 = 7;   // direction

// ---------------- MPU6050 registers ----------------
const uint8_t MPU_ADDR         = 0x68;
const uint8_t REG_WHO_AM_I     = 0x75;
const uint8_t REG_PWR_MGMT_1   = 0x6B;
const uint8_t REG_ACCEL_CONFIG = 0x1C;
const uint8_t REG_ACCEL_XOUT_H = 0x3B;

// ---------------- Measurement settings ----------------
const uint16_t NUM_SAMPLES = 256;
const float    LSB_PER_G   = 16384.0f;      // +/-2 g range

// The MPU6050 accelerometer updates at 1 kHz (default settings).
// Reading faster only returns repeated values, so samples are paced
// to 1000 us. Set to 0 for free-running (fastest possible) sampling.
const uint32_t SAMPLE_INTERVAL_US = 1000;

// Pause between automatic measurements (non-blocking, uses millis()).
const uint32_t MEASURE_PERIOD_MS = 1000;

// ---------------- Motor PWM settings ----------------
// Level 1 = PWM_MIN, level 9 = PWM_MAX, linear in between.
// Raise PWM_MIN if your motor does not start at level 1.
const uint8_t PWM_MIN = 7;
const uint8_t PWM_MAX = 100;

// ---------------- Global state ----------------
uint8_t  motorLevel   = 0;
uint8_t  motorPwm     = 0;
uint16_t readingCount = 0;
uint32_t lastMeasureMs = 0;

// =====================================================================
//                         I2C helper functions
// =====================================================================

// Write one byte to an MPU6050 register. Returns Wire error code (0 = OK).
uint8_t writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission();
}

// Read one byte from an MPU6050 register. Returns true on success.
bool readRegister(uint8_t reg, uint8_t &value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;   // repeated start
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)1, (uint8_t)true) != 1) return false;
  value = Wire.read();
  return true;
}

// Read raw accelerometer X, Y, Z (6 bytes starting at 0x3B).
// Returns true on success, false on any I2C error.
bool readAccelRaw(int16_t &x, int16_t &y, int16_t &z) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(REG_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)6, (uint8_t)true) != 6) return false;

  uint8_t xh = Wire.read(), xl = Wire.read();
  uint8_t yh = Wire.read(), yl = Wire.read();
  uint8_t zh = Wire.read(), zl = Wire.read();

  x = (int16_t)((xh << 8) | xl);
  y = (int16_t)((yh << 8) | yl);
  z = (int16_t)((zh << 8) | zl);
  return true;
}

// =====================================================================
//                         MPU6050 initialisation
// =====================================================================
bool initMPU6050() {
  uint8_t who = 0;
  if (!readRegister(REG_WHO_AM_I, who)) {
    Serial.println(F("ERROR: no I2C response from MPU6050 (check wiring)."));
    return false;
  }

  Serial.print(F("WHO_AM_I = 0x"));
  Serial.println(who, HEX);

  if (who == 0x68) {
    Serial.println(F("MPU6050 detected."));
  } else if (who == 0x70 || who == 0x71 || who == 0x72) {
    Serial.println(F("WARNING: compatible clone chip (MPU6500 family). Continuing."));
  } else {
    Serial.println(F("ERROR: unexpected WHO_AM_I value."));
    return false;
  }

  // Wake up: clear SLEEP bit, use internal oscillator.
  if (writeRegister(REG_PWR_MGMT_1, 0x00) != 0) {
    Serial.println(F("ERROR: could not wake MPU6050."));
    return false;
  }
  delay(100);   // let the sensor settle (setup only)

  // Accelerometer range +/-2 g (AFS_SEL = 0).
  if (writeRegister(REG_ACCEL_CONFIG, 0x00) != 0) {
    Serial.println(F("ERROR: could not set +/-2g range."));
    return false;
  }
  return true;
}

// =====================================================================
//                              Motor control
// =====================================================================
void setMotorLevel(uint8_t level) {
  motorLevel = level;

  if (level == 0) {
    motorPwm = 0;
    digitalWrite(PIN_IN1, LOW);
    digitalWrite(PIN_IN2, LOW);
    analogWrite(PIN_ENA, 0);
  } else {
    motorPwm = PWM_MIN + (uint16_t)(level - 1) * (PWM_MAX - PWM_MIN) / 8;
    digitalWrite(PIN_IN1, HIGH);   // fixed direction
    digitalWrite(PIN_IN2, LOW);
    analogWrite(PIN_ENA, motorPwm);
  }

  Serial.print(F(">> Motor level set to "));
  Serial.print(motorLevel);
  Serial.print(F(" (PWM "));
  Serial.print(motorPwm);
  Serial.println(F(")"));
}

// Read any digits waiting in the Serial buffer; the last digit wins.
void handleSerialCommands() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c >= '0' && c <= '9') {
      setMotorLevel((uint8_t)(c - '0'));
    }
    // other characters (newline, etc.) are ignored
  }
}

// =====================================================================
//                  Measurement, RMS calculation and printing
// =====================================================================
bool takeMeasurement() {
  int16_t raw[3];            // latest sample X, Y, Z
  int16_t ref[3];            // first sample = reference
  int16_t mn[3], mx[3];      // min / max raw per axis
  int32_t sumD[3];           // sum of delta
  float   sumD2[3];          // sum of delta^2
  uint8_t a;

  for (a = 0; a < 3; a++) {
    sumD[a]  = 0;
    sumD2[a] = 0.0f;
  }

  uint32_t tStart = micros();
  uint32_t tNext  = tStart;

  for (uint16_t i = 0; i < NUM_SAMPLES; i++) {

    if (SAMPLE_INTERVAL_US > 0) {
      while ((int32_t)(micros() - tNext) < 0) { }   // pace to sensor rate
      tNext += SAMPLE_INTERVAL_US;
    }

    if (!readAccelRaw(raw[0], raw[1], raw[2])) {
      Serial.println(F("ERROR: I2C read failed, measurement discarded."));
      return false;
    }

    for (a = 0; a < 3; a++) {
      if (i == 0) {                 // first reading = reference
        ref[a] = raw[a];
        mn[a]  = raw[a];
        mx[a]  = raw[a];
      }
      if (raw[a] < mn[a]) mn[a] = raw[a];
      if (raw[a] > mx[a]) mx[a] = raw[a];

      int32_t d = (int32_t)raw[a] - (int32_t)ref[a];   // reference-subtracted
      sumD[a]  += d;
      sumD2[a] += (float)d * (float)d;
    }
  }

  uint32_t elapsedUs = micros() - tStart;

  // ---- Variance and RMS (reference-subtracted) ----
  float var[3];
  float rmsG[3];
  for (a = 0; a < 3; a++) {
    float meanD  = (float)sumD[a]  / (float)NUM_SAMPLES;   // mean(delta)
    float meanD2 = sumD2[a]        / (float)NUM_SAMPLES;   // mean(delta^2)
    var[a] = meanD2 - meanD * meanD;                       // variance
    if (var[a] < 0.0f) var[a] = 0.0f;                      // rounding guard
    rmsG[a] = sqrt(var[a]) / LSB_PER_G;                    // counts -> g
  }
  float rmsTotalG = sqrt(var[0] + var[1] + var[2]) / LSB_PER_G;

  float fs = (elapsedUs > 0) ? ((float)NUM_SAMPLES * 1000000.0f / (float)elapsedUs) : 0.0f;

  readingCount++;

  // ---- Print results ----
  Serial.println();
  Serial.print(F("===== Reading "));
  Serial.print(readingCount);
  Serial.println(F(" ====="));

  Serial.print(F("Motor: "));
  Serial.print(motorLevel == 0 ? F("OFF") : F("ON"));
  Serial.print(F(" | Speed level: "));
  Serial.print(motorLevel);
  Serial.print(F(" | PWM: "));
  Serial.println(motorPwm);

  Serial.print(F("Raw (last sample)  X: "));
  Serial.print(raw[0]);
  Serial.print(F("  Y: "));
  Serial.print(raw[1]);
  Serial.print(F("  Z: "));
  Serial.println(raw[2]);

  Serial.print(F("Accel (g)          X: "));
  Serial.print(raw[0] / LSB_PER_G, 4);
  Serial.print(F("  Y: "));
  Serial.print(raw[1] / LSB_PER_G, 4);
  Serial.print(F("  Z: "));
  Serial.println(raw[2] / LSB_PER_G, 4);

  const char axisName[3] = {'X', 'Y', 'Z'};
  for (a = 0; a < 3; a++) {
    Serial.print(F("Raw min/max "));
    Serial.print(axisName[a]);
    Serial.print(F(": "));
    Serial.print(mn[a]);
    Serial.print(F(" / "));
    Serial.println(mx[a]);
  }

  Serial.print(F("RMS X (g): "));
  Serial.println(rmsG[0], 5);
  Serial.print(F("RMS Y (g): "));
  Serial.println(rmsG[1], 5);
  Serial.print(F("RMS Z (g): "));
  Serial.println(rmsG[2], 5);
  Serial.print(F("Total RMS (g): "));
  Serial.println(rmsTotalG, 5);

  Serial.print(F("Samples: "));
  Serial.println(NUM_SAMPLES);
  Serial.print(F("Measurement time (us): "));
  Serial.println(elapsedUs);
  Serial.print(F("Sampling frequency (Hz): "));
  Serial.println(fs, 1);

  return true;
}

// =====================================================================
//                             setup / loop
// =====================================================================
void setup() {
  Serial.begin(115200);

  pinMode(PIN_ENA, OUTPUT);
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  digitalWrite(PIN_IN1, LOW);
  digitalWrite(PIN_IN2, LOW);
  analogWrite(PIN_ENA, 0);          // motor OFF at start

  Wire.begin();
  Wire.setClock(400000UL);          // 400 kHz fast-mode I2C

  Serial.println();
  Serial.println(F("Smart Vibration Isolation System"));

  while (!initMPU6050()) {
    Serial.println(F("Retrying in 2 s..."));
    delay(2000);
  }

  Serial.println(F("Send 0-9 to set motor speed (0 = OFF, 1 = min, 5 = medium, 9 = max)."));
  lastMeasureMs = millis();
}

void loop() {
  handleSerialCommands();

  if (millis() - lastMeasureMs >= MEASURE_PERIOD_MS) {
    lastMeasureMs = millis();
    takeMeasurement();
  }
}