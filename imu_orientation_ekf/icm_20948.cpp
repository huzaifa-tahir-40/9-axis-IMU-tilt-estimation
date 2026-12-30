#include "icm_20948.h"

#include <Wire.h>
#include <Adafruit_ICM20948.h>

static const uint8_t ICM_ADDRESS = 0x69;
static Adafruit_ICM20948 icm;

static void writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(ICM_ADDRESS);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

static uint8_t readRegister(uint8_t reg) {
  Wire.beginTransmission(ICM_ADDRESS);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(ICM_ADDRESS, (uint8_t)1);
  return Wire.read();
}

// The gyroscope's low-pass filter, written to the chip directly: the library's own
// enableGyrolDLPF() (Adafruit ICM20X 2.0.7) writes to the wrong register.
// Register GYRO_CONFIG_1 in bank 2: bits 5:3 cutoff, bits 2:1 range, bit 0 filter on.
static void setGyroFilter(uint8_t cutoff) {
  writeRegister(ICM20X_B0_REG_BANK_SEL, 2 << 4);
  uint8_t value = readRegister(ICM20X_B2_GYRO_CONFIG_1);
  writeRegister(ICM20X_B2_GYRO_CONFIG_1, (value & 0b11000110) | (cutoff << 3) | 1);
  writeRegister(ICM20X_B0_REG_BANK_SEL, 0);            // back to bank 0, which the library expects
}

bool startSensor() {
  pinMode(NCS_PIN, OUTPUT);  digitalWrite(NCS_PIN, HIGH);
  pinMode(AD0_PIN, OUTPUT);  digitalWrite(AD0_PIN, HIGH);
  Wire.begin(SDA_PIN, SCL_PIN);
  if (!icm.begin_I2C(ICM_ADDRESS, &Wire)) return false;

  // The same low-pass filter on both sensors, so that both are delayed equally.
  // The noise values of the filter (in the .ino) were measured with it.
  icm.enableAccelDLPF(true, ICM20X_ACCEL_FREQ_23_9_HZ);
  setGyroFilter(ICM20X_GYRO_FREQ_23_9_HZ);
  icm.setAccelRateDivisor(10);                         // 1125/(1+10) = 102 readings per second
  icm.setGyroRateDivisor(10);                          // 1100/(1+10) = 100 readings per second
  icm.setAccelRange(ICM20948_ACCEL_RANGE_4_G);
  icm.setGyroRange(ICM20948_GYRO_RANGE_500_DPS);
  return true;
}

void readSensor(double accel[3], double gyro[3], double mag[3]) {
  sensors_event_t a, g, temperature, m;
  icm.getEvent(&a, &g, &temperature, &m);
  accel[0] = a.acceleration.x;  accel[1] = a.acceleration.y;  accel[2] = a.acceleration.z;
  gyro[0]  = g.gyro.x;          gyro[1]  = g.gyro.y;          gyro[2]  = g.gyro.z;
  // Inside the chip the magnetometer's Y and Z axes point the other way.
  mag[0]   = m.magnetic.x;      mag[1]   = -m.magnetic.y;     mag[2]   = -m.magnetic.z;
}
