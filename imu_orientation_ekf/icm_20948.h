// The ICM-20948 sensor (accelerometer, gyroscope, magnetometer) on I2C.
#ifndef ICM_20948_H
#define ICM_20948_H

#include <Arduino.h>

// Wiring: VCC - 3V3, GND - GND, and
const int SDA_PIN = 21;
const int SCL_PIN = 22;
const int NCS_PIN = 5;       // held HIGH: the sensor talks I2C, not SPI
const int AD0_PIN = 4;       // held HIGH: I2C address 0x69

// Starts the sensor: +-4 g, +-500 deg/s, 100 readings a second, and the same
// 23.9 Hz low-pass filter on accelerometer and gyroscope.
// false if the sensor does not answer; it can be called again.
bool startSensor();

// One reading as the sensor gives it (x, y, z):
// accelerometer in m/s^2, gyroscope in rad/s, magnetometer in uT.
void readSensor(double accel[3], double gyro[3], double mag[3]);

#endif
