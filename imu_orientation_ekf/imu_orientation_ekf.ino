/*
  IMU orientation with an EKF on an ESP32
  ---------------------------------------
  Reads an ICM-20948 (accelerometer, gyroscope, magnetometer) 100 times a second,
  estimates the orientation of the sensor with an extended Kalman filter, and
  publishes the rotation matrix on the MQTT topic  imu/orientation :

      {"t":12.340,"R":[r11,r12,r13,r21,r22,r23,r31,r32,r33]}

  t is the time since the board started, in seconds. R turns a vector given in the
  sensor's axes into room axes (x magnetic north, y west, z up): its columns are
  the sensor's X, Y and Z axes as seen from the room.

  Board:     ESP32 Dev Module
  Libraries: "BasicLinearAlgebra", "Adafruit ICM20X" and "PubSubClient"

  icm_20948.h   the sensor          (wiring is in there)
  mqtt_link.h   Wi-Fi and MQTT      (Wi-Fi name, password and broker are in there)
  this file     calibration and the filter
*/
#include <BasicLinearAlgebra.h>
#include "icm_20948.h"
#include "mqtt_link.h"

using namespace BLA;
typedef Matrix<3, 1, double> Vec3;
typedef Matrix<3, 3, double> Mat3;
typedef Matrix<6, 1, double> Vec6;
typedef Matrix<6, 6, double> Mat6;

const char* TOPIC         = "imu/orientation";
const int   RATE_HZ       = 100;           // readings and filter steps per second
const int   PUBLISH_EVERY = 2;             // every 2nd estimate is published: 50 per second

// ===== 1. Calibration: measured for one board at one place ======================
//   accelerometer = reading - ACCEL_OFFSET
//   gyroscope     = reading - GYRO_OFFSET
//   magnetometer  = MAG_A (reading - MAG_B)        from MATLAB: [A, b, M] = magcal(readings)
const Vec3   ACCEL_OFFSET = {0.335, 0.058, 0.185};            // m/s^2
const double GRAVITY      = 9.798;                            // m/s^2: length of the corrected reading at rest
const Vec3   GYRO_OFFSET  = {0.0426, 0.0010, -0.0031};        // rad/s: the reading at rest
const Mat3   MAG_A        = { 0.9926,  0.0260, -0.1110,
                              0.0260,  1.0350, -0.0517,
                             -0.1110, -0.0517,  0.9888};
const Vec3   MAG_B        = {-1.6395, -20.5116, -30.8807};    // uT

// Noise: the variances measured over 10 minutes at rest, times a safety factor
// (in use the sensors are worse than at rest on a table).
const Mat3 SIGMA_A = {5 * 1.40e-4, 0, 0,   0, 5 * 1.55e-4, 0,   0, 0, 5 * 1.58e-4};   // accelerometer, (m/s^2)^2
const Mat3 SIGMA_W = {3 * 1.02e-6, 0, 0,   0, 3 * 1.17e-6, 0,   0, 0, 3 * 0.94e-6};   // gyroscope, (rad/s)^2
const Mat3 SIGMA_M = {5 * 0.563,   0, 0,   0, 5 * 0.535,   0,   0, 0, 5 * 0.490};     // magnetometer, uT^2
const double START_ANGLE = 5.0 * PI / 180.0;       // rad: how far off the first orientation may be

// ===== 2. The filter ============================================================
// R is the estimate of R^nb: it turns a vector given in the sensor's axes (b) into
// room axes (n). P is the covariance of its error, a small rotation vector in n.
const Mat3 I3 = Eye<3, 3, double>();
const Mat3 O3 = Zeros<3, 3, double>();
const Mat6 SIGMA = (SIGMA_A || O3) && (O3 || SIGMA_M);   // accelerometer and magnetometer together

Mat3   R, P;
Vec3   g_n, m_n;                   // gravity and the magnetic field, in room axes
double fieldStrength = 0;          // uT, of the last corrected magnetometer reading
bool   filterRunning = false;

double dot(const Vec3& a, const Vec3& b) { return (~a * b)(0); }

// [v x]: the matrix for which  skew(v) * u  is the cross product  v x u.
Mat3 skew(const Vec3& v) {
  return Mat3( 0.0,  -v(2),  v(1),
               v(2),  0.0,  -v(0),
              -v(1),  v(0),  0.0);
}

// exp_R(v): the rotation by the angle |v| about the axis v (Rodrigues' formula).
Mat3 expR(const Vec3& v) {
  double angle = Norm(v);
  Mat3 V = skew(v);
  // sin(a)/a and (1 - cos(a))/a^2, also for an angle too small to divide by
  double s = angle < 1e-6 ? 1.0 - angle * angle / 6.0  : sin(angle) / angle;
  double c = angle < 1e-6 ? 0.5 - angle * angle / 24.0 : (1.0 - cos(angle)) / (angle * angle);
  return I3 + V * s + V * V * c;
}

// Step 0. Start: the first R from one accelerometer and one magnetometer reading.
void startFilter(const Vec3& y_a, const Vec3& y_m) {
  if (Norm(y_a) < 1e-9) return;                        // no reading yet
  Vec3 z = y_a / Norm(y_a);                            // at rest the accelerometer points up
  Vec3 y = CrossProduct(z, y_m);                       // up x field points to the west
  if (Norm(y) < 1e-9) return;                          // up and field in one line give no north
  y = y / Norm(y);
  Vec3 x = CrossProduct(y, z);                         // west x up points to the north

  R = ~x && ~y && ~z;                                  // the rows are north, west and up, seen from the sensor
  P = I3 * (START_ANGLE * START_ANGLE);
  // The two vectors the sensors are compared with. The field of this place is taken
  // from the same reading: its north part and its up part.
  g_n = {0.0, 0.0, -GRAVITY};
  m_n = {dot(x, y_m), 0.0, dot(z, y_m)};
  filterRunning = true;
  Serial.println("Filter started from one accelerometer and one magnetometer reading");
}

// Step 1. Predict: turn R by what the gyroscope measured over T seconds. P grows.
void predict(const Vec3& y_w, double T) {
  Mat3 G = R * T;
  R = R * expR(y_w * T);
  P = P + G * SIGMA_W * ~G;
}

// Steps 2 and 3. Compare with accelerometer and magnetometer, then correct. P shrinks.
void correct(const Vec3& y_a, const Vec3& y_m) {
  Mat3 R_bn = ~R;
  Vec6 epsilon = (y_a && y_m) - ((R_bn * g_n * -1.0) && (R_bn * m_n));
  Matrix<6, 3, double> H = (R_bn * skew(g_n) * -1.0) && (R_bn * skew(m_n));

  Mat6 S = H * P * ~H + SIGMA;
  Matrix<3, 6, double> K = P * ~H * Inverse(S);
  Vec3 eta = K * epsilon;

  R = expR(eta) * R;
  P = P - K * S * ~K;
}

// One reading in (as the sensor gave it, T seconds after the one before), the new estimate in R.
void filterStep(const Vec3& accel, const Vec3& gyro, const Vec3& mag, double T) {
  Vec3 y_a = accel - ACCEL_OFFSET;
  Vec3 y_w = gyro - GYRO_OFFSET;
  Vec3 y_m = MAG_A * (mag - MAG_B);
  fieldStrength = Norm(y_m);

  // The first reading, or the first after a gap: the gyroscope says nothing about
  // what happened during a gap, so the filter starts again.
  if (!filterRunning || T <= 0 || T > 0.1) {
    filterRunning = false;
    startFilter(y_a, y_m);
    return;
  }
  predict(y_w, T);
  correct(y_a, y_m);
  if (isnan(R(0, 0))) filterRunning = false;           // an unusable reading: start again with the next
}

// ===== 3. The filter task =======================================================
// The filter runs in a task of its own, 100 times a second, so that a slow Wi-Fi
// can never hold it up. It hands every estimate to loop() through a mailbox (a
// queue with room for one): when loop() was busy sending, it finds the newest one.
struct Estimate {
  double t;                        // s since the board started
  double R[3][3];
  double field;                    // uT
};
QueueHandle_t mailbox;
volatile uint32_t filterSteps = 0;

void filterTask(void*) {
  TickType_t wake = xTaskGetTickCount();
  int64_t last = 0;
  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(1000 / RATE_HZ));
    int64_t now = esp_timer_get_time();                // microseconds since the board started
    double a[3], w[3], m[3];
    readSensor(a, w, m);
    filterStep(Vec3(a[0], a[1], a[2]), Vec3(w[0], w[1], w[2]), Vec3(m[0], m[1], m[2]), (now - last) * 1e-6);
    last = now;
    if (!filterRunning) continue;

    Estimate e;
    e.t = now * 1e-6;
    e.field = fieldStrength;
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++) e.R[i][j] = R(i, j);
    xQueueOverwrite(mailbox, &e);
    filterSteps = filterSteps + 1;
  }
}

// ===== 4. setup and loop ========================================================
void setup() {
  Serial.begin(115200);
  startLink();

  while (!startSensor()) {
    Serial.println("ICM-20948 not found: check the wiring");
    delay(2000);
  }
  delay(500);                                          // the sensor's low-pass filters settle
  Serial.println("ICM-20948 ready. Hold the sensor still for a moment: the filter starts now.");

  mailbox = xQueueCreate(1, sizeof(Estimate));
  xTaskCreatePinnedToCore(filterTask, "filter", 16384, NULL, 2, NULL, 1);   // on core 1, ahead of loop()
}

// loop() does the sending: it waits for the next estimate and publishes it.
void loop() {
  static uint32_t received = 0, stepsAtStatus = 0, lastStatus = 0;

  keepLink();

  Estimate e;
  if (!xQueueReceive(mailbox, &e, pdMS_TO_TICKS(100))) return;   // no estimate yet
  received++;

  if (received % PUBLISH_EVERY == 0) {
    char message[200];
    snprintf(message, sizeof(message), "{\"t\":%.3f,\"R\":[%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f]}",
             e.t, e.R[0][0], e.R[0][1], e.R[0][2], e.R[1][0], e.R[1][1], e.R[1][2], e.R[2][0], e.R[2][1], e.R[2][2]);
    publish(TOPIC, message);
  }

  // Once a second, a line for the Serial Monitor (115200 baud).
  // R = Rz(yaw) Ry(pitch) Rx(roll); yaw 0 = the sensor's X axis points north, +90 = west.
  if (millis() - lastStatus >= 1000) {
    uint32_t steps = filterSteps;
    Serial.printf("roll %6.1f  pitch %6.1f  yaw %6.1f deg   field %5.1f uT   %3.0f steps/s   %s\n",
                  degrees(atan2(e.R[2][1], e.R[2][2])), degrees(-asin(constrain(e.R[2][0], -1.0, 1.0))),
                  degrees(atan2(e.R[1][0], e.R[0][0])), e.field,
                  (steps - stepsAtStatus) * 1000.0 / (millis() - lastStatus), linkState());
    stepsAtStatus = steps;
    lastStatus = millis();
  }
}
