# 9-axis IMU orientation estimation using EKF on an ESP32

An ESP32 sketch reads an ICM-20948 (accelerometer, gyroscope, magnetometer),
estimates the orientation of the sensor with an extended Kalman filter, and
publishes it over Wi-Fi on an MQTT topic. A short Python script subscribes to
the topic and shows the sensor turning in [Rerun](https://rerun.io).

![The Rerun viewer: a box that turns like the sensor, and roll, pitch and yaw](docs/rerun.png)

```
ICM-20948 --I2C--> ESP32 (calibration + EKF) --Wi-Fi--> MQTT broker --> rerun_viewer.py --> Rerun
```

| File | What it is |
| --- | --- |
| `imu_orientation_ekf/imu_orientation_ekf.ino` | calibration and the filter, written with matrices |
| `imu_orientation_ekf/icm_20948.h`, `.cpp` | the sensor |
| `imu_orientation_ekf/mqtt_link.h`, `.cpp` | Wi-Fi and MQTT |
| `rerun_viewer.py` | passes the MQTT messages on to Rerun (Rerun cannot subscribe to MQTT itself) |
| `mosquitto.conf` | two lines that let the ESP32 reach a Mosquitto broker on your PC |

## Wiring

| ICM-20948 | ESP32 |
| --- | --- |
| VCC | 3V3 |
| GND | GND |
| SDA | GPIO 21 |
| SCL | GPIO 22 |
| NCS | GPIO 5 |
| AD0 | GPIO 4 |

## Run it

1. **Settings.** At the top of `mqtt_link.h`, fill in your Wi-Fi name and password
   and the address of your PC (`ipconfig` shows it as "IPv4 Address"). The ESP32
   needs a 2.4 GHz Wi-Fi.

2. **Upload.** Arduino IDE, board "ESP32 Dev Module", libraries "BasicLinearAlgebra",
   "Adafruit ICM20X" and "PubSubClient". The Serial Monitor (115200 baud) then shows one line a second:

   ```
   roll   -1.1  pitch    4.7  yaw    1.2 deg   field  48.1 uT   100 steps/s   MQTT connected
   ```

3. **Broker.** On the PC, in this folder ([Mosquitto](https://mosquitto.org/download/) installed):

   ```
   mosquitto -c mosquitto.conf
   ```

4. **Viewer.** In a second terminal:

   ```
   pip install paho-mqtt rerun-sdk numpy
   python rerun_viewer.py
   ```

Hold the sensor still while the board starts: the filter takes its first
orientation from one accelerometer and one magnetometer reading.

## The message

Topic `imu/orientation`, 50 messages a second:

```json
{"t":12.340,"R":[r11,r12,r13,r21,r22,r23,r31,r32,r33]}
```

`t` is the time since the board started, in seconds. `R` is the rotation matrix
R^nb, row by row: it turns a vector given in the sensor's axes into room axes
(x magnetic north, y west, z up). Its columns are the sensor's X, Y and Z axes
as seen from the room.

## The filter

Section 2 of the sketch, 100 steps a second:

0. **Start**: the first R from one accelerometer reading (up) and one magnetometer reading (north).
1. **Predict**: R ← R exp_R(T y_w) with the gyroscope reading y_w. The uncertainty P grows.
2. **Compare**: accelerometer and magnetometer against what they should read at the predicted R.
3. **Correct**: R ← exp_R(η) R with η = K ε. P shrinks.

The filter follows chapter 4 of Kok, Hol and Schön, *Using Inertial Sensors for
Position and Orientation Estimation* (2017): the orientation error is a small
rotation vector that is folded into R after every correction.

On the ESP32 the filter runs in a task of its own (section 3). When the Wi-Fi
stalls for a moment, messages arrive late, but the filter does not wait for them.

## Calibration

The numbers in section 1 of the sketch were measured for one board at one desk.
For another board, measure them again:

- `GYRO_OFFSET`: the mean gyroscope reading while the sensor lies still.
- `MAG_A`, `MAG_B`: turn the sensor in all directions, then `[A, b, M] = magcal(readings)` in MATLAB.
- `ACCEL_OFFSET`: half of (reading with an axis pointing up + reading with it pointing down), per axis.
- the three variances: the variance of each corrected reading over a few minutes at rest.

The heading (yaw) comes from the magnetic field, so it is wrong next to iron,
magnets, speakers or a laptop. The `field` value in the Serial Monitor shows it:
it should stay near the strength `M` that `magcal` reported (48.3 uT here).

Tested with an ESP32 Dev Module, BasicLinearAlgebra 5.1, Adafruit ICM20X 2.0.7, PubSubClient 2.8,
Mosquitto 2, Python 3.12, paho-mqtt 2.2 and rerun-sdk 0.47.
