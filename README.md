Demo: https://www.youtube.com/watch?v=vR5N6ULEZEY

# 9-axis-IMU Orientation Estimation using EKF on an ESP32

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
| `calibrate_magnetometer.m` | MATLAB script that calculates the magnetometer calibration |
| `mag_cal/mag_calibrate.csv` | the magnetometer recording the calibration was calculated from |
| `stationary_23hz.csv` | 10 minutes of readings at rest, from which the covariance matrices were calculated |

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
- `MAG_A`, `MAG_B`: see "Magnetometer calibration" below.
- `ACCEL_OFFSET`: half of (reading with an axis pointing up + reading with it pointing down), per axis.
- the three variances: see "Covariance matrices" below.

The heading (yaw) comes from the magnetic field, so it is wrong next to iron,
magnets, speakers or a laptop. The `field` value in the Serial Monitor shows it:
it should stay near the strength `M` that `magcal` reported (48.3 uT here).

## Magnetometer calibration

A magnetometer that is turned in every direction should always measure the same
field strength, so its readings should lie on a sphere around zero. They do not:

- **Hard iron**: magnetized parts on the board add a constant field. The sphere
  is moved away from zero.
- **Soft iron**: metal near the sensor bends the field. The sphere is squeezed
  into an ellipsoid.

The calibration finds the offset `b` and the matrix `A` that undo both:

```
calibrated = (reading - b) * A
```

![Magnetometer readings before (red) and after (blue) calibration](docs/magnetometer_calibration.png)

Red: the readings as recorded, with their centre far from zero. Blue: after
calibration, on a sphere around zero with a radius of 48.3 uT.

The steps:

1. **Record.** Away from iron, magnets, speakers and laptops, turn the sensor
   slowly in every direction for one to two minutes, so that the readings cover
   the whole sphere. Save them as a CSV file with the columns `x`, `y`, `z` in uT.
   `mag_cal/mag_calibrate.csv` is the recording used here (13 740 readings).

2. **Calculate.** Run `calibrate_magnetometer.m` in MATLAB (it needs the
   Navigation Toolbox or the Sensor Fusion and Tracking Toolbox for `magcal`). The script

   - reads the CSV file and flips the Y and Z axes, because inside the ICM-20948
     the magnetometer's Y and Z axes point the other way than those of the
     accelerometer and gyroscope;
   - removes damaged readings: every reading that jumps more than 15 uT from the one before;
   - calls `[A, b, M] = magcal(m)`, which fits the ellipsoid: `b` is the offset,
     `A` the correction matrix, `M` the field strength;
   - prints `err`, how far the calibrated field strength is from `M` on average, in percent;
   - draws the picture above.

3. **Copy.** Put the results into section 1 of the sketch: `A` into `MAG_A` and
   `b` into `MAG_B`. For this board:

   ```
   A = [ 0.9926   0.0260  -0.1110        b = [-1.6395  -20.5116  -30.8807]
         0.0260   1.0350  -0.0517        M = 48.3 uT
        -0.1110  -0.0517   0.9888 ]
   ```

4. **Check.** Upload and watch `field` in the Serial Monitor. It should stay
   near `M` however the sensor is turned.

The sketch flips Y and Z itself (in `icm_20948.cpp`) before it applies `MAG_A`
and `MAG_B`, the same way the script does. A recording that is already flipped
must not be flipped again in the script.

## Covariance matrices

The filter needs to know how noisy each sensor is: `SIGMA_A` (accelerometer),
`SIGMA_W` (gyroscope) and `SIGMA_M` (magnetometer) in section 1 of the sketch.
They were calculated from `stationary_23hz.csv`: 10 minutes of readings (60 000
per sensor, 100 a second) with the sensor lying still on a table and the
23.9 Hz low-pass filter switched on, as in the sketch. The file has one row per
reading; the column `topic` says which sensor (`imu/accel`, `imu/gyro`,
`imu/mag`) and `x`, `y`, `z` hold the values.

At rest every change in a reading is noise, so the variance of each axis over the
recording is the noise of that axis (for the magnetometer, of the calibrated readings):

| Sensor | Variance x, y, z | Unit | Safety factor |
| --- | --- | --- | --- |
| accelerometer | 1.40e-4, 1.55e-4, 1.58e-4 | (m/s^2)^2 | 5 |
| gyroscope | 1.02e-6, 1.17e-6, 0.94e-6 | (rad/s)^2 | 3 |
| magnetometer | 0.563, 0.535, 0.490 | uT^2 | 5 |

Each covariance matrix is diagonal, with these variances times the safety
factor on its diagonal. The factor is there because in use the sensors are worse
than at rest on a table: the hand shakes the accelerometer, and things nearby
disturb the magnetic field.

The mean gyroscope reading of the same recording is `GYRO_OFFSET`.

Tested with an ESP32 Dev Module, BasicLinearAlgebra 5.1, Adafruit ICM20X 2.0.7, PubSubClient 2.8,
Mosquitto 2, Python 3.12, paho-mqtt 2.2 and rerun-sdk 0.47.
