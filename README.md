# FT Versa Wing – ESP32 flight controller

A home-built flight controller and radio link for the [Flite Test Versa Wing](https://www.flitetest.com/), a foam flying wing. The goal is a low-cost development platform for testing stabilization and, later, GPS-based trajectory tracking on a fixed-wing UAV.

The project has two parts, each running on its own ESP32:

| File | Runs on | What it does |
|---|---|---|
| `TX code.cpp` | Hand-held transmitter | Reads two joysticks and sends throttle, roll and pitch commands over an nRF24L01 radio at about 10 Hz |
| `RX Code (NRF24 with Stablization).cpp` | The aircraft | Receives the commands, drives the ESC and the two elevon servos, and damps roll and pitch motion with a PID loop on MPU6050 gyro data |

## How it works

1. **Radio link.** Both boards use an nRF24L01 at 1 Mbps on channel 108 with a fixed pipe address. Each packet is a small struct: throttle (1000–2000 µs), roll and pitch (−100 to 100), plus battery and RSSI fields reserved for later use.
2. **Pilot commands.** On the aircraft, the stick inputs are mapped to roll and pitch setpoints of ±30 and throttle is passed straight to the ESC.
3. **Stabilization.** The MPU6050 gyro rates are smoothed with a first-order low-pass filter (α = 0.8). A PID controller (default Kp = 2.0, Ki = 0, Kd = 0.5) compares them with the setpoints.
4. **Elevon mixing.** A flying wing has no separate ailerons and elevator, so the roll and pitch outputs are mixed: left = pitch + roll, right = pitch − roll. The result is sent to the servos as 1000–2000 µs pulses around a 1500 µs centre.

## Hardware

- 2 × ESP32 development boards
- 2 × nRF24L01 radio modules
- MPU6050 IMU (I²C)
- ESC and brushless motor, 2 × elevon servos
- 2 analog joysticks with push buttons (transmitter)
- FT Versa Wing airframe

### Wiring

**Aircraft (receiver)**

| Signal | ESP32 pin |
|---|---|
| nRF24 CE / CSN | 4 / 5 (SPI for the rest) |
| ESC signal | 19 |
| Left elevon servo | 27 |
| Right elevon servo | 15 |
| MPU6050 SDA / SCL | 21 / 22 |

**Transmitter**

| Signal | ESP32 pin |
|---|---|
| nRF24 CE / CSN | 4 / 5 |
| Throttle joystick (left X) | 34 |
| Roll joystick (right X) | 32 |
| Pitch joystick (right Y) | 33 |
| Left / right joystick buttons | 25 / 26 |

## Building

The sketches are written for the Arduino framework with the ESP32 board package.

1. Install the libraries **RF24**, **ESP32Servo** and an **MPU6050** library that provides the `MPU6050` class (for example the I2Cdevlib version).
2. Create one Arduino sketch per board and paste the matching file into it as the `.ino` file.
3. Select your ESP32 board, upload, and open the serial monitor at 115200 baud to see the link status and received commands.

## Status and limitations

This is a work in progress, and the current code is a starting point rather than a finished autopilot:

- **Rate damping, not attitude hold.** The controller uses gyro *rates* only, so it damps roll and pitch motion but does not hold an angle. Attitude estimation (combining gyro and accelerometer, e.g. a complementary filter) is the next step.
- **No signal-loss failsafe yet.** If the radio link drops, the receiver keeps the last throttle command. A timeout that cuts throttle and centres the surfaces should be added before any flight.
- **PID without timing.** The loop does not use a fixed time step, so the gains depend on the loop speed.
- **GPS not yet in the code.** GPS-based navigation and trajectory tracking are planned.
- Battery voltage and RSSI are placeholders in the packet.

## Planned

- Complementary filter for roll and pitch angles
- Failsafe on link loss
- Fixed-rate control loop
- GPS integration and waypoint or trajectory tracking

## License

MIT, see `LICENSE`.
