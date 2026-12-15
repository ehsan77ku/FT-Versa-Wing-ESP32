# FT Versa Wing – ESP32 flight controller
![Build](https://github.com/ehsan77ku/FT-Versa-Wing-ESP32/actions/workflows/build.yml/badge.svg)

A home-built flight controller and radio link for the [Flite Test Versa Wing](https://www.flitetest.com/), a foam flying wing. The goal is a low-cost development platform for testing stabilization and, later, GPS-based trajectory tracking on a fixed-wing UAV.

<table>
  <tr>
    <td align="center"><img src="docs/images/FT_Versa_RX.jpg" alt="Flight controller on the custom adapter PCB inside the Versa Wing" height="420"></td>
    <td align="center"><img src="docs/images/FT_Versa_TX.jpg" alt="Hand-held transmitter: ESP32, nRF24L01 and two joysticks on perfboard" height="420"></td>
  </tr>
  <tr>
    <td align="center"><b>Aircraft:</b> ESP32 flight controller on the custom adapter PCB</td>
    <td align="center"><b>Transmitter:</b> ESP32, nRF24L01 and two joysticks</td>
  </tr>
</table>

The project has two parts, each running on its own ESP32:

| Sketch | Runs on | What it does |
|---|---|---|
| [`firmware/tx/tx.ino`](firmware/tx/tx.ino) | Hand-held transmitter | Reads two joysticks and sends throttle, roll and pitch commands over an nRF24L01 radio at 50 Hz |
| [`firmware/rx/rx.ino`](firmware/rx/rx.ino) | The aircraft | Receives the commands, drives the ESC and the two elevon servos, and damps roll and pitch motion with a 200 Hz rate PID loop on MPU6050 gyro data |

The [`ros/`](ros/) folder holds a ROS 2 package for simulating the aircraft in Gazebo (work in progress, see [Simulation](#simulation)).

## How it works

```mermaid
flowchart LR
    subgraph TX["Transmitter (ESP32)"]
        J["2 joysticks"] --> TXC["Stick calibration<br/>and deadband"]
    end
    TXC -- "nRF24L01, 2.4 GHz<br/>6-byte packet at 50 Hz" --> RXC
    subgraph RX["Aircraft (ESP32 on adapter PCB)"]
        RXC["Arming and<br/>failsafe"] --> PID["Rate PID<br/>200 Hz"]
        IMU["MPU6050 gyro"] --> PID
        PID --> MIX["Elevon mixing"]
        RXC --> ESC["ESC and motor"]
        MIX --> SV["Left and right<br/>elevon servos"]
    end
```

1. **Transmitter.** At power-up the transmitter measures each stick's rest position, and it does not transmit until both sticks are released. Every 20 ms it sends a 6-byte packet: throttle (1000–2000 µs), roll and pitch (−100 to 100), plus battery and RSSI fields reserved for later use. The throttle stick springs back to centre, so only one half of its travel is used and releasing it cuts the motor.
2. **Radio link.** Both boards use an nRF24L01 at 1 Mbps on channel 108 with a fixed pipe address and hardware acknowledgements.
3. **Arming and failsafe.** The receiver holds the ESC at minimum until a packet with the throttle at minimum arrives. If no packet arrives for 500 ms it cuts the motor, disarms and keeps damping rotation (it does not level the wing); re-arming needs the throttle at minimum again.
4. **Stabilization.** At startup the gyro offset is measured while the aircraft sits still. In flight the MPU6050 roll and pitch rates are smoothed with a first-order low-pass filter (α = 0.8). Stick inputs become rate setpoints of up to ±30 °/s, and a PID controller with a real time step, output clamp and anti-windup compares them with the measured rates every 5 ms.
5. **Elevon mixing.** A flying wing has no separate ailerons and elevator, so the roll and pitch outputs are mixed: left = pitch + roll, right = pitch − roll. The result is sent to the servos as 1000–2000 µs pulses around a 1500 µs centre.

## Hardware

- 2 × ESP32 development boards
- 2 × nRF24L01 radio modules
- MPU6050 IMU (I²C)
- ESC and brushless motor, 2 × elevon servos
- 2 analog joysticks with push buttons (transmitter)
- FT Versa Wing airframe

### Custom adapter PCB

On the aircraft, the ESP32 and the radio sit on a small adapter board I designed in EasyEDA Pro, so the flight electronics are connected without loose jumper wires. It is a 2-layer board of 75 × 40 mm with four mounting holes. The Gerber files are in [`hardware/adaptor-pcb/`](hardware/adaptor-pcb/) and can be uploaded directly to a PCB maker. The transmitter is still built on perfboard.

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

The sketches use the Arduino framework with the ESP32 board package and the libraries **RF24** (TMRh20), **ESP32Servo** and **MPU6050** (Electronic Cats, I2Cdevlib).

**Arduino IDE:** open `firmware/tx/tx.ino` or `firmware/rx/rx.ino`, select your ESP32 board, upload, and open the serial monitor at 115200 baud.

**arduino-cli:**

```bash
arduino-cli core install esp32:esp32
arduino-cli lib install RF24 ESP32Servo MPU6050
arduino-cli compile --fqbn esp32:esp32:esp32 firmware/rx
arduino-cli upload  --fqbn esp32:esp32:esp32 -p /dev/ttyUSB0 firmware/rx
```

### Before the first flight

The direction settings depend on how the servos, sticks and MPU6050 are mounted. With the **propeller removed**, check them in this order:

1. **Servos.** Push the roll stick right: the right trailing edge must rise and the left one drop. Fix a servo that moves the wrong way with `kInvertLeftElevon` / `kInvertRightElevon` in `rx.ino`.
2. **Pitch stick.** Pull it back: both trailing edges must rise. If they drop, flip `kInvertPitch` in `tx.ino`.
3. **Gyro.** Release the sticks and rotate the wing by hand, first in roll, then in pitch. While it is moving, the elevons must oppose the motion: right wing going down must raise the left trailing edge and lower the right one, and nose going down must raise both. If an axis helps the motion instead, flip `kGyroRollSign` or `kGyroPitchSign` in `rx.ino`.
4. **Failsafe.** Switch the transmitter off: within half a second the motor must stop and the serial monitor must show `FAILSAFE`.

## Status and limitations

This is a work in progress:

- **Compiles, not yet flight-tested.** The current firmware builds for the ESP32 but has not flown since the rewrite that added arming, the failsafe and the fixed-rate loop. The airframe is being repaired; the control logic is being tested in simulation first.
- **Gains need tuning.** The PID now uses a real time step, so the old derivative gain no longer applies directly; the defaults are a starting point.
- **Rate damping, not attitude hold.** The controller uses gyro *rates* only, so it damps roll and pitch motion but does not hold an angle. Attitude estimation (combining gyro and accelerometer, e.g. a complementary filter) is the next step.
- **GPS not yet in the code.** GPS-based navigation and trajectory tracking are planned.
- Battery voltage and RSSI are placeholders in the packet.

## Simulation

`ros/versa_wing_sim` is a ROS 2 Jazzy package for testing the control logic in Gazebo Harmonic before flying the hardware. It currently contains a `ros_gz_bridge` configuration that exposes the simulated aircraft's elevons, throttle and IMU as ROS topics under `/versa_wing/`. Until a Gazebo model of the Versa Wing exists, the bridge points at the Skywalker X8, a flying wing of similar layout, as a stand-in. Next steps are a launch file, a "virtual receiver" node that runs the same rate PID and elevon mixing as `rx.ino`, and a Gazebo model of the Versa Wing.

## Planned

- Complementary filter for roll and pitch angles
- Gazebo simulation of the Versa Wing with the firmware's controller running as a ROS 2 node
- Battery voltage telemetry
- GPS integration and waypoint or trajectory tracking

## Repository layout

```
firmware/rx/          aircraft flight controller (Arduino sketch)
firmware/tx/          hand-held transmitter (Arduino sketch)
hardware/adaptor-pcb/ Gerber files of the adapter PCB
ros/versa_wing_sim/   ROS 2 package for the Gazebo simulation
docs/images/          photos
```

## License

MIT, see `LICENSE`.
