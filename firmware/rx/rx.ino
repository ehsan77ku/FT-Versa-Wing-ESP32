// FT Versa Wing - receiver / flight controller (ESP32 on the aircraft)
//
// Receives throttle, roll and pitch from the transmitter over an nRF24L01,
// damps roll and pitch with a rate PID on MPU6050 gyro data, mixes the result
// into the two elevons and drives the ESC.
//
// Safety:
//  - The ESC only arms after a packet with the throttle at minimum arrives.
//  - If no packet arrives for kLinkTimeoutMs, the failsafe cuts the motor,
//    disarms, and keeps damping rotation with zero-rate setpoints. This does
//    not level the wing. Re-arming needs the throttle at minimum again.

#include <SPI.h>
#include <RF24.h>
#include <ESP32Servo.h>
#include <Wire.h>
#include <MPU6050.h>

// ---------------------------------------------------------------------------
// Pins
// ---------------------------------------------------------------------------
constexpr uint8_t kPinRadioCe = 4;
constexpr uint8_t kPinRadioCsn = 5;
constexpr uint8_t kPinEsc = 19;
constexpr uint8_t kPinLeftElevon = 27;
constexpr uint8_t kPinRightElevon = 15;
constexpr uint8_t kPinImuSda = 21;
constexpr uint8_t kPinImuScl = 22;

// ---------------------------------------------------------------------------
// Settings
// ---------------------------------------------------------------------------
constexpr uint32_t kControlPeriodUs = 5000;  // 200 Hz control loop
constexpr uint32_t kLinkTimeoutMs = 500;     // failsafe after this silence
constexpr uint32_t kPrintPeriodMs = 200;

constexpr int kPulseMinUs = 1000;
constexpr int kPulseMaxUs = 2000;
constexpr int kPulseCentreUs = 1500;
constexpr int kArmThrottleMaxUs = 1050;  // throttle must be below this to arm

// Pilot stick (-100 ... 100) to rate setpoint, in deg/s.
constexpr float kMaxRateSetpointDps = 30.0f;

// MPU6050 at its default +-250 deg/s range: 131 LSB per deg/s.
constexpr float kGyroLsbPerDps = 131.0f;
constexpr int kGyroCalibrationSamples = 500;
constexpr float kGyroFilterAlpha = 0.8f;  // low-pass: higher = smoother

// PID gains (output in deg/s-equivalent units, see kOutputToUs).
// The original loop ran at an unknown rate with a per-loop derivative; this
// loop uses real time steps, so the gains need re-tuning on the bench.
// kKd = 0.0025 matches the old Kd = 0.5 if the old loop ran at 200 Hz.
constexpr float kKp = 2.0f;
constexpr float kKi = 0.0f;
constexpr float kKd = 0.0025f;
constexpr float kPidOutputLimit = 300.0f;

// Controller output to elevon pulse offset: 60 units = 100 us (as before).
constexpr float kOutputToUs = 100.0f / 60.0f;

// Direction settings. Set them on the bench with the propeller removed, in
// this order, because the later checks rely on the earlier ones:
//  1. kInvert*Elevon: roll stick right must raise the right trailing edge and
//     lower the left one.
//  2. kInvertPitch (in tx.ino): pitch stick back must raise both.
//  3. kGyro*Sign: rotate the wing by hand; the elevons must oppose the motion.
constexpr bool kInvertLeftElevon = true;
constexpr bool kInvertRightElevon = true;
constexpr float kGyroRollSign = 1.0f;
constexpr float kGyroPitchSign = 1.0f;

// Radio settings must match the transmitter.
constexpr uint8_t kRadioChannel = 108;
const byte kRadioAddress[6] = "00001";

// ---------------------------------------------------------------------------
// Packet - must stay identical to the copy in firmware/tx/tx.ino
// ---------------------------------------------------------------------------
struct __attribute__((packed)) ControlPacket {
  int16_t throttle_us;  // ESC pulse, 1000 (off) to 2000 (full) us
  int8_t roll;          // -100 (full left) to 100 (full right)
  int8_t pitch;         // -100 to 100, direction set by kInvertPitch (TX)
  uint8_t battery;      // reserved
  int8_t rssi;          // reserved
};
static_assert(sizeof(ControlPacket) == 6, "packet layout changed");

// ---------------------------------------------------------------------------
// PID controller with output clamp, integral clamp and derivative that is
// zero on the first call after a reset.
// ---------------------------------------------------------------------------
class PidController {
 public:
  PidController(float kp, float ki, float kd, float output_limit)
      : kp_(kp), ki_(ki), kd_(kd), limit_(output_limit) {}

  void reset() {
    integral_ = 0.0f;
    has_last_error_ = false;
  }

  float update(float setpoint, float measurement, float dt) {
    float error = setpoint - measurement;

    integral_ += error * dt;
    if (ki_ > 0.0f) {
      // Anti-windup: the I term alone may not exceed the output limit.
      float max_integral = limit_ / ki_;
      integral_ = constrain(integral_, -max_integral, max_integral);
    }

    float derivative = 0.0f;
    if (has_last_error_ && dt > 0.0f) {
      derivative = (error - last_error_) / dt;
    }
    last_error_ = error;
    has_last_error_ = true;

    float output = kp_ * error + ki_ * integral_ + kd_ * derivative;
    return constrain(output, -limit_, limit_);
  }

 private:
  float kp_, ki_, kd_, limit_;
  float integral_ = 0.0f;
  float last_error_ = 0.0f;
  bool has_last_error_ = false;
};

// ---------------------------------------------------------------------------
// Globals
// ---------------------------------------------------------------------------
RF24 radio(kPinRadioCe, kPinRadioCsn);
MPU6050 imu;
Servo esc;
Servo left_elevon;
Servo right_elevon;

PidController roll_pid(kKp, kKi, kKd, kPidOutputLimit);
PidController pitch_pid(kKp, kKi, kKd, kPidOutputLimit);

ControlPacket last_packet = {kPulseMinUs, 0, 0, 0, 0};
uint32_t last_packet_ms = 0;
bool link_ok = false;
bool armed = false;

bool imu_ok = false;
float gyro_bias_x = 0.0f;  // raw LSB, measured at power-up
float gyro_bias_y = 0.0f;
float roll_rate_dps = 0.0f;   // filtered
float pitch_rate_dps = 0.0f;  // filtered

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

// Average the gyro while the aircraft sits still, to remove its offset.
void calibrateGyro() {
  long sum_x = 0;
  long sum_y = 0;
  for (int i = 0; i < kGyroCalibrationSamples; ++i) {
    int16_t gx, gy, gz;
    imu.getRotation(&gx, &gy, &gz);
    sum_x += gx;
    sum_y += gy;
    delay(2);
  }
  gyro_bias_x = static_cast<float>(sum_x) / kGyroCalibrationSamples;
  gyro_bias_y = static_cast<float>(sum_y) / kGyroCalibrationSamples;
}

void readGyro() {
  if (!imu_ok) {
    // No IMU: report zero rate, so the elevons follow the sticks directly.
    roll_rate_dps = 0.0f;
    pitch_rate_dps = 0.0f;
    return;
  }
  int16_t gx, gy, gz;
  imu.getRotation(&gx, &gy, &gz);
  float raw_roll = kGyroRollSign * (gx - gyro_bias_x) / kGyroLsbPerDps;
  float raw_pitch = kGyroPitchSign * (gy - gyro_bias_y) / kGyroLsbPerDps;
  roll_rate_dps = kGyroFilterAlpha * roll_rate_dps +
                  (1.0f - kGyroFilterAlpha) * raw_roll;
  pitch_rate_dps = kGyroFilterAlpha * pitch_rate_dps +
                   (1.0f - kGyroFilterAlpha) * raw_pitch;
}

// Read every waiting packet and keep the newest one.
void receivePackets() {
  while (radio.available()) {
    radio.read(&last_packet, sizeof(last_packet));
    last_packet_ms = millis();
    link_ok = true;
  }
  if (link_ok && millis() - last_packet_ms > kLinkTimeoutMs) {
    link_ok = false;
    armed = false;
    Serial.println("FAILSAFE: link lost, motor off, disarmed");
  }
  if (link_ok && !armed && last_packet.throttle_us <= kArmThrottleMaxUs) {
    armed = true;
    roll_pid.reset();  // drop any integral built up on the ground
    pitch_pid.reset();
    Serial.println("Armed");
  }
}

int elevonPulse(float output, bool invert) {
  float offset_us = output * kOutputToUs;
  if (invert) {
    offset_us = -offset_us;
  }
  return constrain(kPulseCentreUs + static_cast<int>(offset_us), kPulseMinUs,
                   kPulseMaxUs);
}

// ---------------------------------------------------------------------------
// Arduino entry points
// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);

  // ESC and servos first, so the motor sees "off" as early as possible.
  esc.setPeriodHertz(50);
  esc.attach(kPinEsc, kPulseMinUs, kPulseMaxUs);
  esc.writeMicroseconds(kPulseMinUs);
  left_elevon.setPeriodHertz(50);
  left_elevon.attach(kPinLeftElevon, kPulseMinUs, kPulseMaxUs);
  left_elevon.writeMicroseconds(kPulseCentreUs);
  right_elevon.setPeriodHertz(50);
  right_elevon.attach(kPinRightElevon, kPulseMinUs, kPulseMaxUs);
  right_elevon.writeMicroseconds(kPulseCentreUs);

  if (!radio.begin()) {
    Serial.println("ERROR: nRF24L01 not responding, check wiring");
    while (true) {
      delay(1000);  // motor stays off
    }
  }
  radio.setPALevel(RF24_PA_MAX);
  radio.setDataRate(RF24_1MBPS);
  radio.setChannel(kRadioChannel);
  radio.openReadingPipe(1, kRadioAddress);
  radio.startListening();
  Serial.println("Radio ready");

  Wire.begin(kPinImuSda, kPinImuScl);
  imu.initialize();
  imu_ok = imu.testConnection();
  if (imu_ok) {
    Serial.println("MPU6050 found, calibrating gyro: keep the aircraft still");
    calibrateGyro();
    Serial.printf("Gyro bias: x %.1f, y %.1f LSB\n", gyro_bias_x, gyro_bias_y);
  } else {
    Serial.println("WARNING: MPU6050 not found, stabilisation is OFF");
  }
}

void loop() {
  static uint32_t last_control_us = micros();
  static uint32_t last_print_ms = 0;

  receivePackets();

  uint32_t now_us = micros();
  uint32_t elapsed_us = now_us - last_control_us;
  if (elapsed_us < kControlPeriodUs) {
    return;
  }
  last_control_us = now_us;
  float dt = elapsed_us * 1e-6f;

  readGyro();

  // Pilot commands, or zero-rate setpoints and motor off in failsafe.
  float roll_setpoint = 0.0f;
  float pitch_setpoint = 0.0f;
  int throttle_us = kPulseMinUs;
  if (link_ok) {
    roll_setpoint = last_packet.roll / 100.0f * kMaxRateSetpointDps;
    pitch_setpoint = last_packet.pitch / 100.0f * kMaxRateSetpointDps;
    if (armed) {
      throttle_us = constrain(last_packet.throttle_us, kPulseMinUs,
                              kPulseMaxUs);
    }
  }

  float roll_output = roll_pid.update(roll_setpoint, roll_rate_dps, dt);
  float pitch_output = pitch_pid.update(pitch_setpoint, pitch_rate_dps, dt);

  // Elevon mixing for a flying wing.
  float left_output = pitch_output + roll_output;
  float right_output = pitch_output - roll_output;

  esc.writeMicroseconds(throttle_us);
  left_elevon.writeMicroseconds(elevonPulse(left_output, kInvertLeftElevon));
  right_elevon.writeMicroseconds(elevonPulse(right_output, kInvertRightElevon));

  uint32_t now_ms = millis();
  if (now_ms - last_print_ms >= kPrintPeriodMs) {
    last_print_ms = now_ms;
    Serial.printf("%s %s T:%d R:%d P:%d  rate r:%.1f p:%.1f dps\n",
                  link_ok ? "LINK" : "NO-LINK", armed ? "ARMED" : "SAFE",
                  throttle_us, last_packet.roll, last_packet.pitch,
                  roll_rate_dps, pitch_rate_dps);
  }
}
