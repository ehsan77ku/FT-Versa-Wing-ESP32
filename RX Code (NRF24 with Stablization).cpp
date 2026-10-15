#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>
#include <ESP32Servo.h>
#include <Wire.h>
#include <MPU6050.h>

// === Pins ===
#define CE_PIN        4
#define CSN_PIN       5
#define THROTTLE_PIN 19
#define Left_Servo   27
#define Right_Servo  15

// === NRF24L01 Setup ===
RF24 radio(CE_PIN, CSN_PIN);
const byte address[6] = "00001";

// === Struct ===
struct ControlData {
  int16_t throttle;
  int8_t roll;
  int8_t pitch;
  uint8_t battery;
  int8_t rssi;
};

ControlData incomingData;

// === Servo Setup ===
Servo throttleServo;
Servo rollServo;
Servo pitchServo;
#define MIN_SERVO 1000
#define MAX_SERVO 2000
#define SERVO_CENTER 1500
#define SERVO_RANGE 100

// === MPU6050 Setup ===
MPU6050 mpu;
float rollAngle = 0, pitchAngle = 0;

// === PID Variables ===
float rollSetpoint = 0;
float pitchSetpoint = 0;
float kp = 2.0, ki = 0.0, kd = 0.5;
float rollError = 0, rollIntegral = 0, rollLastError = 0;
float pitchError = 0, pitchIntegral = 0, pitchLastError = 0;

// === Stabilizer Filter ===
const float alpha = 0.8;
float smoothedRoll = 0, smoothedPitch = 0;

void setup() {
  Serial.begin(115200);

  // NRF24 Setup
  if (!radio.begin()) {
    Serial.println("❌ NRF24 not found");
    while (1);
  }
  radio.setPALevel(RF24_PA_MAX);
  radio.setDataRate(RF24_1MBPS);
  radio.setChannel(108);
  radio.openReadingPipe(1, address);
  radio.startListening();

  Serial.println("✅ NRF24 Receiver Ready");

  // Servo Init
  throttleServo.setPeriodHertz(50);
  throttleServo.attach(THROTTLE_PIN, MIN_SERVO, MAX_SERVO);
  rollServo.setPeriodHertz(50);
  rollServo.attach(Left_Servo, MIN_SERVO, MAX_SERVO);
  pitchServo.setPeriodHertz(50);
  pitchServo.attach(Right_Servo, MIN_SERVO, MAX_SERVO);

  // MPU6050 Init
  Wire.begin(21, 22);
  mpu.initialize();
  if (!mpu.testConnection()) {
    Serial.println("❌ MPU6050 connection failed");
  } else {
    Serial.println("✅ MPU6050 connected");
  }
}

void updateStabilizer() {
  int16_t gx, gy, gz;
  mpu.getRotation(&gx, &gy, &gz);

  float rawRoll = gx / 131.0;
  float rawPitch = gy / 131.0;

  smoothedRoll = alpha * smoothedRoll + (1 - alpha) * rawRoll;
  smoothedPitch = alpha * smoothedPitch + (1 - alpha) * rawPitch;

  rollAngle = smoothedRoll;
  pitchAngle = smoothedPitch;

  rollError = rollSetpoint - rollAngle;
  pitchError = pitchSetpoint - pitchAngle;

  rollIntegral += rollError;
  pitchIntegral += pitchError;

  float rollDerivative = rollError - rollLastError;
  float pitchDerivative = pitchError - pitchLastError;

  float rollOutput = -(kp * rollError + ki * rollIntegral + kd * rollDerivative);
  float pitchOutput = -(kp * pitchError + ki * pitchIntegral + kd * pitchDerivative);

  rollLastError = rollError;
  pitchLastError = pitchError;

  float leftElevonOutput = pitchOutput + rollOutput;
  float rightElevonOutput = pitchOutput - rollOutput;

  int leftPWM = constrain(SERVO_CENTER + map(leftElevonOutput, -60, 60, -SERVO_RANGE, SERVO_RANGE), MIN_SERVO, MAX_SERVO);
  int rightPWM = constrain(SERVO_CENTER + map(rightElevonOutput, -60, 60, -SERVO_RANGE, SERVO_RANGE), MIN_SERVO, MAX_SERVO);

  rollServo.writeMicroseconds(leftPWM);
  pitchServo.writeMicroseconds(rightPWM);
}
// In this section we will have the new GPS code
void loop() {
  if (radio.available()) {
    radio.read(&incomingData, sizeof(ControlData));

    Serial.printf("📥 T:%d R:%d P:%d Bat:%d\n",
      incomingData.throttle,
      incomingData.roll,
      incomingData.pitch,
      incomingData.battery);

    // Set throttle directly
    throttleServo.writeMicroseconds(incomingData.throttle);

    // Setpoint mapping
    rollSetpoint = map(incomingData.roll, -100, 100, -30, 30);
    pitchSetpoint = map(incomingData.pitch, -100, 100, -30, 30);
  }

  updateStabilizer();
}
