#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>

// NRF24L01 pins
#define CE_PIN 4
#define CSN_PIN 5
RF24 radio(CE_PIN, CSN_PIN);

// === Joystick pins ===
#define JOY_LEFT_X   34
#define JOY_RIGHT_X  32
#define JOY_RIGHT_Y  33
#define JOY_LEFT_SW  25
#define JOY_RIGHT_SW 26

// === Define struct ===
struct ControlData {
  int16_t throttle;
  int8_t roll;
  int8_t pitch;
  uint8_t battery;
  int8_t rssi;  // Not used here
};

ControlData dataToSend;

const byte address[6] = "00001";  // 5-byte pipe address

void setup() {
  Serial.begin(115200);

  // Joystick pin setup
  pinMode(JOY_LEFT_SW, INPUT_PULLUP);
  pinMode(JOY_RIGHT_SW, INPUT_PULLUP);
  analogReadResolution(12);  // 0–4095 for ESP32

  // NRF24L01 setup
  if (!radio.begin()) {
    Serial.println("❌ NRF24L01 not responding.");
    while (1);
  }

  radio.setPALevel(RF24_PA_MAX);
  radio.setDataRate(RF24_1MBPS);
  radio.setChannel(108);
  radio.openWritingPipe(address);  // Transmit address
  radio.stopListening();           // Set as transmitter

  Serial.println("✅ NRF24L01 initialized and ready.");
}

void loop() {
  // Read joystick values
  int lx = analogRead(JOY_LEFT_X);
  int rx = analogRead(JOY_RIGHT_X);
  int ry = analogRead(JOY_RIGHT_Y);
  bool lsw = digitalRead(JOY_LEFT_SW) == LOW;
  bool rsw = digitalRead(JOY_RIGHT_SW) == LOW;

  // Map values to struct
  dataToSend.throttle = map(lx, 0, 4095, 1000, 2000);
  dataToSend.roll = map(rx, 0, 4095, -100, 100);
  dataToSend.pitch = map(ry, 0, 4095, -100, 100);
  dataToSend.battery = 100;  // Placeholder
  dataToSend.rssi = 0;       // Not used

  // Send data
  bool ok = radio.write(&dataToSend, sizeof(dataToSend));
  Serial.print("📤 Sent: ");
  Serial.println(ok ? "Success" : "Fail");

  delay(100);  // Adjust as needed
}
