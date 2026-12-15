// FT Versa Wing - transmitter (hand-held ESP32)
//
// Reads two analog joysticks and sends throttle, roll and pitch to the
// aircraft over an nRF24L01 radio.
//
// The throttle stick springs back to the centre, so only one half of its
// travel is used: centre (or the other half) = motor off, pushing the stick
// = more power. Letting go of the stick therefore always cuts the motor.

#include <SPI.h>
#include <RF24.h>

// ---------------------------------------------------------------------------
// Pins
// ---------------------------------------------------------------------------
constexpr uint8_t kPinRadioCe = 4;
constexpr uint8_t kPinRadioCsn = 5;
constexpr uint8_t kPinThrottleStick = 34;  // left stick, X axis
constexpr uint8_t kPinRollStick = 32;      // right stick, X axis
constexpr uint8_t kPinPitchStick = 33;     // right stick, Y axis
// Joystick push buttons on pins 25 (left) and 26 (right) are wired but not
// used yet.

// ---------------------------------------------------------------------------
// Settings
// ---------------------------------------------------------------------------
constexpr uint32_t kSendPeriodMs = 20;     // 50 Hz
constexpr uint32_t kPrintPeriodMs = 500;   // serial status rate
constexpr int kAdcMax = 4095;              // 12-bit ADC
constexpr int kStickDeadband = 80;         // ADC counts around the centre
constexpr int kCalibrationSamples = 64;
constexpr int kMaxCentreError = 400;       // ADC counts from mid-range

// Flip these if a stick works the wrong way round.
constexpr bool kInvertThrottle = false;    // false: higher ADC = more power
constexpr bool kInvertRoll = false;
constexpr bool kInvertPitch = false;

// Radio settings must match the receiver.
constexpr uint8_t kRadioChannel = 108;
const byte kRadioAddress[6] = "00001";

// ---------------------------------------------------------------------------
// Packet - must stay identical to the copy in firmware/rx/rx.ino
// ---------------------------------------------------------------------------
struct __attribute__((packed)) ControlPacket {
  int16_t throttle_us;  // ESC pulse, 1000 (off) to 2000 (full) us
  int8_t roll;          // -100 (full left) to 100 (full right)
  int8_t pitch;         // -100 to 100, direction set by kInvertPitch (TX)
  uint8_t battery;      // reserved, always 100 for now
  int8_t rssi;          // reserved, always 0 for now
};
static_assert(sizeof(ControlPacket) == 6, "packet layout changed");

RF24 radio(kPinRadioCe, kPinRadioCsn);

// Stick readings at rest, measured at power-up.
int throttle_centre = kAdcMax / 2;
int roll_centre = kAdcMax / 2;
int pitch_centre = kAdcMax / 2;

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

// Average several readings of one pin to get its rest position.
int readCentre(uint8_t pin) {
  long sum = 0;
  for (int i = 0; i < kCalibrationSamples; ++i) {
    sum += analogRead(pin);
    delay(2);
  }
  return sum / kCalibrationSamples;
}

// A released stick rests near the middle of the ADC range. Anything else means
// it was held during calibration (or is not connected).
bool centreIsPlausible(int centre) {
  return abs(centre - kAdcMax / 2) <= kMaxCentreError;
}

// Signed stick deflection from its centre, scaled to -1.0 ... 1.0,
// with a deadband so a released stick reads exactly 0.
float stickDeflection(int raw, int centre, bool invert) {
  int offset = raw - centre;
  if (abs(offset) <= kStickDeadband) {
    return 0.0f;
  }
  // Each side of the centre has its own travel, because the centre is
  // rarely exactly in the middle of the ADC range.
  float travel = (offset > 0) ? (kAdcMax - centre) : centre;
  float value = (offset - (offset > 0 ? kStickDeadband : -kStickDeadband)) /
                (travel - kStickDeadband);
  value = constrain(value, -1.0f, 1.0f);
  return invert ? -value : value;
}

// ---------------------------------------------------------------------------
// Arduino entry points
// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  analogReadResolution(12);

  // Do not transmit until every stick is released. If a held throttle stick
  // were accepted as "centre", letting go of it would start the motor.
  while (true) {
    throttle_centre = readCentre(kPinThrottleStick);
    roll_centre = readCentre(kPinRollStick);
    pitch_centre = readCentre(kPinPitchStick);
    Serial.printf("Stick centres: throttle %d, roll %d, pitch %d\n",
                  throttle_centre, roll_centre, pitch_centre);
    if (centreIsPlausible(throttle_centre) && centreIsPlausible(roll_centre) &&
        centreIsPlausible(pitch_centre)) {
      break;
    }
    Serial.println("Release both sticks to finish calibration");
    delay(500);
  }

  if (!radio.begin()) {
    Serial.println("ERROR: nRF24L01 not responding, check wiring");
    while (true) {
      delay(1000);
    }
  }
  radio.setPALevel(RF24_PA_MAX);
  radio.setDataRate(RF24_1MBPS);
  radio.setChannel(kRadioChannel);
  radio.openWritingPipe(kRadioAddress);
  radio.stopListening();  // transmitter

  Serial.println("Radio ready, transmitting");
}

void loop() {
  static uint32_t last_send_ms = 0;
  static uint32_t last_print_ms = 0;
  static uint32_t sent = 0;
  static uint32_t failed = 0;

  uint32_t now = millis();
  if (now - last_send_ms < kSendPeriodMs) {
    return;
  }
  last_send_ms = now;

  // Throttle: only the positive half of the stick travel counts.
  float throttle = stickDeflection(analogRead(kPinThrottleStick),
                                   throttle_centre, kInvertThrottle);
  throttle = max(throttle, 0.0f);

  ControlPacket packet;
  packet.throttle_us = 1000 + static_cast<int16_t>(throttle * 1000.0f);
  packet.roll = static_cast<int8_t>(
      100.0f * stickDeflection(analogRead(kPinRollStick), roll_centre,
                               kInvertRoll));
  packet.pitch = static_cast<int8_t>(
      100.0f * stickDeflection(analogRead(kPinPitchStick), pitch_centre,
                               kInvertPitch));
  packet.battery = 100;
  packet.rssi = 0;

  if (radio.write(&packet, sizeof(packet))) {
    ++sent;
  } else {
    ++failed;  // no acknowledgement from the receiver
  }

  if (now - last_print_ms >= kPrintPeriodMs) {
    last_print_ms = now;
    Serial.printf("T:%d R:%d P:%d  sent:%lu failed:%lu\n", packet.throttle_us,
                  packet.roll, packet.pitch, static_cast<unsigned long>(sent),
                  static_cast<unsigned long>(failed));
  }
}
