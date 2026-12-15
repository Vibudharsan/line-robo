#include <Arduino.h>

// USB-only test for the classic 16 MHz Arduino Nano. Keeps the motor driver disabled.
constexpr uint8_t sensorPins[] = {A0, A1, A2, A3, A4, A5, A6, A7};
constexpr uint8_t sensorCount = sizeof(sensorPins) / sizeof(sensorPins[0]);
constexpr uint8_t sampleCount = 32;
constexpr uint8_t normalPrescaler = 0x07; // 16 MHz / 128 = 125 kHz
constexpr uint8_t fastPrescaler = 0x05;   // 16 MHz / 32 = 500 kHz
constexpr int minimumContrast = 25;      // Matches Meshmerize Settings.h.

struct Readings {
  int normal[sensorCount];
  int fast[sensorCount];
};

Readings white;
bool whiteCaptured = false;

void captureAtSpeed(int *values, uint8_t prescaler) {
  ADCSRA = (ADCSRA & ~0x07) | prescaler;
  for (uint8_t channel = 0; channel < sensorCount; ++channel) {
    const uint8_t pin = sensorPins[channel];
    (void)analogRead(pin); // Allow the ADC input to settle after changing channels.
    long sum = 0;
    for (uint8_t sample = 0; sample < sampleCount; ++sample) {
      sum += analogRead(pin);
    }
    values[channel] = sum / sampleCount;
  }
}

void capture(Readings &values) {
  captureAtSpeed(values.normal, normalPrescaler);
  captureAtSpeed(values.fast, fastPrescaler);
  ADCSRA = (ADCSRA & ~0x07) | normalPrescaler;
}

void printComparison(int whiteValue, int blackValue) {
  const int contrast = abs(whiteValue - blackValue);
  Serial.print(whiteValue);
  Serial.print('\t');
  Serial.print(blackValue);
  Serial.print('\t');
  Serial.print(contrast);
  Serial.print(contrast < minimumContrast ? F(" LOW") : F(" OK"));
}

void setup() {
  pinMode(4, OUTPUT); // Driver STBY
  digitalWrite(4, LOW);
  Serial.begin(115200);
  Serial.println(F("Sensor check. Leave motor power disconnected."));
  Serial.println(F("Cover all 8 sensors with white and send w. Swap to black at the same height and send b."));
}

void loop() {
  if (!Serial.available()) return;
  const char command = Serial.read();
  if (command == 'w') {
    capture(white);
    whiteCaptured = true;
    Serial.println(F("White saved for both speeds. Place black under all 8 sensors and send b."));
  } else if (command == 'b') {
    if (!whiteCaptured) {
      Serial.println(F("Send w over white first."));
      return;
    }
    Readings black;
    capture(black);
    Serial.print(F("Each channel needs a difference of at least "));
    Serial.print(minimumContrast);
    Serial.println('.');
    Serial.println(F("Pin\t125k W\t125k B\t125k Diff\t500k W\t500k B\t500k Diff"));
    for (uint8_t channel = 0; channel < sensorCount; ++channel) {
      Serial.print('A');
      Serial.print(channel);
      Serial.print('\t');
      printComparison(white.normal[channel], black.normal[channel]);
      Serial.print('\t');
      printComparison(white.fast[channel], black.fast[channel]);
      Serial.println();
    }
  }
}
