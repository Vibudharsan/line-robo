// Standalone Nano + TB6612FNG diagnostic for the 6 V replacement pair.
// Support the chassis so both wheels are clear. No sensor, route or EEPROM use.
// 9600 baud (USB Serial Monitor OR the Bluetooth UART). Send ? for help.
// a = A only, b = B only, f = both. One short pulse per command.
// A fresh D2 tap triggers both on release. D2 or x during a pulse stops it.
// LED on means the driver was commanded on. There is no rotation feedback.
// If a wheel buzzes or stalls, stop and inspect before trying again.
#include <Arduino.h>

constexpr uint8_t STBY = 4, BUTTON = 2;
constexpr uint8_t PWMA = 5, AIN1 = 7, AIN2 = 8;
constexpr uint8_t PWMB = 6, BIN1 = 9, BIN2 = 10;
constexpr uint8_t SPEED_PWM = 185;  // match ALT's lifted-wheel m test
constexpr unsigned PULSE_MS = 150, REST_MS = 600, DEBOUNCE_MS = 25;
bool active, armed, pressed, previousDown;
unsigned long changedAt, startedAt, stoppedAt;

void motorOff() {
  digitalWrite(STBY, LOW);
  analogWrite(PWMA, 0);
  analogWrite(PWMB, 0);
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);
  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, LOW);
  digitalWrite(LED_BUILTIN, LOW);
  active = false;
  armed = pressed = false;
  stoppedAt = millis();
}

void help() {
  Serial.println(F("MOTOR_CHECK 9600. Lift wheels. a=A b=B f/D2=both x=stop"));
  Serial.println(F("185 PWM 150 ms. LED=command only."));
}

void pulse(char cmd) {
  const bool a = cmd != 'b', b = cmd != 'a';
  // Configure raw channels in standby, using the motor_check forward polarity.
  digitalWrite(AIN1, a);
  digitalWrite(BIN1, b);
  analogWrite(PWMA, a ? SPEED_PWM : 0);
  analogWrite(PWMB, b ? SPEED_PWM : 0);
  startedAt = millis();
  active = true;
  armed = pressed = false;
  digitalWrite(LED_BUILTIN, HIGH);
  digitalWrite(STBY, HIGH);
  Serial.println(a && b ? F("ON A+B") : a ? F("ON A") : F("ON B"));
}

void setup() {
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, LOW);
  pinMode(PWMA, OUTPUT);
  pinMode(PWMB, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(BUTTON, INPUT_PULLUP);
  motorOff();
  previousDown = digitalRead(BUTTON) == LOW;
  Serial.begin(9600);
  help();
}

void loop() {
  const unsigned long now = millis();
  const bool down = digitalRead(BUTTON) == LOW;
  if (down != previousDown) {
    previousDown = down;
    changedAt = now;
  }
  const int cmd = Serial.available() ? Serial.read() : -1;
  if (active || cmd == 'x') {
    // Discard commands during a pulse. Never queue a second pulse.
    if (down || cmd == 'x' || now - startedAt >= PULSE_MS) {
      motorOff();
      Serial.println(F("OFF"));
    }
    return;
  }
  if (cmd == '?') { help(); return; }
  if (now - stoppedAt < REST_MS) return;
  if (now - changedAt >= DEBOUNCE_MS) {
    if (down && armed) pressed = true;
    if (!down && pressed) { pulse('f'); return; }
    if (!down) armed = true;
  }
  if (cmd == 'a' || cmd == 'b' || cmd == 'f') {
    if (!down && !pressed) pulse(char(cmd));
    else Serial.println(F("Release D2"));
  }
}

