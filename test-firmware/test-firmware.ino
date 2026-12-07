#include <Servo.h>

const uint8_t PIN_TRIG   = 2;
const uint8_t PIN_ECHO   = 3;
const uint8_t PIN_SERVO  = 6;
const uint8_t PIN_BUZZER = 11;
const uint8_t PIN_RED    = 10;
const uint8_t PIN_GREEN  = 9;
const uint8_t PIN_BLUE   = 8;

// Зміни на true, якщо RGB LED зі спільним анодом (+)
const bool COMMON_ANODE = false;

Servo gateServo;
unsigned long lastMeasureMs = 0;

void setRgb(bool r, bool g, bool b) {
  if (COMMON_ANODE) {
    digitalWrite(PIN_RED,   r ? LOW : HIGH);
    digitalWrite(PIN_GREEN, g ? LOW : HIGH);
    digitalWrite(PIN_BLUE,  b ? LOW : HIGH);
  } else {
    digitalWrite(PIN_RED,   r ? HIGH : LOW);
    digitalWrite(PIN_GREEN, g ? HIGH : LOW);
    digitalWrite(PIN_BLUE,  b ? HIGH : LOW);
  }
}

void beepShort(unsigned int freq = 1800, unsigned long durationMs = 120) {
  tone(PIN_BUZZER, freq, durationMs);
  delay(durationMs + 40);
  noTone(PIN_BUZZER);
}

long readDistanceCm() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);

  unsigned long duration = pulseIn(PIN_ECHO, HIGH, 30000UL);
  if (duration == 0) {
    return -1;
  }
  return (long)(duration * 0.0343 / 2.0);
}

void setGateOpen(bool open) {
  if (open) {
    gateServo.write(90);
    setRgb(false, true, false); // зелений
    beepShort(2000, 100);
    Serial.println("GATE: OPEN");
  } else {
    gateServo.write(0);
    setRgb(true, false, false); // червоний
    beepShort(1200, 100);
    Serial.println("GATE: CLOSED");
  }
}

void setup() {
  Serial.begin(9600);

  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_RED, OUTPUT);
  pinMode(PIN_GREEN, OUTPUT);
  pinMode(PIN_BLUE, OUTPUT);

  setRgb(false, false, false);
  gateServo.attach(PIN_SERVO);
  gateServo.write(0);

  Serial.println("=== SELF-TEST START ===");

  // 1. Тест RGB LED
  Serial.println("Test RGB: RED");
  setRgb(true, false, false);
  delay(500);

  Serial.println("Test RGB: GREEN");
  setRgb(false, true, false);
  delay(500);

  Serial.println("Test RGB: BLUE");
  setRgb(false, false, true);
  delay(500);

  setRgb(false, false, false);
  delay(200);

  // 2. Тест зумера
  Serial.println("Test BUZZER");
  beepShort(1600, 150);

  // 3. Тест сервопривода
  Serial.println("Test SERVO -> 90 deg");
  gateServo.write(90);
  delay(800);
  Serial.println("Test SERVO -> 0 deg");
  gateServo.write(0);
  delay(600);

  setRgb(true, false, false); // початковий стан: закрито (червоний)
  Serial.println("=== SELF-TEST DONE. Send 'open' or 'close' via Serial ===");
}

void loop() {
  if (Serial.available() > 0) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    cmd.toLowerCase();

    if (cmd == "open") {
      setGateOpen(true);
    } else if (cmd == "close") {
      setGateOpen(false);
    }
  }

  unsigned long now = millis();
  if (now - lastMeasureMs >= 1000) {
    lastMeasureMs = now;
    long dist = readDistanceCm();
    Serial.print("DIST_CM: ");
    Serial.println(dist);
  }
}