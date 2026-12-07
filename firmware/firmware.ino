#include <Servo.h>

// ============================================================================
// ГЛОБАЛЬНІ НАЛАШТУВАННЯ (легко редагувати під свій макет)
// ============================================================================

// --- Піни підключення ---
const uint8_t PIN_TRIG   = 2;
const uint8_t PIN_ECHO   = 3;
const uint8_t PIN_SERVO  = 6;
const uint8_t PIN_BUZZER = 11;
const uint8_t PIN_RED    = 10;
const uint8_t PIN_GREEN  = 9;
const uint8_t PIN_BLUE   = 8;

// Полярність RGB LED: false = спільний катод (-), true = спільний анод (+)
const bool COMMON_ANODE = false;

// --- Зв'язок по Serial ---
const unsigned long SERIAL_BAUD = 9600;

// --- Сервопривід (шлагбаум) ---
const int SERVO_CLOSED_ANGLE = 130;           // Кут закритого шлагбаума
const int SERVO_OPEN_ANGLE   = 30;          // Кут відкритого шлагбаума
const int SERVO_STEP_DEG     = 2;           // Крок плавного руху (градусів)
const unsigned long SERVO_STEP_INTERVAL_MS = 22; // Пауза між кроками (мс)

// --- Ультразвуковий датчик HC-SR04 (контроль зони під шлагбаумом) ---
const int OBSTACLE_THRESHOLD_CM            = 5;     // Поріг спрацювання (см)
const unsigned long SENSOR_INTERVAL_MS     = 80;     // Період опитування (мс)
const unsigned long SENSOR_TIMEOUT_US      = 12000UL;// Таймаут echo (~200 см)
const uint8_t SENSOR_DEBOUNCE_COUNT        = 2;      // Підтверджень поспіль
const unsigned long DIST_REPORT_INTERVAL_MS = 500;   // Період відправки DIST у Serial

// --- Таймаути та тривалості протоколів ---
const unsigned long WAIT_CLEAR_MS          = 3000;   // Стан 7: очікування чистої зони (3 с)
const unsigned long OPEN_NO_CAR_TIMEOUT_MS = 15000;  // Стан 6: автозакриття, якщо авто не заїхало (0 = вимкнено)
const unsigned long DENY_DURATION_MS       = 3000;   // Стан 4: тривалість індикації відмови
const unsigned long OBSTACLE_HOLD_MS       = 1500;   // Стан 9: мін. час аварійної індикації
const unsigned long RECOGNIZING_TIMEOUT_MS = 0;      // Стан 2: таймаут розпізнавання (0 = чекати без ліміту)

// --- Періоди мигання LED (мс) ---
const unsigned long BLINK_SLOW_MS = 400;    // RECOGNIZING, FORCE_OPEN, FORCE_CLOSE
const unsigned long BLINK_MED_MS  = 250;    // ACCESS_DENIED, OPENING
const unsigned long BLINK_FAST_MS = 120;    // OBSTACLE (аварійний)

// --- Частоти зумера (Гц) ---
const unsigned int FREQ_ALLOW      = 2000;
const unsigned int FREQ_CLOSE      = 1200;
const unsigned int FREQ_UNKNOWN    = 1500;
const unsigned int FREQ_DENY       = 550;
const unsigned int FREQ_ALARM_HIGH = 2400;
const unsigned int FREQ_ALARM_LOW  = 900;

// ============================================================================
// СТАНИ АВТОМАТА (FSM)
// ============================================================================

enum GateState {
  STATE_IDLE,          // 1. Очікування (LED вимкнено)
  STATE_RECOGNIZING,   // 2. Розпізнавання камерою (жовтий мигає)
  STATE_MANUAL_REVIEW, // 3. Номер не розпізнано, чекає охоронця (синій постійний)
  STATE_ACCESS_DENIED, // 4. Відмова у доступі (червоний мигає + зумер)
  STATE_OPENING,       // 5. Шлагбаум відкривається (зелений мигає)
  STATE_OPEN,          // 6. Відкрито, чекає проїзд авто (зелений постійний)
  STATE_WAIT_CLEAR,    // 7. Перевірка чистої зони 3 с (жовтий постійний)
  STATE_CLOSING,       // 8. Шлагбаум закривається (червоний постійний)
  STATE_OBSTACLE,      // 9. Перешкода при закритті (фіолетовий швидко мигає + тривога)
  STATE_FORCE_OPEN,    // 10. Ручна фіксація відкритим (зелений <-> синій)
  STATE_FORCE_CLOSE    // 11. Ручне закриття/блокування (червоний <-> синій)
};

// ============================================================================
// ВНУТРІШНІ ЗМІННІ
// ============================================================================

Servo gateServo;
GateState currentState = STATE_IDLE;
unsigned long stateEnterMs = 0;

// Позиція сервопривода
int currentAngle = SERVO_CLOSED_ANGLE;
int targetAngle  = SERVO_CLOSED_ANGLE;
unsigned long lastServoStepMs = 0;

// Стан датчика відстані
long lastDistanceCm = -1;
bool objectPresent = false;
uint8_t presentStreak = 0;
uint8_t clearStreak = 0;
unsigned long lastSensorMs = 0;
unsigned long lastDistReportMs = 0;

// Прапорці проїзду
bool carSeenUnderGate = false;
unsigned long clearStartMs = 0;
bool waitResetNotified = false;

// Стан мигання LED
bool blinkPhase = false;
unsigned long lastBlinkMs = 0;

// Неблокуючий секвенсор зумера
struct BeepStep {
  unsigned int freq;      // 0 = пауза
  unsigned long duration; // мс
};
const uint8_t MAX_BEEP_STEPS = 6;
BeepStep beepQueue[MAX_BEEP_STEPS];
uint8_t beepCount = 0;
uint8_t beepIndex = 0;
unsigned long beepStepStartMs = 0;

// Буфер Serial
char serialBuf[64];
uint8_t serialBufLen = 0;

// ============================================================================
// ДОПОМІЖНІ ФУНКЦІЇ: НАЗВИ СТАНІВ, LED, ЗУМЕР
// ============================================================================

const char* stateToString(GateState st) {
  switch (st) {
    case STATE_IDLE:          return "IDLE";
    case STATE_RECOGNIZING:   return "RECOGNIZING";
    case STATE_MANUAL_REVIEW: return "MANUAL_REVIEW";
    case STATE_ACCESS_DENIED: return "ACCESS_DENIED";
    case STATE_OPENING:       return "OPENING";
    case STATE_OPEN:          return "OPEN";
    case STATE_WAIT_CLEAR:    return "WAIT_CLEAR";
    case STATE_CLOSING:       return "CLOSING";
    case STATE_OBSTACLE:      return "OBSTACLE";
    case STATE_FORCE_OPEN:    return "FORCE_OPEN";
    case STATE_FORCE_CLOSE:   return "FORCE_CLOSE";
    default:                  return "UNKNOWN";
  }
}

// Використовуємо виключно digitalWrite (без конфлікту з Timer1 від Servo.h)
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

void startBeepPattern(const BeepStep* steps, uint8_t count) {
  if (count == 0) {
    noTone(PIN_BUZZER);
    beepCount = 0;
    return;
  }
  if (count > MAX_BEEP_STEPS) count = MAX_BEEP_STEPS;
  for (uint8_t i = 0; i < count; i++) {
    beepQueue[i] = steps[i];
  }
  beepCount = count;
  beepIndex = 0;
  beepStepStartMs = millis();

  if (beepQueue[0].freq > 0) {
    tone(PIN_BUZZER, beepQueue[0].freq);
  } else {
    noTone(PIN_BUZZER);
  }
}

void updateBuzzer(unsigned long now) {
  if (beepCount == 0) return;
  if (now - beepStepStartMs >= beepQueue[beepIndex].duration) {
    beepIndex++;
    if (beepIndex >= beepCount) {
      noTone(PIN_BUZZER);
      beepCount = 0;
      return;
    }
    beepStepStartMs = now;
    if (beepQueue[beepIndex].freq > 0) {
      tone(PIN_BUZZER, beepQueue[beepIndex].freq);
    } else {
      noTone(PIN_BUZZER);
    }
  }
}

// Готові звукові сигнали
void playBeepAllow() {
  const BeepStep p[] = { {FREQ_ALLOW, 140} };
  startBeepPattern(p, 1);
}

void playBeepClose() {
  const BeepStep p[] = { {FREQ_CLOSE, 180} };
  startBeepPattern(p, 1);
}

void playBeepUnknown() {
  const BeepStep p[] = {
    {FREQ_UNKNOWN, 110}, {0, 80}, {FREQ_UNKNOWN, 110}
  };
  startBeepPattern(p, 3);
}

void playBeepDeny() {
  const BeepStep p[] = {
    {FREQ_DENY, 200}, {0, 100}, {FREQ_DENY, 200}, {0, 100}, {FREQ_DENY, 350}
  };
  startBeepPattern(p, 5);
}

void playBeepAlarm() {
  const BeepStep p[] = {
    {FREQ_ALARM_HIGH, 120}, {FREQ_ALARM_LOW, 120},
    {FREQ_ALARM_HIGH, 120}, {FREQ_ALARM_LOW, 120},
    {FREQ_ALARM_HIGH, 160}
  };
  startBeepPattern(p, 5);
}

// ============================================================================
// КЕРУВАННЯ ПЕРЕХОДАМИ СТАНІВ
// ============================================================================

void reportStatus() {
  Serial.print("STATE:");
  Serial.println(stateToString(currentState));
  Serial.print("DIST:");
  Serial.println(lastDistanceCm);
}

void enterState(GateState nextState, bool fromObstacle = false) {
  currentState = nextState;
  stateEnterMs = millis();
  blinkPhase = true;
  lastBlinkMs = stateEnterMs;

  Serial.print("STATE:");
  Serial.println(stateToString(currentState));

  switch (currentState) {
    case STATE_IDLE:
      targetAngle = SERVO_CLOSED_ANGLE;
      setRgb(false, false, false);
      break;

    case STATE_RECOGNIZING:
      targetAngle = SERVO_CLOSED_ANGLE;
      setRgb(true, true, false); // Жовтий
      break;

    case STATE_MANUAL_REVIEW:
      targetAngle = SERVO_CLOSED_ANGLE;
      setRgb(false, false, true); // Синій постійний
      playBeepUnknown();
      break;

    case STATE_ACCESS_DENIED:
      targetAngle = SERVO_CLOSED_ANGLE;
      setRgb(true, false, false); // Червоний мигає
      playBeepDeny();
      break;

    case STATE_OPENING:
      targetAngle = SERVO_OPEN_ANGLE;
      setRgb(false, true, false); // Зелений мигає
      playBeepAllow();
      break;

    case STATE_OPEN:
      targetAngle = SERVO_OPEN_ANGLE;
      setRgb(false, true, false); // Зелений постійний
      // Якщо повернулися з OBSTACLE або об'єкт вже під датчиком — вважаємо, що авто в зоні
      carSeenUnderGate = fromObstacle || objectPresent;
      break;

    case STATE_WAIT_CLEAR:
      targetAngle = SERVO_OPEN_ANGLE;
      setRgb(true, true, false); // Жовтий постійний
      clearStartMs = stateEnterMs;
      waitResetNotified = false;
      break;

    case STATE_CLOSING:
      targetAngle = SERVO_CLOSED_ANGLE;
      setRgb(true, false, false); // Червоний постійний
      playBeepClose();
      break;

    case STATE_OBSTACLE:
      targetAngle = SERVO_OPEN_ANGLE; // Негайний реверс стріли вгору
      setRgb(true, false, true);      // Фіолетовий швидко мигає
      playBeepAlarm();
      Serial.println("EVENT:OBSTACLE_DETECTED");
      break;

    case STATE_FORCE_OPEN:
      targetAngle = SERVO_OPEN_ANGLE;
      setRgb(false, true, false); // Зелений <-> Синій
      playBeepAllow();
      break;

    case STATE_FORCE_CLOSE:
      targetAngle = SERVO_CLOSED_ANGLE;
      setRgb(true, false, false); // Червоний <-> Синій
      playBeepClose();
      break;
  }
}

// ============================================================================
// ОНОВЛЕННЯ ПІДСИСТЕМ (ДАТЧИК, СЕРВО, LED, FSM, SERIAL)
// ============================================================================

long pingDistanceCm() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);

  unsigned long duration = pulseIn(PIN_ECHO, HIGH, SENSOR_TIMEOUT_US);
  if (duration == 0) {
    return -1;
  }
  return (long)(duration * 0.0343 / 2.0);
}

void updateSensor(unsigned long now) {
  if (now - lastSensorMs >= SENSOR_INTERVAL_MS) {
    lastSensorMs = now;
    lastDistanceCm = pingDistanceCm();

    bool rawHit = (lastDistanceCm > 0 && lastDistanceCm <= OBSTACLE_THRESHOLD_CM);
    if (rawHit) {
      presentStreak++;
      clearStreak = 0;
      if (presentStreak >= SENSOR_DEBOUNCE_COUNT) {
        objectPresent = true;
      }
    } else {
      clearStreak++;
      presentStreak = 0;
      if (clearStreak >= SENSOR_DEBOUNCE_COUNT) {
        objectPresent = false;
      }
    }
  }

  if (now - lastDistReportMs >= DIST_REPORT_INTERVAL_MS) {
    lastDistReportMs = now;
    Serial.print("DIST:");
    Serial.println(lastDistanceCm);
  }
}

void updateServo(unsigned long now) {
  if (currentAngle == targetAngle) return;
  if (now - lastServoStepMs < SERVO_STEP_INTERVAL_MS) return;
  lastServoStepMs = now;

  if (currentAngle < targetAngle) {
    currentAngle += SERVO_STEP_DEG;
    if (currentAngle > targetAngle) currentAngle = targetAngle;
  } else {
    currentAngle -= SERVO_STEP_DEG;
    if (currentAngle < targetAngle) currentAngle = targetAngle;
  }
  gateServo.write(currentAngle);
}

void updateLed(unsigned long now) {
  unsigned long interval = 0;

  switch (currentState) {
    case STATE_RECOGNIZING:
    case STATE_FORCE_OPEN:
    case STATE_FORCE_CLOSE:
      interval = BLINK_SLOW_MS;
      break;
    case STATE_ACCESS_DENIED:
    case STATE_OPENING:
      interval = BLINK_MED_MS;
      break;
    case STATE_OBSTACLE:
      interval = BLINK_FAST_MS;
      break;
    default:
      return; // Статичні стани вже виставлені в enterState()
  }

  if (now - lastBlinkMs < interval) return;
  lastBlinkMs = now;
  blinkPhase = !blinkPhase;

  switch (currentState) {
    case STATE_RECOGNIZING:
      setRgb(blinkPhase, blinkPhase, false); // Жовтий мигає
      break;
    case STATE_ACCESS_DENIED:
      setRgb(blinkPhase, false, false);      // Червоний мигає
      break;
    case STATE_OPENING:
      setRgb(false, blinkPhase, false);      // Зелений мигає
      break;
    case STATE_OBSTACLE:
      setRgb(blinkPhase, false, blinkPhase); // Фіолетовий швидко мигає
      break;
    case STATE_FORCE_OPEN:
      // Зелений <-> Синій
      if (blinkPhase) setRgb(false, true, false);
      else            setRgb(false, false, true);
      break;
    case STATE_FORCE_CLOSE:
      // Червоний <-> Синій
      if (blinkPhase) setRgb(true, false, false);
      else            setRgb(false, false, true);
      break;
    default:
      break;
  }
}

void updateFsm(unsigned long now) {
  switch (currentState) {
    case STATE_IDLE:
      // Камера ініціює розпізнавання через CMD:SCAN від бекенда
      break;

    case STATE_RECOGNIZING:
      if (RECOGNIZING_TIMEOUT_MS > 0 && (now - stateEnterMs >= RECOGNIZING_TIMEOUT_MS)) {
        Serial.println("EVENT:SCAN_TIMEOUT");
        enterState(STATE_IDLE);
      }
      break;

    case STATE_MANUAL_REVIEW:
      // Чекаємо рішення охоронця (CMD:ALLOW / CMD:DENY / CMD:RESET)
      break;

    case STATE_ACCESS_DENIED:
      if (now - stateEnterMs >= DENY_DURATION_MS) {
        enterState(STATE_IDLE);
      }
      break;

    case STATE_OPENING:
      if (currentAngle == SERVO_OPEN_ANGLE) {
        enterState(STATE_OPEN);
      }
      break;

    case STATE_OPEN:
      if (objectPresent) {
        if (!carSeenUnderGate) {
          carSeenUnderGate = true;
          Serial.println("EVENT:CAR_UNDER_GATE");
        }
      } else {
        if (carSeenUnderGate) {
          // Машина проїхала зону датчика -> починаємо 3-секундну перевірку
          enterState(STATE_WAIT_CLEAR);
        } else if (OPEN_NO_CAR_TIMEOUT_MS > 0 && (now - stateEnterMs >= OPEN_NO_CAR_TIMEOUT_MS)) {
          // Ніхто не заїхав за відведений час -> переходимо в попередження перед закриттям
          Serial.println("EVENT:PASS_TIMEOUT");
          enterState(STATE_WAIT_CLEAR);
        }
      }
      break;

    case STATE_WAIT_CLEAR:
      if (objectPresent) {
        clearStartMs = now;
        if (!waitResetNotified) {
          waitResetNotified = true;
          Serial.println("EVENT:WAIT_CLEAR_RESET");
        }
      } else {
        waitResetNotified = false;
        if (now - clearStartMs >= WAIT_CLEAR_MS) {
          enterState(STATE_CLOSING);
        }
      }
      break;

    case STATE_CLOSING:
      // Якщо стріла ще не дійшла до 0° і з'явилась перешкода -> аварійний реверс
      if (currentAngle > SERVO_CLOSED_ANGLE && objectPresent) {
        enterState(STATE_OBSTACLE);
        return;
      }
      if (currentAngle == SERVO_CLOSED_ANGLE) {
        Serial.println("EVENT:CAR_PASSED");
        enterState(STATE_IDLE);
      }
      break;

    case STATE_OBSTACLE:
      // Тримаємо тривогу, доки стріла не підніметься назад і не мине OBSTACLE_HOLD_MS
      if (currentAngle == SERVO_OPEN_ANGLE && (now - stateEnterMs >= OBSTACLE_HOLD_MS)) {
        enterState(STATE_OPEN, true);
      }
      break;

    case STATE_FORCE_OPEN:
      // Утримуємо відкритим до ручної команди FORCE_CLOSE або RESET
      break;

    case STATE_FORCE_CLOSE:
      // Під час опускання діє захист від перешкод
      if (currentAngle > SERVO_CLOSED_ANGLE && objectPresent) {
        enterState(STATE_OBSTACLE);
        return;
      }
      // Після досягнення 0° лишається у FORCE_CLOSE (червоний-синій) як заблокований стан
      break;
  }
}

void handleCommand(const char* cmd) {
  if (strcmp(cmd, "CMD:STATUS") == 0 || strcmp(cmd, "STATUS") == 0) {
    reportStatus();
    return;
  }

  if (strcmp(cmd, "CMD:SCAN") == 0 || strcmp(cmd, "SCAN") == 0) {
    if (currentAngle > SERVO_CLOSED_ANGLE) {
      Serial.println("EVENT:ERR_GATE_NOT_CLOSED");
    } else {
      enterState(STATE_RECOGNIZING);
    }
    return;
  }

  if (strcmp(cmd, "CMD:ALLOW") == 0 || strcmp(cmd, "ALLOW") == 0) {
    enterState(STATE_OPENING);
    return;
  }

  if (strcmp(cmd, "CMD:DENY") == 0 || strcmp(cmd, "DENY") == 0) {
    if (currentAngle > SERVO_CLOSED_ANGLE) {
      Serial.println("EVENT:ERR_GATE_NOT_CLOSED");
    } else {
      enterState(STATE_ACCESS_DENIED);
    }
    return;
  }

  if (strcmp(cmd, "CMD:UNKNOWN") == 0 || strcmp(cmd, "UNKNOWN") == 0) {
    if (currentAngle > SERVO_CLOSED_ANGLE) {
      Serial.println("EVENT:ERR_GATE_NOT_CLOSED");
    } else {
      enterState(STATE_MANUAL_REVIEW);
    }
    return;
  }

  if (strcmp(cmd, "CMD:FORCE_OPEN") == 0 || strcmp(cmd, "FORCE_OPEN") == 0) {
    enterState(STATE_FORCE_OPEN);
    return;
  }

  if (strcmp(cmd, "CMD:FORCE_CLOSE") == 0 || strcmp(cmd, "FORCE_CLOSE") == 0) {
    enterState(STATE_FORCE_CLOSE);
    return;
  }

  if (strcmp(cmd, "CMD:RESET") == 0 || strcmp(cmd, "RESET") == 0) {
    if (currentAngle > SERVO_CLOSED_ANGLE) {
      enterState(STATE_CLOSING);
    } else {
      enterState(STATE_IDLE);
    }
    return;
  }

  Serial.print("EVENT:UNKNOWN_CMD:");
  Serial.println(cmd);
}

void updateSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;

    if (c == '\n') {
      serialBuf[serialBufLen] = '\0';
      if (serialBufLen > 0) {
        // Приводимо до верхнього регістру
        for (uint8_t i = 0; i < serialBufLen; i++) {
          if (serialBuf[i] >= 'a' && serialBuf[i] <= 'z') {
            serialBuf[i] = serialBuf[i] - 'a' + 'A';
          }
        }
        handleCommand(serialBuf);
      }
      serialBufLen = 0;
    } else if (serialBufLen < sizeof(serialBuf) - 1) {
      serialBuf[serialBufLen++] = c;
    }
  }
}

// ============================================================================
// SETUP / LOOP
// ============================================================================

void setup() {
  Serial.begin(SERIAL_BAUD);

  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_RED, OUTPUT);
  pinMode(PIN_GREEN, OUTPUT);
  pinMode(PIN_BLUE, OUTPUT);

  setRgb(false, false, false);
  gateServo.attach(PIN_SERVO);
  gateServo.write(SERVO_CLOSED_ANGLE);
  currentAngle = SERVO_CLOSED_ANGLE;
  targetAngle = SERVO_CLOSED_ANGLE;

  Serial.println("EVENT:BOOT_READY");
  enterState(STATE_IDLE);
}

void loop() {
  unsigned long now = millis();
  updateSerial();
  updateSensor(now);
  updateFsm(now);
  updateServo(now);
  updateLed(now);
  updateBuzzer(now);
}