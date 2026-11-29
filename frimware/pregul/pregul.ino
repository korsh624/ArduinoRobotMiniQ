// =============================
// MOTOR SHIELD iArduino
// =============================

const byte H1 = 7;
const byte E1 = 6;
const byte E2 = 5;
const byte H2 = 4;

// =============================
// ДАТЧИКИ ЛИНИИ
// =============================

const byte LEFT_AO  = A1;
const byte RIGHT_AO = A2;

const byte LEFT_DO  = 2; // INT0
const byte RIGHT_DO = 3; // INT1

// Цифровой уровень на черной линии
const byte BLACK = LOW;

// Направление двигателей вперед
const byte LEFT_FORWARD  = HIGH;
const byte RIGHT_FORWARD = HIGH;

// =============================
// НАСТРОЙКИ ДВИЖЕНИЯ
// =============================

const int BASE_SPEED = 130;
const int CROSS_SPEED = 110;
const float KP = 0.35;

// Калибровочные значения AO
const int LEFT_WHITE  = 100;
const int LEFT_BLACK  = 900;

const int RIGHT_WHITE = 100;
const int RIGHT_BLACK = 900;

// Остановка на 5-м перекрестке
// 0 - движение без остановки
const int TARGET = 5;

// =============================
// ПЕРЕМЕННЫЕ ПРЕРЫВАНИЙ
// =============================

volatile unsigned long crossings = 0;
volatile bool onCrossing = false;
volatile bool crossingLock = false;

unsigned long clearTime = 0;
unsigned long lastCount = 0;

bool clearing = false;

const unsigned long CLEAR_DELAY = 60;

// =============================
// ОБРАБОТЧИК ПРЕРЫВАНИЯ
// =============================

void lineInterrupt() {

  bool leftBlack =
    digitalRead(LEFT_DO) == BLACK;

  bool rightBlack =
    digitalRead(RIGHT_DO) == BLACK;

  onCrossing = leftBlack && rightBlack;

  if (onCrossing && !crossingLock) {

    crossings++;
    crossingLock = true;

  }
}

// =============================
// УПРАВЛЕНИЕ ДВИГАТЕЛЯМИ
// =============================

void motors(int left, int right) {

  left = constrain(left, -255, 255);
  right = constrain(right, -255, 255);

  digitalWrite(H1, left >= 0 ?
               LEFT_FORWARD : !LEFT_FORWARD);

  digitalWrite(H2, right >= 0 ?
               RIGHT_FORWARD : !RIGHT_FORWARD);

  analogWrite(E1, abs(left));
  analogWrite(E2, abs(right));
}

void stopMotors() {
  analogWrite(E1, 0);
  analogWrite(E2, 0);
}

// =============================
// НОРМАЛИЗАЦИЯ ДАТЧИКОВ
// =============================

int readLine(byte pin, int white, int black) {

  int value = analogRead(pin);

  value = map(value, white, black, 0, 1000);

  return constrain(value, 0, 1000);
}

// =============================
// НАСТРОЙКА
// =============================

void setup() {

  Serial.begin(115200);

  pinMode(H1, OUTPUT);
  pinMode(E1, OUTPUT);
  pinMode(H2, OUTPUT);
  pinMode(E2, OUTPUT);

  pinMode(LEFT_DO, INPUT_PULLUP);
  pinMode(RIGHT_DO, INPUT_PULLUP);

  stopMotors();

  delay(2000);

  // Не считаем стартовую черную полосу
  onCrossing =
    digitalRead(LEFT_DO) == BLACK &&
    digitalRead(RIGHT_DO) == BLACK;

  crossingLock = onCrossing;

  // Аппаратные прерывания INT0 и INT1
  attachInterrupt(
    digitalPinToInterrupt(LEFT_DO),
    lineInterrupt,
    CHANGE
  );

  attachInterrupt(
    digitalPinToInterrupt(RIGHT_DO),
    lineInterrupt,
    CHANGE
  );

  Serial.println("Robot started");
}

// =============================
// ОСНОВНАЯ ПРОГРАММА
// =============================

void loop() {

  unsigned long count;
  bool cross;

  // Безопасное чтение общих переменных
  noInterrupts();

  count = crossings;
  cross = onCrossing;

  interrupts();

  // Вывод номера перекрестка
  if (count != lastCount) {

    lastCount = count;

    Serial.print("Crossing: ");
    Serial.println(count);
  }

  // Остановка на нужном перекрестке
  if (TARGET > 0 && count >= TARGET) {

    stopMotors();
    return;
  }

  // Разблокировка счетчика только после
  // устойчивого выхода с перекрестка

  if (digitalRead(LEFT_DO) != BLACK &&
      digitalRead(RIGHT_DO) != BLACK) {

    if (!clearing) {
      clearTime = millis();
      clearing = true;
    }

    if (millis() - clearTime >= CLEAR_DELAY) {

      noInterrupts();

      if (digitalRead(LEFT_DO) != BLACK &&
          digitalRead(RIGHT_DO) != BLACK) {

        crossingLock = false;
      }

      interrupts();
    }

  } else {
    clearing = false;
  }

  // Перекресток проезжаем прямо
  if (cross) {

    motors(CROSS_SPEED, CROSS_SPEED);
    return;
  }

  // Читаем аналоговые датчики
  int left = readLine(
    LEFT_AO, LEFT_WHITE, LEFT_BLACK
  );

  int right = readLine(
    RIGHT_AO, RIGHT_WHITE, RIGHT_BLACK
  );

  // Пропорциональный регулятор
  int error = left - right;

  int correction = KP * error;

  int leftSpeed = BASE_SPEED - correction;
  int rightSpeed = BASE_SPEED + correction;

  motors(leftSpeed, rightSpeed);
}
