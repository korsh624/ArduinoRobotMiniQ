// ====================================
// MOTOR SHIELD iArduino
// ====================================

const byte H1 = 7;
const byte E1 = 6;
const byte E2 = 5;
const byte H2 = 4;

// ====================================
// ДАТЧИКИ ЛИНИИ
// ====================================

const byte LEFT_AO  = A1;
const byte RIGHT_AO = A2;

const byte LEFT_DO  = 2; // INT0
const byte RIGHT_DO = 3; // INT1

const byte BLACK = LOW;

const byte LEFT_FORWARD  = HIGH;
const byte RIGHT_FORWARD = HIGH;

// ====================================
// НАСТРОЙКИ PD-РЕГУЛЯТОРА
// ====================================

const float KP = 0.20;
const float KD = 0.002;

const int BASE_SPEED = 130;
const int CROSS_SPEED = 110;
const int MAX_SPEED = 255;

// Период регулятора, мс
const unsigned long PERIOD = 10;

// Коэффициент фильтрации производной
const float ALPHA = 0.3;

int previousError = 0;
float filteredD = 0;

bool firstPD = true;

unsigned long lastPDTime = 0;

// ====================================
// КАЛИБРОВКА ДАТЧИКОВ
// ====================================

const int LEFT_WHITE  = 100;
const int LEFT_BLACK  = 900;

const int RIGHT_WHITE = 100;
const int RIGHT_BLACK = 900;

// ====================================
// ПЕРЕКРЕСТКИ
// ====================================

// 0 - без остановки
const int TARGET = 5;

volatile unsigned long crossings = 0;
volatile bool onCrossing = false;
volatile bool crossingLock = false;

unsigned long lastCount = 0;
unsigned long clearTime = 0;

bool clearing = false;

const unsigned long CLEAR_DELAY = 60;

// ====================================
// АППАРАТНЫЕ ПРЕРЫВАНИЯ
// ====================================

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

// ====================================
// УПРАВЛЕНИЕ ДВИГАТЕЛЯМИ
// ====================================

void motors(int left, int right) {

  left = constrain(left, -MAX_SPEED, MAX_SPEED);
  right = constrain(right, -MAX_SPEED, MAX_SPEED);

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

// ====================================
// ЧТЕНИЕ АНАЛОГОВЫХ ДАТЧИКОВ
// ====================================

int readLine(byte pin, int white, int black) {

  int value = analogRead(pin);

  value = map(value, white, black, 0, 1000);

  return constrain(value, 0, 1000);
}

// ====================================
// СБРОС PD-РЕГУЛЯТОРА
// ====================================

void resetPD() {

  firstPD = true;
  filteredD = 0;
  lastPDTime = millis();
}

// ====================================
// PD-РЕГУЛЯТОР
// ====================================

void followLine() {

  unsigned long now = millis();
  unsigned long elapsed = now - lastPDTime;

  if (elapsed < PERIOD) {
    return;
  }

  lastPDTime = now;

  // Время в секундах
  float dt = elapsed / 1000.0;

  int left = readLine(
    LEFT_AO, LEFT_WHITE, LEFT_BLACK
  );

  int right = readLine(
    RIGHT_AO, RIGHT_WHITE, RIGHT_BLACK
  );

  // Текущая ошибка
  int error = left - right;

  // P-составляющая
  float P = KP * error;

  // Скорость изменения ошибки
  float derivative = 0;

  if (!firstPD) {
    derivative = (error - previousError) / dt;
  }

  firstPD = false;

  // Фильтрация производной
  filteredD = ALPHA * derivative
            + (1.0 - ALPHA) * filteredD;

  // D-составляющая
  float D = KD * filteredD;

  // Итоговая коррекция
  int correction = P + D;

  correction = constrain(
    correction, -MAX_SPEED, MAX_SPEED
  );

  int leftSpeed = BASE_SPEED - correction;
  int rightSpeed = BASE_SPEED + correction;

  motors(leftSpeed, rightSpeed);

  // Запоминаем ошибку
  previousError = error;
}

// ====================================
// SETUP
// ====================================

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

  // Не считаем стартовую полосу
  onCrossing =
    digitalRead(LEFT_DO) == BLACK &&
    digitalRead(RIGHT_DO) == BLACK;

  crossingLock = onCrossing;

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

  resetPD();

  Serial.println("Robot started");
}

// ====================================
// LOOP
// ====================================

void loop() {

  unsigned long count;
  bool cross;

  // Атомарное чтение переменных
  noInterrupts();

  count = crossings;
  cross = onCrossing;

  interrupts();

  // Вывод количества перекрестков
  if (count != lastCount) {

    lastCount = count;

    Serial.print("Crossing: ");
    Serial.println(count);
  }

  // Остановка на заданном перекрестке
  if (TARGET > 0 && count >= TARGET) {

    stopMotors();
    return;
  }

  // Разблокировка счетчика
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

  // Проезд перекрестка прямо
  if (cross) {

    motors(CROSS_SPEED, CROSS_SPEED);

    resetPD();

    return;
  }

  // Движение по линии
  followLine();
}
