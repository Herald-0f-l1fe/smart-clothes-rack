/*
 * AutoRack — v6: тест каретки на 28BYJ-48 / ULN2003 (Arduino Uno)
 * ==================================================================
 * Что делает:
 *   - при включении ждёт 2 с;
 *   - крутит 1000 шагов ВЛЕВО;
 *   - пауза 1 с;
 *   - крутит 1000 шагов ВПРАВО (ровно назад);
 *   - пауза 3 с — и всё повторяется по кругу.
 *
 * Всё неблокирующее: шаг генерируется по micros(), задержка между
 * фазами = CARRIAGE_STEP_DELAY_US. Serial не блокирует движение.
 *
 * Счётчик показывает, сколько шагов уже прошло в текущей фазе,
 * чтобы по логам видеть прогресс раз в секунду.
 *
 * ------------------------------------------------------------------
 * РАСПИНОВКА (как в терсте uno_all_components; IN4 перенесён на D9,
 * чтобы освободить D10 под серво в будущем):
 *   ULN2003 IN1 -> D5
 *   ULN2003 IN2 -> D6
 *   ULN2003 IN3 -> D7
 *   ULN2003 IN4 -> D9
 *   ULN2003 VCC -> 5 В
 *   ULN2003 GND -> GND (общий)
 *   28BYJ-48 4-pin разъём -> ULN2003 (стороной с ключом к разъёму)
 *
 * Если мотор дёргается/не едет — проверь:
 *   - общий GND;
 *   - VCC 5 В и достаточный ток (28BYJ-48 под нагрузкой ~250 мА);
 *   - порядок проводов в разъёме 28BYJ (в белом разъёме IN1..IN4 идут
 *     слева направо, если смотреть на контакты).
 *
 * Направление: если “влево” у тебя крутится вправо — поменяй местами
 * провода IN1/IN3 разъёма или поменяй знак в CAB_LEFT_STEPS.
 *
 * ------------------------------------------------------------------
 * Команды (Serial 9600):
 *   p  — состояние (шаги, фаза, направление)
 *   s  — стоп (остановить каретку, остаться в текущей фазе)
 *   r  — рестарт цикла (сначала 1000 влево)
 *   1  — только 1000 влево
 *   2  — только 1000 вправо
 *   a  — авто-цикл ВКЛ (по умолчанию)
 *   m  — авто-цикл ВЫКЛ (только ручные команды)
 *
 * Прошивка из папки v6:
 *   pio run -t upload
 *   pio device monitor
 */

#include <Arduino.h>

// ================== КОНСТАНТЫ ==================
static const long          CAB_LEFT_STEPS  = 3000;   // шагов влево
static const long          CAB_RIGHT_STEPS = 3000;   // шагов вправо
static const unsigned int  STEP_DELAY_US   = 2500;   // мкс между фазами (~400 шагов/с)
static const unsigned long PAUSE_MS        = 1000UL; // пауза между движениями
static const unsigned long LONG_PAUSE_MS   = 3000UL; // пауза перед повтором
static const unsigned long START_DELAY_MS  = 2000UL; // пауза после включения

// ================== ПИНЫ ==================
#define IN1  5
#define IN2  6
#define IN3  7
#define IN4  9

// 4-фазная последовательность (half-step, 8 фаз)
static const uint8_t CAB_SEQ[8][4] = {
  {1,0,0,0}, {1,1,0,0}, {0,1,0,0}, {0,1,1,0},
  {0,0,1,0}, {0,0,1,1}, {0,0,0,1}, {1,0,0,1}
};

// ================== СОСТОЯНИЕ ==================
enum Phase {
  PH_START,     // ждём START_DELAY_MS
  PH_LEFT,      // крутим влево
  PH_PAUSE_1,   // пауза после влево
  PH_RIGHT,     // крутим вправо
  PH_PAUSE_2,   // длинная пауза перед повтором
  PH_DONE       // авто-цикл выключен / стоп
};

Phase          phase        = PH_START;
unsigned long  phaseAtMs    = 0;
unsigned long  lastStepUs   = 0;
uint8_t        seqIdx       = 0;
long           stepsLeft    = 0;   // сколько шагов осталось в текущей фазе
long           stepsDone    = 0;   // сколько уже сделано в текущей фазе
bool           autoMode     = true;
unsigned long  lastLogMs    = 0;

long leftTotal = 0;  // суммарные шаги влево с момента старта
long rightTotal = 0; // суммарные шаги вправо

// ================== ХЕЛПЕРЫ ==================
void applySeq(uint8_t idx) {
  digitalWrite(IN1, CAB_SEQ[idx][0]);
  digitalWrite(IN2, CAB_SEQ[idx][1]);
  digitalWrite(IN3, CAB_SEQ[idx][2]);
  digitalWrite(IN4, CAB_SEQ[idx][3]);
}

void allPinsLow() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

// Начать движение на N шагов. dir = +1 (влево) / -1 (вправо).
void startMove(long steps, int dir) {
  stepsLeft  = steps * dir;   // знак хранит направление
  stepsDone  = 0;
  lastStepUs = micros();
}

const char* phaseName() {
  switch (phase) {
    case PH_START:   return "START";
    case PH_LEFT:    return "LEFT";
    case PH_PAUSE_1: return "PAUSE_1";
    case PH_RIGHT:   return "RIGHT";
    case PH_PAUSE_2: return "PAUSE_2";
    case PH_DONE:    return "DONE";
  }
  return "?";
}

void printState() {
  Serial.print(F("state: phase="));
  Serial.print(phaseName());
  Serial.print(F("  leftTotal="));
  Serial.print(leftTotal);
  Serial.print(F("  rightTotal="));
  Serial.print(rightTotal);
  Serial.print(F("  inPhase="));
  Serial.print(stepsDone);
  Serial.print(F("  auto="));
  Serial.println(autoMode ? F("ВКЛ") : F("ВЫКЛ"));
}

// ================== КОМАНДЫ ==================
void handleSerial() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n' || c == ' ' || c == '\t') continue;

    switch (c) {
      case 'p': case 'P':
        printState();
        break;

      case 's': case 'S':
        allPinsLow();
        stepsLeft = 0;
        phase = PH_DONE;
        Serial.println(F(" >> STOP"));
        printState();
        break;

      case 'r': case 'R':
        allPinsLow();
        seqIdx = 0;
        leftTotal = 0;
        rightTotal = 0;
        phase = PH_START;
        phaseAtMs = millis();
        Serial.println(F(" >> RESTART: 1000 влево -> 1000 вправо"));
        break;

      case '1':
        allPinsLow();
        startMove(CAB_LEFT_STEPS, +1);
        phase = PH_LEFT;
        phaseAtMs = millis();
        Serial.print(F(" >> только ВЛЕВО на "));
        Serial.println(CAB_LEFT_STEPS);
        break;

      case '2':
        allPinsLow();
        startMove(CAB_RIGHT_STEPS, -1);
        phase = PH_RIGHT;
        phaseAtMs = millis();
        Serial.print(F(" >> только ВПРАВО на "));
        Serial.println(CAB_RIGHT_STEPS);
        break;

      case 'a': case 'A':
        autoMode = true;
        if (phase == PH_DONE) {
          phase = PH_START;
          phaseAtMs = millis();
        }
        Serial.println(F(" >> авто-цикл ВКЛ"));
        break;

      case 'm': case 'M':
        autoMode = false;
        Serial.println(F(" >> авто-цикл ВЫКЛ"));
        break;

      default:
        Serial.print(F(" ?? неизвестная команда '"));
        Serial.print(c);
        Serial.println(F("'"));
        break;
    }
  }
}

// ================== SETUP ==================
void setup() {
  Serial.begin(9600);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  allPinsLow();

  delay(200);

  Serial.println();
  Serial.println(F("========================================="));
  Serial.println(F(" AutoRack — v6: тест 28BYJ-48"));
  Serial.println(F("-----------------------------------------"));
  Serial.print(F(" ULN2003: IN1=D")); Serial.print(IN1);
  Serial.print(F(" IN2=D"));           Serial.print(IN2);
  Serial.print(F(" IN3=D"));           Serial.print(IN3);
  Serial.print(F(" IN4=D"));           Serial.println(IN4);
  Serial.print(F(" LEFT="));  Serial.print(CAB_LEFT_STEPS);
  Serial.print(F(" шагов, RIGHT="));   Serial.print(CAB_RIGHT_STEPS);
  Serial.print(F(" шагов, delay="));   Serial.print(STEP_DELAY_US);
  Serial.println(F(" мкс/шаг"));
  Serial.println(F(" p=состояние  s=стоп  r=рестарт  1=влево  2=вправо"));
  Serial.println(F(" a=авто ВКЛ  m=авто ВЫКЛ"));
  Serial.println(F("========================================="));

  phase     = PH_START;
  phaseAtMs = millis();
  Serial.println(F("START: жду 2 с, потом 1000 влево -> 1000 вправо"));
}

// ================== LOOP ==================
void loop() {
  unsigned long now   = millis();
  unsigned long nowUs = micros();

  handleSerial();

  // Неблокирующий шаг
  if (stepsLeft != 0) {
    if (nowUs - lastStepUs >= (unsigned long)STEP_DELAY_US) {
      lastStepUs = nowUs;

      bool left = (stepsLeft > 0);
      seqIdx = left ? (uint8_t)((seqIdx + 7) & 7) : (uint8_t)((seqIdx + 1) & 7);
      applySeq(seqIdx);
      stepsLeft += left ? -1 : +1;
      stepsDone++;
      if (left) leftTotal++; else rightTotal++;
    }
  }

  // Логика фаз
  switch (phase) {
    case PH_START:
      if (now - phaseAtMs >= START_DELAY_MS) {
        Serial.print(F(" >> ВЛЕВО на "));
        Serial.println(CAB_LEFT_STEPS);
        startMove(CAB_LEFT_STEPS, +1);
        phase = PH_LEFT;
        phaseAtMs = now;
      }
      break;

    case PH_LEFT:
      if (stepsLeft == 0) {
        Serial.print(F(" << влево пройдено "));
        Serial.println(stepsDone);
        allPinsLow();
        phase = PH_PAUSE_1;
        phaseAtMs = now;
      }
      break;

    case PH_PAUSE_1:
      if (now - phaseAtMs >= PAUSE_MS) {
        Serial.print(F(" >> ВПРАВО на "));
        Serial.println(CAB_RIGHT_STEPS);
        startMove(CAB_RIGHT_STEPS, -1);
        phase = PH_RIGHT;
        phaseAtMs = now;
      }
      break;

    case PH_RIGHT:
      if (stepsLeft == 0) {
        Serial.print(F(" >> вправо пройдено "));
        Serial.println(stepsDone);
        allPinsLow();
        phase = PH_PAUSE_2;
        phaseAtMs = now;
      }
      break;

    case PH_PAUSE_2:
      if (now - phaseAtMs >= LONG_PAUSE_MS) {
        if (autoMode) {
          Serial.println(F(" << повтор цикла"));
          startMove(CAB_LEFT_STEPS, +1);
          phase = PH_LEFT;
          phaseAtMs = now;
        } else {
          phase = PH_DONE;
          Serial.println(F(" << цикл завершён (авто ВЫКЛ)"));
        }
      }
      break;

    case PH_DONE:
      // ничего, ждём команды
      break;
  }

  // Периодический лог раз в секунду
  if (now - lastLogMs >= 1000) {
    lastLogMs = now;
    if (phase == PH_LEFT || phase == PH_RIGHT) {
      Serial.print(F("  ... "));
      Serial.print(phaseName());
      Serial.print(F("  inPhase="));
      Serial.print(stepsDone);
      Serial.print(F("  leftTotal="));
      Serial.print(leftTotal);
      Serial.print(F("  rightTotal="));
      Serial.println(rightTotal);
    }
  }
}
