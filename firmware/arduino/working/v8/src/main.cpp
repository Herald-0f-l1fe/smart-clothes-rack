/*
 * AutoRack — v8: ТЕСТ 28BYJ-48 (каретка)
 * ==========================================================================
 * Назначение: изолированно проверить мотор каретки 28BYJ-48 через ULN2003.
 * Подключение 1:1 как в v7. Логика шага 1:1 как в v7 (cabApply/cabStart/
 * cabUpdate/cabAllLow): тот же порядок фаз, то же направление, то же
 * обесточивание катушек в конце хода.
 *
 * --------------------------------------------------------------------------
 * ПИНЫ v8 (Uno R3) — как в v7:
 *     D5  ULN2003 IN1
 *     D6  ULN2003 IN2
 *     D7  ULN2003 IN3
 *     D9  ULN2003 IN4        <-- тот же, что в v7
 *
 *   28BYJ-48 питается от ULN2003. Питание катушек (V+ ULN2003) от 5 В,
 *   GND общий с Arduino.
 *
 * Ручные команды (Serial 9600, по одному символу):
 *   t    — 400 шагов ВЛЕВО   (как "к крючку", +)
 *   T    — 400 шагов ВПРАВО  (как "возврат",   -)
 *   p    — печать позиции
 *   s    — СТОП (обнулить движение, обесточить катушки)
 *
 * Прошивка из папки v8:  pio run -t upload
 */

#include <Arduino.h>

// ================== КОНСТАНТЫ ==================
// --- 28BYJ-48 (каретка) — как в v7 ---
static const unsigned int  CARRIAGE_STEP_DELAY_US = 2500;
static const long          TEST_STEPS             = 1000;

// ================== ПИНЫ (как в v7) ==================
#define IN1  5
#define IN2  6
#define IN3  7
#define IN4  9

// ================== КАРЕТКА (28BYJ) — как в v7 ==================
static const uint8_t CAB_SEQ[8][4] = {
  {1,0,0,0}, {1,1,0,0}, {0,1,0,0}, {0,1,1,0},
  {0,0,1,0}, {0,0,1,1}, {0,0,0,1}, {1,0,0,1}
};
uint8_t       cabSeqIdx     = 0;
long          cabStepsLeft  = 0;   // + = влево, - = вправо
long          cabStepsDone  = 0;
unsigned long cabLastStepUs = 0;
long          carriagePos   = 0;   // логическая позиция каретки

void cabApply(uint8_t idx) {
  digitalWrite(IN1, CAB_SEQ[idx][0]);
  digitalWrite(IN2, CAB_SEQ[idx][1]);
  digitalWrite(IN3, CAB_SEQ[idx][2]);
  digitalWrite(IN4, CAB_SEQ[idx][3]);
}

void cabAllLow() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

void cabStart(long steps) {
  cabStepsLeft  = steps;
  cabStepsDone  = 0;
  cabLastStepUs = micros();
}

bool cabBusy() { return cabStepsLeft != 0; }

void cabUpdate(unsigned long nowUs) {
  if (cabStepsLeft == 0) return;
  if (nowUs - cabLastStepUs < (unsigned long)CARRIAGE_STEP_DELAY_US) return;

  cabLastStepUs = nowUs;
  bool left = (cabStepsLeft > 0);
  cabSeqIdx = left ? (uint8_t)((cabSeqIdx + 7) & 7) : (uint8_t)((cabSeqIdx + 1) & 7);
  cabApply(cabSeqIdx);
  cabStepsLeft += left ? -1 : +1;
  cabStepsDone++;
  carriagePos  += left ? +1 : -1;

  // Последний шаг -> обесточиваем катушки (как в v7).
  if (cabStepsLeft == 0) {
    cabAllLow();
    Serial.print(F(" >> готово, carriagePos="));
    Serial.println(carriagePos);
  }
}

// ================== ПЕЧАТЬ ==================
void printState() {
  Serial.print(F("   carriagePos="));
  Serial.print(carriagePos);
  Serial.print(F("  busy="));
  Serial.println(cabBusy() ? F("да") : F("нет"));
}

// ================== СЕРИЙНЫЕ КОМАНДЫ ==================
void handleCommand(char c) {
  switch (c) {
    case 't':
      Serial.println(F(" >> 400 шагов ВЛЕВО (к крючку)"));
      cabStart(TEST_STEPS);
      break;

    case 'T':
      Serial.println(F(" >> 400 шагов ВПРАВО (возврат)"));
      cabStart(-TEST_STEPS);
      break;

    case 'p':
      printState();
      break;

    case 's':
      Serial.println(F(" !! СТОП: обнуляю движение, катушки обесточены"));
      cabStart(0);
      cabAllLow();
      break;

    default:
      break;
  }
}

// ================== SETUP / LOOP ==================
void setup() {
  Serial.begin(9600);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  cabAllLow();

  Serial.println();
  Serial.println(F("========================================="));
  Serial.println(F(" AutoRack v8 — ТЕСТ 28BYJ-48 (каретка)"));
  Serial.println(F(" пины: IN1=D5 IN2=D6 IN3=D7 IN4=D9"));
  Serial.println(F(" команды: t=влево T=вправо p=позиция s=стоп"));
  Serial.println(F("========================================="));
  printState();
}

void loop() {
  unsigned long nowUs = micros();

  cabUpdate(nowUs);

  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n' || c == ' ') continue;
    handleCommand(c);
  }
}
