/*
 * AutoRack — v7: PIR -> пружина -> каретка -> раздвижка -> одежда -> всё назад
 * ==========================================================================
 * Алгоритм:
 *   1) PIR поймал движение (фронт LOW->HIGH).
 *   2) NEMA17 растягивает пружину (SPRING_STRETCH_STEPS), EN=LOW.
 *   3) Каретка (28BYJ-48) едет к самому левому СВОБОДНОМУ крючку.
 *   4) Серво MG90S раздвигает соседние крючки относительно рекомендованного
 *      (шлагбаум опущен -> каретка отъезжает на SPREAD_STEPS -> поднят).
 *   5) Ждём, пока на рекомендованный крючок повесят одежду (концевик
 *      крючка -> LOW, либо команда `w`). Если за CYCLE_TIMEOUT_MS ничего
 *      не повесили — считаем, что человек ушёл: возвращаем всё на место.
 *   6) Серво двигает всё как было, каретка возвращается на исходную.
 *   7) NEMA17 вращает пружину обратно, затем EN=HIGH.
 *
 *   ВАЖНО: пока пружина НАТЯНУТА (сразу после «растянуть» до возврата),
 *   NEMA держится под током: EN=LOW, мотор удерживает момент и не даёт
 *   барабану раскрутиться обратно пружиной. EN снимается ТОЛЬКО при
 *   возврате пружины (springDir<0), по таймауту, команде `s`/`f`.
 *
 * Всё НЕБЛОКИРУЮЩЕЕ: delay() есть только в setup().
 *
 * --------------------------------------------------------------------------
 * ПИНЫ v7 (Uno R3), концевики переведены на аналоговые входы:
 *     A0  PIR                      D2  NEMA DIR  (пружина)   D8  BUZZER
 *     A1  NEMA STEP (пружина)      D4  NEMA EN   (пружина)   D9  ULN2003 IN4
 *     A2  HOOK1                    D5  ULN2003 IN1           D10 SERVO (MG90S)
 *     A3  HOOK2                    D6  ULN2003 IN2
 *     A4  HOOK3                    D7  ULN2003 IN3
 *     A5  HOOK4
 *
 *   Концевики крючков (A2..A5) — INPUT_PULLUP, активны LOW.
 *   Индекса/концевика каретки НЕТ.
 *
 *   MG90S: V+ — от ОТДЕЛЬНОГО 5-6 В блока >=1 А, GND обязательно общий.
 *
 *   ВАЖНО (Timer1): Servo.h на Uno держит Timer1 (пины D9/D10). IN4 сидит на
 *   D9, поэтому пока серво «приаттачено», ШИМ Timer1 подаётся на D9 вместо
 *   GPIO — фаза IN4 сбивается и 28BYJ-48 НЕ крутится. Поэтому перед КАЖДОЙ
 *   серией шагов каретки мы детачим серво (servoReleaseNow) и держим Timer1
 *   свободным, пока идут шаги (см. cabUpdate). Серво автоматически
 *   отцепляется после хода (servoMove()/servoIdleUpdate()).
 *
 *   ДВИЖЕНИЕ КАРЕТКИ (28BYJ-48): неблокирующее, полушаговый режим, ТРАПЕЦИЯ —
 *   мотор плавно разгоняется от CARRIAGE_STEP_DELAY_SLOW_US до
 *   CARRIAGE_STEP_DELAY_FAST_US и плавно тормозит к концу серии. Период
 *   шага пересчитывается на каждый шаг по расстоянию до ближайшего края
 *   серии (cabStepDelayForNext). Время шага привязано к предыдущему шагу
 *   (+= период), а не к nowUs — дрейф от дрожания loop() не копится.
 *   carriagePos ведётся абсолютно (в шагах), все цели = target - carriagePos.
 *
 * Ручные команды (Serial 9600, по одному символу):
 *   p    — состояние            r  — старт цикла вручную
 *   c    — сброс занятости      w  — "одежду повесили" вручную
 *   1..4 — инверсия крючка      x  — вернуть всё (только из WAIT_CLOTHES)
 *   s    — СТОП                 d  — серво опустить/поднять
 *   e/f  — NEMA EN вкл/выкл     q/Q — пружина вперёд/назад
 *   a/m  — авто по PIR вкл/выкл
 *
 * Прошивка из папки v7:  pio run -t upload
 */

#include <Arduino.h>
#include <EEPROM.h>
#include <Servo.h>

// ================== ПЕРЕКЛЮЧАТЕЛИ ==================
#define USE_28BYJ        1   // 0 = кареткой не управлять

// ================== КОНСТАНТЫ ==================
// --- NEMA17 = пружина (числа как в v4: 2000 шагов туда/обратно) ---
static const long          SPRING_STRETCH_STEPS  = 1000;   // было 800 (как v4)
static const long          SPRING_RETURN_STEPS   = 1000;   // было 800 (как v4)
static const unsigned int  SPRING_STEP_DELAY_US  = 2000;   // было 1500 (~500 шагов/с, как v4)
static const unsigned long SPRING_TIMEOUT_MS     = 30000UL; // 2000 шагов * 2 мс ~= 4 с, запас

// --- 28BYJ-48 (каретка) ---
// Движение с разгоном/торможением (трапеция). Период шага меняется от
// CARRIAGE_STEP_DELAY_SLOW_US (медленно, на старте/финише) до
// CARRIAGE_STEP_DELAY_FAST_US (крейсерская скорость), меняясь на
// CARRIAGE_RAMP_STEP_US за каждый шаг. На коротких сериях (SPREAD_STEPS)
// трапеция автоматически сужается — мотор всё равно не «рвёт с места».
static const unsigned int  CARRIAGE_STEP_DELAY_SLOW_US = 4000;  // старт/стоп (мкс/шаг)
static const unsigned int  CARRIAGE_STEP_DELAY_FAST_US = 1800;  // крейсер   (мкс/шаг)
static const unsigned int  CARRIAGE_RAMP_STEP_US       = 120;   // прирост скорости за шаг
static const unsigned int  CARRIAGE_MIN_RUN_STEPS      = 6;     // < этого — без разгона, равномерно

// --- Геометрия каретки (в шагах); 0 — все крючки сжаты ---
static const long HOOK_STEP_STEP = 400;    // шаг между крючками
static const long SPREAD_STEPS   = 150;    // отъезд на раздвижку

// --- Серво MG90S ---
static const uint8_t SERVO_DROPPED_DEG   = 15;
static const uint8_t SERVO_LIFTED_DEG    = 85;
static const unsigned long SERVO_MOVE_MS = 450;

// --- Время / антидребезг ---
static const unsigned long STATUS_PERIOD_MS = 5000UL;
static const unsigned long PIR_HOLDOFF_MS   = 500UL;
static const unsigned long PIR_SAMPLE_MS    = 100UL;  // период опроса PIR
static const uint8_t       PIR_CONFIRM_HITS = 2;      // столько стабильных HIGH подряд -> старт
static const unsigned long HOOK_DEBOUNCE_MS = 30UL;
static const unsigned long CYCLE_TIMEOUT_MS = 180000UL;
static const unsigned long PIR_WARMUP_MS    = 10000UL;
static const unsigned long DONE_HOLD_MS     = 1500UL;

static const uint8_t HOOK_COUNT = 4;

// EEPROM
static const int     EEPROM_ADDR_MAGIC = 0;
static const int     EEPROM_ADDR_MASK  = 1;
static const uint8_t EEPROM_MAGIC      = 0xA5;

// ================== ПИНЫ ==================
#define stepPin     A1
#define dirPin      2
#define ena         4
#define BUZZER_PIN  8
#define PIR_PIN     A0
#define SERVO_PIN   10

#define IN1  5
#define IN2  6
#define IN3  7
#define IN4  9   // D9 — как в шапке файла и как в железе/v8. D9 делит Timer1
                 // с Servo.h, поэтому ПЕРЕД любой серией шагов каретки мы
                 // ОБЯЗАТЕЛЬНО детачим серво (servoReleaseNow) и не трогаем
                 // Timer1, пока идёт движение. Иначе ШИМ серво гасит фазу IN4.

const uint8_t HOOK_PIN[HOOK_COUNT] = { A2, A3, A4, A5 };

// ================== СОСТОЯНИЕ: КРЮЧКИ ==================
bool          hookOccupied[HOOK_COUNT] = { false, false, false, false };
int           hookRawPrev[HOOK_COUNT]  = { HIGH, HIGH, HIGH, HIGH };
int           hookStable[HOOK_COUNT]   = { HIGH, HIGH, HIGH, HIGH };
unsigned long hookRawSince[HOOK_COUNT] = { 0, 0, 0, 0 };
bool          hooksDirty = false;

int           recommendedHook = -1;

// ================== СЕРВО ==================
Servo         gate;
bool          gateAttached = false;
bool          gateDropped  = false;
// Когда держать Timer1 (PWM серво) закончим — millis(). 0 = ничего не ждём.
// Пока серво «двигается», Timer1 занят → импульсы STEP NEMA/28BYJ
// получаются неровными («переливается вода»). После хода detach() Timer1.
unsigned long servoPulseUntilMs = 0;

// ================== КАРЕТКА 28BYJ-48 ==================
void servoReleaseNow();   // определён ниже (освободить Timer1 под шаг)
void servoDetachAndIdle(); // определён ниже (detach серво / освободить Timer1)

#if USE_28BYJ
static const uint8_t CAB_SEQ[8][4] = {
  {1,0,0,0}, {1,1,0,0}, {0,1,0,0}, {0,1,1,0},
  {0,0,1,0}, {0,0,1,1}, {0,0,0,1}, {1,0,0,1}
};
uint8_t       cabSeqIdx     = 0;
long          cabStepsLeft  = 0;   // + = влево, - = вправо (сколько ещё осталось)
long          cabStepsTotal = 0;   // полная длина текущей серии (для трапеции)
long          cabStepsDone  = 0;
unsigned long cabLastStepUs = 0;
unsigned long cabCurDelayUs = 0;   // текущий период шага (мкс) — «скорость»
#endif
long          carriagePos   = 0;   // логическая позиция каретки

// ================== NEMA (ПРУЖИНА) ==================
bool          springMoving      = false;
long          springStepsLeft   = 0;
long          springStepsDone   = 0;
unsigned long springLastStepUs  = 0;
unsigned long springStartMs     = 0;
int           springDir         = +1;  // +1 растянуть, -1 вернуть
long          springOffset      = 0;

// ================== ФАЗЫ ==================
enum Step {
  ST_IDLE,
  ST_STRETCH,       // (2)
  ST_TO_HOOK,       // (3)
  ST_SPREAD_DROP,   // (4)
  ST_SPREAD_MOVE,
  ST_SPREAD_DONE,
  ST_WAIT_CLOTHES,  // (5)
  ST_UN_DROP,       // (6)
  ST_UN_BACK,
  ST_UN_LIFT,
  ST_RETURN_HOME,
  ST_SPRING_BACK,   // (7)
  ST_DONE
};

Step          phase      = ST_IDLE;
unsigned long phaseAtMs  = 0;
unsigned long waitClothesStartMs = 0;

// PIR
int           pirRaw      = LOW;
int           pirPinPrev  = LOW;
unsigned long pirRawSince = 0;
unsigned long pirSampleAt = 0;   // время последнего сэмпла
uint8_t       pirHighHits = 0;   // сколько стабильных HIGH подряд насчитали
unsigned long bootMs      = 0;

bool          autoMode = true;

// Зуммер
bool          beepActive = false;
unsigned long beepStopAt = 0;

// ================== ЗУММЕР ==================
void beep(uint16_t freq, unsigned long ms) {
  tone(BUZZER_PIN, freq);
  beepActive = true;
  beepStopAt = millis() + ms;
}

void updateBeep() {
  if (beepActive && millis() >= beepStopAt) {
    noTone(BUZZER_PIN);
    beepActive = false;
  }
}

// ================== NEMA17 ==================
void nemaEnable(bool on) {
  digitalWrite(ena, on ? LOW : HIGH);   // DRV8825: EN=LOW -> вкл
}

void nemaStepOnce() {
  digitalWrite(stepPin, HIGH);
  delayMicroseconds(3);
  digitalWrite(stepPin, LOW);
}

// --- Пружина: dir=+1 растянуть, -1 вернуть ---
void springStart(int dir, long steps) {
  if (steps <= 0) { springMoving = false; return; }
  springMoving     = true;
  springDir        = (dir >= 0) ? +1 : -1;
  springStepsLeft  = steps;
  springStepsDone  = 0;
  springLastStepUs = micros();
  springStartMs    = millis();
  digitalWrite(dirPin, springDir > 0 ? HIGH : LOW);
  nemaEnable(true);

  Serial.print(F(" >> NEMA пружина: "));
  Serial.print(springDir > 0 ? F("растягиваю") : F("возвращаю"));
  Serial.print(F(" на "));
  Serial.print(steps);
  Serial.println(F(" шагов"));
}

bool springBusy() { return springMoving; }

void springUpdate(unsigned long now, unsigned long nowUs) {
  if (!springMoving) return;

  if (now - springStartMs > SPRING_TIMEOUT_MS) {
    nemaEnable(false);
    springMoving = false;
    Serial.println(F(" !! NEMA пружина: таймаут — стоп"));
    return;
  }

  if (nowUs - springLastStepUs >= (unsigned long)SPRING_STEP_DELAY_US) {
    springLastStepUs = nowUs;
    nemaStepOnce();
    springStepsDone++;
    springOffset += springDir;
    if (springStepsDone >= springStepsLeft) {
      springMoving = false;
      // ВАЖНО: после РАСТЯЖЕНИЯ (springDir>0) мотор НЕ обесточиваем!
      // Пружина натянута — без тока барабан раскрутит сам себя обратно.
      // Держим EN=LOW (удерживающий момент) весь цикл, пока пружина натянута.
      // Обесточиваем только при ВОЗВРАТЕ (springDir<0), когда натяжения нет.
      if (springDir < 0) nemaEnable(false);
      Serial.print(F(" >> NEMA пружина: готово, смещение="));
      Serial.println(springOffset);
      if (springDir > 0) Serial.println(F("    (EN=LOW — держу момент, пружина натянута)"));
      beep(1100, 80);
    }
  }
}

// ================== КАРЕТКА 28BYJ-48 ==================
#if USE_28BYJ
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

// --- Профиль скорости: трапеция ускорения/торможения --------------------
// Возвращает период (мкс) для шага, который сейчас собираемся сделать.
// Считаем «сколько шагов ещё осталось» (rest = |cabStepsLeft|):
//   * на разгоне:   rest близко к total  -> период большой (медленно)
//   * в середине:   -> CARRIAGE_STEP_DELAY_FAST_US (крейсер)
//   * на торможении: rest мало            -> период снова растёт (медленно)
// Профиль симметричный: сколько уже прошли == сколько осталось до середины.
unsigned long cabStepDelayForNext(bool left) {
  long rest = left ? cabStepsLeft : -cabStepsLeft;   // шагов ещё сделать, >=1
  long total = cabStepsTotal;
  // Сколько шагов УЖЕ сделано в направлении движения.
  long done = (long)cabStepsDone;

  // Края трапеции: расстояние до ближайшего края серии (старт или финиш).
  long toStart = done;                 // сколько пройдено с момента старта
  long toEnd   = rest - 1;             // сколько останется ПОСЛЕ текущего шага
  long edge    = toStart < toEnd ? toStart : toEnd;   // ближайший край

  // Период = FAST + edge*RAMP, но не медленнее SLOW и не быстрее FAST.
  long d = (long)CARRIAGE_STEP_DELAY_FAST_US
         + edge * (long)CARRIAGE_RAMP_STEP_US;
  if (d > (long)CARRIAGE_STEP_DELAY_SLOW_US) d = (long)CARRIAGE_STEP_DELAY_SLOW_US;
  if (d < (long)CARRIAGE_STEP_DELAY_FAST_US) d = (long)CARRIAGE_STEP_DELAY_FAST_US;

  // Очень короткая серия (короче 2*MIN_RUN) — трапеция не влезает,
  // едем с усреднённым периодом, чтобы не «дёргать» мотор вперёд-назад.
  if (total < 2L * (long)CARRIAGE_MIN_RUN_STEPS) {
    d = ((long)CARRIAGE_STEP_DELAY_FAST_US + (long)CARRIAGE_STEP_DELAY_SLOW_US) / 2L;
  }
  return (unsigned long)d;
}

void cabStart(long steps) {
  // Сначала освобождаем Timer1 (detach серво), ПОТОМ ставим отсчёт шагов:
  // gate.write()+detach() занимают время, и если поставить cabLastStepUs
  // раньше — первый шаг «в прошлом», теряется (заметно на коротких сериях
  // и на обратном ходе, где серии в цикле короткие).
  if (steps != 0) servoReleaseNow();
  cabStepsLeft  = steps;
  cabStepsTotal = (steps >= 0 ? steps : -steps);
  cabStepsDone  = 0;
  // Первый шаг делаем не раньше момента старта; но не «в прошлом».
  cabLastStepUs = micros();
  cabCurDelayUs = cabStepDelayForNext(steps > 0);
}

bool cabBusy() { return cabStepsLeft != 0; }

void cabUpdate(unsigned long nowUs) {
  if (cabStepsLeft == 0) return;
  // D9 (IN4) делит Timer1 с Servo.h. Пока серво приаттачено — Timer1 занят
  // и ШИМ серво «забивает» фазу IN4 -> мотор гудит, но не крутится. Поэтому
  // на время движения каретки Timer1 держим свободным: detachment гарантируем
  // каждую итерацию шага (cabStart уже отцепил, но подстрахуемся).
  if (gateAttached) servoDetachAndIdle();

  if (nowUs - cabLastStepUs < cabCurDelayUs) return;

  // Следующий период считаем ДО шага (от текущего rest), чтобы он был
  // валиден для только что принятого решения. Небольшая «прилипающая»
  // поправка: cabLastStepUs += период (а не = nowUs), чтобы период не
  // разъезжался от дрожания loop() — дрейф не копится.
  cabLastStepUs += cabCurDelayUs;
  // Защита от «убегания в прошлое», если loop() сильно тормозил.
  if ((long)(nowUs - cabLastStepUs) > (long)CARRIAGE_STEP_DELAY_SLOW_US) {
    cabLastStepUs = nowUs;
  }

  bool left = (cabStepsLeft > 0);
  cabSeqIdx = left ? (uint8_t)((cabSeqIdx + 7) & 7) : (uint8_t)((cabSeqIdx + 1) & 7);
  cabApply(cabSeqIdx);
  cabStepsLeft += left ? -1 : +1;
  cabStepsDone++;
  carriagePos  += left ? +1 : -1;

  // Сделали последний шаг -> обесточиваем катушки.
  // Иначе последняя фаза остаётся под током: мотор ГУДИТ и ГРЕЕТСЯ,
  // и на ULN2003 часть индикаторов горит в покое.
  if (cabStepsLeft == 0) {
    cabAllLow();
    cabCurDelayUs = 0;
    return;
  }

  // Пересчитываем период для СЛЕДУЮЩЕГО шага (трапеция).
  cabCurDelayUs = cabStepDelayForNext(left);
}
#else
void cabApply(uint8_t) {}
void cabAllLow() {}
void cabStart(long) {}
bool cabBusy() { return false; }
void cabUpdate(unsigned long) {}
#endif

// Текущая скорость каретки: 0 = стоит, иначе мкс на шаг (<100000 мкс).
unsigned long cabCurDelay() {
#if USE_28BYJ
  return cabCurDelayUs;
#else
  return 0;
#endif
}

// ================== СЕРВО ==================
void servoAttach() {
  if (!gateAttached) {
    gate.attach(SERVO_PIN);
    gateAttached = true;
  }
}

// Реально отцепляем серво: Servo::detach() освобождает Timer1.
// Пока Timer1 занят серво-библиотекой, delayMicroseconds()/micros()
// в шаге NEMA искажаются -> слышен «переливающийся» шум.
void servoDetachAndIdle() {
  if (gateAttached) {
    gate.detach();
    gateAttached = false;
  }
}

// Сдвинуть серво и назначить момент, когда уже можно отцепиться.
void servoMove(uint8_t deg) {
  servoAttach();
  gate.write(deg);
  servoPulseUntilMs = millis() + SERVO_MOVE_MS;
}

void servoDrop() {
  servoMove(SERVO_DROPPED_DEG);
  gateDropped = true;
}

void servoLift() {
  servoMove(SERVO_LIFTED_DEG);
  gateDropped = false;
}

// Вызывать из loop(): когда серво постояло SERVO_MOVE_MS — отцепляем.
void servoIdleUpdate(unsigned long now) {
  if (servoPulseUntilMs != 0 && now >= servoPulseUntilMs) {
    servoPulseUntilMs = 0;
    servoDetachAndIdle();
  }
}

// Отцепить серво, чтобы Timer1 был свободен (пины D9/D10). Для 28BYJ это
// КРИТИЧНО: его IN4 на D9 делит Timer1 с серво. Вызывается ПЕРЕД стартом шагов.
void servoReleaseNow() {
  if (gateAttached) {
    gate.write(gateDropped ? SERVO_DROPPED_DEG : SERVO_LIFTED_DEG);
    servoDetachAndIdle();
  }
  servoPulseUntilMs = 0;
}

// ================== EEPROM ==================
uint8_t hooksMask() {
  uint8_t m = 0;
  for (uint8_t i = 0; i < HOOK_COUNT; i++) if (hookOccupied[i]) m |= (uint8_t)(1 << i);
  return m;
}

void saveHooks() {
  if (!hooksDirty) return;
  EEPROM.update(EEPROM_ADDR_MASK, hooksMask());
  EEPROM.update(EEPROM_ADDR_MAGIC, EEPROM_MAGIC);
  hooksDirty = false;
  Serial.print(F(" [EEPROM] сохранено, маска="));
  Serial.println(hooksMask(), BIN);
}

void loadHooks() {
  uint8_t magic = EEPROM.read(EEPROM_ADDR_MAGIC);
  if (magic != EEPROM_MAGIC) {
    Serial.println(F(" [EEPROM] чистый — все крючки свободны"));
    for (uint8_t i = 0; i < HOOK_COUNT; i++) hookOccupied[i] = false;
    return;
  }
  uint8_t m = EEPROM.read(EEPROM_ADDR_MASK);
  for (uint8_t i = 0; i < HOOK_COUNT; i++) hookOccupied[i] = (m & (1 << i)) != 0;
  Serial.print(F(" [EEPROM] восстановлено, маска="));
  Serial.println(m, BIN);
}

// ================== ПЕЧАТЬ ==================
bool pirConfirmed();   // определён ниже, нужен для статуса

void printHooks() {
  uint8_t busy = 0;
  Serial.print(F("HOOKS: "));
  for (uint8_t i = 0; i < HOOK_COUNT; i++) {
    Serial.print(F("["));
    Serial.print(i + 1);
    Serial.print(F("] "));
    if (hookOccupied[i]) { Serial.print(F("ЗАНЯТ   ")); busy++; }
    else                 { Serial.print(F("СВОБОДЕН ")); }
  }
  Serial.print(F("| занято "));
  Serial.print(busy);
  Serial.print(F(" / "));
  Serial.println(HOOK_COUNT);
}

const char* phaseName() {
  switch (phase) {
    case ST_IDLE:         return "IDLE";
    case ST_STRETCH:      return "STRETCH";
    case ST_TO_HOOK:      return "TO_HOOK";
    case ST_SPREAD_DROP:  return "SPREAD_DROP";
    case ST_SPREAD_MOVE:  return "SPREAD_MOVE";
    case ST_SPREAD_DONE:  return "SPREAD_DONE";
    case ST_WAIT_CLOTHES: return "WAIT_CLOTHES";
    case ST_UN_DROP:      return "UN_DROP";
    case ST_UN_BACK:      return "UN_BACK";
    case ST_UN_LIFT:      return "UN_LIFT";
    case ST_RETURN_HOME:  return "RETURN_HOME";
    case ST_SPRING_BACK:  return "SPRING_BACK";
    case ST_DONE:         return "DONE";
  }
  return "?";
}

void printPending() {
  Serial.print(F("   рекомендованный: "));
  if (recommendedHook < 0) Serial.print(F("нет"));
  else Serial.print(recommendedHook + 1);
  Serial.print(F("  phase="));
  Serial.print(phaseName());
  Serial.print(F("  servo="));
  Serial.print(gateDropped ? F("ОПУЩЕН") : F("поднят"));
  Serial.print(F("  carriagePos="));
  Serial.print(carriagePos);
  Serial.print(F(" cabLeft="));
  Serial.print(cabStepsLeft);
  Serial.print(F(" cabDone="));
  Serial.print(cabStepsDone);
  Serial.print(F(" cabIdx="));
  Serial.print(cabSeqIdx);
  Serial.print(F(" cabDelay="));
  Serial.print(cabCurDelay());
  Serial.print(F("us  springOffset="));
  Serial.print(springOffset);
  Serial.print(F(" EN="));
  Serial.print(digitalRead(ena) == LOW ? F("ВКЛ(держит)") : F("выкл"));
  Serial.print(F("  PIR="));
  Serial.print(pirConfirmed() ? F("ДВИЖЕНИЕ") : F("тишина"));
  Serial.print(F(" ("));
  Serial.print(pirHighHits);
  Serial.print(F("/"));
  Serial.print(PIR_CONFIRM_HITS);
  Serial.print(F(")"));
  Serial.print(F("  auto="));
  Serial.println(autoMode ? F("ВКЛ") : F("ВЫКЛ"));
}

void printState() {
  printHooks();
  printPending();
  Serial.print(F("   пины: "));
  for (uint8_t i = 0; i < HOOK_COUNT; i++) {
    Serial.print(F("A"));
    Serial.print(HOOK_PIN[i] - A0);
    Serial.print(F("="));
    Serial.print(digitalRead(HOOK_PIN[i]) == LOW ? F("L") : F("H"));
    if (i + 1 < HOOK_COUNT) Serial.print(F(" "));
  }
  Serial.println();
}

// ================== ВЫБОР КРЮЧКА ==================
int findLeftmostFreeHook() {
  for (uint8_t i = 0; i < HOOK_COUNT; i++) {
    if (!hookOccupied[i]) return (int)i;
  }
  return -1;
}

// ================== ОПРОС КОНЦЕВИКОВ КРЮЧКОВ ==================
void pollHooks(unsigned long now) {
  bool changed = false;

  for (uint8_t i = 0; i < HOOK_COUNT; i++) {
    int p = digitalRead(HOOK_PIN[i]);

    if (p != hookRawPrev[i]) {
      hookRawPrev[i]  = p;
      hookRawSince[i] = now;
      continue;
    }

    if (p != hookStable[i] && (now - hookRawSince[i]) >= HOOK_DEBOUNCE_MS) {
      hookStable[i] = p;
      bool nowOccupied = (p == LOW);

      if (nowOccupied != hookOccupied[i]) {
        hookOccupied[i] = nowOccupied;
        changed = true;

        Serial.println();
        if (nowOccupied) {
          Serial.print(F(" ++ Крючок "));
          Serial.print(i + 1);
          Serial.println(F(" ЗАНЯТ  (вещь повесили)"));
          beep(1200, 80);
        } else {
          Serial.print(F(" -- Крючок "));
          Serial.print(i + 1);
          Serial.println(F(" СВОБОДЕН (вещь сняли)"));
          beep(700, 120);
        }
        hooksDirty = true;
      }
    }
  }

  if (changed) {
    saveHooks();
    printState();
  }
}

// Ручное "одежду повесили" (ком `w`)
void markRecommendedOccupied() {
  if (recommendedHook >= 0 && !hookOccupied[recommendedHook]) {
    hookOccupied[recommendedHook] = true;
    hooksDirty = true;
    saveHooks();
    Serial.print(F(" ++ (ручной) Крючок "));
    Serial.print(recommendedHook + 1);
    Serial.println(F(" ЗАНЯТ"));
    beep(1200, 80);
    printState();
  }
}

// ================== PIR ==================
// Фиксированный счётчик: опрашиваем пин раз в PIR_SAMPLE_MS.
// Сэмпл засчитывается, только если HIGH держится стабильно дольше
// PIR_HOLDOFF_MS. Как только набралось PIR_CONFIRM_HITS засчитанных HIGH
// подряд — старт цикла. На LOW счётчик мгновенно сбрасывается.
bool pollPirForRising(unsigned long now) {
  int p = digitalRead(PIR_PIN);

  if (p != pirRaw) {
    pirRaw      = p;
    pirRawSince = now;
    pirPinPrev  = p;
    if (p == LOW) {
      pirHighHits = 0;          // тишина — сбрасываем подтверждение
    }
  }

  if (now - pirSampleAt < PIR_SAMPLE_MS) return false;
  pirSampleAt = now;

  if (pirRaw != HIGH) return false;                     // сейчас тишина
  if (now - pirRawSince < PIR_HOLDOFF_MS) return false; // HIGH ещё не стабилен

  if (pirHighHits < PIR_CONFIRM_HITS) pirHighHits++;

  Serial.print(F(" [PIR] HIGH подтверждён ("));
  Serial.print(pirHighHits);
  Serial.print(F("/"));
  Serial.print(PIR_CONFIRM_HITS);
  Serial.println(F(")"));

  if (pirHighHits >= PIR_CONFIRM_HITS) {
    pirHighHits = 0;
    return true;                // ровно после 2-го стабильного HIGH
  }
  return false;
}

// "Движение" в статусе показываем только когда подтверждение пошло.
bool pirConfirmed() { return pirRaw == HIGH && pirHighHits > 0; }

// ================== СТАРТ / ОТМЕНА ЦИКЛА ==================
void startCycle(unsigned long now) {
  Serial.println();
  Serial.println(F("========================================="));
  Serial.println(F(" НАЧАЛО ЦИКЛА"));
  Serial.println(F("  1) PIR: движение"));
  Serial.println(F("  2) NEMA: растягиваю пружину"));
  Serial.println(F("========================================="));

  recommendedHook = -1;
  springStart(+1, SPRING_STRETCH_STEPS);
  phase     = ST_STRETCH;
  phaseAtMs = now;
  beep(1000, 100);
}

// Возврат всего на место (пп. 6-7), если человек ушёл / ручная отмена.
void startCancel(unsigned long now) {
  Serial.println(F(" >> [CANCEL] вещь не повешена — всё возвращаю"));
  servoLift();
  phase     = ST_RETURN_HOME;
  phaseAtMs = now;
  cabStart(-carriagePos);   // к нулевому положению
}

// ================== ЦИКЛ ==================
void updateCycle(unsigned long now, unsigned long nowUs) {
  cabUpdate(nowUs);

  switch (phase) {
    case ST_IDLE: {
      if (autoMode && (now - bootMs) > PIR_WARMUP_MS) {
        if (pollPirForRising(now)) startCycle(now);
      }
      break;
    }

    case ST_STRETCH: {
      if (!springBusy()) {
        int hk = findLeftmostFreeHook();
        if (hk < 0) {
          Serial.println(F(" !! все крючки заняты — возвращаю пружину"));
          springStart(-1, SPRING_STRETCH_STEPS);
          phase     = ST_SPRING_BACK;
          phaseAtMs = now;
          break;
        }
        recommendedHook = hk;
        Serial.print(F(" >> Свободный крючок: "));
        Serial.print(hk + 1);
        Serial.println(F(" — еду кареткой"));
        cabStart((long)(hk + 1) * HOOK_STEP_STEP - carriagePos);
        phase     = ST_TO_HOOK;
        phaseAtMs = now;
      }
      break;
    }

    case ST_TO_HOOK: {
      if (!cabBusy()) {
        Serial.print(F(" >> Каретка у крючка "));
        Serial.println(recommendedHook + 1);
        servoDrop();
        phase     = ST_SPREAD_DROP;
        phaseAtMs = now;
      }
      break;
    }

    case ST_SPREAD_DROP: {
      if (now - phaseAtMs >= SERVO_MOVE_MS) {
        Serial.print(F(" >> Раздвигаю соседей на "));
        Serial.println(SPREAD_STEPS);
        cabStart(-SPREAD_STEPS);
        phase     = ST_SPREAD_MOVE;
        phaseAtMs = now;
      }
      break;
    }

    case ST_SPREAD_MOVE: {
      if (!cabBusy()) {
        servoLift();
        phase     = ST_SPREAD_DONE;
        phaseAtMs = now;
      }
      break;
    }

    case ST_SPREAD_DONE: {
      if (now - phaseAtMs >= SERVO_MOVE_MS) {
        Serial.print(F(" >> Крючок "));
        Serial.print(recommendedHook + 1);
        Serial.println(F(" раздвинут — жду одежду..."));
        beep(1400, 100);
        waitClothesStartMs = now;
        phase     = ST_WAIT_CLOTHES;
        phaseAtMs = now;
      }
      break;
    }

    case ST_WAIT_CLOTHES: {
      if (recommendedHook >= 0 && hookOccupied[recommendedHook]) {
        Serial.print(F(" >> Одежда на крючке "));
        Serial.print(recommendedHook + 1);
        Serial.println(F(" — возвращаю всё"));
        beep(1200, 150);
        servoDrop();
        phase     = ST_UN_DROP;
        phaseAtMs = now;
        break;
      }
      if (now - waitClothesStartMs >= CYCLE_TIMEOUT_MS) {
        startCancel(now);
      }
      break;
    }

    case ST_UN_DROP: {   // серво опущен — каретка едет обратно к крючку
      if (now - phaseAtMs >= SERVO_MOVE_MS) {
        long target = (long)(recommendedHook + 1) * HOOK_STEP_STEP;
        cabStart(target - carriagePos);
        phase     = ST_UN_BACK;
        phaseAtMs = now;
      }
      break;
    }

    case ST_UN_BACK: {   // каретка вернулась к крючку — серво поднимаем
      if (!cabBusy()) {
        servoLift();
        phase     = ST_UN_LIFT;
        phaseAtMs = now;
      }
      break;
    }

    case ST_UN_LIFT: {   // и едем в исходную (0)
      if (now - phaseAtMs >= SERVO_MOVE_MS) {
        cabStart(0 - carriagePos);
        phase     = ST_RETURN_HOME;
        phaseAtMs = now;
      }
      break;
    }

    case ST_RETURN_HOME: {
      if (!cabBusy()) {
        Serial.println(F(" >> Каретка вернулась на исходную"));
        recommendedHook = -1;
        if (springOffset != 0) {
          springStart(-1, springOffset > 0 ? springOffset : -springOffset);
          phase = ST_SPRING_BACK;
        } else {
          phase = ST_DONE;
        }
        phaseAtMs = now;
      }
      break;
    }

    case ST_SPRING_BACK: {   // (7) пружина назад
      if (!springBusy()) {
        Serial.println(F(" >> Пружина возвращена. Цикл завершён."));
        beep(900, 120);
        phase     = ST_DONE;
        phaseAtMs = now;
      }
      break;
    }

    case ST_DONE: {
      if (now - phaseAtMs >= DONE_HOLD_MS) {
        Serial.println(F(" << жду следующего PIR"));
        phase     = ST_IDLE;
        phaseAtMs = now;
      }
      break;
    }
  }
}

// ================== СЕРИЙНЫЕ КОМАНДЫ ==================
void handleCommand(char c) {
  unsigned long now = millis();

  switch (c) {
    case 'p':
      Serial.println();
      printState();
      break;

    case 'r':
      if (phase == ST_IDLE) startCycle(now);
      else Serial.println(F(" !! цикл уже идёт"));
      break;

    case 'c':
      for (uint8_t i = 0; i < HOOK_COUNT; i++) hookOccupied[i] = false;
      hooksDirty = true;
      saveHooks();
      Serial.println(F(" >> занятость сброшена"));
      printState();
      break;

    case 'w':
      markRecommendedOccupied();
      break;

    case '1': case '2': case '3': case '4': {
      uint8_t idx = (uint8_t)(c - '1');
      hooksDirty = true;
      hookOccupied[idx] = !hookOccupied[idx];
      hookStable[idx]   = hookOccupied[idx] ? LOW : HIGH;
      saveHooks();
      Serial.print(F(" >> крючок "));
      Serial.print(idx + 1);
      Serial.println(hookOccupied[idx] ? F(" помечен ЗАНЯТ") : F(" помечен СВОБОДЕН"));
      printState();
      break;
    }

    case 'x':
      if (phase == ST_WAIT_CLOTHES) startCancel(now);
      else Serial.println(F(" !! `x` только из WAIT_CLOTHES"));
      break;

    case 's':
      Serial.println(F(" !! СТОП: обнуляю задачи"));
      springMoving = false;
      nemaEnable(false);
      cabStart(0);
      phase     = ST_IDLE;
      recommendedHook = -1;
      beep(400, 250);
      break;

    case 'd':
      if (gateDropped) { servoLift(); Serial.println(F(" >> серво поднят")); }
      else             { servoDrop(); Serial.println(F(" >> серво опущен")); }
      break;

    case 'e':
      nemaEnable(true);
      Serial.println(F(" >> NEMA EN вкл"));
      break;

    case 'f':
      nemaEnable(false);
      Serial.println(F(" >> NEMA EN выкл"));
      break;

    case 'q':
      springStart(+1, SPRING_STRETCH_STEPS);
      break;

    case 'Q':
      springStart(-1, SPRING_RETURN_STEPS);
      break;

    case 'a':
      autoMode = true;
      Serial.println(F(" >> авто по PIR ВКЛ"));
      break;

    case 'm':
      autoMode = false;
      Serial.println(F(" >> авто по PIR ВЫКЛ"));
      break;

    // Прямой запуск 28BYJ (минуя цикл/PIR/крючки) — проверка мотора.
    case 'R':
      Serial.println(F(" >> 28BYJ: 400 шагов ВЛЕВО (принудительно)"));
      cabStart(400);
      break;

    case 'L':
      Serial.println(F(" >> 28BYJ: 400 шагов ВПРАВО (принудительно)"));
      cabStart(-400);
      break;

    default:
      break;
  }
}

// ================== SETUP / LOOP ==================
void setup() {
  Serial.begin(9600);

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  pinMode(PIR_PIN, INPUT);

  pinMode(stepPin, OUTPUT);
  pinMode(dirPin,  OUTPUT);
  pinMode(ena,     OUTPUT);
  digitalWrite(stepPin, LOW);
  digitalWrite(dirPin,  LOW);
  nemaEnable(false);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  cabAllLow();

  for (uint8_t i = 0; i < HOOK_COUNT; i++) {
    pinMode(HOOK_PIN[i], INPUT_PULLUP);
    int v = digitalRead(HOOK_PIN[i]);
    hookRawPrev[i] = v;
    hookStable[i]  = v;
  }

  servoLift();   // шлагбаум поднят — стартовое положение

  loadHooks();

  bootMs        = millis();
  pirRaw        = digitalRead(PIR_PIN);
  pirPinPrev    = pirRaw;
  pirRawSince   = bootMs;
  pirSampleAt   = bootMs;
  pirHighHits   = 0;
  phase         = ST_IDLE;
  phaseAtMs     = bootMs;

  Serial.println();
  Serial.println(F("========================================="));
  Serial.println(F(" AutoRack v7 — PIR / пружина / каретка / MG90S"));
  Serial.println(F(" команды: p r c w 1..4 x s d e f q Q a m"));
  Serial.println(F(" проверка 28BYJ: R=влево L=вправо (400 шагов)"));
  Serial.println(F("========================================="));
  printState();
  Serial.println(F(" [PIR] прогрев 10 с..."));
}

void loop() {
  unsigned long now   = millis();
  unsigned long nowUs = micros();

  updateBeep();
  servoIdleUpdate(now);   // отцепить серво (освободить Timer1) после хода
  pollHooks(now);
  springUpdate(now, nowUs);
  updateCycle(now, nowUs);

  // опрос Serial
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n' || c == ' ') continue;
    handleCommand(c);
  }

  // периодический статус
  static unsigned long lastStatus = 0;
  if (now - lastStatus >= STATUS_PERIOD_MS) {
    lastStatus = now;
    printState();
  }
}
