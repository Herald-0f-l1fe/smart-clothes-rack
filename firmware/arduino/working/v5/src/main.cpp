/*
 * AutoRack — v5: рекомендация самого левого свободного крючка
 *            + "шлагбаум" на серво MG90S + каретка (28BYJ-48 или NEMA17)
 * ==================================================================
 * Идея (как задумано):
 *   1) Человек подошёл -> PIR поймал фронт движения.
 *   2) Программа выбирает САМЫЙ ЛЕВЫЙ СВОБОДНЫЙ крючок (занятость из EEPROM).
 *   3) Каретка едет к этому крючку и "рекламирует" его:
 *        - подъезжает на SAG_STEPS к крючку,
 *        - серво (MG90S) опускает шлагбаум (короткий удар),
 *        - каретка едет ещё SPREAD_STEPS влево — соседние крючки
 *          раздвигаются сильнее, чем раньше,
 *        - серво поднимает шлагбаум,
 *        - каретка возвращается (SPREAD_STEPS вправо),
 *        - серво опускает шлагбаум ВТОРОЙ раз,
 *        - каретка едет вправо HOME_STEPS — рекомендованный крючок
 *          остаётся изолированным (раздвижка "зафиксирована").
 *   4) Человек вешает вещь -> концевик крючка нажимается -> ЗАНЯТ.
 *   5) Если занят РЕКОМЕНДОВАННЫЙ крючок — всё "сжимается" обратно:
 *        - серво опущен, каретка едет вправо HOME_STEPS,
 *        - серво поднят.
 *      Если вещь повесили не туда — через CYCLE_TIMEOUT_MS без новых
 *      занятий раздвижка автоматически убирается.
 *
 * Всё НЕБЛОКИРУЮЩЕЕ: ни одного delay() в рабочем цикле.
 *
 * ------------------------------------------------------------------
 * ПИНЫ v5 (Uno R3):
 *     A0  PIR                    D2  HOOK1            D8  BUZZER
 *     A1  STEP (NEMA17/индекс)   D4  HOOK2            D10 SERVO (MG90S, PWM)
 *     A2  DIR  (NEMA17/индекс)   D5  ULN2003 IN1      D12 HOOK3
 *     A3  EN   (NEMA17/индекс)   D6  ULN2003 IN2      D13 HOOK4
 *     A4  INDEX (каретка)        D7  ULN2003 IN3
 *                                D9  ULN2003 IN4
 *
 *   NEMA17 в v5 используется ТОЛЬКО для поиска индекса каретки (HOME):
 *   пока не нажат концевик A4 — крутим. EN=LOW включает драйвер.
 *
 *   ВНИМАНИЕ (MG90S питание): V+ серво — от ОТДЕЛЬНОГО 5-6 В блока >=1 А,
 *   GND серво обязательно на общий GND. Сигнал — D10 (PWM).
 *   См. WIRING.md.
 *
 * Ручные команды (Serial 9600):
 *   p        — печать состояния
 *   c        — сбросить занятость всех крючков
 *   1..4     — инвертировать флаг занятости крючка (тест без железа)
 *   r        — "реклама" вручную (без PIR)
 *   u        — "разжать" вручную
 *   s        — СТОП: обесточить драйверы, серво поднять
 *   d        — опустить/поднять шлагбаум (проверка серво)
 *   e / f    — NEMA17 EN вкл/выкл
 *   a / m    — авто по PIR вкл/выкл
 *   h        — NEMA17: поиск индекса
 *
 * Прошивка из папки v5:
 *   pio run -t upload
 *   pio device monitor
 */

#include <Arduino.h>
#include <EEPROM.h>
#include <Servo.h>

// ================== ПЕРЕКЛЮЧАТЕЛИ ==================
// 0 = кареткой 28BYJ-48 не управлять (оставить только NEMA17 + серво)
#define USE_28BYJ        0
// 0 = индекс-концевика нет, каретка остаётся где поставили (выровнять руками)
#define INDEX_ENDSWITCH  1

// ================== КОНСТАНТЫ ==================
// --- NEMA17 (только индекс каретки) ---
static const unsigned int  INDEX_STEP_DELAY_US = 2000;   // мкс/шаг (~500 шагов/с)
static const unsigned long NEMA_INDEX_TIMEOUT_MS = 20000UL;

// --- 28BYJ-48 (каретка) ---
static const unsigned int  CARRIAGE_STEP_DELAY_US = 2500; // мкс между фазами

// --- Геометрия "рекламного" движения (в шагах) ---
static const long SAG_STEPS    = 100;   // от центра к крючку
static const long SPREAD_STEPS = 100;   // "раздвижка" влево
static const long HOME_STEPS   = 100;   // возврат вправо (фиксация)

// --- Серво MG90S ---
static const uint8_t SERVO_DROPPED_DEG = 15;    // шлагбаум опущен
static const uint8_t SERVO_LIFTED_DEG  = 85;    // шлагбаум поднят
static const unsigned long SERVO_MOVE_MS = 450; // время на ход
static const unsigned long SERVO_TAP_MS  = 450; // время на "удар"

// --- Время / антидребезг ---
static const unsigned long STATUS_PERIOD_MS = 5000UL;
static const unsigned long PIR_HOLDOFF_MS   = 500UL;
static const unsigned long HOOK_DEBOUNCE_MS = 30UL;
static const unsigned long CYCLE_TIMEOUT_MS = 180000UL;  // 3 мин -> "разжать"
static const unsigned long PIR_WARMUP_MS    = 30000UL;   // HC-SR501 прогрев

static const uint8_t HOOK_COUNT = 4;

// EEPROM
static const int     EEPROM_ADDR_MAGIC = 0;
static const int     EEPROM_ADDR_MASK  = 1;
static const uint8_t EEPROM_MAGIC      = 0xA5;

// ================== ПИНЫ ==================
#define stepPin     A1
#define dirPin      A2
#define ena         A3
#define BUZZER_PIN  8
#define PIR_PIN     A0
#define SERVO_PIN   10
#define INDEX_PIN   A4

#define IN1  5
#define IN2  6
#define IN3  7
#define IN4  9

const uint8_t HOOK_PIN[HOOK_COUNT] = { 2, 4, 12, 13 };

// ================== СОСТОЯНИЕ: КРЮЧКИ ==================
bool          hookOccupied[HOOK_COUNT] = { false, false, false, false };
int           hookRawPrev[HOOK_COUNT]  = { HIGH, HIGH, HIGH, HIGH };
int           hookStable[HOOK_COUNT]   = { HIGH, HIGH, HIGH, HIGH };
unsigned long hookRawSince[HOOK_COUNT] = { 0, 0, 0, 0 };
bool          hooksDirty = false;

int           advertisedHook = -1;

// ================== СОСТОЯНИЕ: СЕРВО ==================
Servo         gate;
bool          gateAttached = false;
bool          gateDropped  = false;

// ================== СОСТОЯНИЕ: КАРЕТКА (28BYJ) ==================
#if USE_28BYJ
static const uint8_t CAB_SEQ[8][4] = {
  {1,0,0,0}, {1,1,0,0}, {0,1,0,0}, {0,1,1,0},
  {0,0,1,0}, {0,0,1,1}, {0,0,0,1}, {1,0,0,1}
};
uint8_t       cabSeqIdx     = 0;
long          cabStepsLeft  = 0;   // + = влево, - = вправо
long          cabStepsDone  = 0;
unsigned long cabLastStepUs = 0;
#endif

// ================== СОСТОЯНИЕ: NEMA17 (ИНДЕКС) ==================
bool          nemaIndexing = false;
unsigned long nemaLastStepUs = 0;
long          nemaStepsDone  = 0;
unsigned long nemaStartMs    = 0;

// ================== ФАЗЫ ЦИКЛА ==================
enum Step {
  ST_IDLE,
  ST_GO_TO_HOOK,
  ST_DROP_1,
  ST_SPREAD_LEFT,
  ST_LIFT_1,
  ST_BACK_MID,
  ST_DROP_2,
  ST_HOME_RIGHT,
  ST_LIFT_2,
  ST_UN_DROP,
  ST_UN_RIGHT,
  ST_UN_LIFT
};

Step          phase     = ST_IDLE;
unsigned long phaseAtMs = 0;
unsigned long advStartMs = 0;   // момент начала текущей "рекламы"

// PIR
int           pirRaw      = LOW;
int           pirPinPrev  = LOW;
unsigned long pirRawSince = 0;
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
  digitalWrite(ena, on ? LOW : HIGH);
}

void nemaStepOnce() {
  digitalWrite(stepPin, HIGH);
  delayMicroseconds(3);
  digitalWrite(stepPin, LOW);
}

void nemaStartIndex() {
#if INDEX_ENDSWITCH
  Serial.println(F(" >> NEMA17: поиск индекса (концевик A4)"));
  nemaIndexing  = true;
  nemaStepsDone = 0;
  nemaStartMs   = millis();
  nemaLastStepUs = micros();
  digitalWrite(dirPin, LOW);
  nemaEnable(true);
  beep(800, 100);
#else
  Serial.println(F(" >> NEMA17: INDEX_ENDSWITCH=0, каретка остаётся как есть"));
#endif
}

void nemaUpdate(unsigned long now, unsigned long nowUs) {
  if (!nemaIndexing) return;

  if (digitalRead(INDEX_PIN) == LOW) {
    nemaEnable(false);
    nemaIndexing = false;
    Serial.print(F(" >> NEMA17: индекс найден, шагов="));
    Serial.println(nemaStepsDone);
    beep(1200, 150);
    return;
  }

  if (now - nemaStartMs > NEMA_INDEX_TIMEOUT_MS) {
    nemaEnable(false);
    nemaIndexing = false;
    Serial.println(F(" !! NEMA17: индекс не найден (таймаут) — проверь A4"));
    return;
  }

  if (nowUs - nemaLastStepUs >= (unsigned long)INDEX_STEP_DELAY_US) {
    nemaLastStepUs = nowUs;
    nemaStepOnce();
    nemaStepsDone++;
  }
}

// ================== 28BYJ-48 ==================
#if USE_28BYJ
void cabApply(uint8_t idx) {
  digitalWrite(IN1, CAB_SEQ[idx][0]);
  digitalWrite(IN2, CAB_SEQ[idx][1]);
  digitalWrite(IN3, CAB_SEQ[idx][2]);
  digitalWrite(IN4, CAB_SEQ[idx][3]);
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
}
#else
// Заглушки, если 28BYJ не используется (нужны, чтобы код компилировался
// при USE_28BYJ=0 — в т.ч. из emergencyStop/setup).
void cabApply(uint8_t) {}
void cabStart(long) {}
bool cabBusy() { return false; }
void cabUpdate(unsigned long) {}
#endif

// ---- Сводка шагов по каретке для логов ----
long cabStepsDoneGlobal() {
#if USE_28BYJ
  return cabStepsDone;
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

// Серво оставляем attach() навсегда: D10 не делит таймер с tone()
// (tone() на таймер2 => D3/D11). Если D10 детачить, а серво поставить
// detach посреди tone() — при повторном attach оно может дёрнуться.
void servoDetachAndIdle() {
  // намеренно ничего (см. комментарий выше)
}


void servoDrop() {
  servoAttach();
  gate.write(SERVO_DROPPED_DEG);
  gateDropped = true;
}

void servoLift() {
  servoAttach();
  gate.write(SERVO_LIFTED_DEG);
  gateDropped = false;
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
  Serial.print(HOOK_COUNT);
  Serial.print(F(", свободно "));
  Serial.println(HOOK_COUNT - busy);
}

void printPending() {
  Serial.print(F("   рекомендованный: "));
  if (advertisedHook < 0) Serial.print(F("нет"));
  else { Serial.print(advertisedHook + 1); }
  Serial.print(F("  phase="));
  switch (phase) {
    case ST_IDLE:        Serial.print(F("IDLE"));        break;
    case ST_GO_TO_HOOK:  Serial.print(F("GO_TO_HOOK"));  break;
    case ST_DROP_1:      Serial.print(F("DROP_1"));      break;
    case ST_SPREAD_LEFT: Serial.print(F("SPREAD_LEFT")); break;
    case ST_LIFT_1:      Serial.print(F("LIFT_1"));      break;
    case ST_BACK_MID:    Serial.print(F("BACK_MID"));    break;
    case ST_DROP_2:      Serial.print(F("DROP_2"));      break;
    case ST_HOME_RIGHT:  Serial.print(F("HOME_RIGHT"));  break;
    case ST_LIFT_2:      Serial.print(F("LIFT_2"));      break;
    case ST_UN_DROP:     Serial.print(F("UN_DROP"));     break;
    case ST_UN_RIGHT:    Serial.print(F("UN_RIGHT"));    break;
    case ST_UN_LIFT:     Serial.print(F("UN_LIFT"));     break;
  }
  Serial.print(F("  servo="));
  Serial.print(gateDropped ? F("ОПУЩЕН") : F("поднят"));
  Serial.print(F("  PIR="));
  Serial.print(pirRaw == HIGH ? F("ДВИЖЕНИЕ") : F("тишина"));
  Serial.print(F("  auto="));
  Serial.println(autoMode ? F("ВКЛ") : F("ВЫКЛ"));
}

void printState() {
  printHooks();
  printPending();
  Serial.print(F("   пины: "));
  for (uint8_t i = 0; i < HOOK_COUNT; i++) {
    Serial.print(F("D"));
    Serial.print(HOOK_PIN[i]);
    Serial.print(F("="));
    Serial.print(digitalRead(HOOK_PIN[i]) == LOW ? F("L") : F("H"));
    if (i + 1 < HOOK_COUNT) Serial.print(F(" "));
  }
  Serial.print(F("  INDEX(A4)="));
  Serial.println(digitalRead(INDEX_PIN) == LOW ? F("нажат") : F("отп."));
}

void startUnadvertise(unsigned long now);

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

        // Если заняли именно рекомендованный крючок — разжимаем.
        if (nowOccupied && advertisedHook == (int)i && phase == ST_IDLE) {
          Serial.print(F(" >> рекомендованный крючок "));
          Serial.print(i + 1);
          Serial.println(F(" занят -> разжимаю (unadvertise)"));
          startUnadvertise(now);
        }
      }
    }
  }

  if (changed) {
    saveHooks();
    printState();
  }
}

// ================== PIR ==================
bool pollPirForRising(unsigned long now) {
  bool rising = false;
  int p = digitalRead(PIR_PIN);

  if (p != pirRaw && (now - pirRawSince) > PIR_HOLDOFF_MS) {
    if (p == HIGH && pirRaw == LOW) rising = true;   // фронт LOW->HIGH
    pirRaw = p;
    pirRawSince = now;
  } else if (p != pirPinPrev) {
    pirRawSince = now;
  }
  pirPinPrev = p;

  return rising;
}

// ================== ЦИКЛ "РЕКЛАМЫ" ==================
void startAdvertise(int hook, unsigned long now) {
  if (hook < 0) {
    Serial.println(F(" >> PIR: движение, но все крючки заняты"));
    beep(300, 250);
    return;
  }
  advertisedHook   = hook;
  advStartMs       = now;

  Serial.print(F(" >> PIR: движение. Рекомендую крючок "));
  Serial.println(hook + 1);
  beep(1000, 100);

  cabStart(SAG_STEPS);
  phase = ST_GO_TO_HOOK;
  phaseAtMs = now;
}

void startUnadvertise(unsigned long now) {
  Serial.println(F(" >> разжимаю крючки (unadvertise)"));
  servoDrop();
  phase   = ST_UN_DROP;
  phaseAtMs = now;
}

void startUnadvertiseById() {
  startUnadvertise(millis());
}

// Предохранитель: драйверы обесточить, серво поднять, фазы обнулить.
void emergencyStop() {
  nemaEnable(false);
  nemaIndexing = false;
  cabStart(0);
  servoLift();
  phase = ST_IDLE;
  advertisedHook = -1;
  advStartMs = 0;
}

void updateCycle(unsigned long now, unsigned long nowUs) {
  cabUpdate(nowUs);

  switch (phase) {
    case ST_IDLE:
      if (autoMode && (now - bootMs) > PIR_WARMUP_MS) {
        if (pollPirForRising(now)) {
          startAdvertise(findLeftmostFreeHook(), now);
        }
      }
      // Авто-разжатие, если рекомендованный крючок так и не заняли.
      // Таймер перезапускается при завершении рекламы (advStartMs).
      if (advertisedHook >= 0 && advStartMs != 0 &&
          (now - advStartMs) >= CYCLE_TIMEOUT_MS) {
        Serial.println(F(" >> CYCLE_TIMEOUT: разжимаю"));
        advStartMs = 0;
        startUnadvertise(now);
      }
      break;

    case ST_GO_TO_HOOK:
      if (!cabBusy()) { servoDrop(); phase = ST_DROP_1; phaseAtMs = now; }
      break;

    case ST_DROP_1:
      if (now - phaseAtMs >= SERVO_TAP_MS) {
        cabStart(SPREAD_STEPS);
        phase = ST_SPREAD_LEFT;
        phaseAtMs = now;
      }
      break;

    case ST_SPREAD_LEFT:
      if (!cabBusy()) { servoLift(); phase = ST_LIFT_1; phaseAtMs = now; }
      break;

    case ST_LIFT_1:
      if (now - phaseAtMs >= SERVO_MOVE_MS) {
        cabStart(-SPREAD_STEPS);
        phase = ST_BACK_MID;
        phaseAtMs = now;
      }
      break;

    case ST_BACK_MID:
      if (!cabBusy()) { servoDrop(); phase = ST_DROP_2; phaseAtMs = now; }
      break;

    case ST_DROP_2:
      if (now - phaseAtMs >= SERVO_TAP_MS) {
        cabStart(-HOME_STEPS);
        phase = ST_HOME_RIGHT;
        phaseAtMs = now;
      }
      break;

    case ST_HOME_RIGHT:
      if (!cabBusy()) { servoLift(); phase = ST_LIFT_2; phaseAtMs = now; }
      break;

    case ST_LIFT_2:
      if (now - phaseAtMs >= SERVO_MOVE_MS) {
        Serial.print(F(" >> крючок "));
        Serial.print(advertisedHook + 1);
        Serial.println(F(" раздвинут (ждут вещь)"));
        beep(1400, 100);
        phase = ST_IDLE;
        advStartMs = now;   // старт таймера "разжать, если не заняли"
      }
      break;

    case ST_UN_DROP:
      if (now - phaseAtMs >= SERVO_TAP_MS) {
        cabStart(-HOME_STEPS);
        phase = ST_UN_RIGHT;
        phaseAtMs = now;
      }
      break;

    case ST_UN_RIGHT:
      if (!cabBusy()) { servoLift(); phase = ST_UN_LIFT; phaseAtMs = now; }
      break;

    case ST_UN_LIFT:
      if (now - phaseAtMs >= SERVO_MOVE_MS) {
        beep(900, 120);
        phase = ST_IDLE;
        advertisedHook = -1;
        advStartMs = 0;
      }
      break;
  }
}

// ================== КОМАНДЫ ==================
void handleSerial() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n' || c == ' ' || c == '\t') continue;

    int idx = c - '1';
    if (idx >= 0 && idx < (int)HOOK_COUNT) {
      uint8_t i = (uint8_t)idx;
      hookOccupied[i] = !hookOccupied[i];
      hooksDirty = true;
      saveHooks();
      Serial.print(F(" >> ручной переключатель: крючок "));
      Serial.println(i + 1);
      printHooks();
      continue;
    }

    switch (c) {
      case 'p': case 'P':
        printState();
        break;

      case 'c': case 'C':
        for (uint8_t i = 0; i < HOOK_COUNT; i++) hookOccupied[i] = false;
        hooksDirty = true;
        saveHooks();
        Serial.println(F(" >> все флаги занятости сброшены"));
        printHooks();
        break;

      case 'r': case 'R':
        if (phase == ST_IDLE) {
          startAdvertise(findLeftmostFreeHook(), millis());
        } else {
          Serial.println(F(" ?? уже идёт реклама, подожди"));
        }
        break;

      case 'u': case 'U':
        if (phase == ST_IDLE) startUnadvertiseById();
        else Serial.println(F(" ?? занят циклом, подожди"));
        break;

      case 's': case 'S':
        Serial.println(F(" >> STOP: обесточиваю драйверы, серво поднимаю"));
        emergencyStop();
        break;

      case 'd': case 'D':
        if (gateDropped) { servoLift(); Serial.println(F(" >> шлагбаум ПОДНЯТ")); }
        else             { servoDrop(); Serial.println(F(" >> шлагбаум ОПУЩЕН")); }
        break;

      case 'e': case 'E':
        nemaEnable(true);
        Serial.println(F(" >> NEMA17 ВКЛ (EN=LOW)"));
        break;

      case 'f': case 'F':
        nemaEnable(false);
        Serial.println(F(" >> NEMA17 ВЫКЛ (EN=HIGH)"));
        break;

      case 'a': case 'A':
        autoMode = true;
        Serial.println(F(" >> авто по PIR ВКЛ"));
        break;

      case 'm': case 'M':
        autoMode = false;
        Serial.println(F(" >> авто по PIR ВЫКЛ"));
        break;

      case 'h': case 'H':
        nemaStartIndex();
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

  pinMode(stepPin, OUTPUT);
  pinMode(dirPin,  OUTPUT);
  pinMode(ena,     OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(PIR_PIN, INPUT);
  pinMode(INDEX_PIN, INPUT_PULLUP);

  for (uint8_t i = 0; i < HOOK_COUNT; i++) {
    pinMode(HOOK_PIN[i], INPUT_PULLUP);
    hookRawPrev[i] = digitalRead(HOOK_PIN[i]);
    hookStable[i]  = hookRawPrev[i];
    hookRawSince[i]= millis();
  }

#if USE_28BYJ
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  cabApply(0);
#endif

  digitalWrite(stepPin, LOW);
  digitalWrite(dirPin,  HIGH);
  nemaEnable(false);

  // На старте серво поднимаем (шлагбаум открыт)
  servoAttach();
  gate.write(SERVO_LIFTED_DEG);
  gateDropped = false;
  delay(SERVO_MOVE_MS);   // единственный delay: только при включении

  Serial.println();
  Serial.println(F("========================================="));
  Serial.println(F(" AutoRack — v5: рекомендация крючков"));
  Serial.println(F("-----------------------------------------"));
  Serial.println(F(" PIR=A0  HOOK1=D2 HOOK2=D4 HOOK3=D12 HOOK4=D13"));
  Serial.println(F(" NEMA17: STEP=A1 DIR=A2 EN=A3  INDEX=A4"));
  Serial.println(F(" 28BYJ:  IN=D5,D6,D7,D9   SERVO: D10 (MG90S)"));
  Serial.println(F(" !! MG90S V+ — от отдельного 5-6В блока, GND общий"));
  Serial.println(F("-----------------------------------------"));
  Serial.println(F(" p=состояние  c=сброс  1..4=инвертировать"));
  Serial.println(F(" r=реклама  u=разжать  s=стоп  d=серво"));
  Serial.println(F(" e/f=NEMA EN  a/m=авто  h=поиск индекса"));
  Serial.println(F("========================================="));

  Serial.print(F("INDEX(A4)="));
  Serial.println(digitalRead(INDEX_PIN) == LOW ? F("нажат") : F("отп."));

  loadHooks();
  printState();

  bootMs = millis();
}

// ================== LOOP ==================
void loop() {
  unsigned long now   = millis();
  unsigned long nowUs = micros();

  handleSerial();
  updateBeep();

  pollHooks(now);

  nemaUpdate(now, nowUs);
  updateCycle(now, nowUs);

  static unsigned long lastStatus = 0;
  if (now - lastStatus >= STATUS_PERIOD_MS) {
    lastStatus = now;
    printState();
  }
}
