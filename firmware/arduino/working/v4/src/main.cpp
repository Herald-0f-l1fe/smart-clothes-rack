/*
 * AutoRack — v4: учёт занятости 4 крючков + цикл по движению
 * ==================================================================
 * (Arduino Uno + NEMA 17 / DRV8825 + 4 концевика + зуммер + PIR)
 *
 * ЧТО ДЕЛАЕТ
 * ----------
 * 1) На рейке 4 крючка. На каждом крючке стоит концевик (микрик).
 *    Повесили одежду -> крючок просел -> концевик НАЖАЛСЯ.
 * 2) Нажатие фиксируется как "ЗАНЯТ" и СОХРАНЯЕТСЯ (в EEPROM — то есть
 *    переживает перезагрузку/отключение питания). Сняли одежду ->
 *    концевик отпустился -> "СВОБОДЕН" (тоже сохраняется).
 * 3) Каждое изменение занятости сопровождается коротким "писком"
 *    зуммера (на занятие — восходящий, на освобождение — нисходящий).
 * 4) При каждом изменении (и раз в 5 с) печатается сводка:
 *      HOOKS: [1] ЗАНЯТ  [2] СВОБОДЕН  [3] ЗАНЯТ  [4] СВОБОДЕН
 *             занято 2 / 4, свободно 2
 * 5) КАК В v3: при обнаружении движения (PIR, фронт LOW->HIGH) мотор
 *    крутится на STEPS_PER_LEG шагов в ту же сторону, что и в v3
 *    (DIR=HIGH — "вперёд"). Затем мотор обесточивается, ждём
 *    BACK_DELAY_MS (3 с) и КРУТИМ ОБРАТНО на те же STEPS_PER_LEG
 *    шагов (DIR=LOW), после чего обесточиваем и ждём следующего движения.
 *
 * ВАЖНО:
 *   - Цикл запускается только по НОВОМУ движению (фронт), а не по уровню.
 *   - Пока идёт цикл (вперёд / пауза / назад), новые срабатывания PIR
 *     игнорируются, но концевики крючков продолжают опрашиваться.
 *   - Занятость хранится в EEPROM: занято, если концевик нажат
 *     ИЛИ в EEPROM записано "занято" (на случай, если вещь чуть
 *     приподняли и концевик на миг отпустился).
 *
 * ------------------------------------------------------------------
 * РАСПИНОВКА (мотор/зуммер/PIR — как в v1..v3, не меняем):
 *   STEP       -> A1
 *   DIR        -> A2
 *   EN         -> A3      LOW = драйвер включён
 *   BUZZER     -> D8
 *   PIR OUT    -> A0
 *
 *   Концевики крючков (NO -> пин, COM -> GND, INPUT_PULLUP):
 *   HOOK1      -> D2      LOW = нажат = крючок ЗАНЯТ   (уже подключён)
 *   HOOK2      -> D4                                   (уже подключён)
 *   HOOK3      -> A4                                  (новый)
 *   HOOK4      -> A5                                  (новый)
 *
 *   Свободных цифровых пинов мало (ШД занимает A1..A3), поэтому:
 *   - D13 отдан под 4-й концевик, встроенный LED больше НЕ мигает;
 *     статус работы показываем зуммером.
 *   - D0/D1 (RX/TX) не используем — это Serial (монитор + печать сводки).
 *   - D3/D11 не используем — их держит tone() (таймер2) для зуммера.
 *   - D12 = MISO (ICSP): свободен, если к ICSP-гребёнке ничего не подключено.
 *
 * ------------------------------------------------------------------
 * РУЧНЫЕ КОМАНДЫ (Serial, 9600):
 *   p — напечатать состояние (крючки + фаза цикла)
 *   c — сбросить занятость всех крючков (очистить EEPROM-флаги)
 *   1..4 — инвертировать флаг занятости крючка (для теста без железа)
 *   r — запустить цикл вручную (вперёд STEPS_PER_LEG -> 3 с -> назад)
 *   s — СТОП (прервать цикл сейчас)
 *   e / f — драйвер ВКЛ / ВЫКЛ
 *   a / m — авто по PIR ВКЛ / ВЫКЛ
 *
 * Прошивка (из папки v4):
 *   pio run -t upload
 *   pio device monitor
 */

#include <Arduino.h>
#include <EEPROM.h>

// ================== КОНСТАНТЫ ==================
static const unsigned int  STEP_DELAY_US    = 2000;      // мкс/шаг (~500 шагов/с)
static const unsigned long STEPS_PER_LEG    = 2000UL;   // шагов за одно срабатывание
static const unsigned long STATUS_PERIOD_MS = 5000UL;    // сводка раз в 5 с
static const unsigned long PIR_HOLDOFF_MS   = 500UL;     // антидребезг по PIR
static const unsigned long HOOK_DEBOUNCE_MS = 30UL;      // антидребезг по концевикам
static const unsigned long BACK_DELAY_MS    = 3000UL;    // пауза после хода вперёд перед реверсом

static const uint8_t  HOOK_COUNT = 4;

// EEPROM: байт "магии" + байт с битовой маской занятости
static const int      EEPROM_ADDR_MAGIC = 0;
static const int      EEPROM_ADDR_MASK  = 1;
static const uint8_t  EEPROM_MAGIC      = 0xA5;

// ================== ПИНЫ ==================
#define stepPin       A1
#define dirPin        A2
#define ena           A3
#define BUZZER_PIN    8
#define PIR_PIN       A0

// D13 больше не LED — там 4-й концевик. D12 — свободный MISO.
//
// ПРОБЛЕМА D13: на Uno к этому пину припаян встроенный LED с резистором
// (на GND через ~1 кОм), он же SCK (ICSP). Поэтому INPUT_PULLUP на нём
// читается нестабильно: когда микрик NO разомкнут ("отпущен"), пин не
// висит в воздухе чисто, а садится через LED-резистор -> можно не увидеть
// фронт или видеть "занято" постоянно. Симптом "микрик на D13 не пищит"
// — ровно это.
//
// Лечится одним из способов (см. WIRING.md):
//   1) пересадить 4-й концевик на другой свободный пин и поправить HOOK_PIN[3];
//   2) оставить D13, но добавить внешнюю подтяжку 4.7..10 кОм к +5В;
//   3) переподключить микрик как NC: COM -> +5В, NC -> D13 (тогда "отпущен"=HIGH,
//      "нажат" = LOW через внешний резистор на GND) — сложнее.
//
// Ниже HOOK_PIN — как сейчас; поменяй индекс 3 при пересадке.
const uint8_t HOOK_PIN[HOOK_COUNT] = { 2, 4, A4, A5 };   // D2, D4, D12, D13

// ================== СОСТОЯНИЕ ==================
// --- Крючки ---
bool          hookOccupied[HOOK_COUNT] = { false, false, false, false };
int           hookRawPrev[HOOK_COUNT]   = { HIGH, HIGH, HIGH, HIGH };
int           hookStable[HOOK_COUNT]    = { HIGH, HIGH, HIGH, HIGH };
unsigned long hookRawSince[HOOK_COUNT]  = { 0, 0, 0, 0 };
bool          hooksDirty = false;      // нужно сохранить в EEPROM

// --- Цикл мотора (как в v3) ---
enum Phase {
  PH_WAIT,        // ждём нового движения
  PH_FORWARD,     // крутим вперёд STEPS_PER_LEG шагов
  PH_PAUSE,       // мотор обесточен, ждём BACK_DELAY_MS перед реверсом
  PH_BACKWARD,    // крутим назад те же STEPS_PER_LEG шагов
  PH_DONE         // цикл завершён (сразу -> PH_WAIT)
};

Phase         phase          = PH_WAIT;
unsigned long phaseStartedMs = 0;      // когда началась PH_PAUSE
unsigned long lastStepUs     = 0;
unsigned long stepsThisLeg   = 0;
unsigned long lastStatusMs   = 0;
bool          autoMode       = true;

// --- PIR ---
int           pirRaw         = LOW;
int           pirPinPrev     = LOW;
unsigned long pirRawSince    = 0;

// --- Зуммер (неблокирующий) ---
bool          beepActive     = false;
unsigned long beepStopAt     = 0;

// ================== ХЕЛПЕРЫ: МОТОР ==================
void motorEnable(bool on) {
  digitalWrite(ena, on ? LOW : HIGH);
}

void stepOnce() {
  digitalWrite(stepPin, HIGH);
  delayMicroseconds(3);
  digitalWrite(stepPin, LOW);
}

// ================== ХЕЛПЕРЫ: ЗУММЕР ==================
void beep(uint16_t freq, unsigned long ms) {
  tone(BUZZER_PIN, freq);
  beepActive  = true;
  beepStopAt  = millis() + ms;
}

void updateBeep() {
  if (beepActive && millis() >= beepStopAt) {
    noTone(BUZZER_PIN);
    beepActive = false;
  }
}

// ================== ХЕЛПЕРЫ: EEPROM ==================
uint8_t hooksMask() {
  uint8_t m = 0;
  for (uint8_t i = 0; i < HOOK_COUNT; i++) {
    if (hookOccupied[i]) m |= (1 << i);
  }
  return m;
}

void saveHooks() {
  if (!hooksDirty) return;
  EEPROM.update(EEPROM_ADDR_MASK, hooksMask());   // update() не пишет, если не изменилось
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
  for (uint8_t i = 0; i < HOOK_COUNT; i++) {
    hookOccupied[i] = (m & (1 << i)) != 0;
  }
  Serial.print(F(" [EEPROM] восстановлено, маска="));
  Serial.println(m, BIN);
}

// ================== ПЕЧАТЬ СОСТОЯНИЯ ==================
void printHooks() {
  uint8_t busy = 0;
  Serial.print(F("HOOKS: "));
  for (uint8_t i = 0; i < HOOK_COUNT; i++) {
    Serial.print(F("["));
    Serial.print(i + 1);
    Serial.print(F("] "));
    if (hookOccupied[i]) { Serial.print(F("ЗАНЯТ  ")); busy++; }
    else                 { Serial.print(F("СВОБОДЕН ")); }
  }
  Serial.print(F("| занято "));
  Serial.print(busy);
  Serial.print(F(" / "));
  Serial.print(HOOK_COUNT);
  Serial.print(F(", свободно "));
  Serial.println(HOOK_COUNT - busy);
}

void printState() {
  printHooks();

  const char* ph = "WAIT";
  switch (phase) {
    case PH_WAIT:     ph = "WAIT";     break;
    case PH_FORWARD:  ph = "FORWARD";  break;
    case PH_PAUSE:    ph = "PAUSE";    break;
    case PH_BACKWARD: ph = "BACKWARD"; break;
    default:          ph = "DONE";     break;
  }
  Serial.print(F("   phase="));
  Serial.print(ph);
  Serial.print(F("  steps="));
  Serial.print(stepsThisLeg);
  Serial.print(F("/"));
  Serial.print(STEPS_PER_LEG);
  Serial.print(F("  PIR="));
  Serial.print(pirRaw == HIGH ? F("ДВИЖЕНИЕ") : F("тишина"));
  Serial.print(F("  auto="));
  Serial.println(autoMode ? F("ВКЛ") : F("ВЫКЛ"));

  // Сырое состояние пинов — удобно при отладке проводки
  Serial.print(F("   пины: "));
  for (uint8_t i = 0; i < HOOK_COUNT; i++) {
    Serial.print(F("D"));
    Serial.print(HOOK_PIN[i]);
    Serial.print(F("="));
    Serial.print(digitalRead(HOOK_PIN[i]) == LOW ? F("L") : F("H"));
    if (i + 1 < HOOK_COUNT) Serial.print(F(" "));
  }
  Serial.println();
}

// ================== ОПРОС КОНЦЕВИКОВ ==================
// Антидребезг + фиксация "занят/свободен" с сохранением в EEPROM.
void pollHooks(unsigned long now) {
  bool changed = false;

  for (uint8_t i = 0; i < HOOK_COUNT; i++) {
    int p = digitalRead(HOOK_PIN[i]);

    // Если пин дёрнулся — сбрасываем таймер стабильности
    if (p != hookRawPrev[i]) {
      hookRawPrev[i]  = p;
      hookRawSince[i] = now;
      continue;                     // ещё не стабильно
    }

    // Пин стабилен нужное время и отличается от учтённого -> событие
    if (p != hookStable[i] && (now - hookRawSince[i]) >= HOOK_DEBOUNCE_MS) {
      hookStable[i] = p;
      bool nowOccupied = (p == LOW);      // LOW = нажат = вещь висит

      if (nowOccupied != hookOccupied[i]) {
        hookOccupied[i] = nowOccupied;
        changed = true;

        Serial.println();
        if (nowOccupied) {
          Serial.print(F(" ++ Крючок "));
          Serial.print(i + 1);
          Serial.println(F(" ЗАНЯТ  (концевик нажат, вещь повесили)"));
          beep(1200, 80);             // высокий "писк" — занято
        } else {
          Serial.print(F(" -- Крючок "));
          Serial.print(i + 1);
          Serial.println(F(" СВОБОДЕН (концевик отпущен, вещь сняли)"));
          beep(700, 120);             // низкий — освободилось
        }
        hooksDirty = true;
      }
    }
  }

  if (changed) {
    saveHooks();
    printState();
  }

  // РАДАР: раз в 2 с печатаем СЫРЫЕ уровни пинов, даже если события не было.
  // Так видно, что реально приходит с D13, когда жмёшь микрик:
  // если при нажатии уровень не меняется (всегда H или всегда L) —
  // проблема в проводке/пине, а не в логике.
  static unsigned long lastRadar = 0;
  if (now - lastRadar >= 2000UL) {
    lastRadar = now;
    Serial.print(F(" [PIN] "));
    for (uint8_t i = 0; i < HOOK_COUNT; i++) {
      Serial.print(F("D"));
      Serial.print(HOOK_PIN[i]);
      Serial.print(F("="));
      Serial.print(digitalRead(HOOK_PIN[i]) == LOW ? F("L") : F("H"));
      if (i + 1 < HOOK_COUNT) Serial.print(F(" "));
    }
    Serial.println();
  }
}

// ================== PIR: фронт движения ==================
bool pollPirForRising(unsigned long now) {
  bool rising = false;
  int p = digitalRead(PIR_PIN);

  if (p != pirRaw && (now - pirRawSince) > PIR_HOLDOFF_MS) {
    if (p == HIGH && pirRaw == LOW) rising = true;
    pirRaw = p;
    pirRawSince = now;
  } else if (p != pirPinPrev) {
    pirRawSince = now;
  }
  pirPinPrev = p;

  return rising;
}

// ================== ЦИКЛ МОТОРА ==================
// Запустить один ход: фаза, направление, сброс счётчика шагов.
void startLeg(Phase p, uint8_t dirLevel) {
  stepsThisLeg = 0;
  phase        = p;
  lastStepUs   = micros();
  digitalWrite(dirPin, dirLevel);
  motorEnable(true);
}

void beginCycle(const __FlashStringHelper* why) {
  Serial.print(F(" >> CYCLE START ("));
  Serial.print(why);
  Serial.print(F("): вперёд "));
  Serial.print(STEPS_PER_LEG);
  Serial.println(F(" шагов (DIR=HIGH), затем реверс через 3 с"));
  printHooks();

  startLeg(PH_FORWARD, HIGH);      // то же направление, что в v3
}

void abortCycle(const __FlashStringHelper* why) {
  if (phase == PH_WAIT || phase == PH_DONE) return;
  phase = PH_WAIT;
  digitalWrite(dirPin, HIGH);      // вернуть стартовое направление
  motorEnable(false);
  Serial.print(F(" >> ABORT ("));
  Serial.print(why);
  Serial.println(F(")"));
}

void updateCycle(unsigned long now, unsigned long nowUs) {
  switch (phase) {
    case PH_WAIT:
      if (autoMode && pollPirForRising(now)) {
        beginCycle(F("PIR: движение"));
      }
      break;

    case PH_FORWARD:
      if (nowUs - lastStepUs >= (unsigned long)STEP_DELAY_US) {
        lastStepUs = nowUs;
        stepOnce();
        stepsThisLeg++;
        if (stepsThisLeg >= STEPS_PER_LEG) {
          Serial.print(F(" >> вперёд готово, мотор обесточен, ждём "));
          Serial.print(BACK_DELAY_MS / 1000UL);
          Serial.println(F(" с до реверса"));
          motorEnable(false);
          phase = PH_PAUSE;
          phaseStartedMs = now;
        }
      }
      break;

    case PH_PAUSE:
      if (now - phaseStartedMs >= BACK_DELAY_MS) {
        Serial.print(F(" >> пауза вышла, назад "));
        Serial.print(STEPS_PER_LEG);
        Serial.println(F(" шагов (DIR=LOW)"));
        startLeg(PH_BACKWARD, LOW);   // обратное направление
      }
      break;

    case PH_BACKWARD:
      if (nowUs - lastStepUs >= (unsigned long)STEP_DELAY_US) {
        lastStepUs = nowUs;
        stepOnce();
        stepsThisLeg++;
        if (stepsThisLeg >= STEPS_PER_LEG) {
          Serial.println(F(" >> назад готово, цикл завершён, мотор обесточен"));
          motorEnable(false);
          digitalWrite(dirPin, HIGH);   // вернуть стартовое направление
          phase = PH_DONE;
        }
      }
      break;

    case PH_DONE:
      phase = PH_WAIT;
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
      case 'd': case 'D':
        // Непрерывный "радар" пинов: печатает уровни каждые ~2 с,
        // даже без событий. Помогает поймать "микрик не виден".
        Serial.print(F(" [PIN] "));
        for (uint8_t i = 0; i < HOOK_COUNT; i++) {
          Serial.print(F("D"));
          Serial.print(HOOK_PIN[i]);
          Serial.print(F("="));
          Serial.print(digitalRead(HOOK_PIN[i]) == LOW ? F("L(замкнут)") : F("H(отп.)"));
          if (i + 1 < HOOK_COUNT) Serial.print(F("  "));
        }
        Serial.println();
        break;
      case 'c': case 'C':
        for (uint8_t i = 0; i < HOOK_COUNT; i++) hookOccupied[i] = false;
        hooksDirty = true;
        saveHooks();
        Serial.println(F(" >> все крючки помечены СВОБОДНЫМИ"));
        printHooks();
        break;
      case 'r': case 'R':
        abortCycle(F("новый ручной цикл"));
        beginCycle(F("вручную"));
        break;
      case 's': case 'S':
        abortCycle(F("вручную"));
        break;
      case 'e': case 'E':
        motorEnable(true);
        Serial.println(F(" >> драйвер ВКЛ (EN=LOW)"));
        break;
      case 'f': case 'F':
        motorEnable(false);
        Serial.println(F(" >> драйвер ВЫКЛ (EN=HIGH)"));
        break;
      case 'a': case 'A':
        autoMode = true;
        Serial.println(F(" >> авто по PIR ВКЛ"));
        break;
      case 'm': case 'M':
        autoMode = false;
        Serial.println(F(" >> авто по PIR ВЫКЛ (только ручной r)"));
        break;
      default:
        Serial.print(F(" ?? неизвестная команда '"));
        Serial.print(c);
        Serial.println(F("'"));
        break;
    }
  }
}

// ================== LED ==================
// ВНИМАНИЕ: D13 занят 4-м концевиком, поэтому встроенный LED не мигаем.
// Роль "я живой / идёт работа" выполняет зуммер (beep при событиях).

// ================== SETUP ==================
void setup() {
  Serial.begin(9600);

  pinMode(stepPin, OUTPUT);
  pinMode(dirPin,  OUTPUT);
  pinMode(ena,     OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(PIR_PIN, INPUT);
  for (uint8_t i = 0; i < HOOK_COUNT; i++) {
    pinMode(HOOK_PIN[i], INPUT_PULLUP);
  }

  digitalWrite(stepPin, LOW);
  digitalWrite(dirPin,  HIGH);
  motorEnable(false);

  delay(200);

  Serial.println();
  Serial.println(F("========================================="));
  Serial.println(F(" AutoRack — v4: занятость 4 крючков + мотор"));
  Serial.println(F("-----------------------------------------"));
  Serial.println(F(" STEP=A1 DIR=A2 EN=A3 PIR=A0 BUZZER=D8"));
  Serial.println(F(" HOOK1=D2 HOOK2=D4 HOOK3=D12 HOOK4=D13"));
  Serial.println(F(" (D13 занят концевиком, LED не мигает)"));
  Serial.println(F(" p=состояние  d=радар пинов  c=сброс"));
  Serial.println(F(" 1..4=инверсия флага  r=цикл  s=стоп"));
  Serial.println(F(" e/f=драйвер  a/m=авто"));
  Serial.println(F("========================================="));

  loadHooks();

  // Стартовое состояние пинов — чтобы не считать "нажатием" то,
  // что уже было нажато при включении.
  unsigned long t0 = millis();
  for (uint8_t i = 0; i < HOOK_COUNT; i++) {
    hookRawPrev[i]  = digitalRead(HOOK_PIN[i]);
    hookStable[i]   = hookRawPrev[i];
    hookRawSince[i] = t0;
  }

  beep(900, 200);
  printState();
}

// ================== LOOP ==================
void loop() {
  unsigned long now   = millis();
  unsigned long nowUs = micros();

  handleSerial();
  pollHooks(now);            // концевики крючков — всегда
  updateCycle(now, nowUs);   // PIR -> шаги
  updateBeep();

  // Периодическая сводка (чтобы видеть занятость, даже если ничего не менялось)
  if (now - lastStatusMs >= STATUS_PERIOD_MS) {
    lastStatusMs = now;
    printHooks();
  }
}
