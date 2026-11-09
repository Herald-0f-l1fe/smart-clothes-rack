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
 * Всё НЕБЛОКИРУЮЩЕЕ: delay() есть только в setup().
 *
 * --------------------------------------------------------------------------
 * ПИНЫ v7 — КАК В v5, НИЧЕГО НЕ МЕНЯЛОСЬ (Uno R3):
 *     A0  PIR                      D2  HOOK1            D8  BUZZER
 *     A1  NEMA STEP (пружина)      D4  HOOK2            D10 SERVO (MG90S)
 *     A2  NEMA DIR  (пружина)      D5  ULN2003 IN1      D12 HOOK3
 *     A3  NEMA EN   (пружина)      D6  ULN2003 IN2      D13 HOOK4
 *     A4  INDEX (концевик каретки) D7  ULN2003 IN3
 *                                  D9  ULN2003 IN4
 *
 *   Отличия от v5 только в семантике: NEMA17 крутит пружину (A1/A2/A3),
 *   A4 используется только утилитой `h` (поиск индекса каретки).
 *
 *   MG90S: V+ — от ОТДЕЛЬНОГО 5-6 В блока >=1 А, GND обязательно общий.
 *
 * Ручные команды (Serial 9600, по одному символу):
 *   p    — состояние            r  — старт цикла вручную
 *   c    — сброс занятости      w  — "одежду повесили" вручную
 *   1..4 — инверсия крючка      x  — вернуть всё (только из WAIT_CLOTHES)
 *   s    — СТОП                 d  — серво опустить/поднять
 *   e/f  — NEMA EN вкл/выкл     q/Q — пружина вперёд/назад
 *   a/m  — авто по PIR вкл/выкл h  — поиск индекса каретки
 *
 * Прошивка из папки v7:  pio run -t upload
 */

#include <Arduino.h>
#include <EEPROM.h>
#include <Servo.h>

// ================== ПЕРЕКЛЮЧАТЕЛИ ==================
#define USE_28BYJ        1   // 0 = кареткой не управлять
#define INDEX_ENDSWITCH  1   // 0 = концевика каретки нет

// ================== КОНСТАНТЫ ==================
// --- NEMA17 = пружина ---
static const long          SPRING_STRETCH_STEPS  = 800;
static const long          SPRING_RETURN_STEPS   = 800;
static const unsigned int  SPRING_STEP_DELAY_US  = 1500;
static const unsigned long SPRING_TIMEOUT_MS     = 15000UL;

// --- NEMA17: поиск индекса (ком `h`) ---
static const unsigned long NEMA_INDEX_TIMEOUT_MS = 20000UL;

// --- 28BYJ-48 (каретка) ---
static const unsigned int  CARRIAGE_STEP_DELAY_US = 2500;

// --- Геометрия каретки (в шагах); 0 — все крючки сжаты ---
static const long HOOK_STEP_STEP = 400;
static const long SPREAD_STEPS   = 150;

// --- Серво MG90S ---
static const uint8_t SERVO_DROPPED_DEG   = 15;
static const uint8_t SERVO_LIFTED_DEG    = 85;
static const unsigned long SERVO_MOVE_MS = 450;

// --- Время / антидребезг ---
static const unsigned long STATUS_PERIOD_MS = 5000UL;
static const unsigned long PIR_HOLDOFF_MS   = 500UL;
static const unsigned long HOOK_DEBOUNCE_MS = 30UL;
static const unsigned long CYCLE_TIMEOUT_MS = 180000UL;
static const unsigned long PIR_WARMUP_MS    = 30000UL;
static const unsigned long DONE_HOLD_MS     = 1500UL;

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

int           recommendedHook = -1;

// ================== СЕРВО ==================
Servo         gate;
bool          gateAttached = false;
bool          gateDropped  = false;

// ================== КАРЕТКА (28BYJ) ==================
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
long          carriagePos   = 0;   // логическая позиция каретки

// ================== NEMA (ПРУЖИНА) ==================
bool          springMoving      = false;
long          springStepsLeft   = 0;
long          springStepsDone   = 0;
unsigned long springLastStepUs  = 0;
unsigned long springStartMs     = 0;
int           springDir         = +1;  // +1 растянуть, -1 вернуть
long          springOffset      = 0;

// ================== NEMA (ИНДЕКС, ком `h`) ==================
bool          nemaIndexing    = false;
unsigned long nemaLastStepUs  = 0;
long          nemaStepsDone   = 0;
unsigned long nemaStartMs     = 0;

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
unsigned long bootMs      = 0;

bool          autoMode = true;

// Зуммер
bool          beepActive = false;
unsigned long beepStopAt = 0;
