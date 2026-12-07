/*
 * ============================================================
 *  NEMA TEST — «воткнул в розетку — мотор крутится»
 * ============================================================
 *
 *  Минимальный скетч для проверки железа:
 *  как только Arduino получил питание — NEMA крутится постоянно.
 *  Никаких концевиков, датчиков, состояний. Только STEP/DIR/EN.
 *
 *  Пины ТАКИЕ ЖЕ, как в основном проекте v10:
 *      STEP   = D3
 *      DIR    = D2
 *      ENABLE = A1   (DRV8825: LOW = включён)
 *
 *  Подключение DRV8825:
 *      STEP   -> D3
 *      DIR    -> D2
 *      EN     -> A1        (LOW = вкл)
 *      VMOT   -> +12..24В  (+ конденсатор 100..220 мкФ)
 *      GND    -> общий GND с Arduino
 *      VDD    -> 5V
 *      RST + SLP -> перемычка (иначе драйвер «спит»)
 *
 *  Ток драйвера: I = Vref * 2 (Rsense = 0.1 Ом).
 *  Для теста выставить Vref ~0.3..0.4 В.
 *
 *  Если мотор НЕ крутится — сначала убедись, что:
 *    1) есть питание VMOT (12..24 В),
 *    2) GND БП и GND Arduino соединены,
 *    3) RST и SLP замкнуты перемычкой,
 *    4) обмотки подключены парами (A+/A-, B+/B-).
 * ============================================================
 */

#include <Arduino.h>

// ---------- ПИНЫ (совпадают с основным проектом v10) ----------
static const uint8_t STEP_PIN   = 3;
static const uint8_t DIR_PIN    = 2;
static const uint8_t ENABLE_PIN = A1;   // LOW = драйвер включён

// ---------- ПАРАМЕТРЫ ВРАЩЕНИЯ ----------
static const unsigned int STEP_DELAY_US = 2000;  // мкс между шагами (меньше = быстрее)
static const bool         DIR_HIGH      = true;  // направление (поменяй, если надо)
static const bool         REVERSE       = false; // инверсия направления

void setup() {
    // Настраиваем пины ОДИН раз.
    pinMode(STEP_PIN,   OUTPUT);
    pinMode(DIR_PIN,    OUTPUT);
    pinMode(ENABLE_PIN, OUTPUT);

    // Включаем драйвер (DRV8825 активен при LOW).
    digitalWrite(ENABLE_PIN, LOW);

    // Направление.
    bool dir = DIR_HIGH;
    if (REVERSE) dir = !dir;
    digitalWrite(DIR_PIN, dir ? HIGH : LOW);

    // STEP в покое — низкий.
    digitalWrite(STEP_PIN, LOW);

    // Короткая пауза, чтобы драйвер вышел из сброса.
    delay(200);
}

void loop() {
    // Один шаг.
    digitalWrite(STEP_PIN, HIGH);
    delayMicroseconds(3);            // DRV8825: STEP >= 1.9 мкс
    digitalWrite(STEP_PIN, LOW);

    // Пауза между шагами задаёт скорость.
    delayMicroseconds(STEP_DELAY_US);
}
