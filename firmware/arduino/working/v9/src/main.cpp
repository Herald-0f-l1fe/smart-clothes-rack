
#include <Arduino.h>
#include <Servo.h>

// ==================== НАСТРОЙКИ ====================

namespace Config {

    // Подключение компонентов
    const uint8_t PIR = A0;
    const uint8_t STEP = A1;
    const uint8_t DIR = 2;
    const uint8_t ENABLE = 4;

    const uint8_t BUZZER = 8;
    const uint8_t SERVO = 10;
    const uint8_t HOME = 11;

    const uint8_t MOTOR_PINS[] = {5, 6, 7, 9};
    const uint8_t HOOK_PINS[] = {A2, A3, A4, A5};

    const uint8_t HOOK_COUNT =
        sizeof(HOOK_PINS) / sizeof(HOOK_PINS[0]);

    // Геометрия конструкции
    const long HOOK_DISTANCE = 800;
    const long FIRST_HOOK_DISTANCE = HOOK_DISTANCE;
    const long SPREAD_DISTANCE = HOOK_DISTANCE * 3 / 8;

    // Направление вращения каретки
    const bool REVERSE_CARRIAGE = true;

    // Параметры двигателя каретки
    const unsigned long CARRIAGE_SLOW_US = 4000;
    const unsigned long CARRIAGE_FAST_US = 1500;
    const long RAMP_STEPS = 40;

    // Калибровка каретки
    const long HOME_BACKOFF = HOOK_DISTANCE / 8;

    const long HOME_MAX_DISTANCE =
        FIRST_HOOK_DISTANCE +
        (HOOK_COUNT - 1) * HOOK_DISTANCE +
        SPREAD_DISTANCE +
        HOME_BACKOFF;

    // Пружина
    const long SPRING_STEPS = 1000;
    const unsigned long SPRING_PERIOD_US = 2000;
    const unsigned long SPRING_TIMEOUT_MS = 30000;

    const bool REVERSE_SPRING = false;

    // Сервопривод установлен вниз
    const int SERVO_MIN_ANGLE = 85;
    const int SERVO_MAX_ANGLE = 60;
    const bool REVERSE_SERVO = true;

    const unsigned long SERVO_MOVE_MS = 450;

    // Датчики и время ожидания
    const unsigned long HOOK_DEBOUNCE_MS = 30;
    const unsigned long HOME_DEBOUNCE_MS = 5;
    const unsigned long PIR_DEBOUNCE_MS = 500;
    const unsigned long PIR_WARMUP_MS = 1000;

    const unsigned long WAIT_CLOTHES_MS = 180000;
    const unsigned long STATUS_PERIOD_MS = 5000;
    const unsigned long HOME_SETTLE_MS = 30;
}


// ==================== ДАТЧИКИ ====================

class Sensor {
private:
    uint8_t pin;
    bool activeLow;

    bool raw;
    bool stable;

    unsigned long changedAt;
    unsigned long debounce;

public:
    void begin(uint8_t p, bool low,
               unsigned long debounceMs) {

        pin = p;
        activeLow = low;
        debounce = debounceMs;

        pinMode(pin, activeLow ? INPUT_PULLUP : INPUT);

        raw = read();
        stable = raw;
        changedAt = millis();
    }

    bool read() const {
        return digitalRead(pin) ==
               (activeLow ? LOW : HIGH);
    }

    bool update(unsigned long now) {
        bool value = read();

        if (value != raw) {
            raw = value;
            changedAt = now;
        }

        if (raw != stable &&
            now - changedAt >= debounce) {

            stable = raw;
            return true;
        }

        return false;
    }

    bool active() const {
        return stable;
    }
};


// ==================== КАРЕТКА ====================

class Carriage {
private:
    uint8_t sequenceIndex = 0;

    long position = 0;
    long remaining = 0;
    long completed = 0;
    long total = 0;

    int direction = 1;

    unsigned long lastStep = 0;

    void applyStep() {
        static const uint8_t sequence[][4] = {
            {1, 0, 0, 0},
            {1, 1, 0, 0},
            {0, 1, 0, 0},
            {0, 1, 1, 0},
            {0, 0, 1, 0},
            {0, 0, 1, 1},
            {0, 0, 0, 1},
            {1, 0, 0, 1}
        };

        int motorDirection = direction;

        if (Config::REVERSE_CARRIAGE)
            motorDirection = -motorDirection;

        if (motorDirection > 0)
            sequenceIndex = (sequenceIndex + 1) % 8;
        else
            sequenceIndex = (sequenceIndex + 7) % 8;

        for (uint8_t i = 0; i < 4; i++) {
            digitalWrite(
                Config::MOTOR_PINS[i],
                sequence[sequenceIndex][i]
            );
        }
    }

    unsigned long stepPeriod() const {
        long edge = min(completed, remaining - 1);

        if (edge < 0)
            edge = 0;

        if (edge > Config::RAMP_STEPS)
            edge = Config::RAMP_STEPS;

        unsigned long difference =
            Config::CARRIAGE_SLOW_US -
            Config::CARRIAGE_FAST_US;

        return Config::CARRIAGE_SLOW_US -
               difference * edge / Config::RAMP_STEPS;
    }

public:
    void begin() {
        for (uint8_t i = 0; i < 4; i++) {
            pinMode(Config::MOTOR_PINS[i], OUTPUT);
        }

        stop();
    }

    void stop() {
        remaining = 0;

        for (uint8_t i = 0; i < 4; i++) {
            digitalWrite(Config::MOTOR_PINS[i], LOW);
        }
    }

    void move(long steps) {
        if (steps == 0) {
            stop();
            return;
        }

        direction = steps > 0 ? 1 : -1;

        remaining = steps > 0 ? steps : -steps;

        total = remaining;
        completed = 0;
        lastStep = micros();
    }

    void moveTo(long target) {
        move(target - position);
    }

    void update(unsigned long nowUs) {
        if (!busy())
            return;

        unsigned long period = stepPeriod();

        if (nowUs - lastStep < period)
            return;

        lastStep = nowUs;

        applyStep();

        position += direction;
        completed++;
        remaining--;

        // Последняя фаза остаётся включённой до stop()
        // или запуска следующего движения.
    }

    bool busy() const {
        return remaining > 0;
    }

    long getPosition() const {
        return position;
    }

    int getDirection() const {
        return direction;
    }

    void setHome() {
        stop();
        position = 0;
    }
};


// ==================== ПРУЖИНА ====================

class Spring {
private:
    long position = 0;
    long target = 0;

    int direction = 1;

    bool moving = false;
    bool failed = false;

    unsigned long lastStep = 0;
    unsigned long startedAt = 0;

    void step() {
        digitalWrite(Config::STEP, HIGH);
        delayMicroseconds(3);
        digitalWrite(Config::STEP, LOW);
    }

public:
    void begin() {
        pinMode(Config::STEP, OUTPUT);
        pinMode(Config::DIR, OUTPUT);
        pinMode(Config::ENABLE, OUTPUT);

        digitalWrite(Config::STEP, LOW);

        enable(false);
    }

    void enable(bool on) {
        digitalWrite(
            Config::ENABLE,
            on ? LOW : HIGH
        );
    }

    void moveTo(long newTarget) {
        target = constrain(
            newTarget,
            0L,
            Config::SPRING_STEPS
        );

        failed = false;

        if (target == position) {
            moving = false;

            if (position == 0)
                enable(false);

            return;
        }

        direction = target > position ? 1 : -1;

        bool dir = direction > 0;

        if (Config::REVERSE_SPRING)
            dir = !dir;

        digitalWrite(
            Config::DIR,
            dir ? HIGH : LOW
        );

        enable(true);

        moving = true;
        startedAt = millis();
        lastStep = micros();
    }

    void update(unsigned long now,
                unsigned long nowUs) {

        if (!moving)
            return;

        if (now - startedAt >=
            Config::SPRING_TIMEOUT_MS) {

            moving = false;
            failed = true;

            // Не отпускаем натянутую пружину.
            return;
        }

        if (nowUs - lastStep <
            Config::SPRING_PERIOD_US)
            return;

        lastStep = nowUs;

        step();
        position += direction;

        if (position == target) {
            moving = false;

            if (position == 0)
                enable(false);
        }
    }

    void stop() {
        moving = false;

        if (position == 0)
            enable(false);
    }

    bool busy() const {
        return moving;
    }

    bool error() const {
        return failed;
    }

    long getPosition() const {
        return position;
    }
};


// ==================== СЕРВОПРИВОД ====================

class Gate {
private:
    Servo servo;

    bool dropped = false;
    bool moving = false;

    unsigned long startedAt = 0;

    void move(bool down) {
        dropped = down;

        int angle = down
            ? Config::SERVO_MIN_ANGLE
            : Config::SERVO_MAX_ANGLE;

        if (Config::REVERSE_SERVO)
            angle = 180 - angle;

        servo.write(angle);

        startedAt = millis();
        moving = true;
    }

public:
    void begin() {
        servo.attach(Config::SERVO);
        lift();
    }

    void drop() {
        move(true);
    }

    void lift() {
        move(false);
    }

    void toggle() {
        move(!dropped);
    }

    void update(unsigned long now) {
        if (moving &&
            now - startedAt >= Config::SERVO_MOVE_MS) {

            moving = false;
        }
    }

    bool busy() const {
        return moving;
    }

    bool isDropped() const {
        return dropped;
    }
};


// ==================== СОСТОЯНИЯ ====================

enum class State {
    STARTUP,
    IDLE,

    HOME_BACKOFF,
    HOME_SETTLE,
    HOME_SEEK,

    STRETCH,
    TO_HOOK,

    DROP_GATE,
    SPREAD,
    LIFT_GATE,

    WAIT_CLOTHES,

    CLOSE_GATE,
    CLOSE_SPREAD,
    OPEN_GATE,

    RETURN_SPRING,

    ERROR
};

enum class HomePurpose {
    CALIBRATION,
    BEFORE_CYCLE,
    AFTER_CYCLE
};


// ==================== ВЕШАЛКА ====================

class AutoRack {
private:
    Sensor hooks[Config::HOOK_COUNT];
    Sensor home;
    Sensor pir;

    Carriage carriage;
    Spring spring;
    Gate gate;

    State state = State::STARTUP;

    HomePurpose homePurpose =
        HomePurpose::CALIBRATION;

    int selectedHook = -1;

    bool autoMode = true;
    bool pirArmed = false;
    bool homed = false;
    bool manualClothes = false;

    unsigned long stateAt = 0;
    unsigned long bootAt = 0;

    unsigned long lastStatus = 0;

    void beep(unsigned int frequency,
              unsigned long duration) {

        tone(Config::BUZZER, frequency, duration);
    }

    void changeState(State next) {
        state = next;
        stateAt = millis();
    }

    long hookPosition(int index) const {
        return Config::FIRST_HOOK_DISTANCE +
               index * Config::HOOK_DISTANCE;
    }

    int findFreeHook() const {
        for (uint8_t i = 0;
             i < Config::HOOK_COUNT;
             i++) {

            if (!hooks[i].active())
                return i;
        }

        return -1;
    }

    void fail(const __FlashStringHelper* message) {
        carriage.stop();
        spring.stop();

        homed = false;
        autoMode = false;
        pirArmed = false;

        changeState(State::ERROR);

        Serial.print(F("ERROR: "));
        Serial.println(message);

        beep(400, 300);
    }

    void startHome(HomePurpose purpose) {
        homePurpose = purpose;
        homed = false;

        if (home.active() || home.read()) {
            carriage.move(Config::HOME_BACKOFF);
            changeState(State::HOME_BACKOFF);
        }
        else {
            carriage.move(-Config::HOME_MAX_DISTANCE);
            changeState(State::HOME_SEEK);
        }
    }

    void finishHome() {
        carriage.setHome();
        homed = true;

        switch (homePurpose) {
            case HomePurpose::CALIBRATION:

                selectedHook = -1;

                if (spring.getPosition() != 0) {
                    spring.moveTo(0);
                    changeState(State::RETURN_SPRING);
                }
                else {
                    changeState(State::IDLE);
                }

                beep(1000, 80);
                break;

            case HomePurpose::BEFORE_CYCLE:

                selectedHook = findFreeHook();

                if (selectedHook < 0) {
                    spring.moveTo(0);
                    changeState(State::RETURN_SPRING);
                }
                else {
                    carriage.moveTo(
                        hookPosition(selectedHook)
                    );

                    changeState(State::TO_HOOK);
                }

                break;

            case HomePurpose::AFTER_CYCLE:

                spring.moveTo(0);
                changeState(State::RETURN_SPRING);

                break;
        }
    }

    void startCycle() {
        if (state != State::IDLE || !homed)
            return;

        if (spring.busy() || carriage.busy() ||
            gate.busy())
            return;

        selectedHook = findFreeHook();

        if (selectedHook < 0) {
            Serial.println(F("All hooks occupied"));
            beep(400, 150);
            return;
        }

        manualClothes = false;
        pirArmed = false;

        Serial.println(F("Cycle started"));

        spring.moveTo(Config::SPRING_STEPS);
        changeState(State::STRETCH);

        beep(1000, 100);
    }

    void closeHooks() {
        gate.drop();
        changeState(State::CLOSE_GATE);
    }

    void updateSensors(unsigned long now) {
        home.update(now);
        pir.update(now);

        for (uint8_t i = 0;
             i < Config::HOOK_COUNT;
             i++) {

            if (hooks[i].update(now)) {
                Serial.print(F("Hook "));
                Serial.print(i + 1);

                if (hooks[i].active()) {
                    Serial.println(F(": occupied"));
                    beep(1200, 80);
                }
                else {
                    Serial.println(F(": free"));
                    beep(700, 120);
                }
            }
        }

        // Новый цикл разрешается только после
        // возвращения PIR в неактивное состояние.
        if (!pir.active())
            pirArmed = true;
    }

    void updateState(unsigned long now) {

        if (spring.error() && state != State::ERROR) {
            fail(F("Spring timeout"));
            return;
        }

        switch (state) {

            case State::STARTUP:

                if (!gate.busy())
                    startHome(HomePurpose::CALIBRATION);

                break;


            case State::IDLE:

                if (autoMode &&
                    pirArmed &&
                    pir.active() &&
                    now - bootAt >= Config::PIR_WARMUP_MS &&
                    !carriage.busy() &&
                    !spring.busy() &&
                    !gate.busy()) {

                    pirArmed = false;
                    startCycle();
                }

                break;


            case State::HOME_BACKOFF:

                if (!carriage.busy()) {
                    carriage.stop();
                    changeState(State::HOME_SETTLE);
                }

                break;


            case State::HOME_SETTLE:

                if (now - stateAt >=
                    Config::HOME_SETTLE_MS) {

                    if (home.active() || home.read()) {
                        fail(F("HOME switch stuck"));
                        break;
                    }

                    carriage.move(
                        -Config::HOME_MAX_DISTANCE
                    );

                    changeState(State::HOME_SEEK);
                }

                break;


            case State::HOME_SEEK:

                if (home.active()) {
                    finishHome();
                }
                else if (!carriage.busy()) {
                    fail(F("HOME switch not found"));
                }

                break;


            case State::STRETCH:

                if (!spring.busy())
                    startHome(HomePurpose::BEFORE_CYCLE);

                break;


            case State::TO_HOOK:

                if (!carriage.busy()) {
                    carriage.stop();

                    // Крючок мог стать занятым
                    // во время перемещения.
                    if (hooks[selectedHook].active()) {

                        selectedHook = findFreeHook();

                        if (selectedHook < 0) {
                            startHome(
                                HomePurpose::AFTER_CYCLE
                            );
                        }
                        else {
                            carriage.moveTo(
                                hookPosition(selectedHook)
                            );
                        }

                        break;
                    }

                    gate.drop();
                    changeState(State::DROP_GATE);
                }

                break;


            case State::DROP_GATE:

                if (!gate.busy()) {
                    carriage.move(
                        Config::SPREAD_DISTANCE
                    );

                    changeState(State::SPREAD);
                }

                break;


            case State::SPREAD:

                if (!carriage.busy()) {
                    carriage.stop();

                    gate.lift();
                    changeState(State::LIFT_GATE);
                }

                break;


            case State::LIFT_GATE:

                if (!gate.busy()) {
                    changeState(State::WAIT_CLOTHES);

                    Serial.print(F("Use hook "));
                    Serial.println(selectedHook + 1);

                    beep(1400, 100);
                }

                break;


            case State::WAIT_CLOTHES:

                if (hooks[selectedHook].active() ||
                    manualClothes ||
                    now - stateAt >= Config::WAIT_CLOTHES_MS) {

                    closeHooks();
                }

                break;


            case State::CLOSE_GATE:

                if (!gate.busy()) {
                    carriage.moveTo(
                        hookPosition(selectedHook)
                    );

                    changeState(State::CLOSE_SPREAD);
                }

                break;


            case State::CLOSE_SPREAD:

                if (!carriage.busy()) {
                    carriage.stop();

                    gate.lift();
                    changeState(State::OPEN_GATE);
                }

                break;


            case State::OPEN_GATE:

                if (!gate.busy())
                    startHome(HomePurpose::AFTER_CYCLE);

                break;


            case State::RETURN_SPRING:

                if (!spring.busy()) {
                    selectedHook = -1;
                    manualClothes = false;

                    changeState(State::IDLE);

                    Serial.println(F("Cycle completed"));
                    beep(900, 120);
                }

                break;


            case State::ERROR:

                // Автоматические движения запрещены.
                break;
        }
    }

    const char* stateName() const {
        switch (state) {
            case State::STARTUP:
                return "STARTUP";

            case State::IDLE:
                return "IDLE";

            case State::HOME_BACKOFF:
                return "HOME_BACKOFF";

            case State::HOME_SETTLE:
                return "HOME_SETTLE";

            case State::HOME_SEEK:
                return "HOME_SEEK";

            case State::STRETCH:
                return "STRETCH";

            case State::TO_HOOK:
                return "TO_HOOK";

            case State::DROP_GATE:
                return "DROP_GATE";

            case State::SPREAD:
                return "SPREAD";

            case State::LIFT_GATE:
                return "LIFT_GATE";

            case State::WAIT_CLOTHES:
                return "WAIT_CLOTHES";

            case State::CLOSE_GATE:
                return "CLOSE_GATE";

            case State::CLOSE_SPREAD:
                return "CLOSE_SPREAD";

            case State::OPEN_GATE:
                return "OPEN_GATE";

            case State::RETURN_SPRING:
                return "RETURN_SPRING";

            case State::ERROR:
                return "ERROR";
        }

        return "UNKNOWN";
    }

    void printStatus() const {
        Serial.print(F("State: "));
        Serial.print(stateName());

        Serial.print(F(" | Hooks: "));

        for (uint8_t i = 0;
             i < Config::HOOK_COUNT;
             i++) {

            Serial.print(
                hooks[i].active() ? '1' : '0'
            );

            Serial.print(' ');
        }

        Serial.print(F("| Selected: "));
        Serial.print(selectedHook + 1);

        Serial.print(F(" | Carriage: "));
        Serial.print(carriage.getPosition());

        Serial.print(F(" | Spring: "));
        Serial.print(spring.getPosition());

        Serial.print(F(" | HOME: "));
        Serial.print(home.active());

        Serial.print(F(" | PIR: "));
        Serial.print(pir.active());

        Serial.print(F(" | Auto: "));
        Serial.println(autoMode);
    }

    bool manualAllowed() const {
        return state == State::IDLE &&
               !carriage.busy() &&
               !spring.busy() &&
               !gate.busy();
    }

    void command(char c) {
        switch (c) {

            case 'p':
                printStatus();
                break;

            case 'r':
                startCycle();
                break;

            case 'a':
                if (state != State::ERROR)
                    autoMode = true;

                break;

            case 'm':
                autoMode = false;
                break;

            case 'w':
                if (state == State::WAIT_CLOTHES)
                    manualClothes = true;

                break;

            case 'x':
                if (state == State::WAIT_CLOTHES)
                    closeHooks();

                break;

            case 's':
                fail(F("Manual stop"));
                break;

            case 'h':
                if (manualAllowed() ||
                    state == State::ERROR) {

                    autoMode = false;

                    gate.lift();
                    changeState(State::STARTUP);
                }

                break;

            case 'd':
                if (manualAllowed() && !autoMode)
                    gate.toggle();

                break;

            case 'q':
                if (manualAllowed() && !autoMode)
                    spring.moveTo(Config::SPRING_STEPS);

                break;

            case 'Q':
                if (manualAllowed() && !autoMode)
                    spring.moveTo(0);

                break;

            case 'R':
                if (manualAllowed() && !autoMode && homed) {

                    long target =
                        carriage.getPosition() -
                        Config::HOOK_DISTANCE;

                    carriage.moveTo(max(0L, target));
                }

                break;

            case 'L':
                if (manualAllowed() && !autoMode && homed) {

                    long limit =
                        hookPosition(Config::HOOK_COUNT - 1) +
                        Config::SPREAD_DISTANCE;

                    long target =
                        carriage.getPosition() +
                        Config::HOOK_DISTANCE;

                    carriage.moveTo(min(limit, target));
                }

                break;
        }
    }

public:
    void begin() {
        Serial.begin(9600);

        pinMode(Config::BUZZER, OUTPUT);

        carriage.begin();
        spring.begin();

        home.begin(
            Config::HOME,
            true,
            Config::HOME_DEBOUNCE_MS
        );

        pir.begin(
            Config::PIR,
            false,
            Config::PIR_DEBOUNCE_MS
        );

        for (uint8_t i = 0;
             i < Config::HOOK_COUNT;
             i++) {

            hooks[i].begin(
                Config::HOOK_PINS[i],
                true,
                Config::HOOK_DEBOUNCE_MS
            );
        }

        gate.begin();

        bootAt = millis();
        pirArmed = !pir.active();

        changeState(State::STARTUP);

        Serial.println(F("AutoRack started"));
        Serial.println(F("Commands: p r a m w x s h d q Q R L"));
    }

    void update() {
        unsigned long now = millis();

        updateSensors(now);
        gate.update(now);

        // Проверяем физический концевик до шага.
        if (carriage.busy() &&
            carriage.getDirection() < 0 &&
            home.read()) {

            if (state == State::HOME_SEEK) {
                // Ждём подтверждения антидребезга,
                // не продолжая движение в упор.
            }
            else if (state == State::IDLE) {
                carriage.setHome();
            }
            else {
                fail(F("Unexpected HOME contact"));
            }
        }
        else {
            carriage.update(micros());
        }

        spring.update(millis(), micros());

        updateState(millis());

        if (Serial.available() > 0) {
            char c = Serial.read();
            command(c);
        }

        // Диагностика не мешает движению моторов.
        if (now - lastStatus >=
                Config::STATUS_PERIOD_MS &&
            !carriage.busy() &&
            !spring.busy() &&
            !gate.busy()) {

            lastStatus = now;
            printStatus();
        }
    }
};


// ==================== ARDUINO ====================

AutoRack rack;

void setup() {
    rack.begin();
}

void loop() {
    rack.update();
}