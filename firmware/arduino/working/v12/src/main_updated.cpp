
#include <Arduino.h>
#include <Servo.h>


// ==================== НАСТРОЙКИ ====================

namespace Config {

    // PIR
    const uint8_t PIR = A0;

    // Красная плата DRV8825
    const uint8_t STEP = A1;
    const uint8_t DIR = 2;
    const uint8_t ENABLE = 3;

    // Зуммер и сервопривод
    const uint8_t BUZZER = 8;
    const uint8_t SERVO = 10;

    // Концевики калибровки
    const uint8_t HOME = A5;
    const uint8_t SPRING_LIMIT = 9;

    // Зелёная плата ULN2003: IN1, IN2, IN3, IN4
    const uint8_t MOTOR_PINS[] = {7, 6, 5, 4};

    // Концевики от HOME справа налево: Hook 1 (A3) у HOME.
    const uint8_t HOOK_PINS[] = {A3, A4, A2, 12, 11};

    const uint8_t HOOK_COUNT =
        sizeof(HOOK_PINS) / sizeof(HOOK_PINS[0]);
    
    // Геометрия конструкции
    const long HOOK_DISTANCE = 975;
    const long HOOK_MIN_GAP = 650;
    const long SPREAD_DISTANCE = HOOK_DISTANCE - HOOK_MIN_GAP;
    const long NEIGHBOR_APPROACH_OFFSET = 260; // 2 см до точки контакта.
    const long LEFT_RESTORE_APPROACH_OFFSET = 520; // 4 см левее сдвинутого левого крючка.

    // Отход от крючка перед поднятием рычага (5 мм).
    const long GATE_RELEASE_DISTANCE = 65;
    const long FIRST_HOOK_DISTANCE = 0;

    // Порядок физических крючков в HOOK_PINS.
    const bool HOOK_ORDER_LEFT_TO_RIGHT = false;

    static_assert(HOOK_MIN_GAP > 0 && HOOK_MIN_GAP < HOOK_DISTANCE,
                  "Invalid hook gap");

    // Направление вращения каретки
    const bool REVERSE_CARRIAGE = true;

    // Скорость каретки
    const unsigned long CARRIAGE_SLOW_US = 4000;
    const unsigned long CARRIAGE_FAST_US = 1500;
    const long CARRIAGE_LENGTH = 3900;
    const long RAMP_STEPS = 40;

    // Калибровка каретки
    const long HOME_BACKOFF = HOOK_DISTANCE / 8;

    const long HOME_MAX_DISTANCE = CARRIAGE_LENGTH + HOME_BACKOFF;

    // Пружина и NEMA
    const long SPRING_MAX_STEPS = 10000;
    const unsigned long SPRING_PERIOD_US = 2000;
    const unsigned long SPRING_TIMEOUT_MS = 30000;
    const unsigned long SPRING_DEBOUNCE_MS = 5;

    const bool REVERSE_SPRING = false;

    // Сервопривод
    const int SERVO_MIN_ANGLE = 55;
    const int SERVO_MAX_ANGLE = 130;
    const bool REVERSE_SERVO = false;

    const unsigned long SERVO_MOVE_MS = 700;

    // Датчики
    const unsigned long HOOK_DEBOUNCE_MS = 30;
    const unsigned long HOME_DEBOUNCE_MS = 5;
    const unsigned long PIR_DEBOUNCE_MS = 50;
    const unsigned long PIR_WARMUP_MS = 40000;

    // Время ожидания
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

        completed = 0;
        lastStep = micros();
    }

    void moveTo(long target) {
        move(target - position);
    }

    void update(unsigned long nowUs) {
        if (!busy())
            return;

        if (nowUs - lastStep < stepPeriod())
            return;

        lastStep = nowUs;

        applyStep();

        position += direction;
        completed++;
        remaining--;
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
    Sensor limit;

    // Количество выполненных шагов от исходного положения
    long position = 0;

    int direction = 1;

    bool moving = false;
    bool holding = false;
    bool positionUnknown = false;

    const __FlashStringHelper* fault = nullptr;

    unsigned long lastStep = 0;
    unsigned long startedAt = 0;

    void enable(bool on) {
        digitalWrite(Config::ENABLE, on ? LOW : HIGH);
        holding = on;
    }

    void step() {
        digitalWrite(Config::STEP, HIGH);
        delayMicroseconds(3);
        digitalWrite(Config::STEP, LOW);
    }

    void startMotion(int dir) {
        direction = dir;

        bool motorDirection = direction > 0;

        if (Config::REVERSE_SPRING)
            motorDirection = !motorDirection;

        digitalWrite(
            Config::DIR,
            motorDirection ? HIGH : LOW
        );

        enable(true);

        moving = true;

        startedAt = millis();
        lastStep = micros();
    }

    void setFault(const __FlashStringHelper* message) {
        fault = message;
        stop();
    }

    // Останавливаем вращение, сохраняя питание двигателя
    void hold() {
        moving = false;

        digitalWrite(Config::STEP, LOW);

        enable(true);
    }

public:
    void begin() {
        limit.begin(
            Config::SPRING_LIMIT,
            true,
            Config::SPRING_DEBOUNCE_MS
        );

        digitalWrite(Config::ENABLE, HIGH);
        pinMode(Config::ENABLE, OUTPUT);

        pinMode(Config::STEP, OUTPUT);
        pinMode(Config::DIR, OUTPUT);

        digitalWrite(Config::STEP, LOW);

        enable(false);

        // Если при включении концевик уже нажат,
        // исходное положение пружины неизвестно.
        if (limit.active()) {
            positionUnknown = true;

            setFault(F("Spring limit pressed at startup"));
        }
    }

        // Раскручиваем NEMA до нажатия концевика пружины (D9)
    void stretch() {
        if (fault != nullptr)
            return;

        if (limit.read() || limit.active()) {

            if (position == 0) {
                setFault(F("Unexpected spring limit"));
            }
            else {
                hold();
            }

            return;
        }

        startMotion(1);
    }

    // Возвращаем пружину по количеству сделанных шагов
    void retract() {
        if (fault != nullptr)
            return;

        if (position == 0) {
            if (limit.read()) {
                setFault(F("Spring limit still pressed"));
                return;
            }

            moving = false;
            enable(false);

            return;
        }

        startMotion(-1);
    }

    void update(unsigned long now,
                unsigned long nowUs) {

        limit.update(now);

        if (!moving)
            return;

        if (now - startedAt >=
            Config::SPRING_TIMEOUT_MS) {

            setFault(F("Spring timeout"));
            return;
        }

        // При раскрутке контролируем концевик.
        if (direction > 0) {

            // Как только контакт замкнулся,
            // сразу прекращаем подавать STEP.
            if (limit.read() || limit.active()) {

                // После подтверждения контакта
                // оставляем NEMA под током.
                if (limit.read() && limit.active()) {
                    hold();

                    Serial.println(
                        F("Spring limit reached. Motor holding.")
                    );
                }

                return;
            }

            // Ограничение на случай поломки концевика.
            if (position >= Config::SPRING_MAX_STEPS) {
                setFault(F("Spring limit not reached"));
                return;
            }
        }

        if (nowUs - lastStep <
            Config::SPRING_PERIOD_US)
            return;

        lastStep = nowUs;

        step();
        position += direction;

        // При обратном движении концевик пружины (D9)
        // не препятствует отходу от него.
        if (direction < 0 && position <= 0) {
            position = 0;

            if (limit.read()) {
                setFault(F("Spring limit did not release"));
                return;
            }

            moving = false;

            // Исходное положение достигнуто.
            enable(false);
        }
    }

    void stop() {
        moving = false;

        digitalWrite(Config::STEP, LOW);

        // Натянутую пружину нельзя резко отпускать.
        if (position != 0 ||
            limit.read() ||
            positionUnknown) {

            enable(true);
        }
        else {
            enable(false);
        }
    }

    bool clearFault() {
        if (positionUnknown)
            return false;

        if (position == 0 && limit.read())
            return false;

        fault = nullptr;

        return true;
    }

    bool busy() const {
        return moving;
    }

    bool error() const {
        return fault != nullptr;
    }

    const __FlashStringHelper* errorMessage() const {
        return fault;
    }

    long getPosition() const {
        return position;
    }

    bool limitPressed() const {
        return limit.active();
    }

    bool isHolding() const {
        return holding && !moving;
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

    TO_NEIGHBOR,
    DROP_GATE,
    SPREAD,
    SPREAD_RELEASE,
    LIFT_GATE,

    WAIT_CLOTHES,

    TO_RESTORE_NEIGHBOR,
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

    uint8_t neighborPass = 0;
    long neighborDestination = 0;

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

        // Если концевик уже нажат,
        // сначала отходим от него.
        if (home.active() || home.read()) {

            carriage.move(Config::HOME_BACKOFF);
            changeState(State::HOME_BACKOFF);
        }
        else {
            carriage.move(-Config::HOME_MAX_DISTANCE);
            changeState(State::HOME_SEEK);
        }
    }

    void returnSpring() {
        spring.retract();
        changeState(State::RETURN_SPRING);
    }

    void finishHome() {
        carriage.setHome();
        homed = true;

        switch (homePurpose) {

            case HomePurpose::CALIBRATION:

                selectedHook = -1;

                if (spring.getPosition() != 0) {
                    returnSpring();
                }
                else {
                    changeState(State::IDLE);
                }

                beep(1000, 80);
                break;


            case HomePurpose::BEFORE_CYCLE:

                selectedHook = findFreeHook();

                if (selectedHook < 0) {
                    returnSpring();
                }
                else {
                    neighborPass = 0;
                    startNextNeighbor(State::TO_HOOK);
                }

                break;


            case HomePurpose::AFTER_CYCLE:

                returnSpring();
                break;
        }
    }

    void startCycle() {
        if (state != State::IDLE || !homed)
            return;

        if (spring.busy() ||
            carriage.busy() ||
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

        // Не перемещаем каретку с опущенным рычагом.
        if (gate.isDropped())
            gate.lift();

        Serial.println(F("Cycle started"));

        // Теперь движение до концевика,
        // а не до заданного количества шагов.
        spring.stretch();

        changeState(State::STRETCH);

        beep(1000, 100);
    }

    void startNextNeighbor(State approachState) {
        const bool restoring = approachState == State::TO_RESTORE_NEIGHBOR;
        while (neighborPass < 2) {
            // Раздвигаем справа налево, возвращаем слева направо.
            bool left = restoring ? neighborPass == 0 : neighborPass == 1;
            neighborPass++;

            // HOME справа: координата растёт влево.
            const int outward = left ? 1 : -1;
            const int indexStep = Config::HOOK_ORDER_LEFT_TO_RIGHT ? -outward : outward;
            const int neighbor = selectedHook + indexStep;

            // Крайние крючки неподвижны, отсутствующих пропускаем.
            if (neighbor <= 0 ||
                neighbor >= Config::HOOK_COUNT - 1)
                continue;

            const int fromHome = Config::HOOK_ORDER_LEFT_TO_RIGHT
                ? Config::HOOK_COUNT - 1 - neighbor
                : neighbor;
            const long original = hookPosition(fromHome);
            const long shifted = original + outward * Config::SPREAD_DISTANCE;
            const long contact = restoring ? shifted : original;
            const int pushDirection = restoring ? -outward : outward;
            // Между точкой опускания рычага и концом толчка должен быть крючок.
            const long clearance = restoring && left
                ? Config::LEFT_RESTORE_APPROACH_OFFSET
                : Config::NEIGHBOR_APPROACH_OFFSET;
            const long approach = contact - pushDirection * clearance;
            neighborDestination = restoring ? original : shifted;

            // Не допускаем выхода каретки за пределы направляющей.
            if (approach < 0 || approach > Config::CARRIAGE_LENGTH ||
                neighborDestination < 0 ||
                neighborDestination > Config::CARRIAGE_LENGTH) {

                fail(F("Neighbor position out of range"));
                return;
            }

            // Проверяем направление рабочего хода до опускания рычага.
            if ((contact - approach) * pushDirection <= 0 ||
                (neighborDestination - contact) * pushDirection <= 0) {
                fail(F("Invalid neighbor push direction"));
                return;
            }

            Serial.print(restoring ? F("RESTORE ") : F("SPREAD "));
            Serial.println(left ? F("LEFT") : F("RIGHT"));
            Serial.print(F("Hook: "));
            Serial.println(neighbor + 1);
            Serial.print(F("Approach: "));
            Serial.println(approach);
            Serial.print(F("Destination: "));
            Serial.println(neighborDestination);

            carriage.moveTo(approach);

            changeState(approachState);

            return;
        }

        if (restoring) {
            startHome(HomePurpose::AFTER_CYCLE);
        }
        else {
            changeState(State::WAIT_CLOTHES);
            Serial.print(F("Use hook "));
            Serial.println(selectedHook + 1);
            beep(1400, 100);
        }
    }

    void closeHooks() {
        neighborPass = 0;
        startNextNeighbor(State::TO_RESTORE_NEIGHBOR);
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

        // Повторное срабатывание PIR разрешено
        // после возвращения датчика в LOW.
        if (!pir.active())
            pirArmed = true;
    }

    void updateState(unsigned long now) {

        if (spring.error() && state != State::ERROR) {
            fail(spring.errorMessage());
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

                if (home.active() && home.read()) {
                    finishHome();
                }
                else if (!carriage.busy()) {
                    fail(F("HOME switch not found"));
                }

                break;


            case State::STRETCH:

                // NEMA остановился на концевике,
                // но продолжает удерживать пружину.
                if (!spring.busy()) {

                    if (!spring.limitPressed()) {
                        fail(F("Spring not stretched"));
                        break;
                    }

                    if (!gate.busy())
                        startHome(HomePurpose::BEFORE_CYCLE);
                }

                break;


            case State::TO_HOOK:      // Первый подъезд, сразу от HOME.
            case State::TO_NEIGHBOR:

                if (!carriage.busy()) {
                    carriage.stop();

                    // До первого толчка ещё можно выбрать другой свободный крючок.
                    if (state == State::TO_HOOK && hooks[selectedHook].active()) {
                        selectedHook = findFreeHook();
                        if (selectedHook < 0) {
                            startHome(HomePurpose::AFTER_CYCLE);
                        }
                        else {
                            neighborPass = 0;
                            startNextNeighbor(State::TO_HOOK);
                        }
                        break;
                    }

                    gate.drop();
                    changeState(State::DROP_GATE);
                }

                break;

            case State::DROP_GATE:

                if (!gate.busy()) {
                    carriage.moveTo(neighborDestination);
                    changeState(State::SPREAD);
                }

                break;

            case State::SPREAD:

                if (!carriage.busy()) {
                    // Отходим в сторону, противоположную толканию.
                    // Рычаг пока остается опущенным.
                    long releasePosition = carriage.getPosition() -
                        carriage.getDirection() * Config::GATE_RELEASE_DISTANCE;

                    if (releasePosition < 0 ||
                        releasePosition > Config::CARRIAGE_LENGTH) {
                        fail(F("Gate release position out of range"));
                        break;
                    }

                    Serial.print(F("Gate release: "));
                    Serial.println(releasePosition);

                    carriage.moveTo(releasePosition);
                    changeState(State::SPREAD_RELEASE);
                }

                break;


            case State::SPREAD_RELEASE:

                if (!carriage.busy()) {
                    carriage.stop();
                    // Поднимаем рычаг только после отхода от крючка.
                    gate.lift();
                    changeState(State::LIFT_GATE);
                }

                break;

            case State::LIFT_GATE:

                if (!gate.busy())
                    startNextNeighbor(State::TO_NEIGHBOR);

                break;

            case State::WAIT_CLOTHES:

                if (hooks[selectedHook].active() ||
                    manualClothes ||
                    now - stateAt >= Config::WAIT_CLOTHES_MS) {

                    closeHooks();
                }

                break;

            case State::TO_RESTORE_NEIGHBOR:

                if (!carriage.busy()) {
                    carriage.stop();
                    gate.drop();
                    changeState(State::CLOSE_GATE);
                }

                break;

            case State::CLOSE_GATE:

                if (!gate.busy()) {
                    carriage.moveTo(neighborDestination);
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
                    startNextNeighbor(State::TO_RESTORE_NEIGHBOR);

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

    const __FlashStringHelper* stateName() const {
        switch (state) {

            case State::STARTUP:
                return F("STARTUP");

            case State::IDLE:
                return F("IDLE");

            case State::HOME_BACKOFF:
                return F("HOME_BACKOFF");

            case State::HOME_SETTLE:
                return F("HOME_SETTLE");

            case State::HOME_SEEK:
                return F("HOME_SEEK");

            case State::STRETCH:
                return F("STRETCH");

            case State::TO_HOOK:
                return F("TO_HOOK");

            case State::TO_NEIGHBOR:
                return F("TO_NEIGHBOR");

            case State::DROP_GATE:
                return F("DROP_GATE");

            case State::SPREAD:
                return F("SPREAD");

            case State::SPREAD_RELEASE:
                return F("SPREAD_RELEASE");

            case State::LIFT_GATE:
                return F("LIFT_GATE");

            case State::WAIT_CLOTHES:
                return F("WAIT_CLOTHES");

            case State::TO_RESTORE_NEIGHBOR:
                return F("TO_RESTORE_NEIGHBOR");

            case State::CLOSE_GATE:
                return F("CLOSE_GATE");

            case State::CLOSE_SPREAD:
                return F("CLOSE_SPREAD");

            case State::OPEN_GATE:
                return F("OPEN_GATE");

            case State::RETURN_SPRING:
                return F("RETURN_SPRING");

            case State::ERROR:
                return F("ERROR");
        }

        return F("UNKNOWN");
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

        Serial.print(F(" | SPRING: "));
        Serial.print(spring.limitPressed());

        Serial.print(F(" | Holding: "));
        Serial.print(spring.isHolding());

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

                    if (!spring.clearFault()) {
                        Serial.println(
                            F("Cannot recover spring position")
                        );

                        break;
                    }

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
                    spring.stretch();

                break;


            case 'Q':

                if (manualAllowed() && !autoMode)
                    spring.retract();

                break;


            case 'R':

                if (manualAllowed() &&
                    !autoMode &&
                    homed) {

                    long target =
                        carriage.getPosition() -
                        Config::HOOK_DISTANCE;

                    carriage.moveTo(max(0L, target));
                }

                break;


            case 'L':

                if (manualAllowed() &&
                    !autoMode &&
                    homed) {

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

        Serial.print(F("Hooks: "));
        Serial.println(Config::HOOK_COUNT);

        Serial.println(
            F("Commands: p r a m w x s h d q Q R L")
        );
    }

    void update() {

        unsigned long now = millis();

        updateSensors(now);
        gate.update(now);

        // Контролируем концевик каретки
        // перед выполнением очередного шага.
        if (carriage.busy() &&
            carriage.getDirection() < 0 &&
            (home.read() || home.active())) {

            if (state == State::HOME_SEEK) {

                // Останавливаем шаги до подтверждения
                // нажатия концевика.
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

                // NEMA самостоятельно проверяет концевик пружины (D9).
        spring.update(millis(), micros());

        updateState(millis());

        if (Serial.available() > 0) {

            char c = Serial.read();
            command(c);
        }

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