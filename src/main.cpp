#include <Arduino.h>

const uint8_t pin_BUTTON = 4;
const uint8_t pin_SW_A = 5; // Upper limit, NC switch: HIGH when reached
const uint8_t pin_SW_B = 6; // Lower limit, NC switch: HIGH when reached
const uint8_t pin_PWM = 10;
const uint8_t pin_DIR = 9;
const uint8_t pin_LED = 13;

const uint8_t MOTOR_SPEED = 250;
const uint32_t WAIT_MS = 2000;
const uint32_t LOWERING_MS = 1200;          // Timed descent from UPPER to FLOAT
const uint32_t LOWER_LIMIT_RUN_ON_MS = 200; // Continue after detecting bottom limit
const uint32_t DEBOUNCE_MS = 50;
const bool DIR_UP = false;

enum State
{
    ST_UNDER,
    ST_FLOAT,
    ST_UPPER,
    ST_RISING,
    ST_WAITING,
    ST_LOW_1, // Timed descent from UPPER to FLOAT
    ST_LOW_2, // Descent from FLOAT to the lower limit
    ST_PAUSING
};
State state = ST_UNDER;
State pausedState = ST_UNDER;

uint32_t waitStart = 0;
uint32_t waitElapsed = 0;
uint32_t loweringStart = 0;
uint32_t loweringElapsed = 0;
uint32_t lowerLimitStart = 0;
uint32_t lowerLimitElapsed = 0;
bool lowerLimitReached = false;

bool isAtLimit(uint8_t pin) { return digitalRead(pin) == HIGH; }

bool buttonPressed()
{
    static bool buttonState = false;
    static bool lastRawState = false;
    static uint32_t lastDebounceTime = 0;
    const bool rawState = digitalRead(pin_BUTTON) == LOW;
    if (rawState != lastRawState)
    {
        lastDebounceTime = millis();
        lastRawState = rawState;
    }
    if ((millis() - lastDebounceTime) >= DEBOUNCE_MS && rawState != buttonState)
    {
        buttonState = rawState;
        return buttonState;
    }
    return false;
}

void motorDrive(bool up, uint8_t speed)
{
    digitalWrite(pin_DIR, up ? HIGH : LOW);
    analogWrite(pin_PWM, speed);
}

void motorStop() { analogWrite(pin_PWM, 0); }

void startLow1()
{
    state = ST_LOW_1;
    loweringStart = millis();
    loweringElapsed = 0;
    digitalWrite(pin_LED, LOW);
    motorDrive(!DIR_UP, MOTOR_SPEED);
    Serial.println(F("-> LOW_1"));
}

void startLow2()
{
    state = ST_LOW_2;
    lowerLimitReached = false;
    lowerLimitElapsed = 0;
    digitalWrite(pin_LED, LOW);
    motorDrive(!DIR_UP, MOTOR_SPEED);
    Serial.println(F("-> LOW_2"));
}

void setup()
{
    pinMode(pin_BUTTON, INPUT_PULLUP);
    pinMode(pin_SW_A, INPUT_PULLUP);
    pinMode(pin_SW_B, INPUT_PULLUP);
    pinMode(pin_PWM, OUTPUT);
    pinMode(pin_DIR, OUTPUT);
    pinMode(pin_LED, OUTPUT);
    motorStop();
    digitalWrite(pin_LED, HIGH);
    Serial.begin(9600);
    Serial.println(F("Ready. State: UNDER"));
}

void loop()
{
    if (buttonPressed())
    {
        switch (state)
        {
        case ST_UNDER:
            if (isAtLimit(pin_SW_A))
            {
                Serial.println(F("Already at top. Ignored."));
            }
            else
            {
                state = ST_RISING;
                digitalWrite(pin_LED, LOW);
                motorDrive(DIR_UP, MOTOR_SPEED);
                Serial.println(F("-> RISING"));
            }
            break;
        case ST_FLOAT:
            startLow2();
            break;
        case ST_RISING:
        case ST_UPPER:
        case ST_WAITING:
        case ST_LOW_1:
        case ST_LOW_2:
            motorStop();
            pausedState = state;
            if (state == ST_WAITING || state == ST_UPPER)
                waitElapsed = millis() - waitStart;
            else if (state == ST_LOW_2 && lowerLimitReached)
                lowerLimitElapsed = millis() - lowerLimitStart;
            else if (state == ST_LOW_1)
                loweringElapsed = millis() - loweringStart;
            state = ST_PAUSING;
            Serial.println(F("-> PAUSING"));
            break;
        case ST_PAUSING:
            if (pausedState == ST_RISING)
            {
                if (isAtLimit(pin_SW_A))
                {
                    state = ST_UPPER;
                    digitalWrite(pin_LED, HIGH);
                    waitStart = millis();
                    Serial.println(F("Resume -> UPPER"));
                }
                else
                {
                    state = ST_RISING;
                    digitalWrite(pin_LED, LOW);
                    motorDrive(DIR_UP, MOTOR_SPEED);
                    Serial.println(F("Resume -> RISING"));
                }
            }
            else if (pausedState == ST_WAITING || pausedState == ST_UPPER)
            {
                waitStart = millis() - waitElapsed;
                state = ST_WAITING;
                digitalWrite(pin_LED, LOW);
                Serial.println(F("Resume -> WAITING"));
            }
            else if (pausedState == ST_LOW_1)
            {
                if (loweringElapsed >= LOWERING_MS)
                {
                    state = ST_FLOAT;
                    digitalWrite(pin_LED, HIGH);
                    Serial.println(F("Resume -> FLOAT"));
                }
                else
                {
                    loweringStart = millis() - loweringElapsed;
                    state = ST_LOW_1;
                    digitalWrite(pin_LED, LOW);
                    motorDrive(!DIR_UP, MOTOR_SPEED);
                    Serial.println(F("Resume -> LOW_1"));
                }
            }
            else if (pausedState == ST_LOW_2)
            {
                if (!lowerLimitReached && isAtLimit(pin_SW_B))
                {
                    lowerLimitReached = true;
                    lowerLimitElapsed = 0;
                }
                if (lowerLimitReached && lowerLimitElapsed >= LOWER_LIMIT_RUN_ON_MS)
                {
                    state = ST_UNDER;
                    lowerLimitReached = false;
                    digitalWrite(pin_LED, HIGH);
                    Serial.println(F("Resume -> UNDER"));
                }
                else
                {
                    if (lowerLimitReached)
                        lowerLimitStart = millis() - lowerLimitElapsed;
                    state = ST_LOW_2;
                    digitalWrite(pin_LED, LOW);
                    motorDrive(!DIR_UP, MOTOR_SPEED);
                    Serial.println(F("Resume -> LOW_2"));
                }
            }
            else
            {
                state = ST_UNDER;
                digitalWrite(pin_LED, HIGH);
            }
            break;
        }
    }

    switch (state)
    {
    case ST_UNDER:
    case ST_FLOAT:
    case ST_PAUSING:
        break;
    case ST_UPPER:
        if ((millis() - waitStart) >= WAIT_MS)
            startLow1();
        break;
    case ST_RISING:
        if (isAtLimit(pin_SW_A))
        {
            motorStop();
            state = ST_UPPER;
            waitStart = millis();
            digitalWrite(pin_LED, HIGH);
            Serial.println(F("-> UPPER"));
        }
        break;
    case ST_WAITING:
        if ((millis() - waitStart) >= WAIT_MS)
            startLow1();
        break;
    case ST_LOW_1:
        if ((millis() - loweringStart) >= LOWERING_MS)
        {
            motorStop();
            digitalWrite(pin_LED, HIGH);
            state = ST_FLOAT;
            Serial.println(F("-> FLOAT"));
        }
        break;
    case ST_LOW_2:
        if (!lowerLimitReached && isAtLimit(pin_SW_B))
        {
            lowerLimitReached = true;
            lowerLimitStart = millis();
            lowerLimitElapsed = 0;
            Serial.print(F("Lower limit reached; continuing for "));
            Serial.print(LOWER_LIMIT_RUN_ON_MS);
            Serial.println(F("ms"));
        }
        if (lowerLimitReached)
        {
            if ((millis() - lowerLimitStart) >= LOWER_LIMIT_RUN_ON_MS)
            {
                motorStop();
                digitalWrite(pin_LED, HIGH);
                state = ST_UNDER;
                lowerLimitReached = false;
                Serial.println(F("-> UNDER"));
            }
        }
        break;
    }
}
