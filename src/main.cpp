#include <Arduino.h>
#include <Configuration.h>
#include <Wire.h>
#include <avr/wdt.h>
#include <U8g2lib.h>
#include <GyverTimers.h>

#ifdef SENSOR_BME280
#include <GyverBME280.h>
#endif

#ifdef SENSOR_SHT31
#include <SHT31.h>
#endif

#include "pidautotuner/pidautotuner.h" //https://github.com/jackw01/arduino-pid-autotuner
#include "thermistor/thermistor.h"
#include "menu/menu.h"
#include "menu/def.h"
#include "math/math_extensions.h"
#include "iDryer/iDryer.h"
#include "servo/servo.h"
#include "buzzer/buzzer.h"
#include "HX711.h"
#include <EncButton.h>
#include <avr/io.h>
#include <avr/interrupt.h>

#if ENABLE_REMOTE_LOGS
#define DEBUG_PRINT(x) Serial.println(x)
#else
#define DEBUG_PRINT(x)
#endif

// #define DEBUG
#ifdef DEBUG
uint8_t testPWM = 0;
uint32_t testTIMER_COUNT = 0;
uint16_t testTIMER_STATE = 0;
unsigned long oldTime1 = 0;
unsigned long oldTime2 = 0;
unsigned long oldTime3 = 0;
unsigned long printOldTime = 0;
uint8_t isrFlag = 0;
#endif

uint32_t ERROR_CODE EEMEM = 0x0;

#if PWM_11_FREQUENCY == 62500
#define TCCR2B_PRESCALER 0b00000001
#define TCCR2A_MODE 0b00000011
#elif PWM_11_FREQUENCY == 31400
#define TCCR2B_PRESCALER 0b00000001
#define TCCR2A_MODE 0b00000001
#elif PWM_11_FREQUENCY == 8000
#define TCCR2B_PRESCALER 0b00000010
#define TCCR2A_MODE 0b00000011
#elif PWM_11_FREQUENCY == 4000
#define TCCR2B_PRESCALER 0b00000010
#define TCCR2A_MODE 0b00000001
#elif PWM_11_FREQUENCY == 2000
#define TCCR2B_PRESCALER 0b00000011
#define TCCR2A_MODE 0b00000011
#elif PWM_11_FREQUENCY == 980
#define TCCR2B_PRESCALER 0b00000011
#define TCCR2A_MODE 0b00000001
#elif PWM_11_FREQUENCY == 245
#define TCCR2B_PRESCALER 0b00000101
#define TCCR2A_MODE 0b00000001
#elif PWM_11_FREQUENCY == 122
#define TCCR2B_PRESCALER 0b00000110
#define TCCR2A_MODE 0b00000001
#elif PWM_11_FREQUENCY == 60
#define TCCR2B_PRESCALER 0b00000111
#define TCCR2A_MODE 0b00000011
#elif PWM_11_FREQUENCY == 30
#define TCCR2B_PRESCALER 0b00000111
#define TCCR2A_MODE 0b00000001
#else
#define TCCR2B_PRESCALER 0b00000100
#define TCCR2A_MODE 0b00000001
#endif

#define NTC_PIN 0
#define ZERO_PIN 2
#define INT_NUM 0
#define DIMMER_PIN 5

#define BUZZER_PIN 3
#define FAN 11 // TODO EXT обновить инструкцию
#define SERVO_1_PIN 7

#if SCALES_MODULE_ENABLED
#define FILAMENT_SENSOR 4
#endif

#define SCREEN_LINES 4
#define MENU_HEADER 1

#define MAX_ERROR 30

#define ADC_MIN 200
#define ADC_MAX 1000
uint16_t tmpTemp = (ADC_MIN + ADC_MAX) / 2;

#define LINE_HIGHT 16

uint8_t ERROR_COUNTER = 0;

uint8_t globalErrorFuncUUID = 0;

const byte CLK = A1;
const byte DT = A2;
const byte encBut = A3;
volatile static byte PCMask;
volatile byte flagISR = 0;

uint8_t timer2_aFlag = 0;
uint8_t menuSize = 0;
unsigned long oldTime = 0;
unsigned long oldTimer = 0;
unsigned long scaleTimer = 0;
boolean isScaleShow = true;

enum levelV
{
    NOTHING,
    DOWN,
    UP,
};

struct SubMenu
{
    bool changeVal;
    bool pointerUpdate;
    levelV levelUpdate = NOTHING;
    uint8_t level; // текущий уровень меню
    uint8_t levelMax;
    DefMenu parentID;
    uint8_t membersQuantity;
    DefMenu membersID[25];
    uint8_t linesToScreen[SCREEN_LINES - MENU_HEADER];
    int8_t position;
    uint8_t pointerPos;
    int8_t min;
    int8_t max;
};

SubMenu subMenuM;

thermistor ntc;

#ifdef SENSOR_SHT31
SHT31 sht;
#endif

#ifdef SENSOR_BME280
GyverBME280 bme;
#endif

#if SCREEN == 0
#define ERROR
#elif SCREEN == 1
U8G2_SH1106_128X64_NONAME_1_HW_I2C oled(U8G2_R0, /* reset=*/U8X8_PIN_NONE);
#elif SCREEN == 2
U8G2_SSD1306_128X64_NONAME_1_HW_I2C oled(U8G2_R0, /* reset=*/U8X8_PIN_NONE);
#endif

volatile bool prevStatePC3 = false;

#define ENCODER_S1 (A1)
#define ENCODER_S2 (A2)
#define ENCODER_KEY (A3)
EncButton enc(ENCODER_S1, ENCODER_S2, ENCODER_KEY, INPUT, INPUT_PULLUP, LOW);

#if SCALES_MODULE_ENABLED
#define DT_PIN 8
#define SCK_PIN 9
#define A_PIN 10
#define B_PIN 12
uint8_t sensorNum = 0;
HX711Multi hx711Multi(SCALES_MODULE_NUM, DT_PIN, SCK_PIN, A_PIN, B_PIN);
#endif

#if SCALES_MODULE_ENABLED && false
uint32_t zero_weight_eep[] EEMEM{
    0,
    0,
    0,
    0,
};
uint32_t offset_eep[] EEMEM{
    0,
    0,
    0,
    0,
};
uint32_t scale_temp_offset_table_eep[4][6] EEMEM = {
    {60, 70, 80, 90, 100, 110},
    {60, 70, 80, 90, 100, 110},
    {60, 70, 80, 90, 100, 110},
    {60, 70, 80, 90, 100, 110},
};
#endif

#if SCALES_MODULE_ENABLED
volatile uint16_t prevSpoolMass[4] EEMEM{
    0,
    0,
    0,
    0,
};

enum filamentExpense
{
    ZERO,
    DATA_RESET,
    UPDATE_DATA,
    START,
    WAIT_ALERT_MASS_1,
    WAIT_ALERT_MASS_2,
    WAIT_RESET,
};
filamentExpense filamentExpenseFlag[SCALES_MODULE_NUM] = {UPDATE_DATA};
#endif

/* 01 */ void heaterOFF();
/* 02 */ void heaterON();
void fanMAX();
void fanOFF();
void fanON(int percent);
/* 04 */ void updateIDryerData();
/* 05 */
/* 06 */ void screen(SubMenu *subMenu);
/* 07 */ void controlsHandler(menuItem menu[], SubMenu *subMenu);
/* 08 */ void submenuHandler(const menuItem menu[], uint8_t menuSize, SubMenu *subMenu);
/* 09 */ void piii(uint16_t time_ms);
void async_piii(uint16_t time_ms);
void menuStart();
/* 10 */ void dryStart();
/* 11 */ void storageStart();
/* 12 */ void autoPidStart();
/* 13 */
/* 14 */ uint32_t readError();
/* 15 */ void setError(uint8_t errorCode);
/* 16 */ void displayPrint(SubMenu *subMenu);
/* 17 */ void displayPrintMode();
void displayPIDTuningScreen(PIDAutotuner &tuner);
void pwm_test();
void offset_set_by_num(uint8_t numSensor);
void zero_set_by_num(uint8_t numSensor);
void setSpool1();
void setSpool2();
void setSpool3();
void setSpool4();
void filamentCheck(uint8_t sensorNum, int16_t mass, State state, volatile uint16_t spoolMassArray[]);
/* 18 */ // PID TUNING;
/* 20 */ void scaleShow();
// /* 21 */ void getdataAndSetpoint();
void getData();
void setPoint();
void calculateHeaterOnDelay(float output);
void screenUpdate();
void drawHeader(const char *heading, uint16_t data, bool isActive, bool editMode);
void drawDuoHeader(const char *heading, uint16_t rightData1, uint16_t rightData2, bool isActive, bool editMode);
void drawHeader(const char *heading, const char *value, bool isActive, bool editMode);
void drawElement(const char *text, uint16_t data, bool isActive, bool editMode);
void drawDuoElement(const char *text, uint16_t leftData, uint16_t rightData, bool isActive, bool editMode);
void drawElement(const char *text, const char *value, bool isActive, bool editMode);
const char *getValueAsString(uint16_t value1, uint16_t value2);
const char *getValueAsString(uint16_t value);
void resetMenuLineIndex();
void drawLine(const char *text, int lineIndex, bool background = false, bool center = true, int x = 0, int backgroundX = 0);
void ntcErrorFlow();
/* 22 */ void menuFlow();
/* 23 */ void dryFlow();
/* 24 */ void storageFlow();
/* 25 */ void autoPidFlow();
/* 26 */ // NTC MIN
/* 27 */ // NTC MAX
/* 28 */ // BME MIN
/* 29 */ // BME MAX
/* 30 */ // ADC ERROR
/* 0 */  // ADC ACCUMULATED ERROR
/* 31 */ // dryer.UpdateData(Data
void WDT(uint16_t time, uint8_t current_function_uuid);
void WDT_DISABLE();
uint16_t optional_round(float value);
void smart_delay(uint16_t time_ms);
void setupCommonTimer(uint32_t durationUs);

iDryer dryer;

enum class SoftwarePWMState : uint8_t
{
    OFF = 0,
    ON,
    AWAIT
};

enum class StorageState : uint8_t
{
    IDLE = 0,
    HEATING,
    COOLDOWN
};

volatile bool heatingAllowed = false;
volatile uint16_t timer2OverflowCount = 0;
volatile uint16_t lastCapture = 0;
volatile uint16_t periodTicks = 0;
volatile uint16_t zeroImpulseCount = 0;
volatile uint16_t heaterOnDelayUs = 0;
volatile SoftwarePWMState heaterPWMState = SoftwarePWMState::OFF;
volatile SoftwarePWMState servoPWMState = SoftwarePWMState::OFF;
volatile StorageState storageState = StorageState::IDLE;
volatile uint16_t servoOnDurationUs = 0;
float zeroImpulsePeriodSec = 0;
float heaterOnAngle = 0;

constexpr uint16_t servoPeriodUs = 1.0f / SERVO_PWM_FREQUENCY * math::usCountInSec;
constexpr uint32_t servoDutyPeriodUs = 1.0f / SERVO_DUTY_FREQUENCY * math::usCountInSec;

constexpr uint8_t menuMaxWidth = 128;
constexpr uint8_t menuLetterWidth = 8;
constexpr uint8_t menuValueMaxSize = 8;

char menuValueBuffer[menuValueMaxSize];

constexpr auto getMenuValueBegin = [](uint8_t menuValueSize)
{
    return static_cast<uint8_t>(menuMaxWidth - menuValueSize * menuLetterWidth);
};

volatile uint8_t menuLineIndex = 0;

Servo servo;

BuzzerController buzzer(BUZZER_PIN);

void servoTest()
{
    updateIDryerData();
    servo.Toggle();
}

void on_zero_crossing()
{
    auto currentCapture = static_cast<uint16_t>((timer2OverflowCount << 8) | TCNT2);

    periodTicks = currentCapture - lastCapture;
    lastCapture = currentCapture;
    zeroImpulsePeriodSec = (zeroImpulsePeriodSec + periodTicks * 4e-6f) / 2.0f; // 4 микросекунды при прескейле 64 и частоте 16 МГц

    heaterPWMState = SoftwarePWMState::OFF; // Сброс флага при каждом срабатывании нулевого импульса
    PORTD &= ~(1 << DIMMER_PIN);            // Выключение нагревателя в начале полупериода

    if (heatingAllowed && dryer.IsHeatingAllowed() && servo.GetState() != ServoState::MOVE)
    {
        heaterPWMState = SoftwarePWMState::AWAIT; // Установка флага для включения нагревателя после задержки
        setupCommonTimer(heaterOnDelayUs);        // Установка задержки для включения нагревателя
    }

    zeroImpulseCount++;
}

ISR(TIMER1_A)
{
    if (heatingAllowed && dryer.IsHeatingAllowed() && heaterPWMState == SoftwarePWMState::AWAIT)
    {
        heaterPWMState = SoftwarePWMState::ON;        // Сигнал в высоком состоянии
        PORTD |= (1 << DIMMER_PIN);                   // Включение нагревателя после задержки
        setupCommonTimer(HEATER_IMPULSE_DURATION_US); // Установка таймера для выключения управляющего импульса

        return;
    }
    else if (heaterPWMState == SoftwarePWMState::ON)
    {
        heaterPWMState = SoftwarePWMState::OFF; // Готовность к следующему циклу
        PORTD &= ~(1 << DIMMER_PIN);            // Выключение управляющего импульса
        setupCommonTimer(servoDutyPeriodUs);    // Переводим таймер в режим ожидания для корректной работы сервопривода

        return;
    }

    if (servo.GetState() == ServoState::MOVE && servoPWMState == SoftwarePWMState::OFF)
    {
        servoPWMState = SoftwarePWMState::ON; // Сигнал в высоком состоянии

        PORTD |= (1 << SERVO_1_PIN); // Включение сигнала для сервопривода

        servoOnDurationUs = servo.GetPulseWidth();

        setupCommonTimer(servoOnDurationUs); // Длительность высокого состояния сигнала для сервопривода

        return;
    }
    else if (servoPWMState == SoftwarePWMState::ON)
    {
        servoPWMState = SoftwarePWMState::OFF; // Сигнал в низком состоянии
        PORTD &= ~(1 << SERVO_1_PIN);          // Выключение сигнала для сервопривода

        setupCommonTimer(servoPeriodUs - servoOnDurationUs); // Длительность низкого состояния сигнала для сервопривода

        return;
    }
    else
    {
        setupCommonTimer(servoDutyPeriodUs); // Переводим таймер в режим ожидания для корректной работы сервопривода

        return;
    }
}

ISR(TIMER2_A)
{
}

ISR(TIMER2_OVF_vect)
{
    timer2OverflowCount++;
}

ISR(PCINT1_vect)
{
    if (dryer.state == State::MENU)
    {
        scaleTimer = millis();
    }

    uint8_t pinStateC = PINC;

    if (pinStateC & (1 << PC1) || pinStateC & (1 << PC2))
    {
        enc.tickISR();
    }

    bool currentStatePC3 = PINC & (1 << PC3);

    if (currentStatePC3 != prevStatePC3)
    {
        enc.readBtn();
        prevStatePC3 = currentStatePC3;
    }
}

char *printMenuText(PGM_P text)
{
    static char buffer[22];
    uint8_t i = 0;
    do
    {
        buffer[i] = (char)(pgm_read_byte(text++));
    } while (i++ != 22);
    return buffer;
}

char *printMenuItem(PGM_P const *text)
{
    return printMenuText((PGM_P)pgm_read_word(text));
}

char *printMenuItem(DefText id)
{
    return printMenuItem(&serviceTxt[static_cast<uint8_t>(id)]);
}

char *printMenuItem(DefMenu id)
{
    return printMenuText(readMenuItem(menuItems, id).text);
}

void displayPrint(SubMenu *subMenu)
{
    WDT(WDTO_1S, 16);
#ifdef DEBUG
    WDT_DISABLE();
#endif
    oled.firstPage();
    do
    {
        uint8_t maxPos = SCREEN_LINES - MENU_HEADER < subMenu->membersQuantity ? SCREEN_LINES - MENU_HEADER : subMenu->membersQuantity;

        drawDuoHeader(printMenuItem(subMenuM.parentID), optional_round(dryer.data.airTempCorrected), optional_round(dryer.data.airHumidity), false, false);

        for (uint8_t i = 0; i < maxPos; i++)
        {
            auto id = subMenuM.membersID[subMenuM.linesToScreen[i]];
            auto item = readMenuItem(menuItems, id);

            auto noValue = !(item.min || item.max || item.value);
            auto isActive = subMenuM.pointerPos == i;
            auto isEditing = subMenu->changeVal;

            if (noValue)
            {
                drawElement(printMenuText(item.text), "", isActive, false);
            }
            else
            {
                drawElement(printMenuText(item.text), item.value, isActive, isEditing);
            }
        }
    } while (oled.nextPage());
    dryer.data.flagScreenUpdate = false;
    WDT_DISABLE();
}

void displayPrintMode()
{
    WDT(WDTO_4S, 17);

    oled.firstPage();
    do
    {
        auto isDrying = dryer.state == State::DRY;

        drawDuoHeader(printMenuItem(isDrying ? DefMenu::DRYING : DefMenu::STORAGE), dryer.data.setTemp, isDrying ? dryer.data.setTime : dryer.data.setHumidity, false, false);
        drawDuoElement(printMenuItem(DefText::AIR), optional_round(dryer.data.airTempCorrected), optional_round(dryer.data.airTemp), false, false);
        drawDuoElement(printMenuItem(DefText::HEATER), optional_round(dryer.data.ntcTemp), optional_round(dryer.GetSetpoint()), false, false);
        drawElement(printMenuItem(DefText::HUMIDITY), optional_round(dryer.data.airHumidity), false, false);
    } while (oled.nextPage());

    dryer.data.flagScreenUpdate = false;

    WDT_DISABLE();
}

void displayPIDTuningScreen(PIDAutotuner &tuner)
{
    oled.firstPage();
    do
    {
        char val[11];

        snprintf(val, sizeof(val), "P%1hu %02hu/%02hu", uint8_t(dryer.GetOutput() > 0.0f), tuner.getCycle(), AUTOPID_ATTEMPT);

        drawDuoHeader(val, optional_round(dryer.data.ntcTemp), dryer.data.setTemp, false, false);
        drawElement(printMenuItem(DefMenu::PID_KP), optional_round(tuner.getKp() * DEF_PID_KP_DIV), true, true);
        drawElement(printMenuItem(DefMenu::PID_KI), optional_round(tuner.getKi() * DEF_PID_KI_DIV), true, true);
        drawElement(printMenuItem(DefMenu::PID_KD), optional_round(tuner.getKd() * DEF_PID_KD_DIV), true, true);

    } while (oled.nextPage());
}

void setup()
{
    WDT_DISABLE();

    ntc.init(NTC_PIN, 0);

#ifdef SENSOR_BME280
    dryer.Init(&ntc, &bme);
#else
    dryer.Init(&ntc, &sht);
#endif

#if ENABLE_REMOTE_LOGS
    Serial.begin(9600);
#endif

    pinMode(SERVO_1_PIN, OUTPUT);
    PORTD &= ~(1 << SERVO_1_PIN);
    // digitalWrite(SERVO_1_PIN, 0);

    DDRC &= ~((1 << PC1) | (1 << PC2) | (1 << PC3));
    PORTC |= (1 << PC1) | (1 << PC2) | (1 << PC3);

    PCICR |= (1 << PCIE1);
    PCMSK1 |= (1 << PCINT9) | (1 << PCINT10) | (1 << PCINT11);

    sei();

    pinMode(ZERO_PIN, INPUT_PULLUP);
    pinMode(DIMMER_PIN, OUTPUT);

    TCCR2B = TCCR2B_PRESCALER;
    TCCR2A = TCCR2A_MODE;

    pinMode(BUZZER_PIN, OUTPUT);
    digitalWrite(BUZZER_PIN, 0);
    pinMode(FAN, OUTPUT);
    digitalWrite(FAN, 0);
#if SCALES_MODULE_ENABLED
    pinMode(FILAMENT_SENSOR, OUTPUT);
    digitalWrite(FILAMENT_SENSOR, 0);
#endif

    oled.begin();
    oled.setFlipMode(SCREEN_FLIP);
    oled.enableUTF8Print();
    oled.setFont(u8g2_font);

    oled.firstPage();
    do
    {
        resetMenuLineIndex();

        drawElement(printMenuItem(DefText::AYRA), nullptr, false, false);
        drawElement(printMenuItem(DefText::FIRMWARE), nullptr, false, false);
        drawElement(printMenuItem(DefText::VERSION), nullptr, false, false);
        drawElement(printMenuItem(DefText::VER), nullptr, false, false);
    } while (oled.nextPage());

    smart_delay(3000);

    fanOFF();

    menuSize = sizeof(menuItems) / sizeof(menuItems[0]);

    uint16_t test = readMenuValue(menuItems, DefMenu::NONE);

    if (test != EEPROM_VALIDATION_VALUE)
    {
        setError(31);
    }

    uint32_t errorCode = readError();

    if (errorCode)
    {
        fanMAX();

        oled.clear();

        do
        {
            drawHeader(printMenuItem(DefText::ERROR), nullptr, true, false);

            for (uint8_t i = 0; i < sizeof(errorCode) * 8; i++)
            {
                if (errorCode & (1UL << i))
                {
                    drawElement("", i, true, true);
                }
            }
        } while (oled.nextPage());

        while (digitalRead(encBut))
        {
            piii(500);
        }

        WDT(WDTO_15MS, 0);
        while (true)
        {
        }
    }

    updateIDryerData();

    enc.setEncISR(true);
    enc.setEncType(MY_ENCODER_TYPE);
    // enc.setFastTimeout(30);
    enc.setEncReverse(ENCODER_REVERSE);
    enc.counter = 0;

    // bme.setFilter(FILTER_COEF_16);
    // bme.setStandbyTime(STANDBY_250MS);

#ifdef SENSOR_SHT31
    while (!sht.begin())
    {
        piii(300);
    }
#endif

#ifdef SENSOR_BME280
    while (!bme.begin(0x76))
    {
        piii(300);
    }
#endif

    while (analogRead(NTC_PIN) < ADC_MIN || analogRead(NTC_PIN) > ADC_MAX)
    {
        piii(1000);
    }

    // Для первоначального обновления меню
    subMenuM.levelUpdate = DOWN;
    subMenuM.pointerUpdate = 1;
    subMenuM.parentID = DefMenu::NONE;
    subMenuM.position = 0;
    memset(subMenuM.membersID, 0, sizeof(subMenuM.membersID) / sizeof(subMenuM.membersID[0]));

    uint8_t i = 10;
    while (i)
    {
        dryer.UpdateData();
        i--;
    }

    Timer1.setDefault();                                // Настраиваем таймер 1 для управления нагревателем и сервоприводом
    Timer1.enableISR(CHANNEL_A);                        // Разрешаем прерывания для таймера 1, канал A
    Timer2.setDefault();                                // Настраиваем таймер 2 для измерения периода между пересечениями нуля, прескалер 64
    Timer2.enableISR(CHANNEL_A);                        // Разрешаем прерывания для таймера 2
    TCCR2A &= ~((1 << WGM21) | (1 << WGM20));           // Настраиваем таймер 2 в режим Normal
    TCCR2B &= ~(1 << WGM22);                            // Настраиваем таймер 2 в режим Normal
    TIMSK2 |= (1 << TOIE2);                             // Разрешаем прерывание по переполнению для таймера 2
    attachInterrupt(INT_NUM, on_zero_crossing, RISING); // Подключаем прерывание для пересечения нуля

#if PWM_TEST
    pwm_test();
#endif

#if SCALES_MODULE_ENABLED
    hx711Multi.setCalibrationMass(SCALES_CALIBRATION_MASS);
    hx711Multi.begin(128);
#endif

    menuStart();

    servo.Close();

    setupCommonTimer(servoPeriodUs); // Устанавливаем период для сервопривода
}

void loop()
{
    enc.tick();
    buzzer.update();
    servo.Update();

    tmpTemp = (tmpTemp * 9 + analogRead(NTC_PIN)) / 10;
    if (tmpTemp <= ADC_MIN || tmpTemp >= ADC_MAX)
    {
        if (dryer.state == State::DRY || dryer.state == State::STORAGE)
        {
            setError(30);
            dryer.state = State::NTC_ERROR;
        }
    }

#if SCALES_MODULE_ENABLED
    hx711Multi.readMassMulti();
    filamentCheck(sensorNum, hx711Multi.getMassMulti(sensorNum), dryer.state, prevSpoolMass);
    sensorNum++;

    if (sensorNum >= SCALES_MODULE_NUM)
        sensorNum = 0;
#endif

    switch (dryer.state)
    {
    case State::NTC_ERROR:
        ntcErrorFlow();
        break;

    case State::MENU:
        menuFlow();
        break;

    case State::DRY:
        dryFlow();
        break;

    case State::STORAGE:
        storageFlow();
        break;

    case State::AUTOPID:
        autoPidFlow();
        break;

    default:
        break;
    }

#if ENABLE_REMOTE_LOGS && WEIGHT_LOGS && SCALES_MODULE_ENABLED
    static unsigned long weightLogTimer = 0;
    if (millis() - weightLogTimer >= 1000)
    {
        weightLogTimer = millis();
        Serial.print(" t: ");
        Serial.print(weightLogTimer);
        for (uint8_t i = 0; i < SCALES_MODULE_NUM; i++)
        {
            Serial.print(" w");
            Serial.print(i);
            Serial.print(": ");
            Serial.print(hx711Multi.getMassMulti(i));
        }
        Serial.print(" n: ");
        Serial.print(dryer.data.ntcTemp, 2);
        Serial.print(" at: ");
        Serial.print(dryer.data.airTempCorrected, 2);
        Serial.println();
    }
#endif
}

void controlsHandler(menuItem menu[], SubMenu *subMenu)
{
    WDT(WDTO_250MS, 7);
    if (enc.click())
    {
        subMenuM.pointerUpdate = 1;
        auto item = readMenuItem(menu, subMenu->membersID[subMenu->position]);

        if (!item.min && !item.max && !item.function) // меню
        {
            subMenu->level + 1 > subMenu->levelMax ? subMenu->level : subMenu->level++;
            subMenu->levelUpdate = DOWN;
        }
        else
        {
            if (item.function) // подменю с функцией
            {
                item.function();
            }
            else // подменю с изменяемыми параметрами
            {
                subMenu->changeVal = !subMenu->changeVal;
            }
        }
    }

    if (enc.hold())
    {
        switch (subMenu->changeVal)
        {
        case false:
            subMenu->level == subMenu->min ? subMenu->level : subMenu->level--;
            subMenu->levelUpdate = UP;
            break;
        case true:
            subMenu->changeVal = !subMenu->changeVal;
            break;

        default:
            break;
        }
    }

    if (enc.right())
    {
        uint8_t inc = 1;
        if (enc.fast())
            inc *= ENCODER_FAST_INCREMENT;

        if (!subMenu->changeVal)
        {
            subMenu->position == subMenu->max ? subMenu->position = 0 : subMenu->position++;
        }
        else
        {
            auto id = subMenuM.membersID[subMenuM.linesToScreen[subMenuM.pointerPos]];
            auto item = readMenuItem(menu, id);
            uint16_t val = item.value;
            if (val + inc <= item.max)
                val += inc;
            if (val > item.max)
                val = item.max;

            writeMenuValue(menu, id, val);
        }
        subMenu->pointerUpdate = true;
    }

    if (enc.left())
    {
        int8_t inc = 1;
        if (enc.fast())
            inc *= ENCODER_FAST_INCREMENT;

        if (!subMenu->changeVal)
        {
            subMenu->position == subMenu->min ? subMenu->position = subMenu->max : subMenu->position--;
        }
        else
        {
            auto id = subMenuM.membersID[subMenuM.linesToScreen[subMenuM.pointerPos]];
            auto item = readMenuItem(menu, id);
            uint16_t val = item.value;
            if ((int16_t)val - (int16_t)inc >= (int16_t)item.min)
                val -= inc;

            writeMenuValue(menu, id, val);
        }
        subMenu->pointerUpdate = true;
    }
    WDT_DISABLE();
}

void submenuHandler(const menuItem menu[], uint8_t menuSize, SubMenu *subMenu)
{
    WDT(WDTO_250MS, 8);
    DefMenu posTmp = subMenu->parentID;

    if (subMenu->levelUpdate == DOWN)
    {
        subMenu->parentID = subMenu->membersID[subMenu->position];
        subMenu->position = 0;
        subMenu->pointerPos = 0;
    }
    if (subMenu->levelUpdate == UP)
    {
        subMenu->parentID = readMenuItem(menu, subMenu->parentID).parentID;
    }

    subMenu->levelUpdate = NOTHING;

    memset(subMenuM.membersID, 0, sizeof(subMenuM.membersID) / sizeof(subMenuM.membersID[0]));
    int8_t iCounter = 0;

    for (uint8_t i = 0; i < menuSize; i++)
    {
        auto item = readMenuItem(menu, static_cast<DefMenu>(i));
        if (item.parentID == subMenu->parentID && item.id != DefMenu::NONE)
        {
            subMenu->membersID[iCounter] = item.id;
            if (item.id == posTmp)
            {
                subMenu->position = iCounter;
                subMenu->pointerUpdate = 1;
            }
            iCounter++;
        }
    }
    subMenu->membersQuantity = iCounter;
    subMenu->min = 0;
    iCounter > 0 ? subMenu->max = iCounter - 1 : 0;
    WDT_DISABLE();
}

void screen(SubMenu *subMenu)
{
    WDT(WDTO_500MS, 6);
    uint8_t maxPos = SCREEN_LINES - MENU_HEADER <= subMenu->membersQuantity ? SCREEN_LINES - MENU_HEADER - 1 : subMenu->membersQuantity - 1;
    uint8_t pointerPos = constrain(subMenu->position, 0, maxPos);
    uint8_t screenStartPos = subMenu->position < SCREEN_LINES - MENU_HEADER - 1 ? 0 : subMenu->position - maxPos;

    memset(subMenuM.linesToScreen, 0, sizeof(subMenuM.linesToScreen) / sizeof(subMenuM.linesToScreen[0]));

    for (uint8_t i = screenStartPos; i <= screenStartPos + maxPos; i++)
    {
        if (i - screenStartPos == pointerPos)
        {
            subMenu->pointerPos = i - screenStartPos;
        }
        subMenu->linesToScreen[i - screenStartPos] = i;
    }

    subMenu->pointerUpdate = 0;
    WDT_DISABLE();
}

void mainDryStart()
{
    dryer.data.setTemp = readMenuValue(menuItems, DefMenu::DRYING_TEMPERATURE);
    dryer.data.setTime = readMenuValue(menuItems, DefMenu::DRYING_TIME);
    dryStart();
}

void plaDryStart()
{
#if ENABLE_REMOTE_LOGS == 0
    dryer.data.setTemp = readMenuValue(menuItems, DefMenu::PLA_TEMPERATURE);
    dryer.data.setTime = readMenuValue(menuItems, DefMenu::PLA_TIME);
    dryStart();
#endif
}

void petgDryStart()
{
#if ENABLE_REMOTE_LOGS == 0
    dryer.data.setTemp = readMenuValue(menuItems, DefMenu::PETG_TEMPERATURE);
    dryer.data.setTime = readMenuValue(menuItems, DefMenu::PETG_TIME);
    dryStart();
#endif
}

void absDryStart()
{
#if ENABLE_REMOTE_LOGS == 0
    dryer.data.setTemp = readMenuValue(menuItems, DefMenu::ABS_TEMPERATURE);
    dryer.data.setTime = readMenuValue(menuItems, DefMenu::ABS_TIME);
    dryStart();
#endif
}

void menuStart()
{
    WDT_DISABLE();
    heaterOFF();

    if (dryer.state != State::OFF)
    {
        async_piii(500);
    }

    dryer.state = State::MENU;

    subMenuM.levelUpdate = UP;
    subMenuM.parentID = DefMenu::NONE;
    subMenuM.pointerPos = 0;
    subMenuM.pointerUpdate = 1;

    servo.Close();
}

void dryStart()
{
#if DRY_MODE_ENABLED
    WDT(WDTO_4S, 10);
    oldTimer = 0;
    scaleTimer = millis();

    updateIDryerData();

    dryer.state = State::DRY;

    dryer.data.flagTimeCounter = false;
    dryer.data.flagScreenUpdate = true;

    dryer.data.startTime = millis();

    heaterON();

    WDT_DISABLE();
#else
    menuStart();
#endif
}

void storageStart()
{
#if STORAGE_MODE_ENABLED
    WDT(WDTO_4S, 11);
    oldTimer = 0;
    scaleTimer = millis();

    updateIDryerData();

    dryer.state = State::STORAGE;

    dryer.data.flagTimeCounter = false;
    dryer.data.flagScreenUpdate = true;
    dryer.data.setTemp = readMenuValue(menuItems, DefMenu::STORAGE_TEMPERATURE);
    dryer.data.setHumidity = readMenuValue(menuItems, DefMenu::STORAGE_HUMIDITY);

    storageState = StorageState::IDLE;

    WDT_DISABLE();
#else
    menuStart();
#endif
}

void autoPidStart()
{
#if AUTOPID_MODE_ENABLED
    WDT(WDTO_500MS, 12);

    updateIDryerData();

    dryer.state = State::AUTOPID;
    dryer.data.flagTimeCounter = false;
    dryer.data.setTemp = readMenuValue(menuItems, DefMenu::AUTOPID_TEMPERATURE);

    heaterON();

    WDT_DISABLE();
#else
    menuStart();
#endif
}

void updateIDryerData()
{
    WDT(WDTO_250MS, 4);
    dryer.Reset();

    auto kp = readMenuValue(menuItems, DefMenu::PID_KP) / DEF_PID_KP_DIV;
    auto ki = readMenuValue(menuItems, DefMenu::PID_KI) / DEF_PID_KI_DIV;
    auto kd = readMenuValue(menuItems, DefMenu::PID_KD) / DEF_PID_KD_DIV;
    auto kf = readMenuValue(menuItems, DefMenu::PID_KF) / DEF_PID_KF_DIV;
    auto minDeltaTime = readMenuValue(menuItems, DefMenu::MIN_PID_DELTA_TIME_MS) / DEF_MIN_PID_DELTA_TIME_MS_DIV;

    dryer.data.deltaT = readMenuValue(menuItems, DefMenu::SETTINGS_DELTA);
    dryer.data.setHumidity = readMenuValue(menuItems, DefMenu::STORAGE_HUMIDITY);
    dryer.data.setFan = readMenuValue(menuItems, DefMenu::SETTINGS_BLOWING);

    dryer.airPid.SetMinDeltaTime(minDeltaTime);
    dryer.airPid.SetFilterGain(kf);

    dryer.heaterPid.SetMinDeltaTime(minDeltaTime);
    dryer.heaterPid.SetProportionalGain(kp);
    dryer.heaterPid.SetIntegralGain(ki);
    dryer.heaterPid.SetDerivativeGain(kd);
    dryer.heaterPid.SetFilterGain(kf);

    servo.Set(readMenuValue(menuItems, DefMenu::SERVO_CLOSED), readMenuValue(menuItems, DefMenu::SERVO_OPEN), readMenuValue(menuItems, DefMenu::SERVO_CORNER), readMenuValue(menuItems, DefMenu::SERVO_OFFSET));
    WDT_DISABLE();
}

// WDTO_8S
void WDT(uint16_t time, uint8_t current_function_uuid)
{
    globalErrorFuncUUID = current_function_uuid;
    wdt_reset();
    wdt_disable();
    wdt_enable(time);
    WDTCSR |= (1 << WDIE);
}

ISR(WDT_vect)
{
    setError(globalErrorFuncUUID);
}

void WDT_DISABLE()
{
    MCUSR = 0;
    wdt_reset();
    wdt_disable();
}

void setError(uint8_t errorCode)
{
    auto errors = readError();

    if (errorCode != 0)
    {
        errors |= (1UL << errorCode);
    }
    else
    {
        errors = 0;
    }
    eeprom_update_dword(&ERROR_CODE, errors);
}

uint32_t readError()
{
    return eeprom_read_dword(&ERROR_CODE);
}

void piii(uint16_t time_ms)
{
    digitalWrite(BUZZER_PIN, HIGH);
    smart_delay(time_ms);
    digitalWrite(BUZZER_PIN, LOW);
    smart_delay(time_ms);
}

void async_piii(uint16_t time_ms)
{
    buzzer.buzz(time_ms);
}

void heaterOFF()
{
    WDT(WDTO_250MS, 1);

    heatingAllowed = false;

    fanMAX();

    dryer.Reset();

    WDT_DISABLE();
}

void heaterON()
{
    WDT(WDTO_250MS, 2);

    heatingAllowed = true;

    fanON(dryer.data.setFan);

    dryer.Reset();

    WDT_DISABLE();
}

void fanMAX()
{
    fanON(100);
}

void fanOFF()
{
    fanON(0);
}

void fanON(int percent)
{
    analogWrite(FAN, map(percent, 0, 100, 0, 255));
}

void pwm_test()
{
    uint16_t frequency = 0;
    for (uint8_t i = 6; i < 11; i++)
    {
        switch (i)
        {
        case 0: // 30
            frequency = 30;
            TCCR2B = 0b00000111;
            TCCR2A = 0b00000001;
            break;
        case 1: // 60
            frequency = 60;
            TCCR2B = 0b00000111;
            TCCR2A = 0b00000011;
            break;
        case 2: // 122
            frequency = 122;
            TCCR2B = 0b00000110;
            TCCR2A = 0b00000001;
            break;
        case 3: // 245
            frequency = 245;
            TCCR2B = 0b00000101;
            TCCR2A = 0b00000001;
            break;
        case 4: // 488
            frequency = 488;
            TCCR2B = 0b00000100;
            TCCR2A = 0b00000001;
            break;
        case 5: // 980
            frequency = 980;
            TCCR2B = 0b00000011;
            TCCR2A = 0b00000001;
            break;
        case 6: // 2000
            frequency = 2000;
            TCCR2B = 0b00000011;
            TCCR2A = 0b00000011;
            break;
        case 7: // 4000
            frequency = 4000;
            TCCR2B = 0b00000010;
            TCCR2A = 0b00000001;
            break;
        case 8: // 8000
            frequency = 8000;
            TCCR2B = 0b00000010;
            TCCR2A = 0b00000011;
            break;
        case 9: // 31400
            frequency = 31400;
            TCCR2B = 0b00000001;
            TCCR2A = 0b00000001;
            break;
        case 10: // 65200
            frequency = 65200;
            TCCR2B = 0b00000001;
            TCCR2A = 0b00000011;
            break;

        default:
            break;
        }
        uint8_t k = 100;
        while (k > 0)
        {
            fanOFF();
            smart_delay(2000);
            fanON(k);
            oled.clear();
            oled.firstPage();
            do
            {
                drawHeader("PWM TEST", nullptr, true, false);
                drawElement(printMenuItem(DefText::FREQUENCY), frequency, true, true);
                drawElement(printMenuItem(DefMenu::SETTINGS_BLOWING), uint16_t(k), true, true);
            } while (oled.nextPage());
            smart_delay(3000);
            k -= 10;
        }
    }
}

void screenUpdate()
{
#if SCALES_MODULE_ENABLED
    if (millis() - scaleTimer > MENU_SCALE_SWITCH_TIME)
    {
        scaleTimer = millis();
        isScaleShow = !isScaleShow;

        displayPrintMode();

        if (isScaleShow)
        {
            scaleShow();
        }
        else
        {
            displayPrintMode();
        }
    }
#else
    if (dryer.data.flagScreenUpdate)
    {
        displayPrintMode();
    }
#endif
}

void drawHeader(const char *heading, uint16_t data, bool isActive, bool editMode)
{
    drawHeader(heading, getValueAsString(data), isActive, editMode);
}

void drawDuoHeader(const char *heading, uint16_t rightData1, uint16_t rightData2, bool isActive, bool editMode)
{
    drawHeader(heading, getValueAsString(rightData1, rightData2), isActive, editMode);
}

void drawHeader(const char *heading, const char *value, bool isActive, bool editMode)
{
    resetMenuLineIndex();

    drawElement(heading, value, isActive, editMode);

    oled.drawLine(0, LINE_HIGHT + 2, menuMaxWidth, LINE_HIGHT + 2);
}

void drawElement(const char *text, uint16_t data, bool isActive, bool editMode)
{
    drawElement(text, getValueAsString(data), isActive, editMode);
}

void drawDuoElement(const char *text, uint16_t leftData, uint16_t rightData, bool isActive, bool editMode)
{
    drawElement(text, getValueAsString(leftData, rightData), isActive, editMode);
}

void drawElement(const char *text, const char *value, bool isActive, bool editMode)
{
    auto noValue = value == nullptr;

    drawLine(text, menuLineIndex, false, noValue, 0);

    if (!noValue)
    {
        auto menuValueBegin = getMenuValueBegin(strlen(value));

        if (menuValueBegin != 0)
        {
            drawLine(value, menuLineIndex, isActive, false, menuValueBegin, editMode ? menuValueBegin : 0);
        }
    }

    menuLineIndex++;
}

const char *getValueAsString(uint16_t value1, uint16_t value2)
{
    snprintf(menuValueBuffer, sizeof(menuValueBuffer), "%hu/%hu", value1, value2);

    return menuValueBuffer;
}

const char *getValueAsString(uint16_t value)
{
    snprintf(menuValueBuffer, sizeof(menuValueBuffer), "%hu", value);

    return menuValueBuffer;
}

void resetMenuLineIndex()
{
    menuLineIndex = 1;
}

void drawLine(const char *text, int lineIndex, bool background, bool center, int x, int backgroundX)
{
    auto y = LINE_HIGHT * lineIndex;

    if (center)
    {
        x += (menuMaxWidth - oled.getUTF8Width(text)) / 2;
    }

    oled.drawUTF8(x, y, text);

    if (background)
    {
        oled.drawButtonUTF8(backgroundX, y, U8G2_BTN_INV, menuMaxWidth, 0, PADDING_V, "");
    }
}

void getData()
{
    if (!dryer.UpdateData())
    {
        ERROR_COUNTER++;
        if (ERROR_COUNTER > MAX_ERROR)
        {
            if (dryer.data.ntcTemp < TMP_MIN)
                setError(26);

            if (dryer.data.ntcTemp > TMP_MAX + 10)
                setError(27);

            if (dryer.data.airTempCorrected < TMP_MIN)
                setError(28);

            if (dryer.data.airTempCorrected > TMP_MAX + 10)
                setError(29);

            setError(0);
            dryer.state = State::NTC_ERROR;
        }
    }
    else
    {
        ERROR_COUNTER = 0;
    }
}

void setPoint()
{
    if (heatingAllowed)
    {
        dryer.Setpoint();
    }

    if (dryer.heaterPid.IsOutputUpdated())
    {
        calculateHeaterOnDelay(dryer.GetOutput());

#if ENABLE_REMOTE_LOGS && AIR_PID_MANUAL_TUNE
        if (Serial.available())
        {
            auto input = Serial.readStringUntil('\n');

            auto ptr = input.c_str();
            char *endPtr = nullptr;

            auto kp = static_cast<float>(strtod(ptr, &endPtr));
            auto kpParsed = ptr != endPtr;
            ptr = endPtr;

            auto ki = static_cast<float>(strtod(ptr, &endPtr));
            auto kiParsed = ptr != endPtr;
            ptr = endPtr;

            auto kd = static_cast<float>(strtod(ptr, &endPtr));
            auto kdParsed = ptr != endPtr;

            if (kpParsed && kiParsed && kdParsed)
            {
                dryer.airPid.SetProportionalGain(kp);
                dryer.airPid.SetIntegralGain(ki);
                dryer.airPid.SetDerivativeGain(kd);
                dryer.airPid.Reset();
            }
        }
#endif

#if ENABLE_REMOTE_LOGS && HEATER_PID_MANUAL_TUNE
        if (Serial.available())
        {
            auto input = Serial.readStringUntil('\n');

            auto ptr = input.c_str();
            char *endPtr = nullptr;

            auto kp = static_cast<float>(strtod(ptr, &endPtr));
            auto kpParsed = ptr != endPtr;
            ptr = endPtr;

            auto ki = static_cast<float>(strtod(ptr, &endPtr));
            auto kiParsed = ptr != endPtr;
            ptr = endPtr;

            auto kd = static_cast<float>(strtod(ptr, &endPtr));
            auto kdParsed = ptr != endPtr;

            if (kpParsed && kiParsed && kdParsed)
            {
                dryer.heaterPid.SetProportionalGain(kp);
                dryer.heaterPid.SetIntegralGain(ki);
                dryer.heaterPid.SetDerivativeGain(kd);
                dryer.heaterPid.Reset();
            }
        }
#endif

#if ENABLE_REMOTE_LOGS && SETPOINT_LOGS
        Serial.print(" t: ");
        Serial.print(dryer.data.timestamp);

        Serial.print(" st: ");
        Serial.print(dryer.data.setTemp);
        Serial.print(" at: ");
        Serial.print(dryer.data.airTempCorrected, 2);

        Serial.print(" s: ");
        Serial.print(dryer.GetSetpoint(), 2);
        Serial.print(" n: ");
        Serial.print(dryer.data.ntcTemp, 2);
        Serial.print(" o: ");
        Serial.print(dryer.GetOutput(), 2);

        Serial.print(" ae: ");
        Serial.print(dryer.airPid.GetInput(), 2);
        Serial.print(" adt: ");
        Serial.print(dryer.airPid.GetDeltaTime(), 3);
        Serial.print(" ap: ");
        Serial.print(dryer.airPid.GetProportionalTerm(), 3);
        Serial.print(" ai: ");
        Serial.print(dryer.airPid.GetIntegralTerm(), 3);
        Serial.print(" ad: ");
        Serial.print(dryer.airPid.GetDerivativeTerm(), 3);
        Serial.print(" ao: ");
        Serial.print(dryer.airPid.GetOutput(), 2);

        Serial.print(" he: ");
        Serial.print(dryer.heaterPid.GetInput(), 2);
        Serial.print(" hdt: ");
        Serial.print(dryer.heaterPid.GetDeltaTime(), 3);
        Serial.print(" hp: ");
        Serial.print(dryer.heaterPid.GetProportionalTerm(), 3);
        Serial.print(" hi: ");
        Serial.print(dryer.heaterPid.GetIntegralTerm(), 3);
        Serial.print(" hd: ");
        Serial.print(dryer.heaterPid.GetDerivativeTerm(), 3);
        Serial.print(" ho: ");
        Serial.print(dryer.heaterPid.GetOutput(), 2);
        // Serial.print(" oa: ");
        // Serial.print(heaterOnAngle * math::rd, 2);
        // Serial.print(" od: ");
        // Serial.print(heaterOnDelayUs);
        // Serial.print(" ps: ");
        // Serial.print(zeroImpulsePeriodSec, 4);
        // Serial.print(" pt: ");
        // Serial.print(periodTicks);
        Serial.println();
        Serial.flush();
#endif
    }
}

void calculateHeaterOnDelay(float output)
{
    heaterOnAngle = math::pi * (1.0f - sqrtf(output)); // Преобразуем выход PID в угол для фазового управления

    auto delay = zeroImpulsePeriodSec * heaterOnAngle / math::pi;                                // Вычисляем задержку включения нагревателя в секундах на основе угла и периода между пересечениями нуля
    constexpr auto minDelay = static_cast<float>(HEATER_IMPULSE_OFFSET_US) / math::usCountInSec; // Минимальная задержка
    auto maxDelay = zeroImpulsePeriodSec - minDelay;                                             // Максимальная задержка

    heaterOnDelayUs = static_cast<uint16_t>(math::clamp(delay, minDelay, maxDelay) * math::usCountInSec); // Вычисляем задержку включения нагревателя в микросекундах
}

void ntcErrorFlow()
{
    heaterOFF();

    oled.clear();
    oled.firstPage();
    do
    {
        drawHeader(printMenuItem(DefText::ERROR), nullptr, true, false);
        drawElement(printMenuItem(DefText::CHECK), nullptr, false, false);
        drawElement(printMenuItem(DefText::THERMISTOR), nullptr, false, false);
        drawElement(printMenuItem(DefText::OVERLOAD), nullptr, false, false);
    } while (oled.nextPage());

    while (digitalRead(encBut))
    {
        async_piii(500);
        smart_delay(500);
    }
}

void menuFlow()
{
    WDT(WDTO_8S, 22);
    getData();

    if (dryer.data.ntcTemp > 45)
    {
        fanMAX();
    }
    else if (dryer.data.ntcTemp < 40)
    {
        fanOFF();
    }

#if SCALES_MODULE_ENABLED
    if (hx711Multi.tare[hx711Multi.sensorNum] != (uint8_t)readMenuValue(menuItems, static_cast<DefMenu>(menuId(DefMenu::COIL_1_TARA) + (hx711Multi.sensorNum * 3))))
    {
        hx711Multi.tare[hx711Multi.sensorNum] = (uint8_t)readMenuValue(menuItems, static_cast<DefMenu>(menuId(DefMenu::COIL_1_TARA) + (hx711Multi.sensorNum * 3)));
    }
#endif

    controlsHandler(menuItems, &subMenuM);

#if SCALES_MODULE_ENABLED
    if (millis() - scaleTimer > MENU_SCALE_SWITCH_TIME && subMenuM.parentID == DefMenu::NONE)
    {
        scaleShow();
    }
    else
    {
#endif
        if (subMenuM.levelUpdate)
        {
            submenuHandler(menuItems, menuSize, &subMenuM);
            screen(&subMenuM);
            displayPrint(&subMenuM);
        }

        if (subMenuM.pointerUpdate || dryer.data.flagScreenUpdate) // TODO: проверить
        {
            screen(&subMenuM);
            displayPrint(&subMenuM);
        }
#if SCALES_MODULE_ENABLED
    }
#endif
    WDT_DISABLE();
}

void dryFlow()
{
#if DRY_MODE_ENABLED
    WDT(WDTO_1S, 23);
    getData();
    setPoint();
    screenUpdate();

    servo.Autotoggle();

    if (enc.hold())
    {
        menuStart();

        while (digitalRead(encBut))
        {
        }
    }

    if (dryer.data.timestamp - oldTimer >= 60000 && dryer.data.flagTimeCounter)
    {
        // DEBUG_PRINT(4);
        oldTimer = dryer.data.timestamp;
        dryer.data.setTime--;
    }

    if (dryer.data.setTime == 0)
    {
        async_piii(1000);
        // DEBUG_PRINT(5);
        subMenuM.parentID = DefMenu::STORAGE;
        heaterOFF();
        WDT_DISABLE();
        storageStart();
        // DEBUG_PRINT(6);
    }

    // DEBUG_PRINT(7);
    WDT_DISABLE();
#endif
}

void storageFlow()
{
#if STORAGE_MODE_ENABLED
    WDT(WDTO_4S, 24);
    getData();
    setPoint();
    screenUpdate();

    if (enc.hold())
    {
        menuStart();

        while (digitalRead(encBut))
        {
        }
    }

    auto humidityCriteria = false;
    auto temperatureCriteria = false;

    if (storageState == StorageState::IDLE)
    {
        humidityCriteria = dryer.data.airHumidity >= dryer.data.setHumidity + HUMIDITY_HYSTERESIS;
        temperatureCriteria = dryer.data.airTempCorrected <= dryer.data.setTemp - TEMP_HYSTERESIS && ACTIVATION_HYSTERESIS_MODE;

        if (humidityCriteria || temperatureCriteria)
        {
            storageState = StorageState::HEATING;

            heaterON();

            servo.Open();
        }
    }

    if (storageState == StorageState::HEATING)
    {
        humidityCriteria = dryer.data.airHumidity <= dryer.data.setHumidity;
        temperatureCriteria = dryer.data.airTempCorrected >= dryer.data.setTemp;

        if (temperatureCriteria && humidityCriteria)
        {
            storageState = StorageState::COOLDOWN;

            heaterOFF();

            servo.Close();
        }
    }

    if (storageState == StorageState::COOLDOWN)
    {
        temperatureCriteria = dryer.data.ntcTemp <= dryer.data.airTempCorrected + TEMP_HYSTERESIS;
        humidityCriteria = false;

        if (temperatureCriteria)
        {
            storageState = StorageState::IDLE;

            fanOFF();
        }
    }

#if ENABLE_REMOTE_LOGS && STORAGE_LOGS
    Serial.print(" t: ");
    Serial.print(dryer.data.timestamp);
    Serial.print(" d: ");
    Serial.print(dryer.heaterPid.GetInput(), 2);
    Serial.print(" at: ");
    Serial.print(dryer.data.airTempCorrected, 2);
    Serial.print(" st: ");
    Serial.print(dryer.data.setTemp);
    Serial.print(" sh: ");
    Serial.print(dryer.data.setHumidity);
    Serial.print(" hum: ");
    Serial.print(dryer.data.airHumidity, 2);
    Serial.print(" s: ");
    Serial.print(dryer.GetSetpoint(), 2);
    Serial.print(" n: ");
    Serial.print(dryer.data.ntcTemp, 2);
    Serial.print(" o: ");
    Serial.print(dryer.GetOutput(), 2);
    Serial.print(" sh: ");
    Serial.print(dryer.data.setHumidity);
    Serial.print(" sts: ");
    Serial.print(uint8_t(storageState));
    Serial.print(" ses: ");
    Serial.print(uint8_t(servo.GetState()));
    Serial.print(" tec: ");
    Serial.print(temperatureCriteria);
    Serial.print(" huc: ");
    Serial.print(humidityCriteria);
    Serial.print(" ha: ");
    Serial.print(heatingAllowed);
    Serial.println();
    Serial.flush();
#endif

    WDT_DISABLE();
#endif
}

void autoPidFlow()
{
#if AUTOPID_MODE_ENABLED
    constexpr auto ntcUpdateInterval = (uint32_t)(0.005f * math::usCountInSec);

    auto minOutput = dryer.heaterPid.GetMinOutput();
    auto maxOutput = dryer.heaterPid.GetMaxOutput();
    auto minDeltaTimeMicroseconds = uint32_t(dryer.heaterPid.GetMinDeltaTime() * math::usCountInSec);
    auto minSafeTimeMicroseconds = uint32_t(10.0f * math::usCountInSec);

    PIDAutotuner tuner;
    tuner.setTargetInputValue(dryer.data.setTemp);
    tuner.setLoopInterval(minDeltaTimeMicroseconds);
    tuner.setSafeInterval(minSafeTimeMicroseconds);
    tuner.setOutputRange(minOutput, maxOutput);
    tuner.setTuningCycles(AUTOPID_ATTEMPT);
    tuner.setZNMode(PIDAutotuner::ZNModeNoOvershoot);

    servo.Close();
    smart_delay(uint16_t(SERVO_TRANSITION_DURATION_S * math::msCountInSec));

    WDT_DISABLE();
    dryer.SetOutput(0.0f);

    oled.clear();
    getData();
    displayPIDTuningScreen(tuner);

    auto currentMicroseconds = micros();
    auto previousMicroseconds = currentMicroseconds;
    auto elapsedMicroseconds = currentMicroseconds - previousMicroseconds;
    auto updateScreen = false;

    tuner.startTuningLoop(currentMicroseconds);

    while (!tuner.isFinished())
    {
        WDT(WDTO_4S, 25);

        enc.tick();
        buzzer.update();

        if (enc.hold()) // check user exit
        {
            menuStart();

            while (digitalRead(encBut))
            {
            }

            return;
        }

        updateScreen = true;

        do
        {
            currentMicroseconds = micros();
            elapsedMicroseconds = currentMicroseconds - previousMicroseconds;

            if (elapsedMicroseconds % ntcUpdateInterval == 0 && (elapsedMicroseconds + ntcUpdateInterval < minDeltaTimeMicroseconds)) // update data each 2ms during tuning interval
            {
                getData();

                if (updateScreen) // update screen once during tuning interval
                {
                    updateScreen = false;
                    displayPIDTuningScreen(tuner);
                }
            }
        } while (elapsedMicroseconds < minDeltaTimeMicroseconds); // wait until next tuning interval

        previousMicroseconds = currentMicroseconds;

        dryer.SetOutput(math::normalize(tuner.tunePID(dryer.data.ntcTemp, currentMicroseconds), minOutput, maxOutput));
        calculateHeaterOnDelay(dryer.GetOutput());

#if ENABLE_REMOTE_LOGS && AUTOPID_LOGS
        Serial.print(" t: ");
        Serial.print(dryer.data.timestamp);
        Serial.print(" d: ");
        Serial.print(dryer.heaterPid.GetInput(), 2);
        Serial.print(" at: ");
        Serial.print(dryer.data.airTempCorrected, 2);
        Serial.print(" s: ");
        Serial.print(dryer.data.setTemp);
        Serial.print(" n: ");
        Serial.print(dryer.data.ntcTemp, 2);
        Serial.print(" dt: ");
        Serial.print(elapsedMicroseconds);
        Serial.print(" pp: ");
        Serial.print(tuner.getKp(), 6);
        Serial.print(" pi: ");
        Serial.print(tuner.getKi(), 6);
        Serial.print(" pd: ");
        Serial.print(tuner.getKd(), 6);
        Serial.print(" po: ");
        Serial.print(dryer.GetOutput(), 2);
        Serial.print(" de: ");
        Serial.print(heaterOnDelayUs);
        Serial.print(" an: ");
        Serial.print(heaterOnAngle * math::rd, 2);
        Serial.println();
        Serial.flush();
#endif
    }

    dryer.SetOutput(0.0f);

    heaterOFF();

    writeMenuValue(menuItems, DefMenu::PID_KP, uint16_t(tuner.getKp() * DEF_PID_KP_DIV));
    writeMenuValue(menuItems, DefMenu::PID_KI, uint16_t(tuner.getKi() * DEF_PID_KI_DIV));
    writeMenuValue(menuItems, DefMenu::PID_KD, uint16_t(tuner.getKd() * DEF_PID_KD_DIV));

    updateIDryerData();

    smart_delay(SCREEN_UPADATE_TIME);

    subMenuM.levelUpdate = DOWN;
    subMenuM.pointerUpdate = 1;
    subMenuM.parentID = DefMenu::NONE;
    subMenuM.position = 0;
    memset(subMenuM.membersID, 0, sizeof(subMenuM.membersID) / sizeof(subMenuM.membersID[0]));

    menuStart();
#endif
}

uint16_t optional_round(float value)
{
#if ENABLE_REMOTE_LOGS == 0
    return static_cast<uint16_t>(round(value));
#else
    return static_cast<uint16_t>(value);
#endif
}

void smart_delay(uint16_t time_ms)
{
    delay(time_ms);
}

void setupCommonTimer(uint32_t durationUs)
{
    Timer1.stop();
    Timer1.setPeriod(durationUs);
}

#if SCALES_MODULE_ENABLED
void zero_set_by_num(uint8_t numSensor)
{
    hx711Multi.zeroSetupMulti(numSensor);
}

void offset_set_by_num(uint8_t numSensor)
{
    hx711Multi.offsetSetupMulti(numSensor);
}

void setSpool(uint8_t spool)
{
    WDT_DISABLE();

    for (uint8_t i = 0; i < 6; i++)
    {
        oled.firstPage();
        do
        {
            drawHeader(printMenuItem(DefText::SPOOL), uint16_t(spool + 1), false, false);
            drawElement(printMenuItem(DefText::REMOVE), nullptr, false, false);
            drawElement(printMenuItem(DefText::WEIGHT), nullptr, false, false);
            drawElement("", 5 - i, true, true);
        } while (oled.nextPage());

        smart_delay(800);
    }

    oled.firstPage();
    do
    {
        drawHeader(printMenuItem(DefText::SPOOL), uint16_t(spool + 1), false, false);
        drawElement(printMenuItem(DefText::PUT), nullptr, false, false);
        drawElement(printMenuItem(DefText::WEIGHT), nullptr, false, false);
        drawElement(getValueAsString(SCALES_CALIBRATION_MASS), printMenuItem(DefText::GRAM), false, false);
    } while (oled.nextPage());

    smart_delay(1000);

    zero_set_by_num(spool);

    for (uint8_t i = 0; i < 10; i++)
    {
        oled.firstPage();
        do
        {
            drawHeader(printMenuItem(DefText::SPOOL), uint16_t(spool + 1), false, false);
            drawElement(printMenuItem(DefText::PUT), nullptr, false, false);
            drawElement(printMenuItem(DefText::WEIGHT), nullptr, false, false);
            drawElement("", 10 - i, true, true);
        } while (oled.nextPage());

        smart_delay(800);
    }

    oled.firstPage();
    do
    {
        drawHeader(printMenuItem(DefText::SPOOL), uint16_t(spool + 1), false, false);
        drawElement(printMenuItem(DefText::SETUP), nullptr, false, false);
    } while (oled.nextPage());

    smart_delay(800);

    offset_set_by_num(spool);

    WDT(WDTO_8S, 22);
}

void setSpool1()
{
    setSpool(0);
}

#if SCALES_MODULE_NUM > 1
void setSpool2()
{
    setSpool(1);
}
#endif

#if SCALES_MODULE_NUM > 2
void setSpool3()
{
    setSpool(2);
}
#endif

#if SCALES_MODULE_NUM > 3
void setSpool4()
{
    setSpool(3);
}
#endif

void scaleShow()
{
    WDT(WDTO_500MS, 20);

    auto displayScale = [](DefMenu scaleId, uint8_t sensorId)
    {
        auto coilMass = optional_round(hx711Multi.getMassMulti(sensorId));
        auto coilThreshold = coilMass < FILAMENT_SENSOR_MASS;
        drawElement(printMenuItem(scaleId), coilMass, coilThreshold, coilThreshold);
    };

    oled.firstPage();
    do
    {
        resetMenuLineIndex();

#if SCALES_MODULE_NUM > 0
        displayScale(DefMenu::SCALES_COIL_1, 0);
#endif

#if SCALES_MODULE_NUM > 1
        displayScale(DefMenu::SCALES_COIL_2, 1);
#endif
#if SCALES_MODULE_NUM > 2
        displayScale(DefMenu::SCALES_COIL_3, 2);
#endif
#if SCALES_MODULE_NUM > 3
        displayScale(DefMenu::SCALES_COIL_4, 3);
#endif
    } while (oled.nextPage());
    WDT_DISABLE();
}

void filamentCheck(uint8_t sensorNum, int16_t mass, State state, volatile uint16_t spoolMassArray[])
{
#ifdef FILAMENT_SENSOR_ON
    if (mass < 0)
    {
        filamentExpenseFlag[sensorNum] = ZERO;
    }

    switch (filamentExpenseFlag[sensorNum])
    {
    case ZERO:
        filamentExpenseFlag[sensorNum] = DATA_RESET;
        digitalWrite(FILAMENT_SENSOR, 0);
        break;
    case DATA_RESET:
        if (mass > ALERT_MASS)
        {
            filamentExpenseFlag[sensorNum] = UPDATE_DATA;
            eeprom_update_word((uint16_t *)&spoolMassArray[sensorNum], 0);
        }
        break;
    case UPDATE_DATA:
        eeprom_update_word((uint16_t *)&spoolMassArray[sensorNum], mass > 10 ? mass : 0);
        filamentExpenseFlag[sensorNum] = START;
        break;
    case START:
        if (eeprom_read_word((const uint16_t *)&spoolMassArray[sensorNum]) - mass >= FILAMENT_REFERENCE_FLOW_RATE_MASS)
        {
            filamentExpenseFlag[sensorNum] = WAIT_ALERT_MASS_1;
        }
        break;
    case WAIT_ALERT_MASS_1:
        if (mass < ALERT_MASS && mass > FILAMENT_SENSOR_MASS)
        {
            async_piii(ALERT_MASS_PIII_TIME * 1000);
            filamentExpenseFlag[sensorNum] = WAIT_ALERT_MASS_2;
        }
        break;
    case WAIT_ALERT_MASS_2:
        if (mass < FILAMENT_SENSOR_MASS)
        {
            digitalWrite(FILAMENT_SENSOR, 1);
            async_piii(FILAMENT_SENSOR_MASS_PIII_TIME * 1000);
            filamentExpenseFlag[sensorNum] = WAIT_RESET;
        }
        break;
        // case WAIT_RESET:
        //     if (mass < 0)
        //         filamentExpenseFlag[sensorNum] = ZERO;
        break;
    default:
        break;
    }
#endif
}

extern uint8_t sensor_temp_offset_table_eep[6] EEMEM{
    60,
    70,
    80,
    90,
    100,
    110,
};

void calibration()
{
    // Start
    for (size_t i = 0; i < SCALES_MODULE_NUM; i++)
    {
        hx711Multi.tempOffsetSetMulti(i, 0, 100);
    }

    PORTD |= (1 << DIMMER_PIN);
    fanMAX();

    // Греем
    while (dryer.data.ntcTemp < 115 && dryer.data.airTemp < 110)
    {
        WDT(WDTO_250MS, 18);
        dryer.UpdateData();
        WDT_DISABLE();
    }

    PORTD &= ~(1 << DIMMER_PIN);

    // Калибруем
    while (dryer.data.airTemp > 45)
    {
        WDT(WDTO_8S, 19);

        dryer.UpdateData();
        uint8_t temp = (uint8_t)dryer.data.ntcTemp;
        uint8_t air_temp = (uint8_t)dryer.data.airTemp;
        uint8_t offset = 0;

        if (temp >= 60 && temp <= 110 && (temp % 10 == 0))
        {
            uint8_t idx = (temp - 60) / 10 + 1;
            uint8_t target = 60 + (idx - 1) * 10;
            int8_t offset = temp - air_temp;
            eeprom_write_byte(&sensor_temp_offset_table_eep[idx - 1], static_cast<uint8_t>(offset));

            for (size_t i = 0; i < SCALES_MODULE_NUM; i++)
            {
                hx711Multi.tempOffsetSetMulti(i, idx, 100);
            }
        }

        WDT_DISABLE();
    }
    fanOFF();
}

uint8_t temp_idx_rerurn(uint8_t temp)
{
    uint8_t idx = (temp - 60) / 10;
    return idx;
}

#endif
