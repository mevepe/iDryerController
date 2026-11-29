#pragma once

#include <stdint.h>

enum class DefText : uint8_t
{
    FIRMWARE = 0,
    AYRA,
    VERSION,
    VER,
    COOLING,
    SAVED,
    AIR,
    HEATER,
    HUMIDITY,
    ERROR,
    CHECK,
    THERMISTOR,
    OVERLOAD,
    REMOVE,
    SPOOL,
    SETUP,
    PUT,
    WEIGHT,
    GRAM,
    CELSIUS,
    BURN,
    PART,
    FREQUENCY,
};

enum class DefMenu : uint8_t
{
    DRYING = 1,
    DRYING_TEMPERATURE,
    DRYING_TIME,
    DRYING_START,
    STORAGE,
    STORAGE_TEMPERATURE,
    STORAGE_HUMIDITY,
    STORAGE_START,
    PRESETS,
    PRESETS_PLA,
    PLA_TEMPERATURE,
    PLA_TIME,
    PLA_START,
    PRESETS_PETG,
    PETG_TEMPERATURE,
    PETG_TIME,
    PETG_START,
    PRESETS_ABS,
    ABS_TEMPERATURE,
    ABS_TIME,
    ABS_START,
    SETTINGS,
    SETTINGS_PID,
    PID_KP,
    PID_KI,
    PID_KD,
    PID_KF,
    MIN_PID_DELTA_TIME_MS,
    PID_AUTOPID,
    AUTOPID_TEMPERATURE,
    AUTOPID_START,
    SETTINGS_BLOWING,
    SETTINGS_DELTA,
    SETTINGS_SERVO,
    SERVO_CLOSED,
    SERVO_OPEN,
    SERVO_CORNER,
    SERVO_TEST,
#if SCALES_MODULE_NUM > 0
    SCALES = 39,
    SCALES_COIL_1,
    COIL_1_TARA,
    COIL_1_INSTALLATION,
#endif
#if SCALES_MODULE_NUM > 1
    SCALES_COIL_2 = 43,
    COIL_2_TARA,
    COIL_2_INSTALLATION,
#endif
#if SCALES_MODULE_NUM > 2
    SCALES_COIL_3 = 46,
    COIL_3_TARA,
    COIL_3_INSTALLATION,
#endif
#if SCALES_MODULE_NUM > 3
    SCALES_COIL_4 = 49,
    COIL_4_TARA,
    COIL_4_INSTALLATION,
#endif
};

constexpr uint8_t textId(DefText id)
{
    return static_cast<uint8_t>(id);
}

constexpr uint8_t menuId(DefMenu id)
{
    return static_cast<uint8_t>(id);
}

constexpr float DEF_PID_KP_DIV = 100.0f;
constexpr float DEF_PID_KI_DIV = 10000.0f;
constexpr float DEF_PID_KD_DIV = 100.0f;
constexpr float DEF_PID_KF_DIV = 1000.0f;
constexpr float DEF_MIN_PID_DELTA_TIME_MS_DIV = 1000.0f;
