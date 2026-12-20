#include <Arduino.h>
#include "Configuration.h"
#include "def.h"

#if LANG == 0
#include "menu_ru_ext.h"
#include "font_ru.h"
#define PADDING_V 0
#define PADDING_OFFSET 0

#elif LANG == 1
#include "menu_en_ext.h"
#include "font_en.h"
#define PADDING_OFFSET 1
#define PADDING_V 2
#endif

#define EEPROM_VALIDATION_VALUE 123

typedef void (*ptrFunc)();

struct menuItem
{
    PGM_P text;
    DefMenu id;
    DefMenu parentID;
    uint16_t min;
    uint16_t max;
    uint16_t value;
    ptrFunc function;
};

void dryStart();
void mainDryStart();
void plaDryStart();
void petgDryStart();
void absDryStart();
void storageStart();
void autoPidStart();
void servoTest();
#if SCALES_MODULE_NUM > 0
void setSpool1();
#endif
#if SCALES_MODULE_NUM > 1
void setSpool2();
#endif
#if SCALES_MODULE_NUM > 2
void setSpool3();
#endif
#if SCALES_MODULE_NUM > 3
void setSpool4();
#endif

PGM_P const serviceTxt[] PROGMEM = {
    s0,
    s1,
    s2,
    s3,
    s4,
    s5,
    s6,
    s7,
    s8,
    s9,
    s10,
    s11,
    s12,
    s13,
    s14,
    s15,
    s16,
    s17,
    s18,
    s19,
    s20,
    s21,
    s22,
};

menuItem menuItems[] EEMEM = {
    {i0, DefMenu::NONE, DefMenu::NONE, 0, 0, EEPROM_VALIDATION_VALUE, NULL},
    {i1, DefMenu::DRYING, DefMenu::NONE, 0, 0, 0, NULL},
    {i2, DefMenu::DRYING_TEMPERATURE, DefMenu::DRYING, 0, CE, 60, NULL},
    {i3, DefMenu::DRYING_TIME, DefMenu::DRYING, 0, 1140, 240, NULL},
    {i4, DefMenu::DRYING_START, DefMenu::DRYING, 0, 0, 0, &mainDryStart},
    {i5, DefMenu::STORAGE, DefMenu::NONE, 0, 0, 0, NULL},
    {i2, DefMenu::STORAGE_TEMPERATURE, DefMenu::STORAGE, 0, CE, 35, NULL},
    {i7, DefMenu::STORAGE_HUMIDITY, DefMenu::STORAGE, 5, 40, 15, NULL},
    {i4, DefMenu::STORAGE_START, DefMenu::STORAGE, 0, 0, 0, &storageStart},
    {i9, DefMenu::PRESETS, DefMenu::NONE, 0, 0, 0, NULL},
    {i10, DefMenu::PRESETS_PLA, DefMenu::PRESETS, 0, 0, 0, NULL},
    {i2, DefMenu::PLA_TEMPERATURE, DefMenu::PRESETS_PLA, 45, CE, 55, NULL},
    {i3, DefMenu::PLA_TIME, DefMenu::PRESETS_PLA, 120, 1140, 180, NULL},
    {i4, DefMenu::PLA_START, DefMenu::PRESETS_PLA, 0, 0, 0, &plaDryStart},
    {i14, DefMenu::PRESETS_PETG, DefMenu::PRESETS, 0, 0, 0, NULL},
    {i2, DefMenu::PETG_TEMPERATURE, DefMenu::PRESETS_PETG, 45, 100, 65, NULL},
    {i3, DefMenu::PETG_TIME, DefMenu::PRESETS_PETG, 120, 1140, 240, NULL},
    {i4, DefMenu::PETG_START, DefMenu::PRESETS_PETG, 0, 0, 0, &petgDryStart},
    {i18, DefMenu::PRESETS_ABS, DefMenu::PRESETS, 0, 0, 0, NULL},
    {i2, DefMenu::ABS_TEMPERATURE, DefMenu::PRESETS_ABS, 45, CE, 90, NULL},
    {i3, DefMenu::ABS_TIME, DefMenu::PRESETS_ABS, 120, 1140, 240, NULL},
    {i4, DefMenu::ABS_START, DefMenu::PRESETS_ABS, 0, 0, 0, &absDryStart},
    {i22, DefMenu::SETTINGS, DefMenu::NONE, 0, 0, 0, NULL},
    {i23, DefMenu::SETTINGS_PID, DefMenu::SETTINGS, 0, 0, 0, NULL},
    {i24, DefMenu::PID_KP, DefMenu::SETTINGS_PID, 0, 65535, 3, NULL},
    {i25, DefMenu::PID_KI, DefMenu::SETTINGS_PID, 0, 65535, 8, NULL},
    {i26, DefMenu::PID_KD, DefMenu::SETTINGS_PID, 0, 65535, 100, NULL},
    {i27, DefMenu::PID_KF, DefMenu::SETTINGS_PID, 1, 65535, 333, NULL},
    {i28, DefMenu::MIN_PID_DELTA_TIME_MS, DefMenu::SETTINGS_PID, 1, 65535, 333, NULL},
    {i29, DefMenu::PID_AUTOPID, DefMenu::SETTINGS_PID, 0, 0, 0, NULL},
    {i2, DefMenu::AUTOPID_TEMPERATURE, DefMenu::PID_AUTOPID, 30, CE, 65, NULL},
    {i4, DefMenu::AUTOPID_START, DefMenu::PID_AUTOPID, 0, 0, 0, &autoPidStart},
    {i31, DefMenu::SETTINGS_BLOWING, DefMenu::SETTINGS, 70, 100, 100, NULL},
    {i32, DefMenu::SETTINGS_DELTA, DefMenu::SETTINGS, 0, 50, 20, NULL},
    {i33, DefMenu::SETTINGS_SERVO, DefMenu::SETTINGS, 0, 0, 0, NULL},
    {i34, DefMenu::SERVO_CLOSED, DefMenu::SETTINGS_SERVO, 0, 60, 10, NULL},
    {i35, DefMenu::SERVO_OPEN, DefMenu::SETTINGS_SERVO, 0, 10, 1, NULL},
    {i36, DefMenu::SERVO_CORNER, DefMenu::SETTINGS_SERVO, 0, 90, 45, NULL},
    {i37, DefMenu::SERVO_OFFSET, DefMenu::SETTINGS_SERVO, 0, 90, 0, NULL},
    {i38, DefMenu::SERVO_TEST, DefMenu::SETTINGS_SERVO, 0, 0, 0, &servoTest},
#if SCALES_MODULE_NUM > 0
    {i40, DefMenu::SCALES, DefMenu::SETTINGS, 0, 0, 0, NULL},
    {i41, DefMenu::SCALES_COIL_1, DefMenu::SCALES, 0, 0, 0, NULL},
    {i42, DefMenu::COIL_1_TARA, DefMenu::SCALES_COIL_1, 0, 500, 0, NULL},
    {i43, DefMenu::COIL_1_INSTALLATION, DefMenu::SCALES_COIL_1, 0, 0, 0, setSpool1},
#endif
#if SCALES_MODULE_NUM > 1
    {i44, DefMenu::SCALES_COIL_2, DefMenu::SCALES, 0, 0, 0, NULL},
    {i42, DefMenu::COIL_2_TARA, DefMenu::SCALES_COIL_2, 0, 500, 0, NULL},
    {i43, DefMenu::COIL_2_INSTALLATION, DefMenu::SCALES_COIL_2, 0, 0, 0, &setSpool2},
#endif
#if SCALES_MODULE_NUM > 2
    {i47, DefMenu::SCALES_COIL_3, DefMenu::SCALES, 0, 0, 0, NULL},
    {i42, DefMenu::COIL_3_TARA, DefMenu::SCALES_COIL_3, 0, 500, 0, NULL},
    {i43, DefMenu::COIL_3_INSTALLATION, DefMenu::SCALES_COIL_3, 0, 0, 0, &setSpool3},
#endif
#if SCALES_MODULE_NUM > 3
    {i50, DefMenu::SCALES_COIL_4, DefMenu::SCALES, 0, 0, 0, NULL},
    {i42, DefMenu::COIL_4_TARA, DefMenu::SCALES_COIL_4, 0, 500, 0, NULL},
    {i43, DefMenu::COIL_4_INSTALLATION, DefMenu::SCALES_COIL_4, 0, 0, 0, &setSpool4},
#endif
};

inline menuItem readMenuItem(const menuItem items[], DefMenu id)
{
    menuItem item;
    eeprom_read_block(&item, &items[menuId(id)], sizeof(item));
    return item;
}

inline uint16_t readMenuValue(const menuItem items[], DefMenu id)
{
    return eeprom_read_word(&items[menuId(id)].value);
}

inline void writeMenuValue(menuItem items[], DefMenu id, uint16_t value)
{
    eeprom_update_word(&items[menuId(id)].value, value);
}
