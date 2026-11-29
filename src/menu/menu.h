#include <Arduino.h>
#include "Configuration.h"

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
    uint8_t id;
    uint8_t parentID;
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
    {i0, 0, 0, 0, 0, EEPROM_VALIDATION_VALUE, NULL},
    {i1, 1, 0, 0, 0, 0, NULL},
    {i2, 2, 1, 0, CE, 60, NULL},
    {i3, 3, 1, 0, 1140, 240, NULL},
    {i4, 4, 1, 0, 0, 0, &mainDryStart},
    {i5, 5, 0, 0, 0, 0, NULL},
    {i2, 6, 5, 0, CE, 35, NULL},
    {i7, 7, 5, 5, 40, 15, NULL},
    {i4, 8, 5, 0, 0, 0, &storageStart},
    {i9, 9, 0, 0, 0, 0, NULL},
    {i10, 10, 9, 0, 0, 0, NULL},
    {i2, 11, 10, 45, CE, 55, NULL},
    {i3, 12, 10, 120, 1140, 180, NULL},
    {i4, 13, 10, 0, 0, 0, &plaDryStart},
    {i14, 14, 9, 0, 0, 0, NULL},
    {i2, 15, 14, 45, 100, 65, NULL},
    {i3, 16, 14, 120, 1140, 240, NULL},
    {i4, 17, 14, 0, 0, 0, &petgDryStart},
    {i18, 18, 9, 0, 0, 0, NULL},
    {i2, 19, 18, 45, CE, 90, NULL},
    {i3, 20, 18, 120, 1140, 240, NULL},
    {i4, 21, 18, 0, 0, 0, &absDryStart},
    {i22, 22, 0, 0, 0, 0, NULL},
    {i23, 23, 22, 0, 0, 0, NULL},
    {i24, 24, 23, 0, 65535, 3, NULL},
    {i25, 25, 23, 0, 65535, 8, NULL},
    {i26, 26, 23, 0, 65535, 100, NULL},
    {i27, 27, 23, 1, 65535, 333, NULL},
    {i28, 28, 23, 1, 65535, 333, NULL},
    {i29, 29, 23, 0, 0, 0, NULL},
    {i2, 30, 29, 30, CE, 65, NULL},
    {i4, 31, 29, 0, 0, 0, &autoPidStart},
    {i31, 32, 22, 70, 100, 100, NULL},
    {i32, 33, 22, 0, 50, 20, NULL},
    {i33, 34, 22, 0, 0, 0, NULL},
    {i34, 35, 34, 0, 60, 10, NULL},
    {i35, 36, 34, 0, 10, 1, NULL},
    {i36, 37, 34, 0, 90, 45, NULL},
    {i37, 38, 34, 0, 90, 0, NULL},
    {i38, 39, 34, 0, 0, 0, &servoTest},
#if SCALES_MODULE_NUM > 0
    {i40, 40, 0, 0, 0, 0, NULL},
    {i41, 41, 39, 0, 0, 0, NULL},
    {i42, 42, 40, 0, 500, 0, NULL},
    {i43, 43, 40, 0, 0, 0, setSpool1},
#endif
#if SCALES_MODULE_NUM > 1
    {i44, 44, 39, 0, 0, 0, NULL},
    {i42, 45, 43, 0, 500, 0, NULL},
    {i43, 46, 43, 0, 0, 0, &setSpool2},
#endif
#if SCALES_MODULE_NUM > 2
    {i45, 47, 39, 0, 0, 0, NULL},
    {i42, 48, 46, 0, 500, 0, NULL},
    {i43, 49, 46, 0, 0, 0, &setSpool3},
#endif
#if SCALES_MODULE_NUM > 3
    {i46, 50, 39, 0, 0, 0, NULL},
    {i42, 51, 49, 0, 500, 0, NULL},
    {i43, 52, 49, 0, 0, 0, &setSpool4},
#endif
};

inline menuItem readMenuItem(const menuItem items[], uint8_t id)
{
    menuItem item;
    eeprom_read_block(&item, &items[id], sizeof(item));
    return item;
}

inline uint16_t readMenuValue(const menuItem items[], uint8_t id)
{
    return eeprom_read_word(&items[id].value);
}

inline void writeMenuValue(menuItem items[], uint8_t id, uint16_t value)
{
    eeprom_update_word(&items[id].value, value);
}
