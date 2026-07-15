#include "key.h"

// 实测 ADC 中心值：Key 1=250, Key 2=571, Key 3=732, 之后约 +200
static const uint16_t key_adc_center[KEY_COUNT] = {
    250,   // Key  1
    571,   // Key  2
    732,   // Key  3
    932,   // Key  4
    1252,  // Key  5
    1502,  // Key  6
    1732,  // Key  7
    2032,  // Key  8
    2232,  // Key  9
    2502,  // Key 10
    2752,  // Key 11
    3032,  // Key 12
    3252,  // Key 13
    3532,  // Key 14
    3832,  // Key 15
    4032,  // Key 16 (待确认)
};

uint16_t Key_ADC_Read(void)
{
    return DL_ADC12_getMemResult(ADC12_0_INST, ADC12_0_ADCMEM_0);
}

uint8_t Key_Scan(void)
{
    uint16_t adc_val = Key_ADC_Read();
    uint8_t i;

    for (i = 0; i < KEY_COUNT; i++) {
        uint16_t center = key_adc_center[i];
        uint16_t diff;

        if (adc_val >= center) {
            diff = adc_val - center;
        } else {
            diff = center - adc_val;
        }

        if (diff <= KEY_ADC_THRESHOLD) {
            return i + 1;
        }
    }

    return KEY_NONE;
}
