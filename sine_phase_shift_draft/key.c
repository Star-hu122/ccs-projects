#include "key.h"
#include <stdbool.h>

/* ADC center values for 4x4 matrix keyboard on PA17 */
static const uint16_t key_adc_center[KEY_COUNT] = {
    250,   // Key  1
    571,   // Key  2  (resting value — keyboard floats here when idle)
    732,   // Key  3
    932,   // Key  4
    1252,  // Key  5  (+)
    1502,  // Key  6  (-)
    1732,  // Key  7  (mode)
    2032,  // Key  8
    2232,  // Key  9
    2502,  // Key 10
    2752,  // Key 11
    3032,  // Key 12
    3252,  // Key 13
    3532,  // Key 14
    3832,  // Key 15
    4032,  // Key 16
};

typedef enum {
    STATE_IDLE,  /* No active key pressed — waiting */
    STATE_HOLD,  /* Active key was triggered — waiting for release */
} key_state_t;

static key_state_t g_key_state     = STATE_IDLE;
static uint8_t     g_key_candidate = 0;
static uint8_t     g_key_debounce  = 0;
static uint8_t     g_key_release   = 0;

/* Only keys 5, 6, 7 are wired as active on this keyboard */
static bool is_active_key(uint8_t key)
{
    return (key >= 5 && key <= 7);
}

static uint8_t match_key(uint16_t adc_val)
{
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

uint16_t Key_ADC_Read(void)
{
    return DL_ADC12_getMemResult(ADC12_KEY_INST, ADC12_KEY_ADCMEM_0);
}

uint8_t Key_Scan(void)
{
    uint8_t key = match_key(Key_ADC_Read());

    switch (g_key_state) {

        case STATE_IDLE:
            if (!is_active_key(key)) {
                g_key_candidate = 0;
                g_key_debounce  = 0;
                return KEY_NONE;
            }
            if (key == g_key_candidate) {
                g_key_debounce++;
                if (g_key_debounce >= KEY_DEBOUNCE_CNT) {
                    g_key_state  = STATE_HOLD;
                    g_key_release = 0;
                    return key;
                }
            } else {
                g_key_candidate = key;
                g_key_debounce  = 1;
            }
            return KEY_NONE;

        case STATE_HOLD:
            if (!is_active_key(key)) {
                g_key_release++;
                if (g_key_release >= KEY_DEBOUNCE_CNT) {
                    g_key_state     = STATE_IDLE;
                    g_key_candidate = 0;
                    g_key_debounce  = 0;
                }
            } else {
                g_key_release = 0;
            }
            return KEY_NONE;

        default:
            g_key_state = STATE_IDLE;
            return KEY_NONE;
    }
}
