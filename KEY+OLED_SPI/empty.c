#include "ti_msp_dl_config.h"
#include "oled.h"
#include "key.h"

int main(void) {
    uint8_t  key_val, prev_key = KEY_NONE;
    uint16_t adc_val;
    uint8_t  latch_key = KEY_NONE;
    uint16_t latch_adc = 0;

    SYSCFG_DL_init();
    DL_ADC12_startConversion(ADC12_0_INST);
    OLED_Init();
    delay_cycles(3200000);

    // 初始显示
    OLED_ShowString(0, 0,  (uint8_t *)"KEY:", 12, 1);
    OLED_ShowString(30, 0, (uint8_t *)"--", 12, 1);
    OLED_ShowString(0, 16, (uint8_t *)"ADC:", 12, 1);
    OLED_ShowNum(30, 16, 0, 4, 12, 1);
    OLED_Refresh();

    while (1) {
        key_val = Key_Scan();
        adc_val = Key_ADC_Read();

        // 检测新按键按下，锁存 KEY；ADC 每秒刷新
        if (key_val != KEY_NONE && key_val != prev_key) {
            latch_key = key_val;
            latch_adc = adc_val;
        }
        prev_key = key_val;

        // 实时 ADC，锁存 KEY
        OLED_ShowString(0, 0, (uint8_t *)"KEY:", 12, 1);
        if (latch_key != KEY_NONE) {
            OLED_ShowNum(30, 0, latch_key, 2, 12, 1);
        } else {
            OLED_ShowString(30, 0, (uint8_t *)"--", 12, 1);
        }
        OLED_ShowString(0, 16, (uint8_t *)"ADC:", 12, 1);
        OLED_ShowNum(30, 16, adc_val, 4, 12, 1);
        OLED_Refresh();

        delay_cycles(800000);  // ~10ms
    }
}
