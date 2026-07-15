#ifndef __KEY_H
#define __KEY_H

#include "ti_msp_dl_config.h"

// 按键返回值：1~16 表示对应按键，0 表示无按键按下
#define KEY_NONE    0
#define KEY_COUNT   16

// 每个按键的 ADC 中心值和容差
// {key_num, adc_center, tolerance}
// 按键实际 ADC 值落在 [center - tol, center + tol] 范围内即识别为该按键
// 可根据实际电阻分压电路调整
#define KEY_ADC_THRESHOLD  200
#define KEY_DEBOUNCE_CNT   3

// 读取原始 ADC 值（PA17，ADC1 CH2）
uint16_t Key_ADC_Read(void);

// 扫描按键，返回按键编号 1~16，无按键返回 0
uint8_t Key_Scan(void);

#endif
