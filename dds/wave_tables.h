#ifndef WAVE_TABLES_H
#define WAVE_TABLES_H

#include <stdint.h>

#define TABLE_SIZE  1024
#define MIDPOINT    2048
#define AMPLITUDE   2047
// 1024点正弦波表
// 幅度范围: 0 ~ 4095 (12位DAC)
// 偏移量: 2048 (使波形在0~4095之间)
// 计算公式: value = 2048 + 2047 * sin(2π * i / 256)
extern const uint16_t sine_table[TABLE_SIZE];

// 方波表 (1024点，50%占空比)
extern const uint16_t square_table[TABLE_SIZE];

// 矩形波表 (RAM中)
extern uint16_t rect_table[TABLE_SIZE];

// 生成矩形波表
void generate_rect_table(uint8_t duty_percent);

#endif