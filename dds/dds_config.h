#ifndef DDS_CONFIG_H
#define DDS_CONFIG_H

#include <stdint.h>

// DDS核心参数
#define DDS_PHASE_ACC_BITS     32      // 相位累加器位数 (固定32位)
#define DDS_TABLE_SIZE         1024     // 波形表点数 (必须是2的幂)
#define DDS_TABLE_MASK         0x3FF    // 索引掩码 (TABLE_SIZE - 1)

// 采样率配置 (定时器中断频率)
#define DDS_SAMPLE_RATE_HZ     200000  // 200kHz采样率

// 波形类型
typedef enum {
    WAVE_SINE = 0,
    WAVE_SQUARE,
    WAVE_RECT
} wave_type_t;

// 幅度参数
#define AMPLITUDE_MAX       4095
#define AMPLITUDE_HALF      2048

// 频率控制字计算宏
// 公式: freq_word = (target_freq * 2^32) / sample_rate
#define DDS_CALC_FREQ_WORD(target_freq) \
    ((uint32_t)(((uint64_t)(target_freq) << 32) / DDS_SAMPLE_RATE_HZ))

// 全局变量
extern volatile uint32_t dds_freq_word;
extern volatile uint32_t dds_phase_acc;
extern volatile wave_type_t current_wave;
extern volatile uint16_t amplitude_scale;
extern volatile uint8_t rect_duty;

// 函数声明
void dds_init(void);
void dds_set_frequency(uint32_t freq_hz);
void dds_set_waveform(wave_type_t wave);
void dds_set_amplitude(uint16_t mv);
void dds_set_rect_duty(uint8_t duty_percent);

#endif