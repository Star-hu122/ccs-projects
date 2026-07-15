#ifndef ADC_H
#define ADC_H

#include <stdint.h>
#include <stdbool.h>

/* DMA FIFO 采样参数 */
#define ADC_SAMPLE_SIZE     4096
#define ADC_FIFO_SAMPLES    ADC_SAMPLE_SIZE>>1

#define ADC_VREF_MV         3300u
#define ADC_MAX_VALUE       4095u

/* 时间窗口参数（周期计数法） */
#define TIMER_CLK_FREQ      125000u
#define TIMER_LOAD_VALUE    24999u
#define TIME_WINDOW_SEC     2.0f

/* 比较器参数 */
#define COMP_INST_REF_VOLTAGE_mV        (3300)
#define COMP_INST_DAC8_OUTPUT_VOLTAGE_mV (100)

/* === ADC 模块 API === */

/* 初始化 ADC、DMA、比较器、定时器及中断 */
void adc_init(void);

/* 启动一次 DMA ADC 采样 */
void adc_start_capture(void);

/* 检查 DMA 采样是否完成 */
bool adc_is_done(void);

/* 停止 ADC 转换 */
void adc_stop_conversion(void);

/* 获取采样缓冲区指针 */
const uint16_t *adc_get_samples(void);

/* 计算峰峰值幅值 (mV) */
uint16_t adc_calc_amplitude_mv(void);

/* === 周期计数法频率测量 API（保留） === */

/* 检查是否有新的频率测量结果 */
bool adc_is_freq_ready(void);

/* 获取周期计数法测得的频率 (Hz)，调用后清除 ready 标志 */
uint32_t adc_get_pulse_freq(void);

/* 清除频率测量标志 */
void adc_clear_freq_ready(void);

/* === UART 工具 === */

/* 发送字符串 */
void adc_send_string(const char *str);

/* 数字转字符串并发送 */
void adc_print_u32(const char *prefix, uint32_t value, const char *suffix);


#endif /* ADC_H */
