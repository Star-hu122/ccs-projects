#ifndef KEY_H
#define KEY_H

#include <stdint.h>

// 按键编号（与硬件接法对应）
enum {
    KEY_FREQ_UP = 0,
    KEY_FREQ_DOWN,
    KEY_AMP_UP,
    KEY_AMP_DOWN,
    KEY_DUTY_UP,
    KEY_DUTY_DOWN,
    KEY_WAVE,
    KEY_NUM
};

// 按键事件回调函数类型
typedef void (*key_callback_t)(uint8_t key_id);

// 初始化按键模块，注册回调
void key_init(key_callback_t cb);

// 主循环中每 20ms 调用一次，负责消抖并触发回调
void key_task(void);

#endif