#include "key.h"
#include "ti_msp_dl_config.h"   // 提供 GPIO 读写函数和引脚定义

// ===== 硬件引脚映射（PA2 ~ PA8） =====
#define KEY_PORT        GPIOA
#define KEY_FREQ_UP_PIN     DL_GPIO_PIN_8
#define KEY_FREQ_DOWN_PIN   DL_GPIO_PIN_28
#define KEY_AMP_UP_PIN      DL_GPIO_PIN_27
#define KEY_AMP_DOWN_PIN    DL_GPIO_PIN_22
#define KEY_DUTY_UP_PIN     DL_GPIO_PIN_18
#define KEY_DUTY_DOWN_PIN   DL_GPIO_PIN_24
#define KEY_WAVE_PIN        DL_GPIO_PIN_17

// ===== 消抖参数 =====
#define DEBOUNCE_COUNT  2       // 连续 2 次扫描确认（40ms）

// ===== 按键状态 =====
typedef struct {
    uint8_t history;    // 历史位（0=按下，1=释放）
    uint8_t cnt;        // 消抖计数
    uint8_t pressed;    // 当前确认按下标志
} key_state_t;

static key_state_t keys[KEY_NUM];
static key_callback_t user_callback = 0;

// ===== 读取指定按键引脚状态 =====
static uint8_t read_pin(uint8_t key_id)
{
    uint32_t pin;
    switch (key_id) {
        case KEY_FREQ_UP:   pin = KEY_FREQ_UP_PIN;   break;
        case KEY_FREQ_DOWN: pin = KEY_FREQ_DOWN_PIN; break;
        case KEY_AMP_UP:    pin = KEY_AMP_UP_PIN;    break;
        case KEY_AMP_DOWN:  pin = KEY_AMP_DOWN_PIN;  break;
        case KEY_DUTY_UP:   pin = KEY_DUTY_UP_PIN;   break;
        case KEY_DUTY_DOWN: pin = KEY_DUTY_DOWN_PIN; break;
        case KEY_WAVE:      pin = KEY_WAVE_PIN;      break;
        default:            return 1;                 // 无效键视为释放
    }
    // 返回 1：释放（高电平），0：按下（低电平）
    return DL_GPIO_readPins(KEY_PORT, pin) ? 1 : 0;
}

// ===== 初始化 =====
void key_init(key_callback_t cb)
{
    for (int i = 0; i < KEY_NUM; i++) {
        keys[i].history = 0xFF;     // 初始认为全部释放
        keys[i].cnt = 0;
        keys[i].pressed = 0;
    }
    user_callback = cb;
}

// ===== 按键扫描（每 20ms 调用） =====
void key_task(void)
{
    
    for (int i = 0; i < KEY_NUM; i++) {
        uint8_t pin = read_pin(i);
        
        // 左移历史，最低位记录当前状态
        keys[i].history = (keys[i].history << 1) | pin;
        
        if (keys[i].history == 0x00) {          // 连续 8 次为 0（按下）
            keys[i].cnt++;
            if (keys[i].cnt >= DEBOUNCE_COUNT && !keys[i].pressed) {
                keys[i].pressed = 1;
                if (user_callback) {
                    user_callback(i);           // 触发回调
                }
            }
        } else if (keys[i].history == 0xFF) {   // 连续 8 次为 1（释放）
            keys[i].cnt = 0;
            keys[i].pressed = 0;
        }
    }
}