/*
 * PC9 启动键独立测试。松手后，50~999 ms 输出 0，>= 1000 ms 输出 1。
 * 固件 + DAPLink 读 RAM（不用接 UART）：
 * cmake --preset Test
 * cmake --build build/Test --target nailong_start_test
 * cmake --build build/Test --target flash_start_test
 * Test/read_start.sh            # 每条结果后跑一次，打印 g_start_log 里累计的结果
 * Test/read_start.sh --clear    # 清计数，固件继续跑
 */
#include <stdint.h>

#include "board_hal.h"
#include "switch_io.h"

#define DEBOUNCE_MS   20U
#define MIN_PRESS_MS  50U
#define LONG_PRESS_MS 1000U

typedef enum { WAIT_RELEASE, READY, PRESSED } ButtonState;

typedef struct {
    ButtonState state;
    uint8_t level;       // PC9 上拉：1 松开，0 按下
    uint32_t changed_at; // 最后一次原始电平变化
    uint32_t pressed_at;
} Button;

/* 每毫秒采样。仅在有效松开时返回 0 或 1，其他情况返回 -1。 */
static int button_sample(Button* key, uint8_t level, uint32_t now) {
    if (level != key->level) {
        key->level      = level;
        key->changed_at = now;
    }
    if (now - key->changed_at < DEBOUNCE_MS) {
        return -1;
    }

    if (key->state == WAIT_RELEASE) {
        if (level == 1U) {
            key->state = READY; // 上电已按住的那一次不计
        }
    } else if (key->state == READY) {
        if (level == 0U) {
            key->pressed_at = key->changed_at;
            key->state      = PRESSED;
        }
    } else if (level == 1U) {
        // 两个边沿都取稳定区间的起点，松开消抖不计入按压时间。
        const uint32_t ms = key->changed_at - key->pressed_at;
        key->state        = READY;
        if (ms >= MIN_PRESS_MS) {
            return ms >= LONG_PRESS_MS ? 1 : 0;
        }
    }
    return -1;
}

/* 与 Test/read_start.sh 对应。先写结果再更新计数，连续两次相同的值也能逐条显示。 */
volatile struct {
    uint32_t magic;
    uint32_t count;
    uint32_t results[16];
} g_start_log;

void SysTick_Handler(void) { HAL_IncTick(); }

int main(void) {
    Button key = {0};
    HAL_Init();                      // 使用复位默认的 16 MHz HSI 和 HAL 的 1 ms SysTick
    Switch_Init();
    g_start_log.magic = 0x53544152U; // "STAR"

    for (;;) {
        const uint32_t now = HAL_GetTick();
        const int result   = button_sample(&key, switch_pressed(), now);
        if (result >= 0) {
            const uint32_t n             = g_start_log.count;
            g_start_log.results[n % 16U] = (uint32_t)result;
            g_start_log.count            = n + 1U;
        }
        __WFI();                     // 下一次 SysTick 唤醒，不依赖调试器或电脑
    }
}
