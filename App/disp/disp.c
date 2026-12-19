#include "disp.h"

#include "usart.h"

#include <stdio.h>
#include <string.h>

/* 复用独立 F407_TJC_Screen_Debug 工程的 cls/fill 七段绘图思路。
 * 不要求屏内存在 t0、特定页面或字库，不改屏幕 Flash。 */
#define DISP_WIDTH          480U
#define DISP_HEIGHT         272U
#define DISP_DEFAULT_BAUD   9600U
#define DISP_TX_TIMEOUT_MS  500U
#define DISP_WHITE          65535U
#define DISP_CYAN           2047U
#define DISP_GREY           33808U

volatile DispDiagnostics g_disp;

/* 每条命令有完整 FF FF FF 结尾；HAL 等到 TC 后再留处理间隔。 */
static int command(const char* text) {
    uint8_t frame[64];
    const size_t length = strlen(text);
    if (length > sizeof frame - 3U) {
        return 0;
    }
    memcpy(frame, text, length);
    memset(frame + length, 0xFF, 3U);
    g_disp.tx_status = HAL_UART_Transmit(&huart6, frame, (uint16_t)(length + 3U), DISP_TX_TIMEOUT_MS);
    if (g_disp.tx_status != HAL_OK) {
        ++g_disp.tx_failures;
        return 0;
    }
    ++g_disp.commands_sent;
    HAL_Delay(3U);
    return 1;
}

static int set_baud(uint32_t baud) {
    huart6.Init.BaudRate = baud;
    if (HAL_UART_Init(&huart6) != HAL_OK) {
        return 0;
    }
    g_disp.baud = baud;
    __HAL_UART_CLEAR_OREFLAG(&huart6);
    return 1;
}

static void sync_commands(void) {
    /* 丢弃可能残留的不完整命令，沿用旧屏独立调试工程的同步方式。 */
    uint8_t sync[] = {0x00U, 0xFFU, 0xFFU, 0xFFU};
    (void)HAL_UART_Transmit(&huart6, sync, sizeof sync, DISP_TX_TIMEOUT_MS);
}

static void find_baud(void) {
    /* 视频调试工程会把屏临时切至115200/921600；主控单独复位时屏未必回9600。
     * 只探测，不写 baud/bauds；无PC7回传时回退原来的9600发送。 */
    static const uint32_t rates[] = {
        DISP_DEFAULT_BAUD, 115200U, 921600U, 57600U, 38400U, 19200U,
        4800U, 2400U, 230400U, 345600U, 460800U, 500000U
    };
    for (size_t i = 0; i < sizeof rates / sizeof rates[0]; ++i) {
        if (!set_baud(rates[i])) {
            continue;
        }
        sync_commands();
        if (!command("connect")) {
            continue;
        }
        const uint32_t started = HAL_GetTick();
        uint8_t matched = 0U;
        while (HAL_GetTick() - started < 500U) {
            uint8_t byte;
            if (HAL_UART_Receive(&huart6, &byte, 1U, 1U) == HAL_OK) {
                static const char reply[] = "comok";
                matched = byte == (uint8_t)reply[matched] ? matched + 1U : (byte == 'c' ? 1U : 0U);
                if (matched == 5U) {
                    g_disp.connection_confirmed = 1U;
                    return;
                }
            }
        }
    }
    (void)set_baud(DISP_DEFAULT_BAUD);
}

static int fill(unsigned x, unsigned y, unsigned w, unsigned h, unsigned colour) {
    char text[64];
    if (w == 0U || h == 0U || x >= DISP_WIDTH || y >= DISP_HEIGHT
        || w > DISP_WIDTH - x || h > DISP_HEIGHT - y) {
        return 0;
    }
    snprintf(text, sizeof text, "fill %u,%u,%u,%u,%u", x, y, w, h, colour);
    return command(text);
}

static int digit(unsigned x, unsigned y, int value) {
    /* a,b,c,d,e,f,g：沿用旧工程的46x104七段数码管，扩展支持颜色号4/5/6。
     * 全部用白色保证黑底对比度，避免颜色号5（黑色）被画成不可见。 */
    static const uint8_t masks[] = {0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D};
    static const uint8_t rectangles[7][4] = {
        {8, 0, 30, 8}, {38, 8, 8, 40}, {38, 56, 8, 40}, {8, 96, 30, 8},
        {0, 56, 8, 40}, {0, 8, 8, 40}, {8, 48, 30, 8}
    };
    const uint8_t mask = value < 0 ? 0x40U : masks[value];
    for (unsigned segment = 0U; segment < 7U; ++segment) {
        if ((mask & (1U << segment)) != 0U) {
            const uint8_t* r = rectangles[segment];
            if (!fill(x + r[0], y + r[1], r[2], r[3], value < 0 ? DISP_GREY : DISP_WHITE)) {
                return 0;
            }
        }
    }
    return 1;
}

static int render(const int* task) {
    if (!command("ref_stop") || !command("cls 0") || !fill(24U, 135U, 432U, 2U, DISP_CYAN)) {
        return 0;
    }
    for (unsigned row = 0U; row < 2U; ++row) {
        const unsigned y = 12U + row * 140U;
        for (unsigned column = 0U; column < 7U; ++column) {
            const unsigned x = 35U + column * 60U;
            if (column == 3U) {
                if (!fill(x + 5U, y + 48U, 36U, 8U, DISP_CYAN)
                    || !fill(x + 19U, y + 34U, 8U, 36U, DISP_CYAN)) {
                    return 0;
                }
            } else {
                const unsigned index = row * 6U + column - (column > 3U ? 1U : 0U);
                if (!digit(x, y, task == NULL ? -1 : task[index])) {
                    return 0;
                }
            }
        }
    }
    return 1;
}

void disp_init(void) {
    memset((void*)&g_disp, 0, sizeof g_disp);
    HAL_Delay(2000U); // 等屏幕启动；此时整车尚未执行运动
    find_baud();
    sync_commands();
    if (!command("sleep=0")) {
        return;
    }
    HAL_Delay(50U);
    if (command("dim=100")) {
        (void)render(NULL); // 上电先看到两行 ---+---，不再清空后一直留白
    }
}

void disp_task(const int task[12]) {
    if (g_disp_complete.state != DISP_COMPLETE_IDLE) {
        return; // 返程后 USART6 留给完成页，避免阻塞发送与中断发送交错
    }
    g_disp.task_valid = 0U;
    g_disp.task_drawn = 0U;
    if (task == NULL) {
        return;
    }
    for (uint8_t group = 0; group < 4U; ++group) {
        const int max_digit = (group % 2U == 0U) ? 6 : 3;
        for (uint8_t i = 0; i < 3U; ++i) {
            const int digit = task[group * 3U + i];
            if (digit < 1 || digit > max_digit) {
                return;
            }
        }
    }
    g_disp.task_valid = 1U;
    if (!command("sleep=0")) {
        return;
    }
    HAL_Delay(50U); // 扫码等待时间较长时，屏可能已经自动休眠
    if (!command("dim=100")) {
        return;
    }
    g_disp.task_drawn = (uint32_t)render(task);
}
