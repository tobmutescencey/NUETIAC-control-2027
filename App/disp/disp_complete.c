#include "disp.h"
#include "disp_complete_glyphs.h"
#include "usart.h"

#include <string.h>

enum {
    WIDTH = 480, HEIGHT = 272, ROWS = 2, COLS = 9, COLON_COL = 6,
    ROW_HEIGHT = HEIGHT / ROWS, GLYPH_HEIGHT = 80,
    MIN_INK_HEIGHT = (104 * 12 + 18 - 1) / 18, // 原数字约 104 px / 18 mm，向上取整
    TX_TIMEOUT_MS = 500,
    GAP_TICKS = 4, // 1 ms 节拍下留足 3 ms，与原 HAL_Delay(3) 一致
    WAKE_TICKS = 51
};

_Static_assert(GLYPH_HEIGHT <= ROW_HEIGHT - 2, "Leave room for the divider");

typedef struct {
    const Rect* strokes;
    unsigned count;
} Glyph;

#define GLYPH(name) {name, sizeof(name) / sizeof(name[0])}

static const Glyph rows[ROWS][COLS] = {
    {GLYPH(zhua), GLYPH(qu), GLYPH(wan), GLYPH(cheng), GLYPH(ci), GLYPH(shu),
     GLYPH(colon), GLYPH(one), GLYPH(two)},
    {GLYPH(fang), GLYPH(zhi), GLYPH(wan), GLYPH(cheng), GLYPH(ci), GLYPH(shu),
     GLYPH(colon), GLYPH(one), GLYPH(two)}
};
static const unsigned left[COLS + 1] = {12, 74, 136, 198, 260, 322, 386, 406, 433, WIDTH};

/* 检查实际笔画的上下边界，避免字框够高而字迹不足 12 mm。冒号只检查边界。 */
int disp_complete_layout_valid(void) {
    for (unsigned row = 0; row < ROWS; ++row) {
        for (unsigned col = 0; col < COLS; ++col) {
            const Glyph* glyph = &rows[row][col];
            unsigned top = GLYPH_HEIGHT, bottom = 0;
            for (unsigned i = 0; i < glyph->count; ++i) {
                const Rect r = glyph->strokes[i];
                if (!r.w || !r.h || left[col] + r.x + r.w > left[col + 1]
                    || r.y + r.h > GLYPH_HEIGHT) {
                    return 0;
                }
                if (r.y < top) {
                    top = r.y;
                }
                if (r.y + r.h > bottom) {
                    bottom = r.y + r.h;
                }
            }
            if (!glyph->count || (col != COLON_COL && bottom < top + MIN_INK_HEIGHT)) {
                return 0;
            }
        }
    }
    return 1;
}

/* 比赛可能持续很久。先唤醒并恢复亮度，再按独立测试的顺序画黑底、分隔线和文字。
 * 抓取完成次数：12
 * 放置完成次数：12
 */
#define END_BYTES "\xFF\xFF\xFF"
enum { WAKE, BRIGHTNESS, STOP_REFRESH, BACKGROUND, DIVIDER, TEXT };
static const char prefix[TEXT][32] = {
    [WAKE]         = "sleep=0" END_BYTES,
    [BRIGHTNESS]   = "dim=100" END_BYTES,
    [STOP_REFRESH] = "ref_stop" END_BYTES,
    [BACKGROUND]   = "fill 0,0,480,272,0" END_BYTES,
    [DIVIDER]      = "fill 24,135,432,2,2047" END_BYTES
};

volatile DispCompleteDiagnostics g_disp_complete;
static volatile uint32_t since_ms, interval_ms;
/* 只有 USART6 中断推进游标和写帧缓冲区，直到 TC 回调才可复用。 */
static unsigned phase, row, col, stroke;
static uint8_t frame[5 + 4 * 4 + 5 + 3] = "fill ";

/* 所有坐标和宽高均小于 1000。固定上限的十进制编码，避免在中断中调用 printf。 */
static uint8_t* field(uint8_t* p, unsigned n) {
    if (n >= 100U) {
        *p++ = '0' + n / 100U;
    }
    if (n >= 10U) {
        *p++ = '0' + (n / 10U) % 10U;
    }
    *p++ = '0' + n % 10U;
    *p++ = ',';
    return p;
}

static HAL_StatusTypeDef send_frame(void) {
    if (phase < TEXT) {
        const char* cmd = prefix[phase];
        return HAL_UART_Transmit_IT(&huart6, (const uint8_t*)cmd, (uint16_t)strlen(cmd));
    }
    const Rect r = rows[row][col].strokes[stroke];
    const unsigned y = row * ROW_HEIGHT + (ROW_HEIGHT - GLYPH_HEIGHT) / 2;
    uint8_t* p = field(frame + 5, left[col] + r.x);
    p = field(p, y + r.y);
    p = field(p, r.w);
    p = field(p, r.h);
    const char* end = col < COLON_COL ? "65535" END_BYTES : "2047" END_BYTES;
    const size_t n = strlen(end);
    memcpy(p, end, n);
    return HAL_UART_Transmit_IT(&huart6, frame, (uint16_t)(p - frame + n));
}

void disp_complete_start(void) {
    if (g_disp_complete.state != DISP_COMPLETE_IDLE) {
        return;
    }
    /* 工程使用 NVIC_PRIORITYGROUP_2，低于 USART1/2、TIM2 和 TIM4。 */
    HAL_NVIC_SetPriority(USART6_IRQn, 3U, 3U);
    HAL_NVIC_EnableIRQ(USART6_IRQn);
    g_disp_complete.started_ms = HAL_GetTick();
    since_ms = g_disp_complete.started_ms;
    g_disp_complete.state = DISP_COMPLETE_WAIT;
    /* 首帧由下一次 SysTick 触发，主流程直接进入 to_home。 */
}

void disp_complete_tick(void) {
    const DispCompleteState state = g_disp_complete.state;
    if ((state == DISP_COMPLETE_WAIT || state == DISP_COMPLETE_TX)
        && HAL_GetTick() - since_ms >= interval_ms) {
        /* 帧间隔到期或发送超时。SysTick 不操作 UART，也不修改发送状态。 */
        HAL_NVIC_SetPendingIRQ(USART6_IRQn);
    }
}

static void fail(HAL_StatusTypeDef status, uint32_t error) {
    const int transmitting = g_disp_complete.state == DISP_COMPLETE_TX;
    g_disp_complete.last_status = status;
    g_disp_complete.uart_error = error;
    ++g_disp_complete.tx_failures;
    g_disp_complete.finished_ms = HAL_GetTick();
    g_disp_complete.state = DISP_COMPLETE_FAILED;
    if (transmitting) {
        (void)HAL_UART_AbortTransmit_IT(&huart6);
    }
}

void disp_complete_uart_error(uint32_t error) {
    __HAL_UART_CLEAR_OREFLAG(&huart6);
    if (g_disp_complete.state == DISP_COMPLETE_TX) {
        fail(HAL_ERROR, error);
    }
}

/* 独立测试和正式固件共用此中断入口。硬件 TXE/TC 交给 HAL，软件挂起只发一帧。 */
void USART6_IRQHandler(void) {
    if (g_disp_complete.state == DISP_COMPLETE_WAIT) {
        if (HAL_GetTick() - since_ms < interval_ms) {
            return;
        }
        const HAL_StatusTypeDef status = send_frame();
        if (status != HAL_OK) {
            fail(status, huart6.ErrorCode);
            return;
        }
        since_ms = HAL_GetTick();
        interval_ms = TX_TIMEOUT_MS;
        g_disp_complete.state = DISP_COMPLETE_TX;
        return;
    }

    HAL_UART_IRQHandler(&huart6);
    if (g_disp_complete.state == DISP_COMPLETE_TX && HAL_GetTick() - since_ms >= TX_TIMEOUT_MS) {
        fail(HAL_TIMEOUT, huart6.ErrorCode);
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef* huart) {
    if (huart != &huart6 || g_disp_complete.state != DISP_COMPLETE_TX) {
        return;
    }
    if (phase >= BACKGROUND) {
        ++g_disp_complete.commands_sent;
    }
    since_ms = HAL_GetTick();
    interval_ms = phase == WAKE ? WAKE_TICKS : GAP_TICKS;
    if (phase < TEXT) {
        ++phase;
    } else if (++stroke == rows[row][col].count) {
        stroke = 0;
        if (++col == COLS) {
            col = 0;
            if (++row == ROWS) {
                g_disp_complete.finished_ms = since_ms;
                g_disp_complete.state = DISP_COMPLETE_SENT;
                return;
            }
        }
    }
    g_disp_complete.state = DISP_COMPLETE_WAIT;
}
