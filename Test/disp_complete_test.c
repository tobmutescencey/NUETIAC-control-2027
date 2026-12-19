/*
 * TJC 480x272 完成页独立测试。PC6 → 屏 RX，PC7 ← 屏 TX，共地。
 * cmake --preset Test
 * cmake --build build/Test --target nailong_disp_complete_test
 * cmake --build build/Test --target flash_disp_complete_test
 *
 * 示例任务码停留 2 秒，模拟启动返程，绘制固定的 12 次抓取和 12 次放置。
 * 9600 波特率下绘制约需 9.5 秒，随后保持画面，便于实测字高（预计 13.5~13.8 mm）。
 * 抓取完成次数：12
 * 放置完成次数：12
 */
#include "disp.h"
#include "usart.h"

/* SENT 仅表示串口发送成功。实屏仍需核对文字及字高。 */
volatile enum { INIT, BAD_LAYOUT, UART_ERROR, TASK_SHOWN, DRAWING, SENT, BAD_COUNT } g_disp_test;

void SysTick_Handler(void) {
    HAL_IncTick();
    disp_complete_tick();
}

/* 独立固件不链接负责 USART1/2 的 Serial.c。 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef* huart) {
    if (huart == &huart6) {
        disp_complete_uart_error(huart->ErrorCode);
    }
}

void Error_Handler(void) {
    g_disp_test = UART_ERROR;
    for (;;) {
        __WFI();
    }
}

int main(void) {
    static const int task[12] = {1, 2, 3, 3, 1, 2, 4, 5, 6, 1, 2, 3};
    HAL_Init();
    MX_USART6_UART_Init();
    if (!disp_complete_layout_valid()) {
        g_disp_test = BAD_LAYOUT;
    } else {
        disp_init();
        disp_task(task);
        if (!g_disp.task_drawn) {
            Error_Handler();
        }
        g_disp_test = TASK_SHOWN;
        HAL_Delay(2000U);
        g_disp_test = DRAWING;
        disp_complete_start();
    }
    for (;;) {
        if (g_disp_complete.state == DISP_COMPLETE_SENT) {
            /* 原独立测试的 316 条 fill，另有 3 条控制指令不计入。 */
            g_disp_test = g_disp_complete.commands_sent == 316U ? SENT : BAD_COUNT;
        } else if (g_disp_complete.state == DISP_COMPLETE_FAILED) {
            g_disp_test = UART_ERROR;
        }
        __WFI();
    }
}
