#ifndef DISP_H
#define DISP_H

#include <stdint.h>

/* TJC 480x272串口屏：USART6，PC6(TX)/PC7(RX)，8N1。
 * 启动时轮询connect回传探测波特率，无回传时回退9600。仅完成页使用发送中断。
 * cls/fill直接画七段数码管，不依赖屏内t0控件、字库或新下载的屏幕工程。 */
void disp_init(void);

/* 完整四组任务码：组1/3为抓取颜色1~6，组2/4为放置环号1~3。
 * 同屏两行：组1+组2 / 组3+组4。非法值不绘制。 */
void disp_task(const int task[12]);

/* 调试器可观察：task_drawn只表示主控发送完成，不证明屏幕执行成功。 */
typedef struct {
    uint32_t baud;
    uint32_t connection_confirmed;
    uint32_t commands_sent;
    uint32_t tx_failures;
    uint32_t tx_status;
    uint32_t task_valid;
    uint32_t task_drawn;
} DispDiagnostics;

extern volatile DispDiagnostics g_disp;

/* 返程前调用一次，立即返回。重复调用不会重新清屏。 */
void disp_complete_start(void);
int disp_complete_layout_valid(void); // 供独立测试检查笔画尺寸，不在中断中运行

/* SysTick 和 USART6 的 HAL 错误回调入口。 */
void disp_complete_tick(void);
void disp_complete_uart_error(uint32_t error);

typedef enum {
    DISP_COMPLETE_IDLE,    // 还未启动
    DISP_COMPLETE_WAIT,    // 等待下一帧
    DISP_COMPLETE_TX,      // 当前帧发送中
    DISP_COMPLETE_SENT,    // 最后一帧已发出，未验证屏幕是否执行
    DISP_COMPLETE_FAILED   // 终止本次显示，运动照常执行
} DispCompleteState;

typedef struct {
    DispCompleteState state;
    uint32_t commands_sent; // 只计完成发送的 fill，含清屏和分隔线
    uint32_t tx_failures;
    uint32_t last_status;   // HAL_StatusTypeDef
    uint32_t uart_error;    // HAL_UART_ERROR_* 位掩码
    uint32_t started_ms;
    uint32_t finished_ms;
} DispCompleteDiagnostics;

extern volatile DispCompleteDiagnostics g_disp_complete;

#endif
