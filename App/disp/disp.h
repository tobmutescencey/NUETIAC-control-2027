#ifndef DISP_H
#define DISP_H

#include <stdint.h>

/* TJC 480x272串口屏：USART6，PC6(TX)/PC7(RX)，8N1。
 * 启动时轮询connect回传探测波特率，无回传时回退9600；不启用串口6中断。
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

#endif
