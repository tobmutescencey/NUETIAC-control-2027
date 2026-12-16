/* 圆盘抓块：识别位检测物块 + 车微调（拉到视野中心）+ 抓取。
 *
 * 按 GRAB_ORDER 里的颜色顺序抓；每只：摆臂到识别位 → 挪车把该颜色停稳的物块
 * 拉到视野中心 (320,240) → turntable_grab() 固定臂姿抓。
 *
 * cmake --preset Test
 * cmake --build build/Test --target nailong_grab_recognize_test
 * cmake --build build/Test --target flash_grab_recognize_test
 *
 */
#include "LED.h"
#include "PWM.h"
#include "Serial.h"
#include "board.h"
#include "board_hal.h"
#include "delay.h"
#include "gpio.h"
#include "pid.h"
#include "switch_io.h"
#include "tim.h"
#include "timer.h"
#include "usart.h"
#include <math.h>

/* 要抓的颜色代码（任务码口径：1红 2黄 3蓝 4绿 5黑 6浅蓝）和顺序 */
#define GRAB_COLOR_1 1
#define GRAB_COLOR_2 5
#define GRAB_COLOR_3 6
static const uint8_t GRAB_ORDER[] = {GRAB_COLOR_1, GRAB_COLOR_2, GRAB_COLOR_3};
#define GRAB_COUNT ((int)(sizeof(GRAB_ORDER) / sizeof(GRAB_ORDER[0])))

void turntable_grab(void); /* app.c */
extern float adjust_dx, adjust_dy; /* app.c：微调累计位移(mm) */
void adjust_return(void);          /* app.c：反向走回去并清零 */

CAN_HandleTypeDef hcan1;

/* 视野中心（640×480 视图坐标） */
#define VIEW_CX           320.0f
#define VIEW_CY           240.0f
#define GRAB_ALIGN_TOL_PX 12.0f /* 12px ≈ 5.5mm */

#define GRAB_PX_TO_MM    0.461f
#define GRAB_STEP_GAIN   0.8f
#define GRAB_STEP_MAX_MM 45.0f
/* 方向/轴对调不对就改这两个（+1/-1）；轴要对调就把 car_move_distance 两个参换位 */
#define ALIGN_SIGN_X 1.0f
#define ALIGN_SIGN_Y 1.0f

typedef struct {
    uint32_t magic;
    uint32_t state;
    uint32_t color;
    uint32_t idx;
    int32_t x10;
    int32_t y10;
    int32_t errx10;
    int32_t erry10;
} AlignLog;
volatile AlignLog g_align_log;
static uint8_t g_grab_idx;

void SystemClock_Config(void) {
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState       = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState   = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM       = 8;
    RCC_OscInitStruct.PLL.PLLN       = 336;
    RCC_OscInitStruct.PLL.PLLP       = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ       = 7;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType =
        RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK) {
        Error_Handler();
    }
}

void Error_Handler(void) {
    __disable_irq();
    while (1) {}
}

static void wait_for_switch(void) {
    while (switch_pressed() == 0) {
        delay_ms1(20);
    }
    while (switch_pressed() == 1) {
        delay_ms1(20);
    }
    delay_ms1(200);
}

static void blink_done(void) {
    for (int i = 0; i < 2; ++i) {
        LED_Toggle0();
        delay_ms1(80);
        LED_Toggle0();
        delay_ms1(80);
    }
}

/* 问颜色 c 的物块坐标：回帧第 9 位 '0' = 没看到/没停稳 */
static uint8_t query_color(uint8_t color, int* x, int* y) {
    Serial_GetRxFlag();
    Serial_SendByte((uint8_t)(0x40 + color));
    const uint32_t t0 = HAL_GetTick();
    while (Serial_GetRxFlag() == 0) {
        if (HAL_GetTick() - t0 > 800u) {
            return 0;
        }
    }
    if (Serial_RxPacket[8] == 0x30) {
        return 0;
    }
    *x = (Serial_RxPacket[0] - 0x30) * 1000 + (Serial_RxPacket[1] - 0x30) * 100
       + (Serial_RxPacket[2] - 0x30) * 10 + (Serial_RxPacket[3] - 0x30);
    *y = (Serial_RxPacket[4] - 0x30) * 1000 + (Serial_RxPacket[5] - 0x30) * 100
       + (Serial_RxPacket[6] - 0x30) * 10 + (Serial_RxPacket[7] - 0x30);
    return 1;
}

static float clampf(float v, float lo, float hi) {
    if (v < lo)
        return lo;
    if (v > hi)
        return hi;
    return v;
}

/* 一轮：问颜色 color → 误差进容差返回 1；挪了车返回 2；没看到/没停稳返回 0 */
static uint8_t align_round(uint8_t color) {
    g_align_log.color = color;
    g_align_log.idx   = g_grab_idx;
    int x, y;
    if (!query_color(color, &x, &y)) {
        g_align_log.state = 0;
        return 0;
    }
    g_align_log.x10 = (int32_t)x * 10;
    g_align_log.y10 = (int32_t)y * 10;

    const float ex     = ((float)x - VIEW_CX) * GRAB_PX_TO_MM * ALIGN_SIGN_X;
    const float ey     = ((float)y - VIEW_CY) * GRAB_PX_TO_MM * ALIGN_SIGN_Y;
    g_align_log.errx10 = (int32_t)(ex * 10.0f);
    g_align_log.erry10 = (int32_t)(ey * 10.0f);

    const float tol_mm = GRAB_ALIGN_TOL_PX * GRAB_PX_TO_MM;
    if (fabsf(ex) <= tol_mm && fabsf(ey) <= tol_mm) {
        g_align_log.state = 1;
        return 1;
    }
    const float sx = clampf(ex * GRAB_STEP_GAIN, -GRAB_STEP_MAX_MM, GRAB_STEP_MAX_MM);
    const float sy = clampf(ey * GRAB_STEP_GAIN, -GRAB_STEP_MAX_MM, GRAB_STEP_MAX_MM);
    car_move_distance(sx, sy, 130, 100); /* 速度/加速度同 align_ring2_to_drop */
    adjust_dx += sx;                     /* 记进 app.c 的微调累计，抓完 adjust_return 补回 */
    adjust_dy += sy;
    delay_ms1(350);
    g_align_log.state = 2;
    return 2;
}

static uint8_t cur_color(void) {
    if (g_grab_idx >= (uint8_t)GRAB_COUNT) {
        g_grab_idx = 0;
    }
    return GRAB_ORDER[g_grab_idx];
}

/* 摆臂到圆盘识别位（同 app.c arm_to_recog(200)）+ 开补光灯 */
static void do_pose(uint8_t arg) {
    (void)arg;
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 300);
    move_all(-50.0f, 1000, 200, 0, 2000, 200, 200, 13);
    move_all(60.0f, 1000, 200, 0, 2000, 200, 200, 13);
    gripper_open();
    delay_ms1(800);
}

/* 对中当前颜色：没看到就等，没进容差就挪，直到收敛 */
static void do_align(uint8_t arg) {
    (void)arg;
    const uint8_t c = cur_color();
    for (;;) {
        const uint8_t s = align_round(c);
        if (s == 1) {
            break;
        }
        if (s != 2) {
            delay_ms1(120);
        }
        g_align_log.magic = 0x414C474EU;
    }
}

/* 抓当前这只：摆臂到识别位 → 等该颜色停稳并拉中心 → 直接夹取，序号 +1 */
static void do_grab_one(uint8_t arg) {
    (void)arg;
    do_pose(0);
    do_align(0);
    g_align_log.color = cur_color();
    g_align_log.idx   = g_grab_idx;
    turntable_grab();
    adjust_return(); /* 微调累计位移反向补回，车回到抓这只之前的位置 */
    g_grab_idx = (uint8_t)((g_grab_idx + 1) % (uint8_t)GRAB_COUNT);
}

/* 从头自动跑：按 GRAB_ORDER 顺序抓完全部 */
static void do_all(uint8_t arg) {
    (void)arg;
    for (int i = 0; i < GRAB_COUNT; ++i) {
        g_grab_idx = (uint8_t)i;
        do_grab_one(0);
        delay_ms1(300);
    }
    g_grab_idx = 0;
}

typedef struct {
    void (*fn)(uint8_t);
    uint8_t arg;
} ArmAction;

static const ArmAction ACTIONS[] = {
    {    do_pose, 0},
    {do_grab_one, 0},
    {     do_all, 0},
};

int main(void) {
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_TIM2_Init();
    MX_TIM6_Init();
    MX_USART1_UART_Init();

    delay_init(168);
    board_init();
    LED_Init();
    PWM_Init();
    Timer6_Init();
    Switch_Init();
    Serial_Init();
    Timer_Init(); /* 补光灯 TIM3 CH1，不初始化 imu（AutoScanSensor 白扫 2s） */

    g_align_log.magic = 0x414C474EU;
    gripper_open();
    turntable_set_angle(77.4f, 300);
    block_platform_set_angle(28.0f, 300);

    for (int i = 0; i < 3; ++i) {
        LED_Toggle();
        delay_ms1(150);
    }

    const int n = (int)(sizeof(ACTIONS) / sizeof(ACTIONS[0]));
    for (;;) {
        for (int i = 0; i < n; ++i) {
            wait_for_switch();
            ACTIONS[i].fn(ACTIONS[i].arg);
            delay_ms1(500);
            blink_done();
        }
    }
}
