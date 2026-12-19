/* 码垛微调测试：暂存区下层物块对到标定像素 → 夹块 → 按 1/2/3 号环码垛。
 *
 * 第一轮物块压在环上，环内数字被盖住，0x51~0x53 认不出环号；
 * 这里改用 0x41+颜色 找第一轮放在 2 号环位的那块（和当前要叠的颜色一致），
 * 把它对到第一轮环对中时的投放像素，车位就和第一轮对齐环2后一样，
 * 后面 stack_block 的臂姿不用改。
 *
 * cmake --preset Test
 * cmake --build build/Test --target nailong_stack_block_test
 * cmake --build build/Test --target flash_stack_block_test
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

/* 第一轮放在 2 号环位上的物块颜色（任务码口径：1红 2黄 3蓝 4绿 5黑 6浅蓝） */
#define STACK_REF_COLOR 3

/* 投放像素（640×480 NUETIAC 视图坐标）= 第一轮 RING_CENTER (632,476)@1280×960 / 2 */
#define STACK_TGT_X 316.0f
#define STACK_TGT_Y 238.0f

#define STACK_PX_TO_MM    1.1806f
#define STACK_ALIGN_TOL   12.0f /* 12px ≈ 14mm */
#define STACK_STEP_GAIN   0.8f
#define STACK_STEP_MAX_MM 45.0f
/* 方向/轴对调不对就改这两个（+1/-1）；轴对调就 car_move_distance 两个参换位 */
#define STACK_SIGN_X     1.0f
#define STACK_SIGN_Y     1.0f
#define STACK_MAX_ROUNDS 12

void stack_block(uint8_t task);    /* app.c */
extern float adjust_dx, adjust_dy; /* app.c：微调累计位移(mm) */
void adjust_return(void);          /* app.c：反向走回去并清零 */

volatile uint32_t g_arm_step;

typedef struct {
    uint32_t magic;
    uint32_t state;                /* 0 没看到/没停稳 1 进容差 2 挪了车 3 超轮数没对好 */
    uint32_t color;
    int32_t x10;
    int32_t y10;
    int32_t errx10;
    int32_t erry10;
} StackLog;
volatile StackLog g_stack_log;

CAN_HandleTypeDef hcan1;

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

/* 摆臂到暂存区识别位（app.c 进暂存区/色环区那套）+ 开补光灯 + 等稳 */
static void do_pose(uint8_t arg) {
    (void)arg;
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 300);
    move_all1(-120.0f, 1000, 200, 0, 1000, 200, 200, 13);
    gripper_open();
    delay_ms1(800);
}

/* 一轮：查 STACK_REF_COLOR → 误差进容差返回 1；挪了车返回 2；没看到/没停稳返回 0 */
static uint8_t align_round(void) {
    g_stack_log.color = STACK_REF_COLOR;
    int x, y;
    if (!query_color(STACK_REF_COLOR, &x, &y)) {
        g_stack_log.state = 0;
        return 0;
    }
    g_stack_log.x10 = (int32_t)x * 10;
    g_stack_log.y10 = (int32_t)y * 10;

    const float ex     = ((float)x - STACK_TGT_X) * STACK_PX_TO_MM * STACK_SIGN_X;
    const float ey     = ((float)y - STACK_TGT_Y) * STACK_PX_TO_MM * STACK_SIGN_Y;
    g_stack_log.errx10 = (int32_t)(ex * 10.0f);
    g_stack_log.erry10 = (int32_t)(ey * 10.0f);

    const float tol_mm = STACK_ALIGN_TOL * STACK_PX_TO_MM;
    if (fabsf(ex) <= tol_mm && fabsf(ey) <= tol_mm) {
        g_stack_log.state = 1;
        return 1;
    }
    const float sx = clampf(ex * STACK_STEP_GAIN, -STACK_STEP_MAX_MM, STACK_STEP_MAX_MM);
    const float sy = clampf(ey * STACK_STEP_GAIN, -STACK_STEP_MAX_MM, STACK_STEP_MAX_MM);
    car_move_distance(sx, sy, 130, 100);
    adjust_dx += sx; /* 记进 app.c 的微调累计，码完 adjust_return 补回 */
    adjust_dy += sy;
    delay_ms1(350);
    g_stack_log.state = 2;
    return 2;
}

/* 先把臂摆回识别位（上一轮 stack_block 改了臂姿），再反复对中 */
static void do_align(uint8_t arg) {
    (void)arg;
    do_pose(0);
    uint8_t s = 0;
    for (int i = 0; i < STACK_MAX_ROUNDS; ++i) {
        s = align_round();
        if (s == 1) {
            break;
        }
        if (s != 2) {
            delay_ms1(120);
        }
    }
    if (s != 1) {
        g_stack_log.state = 3;
    }
}

/* stack_block 末尾才松爪，夹紧要单独一句，键按之前把物块塞爪里 */
static void do_close(uint8_t arg) {
    (void)arg;
    gripper_close();
}

/* 三次码垛干完，把 do_align 微调挪的位移反向走回去，车回到起始点 */
static void do_return(uint8_t arg) {
    (void)arg;
    adjust_return();
}

typedef struct {
    void (*fn)(uint8_t);
    uint8_t arg;
} ArmAction;

static const ArmAction ACTIONS[] = {
    {   do_align,    0},
    //{   do_close,    0},
    {stack_block, 0x01},
    //{   do_close,    0},
    {stack_block, 0x02},
    //{   do_close,    0},
    {stack_block, 0x03},
    {  do_return,    0},
    {    do_pose,    0},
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
    Serial_Init();                   /* UART1 收视觉回帧：FF + 9 字节 + FE */
    Timer_Init();                    /* 补光灯 TIM3 CH1，不初始化 imu */

    g_stack_log.magic = 0x5354414BU; /* "STAK" */
    gripper_open();
    turntable_set_angle(77.4f, 300);
    block_platform_set_angle(28.0f, 300);
    do_pose(0);                      /* 上电先摆到暂存区识别位并等稳 */

    for (int i = 0; i < 3; ++i) {
        LED_Toggle();
        delay_ms1(150);
    }

    const int n = (int)(sizeof(ACTIONS) / sizeof(ACTIONS[0]));
    for (;;) {
        for (int i = 0; i < n; ++i) {
            g_arm_step = (uint32_t)(i + 1);
            wait_for_switch();
            ACTIONS[i].fn(ACTIONS[i].arg);
            delay_ms1(500);
            blink_done();
        }
        g_arm_step = 0;
    }
}
