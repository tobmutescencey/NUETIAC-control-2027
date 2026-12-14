/* 夹取动作测试固件（独立于 test_move.c）。
 * cmake --preset Test
 * cmake --build build/Test --target nailong_pick_place_test
 * cmake --build build/Test --target flash_pick_place_test
 *
 * 臂/舵机上电前人工摆到位（和主程序一样，current_pos/current_pos1 上电恒为 0）。
 * 每按一下 PC9 开关执行下一个动作，LED0 闪两下表示做完。g_arm_step = 当前动作号。
 */
#include "LED.h"
#include "PWM.h"
#include "board.h"
#include "board_hal.h"
#include "delay.h"
#include "gpio.h"
#include "switch_io.h"
#include "tim.h"
#include "usart.h"

void place_ring(uint8_t ring_no);
void pick_ring(uint8_t ring_no);
void stack_block(uint8_t task);
void turntable_grab(uint8_t task);

volatile uint32_t g_arm_step; /* 1..N 当前动作号；0 = 未开始/一轮结束 */

CAN_HandleTypeDef hcan1;

void SystemClock_Config(void) {
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    RCC_OscInitStruct.OscillatorType      = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState            = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState        = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource       = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM            = 8;
    RCC_OscInitStruct.PLL.PLLN            = 336;
    RCC_OscInitStruct.PLL.PLLP            = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ            = 7;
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

typedef struct {
    void (*fn)(uint8_t);
    uint8_t arg;
} ArmAction;

/* turntable_grab == app.c 里的 grab_at_position（后者是 static 壳） */
static const ArmAction ACTIONS[] = {
    {turntable_grab, 0x01}, {turntable_grab, 0x02}, {turntable_grab, 0x03},
    {place_ring, 0x01},     {place_ring, 0x02},     {place_ring, 0x03},
    {pick_ring, 0x01},      {pick_ring, 0x02},      {pick_ring, 0x03},
    {stack_block, 0x01},    {stack_block, 0x02},    {stack_block, 0x03},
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
    PWM_Init();    /* TIM2 三路舵机 */
    Timer6_Init(); /* delay_ms1 */
    Switch_Init();

    /* 和 arm_home() 一样：张爪 + 圆台回初始角 */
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
            g_arm_step = (uint32_t)(i + 1);
            wait_for_switch();
            ACTIONS[i].fn(ACTIONS[i].arg);
            delay_ms1(500);
            blink_done();
        }
        g_arm_step = 0;
    }
}
