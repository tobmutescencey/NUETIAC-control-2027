/* 色环区对中/放置测试。
 * cmake --preset Test
 * cmake --build build/Test --target nailong_ring_place_test
 * cmake --build build/Test --target flash_ring_place_test
 */
#include "LED.h"
#include "PWM.h"
#include "Serial.h"
#include "board.h"
#include "board_hal.h"
#include "delay.h"
#include "gpio.h"
#include "switch_io.h"
#include "tim.h"
#include "usart.h"

void align_ring2_to_drop(void);
void place_ring(uint8_t ring_no);
void pick_ring(uint8_t ring_no);
void adjust_return(void); /* app.c：反向补回微调累计位移 */

volatile uint32_t g_arm_step;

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

/* 开关上拉：1=松开，0=按下。先等松手，再等按下，避免连跑两次。 */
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

/* 摆臂回色环识别/对中位（app.c 里进色环区前那一句）。相机装在爪子上，不摆这个姿态
   看不到环；摆完等一会儿让车稳，别在对中前一刻才摆（重心一晃就量不准）。 */
static void do_pose(uint8_t arg) {
    (void)arg;
    move_all1(-120.0f, 1000, 200, 0, 1000, 200, 200, 13);
    gripper_open();
    delay_ms1(800);
}

/* 只对中：固定发 0x52 问 2 号环，反复挪车直到对到标定投放点。 */
static void do_align(uint8_t arg) {
    (void)arg;
    align_ring2_to_drop();
}

/* place_ring 只会在末尾松爪，夹紧那步在 app.c 流程里是单独一句 gripper_close()，
   这里拆成一个按键，放之前手动把物块塞进爪里再按。 */
static void do_close(uint8_t arg) {
    (void)arg;
    gripper_close();
}

/* 放/拿全干完，把 do_align 那步微调挪的位移反向走回去，车回到起始点 */
static void do_return(uint8_t arg) {
    (void)arg;
    adjust_return();
}

typedef struct {
    void (*fn)(uint8_t);
    uint8_t arg;
} ArmAction;

static const ArmAction ACTIONS[] = {
    {  do_align,    0},
    //{  do_close,    0},
    {place_ring, 0x01},
    //{  do_close,    0},
    {place_ring, 0x02},
    //{  do_close,    0},
    {place_ring, 0x03},
    { pick_ring, 0x01},
    { pick_ring, 0x02},
    { pick_ring, 0x03},
    { do_return,    0},
    {   do_pose,    0},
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
    Serial_Init(); /* UART1 收视觉回帧：FF + 9 字节 + FE */

    gripper_open();
    turntable_set_angle(77.4f, 300);
    block_platform_set_angle(28.0f, 300);
    do_pose(0);    // 上电就把臂摆到色环识别位并等稳，同 app.c 进色环区前的做法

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
