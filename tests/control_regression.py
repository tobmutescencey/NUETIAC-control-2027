"""Run the actual UART/IMU/PID/motion C sources against a small host HAL model.

Requires Python 3 and a native GCC (not arm-none-eabi-gcc):
    python tests/control_regression.py
No hardware is accessed. Sources are copied unchanged into a temporary directory.
"""

from pathlib import Path
import shutil
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[1]

HAL_MODEL = r"""
#ifndef TEST_HAL_H
#define TEST_HAL_H
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#define ABS(x) ((x) > 0 ? (x) : -(x))
#define HAL_OK 0
#define HAL_BUSY 1
#define HAL_UART_STATE_READY 0
#define HAL_UART_STATE_BUSY_RX 1
#define RESET 0
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef struct { uint32_t DR; } USART_TypeDef;
extern USART_TypeDef test_uart1, test_uart2;
#define USART1 (&test_uart1)
#define USART2 (&test_uart2)
typedef struct {
    USART_TypeDef *Instance;
    struct { uint32_t BaudRate, WordLength, StopBits, Parity, Mode,
             HwFlowCtl, OverSampling; } Init;
    int RxState, receiving;
    uint8_t *buffer;
} UART_HandleTypeDef;
typedef struct {
    void *Instance;
    struct { uint32_t Prescaler, CounterMode, Period, ClockDivision,
             RepetitionCounter, AutoReloadPreload; } Init;
    int enabled;
    uint32_t counter, flags;
} TIM_HandleTypeDef;
typedef struct { int Pin, Mode, Speed, Pull, Alternate; } GPIO_InitTypeDef;
#define TIM4 ((void *)4)
#define TIM4_IRQn 4
#define USART2_IRQn 2
#define UART_WORDLENGTH_8B 0
#define UART_STOPBITS_1 0
#define UART_PARITY_NONE 0
#define UART_MODE_TX_RX 0
#define UART_HWCONTROL_NONE 0
#define UART_OVERSAMPLING_16 0
#define UART_FLAG_TXE 1
#define UART_FLAG_TC 2
#define GPIO_PIN_5 5
#define GPIO_PIN_6 6
#define GPIO_PIN_9 9
#define GPIO_PIN_10 10
#define GPIO_MODE_AF_PP 0
#define GPIO_SPEED_FREQ_HIGH 0
#define GPIO_PULLUP 0
#define GPIO_NOPULL 0
#define GPIO_AF7_USART1 0
#define GPIO_AF7_USART2 0
#define GPIOA 0
#define GPIOD 0
#define NVIC_PRIORITYGROUP_2 0
#define TIM_COUNTERMODE_UP 0
#define TIM_CLOCKDIVISION_DIV1 0
#define TIM_AUTORELOAD_PRELOAD_DISABLE 0
#define TIM_FLAG_UPDATE 1
#define TIM_IT_UPDATE 1
#define __HAL_RCC_USART1_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOA_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOD_CLK_ENABLE() ((void)0)
#define __HAL_RCC_USART2_CLK_ENABLE() ((void)0)
#define __HAL_RCC_TIM4_CLK_ENABLE() ((void)0)
#define HAL_GPIO_Init(port, gpio) ((void)(gpio))
#define HAL_NVIC_SetPriorityGrouping(g) ((void)0)
#define HAL_NVIC_SetPriority(irq, a, b) ((void)0)
#define HAL_NVIC_EnableIRQ(irq) ((void)0)
#define HAL_NVIC_ClearPendingIRQ(irq) ((void)0)
#define __HAL_UART_GET_FLAG(h, f) 1
#define __HAL_UART_CLEAR_OREFLAG(h) ((void)0)
#define WRITE_REG(reg, val) ((reg) = (val))
#define __HAL_TIM_ENABLE_IT(h, f) ((void)0)
#define __HAL_TIM_CLEAR_FLAG(h, f) ((h)->flags = 0)
#define __HAL_TIM_SET_COUNTER(h, value) ((h)->counter = (value))
#define __HAL_TIM_DISABLE(h) ((h)->enabled = 0)
#define __HAL_TIM_ENABLE(h) test_timer_enable(h)
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t value);
uint32_t HAL_GetTick(void);
int HAL_UART_Init(UART_HandleTypeDef *h);
int HAL_UART_AbortReceive(UART_HandleTypeDef *h);
int HAL_UART_Receive_IT(UART_HandleTypeDef *h, uint8_t *buffer, uint16_t n);
void HAL_UART_IRQHandler(UART_HandleTypeDef *h);
int HAL_TIM_Base_Init(TIM_HandleTypeDef *h);
void test_timer_enable(TIM_HandleTypeDef *h);
void Error_Handler(void);
void Timer_Init(void);
void delay_ms(uint16_t ms);
void delay_ms1(uint32_t ms);
void LED_Toggle2(void);
void Emm_V5_Vel_Control(uint8_t addr, uint8_t dir, uint16_t vel,
                        uint8_t acc, bool sync);
void Emm_V5_Pos_Control(uint8_t addr, uint8_t dir, uint16_t vel,
                        uint8_t acc, uint32_t pulses, bool absolute, bool sync);
void Emm_V5_Synchronous_motion(uint8_t addr);
#endif
"""

HARNESS = r"""
#include "board_hal.h"
#include "uart_hal.h"
#include "imu.h"
#include "pid.h"
#include "nailong_move.h"
#include "wit_c_sdk.h"
#include <assert.h>
#include <math.h>
#include <setjmp.h>
#include <stdio.h>

USART_TypeDef test_uart1, test_uart2;
UART_HandleTypeDef huart1, huart2;
TIM_HandleTypeDef htim4;
static uint32_t tick, primask;
static int velocity_commands, position_commands, sync_commands;
static int last_speed[7], first_turn_speed, timer_starts;
static bool feed_sensor = true, expect_fault;
static jmp_buf fault_exit;
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *h);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *h);
void PID_PeriodElapsed(void);
uint8_t Serial_GetRxFlag(void);
extern uint8_t Serial_RxPacket[9];

uint32_t __get_PRIMASK(void) { return primask; }
void __disable_irq(void) { primask = 1; }
void __set_PRIMASK(uint32_t value) { primask = value; }
uint32_t HAL_GetTick(void) { return tick; }
int HAL_UART_Init(UART_HandleTypeDef *h) { h->RxState = 0; return HAL_OK; }
int HAL_UART_AbortReceive(UART_HandleTypeDef *h) {
    h->RxState = 0; h->receiving = 0; return HAL_OK;
}
int HAL_UART_Receive_IT(UART_HandleTypeDef *h, uint8_t *buffer, uint16_t n) {
    assert(n == 1);
    if (h->RxState != HAL_UART_STATE_READY) return HAL_BUSY;
    h->RxState = HAL_UART_STATE_BUSY_RX;
    h->receiving = 1;
    h->buffer = buffer;
    return HAL_OK;
}
void HAL_UART_IRQHandler(UART_HandleTypeDef *h) { (void)h; }
int HAL_TIM_Base_Init(TIM_HandleTypeDef *h) { (void)h; return HAL_OK; }
void Timer_Init(void) {}
void Error_Handler(void) { assert(!"unexpected Error_Handler"); abort(); }
void LED_Toggle2(void) {
    assert(expect_fault);
    longjmp(fault_exit, 1);
}

static void rx_byte(UART_HandleTypeDef *h, uint8_t byte) {
    /* HAL ends a one-byte transfer BEFORE invoking the user callback. */
    assert(h->receiving && h->RxState == HAL_UART_STATE_BUSY_RX);
    *h->buffer = byte;
    h->receiving = 0;
    h->RxState = HAL_UART_STATE_READY;
    HAL_UART_RxCpltCallback(h);
    assert(h->receiving && h->RxState == HAL_UART_STATE_BUSY_RX);
}
static void frame(uint8_t type, int16_t yaw, bool valid) {
    uint8_t p[11] = {0x55, type, 0, 0, 0, 0,
                    (uint8_t)yaw, (uint8_t)((uint16_t)yaw >> 8), 0, 0, 0};
    for (int i = 0; i < 10; i++) p[10] += p[i];
    if (!valid) p[10] ^= 1;
    for (int i = 0; i < 11; i++) rx_byte(&huart2, p[i]);
}
void delay_ms(uint16_t ms) {
    tick += ms;
    /* Simulated sensor is attached at 115200 during baud detection. */
    if (feed_sensor && huart2.Init.BaudRate == 115200) frame(WIT_ANGLE, 0, true);
}
void delay_ms1(uint32_t ms) { tick += ms; }
void test_timer_enable(TIM_HandleTypeDef *h) {
    assert(h->counter == 0 && h->flags == 0);
    h->enabled = 1;
    timer_starts++;
    for (int i = 0; h->enabled && i < 100; i++) {
        tick += 50;
        if (feed_sensor) frame(WIT_ANGLE, 0, true);
        PID_PeriodElapsed();
    }
    assert(!h->enabled);
}
void Emm_V5_Vel_Control(uint8_t addr, uint8_t dir, uint16_t vel,
                        uint8_t acc, bool sync) {
    (void)dir; (void)acc; (void)sync;
    if (velocity_commands == 0) first_turn_speed = vel;
    velocity_commands++;
    last_speed[addr] = vel;
}
void Emm_V5_Pos_Control(uint8_t addr, uint8_t dir, uint16_t vel,
                        uint8_t acc, uint32_t pulses, bool absolute, bool sync) {
    (void)addr; (void)dir; (void)vel; (void)acc;
    (void)pulses; (void)absolute; (void)sync;
    position_commands++;
}
void Emm_V5_Synchronous_motion(uint8_t addr) { (void)addr; sync_commands++; }
static void assert_stopped(void) {
    assert(!htim4.enabled);
    for (int i = 1; i <= 4; i++) assert(last_speed[i] == 0);
}

int main(void) {
    assert(!imu_yaw_is_fresh(250));
    imu_init();
    assert(huart2.Init.BaudRate == 115200 && imu_angle_count > 0);
    uint32_t n = imu_angle_count;
    frame(WIT_ANGLE, 16384, true);
    imu_scan(fAcc, fGyro, fAngle);
    assert(imu_angle_count == n + 1 && fabsf(fAngle[2] - 90) < 0.01f);
    frame(WIT_ANGLE, 16384, true);
    assert(imu_angle_count == n + 2); /* same yaw is still a new frame */
    tick += 251;
    assert(!imu_yaw_is_fresh(250));
    frame(WIT_ACC, 0, true);
    frame(WIT_ANGLE, 0, false);
    assert(imu_angle_count == n + 2 && !imu_yaw_is_fresh(250));
    frame(WIT_ANGLE, 0, true); /* parser recovers after bad checksum */
    assert(imu_yaw_is_fresh(250));
    huart2.RxState = HAL_UART_STATE_READY;
    huart2.receiving = 0;
    HAL_UART_ErrorCallback(&huart2); /* HAL aborts reception on ORE */
    frame(WIT_ANGLE, -16384, true);
    imu_scan(fAcc, fGyro, fAngle);
    assert(fabsf(fAngle[2] + 90) < 0.01f);
    puts("PASS continuous UART2 reception, checksum, ORE recovery, yaw freshness");

    tick = UINT32_MAX - 100;
    frame(WIT_ANGLE, 0, true);
    tick = 100;
    assert(imu_yaw_is_fresh(250));
    tick = 151;
    assert(!imu_yaw_is_fresh(250));
    primask = 1;
    imu_scan(fAcc, fGyro, fAngle);
    (void)imu_yaw_is_fresh(250);
    assert(primask == 1);
    primask = 0;
    puts("PASS tick wraparound and interrupt-mask preservation");

    UART_HAL_Configure(&huart1, USART1, 9600);
    UART_HAL_ReceiveStart(&huart1);
    for (int pass = 0; pass < 2; pass++) {
        rx_byte(&huart1, 0xff);
        for (int i = 0; i < 9; i++) rx_byte(&huart1, '1' + i);
        rx_byte(&huart1, 0xfe);
        assert(Serial_GetRxFlag() && Serial_RxPacket[8] == '9');
    }
    puts("PASS repeated vision UART1 packets");

    PID p = {.kp = 1, .kd = 2, .maxIntegral = 7, .maxOutput = 230};
    PID_Calc(&p, 180, -179);
    assert(fabsf(p.error + 1) < 0.01f);
    p.kp = 0; p.error = 179;
    PID_Calc(&p, 0, 179);
    assert(fabsf(p.output - 4) < 0.01f); /* D must not see a 358-degree jump */
    PIDInit();
    motor_move_enable = 1;
    frame(WIT_ANGLE, 0, true);
    mypid.integral = 7; mypid.error = -170;
    velocity_commands = 0;
    htim4.flags = 1; htim4.counter = 4999;
    assert(PID_move(0, 0, 0, 100, 90, 0) == 1);
    assert(first_turn_speed == 180 && mypid.integral == 0);
    assert_stopped();
    assert(huart2.receiving); /* reception continues between movements */
    velocity_commands = 0;
    frame(WIT_ANGLE, 0, true);
    assert(PID_move(-30, 0, 0, 100, 0, 1) == 1);
    assert(first_turn_speed == 30 && mypid.maxOutput == 30);
    assert_stopped();
    puts("PASS angle wrap, segment state reset, timer startup, normal completion");

    int starts_before_fault = timer_starts;
    imu_angle_count = 0;
    expect_fault = true;
    if (setjmp(fault_exit) == 0) {
        PID_move(0, 0, 0, 1000, 90, 0);
        assert(!"missing yaw must latch and prevent route continuation");
    }
    assert(pid_imu_fault && !motor_move_enable);
    assert(timer_starts == starts_before_fault);
    assert_stopped();
    pid_imu_fault = 0; motor_move_enable = 1; feed_sensor = false;
    frame(WIT_ANGLE, 0, true);
    if (setjmp(fault_exit) == 0) {
        PID_move(0, 0, 0, 1000, 90, 0);
        assert(!"yaw timeout must latch and prevent route continuation");
    }
    assert(pid_imu_fault && !motor_move_enable);
    assert_stopped();
    puts("PASS missing yaw and runtime timeout stop all wheels and latch the route");

    position_commands = 0; sync_commands = 0;
    car_move_distance(0, 0, 70, 50);
    PID_car_move_distance(0, 0, 0, 50);
    assert(position_commands == 0 && sync_commands == 0);
    car_move_distance(10, 0, 70, 50);
    assert(position_commands == 4 && sync_commands == 1);
    puts("PASS zero-distance no-op and single-axis position movement");
    return 0;
}
"""


def main():
    compiler = shutil.which("gcc")
    if not compiler:
        raise SystemExit("Native GCC is required; add gcc to PATH.")
    sources = [
        "App/Serial.c", "App/imu/imu.c", "App/imu/wit_c_sdk.c",
        "App/Hardware/pid.c", "App/can_ZDT/nailong_move.c",
    ]
    headers = [
        "App/uart_hal.h", "App/timer_hal.h", "App/imu/imu.h",
        "App/imu/wit_c_sdk.h", "App/imu/REG.h", "App/Hardware/pid.h",
        "App/can_ZDT/nailong_move.h",
    ]
    with tempfile.TemporaryDirectory(prefix="nailong-control-") as tmp:
        folder = Path(tmp)
        for path in sources + headers:
            shutil.copyfile(ROOT / path, folder / Path(path).name)
        (folder / "board_hal.h").write_text(HAL_MODEL, encoding="utf-8")
        for name in ("LED.h", "PWM.h", "delay.h", "switch_io.h", "sys.h",
                     "timer.h", "Emm_V5.h"):
            (folder / name).write_text('#include "board_hal.h"\n', encoding="utf-8")
        (folder / "harness.c").write_text(HARNESS, encoding="utf-8")
        executable = folder / "control_regression.exe"
        subprocess.run(
            [compiler, "-std=c11", "-O2", "-I", str(folder),
             *[str(folder / Path(p).name) for p in sources],
             str(folder / "harness.c"), "-lm", "-o", str(executable)],
            check=True,
        )
        subprocess.run([str(executable)], check=True)


if __name__ == "__main__":
    main()
