/*测试。
 * cmake --preset Test
 *       cmake --build build/Test --target nailong_move_test
 * cmake --build build/Test --target flash_test
 */
#include "Emm_V5.h"
#include "LED.h"
#include "PWM.h"
#include "board.h"
#include "board_hal.h"
#include "delay.h"
#include "gpio.h"
#include "imu.h"
#include "pid.h"
#include "switch_io.h"
#include "tim.h"
#include "usart.h"
#include "wit_c_sdk.h"
#include <math.h>

/* 1 rpm 折合车体多少 mm/s。轮径 97mm（由 10.5 脉冲/mm 反推 305mm 周长）→ 305/60。
 * 打滑会让实际距离偏小。。。 */
#define MM_PER_RPM_S 5.08f      // 估计的，懒得去测量了，还得测圈数。。。
#define MOVE_RPM     100        /* 平移转速(rpm) */

volatile uint32_t g_test_step;  /* 1～N，第几段；0 = 一轮跑完 */
volatile uint32_t g_test_state; /* 0=等按键 1=跑动中 2=跑完 */

CAN_HandleTypeDef hcan1;
/* 配始终*/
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

void imu_PeriodElapsed(void) { imu_scan(fAcc, fGyro, fAngle); }

/* IMU 出厂默认10Hz 提到100Hz */
static void imu_set_rate(void) {
    WitWriteReg(KEY, KEY_UNLOCK);
    delay_ms1(10);
    WitWriteReg(RRATE, RRATE_100HZ);
    delay_ms1(50);
}

/* 把角度归到 [-180, 180) */
static float wrap180(float a) {
    while (a >= 180.0f) {
        a -= 360.0f;
    }
    while (a < -180.0f) {
        a += 360.0f;
    }
    return a;
}

/* 位置模式自转：发脉冲，驱动器自己闭环走完。
 * pulses_per_deg 自适应：每次按脉冲数 / 实际转过的角度修正。
 * （初值实测的，我也不知道原理）跑了四次收敛到 35.45 */
static float pulses_per_deg = 35.45f;

/* 等车真正停住（先确认动过，再要求连续 3 次采样角度变化 < 0.02°） */
static void wait_still(uint32_t timeout_ms) {
    const uint32_t t0 = HAL_GetTick();
    uint8_t moved     = 0;
    int stable        = 0;
    float prev;
    imu_scan(fAcc, fGyro, fAngle);
    prev = fAngle[2];

    while (HAL_GetTick() - t0 < timeout_ms) {
        delay_ms1(20);
        imu_scan(fAcc, fGyro, fAngle);
        const float d = wrap180(fAngle[2] - prev);
        prev          = fAngle[2];

        if (d > 0.1f || d < -0.1f) {
            moved  = 1; /* 还在转 */
            stable = 0;
        } else if (moved) {
            if (++stable >= 3) {
                return;
            }
        }
        /* 一直没动（给了脉冲但车没走）就靠超时退出 */
    }
}

/* 四轮同向位置指令。w>0 时 car_move 给四个电机发的 dir 都是 1，（抄的）。 */
static void turn_pulses(uint32_t clk, uint8_t dir, uint16_t vel, uint8_t acc) {
    Emm_V5_Pos_Control(1, dir, vel, acc, clk, false, true);
    delay_ms1(1);
    Emm_V5_Pos_Control(2, dir, vel, acc, clk, false, true);
    delay_ms1(1);
    Emm_V5_Pos_Control(3, dir, vel, acc, clk, false, true);
    delay_ms1(1);
    Emm_V5_Pos_Control(4, dir, vel, acc, clk, false, true);
    delay_ms1(1);
    Emm_V5_Synchronous_motion(0x00);
}

/**
 * @brief    车体自转 angle_deg 度（相对当前朝向，正 = w>0 方向）
 * @param    angle_deg ：要转的角度，可正可负
 * @retval   最终误差（度）；IMU 一个帧都没收到时返回 999.0f
 */
float car_spin(float angle_deg) {
    /* IMU 没出帧就直接失败，免得白跑三轮 */
    {
        const uint32_t c = imu_angle_count;
        delay_ms1(30);
        if (imu_angle_count == c) {
            return 999.0f;
        }
    }

    imu_scan(fAcc, fGyro, fAngle);
    const float target = wrap180(fAngle[2] + angle_deg);
    float prev         = 1e9f;

    for (int k = 0; k < 3; ++k) {
        const float e  = wrap180(target - fAngle[2]);
        const float ae = (e < 0.0f) ? -e : e;
        if (ae < 0.347f) { /* 到位容差：这台车机械分辨率约 0.2°，再补只会白跑一轮 */
            break;
        }
        if (ae >= prev - 0.05f) {
            break;
        }
        prev = ae;

        uint32_t clk = (uint32_t)(ae * pulses_per_deg + 0.5f);
        if (clk < 1u) {
            clk = 1u;
        }
        if (clk > 40000u) {
            clk = 40000u;
        }
        /* 大行程跑快（90° 约 0.3s），末端脉冲低速，避免过头。。。 */
        const uint16_t vel = (clk > 400u) ? 200u : 60u;

        const float before = fAngle[2];
        turn_pulses(clk, (e > 0.0f) ? 1u : 0u, vel, 180);
        wait_still(2500u);
        imu_scan(fAcc, fGyro, fAngle);

        float moved = wrap180(fAngle[2] - before);
        if (moved < 0.0f) {
            moved = -moved;
        }
        /* 按实测比例修正每度多少脉冲，下一次更准 */
        if (moved > 0.10f && clk >= 5u) {
            const float k_new = (float)clk / moved;
            if (k_new > 5.0f && k_new < 120.0f) {
                pulses_per_deg = 0.7f * pulses_per_deg + 0.3f * k_new;
            }
        }
    }
    return wrap180(target - fAngle[2]);
}

/**
 * @brief    平移（两轴矢量），走的时候保持当前航向
 * @param    dx_mm ：横向位移(mm)，正 = v_x 正方向（对角反向，侧移）
 * @param    dy_mm ：前后位移(mm)，正 = v_y 正方向（四轮同向）
 * @retval   走完后相对起点航向的偏差（度）
 *
 * 速度按矢量长度归一，所以斜着走 (300,300) 的用时和直走 424mm 一样。
 * 距离靠 MM_PER_RPM_S 换算，没有反馈；PID_move 跑满时间就停。
 */
float car_move_xy(float dx_mm, float dy_mm) {
    imu_scan(fAcc, fGyro, fAngle);
    const float heading = fAngle[2];

    const float adx  = (dx_mm < 0.0f) ? -dx_mm : dx_mm;
    const float ady  = (dy_mm < 0.0f) ? -dy_mm : dy_mm;
    const float dist = sqrtf(adx * adx + ady * ady);
    if (dist < 1.0f) {
        return 0.0f;
    }

    uint32_t ms = (uint32_t)(dist / (MOVE_RPM * MM_PER_RPM_S) * 1000.0f);
    if (ms < 100u) {
        ms = 100u;
    }

    const int vx = (int)(MOVE_RPM * dx_mm / dist);
    const int vy = (int)(MOVE_RPM * dy_mm / dist);

    /* 1 = 平移那套整定（maxOutput=30，w 修正弱，长距离别指望它拉航向） */
    PID_move(vx, vy, 0, ms, heading, 1);

    imu_scan(fAcc, fGyro, fAngle);
    return wrap180(fAngle[2] - heading);
}

/**
 * @brief    按距离单轴移动
 * @param    dist_mm ：行程(mm)，正数 = axis 正方向
 * @param    axis    ：0 = 横向(v_x，侧移)，1 = 前后(v_y)
 * @retval   走完后相对起点航向的偏差（度）
 */
float car_move_mm(float dist_mm, int axis) {
    return (axis == 0) ? car_move_xy(dist_mm, 0.0f) : car_move_xy(0.0f, dist_mm);
}

typedef struct {
    float dx_mm;    /* 车体横向(mm)，正 = v_x 正方向 */
    float dy_mm;    /* 车体前后(mm)，正 = v_y 正方向 */
    float turn_deg; /* 走完转多少度，正 = w>0 方向 */
    const char* note;
} RouteStep;

/* 跑一段：先平移、停 300ms，再转向 */
void route_step(const RouteStep* s) {
    if (s->dx_mm != 0.0f || s->dy_mm != 0.0f) {
        car_move_xy(s->dx_mm, s->dy_mm);
        delay_ms1(300);
    }
    if (s->turn_deg != 0.0f) {
        car_spin(s->turn_deg);
    }
}

/* 跑整条路线 */
void route_run(const RouteStep* steps, int count) {
    for (int i = 0; i < count; ++i) {
        route_step(&steps[i]);
        delay_ms1(200);
    }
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

int main(void) {
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_TIM2_Init();
    MX_TIM3_Init();
    MX_TIM4_Init();
    MX_TIM5_Init();
    MX_TIM6_Init();
    MX_USART1_UART_Init();
    MX_USART2_UART_Init();
    MX_USART6_UART_Init();

    delay_init(168);
    board_init();   /* CAN1：Emm_V5 例程那套配置，自动重发使能 */
    LED_Init();
    PWM_Init();     /* TIM2 三路舵机上电保持：夹爪 520 / 平台 648 / 云台 838(60.84°) */
    Timer6_Init();  /* delay_ms1 用的 TIM6 */
    Switch_Init();  /* PC9 开关 */
    imu_init();     /* USART2 + TIM3 补光灯；IMU 不在车上时会白扫约 2s */
    imu_set_rate(); /* 10Hz -> 100Hz */
    PIDInit();      /* TIM4 50ms 控制中断，PID_move 要用这套 */
    motor_move_enable = 1;

    /* 上电三闪 = 就绪。舵机/臂不初始化，转的时候臂是断电状态。 */
    for (int i = 0; i < 3; ++i) {
        LED_Toggle();
        delay_ms1(150);
    }

    /* 路线：只用转向 + 前进(dy)，尽量不侧移。
     * 坐标系：原点左下、x 向右、y 向上，场地 2400×2400。
     * 起点：启停区2 中心 (2250,150)，车头朝 -y（底边），摄像头朝 +x（右）。
     * 方向约定：dy+ = 车头前 */

    static const RouteStep ROUTE[] = {
        //"启停区2障碍物1（车头朝上）"
        {0.0f,   800.0f,   0.0f, " 扫二维码(板 y600+,比车高450)"},
        {0.0f,   100.0f,   0.0f,   "扫完二维码前移100mm到路中心"},
        {0.0f,     0.0f,  90.0f,            "逆时针90度向路中心"},
        {0.0f,   900.0f,   0.0f,                    "走到路中心"},
        {0.0f,     0.0f, -90.0f,          "顺时针90度向圆盘进发"},
        {0.0f,   900.0f,   0.0f,                      "走到圆盘"},
        {0.0f,     0.0f,  90.0f,    "逆时针90度横向准备夹取物块"},
        {0.0f,     0.0f,  90.0f,          "逆时针90度向粗加工区"},
        {0.0f,  1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                  "粗加工区干活"},
        {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,        "到达暂存区，完成第一轮"},
        {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,                      "到达圆盘"},
        {0.0f,     0.0f,  90.0f,          "逆时针90度向粗加工区"},
        {0.0f,  1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                  "粗加工区干活"},
        {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,        "到达暂存区，完成第二轮"},
        {0.0f,   900.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                              ""},
        {0.0f,  1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                   "回到启停区2"},

        //"启停区1障碍物1(车头朝下)"
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,   900.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                              ""},
        {0.0f,   900.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                              ""},
        {0.0f,   900.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                              ""},
        {0.0f,  -100.0f,   0.0f,         "倒退100到二维码中心扫"},
        {0.0f,   100.0f,   0.0f,                  "到右侧路中心"},
        {0.0f,     0.0f,  90.0f,            "逆时针90度向路中心"},
        {0.0f,   900.0f,   0.0f,                    "走到路中心"},
        {0.0f,     0.0f, -90.0f,          "顺时针90度向圆盘进发"},
        {0.0f,   900.0f,   0.0f,                      "走到圆盘"},
        {0.0f,     0.0f,  90.0f,    "逆时针90度横向准备夹取物块"},
        {0.0f,     0.0f,  90.0f,          "逆时针90度向粗加工区"},
        {0.0f,  1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                  "粗加工区干活"},
        {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,        "到达暂存区，完成第一轮"},
        {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,                      "到达圆盘"},
        {0.0f,     0.0f,  90.0f,          "逆时针90度向粗加工区"},
        {0.0f,  1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                  "粗加工区干活"},
        {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,        "到达暂存区，完成第二轮"},
        {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f, -1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                   "回到启停区1"},

        //"启停区2障碍物2（车头朝上）",
        {0.0f,   800.0f,   0.0f,                     " 扫二维码"},
        {0.0f,  1000.0f,   0.0f,  "扫完二维码前移1000mm到右上角"},
        {0.0f,     0.0f,  90.0f,              "逆时针90度向圆盘"},
        {0.0f,   900.0f,   0.0f,                      "走到圆盘"},
        {0.0f,   900.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                              ""},
        {0.0f,  1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                              ""},
        {0.0f,   900.0f,   0.0f,                    "到达粗加工"},
        {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,          "到达暂存区完成第一轮"},
        {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,                      "走到圆盘"},
        {0.0f,   900.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                              ""},
        {0.0f,  1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                              ""},
        {0.0f,   900.0f,   0.0f,                    "到达粗加工"},
        {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,          "到达暂存区完成第二轮"},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f, -1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,                   "回到启停区2"},

        //"启停区1障碍物2(车头朝下)"
        {0.0f,  1000.0f,   0.0f,                              ""},
        {0.0f,     0.0f, 180.0f,                  "转到二维码板"},
        {0.0f,  1000.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                              ""},
        {0.0f,   900.0f,   0.0f,                              ""},
        {0.0f,   900.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                              ""},
        {0.0f,  1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                              ""},
        {0.0f,   900.0f,   0.0f,                    "到达粗加工"},
        {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,          "到达暂存区完成第一轮"},
        {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,                      "走到圆盘"},
        {0.0f,   900.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                              ""},
        {0.0f,  1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                              ""},
        {0.0f,   900.0f,   0.0f,                    "到达粗加工"},
        {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,          "到达暂存区完成第二轮"},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f, -1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,                   "回到启停区1"},

        //"启停区2障碍物3（车头朝上）",
        {0.0f,   800.0f,   0.0f,                     " 扫二维码"},
        {0.0f,  1000.0f,   0.0f,  "扫完二维码前移1000mm到右上角"},
        {0.0f,     0.0f,  90.0f,              "逆时针90度向圆盘"},
        {0.0f,   900.0f,   0.0f,                      "走到圆盘"},
        {0.0f,     0.0f,  90.0f,          "逆时针90度向粗加工区"},
        {0.0f,  1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                  "粗加工区干活"},
        {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,        "到达暂存区，完成第一轮"},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,   900.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,        "逆时针90度机械臂向圆盘"},
        {0.0f,     0.0f,  90.0f,          "逆时针90度向粗加工区"},
        {0.0f,  1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                  "粗加工区干活"},
        {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,        "到达暂存区，完成第二轮"},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f, -1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,                   "回到启停区2"},

        //"启停区1障碍物3（车头朝下）",
        {0.0f,  1000.0f,   0.0f,                              ""},
        {0.0f,     0.0f, 180.0f,                  "转到二维码板"},
        {0.0f,  1000.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                              ""},
        {0.0f,   900.0f,   0.0f,                      "到达圆盘"},
        {0.0f,     0.0f,  90.0f,          "逆时针90度向粗加工区"},
        {0.0f,  1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                  "粗加工区干活"},
        {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,        "到达暂存区，完成第一轮"},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,   900.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,        "逆时针90度机械臂向圆盘"},
        {0.0f,     0.0f,  90.0f,          "逆时针90度向粗加工区"},
        {0.0f,  1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                  "粗加工区干活"},
        {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,        "到达暂存区，完成第二轮"},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f, -1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,                   "回到启停区1"},
    };
    const int SEG_COUNT = (int)(sizeof(ROUTE) / sizeof(ROUTE[0]));

    for (;;) {
        g_test_state = 0;     /* 等按键 */
        wait_for_switch();

        for (int i = 0; i < SEG_COUNT; ++i) {
            g_test_step  = (uint32_t)(i + 1);
            g_test_state = 1; /* 跑全程中 */
            route_step(&ROUTE[i]);
            delay_ms1(600);
            blink_done();
        }
        g_test_step  = 0;
        g_test_state = 2;     /* 全程跑完，回到等按键 */
    }
}
