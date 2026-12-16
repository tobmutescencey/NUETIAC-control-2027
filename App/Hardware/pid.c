#include "pid.h"
#include "LED.h"
#include "board_hal.h"
#include "delay.h"
#include "imu.h"
#include "nailong_move.h"

#define pi                 3.1415926 / 180
#define PID_PERIOD_MS      50U
#define IMU_YAW_TIMEOUT_MS 250U
/* 平移软启停斜坡(ms)：起停太急调小(或 0 关)，停稳/飘不够调大 */
#define PID_RAMP_MS 600U
static uint32_t ramp_up_ms   = 0;       /* 当前平移段起/停斜坡时长，0 = 无斜坡 */
static uint32_t ramp_down_ms = 0;

float feedbackValue     = 0;            // 这里获取到被控对象的反馈值
float feedbackValue_pre = 0;
float targetValue       = 0;            // 这里获取到目标值
float fAcc[3], fGyro[3], fAngle[3];
int vx, vy, omiga;
volatile int flag;
uint32_t delay_time                = 0;
uint32_t real_time                 = 0;
volatile uint8_t motor_move_enable = 0;
uint8_t PID_control_flag           = 0;
volatile uint8_t pid_imu_fault     = 0;
uint8_t circle                     = 0;
float same_time                    = 0; // 相邻角度相同的累计次数，仅作调试，不代表丢帧

PID mypid = {0};                        // 创建一个PID结构体变量

extern TIM_HandleTypeDef htim4;

void Time_Init(void);
void Clear_Init(void);

static float wrap_angle(float angle) {
    while (angle > 180.0f)
        angle -= 360.0f;
    while (angle < -180.0f)
        angle += 360.0f;
    return angle;
}

void PID_Init(PID* pid, float p, float i, float d, float maxI, float maxOut) {
    pid->kp          = p;
    pid->ki          = i;
    pid->kd          = d;
    pid->maxIntegral = maxI;
    pid->maxOutput   = maxOut;
}

/**
 * @brief  进行一次pid计算
 *         参数为(pid结构体,目标值,反馈值)
 *
 * @param  pid
 * @param  reference: target_of_value
 * @param  feedback
 * @retval None
 */
void PID_Calc(PID* pid, float reference, float feedback) {
    // 更新数据
    pid->lastError = pid->error; // 将旧error存起来
    // 计算新误差
    pid->error = wrap_angle(reference - feedback);
    // 计算微分
    float dout = wrap_angle(pid->error - pid->lastError) * pid->kd;
    // 计算比例
    float pout = pid->error * pid->kp;
    // 计算积分
    pid->integral += pid->error * pid->ki;
    // 积分限幅
    if (pid->integral > pid->maxIntegral)
        pid->integral = pid->maxIntegral;
    else if (pid->integral < -pid->maxIntegral)
        pid->integral = -pid->maxIntegral;
    // 计算输出
    pid->output = pout + dout + pid->integral;
    // 输出限幅
    if (pid->output > pid->maxOutput)
        pid->output = pid->maxOutput;
    else if (pid->output < -pid->maxOutput)
        pid->output = -pid->maxOutput;
}

void PIDInit(void) {
    Time_Init();
    PID_Init(&mypid, 1.5, 0.001, 2, 7, 180); // 初始化PID参数
}

void PID_DIL(int v_x, int v_y, int w, uint32_t time, float target) {
    vx          = v_x;
    vy          = v_y;
    omiga       = w;
    delay_time  = time;
    real_time   = 0;
    targetValue = target;
    /* 每段重新建立控制状态，避免上一段积分和微分冲击带入下一段。 */
    imu_scan(fAcc, fGyro, fAngle);
    mypid.error     = wrap_angle(target - fAngle[2]);
    mypid.lastError = mypid.error;
    mypid.integral  = 0;
    mypid.output    = 0;
}

static void PID_Stop(void) {
    car_move(0, 0, 0);
    __HAL_TIM_DISABLE(&htim4);
    __HAL_TIM_CLEAR_FLAG(&htim4, TIM_FLAG_UPDATE);
    flag = 1;
}

static void PID_CheckImuFault(void) {
    /* app_run 的位置运动不检查 PID_move 的返回值。故障后必须留在这里，
     * 否则停车后主流程仍会下发下一段开环位置指令。 */
    while (pid_imu_fault) {
        LED_Toggle2();
        delay_ms1(100);
    }
}

static void PID_StartTimer(void) {
    if (pid_imu_fault || !imu_yaw_is_fresh(IMU_YAW_TIMEOUT_MS)) {
        pid_imu_fault     = 1;
        motor_move_enable = 0;
        PID_Stop();
        return;
    }
    __HAL_TIM_SET_COUNTER(&htim4, 0);
    __HAL_TIM_CLEAR_FLAG(&htim4, TIM_FLAG_UPDATE);
    HAL_NVIC_ClearPendingIRQ(TIM4_IRQn);
    __HAL_TIM_ENABLE(&htim4);
}

uint8_t PID_move(int v_x, int v_y, int w, uint32_t time, float target, int pid_choose) {
    __HAL_TIM_DISABLE(&htim4); // 先写完本段参数，再启动控制中断
    flag = 0;                  // 运动标志位归零
    set_accel(230);            // 设置PID move 的加速度为 230rpm
    mypid.maxOutput = 230;
    if (pid_choose == 0) {
        mypid.kp = 2;
        mypid.ki = 0.00;
        mypid.kd = 0.8;
    } else if (pid_choose == 1) {
        mypid.kp        = 3.3;
        mypid.ki        = 0.00;
        mypid.kd        = 1.8;
        mypid.maxOutput = 30;
    } else if (pid_choose == 2) {
        mypid.kp = 5;
        mypid.ki = 0.00;
        mypid.kd = 5;
    } else if (pid_choose == 3) {
        mypid.kp = 2;
        mypid.ki = 0.05;
        mypid.kd = 0.4;
    } else if (pid_choose == 4) {
        mypid.kp = 2;
        mypid.ki = 0.07;
        mypid.kd = 0.4;
    }
    /* 斜坡让头尾平均只走一半速度，把 delay_time 补 (ru+rd)/2，等效积分仍等于 time */
    uint32_t ru = PID_RAMP_MS;
    uint32_t rd = PID_RAMP_MS;
    /* 短行程：斜坡取整个名义时长（变成一整段 smoothstep 的三角速度曲线，峰速只在中间到）。
       原来按 time/2 砍（100mm 一段 ~197ms 只剩 ~100ms 斜坡，50ms 一拍第一拍就半速），
       短距离还是急。 */
    if (ru > time) {
        ru = time;
        rd = time;
    }
    ramp_up_ms   = ru;
    ramp_down_ms = rd;
    // PID_DIL(v_x, v_y, w, time, wrap_angle(target)); /* 旧：不补斜坡时间 */
    PID_DIL(v_x, v_y, w, time + (ru + rd) / 2U, wrap_angle(target));
    PID_StartTimer();
    while (flag == 0) {};
    flag = 0;
    __HAL_TIM_DISABLE(&htim4);
    /* USART2 全程持续接收，静止和位置模式期间也保持航向更新。 */
    PID_CheckImuFault();
    delay_ms1(100);
    return 1;
}

void PID_move1(int v_x, int v_y, int w, uint32_t time, int target, int pid_choose) {
    __HAL_TIM_DISABLE(&htim4);
    flag            = 0; // 运动标志位归零
    mypid.maxOutput = 230;
    if (pid_choose == 0) {
        mypid.kp = 1.5;
        mypid.ki = 0.1;
        mypid.kd = 2;
    } else {
        mypid.kp = 1.5;
        mypid.ki = 0.001;
        mypid.kd = 2.5;
    }
    ramp_up_ms   = 0;    /* PID_move1 不用斜坡 */
    ramp_down_ms = 0;
    PID_DIL(v_x, v_y, w, time, wrap_angle(target));
    PID_StartTimer();
    PID_CheckImuFault();
}

// 定时读取陀螺仪角度数据进行PID计算
void PID_PeriodElapsed(void) {
    if (real_time < delay_time && motor_move_enable) {
        if (!imu_yaw_is_fresh(IMU_YAW_TIMEOUT_MS)) {
            pid_imu_fault     = 1;
            motor_move_enable = 0;
            PID_Stop();
            return;
        }
        imu_scan(fAcc, fGyro, fAngle);
        feedbackValue = fAngle[2];
        PID_Calc(&mypid, targetValue, feedbackValue);
        if (feedbackValue == feedbackValue_pre) {
            same_time++;
        }
        feedbackValue_pre = fAngle[2];
        /* 这里只在头尾按斜坡缩放
           平移 vx/vy，w 航向修正不打折。
           斜坡用 smoothstep（u²(3-2u)），头尾斜率为 0，线性斜坡那种“一上来就有
           加速度”的顿挫没了；坡度积分仍是 1/2，补时间公式不变。*/
        float sf = 1.0f;
        if (ramp_up_ms && real_time < ramp_up_ms) {
            const float u = (float)(real_time + PID_PERIOD_MS) / (float)ramp_up_ms;
            sf            = u * u * (3.0f - 2.0f * u);
        }
        if (ramp_down_ms && (delay_time - real_time) < ramp_down_ms) {
            const float u  = (float)(delay_time - real_time) / (float)ramp_down_ms;
            const float sd = u * u * (3.0f - 2.0f * u);
            if (sd < sf)
                sf = sd;
        }
        if (sf > 1.0f)
            sf = 1.0f;
        car_move((int)((float)vx * sf), (int)((float)vy * sf), omiga + (int)mypid.output);
        flag = 0;
    } else {
        PID_Stop();
        return;
    }
    real_time += PID_PERIOD_MS;
    circle++;
    /* HAL_TIM_IRQHandler 已在进入回调前清除 UIF。 */
}

/*
        输入横纵移动的坐标，移动移动加速度和速度
        单位是mm
        一般设置加速度为70rpm，速度为50rpm
*/
void car_move_distance(float x, float y, int a_in, int speed_in) {
    delay_ms1(10); // 防止堵塞can通信
    set_speed_accel(a_in, speed_in);
    car_move_distance_y(x);
    car_move_delay(x, a_in, speed_in, 1);

    delay_ms1(10); // 防止堵塞can通信
    set_speed_accel(a_in, speed_in);
    car_move_distance_x(y);
    car_move_delay(y, a_in, speed_in, 0);
}

void Time_Init(void) {
    __HAL_RCC_TIM4_CLK_ENABLE();
    htim4.Instance               = TIM4;
    htim4.Init.Prescaler         = 840 - 1;
    htim4.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim4.Init.Period            = 10000 / 2 - 1;
    htim4.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim4.Init.RepetitionCounter = 0;
    htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&htim4) != HAL_OK) {
        Error_Handler();
    }
    __HAL_TIM_CLEAR_FLAG(&htim4, TIM_FLAG_UPDATE);
    __HAL_TIM_ENABLE_IT(&htim4, TIM_IT_UPDATE);
    HAL_NVIC_SetPriority(TIM4_IRQn, 1, 1);
    HAL_NVIC_EnableIRQ(TIM4_IRQn);
    /* Original PIDInit configures TIM4 without starting its counter. */
}
