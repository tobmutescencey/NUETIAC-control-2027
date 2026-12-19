#include "LED.h"
#include "PWM.h"
#include "Serial.h"
#include "board.h"
#include "board_hal.h"
#include "delay.h"
#include "disp.h"
#include "exti.h"
#include "imu.h"
#include "nailong_move.h"
#include "pid.h"
#include "route.h"
#include "switch_io.h"
#include "time_OLED.h"
#include "timer_hal.h"
#include "uart_hal.h"
#include "wit_c_sdk.h"
#include <math.h>

/* 色环定标：标定投放点像素与像素当量（下视相机统一 1280×960）*/
#define RING_CENTER_X  632.0f
#define RING_CENTER_Y  476.0f
#define RING_PX_TO_MM  0.5902778f
#define RING_ALIGN_TOL 5.0f       /* 对中容差(mm)：|direct_x|、|direct_y| 都进这个范围才算对好 */

int acc[4];
float direct_x         = 0;
float direct_y         = 0;
float block_spacing_mm = 150;
float x_origin         = 0;
float y_origin         = 0;
int task[12];                     // 组1/3=抓取顺序(颜色1~6) 组2/4=放置顺序(环号1~3)
int slot_order[6];                // 存储颜色信息
float angle = 0;

void solve_block_offset(uint8_t task_choose, float distance, uint8_t color);
void solve_ring_offset(void);
uint8_t ring_of_color(uint8_t color);

void place_ring(uint8_t ring_no); // 色环位置放置物块
void stack_block(uint8_t task);   // 码垛位置放置物块
void pick_ring(uint8_t ring_no);  // 色环位置拿物块

void turntable_grab();            // 圆盘位置拿物块，识别到物块静止，此时抓取

uint8_t wait_vision_reply(uint8_t message, uint16_t time);
void arm_reset(void);

/* ---- 圆盘区微调：把停稳的物块拉到视野中心（640×480 视图坐标）----
   与 Test/grab_recognize_test.c 一套参数：中心 320/240、0.461mm/px、容差 12px。 */
#define GRAB_VIEW_CX      320.0f
#define GRAB_VIEW_CY      240.0f
#define GRAB_PX_TO_MM     0.461f
#define GRAB_ALIGN_TOL_PX 12.0f
#define GRAB_STEP_GAIN    0.8f
#define GRAB_STEP_MAX_MM  45.0f
/* 方向/轴对调不对就改这两个（+1/-1） */
#define GRAB_ALIGN_SIGN_X 1.0f
#define GRAB_ALIGN_SIGN_Y 1.0f

/* 问一次"颜色 c 的物块看到没、停稳没"。
   视觉只在 tracker 判定该颜色已停稳时才回真实坐标（第 9 位 = 颜色号），
   没看到/还没停稳一律回 "000000000"，第 9 位是 '0'。 */
/**
 * @brief    问一次"颜色 c 的物块看到没、停稳没"
 * @param    color ：任务码口径的颜色号 1~6（1红 2黄 3蓝 4绿 5黑 6浅蓝）
 * @retval   1 = 看到且已停稳；0 = 没看到 / 还没停稳
 */
static uint8_t query_block_seen(uint8_t color) {
    Serial_GetRxFlag(); // 丢掉上一帧残留，否则会把旧帧当成这次的回帧
    Serial_SendByte((uint8_t)(0x40 + color));
    while (Serial_GetRxFlag() == 0) {}
    return (uint8_t)(Serial_RxPacket[8] != 0x30);
}

/**
 * @brief    从 9 字节回帧里取 4 位 ASCII 十进制坐标
 * @param    p ：回帧指针（Serial_RxPacket）
 * @param    i ：起始位，0 = x，4 = y
 * @retval   像素坐标值
 */
static int pkt_px(const uint8_t* p, int i) {
    return (p[i] - 0x30) * 1000 + (p[i + 1] - 0x30) * 100 + (p[i + 2] - 0x30) * 10
         + (p[i + 3] - 0x30);
}

/* 微调累计位移(mm)
   每个区域的视觉微调都走 car_adjust_move()，把位移记到 adjust_dx/dy；
   区域干完、进下一段 route 前调 adjust_return() 反向走回去并清零。 */
float adjust_dx = 0;
float adjust_dy = 0;

static void car_adjust_move(float x, float y, int a, int speed) {
    car_move_distance(x, y, a, speed);
    adjust_dx += x;
    adjust_dy += y;
}

/* 颜色 c 的物块还没停稳/没看到就一直等；看到就挪车把它拉到视野中心，进容差返回。 */
/**
 * @brief    等颜色 c 停稳并把它对到视野中心（车微调）
 * @param    color ：颜色号 1~6
 * @retval   无
 */
static void align_block_to_center(uint8_t color) {
    const float tol_mm = GRAB_ALIGN_TOL_PX * GRAB_PX_TO_MM;
    for (;;) {
        if (query_block_seen(color) == 0) {
            delay_ms1(120);
            continue;
        }
        const float x  = (float)pkt_px(Serial_RxPacket, 0);
        const float y  = (float)pkt_px(Serial_RxPacket, 4);
        const float ex = (x - GRAB_VIEW_CX) * GRAB_PX_TO_MM * GRAB_ALIGN_SIGN_X;
        const float ey = (y - GRAB_VIEW_CY) * GRAB_PX_TO_MM * GRAB_ALIGN_SIGN_Y;
        if (fabsf(ex) <= tol_mm && fabsf(ey) <= tol_mm) {
            return;
        }
        float sx = ex * GRAB_STEP_GAIN;
        float sy = ey * GRAB_STEP_GAIN;
        if (sx > GRAB_STEP_MAX_MM)
            sx = GRAB_STEP_MAX_MM;
        if (sx < -GRAB_STEP_MAX_MM)
            sx = -GRAB_STEP_MAX_MM;
        if (sy > GRAB_STEP_MAX_MM)
            sy = GRAB_STEP_MAX_MM;
        if (sy < -GRAB_STEP_MAX_MM)
            sy = -GRAB_STEP_MAX_MM;
        car_adjust_move(sx, sy, 130, 100);
        delay_ms1(350);
    }
}

/**
 * @brief    按圆盘抓取臂姿抓取（块已对到视野中心）
 * @retval   无
 */
static void grab_at_position() { turntable_grab(); }

/* 上电复位：夹爪张开 + 圆台回初始角。
   只做这两样 —— 升降和推杆不做自动复位：电流/碰撞判据没法在这台上稳定复现，
   臂的上下和伸缩人工摆到位的再上电（程序内 current_pos1/current_pos 上电恒为 0，
   也就是把"上电时臂在顶/在里"当成初始位）。 */
/**
 * @brief    上电复位：夹爪张开 + 圆台回初始角（升降和推杆要人工摆到位）
 * @retval   无
 */
static void arm_home(void) {
    gripper_close();
    turntable_set_angle(20.1f, 1500); // 圆台回 PWM.c 注释里的初始角
}

/* 抓完把臂退回识别位
   识别位 = 推杆 60、升降 0（顶）、圆台 tt（第一轮 200 / 第二轮 278）——
   就是流程里第一次进入识别时用的那套数值，微调用的物块坐标也必须是这个臂姿下量的。 */
/**
 * @brief    把臂退回识别位（相机装在爪子上，不回位看不到料盘）
 * @param    tt ：圆台角，第一轮 200.0f、第二轮 278.0f
 * @retval   无
 */
static void arm_to_recog(float tt) {
    move_all(-50.0f, 1000, 200, 0, 2000, 200, tt, 13);
    move_all(60.0f, 1000, 200, 0, 2000, 200, tt, 13);
}

/* 把 2 号环对到标定投放点。*/
void align_ring2_to_drop(void) {
    const uint32_t t0 = HAL_GetTick();
    for (uint8_t iter = 0; iter < 12 && HAL_GetTick() - t0 < 20000u; ++iter) {
        // 固定查 2 号环，不随目标环号变；超时（ecbridge 没跑/串口掉了）就别盲探了，直接放弃对中
        if (wait_vision_reply(0x52, 10000) == 0) {
            break;
        }
        solve_ring_offset();
        if (Serial_RxPacket[8] == 0x30) { // 没看到：左右交替探 15mm
            car_adjust_move((iter % 2) ? -15.0f : 15.0f, 0, 80, 60);
            delay_ms1(300);
            continue;
        }
        if (fabsf(direct_x) <= RING_ALIGN_TOL && fabsf(direct_y) <= RING_ALIGN_TOL) {
            return;
        }
        car_adjust_move(direct_x, direct_y, 130, 100);
        delay_ms1(300);
    }
}

/* ---- 码垛微调：把第一轮压在 2 号环位的那块对到投放像素（640×480 视图）----*/
/*用 0x41+颜色找块 */
#define STACK_TGT_X       316.0f /* = RING_CENTER (632,476)@1280×960 / 2 */
#define STACK_TGT_Y       238.0f
#define STACK_PX_TO_MM    1.1806f
#define STACK_ALIGN_TOL   12.0f
#define STACK_STEP_GAIN   0.8f
#define STACK_STEP_MAX_MM 45.0f
#define STACK_SIGN_X      1.0f
#define STACK_SIGN_Y      1.0f
#define STACK_MAX_ROUNDS  12

/* 第一轮放在 2 号环位上的物块颜色 */
static uint8_t color_on_ring2(void) {
    for (uint8_t i = 0; i < 3; ++i) {
        if (task[3 + i] == 2) {
            return (uint8_t)task[i];
        }
    }
    return 0;
}

/**
 * @brief    码垛前微调：把 2 号环位上第一轮的物块对到标定投放像素
 * @retval   无
 */
void align_stack_to_drop(void) {
    delay_ms1(800); // 等车稳
    const uint8_t color = color_on_ring2();
    if (color == 0) {
        return;
    }
    const float tol_mm = STACK_ALIGN_TOL * STACK_PX_TO_MM;
    for (int i = 0; i < STACK_MAX_ROUNDS; ++i) {
        if (query_block_seen(color) == 0) {
            delay_ms1(120);
            continue;
        }
        const float x  = (float)pkt_px(Serial_RxPacket, 0);
        const float y  = (float)pkt_px(Serial_RxPacket, 4);
        const float ex = (x - STACK_TGT_X) * STACK_PX_TO_MM * STACK_SIGN_X;
        const float ey = (y - STACK_TGT_Y) * STACK_PX_TO_MM * STACK_SIGN_Y;
        if (fabsf(ex) <= tol_mm && fabsf(ey) <= tol_mm) {
            return;
        }
        float sx = ex * STACK_STEP_GAIN;
        float sy = ey * STACK_STEP_GAIN;
        if (sx > STACK_STEP_MAX_MM)
            sx = STACK_STEP_MAX_MM;
        if (sx < -STACK_STEP_MAX_MM)
            sx = -STACK_STEP_MAX_MM;
        if (sy > STACK_STEP_MAX_MM)
            sy = STACK_STEP_MAX_MM;
        if (sy < -STACK_STEP_MAX_MM)
            sy = -STACK_STEP_MAX_MM;
        car_adjust_move(sx, sy, 130, 100);
        delay_ms1(350);
    }
}

/**
 * @brief    反向补偿本区域所有微调的累计位移，回到进区域时路线推定的车位
 * @retval   无
 */
void adjust_return(void) {
    if (fabsf(adjust_dx) < 1.0f && fabsf(adjust_dy) < 1.0f) {
        adjust_dx = 0;
        adjust_dy = 0;
        return;
    }
    car_move_distance(-adjust_dx, -adjust_dy, 130, 100);
    adjust_dx = 0;
    adjust_dy = 0;
}

char message[] = "Hello, BT - 04 from STM32F407!\r\n";
/* 启动键按一次，返回 1 = 长按(>=1000ms)，0 = 短按(50~999ms)。
   消抖/判档跟 Test/start.c 一套：20ms 消抖，<50ms 当抖动忽略继续等，
   上电时已按住的那次不算（先要见到松开）。等按的时候 LED2 照旧 50ms 闪。 */
static uint8_t wait_route_press(void) {
    const uint32_t DEBOUNCE_MS   = 20u;
    const uint32_t MIN_PRESS_MS  = 50u;
    const uint32_t LONG_PRESS_MS = 1000u;
    uint8_t level                = switch_pressed(); // 1 松开，0 按下
    uint32_t t_change            = HAL_GetTick();
    uint32_t t_press             = 0;
    uint32_t t_blink             = HAL_GetTick();
    uint8_t state                = 0;                // 0 等松开 / 1 待按 / 2 按住中

    for (;;) {
        const uint32_t now = HAL_GetTick();
        const uint8_t cur  = switch_pressed();
        if (cur != level) {
            level    = cur;
            t_change = now;
        }
        if (now - t_change >= DEBOUNCE_MS) {
            if (state == 0) {
                if (level == 1u) {
                    state = 1;
                }
            } else if (state == 1) {
                if (level == 0u) {
                    t_press = t_change;
                    state   = 2;
                } else if (now - t_blink >= 50u) {
                    t_blink = now;
                    LED_Toggle2();
                }
            } else if (level == 1u) {                // 松手，按压时长定档
                const uint32_t ms = t_change - t_press;
                state             = 1;
                if (ms >= MIN_PRESS_MS) {
                    return (uint8_t)(ms >= LONG_PRESS_MS);
                }
            }
        }
        delay_ms1(1);
    }
}

/*按帧计数等两帧新数据（100Hz 约 20ms），超时 300ms 兜底，再读一次 sReg。 */
static void imu_wait_zeroed(void) {
    const uint32_t t0 = HAL_GetTick();
    for (int n = 0; n < 2; ++n) {
        const uint32_t c = imu_angle_count;
        while (imu_angle_count == c && HAL_GetTick() - t0 < 300u) {
            delay_ms1(1);
        }
    }
    delay_ms1(20); // 置零那一瞬间可能还有一帧旧数据在路上
    imu_scan(fAcc, fGyro, fAngle);
}

/**
 * @brief    主流程：扫任务码 → 原料区抓 3 块 → 粗加工区放 → 暂存区放 → 码垛 → 回启停区
 * @retval   无（不返回）
 */
void app_run(void) {
    /*
            所有的中断：
                    1.TIM5每隔500ms更新IMU角度数据
                    2.delayms1函数在启用时最好关闭所有中断
                    3.PID每间隔50ms进行一次PID计算，花25ms给所有电机发送指令（耗时中等）
                    4.IMU每次接受信息触发一次中断
                    5.树莓派给stm32发送信息时触发中断
                    6.步进电机到位时发送信息中断
                    7.舵机控制每隔20ms定时控制角度
    */
    delay_init(168);
    board_init();          // 配置can总线协议
    LED_Init();            // 配置LED指示灯
    disp_init();           // USART6 串口屏：探测波特率，画两行七段数码管占位符
    Timer5_Init();         // TIM5 500ms: imu_scan 刷角度
    Timer6_Init();         // delayms1的时钟
    PWM_Init();            // 使用定时器二，开启中断，实时控制舵机角度
    Serial_Init();         // 通讯串口1初始化，用UART1
    Switch_Init();         // 开关初始化
    imu_init();            // 使用UART2
    WitWriteReg(KEY, KEY_UNLOCK);
    delay_ms1(10);
    WitWriteReg(RRATE, RRATE_100HZ);
    delay_ms1(50);
    PIDInit();             // 用定时器实现定时中断//周期为50ms//该中断最好不要被别的中断打断
    Key_EXTI_Init();       // 按键中断//向树莓派发送重启命令
    motor_move_enable = 1; // 使能电机的运动
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0); // 关闭补光灯
    arm_home();                                      // 上电先把臂收到最顶，再等开关
    //**************************测试代码***************************//
    while (switch_pressed() == 1) {
        LED_Toggle2();
        delay_ms1(50);
    } // 树莓派已经准备好，按下开关即可启动
    //*************************第一轮*************************//

    // 就绪确认：超时也往下走（原来是死等，ecbridge 没起时上电就卡这）
    (void)wait_vision_reply(0x35, 10000);
    //**************************指示灯闪烁，可以开始***************************//
    /* 先问 ecbridge 有没有用 --route N 强制路线（0x37，回 1~4 就是强制）。
       强制了：路线直接用 N，启停区跟着路线号走（1/2 = 启停区2，3/4 = 启停区1），
       按钮只当起跑键（不分长短），跳过 0x71；扫描位那段照跑（4 条路线都从扫描位起算）。
       回 0 = 没指定，才走 按键选启停区 + 0x71 那套。 */
    Serial_GetRxFlag();                    // 清旧帧
    Serial_SendByte(0x37);
    uint8_t route_id = 0;
    {
        const uint32_t t0 = HAL_GetTick();
        while (HAL_GetTick() - t0 < 2000u) {
            if (Serial_GetRxFlag() == 1) {
                if (Serial_RxPacket[0] >= 0x31 && Serial_RxPacket[0] <= 0x34) {
                    route_id = (uint8_t)(Serial_RxPacket[0] - 0x30);
                }
                break;
            }
        }
    }

    uint8_t zone;
    if (route_id != 0) {
        zone = (route_id <= 2u) ? 2u : 1u; // --route 1/2 从启停区2 出发，3/4 从启停区1 出发
        while (switch_pressed() == 1) {    // 按钮只管起跑，不分长短
            LED_Toggle2();
            delay_ms1(50);
        }
    } else {
        /* 按键选启停区：长按 = 启停区2，短按 = 启停区1 */
        zone = wait_route_press() ? 2u : 1u;
    }
    mypid.integral = 0;
    WHT101_ANGLEZCali(); // 101z轴置零
    imu_wait_zeroed();

    /* 先按启停区跑到雷达扫描位（route_lidar_prepare，跟 4 条路线分开的） */
    /***************************第零部分，激光雷达准备，进行路径决策*********************/
    route_run(route_lidar_prepare(zone));

    if (route_id == 0) {
        /* 没强制：到扫描位再问 ecbridge 第 9 位 '1' 有障碍，'0' 没有；没回帧按没有。
           必须在 0x31 之前问：ecbridge 的 0x31 回帧会写进同一个 Serial_RxPacket，抢 0x71 的。
           定路线号：启停区2(长按)+true → 1    启停区2(长按)+false → 2
                     启停区1(短按)+true → 3    启停区1(短按)+false → 4 */
        Serial_GetRxFlag(); // 清旧帧
        Serial_SendByte(0x71);
        uint8_t lidar_hit = 0;
        {
            const uint32_t t0 = HAL_GetTick();
            while (HAL_GetTick() - t0 < 2000u) {
                if (Serial_GetRxFlag() == 1) {
                    lidar_hit = (uint8_t)(Serial_RxPacket[8] != 0x30);
                    break;
                }
            }
        }
        route_id = (uint8_t)((zone == 2u ? 1u : 3u) + (lidar_hit ? 0u : 1u));
    }
    const MissionRoute* rt = route_select(route_id);

    Serial_GetRxFlag();
    Serial_SendByte(0x31);

    //***************************第一部分，识别二维码并显示，大致移动到原料区*********************//
    // 扫二维码
    route_run(&rt->to_qr);
    // 读取树莓派信息
    while (1) {
        if (Serial_GetRxFlag() == 1) { // 收到数据包
            break;
        }
    }
    task[0] = Serial_RxPacket[0] - 0x30;
    task[1] = Serial_RxPacket[1] - 0x30;
    task[2] = Serial_RxPacket[2] - 0x30;
    task[3] = Serial_RxPacket[4] - 0x30;
    task[4] = Serial_RxPacket[5] - 0x30;
    task[5] = Serial_RxPacket[6] - 0x30;

    /* 2027 规则：一局 4 组数——组1 抓取(颜色) / 组2 放置(环号) / 组3 抓取(颜色) / 组4 放置(环号)。
       组3、组4 用 '0' 再要一帧。 */
    /* 超时（原来死等）：第二批任务码清 0，第二轮各动作变空操作，
       别拿 Serial_RxPacket 里上一帧（0x31 的组1/组2）当事。 */
    if (wait_vision_reply(0x30, 10000) == 0) {
        for (uint8_t i = 6; i < 12; ++i) {
            task[i] = 0;
        }
    } else {
        task[6]  = Serial_RxPacket[0] - 0x30;
        task[7]  = Serial_RxPacket[1] - 0x30;
        task[8]  = Serial_RxPacket[2] - 0x30;
        task[9]  = Serial_RxPacket[4] - 0x30;
        task[10] = Serial_RxPacket[5] - 0x30;
        task[11] = Serial_RxPacket[6] - 0x30;
    }

    disp_task(task);

    block_platform_set_slot(0x01);
    //****************************调整(亮度等参数)****************************//
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 300);
    //********************第二部分，识别物块颜色，按照指定的顺序搬运**************************//

    route_run(&rt->to_raw_1);

    // 复位到识别的位置
    move_all1(-120.0f, 1000, 200, 0, 2000, 200, 200, 13);
    gripper_open();

    move_all1(40.0f, 1000, 200, 0, 2000, 200, 200, 13);
    // 先问"要抓的第一个颜色在哪"：opcode = 0x40 + 颜色号
    Serial_GetRxFlag();
    Serial_SendByte((uint8_t)(0x40 + task[0]));

    // 抓取顺序直接取任务码组1（组3 是第二批）
    slot_order[0] = task[0];
    slot_order[1] = task[1];
    slot_order[2] = task[2];
    /* 按任务码顺序抓：等颜色 i 停稳，挪车对到视野中心，再按固定臂姿抓 */
    // 1.圆台拿走第一个物块
    block_platform_set_slot(0x01);
    arm_to_recog(200.0f); // 识别位：微调用的物块坐标在这个臂姿下量的
    align_block_to_center((uint8_t)slot_order[0]);
    grab_at_position();

    // 2.圆台拿走第二个物块
    block_platform_set_slot(0x02);
    arm_to_recog(200.0f);
    align_block_to_center((uint8_t)slot_order[1]);
    grab_at_position();

    // 3.圆台拿走第三个物块
    block_platform_set_slot(0x03);
    arm_to_recog(200.0f);
    align_block_to_center((uint8_t)slot_order[2]);
    grab_at_position();

    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0); // 关闭补光灯
    // 复位到识别的位置
    block_platform_set_slot(0x01);
    move_all1(-120.0f, 1000, 200, 0, 1000, 200, 200, 13);
    gripper_open();
    //***************************到下一个区域**************************//
    // 到粗加工区
    adjust_return(); // 圆盘区微调累计位移反向补回，回到路线推定的车位
    mypid.integral = 0;
    route_run(&rt->to_process_1);
    //****************************调整(亮度等参数)****************************//
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 300);
    //*************************第三部分，色环位置拿并放置**********************//
    align_ring2_to_drop(); // 2 号环对到标定投放点；放几号环由 place_ring 的圆台角去够

    // 色换放置第一个
    place_ring(task[3]);
    block_platform_set_slot(0x02);
    delay_ms1((int)lift_control(33, 2000, 240));
    // 色环放置第二个
    place_ring(task[4]);
    block_platform_set_slot(0x03);
    delay_ms1((int)lift_control(33, 2000, 240));
    // 色环放置第三个
    place_ring(task[5]);
    block_platform_set_slot(0x01);
    // 色环拿一
    pick_ring(task[3]);
    block_platform_set_slot(0x02);
    // 色环拿二
    pick_ring(task[4]);
    block_platform_set_slot(0x03);
    // 色环拿三
    pick_ring(task[5]);
    // 复位到识别的位置
    block_platform_set_slot(0x01);
    move_all1(-120.0f, 1000, 200, 0, 1000, 200, 200, 13);
    gripper_open();
    //*************************到下一个区域***************************//
    adjust_return(); // 粗加工区(对环+放+拿)微调累计位移反向补回
    mypid.integral = 0;
    route_run(&rt->to_storage_1);
    //****************************调整(亮度等参数)****************************//
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 300);
    //*************************第四部分，色环位置放置**********************//
    align_ring2_to_drop(); // 2 号环对到标定投放点

    // 物块平台抓物块
    move_all(-63.0f, 1000, 200, 46, 1000, 200, 67, 13);
    gripper_close();
    // 色环放置第一个
    place_ring(task[3]);
    block_platform_set_slot(0x02);
    delay_ms1((int)lift_control(33, 2000, 240));

    // 物块平台抓物块
    move_all(-63.0f, 1000, 200, 46, 1000, 200, 67, 13);
    gripper_close();
    // 色环放置第二个
    place_ring(task[4]);
    block_platform_set_slot(0x03);
    delay_ms1((int)lift_control(33, 2000, 240));

    // 物块平台抓物块
    move_all(-63.0f, 1000, 200, 46, 1000, 200, 67, 13);
    gripper_close();
    // 放置第三个
    place_ring(task[5]);

    // 复位到识别的位置
    block_platform_set_slot(0x01);
    move_all1(-120.0f, 1000, 200, 0, 1000, 200, 200, 13);
    gripper_open();
    //*************************第五部分，回到圆盘**********************//
    // 回到原料
    adjust_return(); // 暂存区(对环+放)微调累计位移反向补回
    mypid.integral = 0;
    route_run(&rt->to_raw_2);
    //*****************************第二轮**************************//
    //****************************调整(亮度等参数)****************************//
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 300);
    //********************第二部分，识别物块颜色，按照指定的顺序搬运**************************//
    move_all1(40.0f, 1000, 200, 0, 2000, 200, 200, 13);
    // 第二批第一个颜色
    Serial_GetRxFlag();
    Serial_SendByte((uint8_t)(0x40 + task[6]));
    // PID_move(30, 0, 0, 300, 0, 1); // 在粗加工区往前靠
    delay_ms1(100);

    // 第二批抓取顺序直接取组3
    slot_order[0] = task[6];
    slot_order[1] = task[7];
    slot_order[2] = task[8];

    // 1.圆台拿走第一个物块
    block_platform_set_slot(0x01);
    arm_to_recog(200.0f);
    align_block_to_center((uint8_t)slot_order[0]);
    grab_at_position();

    // 2.圆台拿走第二个物块
    block_platform_set_slot(0x02);
    arm_to_recog(200.0f);
    align_block_to_center((uint8_t)slot_order[1]);
    grab_at_position();

    // 3.圆台拿走第三个物块
    block_platform_set_slot(0x03);
    arm_to_recog(200.0f);
    align_block_to_center((uint8_t)slot_order[2]);
    grab_at_position();

    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0); // 关闭补光灯
    // 复位到识别的位置
    block_platform_set_slot(0x01);
    move_all1(-120.0f, 1000, 200, 0, 1000, 200, 200, 13);
    gripper_open();
    //***************************到下一个区域**************************//
    // 到粗加工区
    adjust_return(); // 第二轮圆盘区微调累计位移反向补回
    mypid.integral = 0;
    route_run(&rt->to_process_2);
    //****************************调整(亮度等参数)****************************//
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 300);
    //*************************第三部分，色环位置拿并放置**********************//
    align_ring2_to_drop(); // 组4 的靶号也由 place_ring 的圆台角去够，车只对 2 号环

    // 物块平台抓物块
    move_all(-63.0f, 1000, 200, 46, 1000, 200, 67, 13);
    gripper_close();
    // 色环放置第一个
    place_ring(task[9]);
    block_platform_set_slot(0x02);
    delay_ms1((int)lift_control(33, 2000, 240));
    move_all(-63.0f, 1000, 200, 46, 1000, 200, 67, 13); // 物块平台抓物块
    gripper_close();

    // 色环放置第二个
    place_ring(task[10]);
    block_platform_set_slot(0x03);
    delay_ms1((int)lift_control(33, 2000, 240));
    move_all(-63.0f, 1000, 200, 46, 1000, 200, 67, 13); // 物块平台抓物块
    gripper_close();

    // 色环放置第二个
    place_ring(task[11]);
    block_platform_set_slot(0x01);
    // 拿一
    pick_ring(task[9]);
    block_platform_set_slot(0x02);
    // 拿二
    pick_ring(task[10]);
    block_platform_set_slot(0x03);
    // 拿三
    pick_ring(task[11]);
    // 复位到识别的位置
    block_platform_set_slot(0x01);
    move_all1(-120.0f, 1000, 200, 0, 1000, 200, 200, 13);
    gripper_open();
    //*************************到下一个区域***************************//
    adjust_return(); // 第二轮粗加工区微调累计位移反向补回
    mypid.integral = 0;
    route_run(&rt->to_storage_2);
    //****************************调整(亮度等参数)****************************//
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 300);

    //********************************码垛****************************

    align_stack_to_drop(); // 第一轮压在 2 号环位那块对到投放像素，车位同第一轮对齐环2

    // 放置第一个
    stack_block(ring_of_color((uint8_t)task[6]));
    block_platform_set_slot(0x02);
    delay_ms1((int)lift_control(33, 2000, 240));

    // 放置第二个
    stack_block(ring_of_color((uint8_t)task[7]));
    block_platform_set_slot(0x03);
    delay_ms1((int)lift_control(33, 2000, 240));

    // 放置第三个
    stack_block(ring_of_color((uint8_t)task[8]));
    block_platform_set_slot(0x01);

    // 回到启停区
    adjust_return(); // 码垛微调累计位移反向补回，回到正常路线点再往回跑
    move_all1(0.0f, 1000, 200, 0, 1000, 200, 1, 13);
    mypid.integral = 0;

    disp_complete_start(); // 异步绘制完成页，返程不等屏幕

    route_run(&rt->to_home);
    delay_ms1(100);

    arm_reset();
}

/**
 * @brief    把夹着的物块放到 1 号色环
 * @retval   无
 */
void place_ring1(void) {
    move_all(-63.0f, 1000, 200, 46, 1000, 200, 67, 13);
    gripper_close();
    move_all(-63.0f, 1000, 200, 25, 1000, 200, 67, 13);
    move_all(-120.0f, 1000, 200, 25, 1000, 200, 238.0f, 13);
    move_all(3.0f + 15.5f, 1000, 200, 25, 1000, 200, 238.0f, 13);
    move_all(3.0f + 15.5f, 1000, 200, 135, 1000, 200, 238.0f, 13);

    gripper_open();
}

/**
 * @brief    把夹着的物块放到 2 号色环
 * @retval   无
 */
void place_ring2(void) {
    move_all(-63.0f, 1000, 200, 46, 1000, 200, 67, 13);
    gripper_close();
    move_all(-63.0f, 1000, 200, 25, 1000, 200, 67, 13);
    move_all(-20.0f, 1000, 200, 25, 1000, 200, 200, 13);
    move_all(-41.0f, 1000, 200, 25, 1000, 200, 200, 13);
    move_all(-41.0f, 1000, 200, 135, 1000, 200, 200, 13);
    gripper_open();
}

/**
 * @brief    把夹着的物块放到 3 号色环
 * @retval   无
 */
void place_ring3(void) {
    move_all(-43.0f, 1000, 200, 25, 1000, 200, 67, 13);
    move_all(-63.0f, 1000, 200, 46, 1000, 200, 67, 13);
    gripper_close();
    move_all(-63.0f, 1000, 200, 25, 1000, 200, 67, 13);
    move_all(3.0f + 2.3f, 1000, 200, 25, 1000, 200, 164.0f - 3.4f, 13);
    move_all(3.0f + 2.3f, 1000, 200, 135, 1000, 200, 164.0f - 3.4f, 13);
    gripper_open();
}

/**
 * @brief    按靶号分派 place_ring1/2/3
 * @param    ring_no ：靶号 1~3
 * @retval   无
 */
void place_ring(uint8_t ring_no) {
    if (ring_no == 0x01) {
        place_ring1();
    } else if (ring_no == 0x02) {
        place_ring2();
    } else if (ring_no == 0x03) {
        place_ring3();
    }
}

/**
 * @brief    码垛：把物块叠到该靶号那一摞上面
 * @param    task ：靶号 1~3（由 ring_of_color 按颜色反查得到）
 * @retval   无
 */
void stack_block(uint8_t task) {
    if (task == 0x01) {
        move_all(-63.0f, 1000, 200, 46, 1000, 200, 67, 13);
        gripper_close();
        move_all(-63.0f, 1000, 200, 25, 1000, 200, 67, 13);
        move_all(-120.0f, 1000, 200, 25, 1000, 200, 237.0f, 13);
        move_all(3.0f + 13.5f, 1000, 200, 25, 1000, 200, 237.0f, 13);
        move_all(3.0f + 13.5f, 1000, 200, 77, 1000, 200, 237.0f, 13);
        gripper_open();
    } else if (task == 0x02) {
        move_all(-63.0f, 1000, 200, 46, 1000, 200, 67, 13);
        gripper_close();
        move_all(-63.0f, 1000, 200, 25, 1000, 200, 67, 13);
        move_all(-20.0f, 1000, 200, 25, 1000, 200, 200, 13);
        move_all(-42.0f, 1000, 200, 25, 1000, 200, 200, 13);
        move_all(-42.0f, 1000, 200, 77, 1000, 200, 200, 13);
        gripper_open();
    } else if (task == 0x03) {
        move_all(-43.0f, 1000, 200, 25, 1000, 200, 67, 13);
        move_all(-63.0f, 1000, 200, 46, 1000, 200, 67, 13);
        gripper_close();
        move_all(-63.0f, 1000, 200, 25, 1000, 200, 68, 13);
        move_all(3.0f + 4.3f, 1000, 200, 25, 1000, 200, 164.0f - 3.4f, 13);
        move_all(3.0f + 4.3f, 1000, 200, 77, 1000, 200, 164.0f - 3.4f, 13);
        gripper_open();
    }
}

/**
 * @brief    从 1 号色环把物块拿起来（放到物块平台上）
 * @retval   无
 */
void pick_ring1(void) {
    move_all(3.0f, 1000, 200, 70, 1000, 200, 238, 13);
    move_all(3.0f, 1000, 200, 135, 1000, 200, 238, 13);
    gripper_close();
    move_all(-120.0f, 1000, 200, 25, 1000, 220, 238, 13);
    move_all(-120.0f, 1000, 200, 25, 1000, 220, 100, 13);

    move_all(-63.0f, 1000, 200, 25, 1000, 220, 67, 13);
    move_all(-63.0f, 1000, 200, 46, 1000, 220, 67, 13);
    gripper_open();
}

/**
 * @brief    从 2 号色环把物块拿起来（放到物块平台上）
 * @retval   无
 */
void pick_ring2(void) {
    move_all(-63.0f, 1000, 200, 20, 1000, 200, 68, 13);
    move_all(-63.0f, 1000, 200, 70, 1000, 200, 197, 13);
    move_all(-40.0f, 1000, 200, 135, 1000, 200, 197, 13);
    gripper_close();
    move_all(-120.0f, 1000, 200, 50, 1000, 220, 200, 13);
    move_all(-120.0f, 1000, 200, 25, 1000, 220, 100, 13);

    move_all(-63.0f, 1000, 200, 25, 1000, 220, 67, 13);
    move_all(-63.0f, 1000, 200, 46, 1000, 220, 67, 13);
    gripper_open();
}

/**
 * @brief    从 3 号色环把物块拿起来（放到物块平台上）
 * @retval   无
 */
void pick_ring3(void) {
    move_all(3.0f, 1000, 200, 70, 1000, 200, 164 - 6, 13);
    move_all(3.0f, 1000, 200, 135, 1000, 200, 164 - 6, 13);
    gripper_close();
    move_all(-120.0f, 1000, 200, 25, 1000, 220, 164 - 6, 13);
    move_all(-120.0f, 1000, 200, 25, 1000, 220, 100, 13);

    move_all(-63.0f, 1000, 200, 25, 1000, 220, 67, 13);
    move_all(-63.0f, 1000, 200, 46, 1000, 220, 67, 13);
    gripper_open();
}

/**
 * @brief    按靶号分派 pick_ring1/2/3
 * @param    ring_no ：靶号 1~3
 * @retval   无
 */
void pick_ring(uint8_t ring_no) {
    if (ring_no == 0x01) {
        pick_ring1();
    } else if (ring_no == 0x02) {
        pick_ring2();
    } else if (ring_no == 0x03) {
        pick_ring3();
    }
}

/**
 * @brief    圆盘抓取：下探 → 夹 → 抬起搬走 → 松爪
 * @retval   无
 */
void turntable_grab() {

    gripper_open();
    move_all(-28.0f, 1000, 220, 60, 2000, 220, 200, 13);
    gripper_close();
    move_all(-63.0f, 1000, 200, 15, 2000, 220, 67, 13);
    move_all(-63.0f, 1000, 200, 46, 2000, 220, 67, 13);
    gripper_open();
}

// if task_choose = 0x01,则为检测转盘处的物块圆心
// if task_choose = 0x02,则为检测码垛处的物块圆心
// distance 为物块的高度
// color 为选择定标到哪一个物块的位置 为0表示任何位置都可以
/**
 * @brief    由回帧里的块心像素算出车要走的位移
 * @param    task_choose ：0x01 = 转盘处物块，0x02 = 码垛处物块
 * @param    distance ：物块高度(mm)，决定像素当量
 * @param    color ：按颜色选到三个相邻槽位中的哪一个，0 = 不限
 * @retval   无（结果写全局 direct_x / direct_y）
 */
void solve_block_offset(uint8_t task_choose, float distance, uint8_t color) {
    x_origin = (Serial_RxPacket[0] - 0x30) * 1000 + (Serial_RxPacket[1] - 0x30) * 100
             + (Serial_RxPacket[2] - 0x30) * 10 + (Serial_RxPacket[3] - 0x30);
    y_origin = (Serial_RxPacket[4] - 0x30) * 1000 + (Serial_RxPacket[5] - 0x30) * 100
             + (Serial_RxPacket[6] - 0x30) * 10 + (Serial_RxPacket[7] - 0x30);
    float px_to_mm = 0;
    if (task_choose == 0x01) {
        px_to_mm = -0.0035f * (distance + 80.0f) + 1.1967f;
        x_origin = x_origin - 322;
        y_origin = y_origin - 165;
    } else if (task_choose == 0x02) {
        px_to_mm = -0.0033f * (distance) + 1.1655f;
        x_origin = x_origin - 314;
        y_origin = y_origin - 238;
    }
    direct_x = x_origin * px_to_mm;
    direct_y = y_origin * px_to_mm;
    // 下面的代码仅和颜色有关
    if (color == 2) {
        if (Serial_RxPacket[8] == 0x32) {
        } else if (Serial_RxPacket[8] == 0x31) {
            direct_x = direct_x + block_spacing_mm;
        } else if (Serial_RxPacket[8] == 0x33) {
            direct_x = direct_x - block_spacing_mm;
        }
    } else if (color == 1) {
        if (Serial_RxPacket[8] == 0x31) {
        } else if (Serial_RxPacket[8] == 0x32) {
            direct_x = direct_x - block_spacing_mm;
        } else if (Serial_RxPacket[8] == 0x33) {
            direct_x = direct_x - 2 * block_spacing_mm;
        }
    } else if (color == 3) {
        if (Serial_RxPacket[8] == 0x33) {
        } else if (Serial_RxPacket[8] == 0x32) {
            direct_x = direct_x + block_spacing_mm;
        } else if (Serial_RxPacket[8] == 0x31) {
            direct_x = direct_x + 2 * block_spacing_mm;
        }
    }
    if (Serial_RxPacket[8] == 0x30) {
        direct_y = 5;
        direct_x = -5;
    }
}

/* 色环靶：视觉给第 k 号环的圆心（1280×960 整帧像素），减标定投放点、乘像素当量，
   得到车要走的位移。环没有颜色，'第几号环' 靠环内数字（digitdet）识别。 */
/**
 * @brief    由回帧里的环心像素算出车要走的位移（统一 1280×960 一套常量）
 * @retval   无（结果写全局 direct_x / direct_y）
 */
void solve_ring_offset(void) {
    x_origin = (Serial_RxPacket[0] - 0x30) * 1000 + (Serial_RxPacket[1] - 0x30) * 100
             + (Serial_RxPacket[2] - 0x30) * 10 + (Serial_RxPacket[3] - 0x30);
    y_origin = (Serial_RxPacket[4] - 0x30) * 1000 + (Serial_RxPacket[5] - 0x30) * 100
             + (Serial_RxPacket[6] - 0x30) * 10 + (Serial_RxPacket[7] - 0x30);

    direct_x = (x_origin - RING_CENTER_X) * RING_PX_TO_MM;
    direct_y = (y_origin - RING_CENTER_Y) * RING_PX_TO_MM;
}

/* 组1 给颜色顺序、组2 给环号：按颜色反查它第一轮被放到了几号环（后两轮取物块用） */
/**
 * @brief    按颜色反查它第一轮被放到了几号环
 * @param    color ：颜色号 1~6
 * @retval   靶号 1~3（查不到返回 1）
 */
uint8_t ring_of_color(uint8_t color) {
    for (uint8_t i = 0; i < 3; ++i) {
        if (task[i] == color) {
            return (uint8_t)task[3 + i];
        }
    }
    return 1;
}

/**
 * @brief    收尾：等开关按下 → 松爪收臂 → 打开 IMU 中断 → 死循环停机
 * @retval   无（不返回）
 */
void arm_reset(void) {
    while (switch_pressed() == 1) {
        LED_Toggle2();
        delay_ms1(50);
    }

    gripper_open();
    move_all(0.0f, 1000, 200, 0, 1000, 200, 68.4, 13);
    block_platform_set_angle(28.0f, 300);
    __HAL_UART_ENABLE_IT(&huart2, UART_IT_RXNE);
    __HAL_TIM_ENABLE(&htim5);
    while (1) {}
}

/*
        原注释写的"等一段时间还没返回则继续发送"从没实现过（只在开头发一次），
        现在按 time 超时返回，不再重发。
*/
/* 原写法（2026-12-19 改掉）：
        void wait_vision_reply(uint8_t message, uint16_t time) {
            Serial_GetRxFlag(); // 清空标志位
            Serial_SendByte(message);
            while (1) {
                if (Serial_GetRxFlag() == 1) {
                    break;
                }
            }
        }
   错在：time 参数根本没进函数体，while(1) 没有出口。只要 ecbridge 没回帧
   （没起进程、CH340 掉成 ttyUSB1、相机 fd 死了不更新），固件就永远停在这一行，
   现象是「卡在某一步不动」，例如卡在 align_ring2_to_drop() 发 0x52。 */
/**
 * @brief    发一条单字节指令并等回帧；time 毫秒内没收到就返回
 * @param    message ：opcode
 * @param    time ：超时(ms)，0 = 一直等（旧行为）
 * @retval   1 = 收到回帧；0 = 超时（Serial_RxPacket 是上一帧旧数据，
 *            这里把第 9 位写成 '0' 当"没看到"，调用方仍要判返回值）
 */
uint8_t wait_vision_reply(uint8_t message, uint16_t time) {
    Serial_GetRxFlag();                // 清空标志位
    Serial_SendByte(message);
    const uint32_t t0 = HAL_GetTick();
    while (1) {
        if (Serial_GetRxFlag() == 1) {
            return 1;
        }
        if (time != 0u && HAL_GetTick() - t0 >= (uint32_t)time) {
            Serial_RxPacket[8] = 0x30; // 旧坐标不成立，按"没看到"处理
            return 0;
        }
    }
}

/**
 * @brief    TIM5 500ms 回调：刷一次 IMU 角度
 * @retval   无
 */
void imu_PeriodElapsed(void) {
    /* HAL_TIM_IRQHandler 在调用回调前已清除 UIF，不能再次检查 UIF。 */
    imu_scan(fAcc, fGyro, fAngle);
}
