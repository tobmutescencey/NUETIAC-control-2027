#ifndef __PWM_H
#define __PWM_H
#include <stdint.h>

// 定义伺服机构参数结构体
typedef struct {
    float start_angle;                  // 从什么角度开始
    float target_angle;                 // 目标是旋转多少角度
    float current_angle;                // 当前的角度是多少
    // int moving_flag;                 // 插值更新标志，1: 正在运动；0: 空闲
    // 不能是普通 int：servo_update() 在 TIM2 中断里清 0、gripper_set_angle/gripper_close/open
    // 在主循环里 while (moving_flag != 0) 等它。Release(-Os) 下编译器按单线程推断循环内没人改它，
    // 把条件删掉编成 `b .` 死循环（夹爪卡在 gripper_open/close 里，Debug -O0 不暴露）。
    volatile int moving_flag;           // 跨中断共享，必须 volatile
    float t;                            // 时间变量，用于插值计算
    float time;                         // 整个插值运动所需的时间
    void (*SetServoAngle)(float angle); // 设置当前角度的函数指针
} Servo_t;

void PWM_Init(void);
void PWM_SetCompare2(uint16_t Compare);
void PWM_SetCompare3(uint16_t Compare);
void PWM_SetCompare4(uint16_t Compare);

void gripper_close(void);
void gripper_open(void);
void turntable_set_angle(float target, float time);
void gripper_set_angle(float target_abs, float speed);
void block_platform_set_angle(float target_abs, float speed);
void block_platform_set_slot(int pos);

int move_all(
    float target_pos, uint16_t speed, uint8_t accel, float target_pos1, uint16_t speed1,
    uint8_t accel1, float target, float turntable_speed);
int move_all1(
    float target_pos, uint16_t speed, uint8_t accel, float target_pos1, uint16_t speed1,
    uint8_t accel1, float target, float turntable_speed);
#endif
