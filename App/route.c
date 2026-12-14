#include "route.h"
#include "Emm_V5.h"
#include "delay.h"
#include "imu.h"
#include "pid.h"
#include <math.h>

#define MM_PER_RPM_S 5.08f
#define MOVE_RPM     100

static float wrap180(float a) {
    while (a >= 180.0f) {
        a -= 360.0f;
    }
    while (a < -180.0f) {
        a += 360.0f;
    }
    return a;
}

static float pulses_per_deg = 35.45f;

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
            moved  = 1;
            stable = 0;
        } else if (moved) {
            if (++stable >= 3) {
                return;
            }
        }
    }
}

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

float car_spin(float angle_deg) {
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
        if (ae < 0.347f) {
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
        const uint16_t vel = (clk > 400u) ? 200u : 60u;

        const float before = fAngle[2];
        turn_pulses(clk, (e > 0.0f) ? 1u : 0u, vel, 180);
        wait_still(2500u);
        imu_scan(fAcc, fGyro, fAngle);

        float moved = wrap180(fAngle[2] - before);
        if (moved < 0.0f) {
            moved = -moved;
        }
        if (moved > 0.10f && clk >= 5u) {
            const float k_new = (float)clk / moved;
            if (k_new > 5.0f && k_new < 120.0f) {
                pulses_per_deg = 0.7f * pulses_per_deg + 0.3f * k_new;
            }
        }
    }
    return wrap180(target - fAngle[2]);
}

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

    /* 1 = 平移那套整定 */
    PID_move(vx, vy, 0, ms, heading, 1);

    imu_scan(fAcc, fGyro, fAngle);
    return wrap180(fAngle[2] - heading);
}

void route_step(const RouteStep* s) {
    if (s->dx_mm != 0.0f || s->dy_mm != 0.0f) {
        car_move_xy(s->dx_mm, s->dy_mm);
        delay_ms1(300);
    }
    if (s->turn_deg != 0.0f) {
        car_spin(s->turn_deg);
    }
}

void route_run(const RouteSegment* seg) {
    for (int i = 0; i < seg->count; ++i) {
        route_step(&seg->steps[i]);
        delay_ms1(200);
    }
}

/* ---------------- 路线 1 ---------------- */
static const RouteStep r1_to_qr[]        = {
     {0.0f,   800.0f,   0.0f, " 扫二维码(板 y600+,比车高450)"},
};
static const RouteStep r1_to_raw_1[]     = {
     {0.0f,   100.0f,   0.0f,   "扫完二维码前移100mm到路中心"},
        {0.0f,     0.0f,  90.0f,            "逆时针90度向路中心"},
        {0.0f,   900.0f,   0.0f,                    "走到路中心"},
        {0.0f,     0.0f, -90.0f,          "顺时针90度向圆盘进发"},
        {0.0f,   900.0f,   0.0f,                      "走到圆盘"},
        {0.0f,     0.0f,  90.0f,    "逆时针90度横向准备夹取物块"},
};
static const RouteStep r1_to_process_1[] = {
    {0.0f,     0.0f,  90.0f,          "逆时针90度向粗加工区"},
        {0.0f,  1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                  "粗加工区干活"},
};
static const RouteStep r1_to_storage_1[] = {
     {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,        "到达暂存区，完成第一轮"}
};
static const RouteStep r1_to_raw_2[]     = {
     {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,                      "到达圆盘"}
};
static const RouteStep r1_to_process_2[] = {
    {0.0f,     0.0f,  90.0f,          "逆时针90度向粗加工区"},
        {0.0f,  1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                  "粗加工区干活"},
};
static const RouteStep r1_to_storage_2[] = {
    {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,        "到达暂存区，完成第二轮"},
};
static const RouteStep r1_to_home[]      = {
    {0.0f,   900.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                              ""},
        {0.0f,  1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                   "回到启停区2"},
};
/* ---------------- 路线 2 ---------------- */
static const RouteStep r2_to_qr[]        = { {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,   900.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                              ""},
        {0.0f,   900.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                              ""},
        {0.0f,   900.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                              ""},
        {0.0f,  -100.0f,   0.0f,         "倒退100到二维码中心扫"},};
static const RouteStep r2_to_raw_1[]     = {
     {0.0f,   100.0f,   0.0f,                  "到右侧路中心"},
        {0.0f,     0.0f,  90.0f,            "逆时针90度向路中心"},
        {0.0f,   900.0f,   0.0f,                    "走到路中心"},
        {0.0f,     0.0f, -90.0f,          "顺时针90度向圆盘进发"},
        {0.0f,   900.0f,   0.0f,                      "走到圆盘"},
};
static const RouteStep r2_to_process_1[] = {
     {0.0f,     0.0f,  90.0f,    "逆时针90度横向准备夹取物块"},
        {0.0f,     0.0f,  90.0f,          "逆时针90度向粗加工区"},
        {0.0f,  1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                  "粗加工区干活"},
};
static const RouteStep r2_to_storage_1[] = {
      {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,        "到达暂存区，完成第一轮"},
};
static const RouteStep r2_to_raw_2[]     = {
     {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,                      "到达圆盘"},
};
static const RouteStep r2_to_process_2[] = {
     {0.0f,     0.0f,  90.0f,          "逆时针90度向粗加工区"},
        {0.0f,  1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                  "粗加工区干活"},
};
static const RouteStep r2_to_storage_2[] = {
    {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,        "到达暂存区，完成第二轮"},
};
static const RouteStep r2_to_home[]      = {
     {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f, -1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                   "回到启停区1"},
};
/* ---------------- 路线 3 ---------------- */
static const RouteStep r3_to_qr[]        = {
     {0.0f,   800.0f,   0.0f,                     " 扫二维码"},
};
static const RouteStep r3_to_raw_1[]     = {
     {0.0f,  1000.0f,   0.0f,  "扫完二维码前移1000mm到右上角"},
        {0.0f,     0.0f,  90.0f,              "逆时针90度向圆盘"},
        {0.0f,   900.0f,   0.0f,                      "走到圆盘"},
};
static const RouteStep r3_to_process_1[] = {
     {0.0f,   900.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                              ""},
        {0.0f,  1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                              ""},
        {0.0f,   900.0f,   0.0f,                    "到达粗加工"},
};
static const RouteStep r3_to_storage_1[] = {
      {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,          "到达暂存区完成第一轮"},
};
static const RouteStep r3_to_raw_2[]     = {
     {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,                      "走到圆盘"},
};
static const RouteStep r3_to_process_2[] = {
    {0.0f,   900.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                              ""},
        {0.0f,  1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                              ""},
        {0.0f,   900.0f,   0.0f,                    "到达粗加工"},
};
static const RouteStep r3_to_storage_2[] = {
    {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,          "到达暂存区完成第二轮"},
};
static const RouteStep r3_to_home[]      = {
     {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f, -1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,                   "回到启停区2"},

};
/* ---------------- 路线 4 ----------------*/
static const RouteStep r4_to_qr[]        = {
     {0.0f,  1000.0f,   0.0f,                              ""},
        {0.0f,     0.0f, 180.0f,                  "转到二维码板"},
};
static const RouteStep r4_to_raw_1[]     = {
     {0.0f,  1000.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                              ""},
        {0.0f,   900.0f,   0.0f,                              ""},
};
static const RouteStep r4_to_process_1[] = {
     {0.0f,   900.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                              ""},
        {0.0f,  1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                              ""},
        {0.0f,   900.0f,   0.0f,                    "到达粗加工"},
};
static const RouteStep r4_to_storage_1[] = {
     {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,          "到达暂存区完成第一轮"},
};
static const RouteStep r4_to_raw_2[]     = {
    {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,                      "走到圆盘"},
};
static const RouteStep r4_to_process_2[] = {
    {0.0f,   900.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                              ""},
        {0.0f,  1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                              ""},
        {0.0f,   900.0f,   0.0f,                    "到达粗加工"},
};
static const RouteStep r4_to_storage_2[] = {
     {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,          "到达暂存区完成第二轮"},
};
static const RouteStep r4_to_home[]      = {
     {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f, -1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,                   "回到启停区1"},

};
/* ---------------- 路线 5 ----------------*/
static const RouteStep r5_to_qr[]        = {
     {0.0f,   800.0f,   0.0f,                     " 扫二维码"},
};
static const RouteStep r5_to_raw_1[]     = {
     {0.0f,  1000.0f,   0.0f,  "扫完二维码前移1000mm到右上角"},
        {0.0f,     0.0f,  90.0f,              "逆时针90度向圆盘"},
        {0.0f,   900.0f,   0.0f,                      "走到圆盘"},
};
static const RouteStep r5_to_process_1[] = {
     {0.0f,     0.0f,  90.0f,          "逆时针90度向粗加工区"},
        {0.0f,  1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                  "粗加工区干活"},
};
static const RouteStep r5_to_storage_1[] = {
     {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,        "到达暂存区，完成第一轮"},
};
static const RouteStep r5_to_raw_2[]     = {
    {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,   900.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,        "逆时针90度机械臂向圆盘"},
};
static const RouteStep r5_to_process_2[] = {
     {0.0f,     0.0f,  90.0f,          "逆时针90度向粗加工区"},
        {0.0f,  1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                  "粗加工区干活"},
};
static const RouteStep r5_to_storage_2[] = {
     {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,        "到达暂存区，完成第二轮"},
};
static const RouteStep r5_to_home[]      = {
    {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f, -1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,                   "回到启停区2"},

};
/* ---------------- 路线 6 ----------------*/
static const RouteStep r6_to_qr[]        = {
     {0.0f,  1000.0f,   0.0f,                              ""},
        {0.0f,     0.0f, 180.0f,                  "转到二维码板"},
};
static const RouteStep r6_to_raw_1[]     = {
    {0.0f,  1000.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                              ""},
        {0.0f,   900.0f,   0.0f,                      "到达圆盘"},
};
static const RouteStep r6_to_process_1[] = {
     {0.0f,     0.0f,  90.0f,          "逆时针90度向粗加工区"},
        {0.0f,  1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                  "粗加工区干活"},
};
static const RouteStep r6_to_storage_1[] = {
     {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,        "到达暂存区，完成第一轮"},
};
static const RouteStep r6_to_raw_2[]     = {
    {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,   900.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,        "逆时针90度机械臂向圆盘"},
};
static const RouteStep r6_to_process_2[] = {
    {0.0f,     0.0f,  90.0f,          "逆时针90度向粗加工区"},
        {0.0f,  1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                  "粗加工区干活"},
};
static const RouteStep r6_to_storage_2[] = {
     {0.0f,  -900.0f,   0.0f,                              ""},
        {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,        "到达暂存区，完成第二轮"},
};
static const RouteStep r6_to_home[]      = {
     {0.0f,     0.0f, -90.0f,                              ""},
        {0.0f, -1800.0f,   0.0f,                              ""},
        {0.0f,     0.0f,  90.0f,                              ""},
        {0.0f,  -900.0f,   0.0f,                   "回到启停区1"},
};

#define SEG(a) {(a), (int)(sizeof(a) / sizeof((a)[0]))}

#define ROUTE_1                                                                             \
    {                                                                                       \
        SEG(r1_to_qr),    SEG(r1_to_raw_1),     SEG(r1_to_process_1), SEG(r1_to_storage_1), \
        SEG(r1_to_raw_2), SEG(r1_to_process_2), SEG(r1_to_storage_2), SEG(r1_to_home),      \
    }
#define ROUTE_2                                                                             \
    {                                                                                       \
        SEG(r2_to_qr),    SEG(r2_to_raw_1),     SEG(r2_to_process_1), SEG(r2_to_storage_1), \
        SEG(r2_to_raw_2), SEG(r2_to_process_2), SEG(r2_to_storage_2), SEG(r2_to_home),      \
    }
#define ROUTE_3                                                                             \
    {                                                                                       \
        SEG(r3_to_qr),    SEG(r3_to_raw_1),     SEG(r3_to_process_1), SEG(r3_to_storage_1), \
        SEG(r3_to_raw_2), SEG(r3_to_process_2), SEG(r3_to_storage_2), SEG(r3_to_home),      \
    }
#define ROUTE_4                                                                             \
    {                                                                                       \
        SEG(r4_to_qr),    SEG(r4_to_raw_1),     SEG(r4_to_process_1), SEG(r4_to_storage_1), \
        SEG(r4_to_raw_2), SEG(r4_to_process_2), SEG(r4_to_storage_2), SEG(r4_to_home),      \
    }
#define ROUTE_5                                                                             \
    {                                                                                       \
        SEG(r5_to_qr),    SEG(r5_to_raw_1),     SEG(r5_to_process_1), SEG(r5_to_storage_1), \
        SEG(r5_to_raw_2), SEG(r5_to_process_2), SEG(r5_to_storage_2), SEG(r5_to_home),      \
    }
#define ROUTE_6                                                                             \
    {                                                                                       \
        SEG(r6_to_qr),    SEG(r6_to_raw_1),     SEG(r6_to_process_1), SEG(r6_to_storage_1), \
        SEG(r6_to_raw_2), SEG(r6_to_process_2), SEG(r6_to_storage_2), SEG(r6_to_home),      \
    }
static const MissionRoute ROUTES[6] = {
    ROUTE_1, ROUTE_2, ROUTE_3, ROUTE_4, ROUTE_5, ROUTE_6,
};

const MissionRoute* route_select(uint8_t id) {
    if (id < 1 || id > 6) {
        return &ROUTES[0];
    }
    return &ROUTES[id - 1];
}
