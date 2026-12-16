#ifndef __ROUTE_H
#define __ROUTE_H
#include <stdint.h>

typedef struct {
    float dx_mm;
    float dy_mm;
    float turn_deg;
    const char* note;
} RouteStep;

typedef struct {
    const RouteStep* steps;
    int count;
} RouteSegment;

typedef struct {
    RouteSegment to_qr;         /* 路径① 启停区 → 二维码 */
    RouteSegment to_raw_1;      /* 路径② 二维码 → 圆盘 */
    RouteSegment to_process_1;  /* 路径③ 圆盘 → 粗加工区 */
    RouteSegment to_storage_1;  /* 路径④ 粗加工区 → 暂存区 */
    RouteSegment to_raw_2;      /* 路径⑤ 暂存区 → 圆盘 */
    RouteSegment to_process_2;  /* 路径⑥ 圆盘 → 粗加工区 */
    RouteSegment to_storage_2;  /* 路径⑦ 粗加工区 → 暂存区/码垛 */
    RouteSegment to_home;       /* 路径⑧ 回启停区 */
} MissionRoute;

float car_spin(float angle_deg);
float car_move_xy(float dx_mm, float dy_mm);
void route_step(const RouteStep* s);
void route_run(const RouteSegment* seg);
const MissionRoute* route_select(uint8_t id);
/* 启停区 → 雷达扫描位（zone 1/2）。哪条路线要等这之后问完雷达才知道，所以不放进 MissionRoute */
const RouteSegment* route_lidar_prepare(uint8_t zone);
#endif
