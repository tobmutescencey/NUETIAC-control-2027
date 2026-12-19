# nailong_stm32_hal（电控固件）

正点原子 F407ZGT6。**工程结构由 STM32CubeMX 拥有**：外设配置在 `nailong_stm32_hal.ioc`，
`Core/`、`Drivers/`、`cmake/`、启动文件、链接脚本、`CMakeLists.txt`、`CMakePresets.json`
全部由 CubeMX 生成，构建用 CMake + arm-none-eabi-gcc + Ninja。

业务代码在 `App/`

## 编译 / 烧录


```bash
cmake --preset Debug
cmake --build build/Debug                    # build/Debug/nailong_stm32_hal.{elf,hex,bin}
cmake --build build/Debug --target flash     # DAPLink：编译、烧录、校验并复位
```

- CubeMX 生成的 `Core/Src/main.c` 只在 `USER CODE BEGIN 2` 里有一行 `app_run();`
- F407ZG，HSE 8 MHz → 168 MHz；Debug `-O0`、Release `-Os`
- 当前 Debug 镜像体积见编译末尾的 FLASH/RAM 使用量。

## 独立测试固件（Test/）

以下七个独立固件均不运行比赛主流程 `app_run()`。

```bash
cmake --preset Test
cmake --build build/Test --target nailong_move_test
cmake --build build/Test --target flash_test             # 车移动 / 路线测试，入口 Test/test_move.c
cmake --build build/Test --target nailong_pick_place_test
cmake --build build/Test --target flash_pick_place_test  # 夹取动作测试，入口 Test/pick_place_test.c
cmake --build build/Test --target nailong_ring_place_test
cmake --build build/Test --target flash_ring_place_test  # 色环对中/放置测试，入口 Test/ring_place_test.c（要视觉）
cmake --build build/Test --target nailong_grab_recognize_test
cmake --build build/Test --target flash_grab_recognize_test  # 圆盘识别位微调+抓取测试，入口 Test/grab_recognize_test.c（要视觉）
cmake --build build/Test --target nailong_stack_block_test
cmake --build build/Test --target flash_stack_block_test  # 码垛微调+码垛测试，入口 Test/stack_block_test.c（要视觉）
cmake --build build/Test --target nailong_start_test
cmake --build build/Test --target flash_start_test       # 启动键 PC9 长短按测试，入口 Test/start.c
cmake --build build/Test --target nailong_disp_complete_test
cmake --build build/Test --target flash_disp_complete_test  # 串口屏完成页，入口 Test/disp_complete_test.c
```

`nailong_pick_place_test` 链接 `app.c` 里的 `place_ring()` / `pick_ring()` / `turntable_grab()` / `stack_block()`：

- 顺序：`turntable_grab()` → `place_ring(1~3)` → `pick_ring(1~3)` → `stack_block(1~3)`，循环
- `g_arm_step` 记当前动作号（1~10，0 = 未开始/一轮结束），调试器可看
- `grab_at_position()` 在 app.c 里是 `turntable_grab()` 的 static 壳，直接调 `turntable_grab`

`nailong_ring_place_test` 链接 `app.c` 里的 `align_ring2_to_drop()` / `place_ring()` / `pick_ring()`，要 ecbridge 在跑（下视相机 1280×960，UART1/9600）：

- 上电先 `do_pose()`：`move_all1(-120, 1000, 200, 0, 1000, 200, 200, 13)` + `gripper_open()` + 等 800ms，同 app.c 进色环区前的摆臂位（相机装在爪子上，不摆这个姿态看不到环），摆完等车稳
- 每按一次开关一步：`do_align()`（只对中，固定发 `0x52` 问 2 号环，不动臂）→ `do_close` + `place_ring(1)` → `do_close` + `place_ring(2)` → `do_close` + `place_ring(3)` → `pick_ring(1~3)` → `do_return`（`adjust_return()` 把对齐挪的位移反向走回去，车回起点）→ `do_pose` 回识别位，循环
- `place_ring` 自己只在末尾松爪，夹紧要单独 `do_close`（按之前把物块塞进爪里）
- 车不自己走，手动停在色环区；不跑 `imu_init`，补光灯不亮，跟全程开灯（CCR 300）的差别要留意
- `g_arm_step` 记当前动作号（1~12，0 = 未开始/一轮结束），调试器可看

`nailong_grab_recognize_test` 链接 `app.c` 里的 `turntable_grab()`，要 ecbridge 在跑（下视相机，UART1/9600，视图坐标 640×480）：

- 顶部 `GRAB_COLOR_1/2/3` + `GRAB_ORDER[]` 定要抓的颜色号和顺序（颜色号 1红 2黄 3蓝 4绿 5黑 6浅蓝）
- 每只的流程：摆臂到识别位（`arm_to_recog(200)`）→ 反复发 `0x40+颜色` 等停稳 → 车微调到该物块落在视野中心 `(320,240)`（`0.461mm/px`、0.8 阻尼、±45mm 限幅、12px 容差）→ `turntable_grab()` 固定臂姿抓
- 按键：1=摆臂到识别位+开灯，2=抓当前这只（抓完序号 +1），3=从头按 `GRAB_ORDER` 抓完全部
- 每只抓完调 `adjust_return()`：把这只对中时挪的位移反向补回（累计在 app.c 的 `adjust_dx/dy`），车回到抓这只之前的位置
- 结果读 `g_align_log`（8 个字）：`magic / state(0没看到 1到中心 2挪了车) / color / idx / x×10 / y×10 / errx×10(mm) / erry×10(mm)`

`nailong_stack_block_test` 链接 `app.c` 里的 `stack_block()`，要 ecbridge 在跑（下视相机，UART1/9600，视图坐标 640×480）。测试暂存区码垛微调：第一轮物块压在环上、环内数字被盖住认不出环号，改用 `0x41+颜色` 找第一轮放在 2 号环位的那块，挪车把它对到标定投放像素：

- 顶部 `STACK_REF_COLOR` 是第一轮放在 2 号环位上的颜色（任务码口径），默认 1（红）；`STACK_TGT_X/Y = 316/238`（= 环对中投放点 `(632,476)@1280×960` / 2）；`STACK_PX_TO_MM = 1.1806`、`STACK_ALIGN_TOL = 12px`、`STACK_STEP_GAIN = 0.8`、`STACK_STEP_MAX_MM = 45`、`STACK_SIGN_X/Y`
- 上电先 `do_pose()`：`move_all1(-120, 1000, 200, 0, 1000, 200, 200, 13)` + `gripper_open()` + 开补光灯 + 等 800ms
- 每按一次开关一步（`g_arm_step` 1~9）：`do_align`（先摆回识别位，再反复发 `0x40+STACK_REF_COLOR` 对到目标像素，最多 12 轮）→ `do_close` + `stack_block(1)` → `do_close` + `stack_block(2)` → `do_close` + `stack_block(3)` → `do_return`（`adjust_return()` 把对中挪的位移反向走回去）→ `do_pose`，循环
- `stack_block` 自己只在末尾松爪，夹紧要单独 `do_close`（按之前把物块塞进爪里）
- 结果读 `g_stack_log`（8 个字）：`magic(0x5354414B "STAK") / state(0没看到 1进容差 2挪了车 3超轮数) / color / x×10 / y×10 / errx×10(mm) / erry×10(mm)`

`nailong_start_test` 只测 PC9 启动键短按（50~999 ms → 0）/长按（≥1000 ms → 1），松手后才输出，上电已按住那次不计：

- 板子上烧 `flash_start_test`，按一次键后跑 `Test/read_start.sh` 用 DAPLink 读 `g_start_log` 打印累计结果（别按住键时读，读 RAM 会 halt、SysTick 停）
- `g_start_log.results[16]` 循环存最近 16 条，`magic = 0x53544152`("STAR") 表示固件已初始化

`nailong_disp_complete_test` 只使用 SysTick 和 USART6，不启动底盘或机械臂。上电检查字高和边界，显示示例任务码 2 秒后启动与比赛相同的异步发送。调试器中 `g_disp_test` 应从 `TASK_SHOWN` 经 `DRAWING` 变为 `SENT`。可直接在屏上核对两行内容，并用尺测量汉字和数字的笔画高度。

## 比赛路线

`app_run()` 出发前发 `0x37` 向树莓派 ecbridge 要路线号（1~6，2s 超时或非法按路线 1），
`route_select()` 取出对应 `MissionRoute`。每条路线固定 8 段：
`to_qr → to_raw_1 → to_process_1 → to_storage_1 → to_raw_2 → to_process_2 → to_storage_2 → to_home`，
每段跑完后插对应任务（扫码 / 抓块 / 粗加工 / 暂存 / 码垛），路线数据在 `App/route.c`。
ecbridge 启动用 `--route N` 指定路线。

## 目录

| 目录 | 谁生成 | 内容 |
|---|---|---|
| `nailong_stm32_hal.ioc` | 手写/CubeMX | 引脚、时钟、外设参数（唯一配置源） |
| `Core/`、`Drivers/`、`cmake/` | CubeMX | 生成代码 + HAL 1.7.13 + 工具链 |
| `App/` | 我们 | `app.c`（比赛流程 `app_run()`）、`app_irq.c`（HAL 回调里挂业务）、`Serial.c`（USART1 帧收发）、`can_ZDT/`（Emm_V5 步进电机）、`Hardware/`（PID/舵机/开关）、`imu/`（USART2 陀螺仪）、`disp/`（USART6 串口屏）、`board_hal.h`（`u8/u16` 别名） |

## 执行器分配

| 执行器 | 总线 / 通道 | 编号 | 驱动代码 |
|---|---|---|---|
| 四个麦轮 | CAN | 电机 1~4 | `can_ZDT/nailong_move.c` |
| 升降 | CAN | 电机 5 | `lift_control()` |
| 平推（前后伸缩） | CAN | 电机 6 | `push_control()` |
| 夹爪 | TIM2_CH2 / PA1 | 270° 舵机 | `Servo_SetAngle_Gripper()` |
| 物块平台 | TIM2_CH3 / PA2 | 270° 舵机 | `Servo_SetAngle_BlockPlatform()` |
| 圆台 | TIM2_CH4 / PA3 | 360° 舵机 | `Servo_SetAngle_Turntable()` |

舵机角度 → 脉宽：270° 舵机 `Angle/270*2000+500`（us），360° 舵机 `Angle/360*2000+500`。
定时器 TIM2 = 1 MHz 计数、周期 20 ms。插值更新在 `PWM_PeriodElapsed()`（每 20 ms 一次）。

**上电时 `current_pos` / `current_pos1` 恒为 0**，也就是把"臂在顶、推杆在里"当成初始位，
不会自动回零，必须人工把臂摆到位再上电。

## 车运动

底层速度/位置指令在 `App/can_ZDT/nailong_move.c`，路线用的高层封装在 `App/route.c`，四轮麦克纳姆解算：
`M2=+vx+vy-w`、`M1=-vx+vy+w`、`M3=-vx+vy-w`、`M4=+vx+vy+w`。

| 函数 | 参数 | 行为 |
|---|---|---|
| `car_move(int v_x, int v_y, int w)` | vx 横移、vy 前后、w 自转（都是速度，不是距离） | 速度模式，发完即返回，不等走完。加速度用全局 `a`（默认 230，`set_accel()` 改） |
| `car_move_distance_x(float x)` | x：要走的距离(mm)，正负定方向 | 位置模式，脉冲数 `|x|×10.5`，速度 `car_move_speed`(默认 50)、加速度 `a1`(默认 70)。四条位置指令发完发同步启动，**不等走完** |
| `car_move_distance_y(float y)` | y：距离(mm) | 同上，脉冲数 `|y|×10.3` |
| `car_move_delay(float distance, uint16_t a, uint16_t speed, uint8_t direct)` | direct 0=x 轴(10.5)、1=y 轴(10.3) | 只估算时间并 delay，返回 ms。加速度传 0 会按 256 处理 |
| `car_move_xy(float dx_mm, float dy_mm)` | 横向 / 前后位移(mm) | `route.c`。`PID_move` 速度模式，IMU 保航向，距离按 `MM_PER_RPM_S` 估时间（开环） |
| `car_spin(float angle_deg)` | 相对转角(°，正 = w>0) | `route.c`。位置模式脉冲 + 读 IMU 补最多 3 轮，`pulses_per_deg` 自适应 |
| `route_step(const RouteStep* s)` | 一步：dx / dy / turn | 先平移停 300ms，再转向 |
| `route_run(const RouteSegment* seg)` | 一段路线 | 依次 `route_step`，步间停 200ms |
| `set_accel(int a_in)` | — | 改 `car_move()` 用的加速度 |
| `set_speed_accel(int a, int speed)` | — | 改 `car_move_distance_*` 用的加速度 `a1` 和速度 `car_move_speed` |

为什么不直接等：Emm_V5 位置模式要发四条 CAN 指令再发同步启动，指令之间有 5 ms 间隔防覆盖，
所以时间得自己算。`car_move_delay` 就是这套估算，用梯形/三角形速度曲线分两段算。

## 航向闭环排查

主流程（`app_run`）的路线段走 `route.c` 的 `car_spin` / `car_move_xy`：
平移是 PID 速度模式 + IMU 保航向，转向是位置脉冲 + IMU 补 3 轮。
视觉对位（`car_move_distance`）仍是电机位置模式、不进航向闭环；
`PID_move(0, 0, 0, 1000, <绝对角度>, 4)` 才是速度环绝对转向。

2026-12-10 修复了 USART2 单字节接收回调没有重新挂接下一字节的问题，
并取消 PID 段间关闭 IMU 接收的做法。现在 USART2 全程接收，PID 在参数和状态
初始化完成后才启动 TIM4，每段清除积分、重新建立微分初值；角度微分也做 ±180° 环绕处理。
零距离位置指令直接返回，避免视觉微调传入 0 时除以零。

调试器重点观察：

- `imu_angle_count`：每个校验通过、含 Yaw 的帧加 1，静止时也应持续增加。
- `imu_angle_tick`：最后一帧有效航向的 HAL 毫秒时间。航向输出建议至少 10 Hz，
  否则 50 ms 控制周期可能频繁使用旧值；保护阈值为 `pid.c` 中的 `IMU_YAW_TIMEOUT_MS`（250 ms）。
  `app_run()` 启动时用 `WitWriteReg(RRATE, RRATE_100HZ)` 把 IMU 从出厂 10Hz 提到 100Hz
  （`Test/test_move.c` 的 `imu_set_rate()` 同款）：10Hz 下 `car_spin()` 开头 30ms 活性检查
  几乎每次都判没帧直接 `return 999` 跳过转向，`wait_still()` 的 60ms 停稳窗口也会误判。
- `sReg[0x3f]`：实时原始 Yaw，换算角度为 `sReg[0x3f] * 180 / 32768`。
  `fAngle[2]`、`feedbackValue` 在 PID 执行时刷新，静止等待阶段不要仅凭它们判断串口是否收数。
- `pid_imu_fault`：进入 PID 时没有有效航向，或 PID 运行中航向帧超时，置 1、
  停四轮、关闭 TIM4 并闪灯锁住主流程；需要复位重新运行，避免后续位置指令继续行驶。

实车先在静止时手动转动车身，确认原始 Yaw 连续变化；再低速验证正的旋转指令
使 Yaw 增大、目标误差减小。旋转方向与 IMU 安装方向必须实测确认，当前修复没有更改方向约定。
若航向帧正常而负载下仍偏转，再对照四轮方向、轮子安装和电机堵转状态排查。

## 臂（平推 + 升降 + 圆台）

`move_all` / `move_all1` 在 `App/Hardware/PWM.c`，`push_control` / `lift_control` 在 `nailong_move.c`。

```
move_all(target_pos, speed, accel, target_pos1, speed1, accel1, target, turntable_speed)
           ↑平推mm    ↑无效  ↑被改成230  ↑升降mm    ↑被改成2000 ↑被改成240  ↑圆台角度  ↑完全没用
```

| 参数 | 单位 / 范围 | 实际生效的值 |
|---|---|---|
| 1 `target_pos` | 平推 mm，**-122 ~ 65** | 原样传给 `push_control`，越界进 `while(1)` 卡死 |
| 2 `speed` | rpm | 原样用 |
| 3 `accel` | rpm | **函数体改成 230**，传什么都被覆盖 |
| 4 `target_pos1` | 升降 mm，**0 ~ 135** | >135 夹到 135，<0 进 `while(1)` 卡死 |
| 5 `speed1` | rpm | **函数体改成 2000** |
| 6 `accel1` | rpm | **函数体改成 240** |
| 7 `target` | 圆台角度（度，0~360） | 原样用，走 `turntable_set_angle` |
| 8 `turntable_speed` | — | **没用**，圆台时间按角度差分档估（28°以内最慢 120ms/13°，250°以上最快 50ms/13°） |

| 函数 | 区别 |
|---|---|
| `move_all(...)` | 三个动作一起下发，阻塞等 `max(平推时间, 升降时间, 圆台时间)`，返回这个毫秒数 |
| `move_all1(...)` | 一模一样但**不等待**，发完立即返回；返回值同样是估算毫秒数（全工程没人接） |

三条指令都是"发完就走"：`push_control`/`lift_control` 里调 `lift_move_delay()` 只算时间、
内部的 `delay_ms1` 是注释掉的，`turntable_set_angle()` 的 `while(moving_flag)` 也是注释掉的。
所以 `move_all` 末尾那句 `delay_ms1` 是唯一真在等的地方。`move_all1` 后面必须紧跟一个真阻塞的
动作（`gripper_open`、`PID_move`、`car_move*`），否则下一条 `move_all` 会在臂还没到位时把它覆盖掉。
想让它等就是 `delay_ms1(move_all1(...));`。

| 底层函数 | 参数 | 说明 |
|---|---|---|
| `push_control(float target_pos, uint16_t speed, uint8_t accel)` | 目标 mm / 速度 / 加速度 | CAN ID 6。25.465 脉冲/mm，相对 `current_pos`（上电 0）。范围 -122~65，越界 `while(1)`。返回估算 ms |
| `lift_control(int target_pos, uint16_t speed, uint8_t accel)` | 目标 mm / 速度 / 加速度 | CAN ID 5。80 脉冲/mm，相对 `current_pos1`。范围 0~135，<0 `while(1)`。返回估算 ms |
| `push_reset(void)` | — | = `push_control(0.0f, 1000, 200)` |

## 舵机

| 函数 | 参数 | 说明 |
|---|---|---|
| `turntable_set_angle(float target, float time)` | 目标角(度) / 插值时长(ms) | 内部先 `-7.9` 补偿，`<25.8°` 一律夹到 25.8。**不阻塞**，靠 `move_all` 的 delay 兜 |
| `gripper_set_angle(float target_abs, float time)` | 目标角(度) / 插值时长(ms) | 内部先 `-1.0` 补偿。**阻塞**，等 `moving_flag` 清零再返回 |
| `gripper_open(void)` | — | `gripper_set_angle(45, 300)` |
| `gripper_close(void)` | — | `gripper_set_angle(0, 1300)`。角度再往小调会顶住，别调 |
| `block_platform_set_angle(float target_abs, float time)` | 目标角(度) / 插值时长(ms) | 270° 舵机，无补偿，不阻塞 |
| `block_platform_set_slot(int pos)` | 1/2/3 | 三个料位：`34.0°` / `153.0°` / `270.0°`（= 34 + 119、再 + 117），时长固定 300ms |

角度是绝对角，插值走五次平滑曲线（`6t⁵-15t⁴+10t³`），20 ms 一步。
舵机上电初值在 `PWM.c` 第 18~20 行：圆台 60.84°、夹爪 2.7°、平台 20.0°。

## 高层动作（`App/app.c`）

这些函数内部就是几条 `move_all` + 开合爪，参数全部写死在函数体里，改臂姿直接改这里。

| 函数 | 参数 | 行为 |
|---|---|---|
| `turntable_grab(void)` | — | 圆盘抓取固定臂姿一整套：张爪 → 下探夹 → 抬走 → 松爪 |
| `place_ring(uint8_t ring_no)` | 靶号 1~3 | 分派到 `place_ring1/2/3`，把夹着的块放到对应色环 |
| `pick_ring(uint8_t ring_no)` | 靶号 1~3 | 分派到 `pick_ring1/2/3`，从色环把块拿起来放到物块平台 |
| `stack_block(uint8_t task)` | 靶号 1~3 | 码垛，叠到那一摞上面 |
| `arm_to_recog(float tt)` | 圆台角，第一轮 200 / 第二轮 278 | 退回识别位：先 `-50` 缩杆再 `60` 伸到识别位，升降 0。相机装在爪子上，不回位看不到料盘 |
| `arm_home(void)` | — | 上电复位：张爪 + 圆台回 77.4°。升降和推杆不动（要人工摆） |
| `arm_reset(void)` | — | 收尾：等开关 → 张爪 → `move_all(0, ..., 68.4)` → 平台回 28° → 开 IMU 中断 → `while(1)` 停机 |
| `wait_vision_reply(uint8_t message, uint16_t time)` | opcode / 超时(ms)，0 = 一直等 | 发单字节 opcode 等回帧：收到返回 1，超时返回 0 并把 `Serial_RxPacket[8]` 置 `'0'`（当过旧坐标作废）；不判回帧内容。调用点：`align_ring2_to_drop` 超时直接退出对中，`0x30` 超时把第二批任务码清 0，`0x35` 忽略返回值 |
| `solve_block_offset(uint8_t task_choose, float distance, uint8_t color)` | 0x01 转盘 / 0x02 码垛；块高 mm；颜色 | 由回帧像素算车要走的位移，写全局 `direct_x` / `direct_y` |
| `solve_ring_offset(void)` | — | 由环心像素（1280×960）算位移，写 `direct_x` / `direct_y`；没看到（第 9 位 `'0'`）由调用方判 |
| `align_ring2_to_drop(void)` | — | 固定发 `0x52` 问 2 号环，反复挪车直到 `\|direct_x\|`、`\|direct_y\|` ≤ `RING_ALIGN_TOL`(5mm)；没看到左右交替探 15mm；最多 12 次 / 20s |
| `align_block_to_center(uint8_t color)` | 颜色号 1~6 | 反复发 `0x40+color` 等物块停稳，挪车把块心对到视野中心 `(320,240)`；`0.461mm/px`、0.8 阻尼、±45mm 限幅、12px 容差，进容差返回 |
| `align_stack_to_drop(void)` | — | 码垛前微调：由 `color_on_ring2()` 查第一轮放在 2 号环位上的颜色，反复发 `0x40+颜色` 把该物块对到投放像素 `(316,238)`；先等 800ms，最多 12 轮，参数 `STACK_*` 同 `Test/stack_block_test.c` |
| `ring_of_color(uint8_t color)` | 颜色号 1~6 | 反查它第一轮被放到几号环，返回靶号 1~3 |

圆盘抓取的入口：`align_block_to_center(color)` → `grab_at_position()` → `turntable_grab()`（无参，固定臂姿）。
抓取前不再判定 p1/p2/p3（`GRAB_POS_X/Y`、`wait_block_position`、`block_position` 已删），
车把目标颜色物块拉到视野中心后直接按固定臂姿抓。微调只修平移、不转向。
`align_block_to_center` 的常量在 `app.c` 顶部：`GRAB_VIEW_CX/CY = 320/240`、`GRAB_PX_TO_MM = 0.461`、
`GRAB_ALIGN_TOL_PX = 12`、`GRAB_STEP_GAIN = 0.8`、`GRAB_STEP_MAX_MM = 45`、`GRAB_ALIGN_SIGN_X/Y`（方向不对改符号）。

色环定标在 `app.c` 顶部：统一 1280×960，`RING_CENTER_X/Y = 632 / 476`、
`RING_PX_TO_MM = 0.5902778`（由原 640×480 的 316/238、1.1805555 换算），对中容差 `RING_ALIGN_TOL = 5mm`。
`place_ring1/2/3` 的圆台角 236/200/164（= 200±36）以“2 号环对中标定投放点、圆台 200”为基准，
所以不管这次放几号环，车都只对 2 号环。

码垛（第二轮 `to_storage_2`）的微调是 `align_stack_to_drop()`：此时第一轮物块已经压在环上，
环内数字被盖住，`0x51~0x53` 的 digitdet 认不出环号，所以不用环、用 `0x41..0x46` 找
“第一轮压在 2 号环位上的那块”（颜色由 `color_on_ring2()` 从 `task[0..2]` + `task[3..5]` 反查，
查不到返回 0 直接跳过），把它对到 640×480 视图里的投放像素 `STACK_TGT_X/Y = 316/238`
（= `RING_CENTER (632,476)@1280×960` / 2），车位就和第一轮对齐环2后一致，
后面 `stack_block(1~3)` 的臂姿不用改。常量在 `align_stack_to_drop()` 上方：
`STACK_PX_TO_MM = 1.1806`、`STACK_ALIGN_TOL = 12`、`STACK_STEP_GAIN = 0.8`、
`STACK_STEP_MAX_MM = 45`、`STACK_SIGN_X/Y`、`STACK_MAX_ROUNDS = 12`。
ecbridge 收到 `0x4x` 会自动切到 GRAB 模式，码垛前不需要先发 `0x5x`。

### 微调累计 / 反向补偿

路线是相对开环的，视觉微调把车挪走后不补回，后面所有 route 段落点都会带着偏移（回启停区也回不准）。
三处视觉微调（`align_block_to_center` / `align_ring2_to_drop` / `align_stack_to_drop`）里的挪车统一走
`car_adjust_move(x, y, a, speed)`，把每步位移累加到全局 `adjust_dx` / `adjust_dy`（mm）；
每个区域干完、进下一段 `route_run` 之前调 `adjust_return()`，用 `car_move_distance(-adjust_dx, -adjust_dy, 130, 100)`
反向走回去并清零（`|dx|`、`|dy|` 都 < 1mm 就不走）。调用点 6 处：两轮圆盘区后、两轮粗加工区后、
第一轮暂存区后、码垛后。注意记的是**下发的位移**，实际打滑没走够的部分补不回来。

三个涉及微调的测试也共用这套：`nailong_ring_place_test`、`nailong_stack_block_test` 在 `ACTIONS` 里插了一步 `do_return`（调 `adjust_return()`），`nailong_grab_recognize_test` 每只抓完调一次；测试里自己实现的 `align_round()` 用 `extern float adjust_dx, adjust_dy` 直接累加到 app.c 的这套变量上。

## 串口协议（USART1 → 树莓派）

USART1 = 板载 CH340（Type-C `USB UART`）→ 树莓派 `/dev/ttyUSB0`，**9600 8N1**，无流控。

### 电控 → 视觉：单字节 opcode

| opcode | 语义 |
|---|---|
| `0x31` `'1'` | 要第一局任务码（组1 抓取顺序 + 组2 放置顺序） |
| `0x30` `'0'` | 要第二局任务码（组3 + 组4） |
| `0x41..0x46` | 查颜色 1~6 的物块位置 |
| `0x51..0x53` | 查第 1/2/3 号圆环位置 |
| `0x35` `0x36` `0x62` `0x63` | 就绪 / 停稳确认，回帧内容不看 |
| `0x72` `'r'` | 重启视觉（按键中断里发） |

### 视觉 → 电控：11 字节定长帧

```
0xFF | payload[9] | 0xFE
```

payload 有两种：

**坐标帧**（查物块 / 查圆环的回帧）

```
payload[0..3]  x 坐标，4 位 ASCII 十进制
payload[4..7]  y 坐标，4 位 ASCII 十进制
payload[8]     颜色号 / 环号，'1'..'6'；'0' 表示没看到或还没停稳
```

例：`FF '0''3''4''5' '1''2''3''2' '2' FE` → x=345, y=1232, 标志 2。

**任务码帧**

```
payload[0..2]  组1(或组3) 3 位 ASCII
payload[3]     '+'，电控解析时跳过
payload[4..6]  组2(或组4) 3 位 ASCII
payload[7..8]  填充，不看
```

`app_run()` 只取 `[0][1][2]` 和 `[4][5][6]`，第 3 位必须是 1 个字符，否则错位。

帧长固定 11 字节，9600 下约 11.5 ms；所以问询之间至少留 20 ms 以上，
`align_block_to_center()` 里用 120 ms（视觉 25 ms 一帧，问太密没意义）。

### 收发实现

`App/Serial.c`：接收用状态机（等 0xFF → 收 9 字节 → 等 0xFE），收满置 `Serial_RxFlag`，
同时记 `Serial_RxTick`，保留作接收时间记录。发送只有 `Serial_SendByte()` 一个字节一个字节发。

`Serial_SendPacket()` 是 7 字节旧格式（`FF + 7 + FE`），**全工程没有调用点**，留着不影响。

## ecbridge（视觉侧桥接进程）

独立 CMake 工程，在 `/mnt/data/NUETIAC2027/ecbridge`，**不在本仓库**。跑在树莓派上，
直接编 `NUETIAC` / `position` / `digitdet` / `qrscan` 四个项目的源码，所以它和这四个目录
必须一起改、一起同步。

```bash
cmake -S . -B build && cmake --build build
./build/ecbridge --serial /dev/ttyUSB0 --route 1   # 默认 --camera "USB Camera"、--qrcam "nozzle"；--route N 指定比赛路线 1~6
```

职责就一个：读一个字节 opcode，决定去哪个相机、查缓存还是跑检测，然后回 11 字节帧。

| opcode | 谁个程序跑 | 回什么 |
|---|---|---|
| `'1'` / `'0'` | qrscan（只开局扫一次，12 位缓存） | 任务码帧 |
| `0x41..0x46` | NUETIAC + tracker | 坐标帧，第 9 字节回颜色号；没停稳回 `000000000` |
| `0x51..0x53` | position + digitdet | 坐标帧，第 9 字节回环号 |
| `0x35/0x36/0x62/0x63` | 不干活 | `FF "987654321" FE` |
| `0x37` | 不干活，回 `--route N` 的路线号 | `FF "N00000000" FE` |
| `0x72` | 清缓存、清跟踪 | `FF "987654321" FE` |

颜色编号有两套：**任务码口径** 1红 2黄 3蓝 4绿 5黑 6浅蓝（本固件用这套）；
视觉内部 `$` 帧用 0红 1黄 2绿 3浅蓝 4深蓝 5黑。换算在 `ecbridge/include/colors.hpp`。

两个相机：`nozzle` 专供 qrscan（开局扫一次），`USB Camera` 供 NUETIAC + position。
没码时 `ensureCode` 没有总超时，会在"扫码中"一直卡住，只能用 `0x72` 打断。

## 显示

使用之前独立 `F407_TJC_Screen_Debug` 工程的 **TJC 480×272 串口屏七段数码管绘图方式**：
通过 `cls`、`fill` 直接画图，**不依赖屏内 `t0` 控件或字库，无需另烧屏幕界面**。
USART6，8N1。**PC6（TX）接屏幕 RX，PC7（RX）接屏幕 TX，共地**。开机和任务码采用轮询，返程完成页使用发送中断。

`MX_USART6_UART_Init()` 在 `main()` 中初始化串口。
`disp_init()` 等屏幕启动2秒，轮询 `connect` 回传探测当前波特率，兼容旧视频程序留下的115200/921600等临时速率。
无回传时按原来的9600发送；这时主控和屏幕一起断电重启，可恢复屏幕掉电保存的速率。
探测最多约7秒，之后尝试唤醒屏幕、恢复亮度并画出两行 `---+---` 占位符。

扫码后先后收齐 `'1'`、`'0'` 返回的两帧，将四组任务码按原顺序同屏显示，例如：

```text
123+312
456+123
```

上行为组1+组2，下行为组3+组4；白色数字、青色加号、黑色背景。
每条绘图命令以三个二进制 `0xFF` 结束，不发送字符串结尾的 `NUL`。
组1/3为抓取颜色1~6，组2/4为放置环号1~3；显示函数拒绝越界数字。
9600 波特率下任务码画面发送约需 2 秒。
OLED 的初始化、刷新和 PF0/PF1 配置已停用；旧 SSD1306/绘图源码保留，但不参与编译。

排查空屏时先看上电占位符：有占位符而没有任务数字时，检查两帧任务码是否收齐且在合法范围。
调试器可观察 `g_disp.baud`、`connection_confirmed`、`task_valid`、`task_drawn`、`tx_failures`。
`connection_confirmed=1` 表示收到过屏幕握手；`task_drawn=1` 只表示主控发送完成，不证明屏幕已执行绘图。
若原屏演示脚本主动重绘，可能覆盖临时画面；`ref_stop` 不能保证停止所有未知屏内脚本。

### 返程完成页

最后一次码垛及姿态调整结束后，四条路线都在 `route_run(&rt->to_home)` 前调用一次 `disp_complete_start()`。两项次数固定为 12。

```text
抓取完成次数：12
放置完成次数：12
```

SysTick 到时挂起 USART6 中断。USART6 以优先级 (3, 3) 逐帧发送，收到发送完成回调后才推进笔画。先唤醒、恢复亮度、暂停刷新，再发送 316 条 `fill`。帧间至少留 3 ms，9600 波特率下预计约 9.5 秒。返程和 `arm_reset()` 都无需轮询或等待绘制。重复启动无效，直至复位。

在调试器中查看 `g_disp_complete`。状态 `state` 依次为 `IDLE`、`WAIT`（等下一帧）、`TX`（正在发送，和 `WAIT` 交替）、`SENT`（最后一帧已发出）。`commands_sent` 只计已发完的绘图帧。`finished_ms - started_ms` 是主控耗时。单帧超过 500 ms 仍未完成或发生发送错误时，本次显示进入 `FAILED`，可查 `tx_failures`、`last_status` 和 `uart_error`。这些状态无法确认屏幕已显示，断开屏幕时主控也可能发完所有帧。

## 已知的坑
- **`move_all` 会覆盖你传进去的第 3、5、6 参**（230 / 2000 / 240），第 8 参完全没用。想改平推加速度只能改 `push_control` 的调用点或者函数体。
- **平推 `-122~65`、升降 `0~135` 越界直接进 `while(1)`**，现象是臂不动、串口不再响应，不报错。调臂姿参数前需要先把所有 `move_all` 的第 1、4 参扫一遍。（2026.11.30发现）
- **中断归 Cube**：`Core/Src/stm32f4xx_it.c` 是 Cube 生成的（`USART1_IRQHandler` → `HAL_UART_IRQHandler` 等），业务挂在 `App/app_irq.c` 的 `HAL_TIM_PeriodElapsedCallback` / `HAL_GPIO_EXTI_Callback`，UART 靠在 `HAL_UART_RxCpltCallback` 里重开接收（**不重开就只收一个字节**），`HAL_UART_ErrorCallback` 里清 ORE 再重开。
- **不要在 CubeMX 里 GENERATE 到别的目录**：`App/` 不会被覆盖，但 `Core/Src/main.c` 的 `app_run()` 调用写在 USER CODE 段里，重新生成会保留；如果哪天那行丢了，固件会跑到 `MX_*_Init` 之后空转。
