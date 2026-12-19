# 独立测试固件（不编 App/app.c 的主流程 app_run）：
#   nailong_move_test       车移动/路线测试，入口 test_move.c
#   nailong_pick_place_test 夹取动作测试，入口 pick_place_test.c
#   nailong_ring_place_test 色环对中/放置测试，入口 ring_place_test.c（要视觉）
#   nailong_grab_recognize_test 圆盘识别位物块微调测试，入口 grab_recognize_test.c（要视觉）
#   nailong_stack_block_test 码垛微调+码垛测试，入口 stack_block_test.c（要视觉）
#   nailong_start_test      启动键 PC9 长短按测试，入口 start.c
#   nailong_disp_complete_test 串口屏任务完成页测试，入口 disp_complete_test.c
# cmake --preset Test
# cmake --build build/Test --target nailong_move_test
# cmake --build build/Test --target nailong_pick_place_test
# cmake --build build/Test --target nailong_ring_place_test
# cmake --build build/Test --target nailong_grab_recognize_test
# cmake --build build/Test --target nailong_stack_block_test
# cmake --build build/Test --target nailong_start_test
# cmake --build build/Test --target nailong_disp_complete_test
# cmake --build build/Test --target flash_test
# cmake --build build/Test --target flash_pick_place_test
# cmake --build build/Test --target flash_ring_place_test
# cmake --build build/Test --target flash_grab_recognize_test
# cmake --build build/Test --target flash_stack_block_test
# cmake --build build/Test --target flash_start_test
# cmake --build build/Test --target flash_disp_complete_test

set(TEST_ROOT ${CMAKE_SOURCE_DIR})
set(TEST_APP ${TEST_ROOT}/App)

set(TEST_COMMON_SOURCES
    ${TEST_ROOT}/startup_stm32f407xx.s
    ${TEST_ROOT}/Core/Src/gpio.c
    ${TEST_ROOT}/Core/Src/tim.c
    ${TEST_ROOT}/Core/Src/usart.c
    ${TEST_ROOT}/Core/Src/stm32f4xx_it.c
    ${TEST_ROOT}/Core/Src/stm32f4xx_hal_msp.c
    ${TEST_ROOT}/Core/Src/sysmem.c
    ${TEST_ROOT}/Core/Src/syscalls.c
    ${TEST_APP}/Serial.c
    ${TEST_APP}/disp/disp_complete.c
    ${TEST_APP}/LED.c
    ${TEST_APP}/app_irq.c
    ${TEST_APP}/delay/delay.c
    ${TEST_APP}/sys/sys.c
    ${TEST_APP}/Hardware/PWM.c
    ${TEST_APP}/Hardware/pid.c
    ${TEST_APP}/Hardware/servo.c
    ${TEST_APP}/Hardware/switch_io.c
    ${TEST_APP}/can_ZDT/board.c
    ${TEST_APP}/can_ZDT/can.c
    ${TEST_APP}/can_ZDT/Emm_V5.c
    ${TEST_APP}/can_ZDT/fifo.c
    ${TEST_APP}/can_ZDT/nailong_move.c
    ${TEST_APP}/imu/imu.c
    ${TEST_APP}/imu/timer.c
    ${TEST_APP}/imu/wit_c_sdk.c
)

set(TEST_INCLUDE_DIRS
    ${TEST_APP}
    ${TEST_APP}/delay
    ${TEST_APP}/sys
    ${TEST_APP}/Hardware
    ${TEST_APP}/can_ZDT
    ${TEST_APP}/imu
)

# --- 车移动/路线测试 ---
add_executable(nailong_move_test test_move.c ${TEST_COMMON_SOURCES})
target_include_directories(nailong_move_test PRIVATE ${TEST_INCLUDE_DIRS})
target_link_libraries(nailong_move_test PRIVATE stm32cubemx STM32_Drivers m)

# --- 夹取动作测试（链接 app.c 里的 place_ring/pick_ring/turntable_grab/stack_block）---
add_executable(nailong_pick_place_test
    pick_place_test.c
    ${TEST_COMMON_SOURCES}
    ${TEST_APP}/app.c
    ${TEST_APP}/route.c
    ${TEST_APP}/disp/disp.c
    ${TEST_APP}/time_OLED.c
    ${TEST_APP}/exti.c
)
target_include_directories(nailong_pick_place_test PRIVATE ${TEST_INCLUDE_DIRS} ${TEST_APP}/disp)
target_link_libraries(nailong_pick_place_test PRIVATE stm32cubemx STM32_Drivers m)

# --- 色环对中/放置测试（链接 app.c 里的 align_ring2_to_drop/place_ring/pick_ring）---
add_executable(nailong_ring_place_test
    ring_place_test.c
    ${TEST_COMMON_SOURCES}
    ${TEST_APP}/app.c
    ${TEST_APP}/route.c
    ${TEST_APP}/disp/disp.c
    ${TEST_APP}/time_OLED.c
    ${TEST_APP}/exti.c
)
target_include_directories(nailong_ring_place_test PRIVATE ${TEST_INCLUDE_DIRS} ${TEST_APP}/disp)
target_link_libraries(nailong_ring_place_test PRIVATE stm32cubemx STM32_Drivers m)

# --- 圆盘识别位物块微调+抓取测试（链接 app.c 里的 turntable_grab）---
add_executable(nailong_grab_recognize_test
    grab_recognize_test.c
    ${TEST_COMMON_SOURCES}
    ${TEST_APP}/app.c
    ${TEST_APP}/route.c
    ${TEST_APP}/disp/disp.c
    ${TEST_APP}/time_OLED.c
    ${TEST_APP}/exti.c
)
target_include_directories(nailong_grab_recognize_test PRIVATE ${TEST_INCLUDE_DIRS} ${TEST_APP}/disp)
target_link_libraries(nailong_grab_recognize_test PRIVATE stm32cubemx STM32_Drivers m)

# --- 码垛微调+码垛测试（链接 app.c 里的 stack_block）---
add_executable(nailong_stack_block_test
    stack_block_test.c
    ${TEST_COMMON_SOURCES}
    ${TEST_APP}/app.c
    ${TEST_APP}/route.c
    ${TEST_APP}/disp/disp.c
    ${TEST_APP}/time_OLED.c
    ${TEST_APP}/exti.c
)
target_include_directories(nailong_stack_block_test PRIVATE ${TEST_INCLUDE_DIRS} ${TEST_APP}/disp)
target_link_libraries(nailong_stack_block_test PRIVATE stm32cubemx STM32_Drivers m)

# --- 启动键（PC9）长短按测试：不编 app.c，只要 HAL + switch_io ---
add_executable(nailong_start_test
    start.c
    ${TEST_ROOT}/startup_stm32f407xx.s
    ${TEST_ROOT}/Core/Src/sysmem.c
    ${TEST_ROOT}/Core/Src/syscalls.c
    ${TEST_ROOT}/Core/Src/stm32f4xx_hal_msp.c
    ${TEST_APP}/Hardware/switch_io.c
)
target_include_directories(nailong_start_test PRIVATE ${TEST_INCLUDE_DIRS})
target_link_libraries(nailong_start_test PRIVATE stm32cubemx STM32_Drivers m)

# --- 串口屏完成页：只启动 SysTick 和 USART6，不初始化底盘和机械臂 ---
add_executable(nailong_disp_complete_test
    disp_complete_test.c
    ${TEST_ROOT}/startup_stm32f407xx.s
    ${TEST_ROOT}/Core/Src/sysmem.c
    ${TEST_ROOT}/Core/Src/syscalls.c
    ${TEST_ROOT}/Core/Src/stm32f4xx_hal_msp.c
    ${TEST_ROOT}/Core/Src/usart.c
    ${TEST_APP}/disp/disp.c
    ${TEST_APP}/disp/disp_complete.c
)
target_include_directories(nailong_disp_complete_test PRIVATE ${TEST_APP}/disp)
target_link_libraries(nailong_disp_complete_test PRIVATE stm32cubemx STM32_Drivers m)

foreach(target nailong_move_test nailong_pick_place_test nailong_ring_place_test
               nailong_grab_recognize_test nailong_stack_block_test nailong_start_test
               nailong_disp_complete_test)
    add_custom_command(TARGET ${target} POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O ihex   $<TARGET_FILE:${target}>
                ${CMAKE_BINARY_DIR}/${target}.hex
        COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${target}>
                ${CMAKE_BINARY_DIR}/${target}.bin
        COMMENT "objcopy -> ${target}.hex/.bin"
    )
endforeach()

if(OPENOCD_EXE)
    add_custom_target(flash_test
        COMMAND "${OPENOCD_EXE}" ${OPENOCD_SCRIPT_ARGS} -f "${OPENOCD_INTERFACE}"
                -c "transport select swd" -f target/stm32f4x.cfg
                -c "adapter speed 1000"
                -c "program {$<TARGET_FILE:nailong_move_test>} verify reset exit"
        DEPENDS nailong_move_test
        WORKING_DIRECTORY "${CMAKE_BINARY_DIR}"
        VERBATIM
        USES_TERMINAL)
    add_custom_target(flash_pick_place_test
        COMMAND "${OPENOCD_EXE}" ${OPENOCD_SCRIPT_ARGS} -f "${OPENOCD_INTERFACE}"
                -c "transport select swd" -f target/stm32f4x.cfg
                -c "adapter speed 1000"
                -c "program {$<TARGET_FILE:nailong_pick_place_test>} verify reset exit"
        DEPENDS nailong_pick_place_test
        WORKING_DIRECTORY "${CMAKE_BINARY_DIR}"
        VERBATIM
        USES_TERMINAL)
    add_custom_target(flash_ring_place_test
        COMMAND "${OPENOCD_EXE}" ${OPENOCD_SCRIPT_ARGS} -f "${OPENOCD_INTERFACE}"
                -c "transport select swd" -f target/stm32f4x.cfg
                -c "adapter speed 1000"
                -c "program {$<TARGET_FILE:nailong_ring_place_test>} verify reset exit"
        DEPENDS nailong_ring_place_test
        WORKING_DIRECTORY "${CMAKE_BINARY_DIR}"
        VERBATIM
        USES_TERMINAL)
    add_custom_target(flash_grab_recognize_test
        COMMAND "${OPENOCD_EXE}" ${OPENOCD_SCRIPT_ARGS} -f "${OPENOCD_INTERFACE}"
                -c "transport select swd" -f target/stm32f4x.cfg
                -c "adapter speed 1000"
                -c "program {$<TARGET_FILE:nailong_grab_recognize_test>} verify reset exit"
        DEPENDS nailong_grab_recognize_test
        WORKING_DIRECTORY "${CMAKE_BINARY_DIR}"
        VERBATIM
        USES_TERMINAL)
    add_custom_target(flash_stack_block_test
        COMMAND "${OPENOCD_EXE}" ${OPENOCD_SCRIPT_ARGS} -f "${OPENOCD_INTERFACE}"
                -c "transport select swd" -f target/stm32f4x.cfg
                -c "adapter speed 1000"
                -c "program {$<TARGET_FILE:nailong_stack_block_test>} verify reset exit"
        DEPENDS nailong_stack_block_test
        WORKING_DIRECTORY "${CMAKE_BINARY_DIR}"
        VERBATIM
        USES_TERMINAL)
    add_custom_target(flash_start_test
        COMMAND "${OPENOCD_EXE}" ${OPENOCD_SCRIPT_ARGS} -f "${OPENOCD_INTERFACE}"
                -c "transport select swd" -f target/stm32f4x.cfg
                -c "adapter speed 1000"
                -c "program {$<TARGET_FILE:nailong_start_test>} verify reset exit"
        DEPENDS nailong_start_test
        WORKING_DIRECTORY "${CMAKE_BINARY_DIR}"
        VERBATIM
        USES_TERMINAL)
    add_custom_target(flash_disp_complete_test
        COMMAND "${OPENOCD_EXE}" ${OPENOCD_SCRIPT_ARGS} -f "${OPENOCD_INTERFACE}"
                -c "transport select swd" -f target/stm32f4x.cfg
                -c "adapter speed 1000"
                -c "program {$<TARGET_FILE:nailong_disp_complete_test>} verify reset exit"
        DEPENDS nailong_disp_complete_test
        WORKING_DIRECTORY "${CMAKE_BINARY_DIR}"
        VERBATIM
        USES_TERMINAL)
endif()
