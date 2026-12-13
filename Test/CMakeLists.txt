# 独立车移动测试固件。。。
# cmake --preset Test
# cmake --build build/Test --target nailong_move_test
# cmake --build build/Test --target flash_test

set(TEST_ROOT ${CMAKE_SOURCE_DIR})
set(TEST_APP ${TEST_ROOT}/App)

add_executable(nailong_move_test
    test_move.c
    ${TEST_ROOT}/startup_stm32f407xx.s
    ${TEST_ROOT}/Core/Src/gpio.c
    ${TEST_ROOT}/Core/Src/tim.c
    ${TEST_ROOT}/Core/Src/usart.c
    ${TEST_ROOT}/Core/Src/stm32f4xx_it.c
    ${TEST_ROOT}/Core/Src/stm32f4xx_hal_msp.c
    ${TEST_ROOT}/Core/Src/sysmem.c
    ${TEST_ROOT}/Core/Src/syscalls.c
    ${TEST_APP}/Serial.c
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

target_include_directories(nailong_move_test PRIVATE
    ${TEST_APP}
    ${TEST_APP}/delay
    ${TEST_APP}/sys
    ${TEST_APP}/Hardware
    ${TEST_APP}/can_ZDT
    ${TEST_APP}/imu
)

target_link_libraries(nailong_move_test PRIVATE stm32cubemx STM32_Drivers m)

add_custom_command(TARGET nailong_move_test POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex   $<TARGET_FILE:nailong_move_test>
            ${CMAKE_BINARY_DIR}/nailong_move_test.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:nailong_move_test>
            ${CMAKE_BINARY_DIR}/nailong_move_test.bin
    COMMENT "objcopy -> nailong_move_test.hex/.bin"
)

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
endif()
