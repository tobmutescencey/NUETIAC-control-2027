/* PC 上运行，不链接 STM32 HAL。编译命令见 README。 */
#include "vision_frame.h"
#include "wit_c_sdk.h"
#include <assert.h>

static void test_vision(void) {
    const uint8_t task[] = {0xff, '1', '2', '3', '+', '3', '1', '2', 0xff, 0xff, 0xfe};
    const uint8_t pos[] = {0xff, '0', '3', '4', '5', '1', '2', '3', '2', '2', 0xfe};
    VisionFrame frame = {0};
    uint8_t packet[VISION_PAYLOAD_SIZE] = {0};
    assert(!vision_frame_push(&frame, 0xfe, packet));
    for (size_t i = 0; i < sizeof(task); ++i)
        assert(vision_frame_push(&frame, task[i], packet) == (i == sizeof(task) - 1));
    assert(!memcmp(packet, task + 1, sizeof(packet)));

    /* 在任意位置截断一帧，下一帧到齐前不会改写已发布的数据。 */
    for (size_t cut = 1; cut < sizeof(pos); ++cut) {
        for (size_t i = 0; i < cut; ++i)
            assert(!vision_frame_push(&frame, pos[i], packet));
        for (size_t i = 0; i < sizeof(pos) - 1; ++i)
            assert(!vision_frame_push(&frame, pos[i], packet));
        assert(!memcmp(packet, (cut == 1 ? task : pos) + 1, sizeof(packet)));
        assert(vision_frame_push(&frame, 0xfe, packet));
        assert(!memcmp(packet, pos + 1, sizeof(packet)));
    }
    for (size_t i = 0; i < sizeof(pos) - 1; ++i)
        assert(!vision_frame_push(&frame, pos[i], packet));
    assert(!vision_frame_push(&frame, 0, packet));
    assert(!vision_frame_push(&frame, 0xfe, packet));
}

static unsigned updates;
static void on_registers(uint32_t reg, uint32_t count) {
    assert(count && reg < REGSIZE && count <= REGSIZE - reg);
    ++updates;
}

static void ignore_tx(uint8_t* data, uint32_t count) {
    (void)data;
    (void)count;
}

static void feed(const uint8_t* data, size_t size) {
    for (size_t i = 0; i < size; ++i)
        WitSerialDataIn(data[i]);
}

static void test_imu(void) {
    uint8_t angle[] = {0x55, 0x53, 1, 0, 0xfe, 0xff, 0x34, 0x12, 9, 0, 0xf5};
    assert(WitInit(WIT_PROTOCOL_NORMAL, 0x50) == WIT_HAL_OK);
    assert(WitRegisterCallBack(on_registers) == WIT_HAL_OK);
    assert(WitSerialWriteRegister(ignore_tx) == WIT_HAL_OK);
    WitSerialDataIn(0x77);
    angle[10] ^= 1;
    feed(angle, sizeof(angle));
    assert(updates == 0);
    angle[10] ^= 1;
    for (size_t cut = 1; cut < sizeof(angle); ++cut) {
        updates = 0;
        feed(angle, cut);
        feed(angle, sizeof(angle));
        assert(updates == 2); /* Roll..Yaw 和 VERSION */
        assert(sReg[Roll] == 1 && sReg[Pitch] == -2 && sReg[Yaw] == 0x1234);
    }
    assert(WitReadReg(UINT32_MAX, 2) == WIT_HAL_INVAL);
    assert(WitReadReg(REGSIZE - 1, 1) == WIT_HAL_OK);
    angle[1] = WIT_REGVALUE;
    angle[10] = 0x01;
    feed(angle, sizeof(angle));
    assert(sReg[REGSIZE - 1] == 1);
}

static void test_modbus(void) {
    const uint8_t valid[] = {0x50, 3, 2, 0x12, 0x34, 0x48, 0xff};
    const uint8_t bad_crc[] = {0x50, 3, 2, 0x12, 0x34, 0, 0};
    const uint8_t too_many[] = {0x50, 3, 4, 0x12, 0x34, 0x56, 0x78, 0xc1, 0xc2};
    const uint8_t malformed[] = {0x50, 3, 254, 0x50, 3, 3, 0x50, 3, 0, 0x50, 6, 2};
    uint8_t noise[512] = {0};
    assert(WitInit(WIT_PROTOCOL_MODBUS, 0x50) == WIT_HAL_OK);
    assert(WitReadReg(0, 1) == WIT_HAL_OK);
    updates = 0;
    feed(malformed, sizeof(malformed));
    feed(noise, sizeof(noise));
    feed(bad_crc, sizeof(bad_crc));
    assert(updates == 0);
    assert(WitReadReg(REGSIZE - 1, 1) == WIT_HAL_OK);
    feed(too_many, sizeof(too_many));
    assert(updates == 0);
    feed(valid, sizeof(valid));
    assert(updates == 1 && sReg[REGSIZE - 1] == 0x1234);
}

int main(void) {
    test_vision();
    test_imu();
    test_modbus();
    puts("Vision, IMU and Modbus tests passed.");
    return 0;
}
