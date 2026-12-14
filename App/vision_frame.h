#ifndef NAILONG_VISION_FRAME_H
#define NAILONG_VISION_FRAME_H

#include <stdint.h>
#include <string.h>

enum { VISION_PAYLOAD_SIZE = 9 };

typedef struct {
    uint8_t bytes[VISION_PAYLOAD_SIZE + 2];
    uint8_t count;
} VisionFrame;

/* 只在收到完整的 FF + 9 字节 + FE 后更新输出。填充字节也可能是 FF。 */
static inline uint8_t vision_frame_push(VisionFrame* frame, uint8_t byte, uint8_t* payload) {
    if (frame->count == 0 && byte != 0xFF)
        return 0;
    frame->bytes[frame->count++] = byte;
    if (frame->count < sizeof(frame->bytes))
        return 0;

    if (byte == 0xFE) {
        memcpy(payload, frame->bytes + 1, VISION_PAYLOAD_SIZE);
        frame->count = 0;
        return 1;
    }

    /* 丢字节或帧尾损坏，保留已经收到的下一帧前缀。 */
    uint8_t skip = 1;
    while (skip < frame->count && frame->bytes[skip] != 0xFF)
        ++skip;
    frame->count -= skip;
    if (frame->count)
        memmove(frame->bytes, frame->bytes + skip, frame->count);
    return 0;
}

#endif
