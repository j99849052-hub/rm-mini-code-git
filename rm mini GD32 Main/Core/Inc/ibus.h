#ifndef IBUS_H
#define IBUS_H

#include <stdint.h>

#define IBUS_CHANNEL_COUNT 10U
#define IBUS_FRAME_SIZE    32U

extern volatile uint16_t ibusChannels[IBUS_CHANNEL_COUNT];
extern volatile uint32_t ibusValidFrames;
extern volatile uint32_t ibusLastValidFrameMs;

void IbusProcessFrame(const uint8_t *frame, uint32_t size, uint32_t nowMs);

#endif
