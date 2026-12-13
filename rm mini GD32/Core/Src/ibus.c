#include "ibus.h"

volatile uint16_t ibusChannels[IBUS_CHANNEL_COUNT] = {0};
volatile uint32_t ibusValidFrames = 0U;
volatile uint32_t ibusLastValidFrameMs = 0U;

void IbusProcessFrame(const uint8_t *frame, uint32_t size, uint32_t nowMs)
{
    if (size != IBUS_FRAME_SIZE || frame[0] != 0x20U || frame[1] != 0x40U)
    {
        return;
    }

    uint16_t checksum = 0xFFFFU;

    for (uint32_t i = 0U; i < 30U; i++)
    {
        checksum -= frame[i];
    }

    if (checksum != (frame[30] | ((uint16_t)frame[31] << 8)))
    {
        return;
    }

    // Keep the original i-BUS channel order. CH1 is index 0.
    for (uint32_t i = 0U; i < IBUS_CHANNEL_COUNT; i++)
    {
        uint32_t offset = 2U + 2U * i;
        ibusChannels[i] = frame[offset] |
                          ((uint16_t)(frame[offset + 1U] & 0x0FU) << 8);
    }

    ibusLastValidFrameMs = nowMs;
    ibusValidFrames++;
}
