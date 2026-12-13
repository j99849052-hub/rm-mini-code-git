#ifndef BOARD_H
#define BOARD_H

#include "control.h"

extern volatile uint32_t uwTick;
extern volatile uint32_t motorTxErrors;

void BoardInit(void);
uint32_t BoardSample(RadioSample *rx, uint16_t counts[WHEEL_COUNT]);
bool BoardSend(const char *command);
void BoardServos(uint16_t lift, uint16_t grip);
void BoardIdle(uint32_t nowMs);

#endif
