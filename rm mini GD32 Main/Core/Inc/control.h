#ifndef CONTROL_H
#define CONTROL_H

#include <stdbool.h>
#include "ibus.h"

#define WHEEL_COUNT 4U
#define COMMAND_SIZE 32U

typedef struct
{
    uint16_t channels[IBUS_CHANNEL_COUNT];
    uint32_t lastFrameMs;
    uint32_t frames;
} RadioSample;

typedef struct
{
    uint16_t encoderCount;
    int32_t deltaCount;
    float rpm;
    float targetRpm;
    float error;
    float out;
} Wheel;

typedef struct
{
    float Kp;
    float Ki;
    float Kd;
} PIDConfig;

extern volatile Wheel wheels[WHEEL_COUNT];
extern volatile PIDConfig pidConfig[WHEEL_COUNT];
extern volatile float LimitRpm, LimitOUT;
extern volatile float servo1UpDownTargetAngle, servo2OpenCloseTargetAngle;
extern volatile bool StopImmediatestate, servoReady, frameFresh;

void ControlInit(uint32_t nowMs, const uint16_t counts[WHEEL_COUNT]);
bool ControlStep(uint32_t nowMs, const RadioSample *rx, const uint16_t counts[WHEEL_COUNT]);
void ControlStopDrive(void);
bool MotorCommand(char command[COMMAND_SIZE]);
uint16_t ServoCompare(float angle);

#endif
