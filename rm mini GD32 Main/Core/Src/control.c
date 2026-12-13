#include "control.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

enum
{
    TURN = 0, FORWARD = 2, STRAFE = 3, SW_D = 5, SW_B = 6, SW_C = 7,
    DEAD_ZONE = 20, DRIVE_MS = 100, SERVO_MS = 20, TIMEOUT_MS = 200
};

typedef struct
{
    float integral;
    float previousError;
    bool hasPrevious;
} WheelPidState;

// M1 right rear, M2 right front, M3 left rear, M4 left front.
volatile Wheel wheels[WHEEL_COUNT];
volatile PIDConfig pidConfig[WHEEL_COUNT] =
{
    {1.0f, 0.7f, 0.0f},
    {1.0f, 0.7f, 0.0f},
    {1.0f, 0.7f, 0.0f},
    {1.0f, 0.7f, 0.0f}
};

volatile float LimitRpm = 300.0f;
volatile float LimitOUT = 1800.0f;
volatile float servo1UpDownTargetAngle = 90.0f;
volatile float servo2OpenCloseTargetAngle = 90.0f;
volatile bool StopImmediatestate;  // Original Watch convention: 1 enables drive.
volatile bool servoReady;
volatile bool frameFresh;

static WheelPidState pid[WHEEL_COUNT];
static uint16_t previousCounts[WHEEL_COUNT];
static uint32_t lastDriveMs, lastServoMs;
static bool sawPark;

static bool Near(uint16_t value, int center, int tolerance)
{
    return abs((int)value - center) <= tolerance;
}

static float Clamp(float value, float low, float high)
{
    if (value > high)
    {
        return high;
    }
    if (value < low)
    {
        return low;
    }
    return value;
}

void ControlStopDrive(void)
{
    StopImmediatestate = false;
    sawPark = false;

    for (unsigned i = 0; i < WHEEL_COUNT; ++i)
    {
        pid[i] = (WheelPidState){0};
        wheels[i].targetRpm = 0.0f;
        wheels[i].out = 0.0f;
    }
}

void ControlInit(uint32_t nowMs, const uint16_t counts[WHEEL_COUNT])
{
    ControlStopDrive();
    lastDriveMs = nowMs;
    lastServoMs = nowMs;
    frameFresh = false;
    servoReady = false;
    servo1UpDownTargetAngle = 90.0f;
    servo2OpenCloseTargetAngle = 90.0f;

    for (unsigned i = 0; i < WHEEL_COUNT; ++i)
    {
        previousCounts[i] = counts[i];
        wheels[i] = (Wheel){.encoderCount = counts[i]};
    }
}

static void CheckDriveSwitch(const uint16_t *ch)
{
    bool sticksValid = Near(ch[FORWARD], 1500, 600) &&
                       Near(ch[STRAFE], 1500, 600) &&
                       Near(ch[TURN], 1500, 600);

    if (!frameFresh || !sticksValid || !Near(ch[SW_D], 1000, 100))
    {
        if (StopImmediatestate)
        {
            ControlStopDrive();
        }
        sawPark = frameFresh && sticksValid && Near(ch[SW_D], 2000, 100);
    }
    else if (!StopImmediatestate && sawPark)
    {
        // A non-neutral enable attempt requires returning to park.
        StopImmediatestate = Near(ch[FORWARD], 1500, DEAD_ZONE) &&
                             Near(ch[STRAFE], 1500, DEAD_ZONE) &&
                             Near(ch[TURN], 1500, DEAD_ZONE);
        sawPark = false;
    }
}

static void MixWheels(const uint16_t *ch)
{
    if (!StopImmediatestate)
    {
        return;
    }

    const float limit = LimitRpm;
    float forward = ((float)ch[FORWARD] - 1500.0f) / 500.0f * limit;
    float strafe = ((float)ch[STRAFE] - 1500.0f) / 500.0f * limit;
    float turn = ((float)ch[TURN] - 1500.0f) / 500.0f * limit;
    const float peak = fabsf(forward) + fabsf(strafe) + fabsf(turn);

    // Preserve the original normalization-before-dead-zone order.
    if (peak > limit)
    {
        const float scale = limit / peak;
        forward *= scale;
        strafe *= scale;
        turn *= scale;
    }

    if (Near(ch[FORWARD], 1500, DEAD_ZONE))
    {
        forward = 0.0f;
    }
    if (Near(ch[STRAFE], 1500, DEAD_ZONE))
    {
        strafe = 0.0f;
    }
    if (Near(ch[TURN], 1500, DEAD_ZONE))
    {
        turn = 0.0f;
    }

    wheels[0].targetRpm = forward + strafe - turn;
    wheels[1].targetRpm = forward - strafe - turn;
    wheels[2].targetRpm = forward - strafe + turn;
    wheels[3].targetRpm = forward + strafe + turn;
}

static float WheelPidUpdate(unsigned i, float seconds)
{
    WheelPidState *state = &pid[i];
    const PIDConfig gains = pidConfig[i];
    const float error = wheels[i].error;
    const float limit = LimitOUT;

    if (wheels[i].targetRpm == 0.0f)
    {
        *state = (WheelPidState){0};
        return 0.0f;
    }

    if (gains.Ki <= 0.0f)
    {
        state->integral = 0.0f;
    }
    else if ((wheels[i].out < limit || error < 0.0f) &&
             (wheels[i].out > -limit || error > 0.0f))
    {
        state->integral += error * seconds;
    }

    float rate = 0.0f;
    if (state->hasPrevious)
    {
        rate = (error - state->previousError) / seconds;
    }

    state->previousError = error;
    state->hasPrevious = true;
    return Clamp(gains.Kp * error + gains.Ki * state->integral + gains.Kd * rate,
                 -limit, limit);
}

static void UpdateWheels(const uint16_t *counts, uint32_t deltaMs)
{
    const float countsPerWheel = 2464.0f;

    for (unsigned i = 0; i < WHEEL_COUNT; ++i)
    {
        // Mirror the left encoders, then unwrap the 16-bit timer difference.
        int32_t delta = (i < 2U) ? (uint16_t)(counts[i] - previousCounts[i])
                                 : (uint16_t)(previousCounts[i] - counts[i]);
        if (delta >= 32768)
        {
            delta -= 65536;
        }

        previousCounts[i] = counts[i];
        wheels[i].deltaCount = delta;
        wheels[i].rpm = delta * 60000.0f / (countsPerWheel * deltaMs);
        wheels[i].error = wheels[i].targetRpm - wheels[i].rpm;
        wheels[i].out = WheelPidUpdate(i, deltaMs * 0.001f);
    }
}

static float AdjustAngle(float angle, uint16_t value)
{
    if (Near(value, 1000, 100))
    {
        angle += 0.6f;
    }
    else if (Near(value, 2000, 100))
    {
        angle -= 0.6f;
    }
    return Clamp(angle, 50.0f, 130.0f);
}

uint16_t ServoCompare(float angle)
{
    return (uint16_t)(500.0f + Clamp(angle, 50.0f, 130.0f) / 180.0f * 2000.0f);
}

// True requests a serial command now, including an immediate stop between samples.
bool ControlStep(uint32_t nowMs, const RadioSample *rx, const uint16_t counts[WHEEL_COUNT])
{
    const uint16_t *ch = rx->channels;
    const bool wasDriving = StopImmediatestate;
    frameFresh = rx->frames != 0U && (nowMs - rx->lastFrameMs) < TIMEOUT_MS;
    CheckDriveSwitch(ch);

    if (!frameFresh)
    {
        servoReady = false;
    }
    else if (Near(ch[SW_B], 1500, 100) && Near(ch[SW_C], 1500, 100))
    {
        servoReady = true;
    }

    if ((nowMs - lastServoMs) >= SERVO_MS)
    {
        lastServoMs = nowMs;
        if (servoReady)
        {
            servo1UpDownTargetAngle = AdjustAngle(servo1UpDownTargetAngle, ch[SW_B]);
            servo2OpenCloseTargetAngle = AdjustAngle(servo2OpenCloseTargetAngle, ch[SW_C]);
        }
    }

    for (unsigned i = 0; i < WHEEL_COUNT; ++i)
    {
        wheels[i].encoderCount = counts[i];
    }

    const uint32_t deltaMs = nowMs - lastDriveMs;
    if (deltaMs >= DRIVE_MS)
    {
        lastDriveMs = nowMs;
        MixWheels(ch);
        UpdateWheels(counts, deltaMs);
        return true;
    }
    return wasDriving && !StopImmediatestate;
}

bool MotorCommand(char command[COMMAND_SIZE])
{
    int length = snprintf(command, COMMAND_SIZE, "$pwm:%d,%d,%d,%d#",
                          (int)wheels[0].out, (int)wheels[1].out,
                          (int)wheels[2].out, (int)wheels[3].out);
    return length > 0 && length < (int)COMMAND_SIZE;
}
