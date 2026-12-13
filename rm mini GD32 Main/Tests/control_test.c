#include "control.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static uint16_t counts[4];
static RadioSample rx;
static char command[COMMAND_SIZE];

static bool Step(uint32_t ms)
{
    rx.frames++;
    rx.lastFrameMs = ms;
    return ControlStep(ms, &rx, counts);
}

static void Init(uint32_t ms)
{
    memset(counts, 0, sizeof counts);
    rx = (RadioSample){0};
    for (int i = 0; i < 10; ++i)
    {
        rx.channels[i] = 1500;
    }
    rx.channels[5] = 2000;
    ControlInit(ms, counts);
    assert(!ControlStep(ms, &rx, counts));
    assert(!StopImmediatestate && !servoReady);
    Step(ms);
    assert(servoReady && !StopImmediatestate);
    rx.channels[5] = 1000;
    Step(ms + 1U);
    assert(StopImmediatestate);
}

static void CheckFrame(void)
{
    uint8_t data[32] = {0x20, 0x40};
    uint16_t sum = 0xffff;
    for (int i = 0; i < 14; ++i)
    {
        int value = 1000 + i * 70;
        data[2 + 2*i] = value & 255;
        data[3 + 2*i] = value >> 8;
    }
    for (int i = 0; i < 30; ++i)
    {
        sum -= data[i];
    }
    data[30] = sum & 255;
    data[31] = sum >> 8;
    IbusProcessFrame(data, 32, 7);
    assert(ibusValidFrames == 1 && ibusLastValidFrameMs == 7);
    for (int i = 0; i < 10; ++i)
    {
        assert(ibusChannels[i] == 1000 + i * 70);
    }

    IbusProcessFrame(data, 31, 8);
    data[14] ^= 1;
    IbusProcessFrame(data, 32, 9);
    assert(ibusValidFrames == 1 && ibusLastValidFrameMs == 7);
    assert(ibusChannels[6] == 1420);
}

static void Targets(int forward, int side, int turn, int a, int b, int c, int d)
{
    Init(0);
    rx.channels[2] = forward;
    rx.channels[3] = side;
    rx.channels[0] = turn;
    assert(!Step(99));
    assert(Step(100));
    const int expected[4] = {a,b,c,d};
    for (int i = 0; i < 4; ++i)
    {
        assert(fabsf(wheels[i].targetRpm - expected[i]) < 0.001f);
        assert(fabsf(wheels[i].out - expected[i] * 1.07f) < 0.001f);
    }
}

static void CheckDrive(void)
{
    Targets(2000,1500,1500,300,300,300,300);
    assert(MotorCommand(command) && !strcmp(command, "$pwm:321,321,321,321#"));
    Targets(1000,1500,1500,-300,-300,-300,-300);
    Targets(1500,2000,1500,300,-300,-300,300);
    Targets(1500,1500,2000,-300,-300,300,300);
    Targets(2000,2000,1500,300,0,0,300);
    Targets(2000,1000,1500,0,300,300,0);
    Targets(2000,2000,2000,100,-100,100,300);
    Targets(1520,1480,1520,0,0,0,0);

    Init(UINT32_MAX - 50U);
    counts[0] = counts[1] = 65535;
    counts[2] = counts[3] = 1;
    assert(Step(49));
    for (int i = 0; i < 4; ++i)
    {
        assert(wheels[i].deltaCount == -1);
    }
    counts[0] = counts[1] = 1231;
    counts[2] = counts[3] = (uint16_t)(1 - 1232);
    Step(149);
    for (int i = 0; i < 4; ++i)
    {
        assert(wheels[i].deltaCount == 1232 && wheels[i].rpm == 300.0f);
    }

    Init(0);
    rx.channels[2] = 1000;
    for (uint32_t ms = 100; ms <= 10000; ms += 100)
    {
        Step(ms);
    }
    assert(MotorCommand(command) && !strcmp(command, "$pwm:-1800,-1800,-1800,-1800#"));
    rx.channels[5] = 2000;
    assert(Step(10001) && !StopImmediatestate);
    assert(MotorCommand(command) && !strcmp(command, "$pwm:0,0,0,0#"));

    rx.channels[5] = 1000;
    Step(10002);
    assert(!StopImmediatestate);
    rx.channels[2] = 1500;
    Step(10003);
    assert(!StopImmediatestate);
    rx.channels[5] = 2000;
    Step(10004);
    rx.channels[5] = 1000;
    Step(10005);
    assert(StopImmediatestate);
    rx.channels[2] = 2000;
    Step(10100);
    assert(fabsf(wheels[0].out - 321.0f) < 0.001f);
    rx.channels[2] = 0;
    assert(Step(10101) && !StopImmediatestate);
}

static void CheckServos(void)
{
    Init(0);
    rx.channels[6] = 1000;
    rx.channels[7] = 2000;
    Step(19);
    assert(servo1UpDownTargetAngle == 90.0f);
    Step(20);
    assert(servo1UpDownTargetAngle == 90.6f && servo2OpenCloseTargetAngle == 89.4f);
    Step(28);
    assert(servo1UpDownTargetAngle == 90.6f);

    for (unsigned ms = 40; ms <= 1600; ms += 20)
    {
        Step(ms);
    }
    assert(servo1UpDownTargetAngle == 130.0f && servo2OpenCloseTargetAngle == 50.0f);
    assert(ServoCompare(130.0f) == 1944 && ServoCompare(50.0f) == 1055);
    assert(ServoCompare(90.0f) == 1500);

    rx.channels[6] = 2000;
    rx.channels[7] = 1000;
    Step(1620);
    assert(servo1UpDownTargetAngle == 129.4f && servo2OpenCloseTargetAngle == 50.6f);
    rx.channels[6] = rx.channels[7] = 1500;
    Step(1640);
    assert(servo1UpDownTargetAngle == 129.4f && servo2OpenCloseTargetAngle == 50.6f);
}

static void CheckRecovery(void)
{
    Init(0);
    rx.channels[2] = 2000;
    rx.channels[6] = 1000;
    Step(112);
    ControlStep(311, &rx, counts);
    assert(frameFresh && StopImmediatestate);
    float saved = servo1UpDownTargetAngle;
    assert(ControlStep(312, &rx, counts));
    assert(!servoReady && !frameFresh && !StopImmediatestate);
    assert(MotorCommand(command) && !strcmp(command, "$pwm:0,0,0,0#"));
    Step(340);
    assert(!servoReady && !StopImmediatestate && servo1UpDownTargetAngle == saved);

    rx.channels[2] = rx.channels[6] = 1500;
    Step(360);
    assert(servoReady && !StopImmediatestate);
    ControlInit(380, counts);
    rx.channels[7] = 2000;
    Step(400);
    assert(!servoReady && !StopImmediatestate);
}

int main(void)
{
    CheckFrame();
    CheckDrive();
    CheckServos();
    CheckRecovery();
    puts("PASS: i-BUS, wheel mix, PID, encoder and clock wrap, stop, PWM and recovery");
    return 0;
}
