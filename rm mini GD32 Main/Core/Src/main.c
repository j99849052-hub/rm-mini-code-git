#include "board.h"

static const char stopCommand[] = "$pwm:0,0,0,0#";

int main(void)
{
    RadioSample rx;
    uint16_t counts[WHEEL_COUNT];
    char command[COMMAND_SIZE];

    BoardInit();
    bool retryStop = !BoardSend(stopCommand);
    uint32_t nowMs = BoardSample(&rx, counts);
    ControlInit(nowMs, counts);

    while (1)
    {
        nowMs = BoardSample(&rx, counts);
        bool send = ControlStep(nowMs, &rx, counts);

        // Before the first centered B/C sample both PWM outputs stay low.
        // A later frame timeout holds the last position, without stepping.
        if (servoReady)
        {
            BoardServos(ServoCompare(servo1UpDownTargetAngle),
                        ServoCompare(servo2OpenCloseTargetAngle));
        }

        if (retryStop)
        {
            ControlStopDrive();
            retryStop = !BoardSend(stopCommand);
        }
        else if (send)
        {
            if (!MotorCommand(command) || !BoardSend(command))
            {
                ControlStopDrive();
                retryStop = !BoardSend(stopCommand);
            }
        }

        BoardIdle(nowMs);
    }
}
