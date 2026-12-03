#include <math.h>
#include <stdio.h>

#include "pid.h"
#include "robot_config.h"

#define CHECK(condition) do { \
    if (!(condition)) { \
        printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #condition); \
        return 1; \
    } \
} while (0)

int main(void)
{
    PidController pid;
    float out;

    pid_init(&pid, NAN, INFINITY, -INFINITY, NAN);
    CHECK(pid.kp == 0.0f);
    CHECK(pid.ki == 0.0f);
    CHECK(pid.kd == 0.0f);
    CHECK(pid.deadzone == 0.0f);

    pid_set_gains(&pid, NAN, INFINITY, -INFINITY);
    CHECK(pid.kp == 0.0f);
    CHECK(pid.ki == 0.0f);
    CHECK(pid.kd == 0.0f);

    pid_set_deadzone(&pid, NAN);
    CHECK(pid.deadzone == 0.0f);

    out = pid_update(&pid, NAN, 0.0f, 0.01f);
    CHECK(out == 0.0f);
    out = pid_update(&pid, 10.0f, INFINITY, 0.01f);
    CHECK(out == 0.0f);
    out = pid_update(&pid, 10.0f, 0.0f, NAN);
    CHECK(out == 0.0f);

    pid_init(&pid, 0.1f, 0.0f, 0.0f, 0.0f);
    out = pid_update(&pid, 10.0f, 0.0f, 0.01f);
    CHECK(out > 0.0f && out <= PID_OUT_MAX);

    printf("PID_HARNESS_OK\n");
    return 0;
}
