/**
 * @file main_bench.c
 * @brief Host-runnable SIL (Software-in-the-Loop) testbench for Q15 STM32 PID.
 */

#include <stdio.h>
#include <assert.h>
#include "q15_pid.h"

int main(void) {
    q15_pid_t pid;
    /* Kp=0.60, Ki*dt=0.02, Kd/dt=0.25, alpha=0.25, out in [-0.85, +0.85] */
    q15_pid_init(&pid, 19661, 655, 8192, 8192, -27852, 27852);

    /* 1. Anti-windup saturation check */
    for (int k = 0; k < 200; ++k) {
        q15_t u = q15_pid_update(&pid, 30000, 0);
        assert(u <= 27852);
    }

    /* 2. Closed-loop 1st-order plant tracking */
    q15_pid_reset(&pid);
    q31_t y = 0;
    q15_t ref = 16384; /* +0.50 in Q15 */
    for (int k = 0; k < 400; ++k) {
        q15_t u = q15_pid_update(&pid, ref, (q15_t)y);
        y += (u - (y >> 3)) >> 4;
    }
    q31_t err = ref - y;
    printf("Q15 SIL Complete: ref=%d y=%ld err=%ld\n", ref, (long)y, (long)err);
    assert(err > -500 && err < 500);
    return 0;
}
