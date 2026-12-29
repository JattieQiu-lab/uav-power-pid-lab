/**
 * @file q15_pid.h
 * @brief Zero-float Q15 Fixed-Point Discrete PID Controller for STM32 / ARM Cortex-M4.
 *
 * Uses Q15 format (1 sign bit + 15 fractional bits, range [-1.0, +0.99997])
 * with 32-bit saturating accumulator and clamping anti-windup for deterministic
 * 1 kHz - 10 kHz flight-control / power-converter ISRs without FPU stalls.
 */

#ifndef UAV_Q15_PID_H
#define UAV_Q15_PID_H

#include <stdint.h>
#include <stdbool.h>

typedef int16_t q15_t;
typedef int32_t q31_t;

#define Q15_SHIFT 15
#define Q15_ONE   ((q31_t)32768)
#define Q15_MAX   ((q15_t)32767)
#define Q15_MIN   ((q15_t)-32768)

typedef struct {
    q15_t kp;             /* Proportional gain (Q12.3 scaled or Q15 normalized) */
    q15_t ki_dt;          /* Ki * dt pre-multiplied in Q15 */
    q15_t kd_inv_dt;      /* Kd / dt pre-multiplied in Q15 */
    q15_t d_alpha;        /* Derivative LPF alpha = dt / (tau + dt) in Q15 */
    q15_t out_min;        /* Lower actuator saturation bound (Q15) */
    q15_t out_max;        /* Upper actuator saturation bound (Q15) */
    q31_t integral_acc;   /* 32-bit integral accumulator (Q30) */
    q15_t prev_meas;      /* Previous measurement for derivative-on-measurement */
    q15_t deriv_filt;     /* Filtered derivative state (Q15) */
    bool  initialized;
} q15_pid_t;

void  q15_pid_init(q15_pid_t *pid, q15_t kp, q15_t ki_dt, q15_t kd_inv_dt,
                   q15_t d_alpha, q15_t out_min, q15_t out_max);
void  q15_pid_reset(q15_pid_t *pid);
q15_t q15_pid_update(q15_pid_t *pid, q15_t setpoint, q15_t measurement);

#endif /* UAV_Q15_PID_H */
