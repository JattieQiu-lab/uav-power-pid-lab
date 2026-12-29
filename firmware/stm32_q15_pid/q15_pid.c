/**
 * @file q15_pid.c
 * @brief Deterministic Q15 Fixed-Point PID implementation for STM32F4/G4 flight control.
 */

#include "q15_pid.h"

static inline q15_t sat_q15(q31_t val) {
    if (val > (q31_t)Q15_MAX) return Q15_MAX;
    if (val < (q31_t)Q15_MIN) return Q15_MIN;
    return (q15_t)val;
}

static inline q15_t q15_mul(q15_t a, q15_t b) {
    q31_t prod = ((q31_t)a * (q31_t)b) + (1 << (Q15_SHIFT - 1));
    return sat_q15(prod >> Q15_SHIFT);
}

void q15_pid_init(q15_pid_t *pid, q15_t kp, q15_t ki_dt, q15_t kd_inv_dt,
                  q15_t d_alpha, q15_t out_min, q15_t out_max) {
    pid->kp = kp;
    pid->ki_dt = ki_dt;
    pid->kd_inv_dt = kd_inv_dt;
    pid->d_alpha = d_alpha;
    pid->out_min = out_min;
    pid->out_max = out_max;
    q15_pid_reset(pid);
}

void q15_pid_reset(q15_pid_t *pid) {
    pid->integral_acc = 0;
    pid->prev_meas = 0;
    pid->deriv_filt = 0;
    pid->initialized = false;
}

q15_t q15_pid_update(q15_pid_t *pid, q15_t setpoint, q15_t measurement) {
    q31_t err = (q31_t)setpoint - (q31_t)measurement;
    q15_t err_q15 = sat_q15(err);

    /* Proportional term (Q15) */
    q31_t p_term = ((q31_t)pid->kp * (q31_t)err_q15) >> Q15_SHIFT;

    /* Derivative on measurement with 1st-order LPF */
    q15_t raw_d = 0;
    if (pid->initialized) {
        raw_d = sat_q15(-((q31_t)measurement - (q31_t)pid->prev_meas));
    } else {
        pid->initialized = true;
    }
    pid->prev_meas = measurement;

    q15_t d_delta = q15_mul(pid->d_alpha, sat_q15((q31_t)raw_d - (q31_t)pid->deriv_filt));
    pid->deriv_filt = sat_q15((q31_t)pid->deriv_filt + (q31_t)d_delta);
    q31_t d_term = ((q31_t)pid->kd_inv_dt * (q31_t)pid->deriv_filt) >> Q15_SHIFT;

    /* Candidate integral update (Q30 accumulator) */
    q31_t cand_acc = pid->integral_acc + ((q31_t)pid->ki_dt * (q31_t)err_q15);
    q31_t i_term = cand_acc >> Q15_SHIFT;

    q31_t u_unsat = p_term + i_term + d_term;
    q15_t u_sat = sat_q15(u_unsat);
    if (u_sat > pid->out_max) u_sat = pid->out_max;
    if (u_sat < pid->out_min) u_sat = pid->out_min;

    /* Conditional integration anti-windup */
    bool sat_high = (u_unsat > (q31_t)pid->out_max) && (err > 0);
    bool sat_low  = (u_unsat < (q31_t)pid->out_min) && (err < 0);
    if (!(sat_high || sat_low)) {
        pid->integral_acc = cand_acc;
    }

    return u_sat;
}
