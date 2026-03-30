#ifndef PIDF_H
#define PIDF_H

#include "vesc_can.h"

/* Position PIDF controller
 *
 * Derivative is computed on the measurement (not the error) to avoid the
 * derivative kick that occurs when the setpoint changes abruptly.
 *
 * The feedforward term models gravity: kf * cos(position_rad).
 * Set kf = 0.0 for initial testing without gravity compensation.
 *
 * Output units are mA.
 */

/* -------------------------------------------------------------------------
 * Default gains — edit here, then rebuild and reflash.
 * All can also be changed at runtime via the 'G' serial command.
 * ------------------------------------------------------------------------- */
#define PIDF_DEFAULT_KP           120.0f   /* mA per degree of error            */
#define PIDF_DEFAULT_KI            0.0f   /* mA per degree·second — add after kp/kd settled */
#define PIDF_DEFAULT_KD            30.0f   /* mA·s per degree — increase to damp oscillation */
#define PIDF_DEFAULT_KF           12500.0f   /* gravity feedforward — tune once arm is vertical */

/* -------------------------------------------------------------------------
 * Limits
 * ------------------------------------------------------------------------- */
#define PIDF_DEFAULT_OUTPUT_MAX   ((float)MAX_CURRENT_MA) /* mA — mirrors MAX_CURRENT_MA in vesc_can.h */
#define PIDF_DEFAULT_INTEGRAL_MAX  3000.0f /* mA — hard clamp on accumulated I term */
#define PIDF_DEFAULT_DT             0.001f /* seconds — must match control loop rate */

/* Integrator only accumulates when |error| is within this window (degrees).
 * P+D handle the large transient; I trims the final steady-state offset.
 * Increase if the arm never quite settles; decrease to tighten the hold. */
#define PIDF_DEFAULT_INTEGRAL_ZONE  15.0f

/* Gravity feedforward offset (degrees).
 * Formula: kf * cos((position + offset) * π/180)
 * 0° is 20° above straight down → 20° - 90° = -70° from horizontal. */
#define PIDF_DEFAULT_GRAVITY_OFFSET_DEG  -70.0f

/* Joint travel limits — P commands are clamped to this range. */
#define JOINT_MIN_DEG               0.0f
#define JOINT_MAX_DEG             120.0f

/* Safety: if |error| exceeds this the controller trips to estop.
 * Set just above the arm's working range. */
#define PIDF_ERROR_LIMIT_DEG      130.0f

typedef struct {
    /* Gains */
    float kp;
    float ki;
    float kd;
    float kf;           /* gravity feedforward gain — 0 for initial testing */

    /* Integrator state */
    float integral;

    /* Previous measurement for derivative-on-measurement */
    float prev_position;

    /* Limits */
    float output_max;          /* absolute ceiling on output (mA) */
    float integral_max;        /* hard clamp on accumulated I term */
    float integral_zone;       /* integrator only runs when |error| < this (degrees) */

    /* Gravity feedforward */
    float gravity_offset_deg;  /* arm angle (deg) at which the joint is horizontal */

    /* Sample period (seconds) */
    float dt;
} PIDF_t;

/* Initialise and zero the controller state. */
void  PIDF_Init(PIDF_t *c,
                float kp, float ki, float kd, float kf,
                float output_max, float integral_max, float integral_zone,
                float gravity_offset_deg,
                float dt);

/* Reset integrator and derivative history without changing gains. */
void  PIDF_Reset(PIDF_t *c);

/* Run one control step.
 * setpoint  — desired position (degrees)
 * position  — measured position (degrees)
 * Returns   — current command (mA), clamped to ±output_max
 */
float PIDF_Update(PIDF_t *c, float setpoint, float position);

#endif /* PIDF_H */
