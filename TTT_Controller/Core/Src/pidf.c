#include "pidf.h"
#include <math.h>

void PIDF_Init(PIDF_t *c,
               float kp, float ki, float kd, float kf,
               float output_max, float integral_max, float integral_zone,
               float gravity_offset_deg,
               float dt)
{
    c->kp                 = kp;
    c->ki                 = ki;
    c->kd                 = kd;
    c->kf                 = kf;
    c->output_max         = output_max;
    c->integral_max       = integral_max;
    c->integral_zone      = integral_zone;
    c->gravity_offset_deg = gravity_offset_deg;
    c->dt                 = dt;
    c->integral           = 0.0f;
    c->prev_position      = 0.0f;
}

void PIDF_Reset(PIDF_t *c)
{
    c->integral      = 0.0f;
    c->prev_position = 0.0f;
}

float PIDF_Update(PIDF_t *c, float setpoint, float position)
{
    float error = setpoint - position;

    /* Proportional */
    float p_term = c->kp * error;

    /* Integral — only accumulate within the zone, clamp to prevent windup */
    if (error < c->integral_zone && error > -c->integral_zone)
    {
        c->integral += c->ki * error * c->dt;
        if      (c->integral >  c->integral_max) c->integral =  c->integral_max;
        else if (c->integral < -c->integral_max) c->integral = -c->integral_max;
    }

    /* Derivative on measurement (no kick on setpoint step changes) */
    float d_term = -c->kd * (position - c->prev_position) / c->dt;
    c->prev_position = position;

    /* Feedforward: gravity compensation.
     * kf * cos((position + gravity_offset) * π/180)
     * = max torque when arm is horizontal, zero when vertical. */
    float f_term = c->kf * cosf((position + c->gravity_offset_deg) * (3.14159265f / 180.0f));

    float output = p_term + c->integral + d_term + f_term;

    /* Output clamp */
    if      (output >  c->output_max) output =  c->output_max;
    else if (output < -c->output_max) output = -c->output_max;

    return output;
}
