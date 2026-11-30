#include "balance_control.h"
#include <stddef.h>
#include <math.h>

#define BAL_DEFAULT_KP                120.0f
#define BAL_DEFAULT_KD                 10.0f
#define BAL_DEFAULT_KI                  0.0f
#define BAL_DEFAULT_ANGLE_LIMIT        50.0f
#define BAL_DEFAULT_RATE_LIMIT        700.0f
#define BAL_DEFAULT_PWM_LIMIT        7500
#define BAL_DEFAULT_INTEGRAL_LIMIT     100.0f
#define BAL_DEFAULT_SPEED_KP             0.0f
#define BAL_DEFAULT_SPEED_KI             0.0f
#define BAL_DEFAULT_SPEED_MAX_DEG        8.0f
#define BAL_DEFAULT_SPEED_ALPHA         0.25f
#define BAL_DEFAULT_AUTO_TRIM_KI        0.0018f
#define BAL_DEFAULT_AUTO_TRIM_LIMIT    15.0f
#define BAL_DEFAULT_AUTO_TRIM_RATE      3.0f
#define BAL_DEFAULT_AUTO_TRIM_DEADBAND 30.0f
#define BAL_SPEED_SLOW_ALPHA            0.010f  /* tau ~= 0.40 s at 250 Hz */
#define BAL_SPEED_ENV_ALPHA             0.080f  /* tau ~= 0.045 s: smooth phase-plane speed */
#define BAL_SPEED_I_MAX_DEG             5.0f    /* auto-absorbs COM offset on every boot */
#define BAL_LAUNCH_LEAN_DEG             6.0f    /* max launch tilt at v = 0 */
#define BAL_MAX_PUSHBACK_DEG            4.5f    /* active backward pushback above cruise ceiling */
#define BAL_DEFAULT_SAFE_CRUISE_CPS  1350.0f    /* upright 0-deg cruise speed (leaves torque reserve) */
#define BAL_PWM_LOAD_ALPHA              0.035f  /* tau ~= 0.11 s: tracks real motor Back-EMF load */

static float clampf_local(float value, float min_value, float max_value)
{
    if (value > max_value) return max_value;
    if (value < min_value) return min_value;
    return value;
}

void Balance_Init(Balance_t *b)
{
    if (b == NULL) return;

    b->kp = BAL_DEFAULT_KP;
    b->kd = BAL_DEFAULT_KD;
    b->ki = BAL_DEFAULT_KI;
    b->integral = 0.0f;
    b->integral_limit = BAL_DEFAULT_INTEGRAL_LIMIT;

    /* These signs follow the convention documented in README.md. */
    b->angle_sign = 1.0f;
    b->gyro_sign = 1.0f;
    b->output_sign = 1.0f;

    b->target_angle_deg = 0.0f;
    b->angle_limit_deg = BAL_DEFAULT_ANGLE_LIMIT;
    b->rate_limit_dps = BAL_DEFAULT_RATE_LIMIT;
    b->pwm_limit = BAL_DEFAULT_PWM_LIMIT;

    b->speed_loop_enabled = false;
    b->speed_kp = BAL_DEFAULT_SPEED_KP;
    b->speed_ki = BAL_DEFAULT_SPEED_KI;
    b->speed_integral = 0.0f;
    b->speed_integral_limit = 10000.0f;
    b->speed_target_cps = 0.0f;
    b->speed_filtered_cps = 0.0f;
    b->speed_filter_alpha = BAL_DEFAULT_SPEED_ALPHA;
    b->speed_angle_limit_deg = BAL_DEFAULT_SPEED_MAX_DEG;

    b->auto_trim_enabled = true;
    b->auto_trim_ki = BAL_DEFAULT_AUTO_TRIM_KI;
    b->auto_trim_limit_deg = BAL_DEFAULT_AUTO_TRIM_LIMIT;
    b->auto_trim_max_rate_dps = BAL_DEFAULT_AUTO_TRIM_RATE;
    b->auto_trim_deadband_cps = BAL_DEFAULT_AUTO_TRIM_DEADBAND;
    b->speed_slow_cps = 0.0f;
    b->dynamic_trim_deg = 0.0f;

    b->turn_pwm = 0.0f;
    b->safe_cruise_cps = BAL_DEFAULT_SAFE_CRUISE_CPS;
    b->speed_envelope_cps = 0.0f;
    b->pwm_load_filtered = 0.0f;

    b->angle_deg = 0.0f;
    b->rate_dps = 0.0f;
    b->angle_error_deg = 0.0f;
    b->effective_target_deg = 0.0f;
    b->p_term = 0.0f;
    b->d_term = 0.0f;
    b->i_term = 0.0f;
    b->output_unclamped = 0.0f;
    b->output_pwm = 0.0f;
    b->update_count = 0U;
    b->stable_count = 0U;
    b->stable = 0U;
    b->status = BAL_FAULT_NOT_ARMED;
    b->armed = false;
}

void Balance_Reset(Balance_t *b)
{
    if (b == NULL) return;

    b->integral = 0.0f;
    b->speed_integral = 0.0f;
    b->speed_filtered_cps = 0.0f;
    b->speed_slow_cps = 0.0f;
    b->turn_pwm = 0.0f;
    b->speed_envelope_cps = 0.0f;
    b->pwm_load_filtered = 0.0f;
    b->output_unclamped = 0.0f;
    b->output_pwm = 0.0f;
    b->stable_count = 0U;
    b->stable = 0U;
}

void Balance_Arm(Balance_t *b)
{
    if (b == NULL) return;

    Balance_Reset(b);
    b->armed = true;
    b->status = BAL_OK;
}

void Balance_Disarm(Balance_t *b)
{
    if (b == NULL) return;

    b->armed = false;
    Balance_Reset(b);
    if (b->status == BAL_OK)
    {
        b->status = BAL_FAULT_NOT_ARMED;
    }
}

void Balance_SetWheelSpeed(Balance_t *b, float speed_cps)
{
    float alpha;

    if (b == NULL || !isfinite(speed_cps)) return;

    alpha = clampf_local(b->speed_filter_alpha, 0.0f, 1.0f);
    b->speed_filtered_cps += alpha * (speed_cps - b->speed_filtered_cps);
    b->speed_envelope_cps += BAL_SPEED_ENV_ALPHA * (speed_cps - b->speed_envelope_cps);
    b->speed_slow_cps += BAL_SPEED_SLOW_ALPHA * (speed_cps - b->speed_slow_cps);
}

Balance_Status_t Balance_Update(Balance_t *b,
                                const MPU6050_Data_t *imu,
                                Motor_Handle_t *motor,
                                float dt_s)
{
    float angle;
    float rate;
    float target;
    float error;
    float speed_adjust = 0.0f;
    float output;
    float p;
    float d;
    float i;
    int32_t pwm_command;
    int32_t pwm_limit;

    if (b == NULL || imu == NULL || motor == NULL)
    {
        return BAL_FAULT_NUMERIC;
    }

    if (!b->armed)
    {
        b->status = BAL_FAULT_NOT_ARMED;
        Motor_Stop(motor);
        return b->status;
    }

    if (!isfinite(dt_s) || dt_s <= 0.0f)
    {
        return b->status;
    }

    angle = imu->angle * b->angle_sign;
    rate = imu->gyro_x_dps * b->gyro_sign;

    if (!isfinite(angle) || !isfinite(rate))
    {
        return b->status;
    }

    b->angle_deg = angle;
    b->rate_dps = rate;

    /* Only safety cutoff kept: shut off motors when tilt exceeds angle_limit_deg (50 deg). */
    target = b->target_angle_deg + b->dynamic_trim_deg;
    if (fabsf(angle - target) > b->angle_limit_deg)
    {
        b->status = BAL_FAULT_ANGLE;
        b->output_pwm = 0.0f;
        b->output_unclamped = 0.0f;
        b->integral = 0.0f;
        b->speed_integral = 0.0f;
        b->speed_slow_cps = 0.0f;
        b->speed_envelope_cps = 0.0f;
        b->pwm_load_filtered = 0.0f;
        b->stable_count = 0U;
        b->stable = 0U;
        Motor_Disable(motor);
        return BAL_FAULT_ANGLE;
    }

    if (!motor->enabled)
    {
        Motor_Enable(motor);
    }

    /* Dynamic auto-trim: pause while remote joystick is commanding motion
       so driving or turning never corrupts dynamic_trim_deg. */
    if (b->auto_trim_enabled && (b->auto_trim_ki > 0.0f) &&
        (fabsf(b->speed_target_cps) < 1.0f) && (fabsf(b->turn_pwm) < 1.0f) &&
        (fabsf(angle - target) < 15.0f) && (fabsf(rate) < 100.0f))
    {
        float slow_err = b->speed_slow_cps - b->speed_target_cps;
        if (fabsf(slow_err) > b->auto_trim_deadband_cps)
        {
            float effective_err = (slow_err > 0.0f)
                                  ? (slow_err - b->auto_trim_deadband_cps)
                                  : (slow_err + b->auto_trim_deadband_cps);
            float trim_rate_dps = -b->angle_sign * b->auto_trim_ki * effective_err;
            trim_rate_dps = clampf_local(trim_rate_dps,
                                         -b->auto_trim_max_rate_dps,
                                          b->auto_trim_max_rate_dps);
            b->dynamic_trim_deg += trim_rate_dps * dt_s;
            b->dynamic_trim_deg = clampf_local(b->dynamic_trim_deg,
                                               -b->auto_trim_limit_deg,
                                                b->auto_trim_limit_deg);
            target = b->target_angle_deg + b->dynamic_trim_deg;
        }
    }

    /* Outer speed loop.
       Hardware-verified: positive speed_filtered_cps is in the +angle_sign
       lean direction, so braking forward wheel speed shifts target backward
       by -b->angle_sign * speed_adjust (negative feedback). */
    if (b->speed_loop_enabled)
    {
        float denom_pwm = (float)((b->pwm_limit > 1000) ? b->pwm_limit : 8000);
        float load_ratio = fabsf(b->pwm_load_filtered) / denom_pwm;
        float ceil_cps = (b->safe_cruise_cps > 400.0f)
                         ? b->safe_cruise_cps
                         : BAL_DEFAULT_SAFE_CRUISE_CPS;
        bool is_driving = (fabsf(b->speed_target_cps) >= 1.0f);
        float max_lean = b->speed_angle_limit_deg;
        float speed_error = b->speed_filtered_cps - b->speed_target_cps;

        /* Automatically scale down safe cruise ceiling if battery sags (PWM > 72%). */
        if (load_ratio > 0.72f)
        {
            float scale = clampf_local(1.0f - 1.5f * (load_ratio - 0.72f), 0.55f, 1.0f);
            ceil_cps *= scale;
        }

        if (b->speed_ki > 0.0f)
        {
            float max_int = BAL_SPEED_I_MAX_DEG / b->speed_ki;
            if (max_int > b->speed_integral_limit) max_int = b->speed_integral_limit;

            if (!is_driving)
            {
                bool same_sign = ((speed_error * b->speed_integral) > 0.0f);
                bool can_wind = (fabsf(angle - target) < 10.0f) &&
                                (fabsf(b->speed_filtered_cps) < 600.0f);

                if (!same_sign || can_wind)
                {
                    b->speed_integral += speed_error * dt_s;
                }
            }
            /* When driving with joystick, hold speed_integral frozen so learned
               COM offset is preserved without winding up during motion. */
            b->speed_integral = clampf_local(b->speed_integral, -max_int, max_int);
        }
        else
        {
            b->speed_integral = 0.0f;
        }

        /* Phase-Plane Dynamic Tilt Envelope (Segway / LQR recoverability boundary):
           - At v = 0: full +/-6.0 deg launch tilt for explosive acceleration.
           - As |v| -> ceil_cps: max lean in direction of motion tapers linearly
             to 0.0 deg BEFORE Back-EMF starves motor torque, forcing the body
             smoothly upright so it glides at top speed without nose-diving!
           - Above ceil_cps: enforces gentle backward pushback to prevent fall. */
        {
            float v_env = b->speed_envelope_cps;
            float p_min; /* negative p_adjust = forward body tilt */
            float p_max; /* positive p_adjust = backward body tilt */
            float p_adjust;
            float i_adjust = b->speed_ki * b->speed_integral;

            if (v_env >= 0.0f)
            {
                p_min = -BAL_LAUNCH_LEAN_DEG * (1.0f - (v_env / ceil_cps));
                if (p_min > BAL_MAX_PUSHBACK_DEG) p_min = BAL_MAX_PUSHBACK_DEG;
                p_max = BAL_LAUNCH_LEAN_DEG + clampf_local(v_env * 0.005f, 0.0f, 3.0f);
            }
            else
            {
                float abs_v = -v_env;
                p_max = BAL_LAUNCH_LEAN_DEG * (1.0f - (abs_v / ceil_cps));
                if (p_max < -BAL_MAX_PUSHBACK_DEG) p_max = -BAL_MAX_PUSHBACK_DEG;
                p_min = -(BAL_LAUNCH_LEAN_DEG + clampf_local(abs_v * 0.005f, 0.0f, 3.0f));
            }

            p_adjust = clampf_local(b->speed_kp * speed_error, p_min, p_max);
            speed_adjust = clampf_local(p_adjust + i_adjust, -max_lean, max_lean);
        }
        target -= b->angle_sign * speed_adjust;
    }
    else
    {
        b->speed_integral = 0.0f;
    }

    /* Convention: angle and rate share the same sign (guaranteed by the
       MPU6050 driver).  Positive output drives the wheels toward the lean.
       Therefore the P and D terms must have the same sign.  Ki is optional. */
    error = angle - target;
    b->angle_error_deg = error;
    b->effective_target_deg = target;

    p = b->kp * error;
    d = b->kd * rate;

    /* Integral is retained for later tuning; default Ki is exactly zero. */
    if (b->ki != 0.0f)
    {
        b->integral += error * dt_s;
        b->integral = clampf_local(b->integral,
                                   -b->integral_limit,
                                    b->integral_limit);
    }
    else
    {
        b->integral = 0.0f;
    }
    i = b->ki * b->integral;

    output = b->output_sign * (p + d + i);
    if (!isfinite(output))
    {
        Motor_Stop(motor);
        return BAL_FAULT_NUMERIC;
    }

    b->p_term = p;
    b->d_term = d;
    b->i_term = i;
    b->output_unclamped = output;

    pwm_limit = b->pwm_limit;
    if (pwm_limit < 0) pwm_limit = 0;
    if (pwm_limit > motor->pwm_max) pwm_limit = motor->pwm_max;

    output = clampf_local(output, -(float)pwm_limit, (float)pwm_limit);
    b->output_pwm = output;
    b->pwm_load_filtered += BAL_PWM_LOAD_ALPHA *
                            ((b->output_sign * b->angle_sign * output) - b->pwm_load_filtered);

    pwm_command = (int32_t)((output >= 0.0f) ? (output + 0.5f) : (output - 0.5f));
    {
        /* Steering: differential PWM on top of the balance command. */
        int32_t turn = (int32_t)(isfinite(b->turn_pwm) ? b->turn_pwm : 0.0f);
        int32_t left = pwm_command + turn;
        int32_t right = pwm_command - turn;
        if (left > pwm_limit) left = pwm_limit;
        if (left < -pwm_limit) left = -pwm_limit;
        if (right > pwm_limit) right = pwm_limit;
        if (right < -pwm_limit) right = -pwm_limit;
        Motor_SetBoth(motor, (int16_t)left, (int16_t)right);
    }

    b->update_count++;
    if ((fabsf(angle - target) < 2.0f) && (fabsf(rate) < 12.0f) &&
        (fabsf(b->speed_filtered_cps) < 80.0f))
    {
        if (b->stable_count < 1000U) b->stable_count++;
    }
    else
    {
        b->stable_count = 0U;
    }
    b->stable = (b->stable_count >= 100U) ? 1U : 0U;

    b->status = BAL_OK;
    return b->status;
}
