//
// Created by 15988 on 2026/12/4.
//

#include "pid.h"

// 1. 初始化并清零
void PID_Init(PID_t *pid, float kp, float ki, float kd, float out_min, float out_max)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->out_min = out_min;
    pid->out_max = out_max;
    PID_Reset(pid);
}

// 2. 在线改增益，积分量保留，避免切参数时输出跳变
void PID_SetGains(PID_t *pid, float kp, float ki, float kd)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
}

// 3. 清空积分和微分历史
void PID_Reset(PID_t *pid)
{
    pid->integral = 0.0f;
    pid->err_prev = 0.0f;
    pid->output = 0.0f;
}

// 4. 梯形积分，输出与积分项都限幅
float PID_Calc(PID_t *pid, float target, float actual, float dt)
{
    float err;
    float integral;
    float derivative;
    float out;

    if (dt <= 0.0f) {
        return pid->output;
    }

    err = target - actual;

    integral = pid->integral + (pid->ki * dt) * 0.5f * (err + pid->err_prev);
    if (integral > pid->out_max) {
        integral = pid->out_max;
    } else if (integral < pid->out_min) {
        integral = pid->out_min;
    }

    derivative = (err - pid->err_prev) / dt;

    out = pid->kp * err + integral + pid->kd * derivative;
    if (out > pid->out_max) {
        out = pid->out_max;
    } else if (out < pid->out_min) {
        out = pid->out_min;
    }

    pid->integral = integral;
    pid->err_prev = err;
    pid->output = out;

    return out;
}