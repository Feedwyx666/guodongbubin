/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       pid.c/h
  * @brief      PID 控制器实现（含抗积分饱和 Clamping、微分先行与一阶不完全微分滤波扩展）
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */

#include "pid.h"
#include "main.h"

#define LimitMax(input, max)   \
    {                          \
        if (input > max)       \
        {                      \
            input = max;       \
        }                      \
        else if (input < -max) \
        {                      \
            input = -max;      \
        }                      \
    }

void PID_init(pid_type_def *pid, uint8_t mode, const fp32 PID[3], fp32 max_out, fp32 max_iout)
{
    if (pid == NULL || PID == NULL)
    {
        return;
    }
    pid->mode = mode;
    pid->Kp = PID[0];
    pid->Ki = PID[1];
    pid->Kd = PID[2];
    pid->max_out = max_out;
    pid->max_iout = max_iout;
    pid->Dbuf[0] = pid->Dbuf[1] = pid->Dbuf[2] = 0.0f;
    pid->error[0] = pid->error[1] = pid->error[2] = 0.0f;
    pid->Pout = pid->Iout = pid->Dout = pid->out = 0.0f;
    pid->set = pid->fdb = pid->last_fdb = pid->d_filt = 0.0f;
    pid->inited = 0u;
}

fp32 PID_calc(pid_type_def *pid, fp32 ref, fp32 set)
{
    if (pid == NULL)
    {
        return 0.0f;
    }

    pid->error[2] = pid->error[1];
    pid->error[1] = pid->error[0];
    pid->set = set;
    pid->fdb = ref;
    pid->error[0] = set - ref;

    if (pid->mode == PID_POSITION)
    {
        pid->Pout = pid->Kp * pid->error[0];
        pid->Dbuf[2] = pid->Dbuf[1];
        pid->Dbuf[1] = pid->Dbuf[0];
        pid->Dbuf[0] = pid->inited ? (pid->error[0] - pid->error[1]) : 0.0f;
        pid->Dout = pid->Kd * pid->Dbuf[0];

        /* 遇限削弱积分（Conditional Anti-Windup）：输出已同向饱和时暂停正向累积 */
        fp32 pre_out = pid->Pout + pid->Iout + pid->Dout;
        if (!((pre_out >= pid->max_out && pid->error[0] > 0.0f) ||
              (pre_out <= -pid->max_out && pid->error[0] < 0.0f)))
        {
            pid->Iout += pid->Ki * pid->error[0];
            LimitMax(pid->Iout, pid->max_iout);
        }

        pid->out = pid->Pout + pid->Iout + pid->Dout;
        LimitMax(pid->out, pid->max_out);
        pid->last_fdb = ref;
        pid->inited = 1u;
    }
    else if (pid->mode == PID_DELTA)
    {
        pid->Pout = pid->Kp * (pid->error[0] - pid->error[1]);
        pid->Iout = pid->Ki * pid->error[0];
        pid->Dbuf[2] = pid->Dbuf[1];
        pid->Dbuf[1] = pid->Dbuf[0];
        pid->Dbuf[0] = (pid->error[0] - 2.0f * pid->error[1] + pid->error[2]);
        pid->Dout = pid->Kd * pid->Dbuf[0];
        pid->out += pid->Pout + pid->Iout + pid->Dout;
        LimitMax(pid->out, pid->max_out);
        pid->last_fdb = ref;
        pid->inited = 1u;
    }
    return pid->out;
}

/**
  * @brief          带微分先行（仅对反馈量求导）+ 一阶不完全微分低通 + 抗积分饱和的位置式 PID
  * @param[out]     pid: PID 结构指针
  * @param[in]      ref: 反馈值
  * @param[in]      set: 目标设定值
  * @param[in]      d_lpf_alpha: 微分一阶低通系数 (0~1]，越小滤波越强，1.0 表示不滤波
  */
fp32 PID_calc_meas_d(pid_type_def *pid, fp32 ref, fp32 set, fp32 d_lpf_alpha)
{
    if (pid == NULL)
    {
        return 0.0f;
    }
    if (d_lpf_alpha <= 0.0f || d_lpf_alpha > 1.0f)
    {
        d_lpf_alpha = 1.0f;
    }

    pid->error[2] = pid->error[1];
    pid->error[1] = pid->error[0];
    pid->set = set;
    pid->fdb = ref;
    pid->error[0] = set - ref;

    pid->Pout = pid->Kp * pid->error[0];

    fp32 d_raw = pid->inited ? -(ref - pid->last_fdb) : 0.0f;
    pid->d_filt += d_lpf_alpha * (d_raw - pid->d_filt);
    pid->Dbuf[2] = pid->Dbuf[1];
    pid->Dbuf[1] = pid->Dbuf[0];
    pid->Dbuf[0] = pid->d_filt;
    pid->Dout = pid->Kd * pid->d_filt;

    fp32 pre_out = pid->Pout + pid->Iout + pid->Dout;
    if (!((pre_out >= pid->max_out && pid->error[0] > 0.0f) ||
          (pre_out <= -pid->max_out && pid->error[0] < 0.0f)))
    {
        pid->Iout += pid->Ki * pid->error[0];
        LimitMax(pid->Iout, pid->max_iout);
    }

    pid->out = pid->Pout + pid->Iout + pid->Dout;
    LimitMax(pid->out, pid->max_out);

    pid->last_fdb = ref;
    pid->inited = 1u;
    return pid->out;
}

void PID_clear(pid_type_def *pid)
{
    if (pid == NULL)
    {
        return;
    }

    pid->error[0] = pid->error[1] = pid->error[2] = 0.0f;
    pid->Dbuf[0] = pid->Dbuf[1] = pid->Dbuf[2] = 0.0f;
    pid->out = pid->Pout = pid->Iout = pid->Dout = 0.0f;
    pid->fdb = pid->set = pid->last_fdb = pid->d_filt = 0.0f;
    pid->inited = 0u;
}
