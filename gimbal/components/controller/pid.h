/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       pid.c/h
  * @brief      PID 控制器实现（含抗积分饱和 Clamping、微分先行与一阶不完全微分滤波扩展）
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */
#ifndef PID_H
#define PID_H
#include "struct_typedef.h"

enum PID_MODE
{
    PID_POSITION = 0,
    PID_DELTA
};

typedef struct
{
    uint8_t mode;
    fp32 Kp;
    fp32 Ki;
    fp32 Kd;

    fp32 max_out;   // 最大输出限幅
    fp32 max_iout;  // 最大积分输出限幅

    fp32 set;
    fp32 fdb;
    fp32 last_fdb;  // 上一拍反馈值（用于微分先行，消除目标阶跃微分冲击）
    fp32 d_filt;    // 一阶低通滤波后的微分项状态
    uint8_t inited; // 首拍初始化标志（防止首拍 last_fdb 跳变）

    fp32 out;
    fp32 Pout;
    fp32 Iout;
    fp32 Dout;
    fp32 Dbuf[3];   // 微分项 0最新 1上一次 2上上次
    fp32 error[3];  // 误差项 0最新 1上一次 2上上次

} pid_type_def;

extern void PID_init(pid_type_def *pid, uint8_t mode, const fp32 PID[3], fp32 max_out, fp32 max_iout);
extern fp32 PID_calc(pid_type_def *pid, fp32 ref, fp32 set);
extern fp32 PID_calc_meas_d(pid_type_def *pid, fp32 ref, fp32 set, fp32 d_lpf_alpha);
extern void PID_clear(pid_type_def *pid);

#endif
