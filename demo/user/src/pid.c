#include "pid.h"

// 电机PID初始化参数
float speed_KP = 70.0, speed_KI = 200, speed_KD = 0.0, speed_IMAX = 5000.0, speed_OUTMAX = 5000.0;
volatile float speed_target = 30.0;
float speed_real = 0.0;
float speed_pwm = 0.0;

pid_param_t speed_pid_l; // 电机PID
pid_param_t speed_pid_r; // 电机PID

// 舵机 PID 初始参数：Kp 为角度/像素，Ki 为角度/(像素*秒)，Kd 为角度*秒/像素。
// 默认保留原有 0.5 倍比例强度，I/D 初始为零，后续独立标定。
float servo_KP = 0.32f, servo_KI = 0.0f, servo_KD = 0.02f;
pid_param_t servo_pid;
static uint8 servo_pid_started = 0;

/*******************************************************************************
 * 函 数 名         : My_Pid_Init
 * 函数功能         : PID初始化
 * 输    入         : 无
 * 输    出         : 无
 *******************************************************************************/
void My_Pid_Init(void)
{
    Pid_Param_Init(&speed_pid_l, speed_KP, speed_KI, speed_KD, speed_IMAX, speed_OUTMAX);
    Pid_Param_Init(&speed_pid_r, speed_KP, speed_KI, speed_KD, speed_IMAX, speed_OUTMAX);
}

/*******************************************************************************
 * 函 数 名         : Pid_Param_Init
 * 函数功能         : PID参数初始化
 * 输    入         : imax:积分项最大值
 * 输    出         : 无
 *******************************************************************************/
void Pid_Param_Init(pid_param_t *pid, float kp, float ki, float kd, float imax, float outmax)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->imax = imax;
    pid->out_p = 0;
    pid->out_i = 0;
    pid->out_d = 0;
    pid->out = 0;
    pid->outmax = outmax;
    pid->integrator = 0;
    pid->last_error = 0;
    pid->last_derivative = 0;
    pid->last_t = 0;
}

// 舵机独立 PID，输出为相对中位的有符号角度偏移，时间单位为秒。
void Servo_Pid_Init(float max_offset)
{
    Pid_Param_Init(&servo_pid, servo_KP, servo_KI, servo_KD, max_offset, max_offset);
    servo_pid_started = 0;
}

float Servo_Pid_Ctrl(float error, float dt)
{
    float next_i;
    float candidate_out;
    float integral_limit = MIN(servo_pid.imax, servo_pid.outmax);

    servo_pid.out_p = servo_pid.kp * error;
    // 首帧、无有效间隔或超过 200 ms 未更新时清除历史，避免微分突跳和积分跨越长空档。
    if (!(dt > 0.0f && dt <= 0.2f))
    {
        servo_pid_started = 0;
    }
    if (!servo_pid_started)
    {
        servo_pid.out_i = 0.0f;
        servo_pid.out_d = 0.0f;
        servo_pid_started = 1;
    }
    else
    {
        servo_pid.out_d = servo_pid.kd * (error - servo_pid.last_error) / dt;
        if (servo_pid.ki > 0.0f)
        {
            next_i = constrain_float(servo_pid.out_i + servo_pid.ki * error * dt,
                                     -integral_limit, integral_limit);
        }
        else
        {
            next_i = 0.0f;
            servo_pid.out_i = 0.0f;
        }
        candidate_out = servo_pid.out_p + next_i + servo_pid.out_d;
        // 双向角度限幅下的条件积分：允许退出饱和，禁止继续向饱和方向累积。
        if (!((candidate_out > servo_pid.outmax && error > 0.0f) ||
              (candidate_out < -servo_pid.outmax && error < 0.0f)))
        {
            servo_pid.out_i = next_i;
        }
    }
    servo_pid.last_error = error;
    servo_pid.out = constrain_float(servo_pid.out_p + servo_pid.out_i + servo_pid.out_d,
                                    -servo_pid.outmax, servo_pid.outmax);
    return servo_pid.out;
}

/*******************************************************************************
 * 函 数 名         : PidLocCtrl
 * 函数功能	   : 位置式PID控制
 * 输    入         : pid, error, t
 * 输    出         : float
 *******************************************************************************/
float PidLocCtrl(pid_param_t *pid, float error, float t)
{
    float next_integrator;
    float next_i;
    float integral_limit;
    float integral_scale;
    float candidate_out;

    if (t <= 0.0f)
    {
        return pid->out;
    }

    pid->out_p = pid->kp * error;
    pid->out_d = pid->kd / t * (error - pid->last_error);
    pid->last_error = error;

    // 保持原有 Ki*t*累积误差的增益含义，真正限制积分输出及内部状态。
    integral_limit = MIN(pid->imax, pid->outmax);
    integral_scale = pid->ki * t;
    if (integral_scale > 0.0f)
    {
        next_integrator = pid->integrator + error;
        next_i = constrain_float(integral_scale * next_integrator, -integral_limit, integral_limit);
        next_integrator = next_i / integral_scale;
    }
    else
    {
        next_integrator = 0.0f;
        next_i = 0.0f;
        pid->integrator = 0.0f;
        pid->out_i = 0.0f;
    }

    // 本工程电机仅前进，实际输出范围 0～outmax；饱和时停止同向积分。
    candidate_out = pid->out_p + next_i + pid->out_d;
    if (!((candidate_out > pid->outmax && error > 0.0f) ||
          (candidate_out < 0.0f && error < 0.0f)))
    {
        pid->integrator = next_integrator;
        pid->out_i = next_i;
    }
    pid->out = constrain_float(pid->out_p + pid->out_i + pid->out_d, 0.0f, pid->outmax);

    return pid->out;
}

/*******************************************************************************
 * 函 数 名         : PidIncCtrl
 * 函数功能	   : 增量式PID控制
 * 输    入         : pid, error, t
 * 输    出         : float
 *******************************************************************************/
float PidIncCtrl(pid_param_t *pid, float error, float t)
{

    pid->out_p = pid->kp * (error - pid->last_error);
    pid->out_i = pid->ki * error * t;
    pid->out_d = pid->kd / t * ((error - pid->last_error) - pid->last_derivative);

    pid->last_derivative = error - pid->last_error;
    pid->last_error = error;

    pid->out += pid->out_p + pid->out_i + pid->out_d;

    pid->out = constrain_float(pid->out, -pid->outmax, pid->outmax);
    return pid->out;
}

/*******************************************************************************
 * 函 数 名         : constrain_float
 * 函数功能         : 浮点型数限幅
 * 输    入         : amt,low,high
 * 输    出         : float
 *******************************************************************************/
float constrain_float(float amt, float low, float high)
{
    return ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt)));
}

/*******************************************************************************
 * 函 数 名         : constrain_short
 * 函数功能         : 短整型数限幅
 * 输    入         : amt,low,high
 * 输    出         : short
 *******************************************************************************/
short constrain_short(short amt, short low, short high)
{
    return ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt)));
}
