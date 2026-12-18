#include "pid.h"
#include "main.h"

// 电机速度环：Kp 决定当前速度误差引起的 PWM 调整幅度，Ki 决定持续误差的积分修正速度。
float speed_KP = 90.0f, speed_KI = 260.0f, speed_KD = 0.0f;
float speed_IMAX = 5000.0f, speed_OUTMAX = 5000.0f;
// 在 main.h 设置直道目标，巡线比例和差速比例共同决定两轮目标。
volatile float speed_target = MOTOR_SPEED_STRAIGHT_DEFAULT;
volatile float speed_track_scale = 1.0f;
volatile float speed_track_diff_ratio = 0.0f;
float speed_real = 0.0;
float speed_pwm = 0.0;

pid_param_t speed_pid_l; // 电机PID
pid_param_t speed_pid_r; // 电机PID

// 舵机 PID 初始参数：Kp 为角度/像素，Ki 为角度/(像素*秒)，Kd 为角度*秒/像素。
// 默认保留原有 0.5 倍比例强度，I/D 初始为零，后续独立标定。
float servo_KP = 0.30f, servo_KI = 0.03f, servo_KD = 0.022f;
pid_param_t servo_pid;
static uint8 servo_pid_started = 0;
static uint8 servo_pid_preserve_integral = 0;
static uint8 speed_diff_inside_started = 0;

static pid_param_t speed_diff_pid = {
    .kp = MOTOR_SPEED_DIFF_KP,
    .ki = MOTOR_SPEED_DIFF_KI,
    .kd = MOTOR_SPEED_DIFF_KD,
    .imax = MOTOR_SPEED_DIFF_MAX_PERCENT / 100.0f,
    .outmax = MOTOR_SPEED_DIFF_MAX_PERCENT / 100.0f,
};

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
    servo_pid_preserve_integral = 0;
}

// ratio 为带方向的积分上限比例；复位 P/D，首帧保留这个积分初值。
void Servo_Pid_PresetIntegral(float ratio)
{
    Servo_Pid_Init(servo_pid.outmax);
    servo_pid.out_i =
        servo_pid.ki > 0.0f ? constrain_float(ratio, -1.0f, 1.0f) * MIN(servo_pid.imax, servo_pid.outmax) : 0.0f;
    servo_pid.out = servo_pid.out_i;
    servo_pid_preserve_integral = 1;
}

static float pid_signed_ctrl(pid_param_t *pid, float error, float dt, uint8 use_history, uint8 preserve_integral)
{
    float next_i;
    float candidate_out;
    float integral_limit = MIN(pid->imax, pid->outmax);

    pid->out_p = pid->kp * error;
    // 首帧或长时间未更新时关闭微分；环内保留已有积分，避免预置值被首帧清零。
    if (!use_history || !(dt > 0.0f && dt <= 0.2f))
    {
        if (!preserve_integral || pid->ki <= 0.0f)
            pid->out_i = 0.0f;
        pid->out_d = 0.0f;
    }
    else
    {
        pid->out_d = pid->kd * (error - pid->last_error) / dt;
        if (pid->ki > 0.0f)
        {
            next_i = constrain_float(pid->out_i + pid->ki * error * dt, -integral_limit, integral_limit);
        }
        else
        {
            next_i = 0.0f;
            pid->out_i = 0.0f;
        }
        candidate_out = pid->out_p + next_i + pid->out_d;
        // 双向限幅下的条件积分：允许退出饱和，禁止继续向饱和方向累积。
        if (!((candidate_out > pid->outmax && error > 0.0f) || (candidate_out < -pid->outmax && error < 0.0f)))
        {
            pid->out_i = next_i;
        }
    }
    pid->last_error = error;
    pid->out = constrain_float(pid->out_p + pid->out_i + pid->out_d, -pid->outmax, pid->outmax);
    return pid->out;
}

float Servo_Pid_Ctrl(float error, float dt)
{
    float output = pid_signed_ctrl(&servo_pid, error, dt, servo_pid_started, servo_pid_preserve_integral);
    servo_pid_started = 1;
    return output;
}

void Speed_Diff_Pid_Reset(void)
{
    speed_track_diff_ratio = 0.0f;
    Pid_Param_Init(&speed_diff_pid, speed_diff_pid.kp, speed_diff_pid.ki, speed_diff_pid.kd, speed_diff_pid.imax,
                   speed_diff_pid.outmax);
    speed_diff_inside_started = 0;
}

// 进入环内时一次性预置差速积分，立即下发内外轮目标速度比例。
void Speed_Diff_Pid_PresetIntegral(float ratio)
{
    Speed_Diff_Pid_Reset();
    speed_diff_pid.out_i = speed_diff_pid.ki > 0.0f
                               ? constrain_float(ratio, -1.0f, 1.0f) * MIN(speed_diff_pid.imax, speed_diff_pid.outmax)
                               : 0.0f;
    speed_diff_pid.out = speed_diff_pid.out_i;
    speed_track_diff_ratio = speed_diff_pid.out;
}

// 环内误差即使为零或者改变符号，也保留并持续更新积分。
void Speed_Diff_Pid_UpdateInside(float error, float dt)
{
    speed_track_diff_ratio = pid_signed_ctrl(&speed_diff_pid, error, dt, speed_diff_inside_started, 1);
    speed_diff_inside_started = 1;
}

void Speed_Diff_Pid_GetGains(float *kp, float *ki, float *kd)
{
    *kp = speed_diff_pid.kp;
    *ki = speed_diff_pid.ki;
    *kd = speed_diff_pid.kd;
}

void Speed_Diff_Pid_SetGains(float kp, float ki, float kd)
{
    if (kp == speed_diff_pid.kp && ki == speed_diff_pid.ki && kd == speed_diff_pid.kd)
        return;

    // 参数变更后清除积分和微分历史，下一帧按新参数计算差速。
    uint32 irq_state = interrupt_global_disable();
    Pid_Param_Init(&speed_diff_pid, kp, ki, kd, speed_diff_pid.imax, speed_diff_pid.outmax);
    speed_diff_inside_started = 0;
    interrupt_global_enable(irq_state);
}

// 输入为超过介入阈值的有符号像素偏差，输出为基础速度的有符号比例。
void Speed_Diff_Pid_Update(float error, float dt)
{
    if (error == 0.0f)
    {
        Speed_Diff_Pid_Reset();
        return;
    }

    // 转向换边时重新计算，避免带入上一弯的积分和微分。
    float ratio = pid_signed_ctrl(&speed_diff_pid, error, dt, error * speed_diff_pid.last_error > 0.0f, 0);
    // 回正时微分可以减小差速，但禁止把差速反向施加到当前弯道。
    speed_track_diff_ratio = error > 0.0f ? MAX(ratio, 0.0f) : MIN(ratio, 0.0f);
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
    if (!((candidate_out > pid->outmax && error > 0.0f) || (candidate_out < 0.0f && error < 0.0f)))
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
