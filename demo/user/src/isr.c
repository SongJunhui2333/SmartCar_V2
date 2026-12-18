/*********************************************************************************************************************
 * RT1064DVL6A Opensourec Library 即（RT1064DVL6A 开源库）是一个基于官方 SDK 接口的第三方开源库
 * Copyright (c) 2022 SEEKFREE 逐飞科技
 *
 * 本文件是 RT1064DVL6A 开源库的一部分
 *
 * RT1064DVL6A 开源库 是免费软件
 * 您可以根据自由软件基金会发布的 GPL（GNU General Public License，即 GNU通用公共许可证）的条款
 * 即 GPL 的第3版（即 GPL3.0）或（您选择的）任何后来的版本，重新发布和/或修改它
 *
 * 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
 * 甚至没有隐含的适销性或适合特定用途的保证
 * 更多细节请参见 GPL
 *
 * 您应该在收到本开源库的同时收到一份 GPL 的副本
 * 如果没有，请参阅<https://www.gnu.org/licenses/>
 *
 * 额外注明：
 * 本开源库使用 GPL3.0 开源许可证协议 以上许可申明为译文版本
 * 许可申明英文版在 libraries/doc 文件夹下的 GPL3_permission_statement.txt 文件中
 * 许可证副本在 libraries 文件夹下 即该文件夹下的 LICENSE 文件
 * 欢迎各位使用并传播本程序 但修改内容时必须保留逐飞科技的版权声明（即本声明）
 *
 * 文件名称          isr
 * 公司名称          成都逐飞科技有限公司
 * 版本信息          查看 libraries/doc 文件夹内 version 文件 版本说明
 * 开发环境          IAR 8.32.4 or MDK 5.33
 * 适用平台          RT1064DVL6A
 * 店铺链接          https://seekfree.taobao.com/
 *
 * 修改记录
 * 日期              作者                备注
 * 2022-09-21        SeekFree            first version
 ********************************************************************************************************************/

// #include "camera_stream.h"
#include "isr.h"
#include "main.h"
#include "zf_common_headfile.h"

volatile int16 encoder_data_1 = 0;
volatile int16 encoder_data_2 = 0;
// 两轮实际有符号计数的总和，保留半计数精度；主循环关中断读取。
volatile int64_t encoder_sum_counts = 0;
volatile uint8 motors_stopped = 0;
static volatile uint8 stopped_samples = 0;
#define MOTOR_STOP_CONFIRM_SAMPLES 5u
int16 encoder_data_3 = 0;
int16 encoder_data_4 = 0;

// 电机编码器低通滤波：新采样的权重为 0~1，调大跟随更快，调小更平滑。
#define SPEED_FILTER_ALPHA (0.55f)
static float speed_filtered_l = 0.0f;
static float speed_filtered_r = 0.0f;
static uint8 speed_filter_initialized = 0;

volatile uint8 zebra_stop_waiting;
static volatile uint32 zebra_stop_started_us;
static volatile uint8 reverse_stop_active;
static volatile uint32 reverse_stop_started_us, reverse_stop_duration_us;

typedef struct
{
    uint8 reverse;
    uint8 pwm_active;
} motor_output_t;

static motor_output_t motor_left_output, motor_right_output;

// 正常速度环仍为位置式 PID。超速时按最新计数直接制动，避免滤波延迟。
static float motor_speed_control(pid_param_t *pid, float target, float measured, int16 raw_speed)
{
    if (target <= 0.0f)
        return 0.0f;

    float error = target - measured;
    float overspeed = (float)raw_speed - target;
    if (MOTOR_SPEED_BRAKE_ENABLE && overspeed > MOTOR_SPEED_BRAKE_START_ERROR)
    {
        // 清除累积的正向积分，反打期间不累积 PID；退出时保留最近误差。
        Pid_Param_Init(pid, pid->kp, pid->ki, pid->kd, pid->imax, pid->outmax);
        pid->last_error = error;
        float ratio = constrain_float((overspeed - MOTOR_SPEED_BRAKE_START_ERROR) /
                                      (float)(MOTOR_SPEED_BRAKE_FULL_ERROR - MOTOR_SPEED_BRAKE_START_ERROR),
                                      0.0f, 1.0f);
        return -ratio * MOTOR_SPEED_BRAKE_MAX_DUTY;
    }

    // 原始速度回到目标附近就解除反打，普通速度环继续闭环控制。
    return PidLocCtrl(pid, error, 0.01f);
}

static float motor_apply_speed_pwm(motor_output_t *output, pwm_channel_enum pwm, gpio_pin_enum dir,
                                   uint8 forward_level, float command)
{
    uint8 reverse = command < 0.0f;
    uint32 duty = (uint32)constrain_float(reverse ? -command : command, 0.0f, PWM_DUTY_MAX);
    if (duty > 0 && reverse != output->reverse)
    {
        // PWM 寄存器在周期边界更新。换向前先保持一个 10 ms 控制周期的零占空比。
        if (output->pwm_active)
        {
            pwm_set_duty(pwm, 0);
            output->pwm_active = 0;
            return 0.0f;
        }
        gpio_set_level(dir, reverse ? !forward_level : forward_level);
        output->reverse = reverse;
    }
    pwm_set_duty(pwm, duty);
    output->pwm_active = duty > 0;
    return (float)duty;
}

/* Main-loop caller masks interrupts; duration=0 cancels a pending reverse stop. */
void Motor_SetReverseStop(uint32 duration_ms)
{
    uint8 active = duration_ms > 0 && MOTOR_ZEBRA_REVERSE_DUTY > 0;
    if (reverse_stop_active || zebra_stop_waiting || active)
    {
        stopped_samples = 0;
        motors_stopped = 0;
    }
    zebra_stop_waiting = 0;
    Speed_Diff_Pid_Reset();
    pwm_set_duty(MOTOR1_PWM, 0);
    pwm_set_duty(MOTOR2_PWM, 0);
    gpio_set_level(MOTOR1_DIR, active ? !MOTOR1_FORWARD_DIR_LEVEL : MOTOR1_FORWARD_DIR_LEVEL);
    gpio_set_level(MOTOR2_DIR, active ? !MOTOR2_FORWARD_DIR_LEVEL : MOTOR2_FORWARD_DIR_LEVEL);
    if (active)
    {
        pwm_set_duty(MOTOR1_PWM, MOTOR_ZEBRA_REVERSE_DUTY);
        pwm_set_duty(MOTOR2_PWM, MOTOR_ZEBRA_REVERSE_DUTY);
    }
    // 同步正常速度环的实际输出状态，斑马线制动仍使用原有独立时序。
    motor_left_output.reverse = motor_right_output.reverse = active;
    motor_left_output.pwm_active = motor_right_output.pwm_active = active;
    speed_pwm = active ? MOTOR_ZEBRA_REVERSE_DUTY : 0.0f;
    reverse_stop_duration_us = duration_ms * 1000u;
    reverse_stop_started_us = timer_get(GPT_TIM_1);
    reverse_stop_active = active;
}

/* Transition without waiting for the main loop or another camera image. */
static void begin_zebra_reverse(void)
{
    speed_target = 0.0f;
    Pid_Param_Init(&speed_pid_l, speed_pid_l.kp, speed_pid_l.ki, speed_pid_l.kd,
                   speed_pid_l.imax, speed_pid_l.outmax);
    Pid_Param_Init(&speed_pid_r, speed_pid_r.kp, speed_pid_r.ki, speed_pid_r.kd,
                   speed_pid_r.imax, speed_pid_r.outmax);
    Motor_SetReverseStop(MOTOR_ZEBRA_REVERSE_MS);
}

/* Caller masks interrupts. Repeated requests preserve the original deadline. */
uint8 Motor_StartZebraStop(void)
{
    if (zebra_stop_waiting || reverse_stop_active || speed_target <= 0.0f) return 0;
    zebra_stop_started_us = timer_get(GPT_TIM_1);
    zebra_stop_waiting = 1;
    if (MOTOR_ZEBRA_FORWARD_MS == 0) begin_zebra_reverse();
    return 1;
}

void CSI_IRQHandler(void)
{
    CSI_DriverIRQHandler(); // 调用SDK自带的中断函数 这个函数最后会调用我们设置的回调函数
    __DSB();                // 数据同步隔离
}

void SysTick_Handler(void)
{
}

void PIT_IRQHandler(void)
{
    if (pit_flag_get(PIT_CH0))
    {
        // 获取编码器读数
        encoder_data_1 = encoder_get_count(ENCODER_1); // 获取编码器计数
        encoder_clear_count(ENCODER_1);                // 清空编码器计数
        encoder_data_2 = -encoder_get_count(ENCODER_2);
        encoder_clear_count(ENCODER_2);
        // 每个 10 ms 周期都累计，图像处理再慢也不会遗漏中间采样。
        encoder_sum_counts += (int32)encoder_data_1 + (int32)encoder_data_2;

        if (zebra_stop_waiting &&
            (uint32)(timer_get(GPT_TIM_1) - zebra_stop_started_us) >= MOTOR_ZEBRA_FORWARD_MS * 1000u)
            begin_zebra_reverse();

        /* The timer runs in PIT even when no camera frame arrives. */
        if (reverse_stop_active &&
            (speed_target != 0.0f ||
             (uint32)(timer_get(GPT_TIM_1) - reverse_stop_started_us) >= reverse_stop_duration_us))
            Motor_SetReverseStop(0);

        /* Five zero-motion samples at 10 ms confirm parked-only servo control. */
        if (speed_target == 0.0f && !reverse_stop_active && encoder_data_1 == 0 && encoder_data_2 == 0)
        {
            if (stopped_samples < MOTOR_STOP_CONFIRM_SAMPLES) ++stopped_samples;
        }
        else stopped_samples = 0;
        motors_stopped = stopped_samples >= MOTOR_STOP_CONFIRM_SAMPLES;

        // 首次采样直接初始化，随后每 10 ms 独立更新左右轮滤波状态。
        if (!speed_filter_initialized)
        {
            speed_filtered_l = (float)encoder_data_1;
            speed_filtered_r = (float)encoder_data_2;
            speed_filter_initialized = 1;
        }
        else
        {
            speed_filtered_l += SPEED_FILTER_ALPHA * ((float)encoder_data_1 - speed_filtered_l);
            speed_filtered_r += SPEED_FILTER_ALPHA * ((float)encoder_data_2 - speed_filtered_r);
        }

        if (!reverse_stop_active)
        {
            // 外轮加速、内轮减速，差速限幅保证两轮目标仍为前进。
            float base_target = speed_target * speed_track_scale;
            float delta = base_target * speed_track_diff_ratio;
            float target_left = base_target - delta;
            float target_right = base_target + delta;
            // 左右轮独立计算，减速时也能闭环维持弯道差速目标。
            speed_real = speed_filtered_l;
            float command_left = motor_speed_control(&speed_pid_l, target_left, speed_real, encoder_data_1);
            speed_pwm = motor_apply_speed_pwm(&motor_left_output, MOTOR1_PWM, MOTOR1_DIR,
                                              MOTOR1_FORWARD_DIR_LEVEL, command_left);
            speed_real = speed_filtered_r;
            float command_right = motor_speed_control(&speed_pid_r, target_right, speed_real, encoder_data_2);
            speed_pwm = motor_apply_speed_pwm(&motor_right_output, MOTOR2_PWM, MOTOR2_DIR,
                                              MOTOR2_FORWARD_DIR_LEVEL, command_right);
        }
        else
        {
            speed_real = speed_filtered_r;
        }

        pit_flag_clear(PIT_CH0);
    }

    if (pit_flag_get(PIT_CH1))
    {
        pit_flag_clear(PIT_CH1);
    }

    if (pit_flag_get(PIT_CH2))
    {
        pit_flag_clear(PIT_CH2);
    }

    if (pit_flag_get(PIT_CH3))
    {
        pit_flag_clear(PIT_CH3);
    }

    __DSB();
}

void LPUART1_IRQHandler(void)
{
    // CameraStream_TxIRQ();
    if (kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART1))
    {
        // 接收中断
#if DEBUG_UART_USE_INTERRUPT       // 如果开启 debug 串口中断
        debug_interrupr_handler(); // 调用 debug 串口接收处理函数 数据会被 debug 环形缓冲区读取
#endif                             // 如果修改了 DEBUG_UART_INDEX 那这段代码需要放到对应的串口中断去
    }

    LPUART_ClearStatusFlags(LPUART1, kLPUART_RxOverrunFlag); // 不允许删除
}

void LPUART2_IRQHandler(void)
{
    if (kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART2))
    {
        // 接收中断
    }

    LPUART_ClearStatusFlags(LPUART2, kLPUART_RxOverrunFlag); // 不允许删除
}

void LPUART3_IRQHandler(void)
{
    if (kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART3))
    {
        // 接收中断
    }

    LPUART_ClearStatusFlags(LPUART3, kLPUART_RxOverrunFlag); // 不允许删除
}

void LPUART4_IRQHandler(void)
{
    if (kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART4))
    {
        // 接收中断
        if (NULL != flexio_camera_uart_handler)
        {
            flexio_camera_uart_handler();
        }
    }

    LPUART_ClearStatusFlags(LPUART4, kLPUART_RxOverrunFlag); // 不允许删除
}

void LPUART5_IRQHandler(void)
{
    if (kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART5))
    {
        // 接收中断
        if (NULL != camera_uart_handler)
        {
            camera_uart_handler();
        }
    }

    LPUART_ClearStatusFlags(LPUART5, kLPUART_RxOverrunFlag); // 不允许删除
}

void LPUART6_IRQHandler(void)
{
    if (kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART6))
    {
        // 接收中断
    }

    LPUART_ClearStatusFlags(LPUART6, kLPUART_RxOverrunFlag); // 不允许删除
}

void LPUART8_IRQHandler(void)
{
    if (kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART8))
    {
        // 接收中断
        if (NULL != wireless_module_uart_handler)
        {
            wireless_module_uart_handler();
        }
    }

    LPUART_ClearStatusFlags(LPUART8, kLPUART_RxOverrunFlag); // 不允许删除
}

void GPIO1_Combined_0_15_IRQHandler(void)
{
    if (exti_flag_get(B0))
    {
        exti_flag_clear(B0); // 清除中断标志位
    }
}

void GPIO1_Combined_16_31_IRQHandler(void)
{
    if (exti_flag_get(B16))
    {
        exti_flag_clear(B16); // 清除中断标志位
    }
}

void GPIO2_Combined_0_15_IRQHandler(void)
{
    // 勿删除此IF语句
    if (NULL != flexio_camera_vsync_handler)
    {
        flexio_camera_vsync_handler();
    }

    if (exti_flag_get(C0))
    {
        exti_flag_clear(C0); // 清除中断标志位
    }
}

void GPIO2_Combined_16_31_IRQHandler(void)
{
    // -----------------* ToF INT 更新中断 预置中断处理函数 *-----------------
    // tof_module_exti_handler();
    // -----------------* ToF INT 更新中断 预置中断处理函数 *-----------------

    if (exti_flag_get(C16))
    {
        exti_flag_clear(C16); // 清除中断标志位
    }
}

void GPIO3_Combined_0_15_IRQHandler(void)
{

    if (exti_flag_get(D4))
    {
        exti_flag_clear(D4); // 清除中断标志位
    }
}

/*
中断函数名称，用于设置对应功能的中断函数
Sample usage:当前启用了周期定时器中断
void PIT_IRQHandler(void)
{
    //务必清除标志位
    __DSB();
}
记得进入中断后清除标志位
CTI0_ERROR_IRQHandler
CTI1_ERROR_IRQHandler
CORE_IRQHandler
FLEXRAM_IRQHandler
KPP_IRQHandler
TSC_DIG_IRQHandler
GPR_IRQ_IRQHandler
LCDIF_IRQHandler
CSI_IRQHandler
PXP_IRQHandler
WDOG2_IRQHandler
SNVS_HP_WRAPPER_IRQHandler
SNVS_HP_WRAPPER_TZ_IRQHandler
SNVS_LP_WRAPPER_IRQHandler
CSU_IRQHandler
DCP_IRQHandler
DCP_VMI_IRQHandler
Reserved68_IRQHandler
TRNG_IRQHandler
SJC_IRQHandler
BEE_IRQHandler
PMU_EVENT_IRQHandler
Reserved78_IRQHandler
TEMP_LOW_HIGH_IRQHandler
TEMP_PANIC_IRQHandler
USB_PHY1_IRQHandler
USB_PHY2_IRQHandler
ADC1_IRQHandler
ADC2_IRQHandler
DCDC_IRQHandler
Reserved86_IRQHandler
Reserved87_IRQHandler
GPIO1_INT0_IRQHandler
GPIO1_INT1_IRQHandler
GPIO1_INT2_IRQHandler
GPIO1_INT3_IRQHandler
GPIO1_INT4_IRQHandler
GPIO1_INT5_IRQHandler
GPIO1_INT6_IRQHandler
GPIO1_INT7_IRQHandler
GPIO1_Combined_0_15_IRQHandler
GPIO1_Combined_16_31_IRQHandler
GPIO2_Combined_0_15_IRQHandler
GPIO2_Combined_16_31_IRQHandler
GPIO3_Combined_0_15_IRQHandler
GPIO3_Combined_16_31_IRQHandler
GPIO4_Combined_0_15_IRQHandler
GPIO4_Combined_16_31_IRQHandler
GPIO5_Combined_0_15_IRQHandler
GPIO5_Combined_16_31_IRQHandler
WDOG1_IRQHandler
RTWDOG_IRQHandler
EWM_IRQHandler
CCM_1_IRQHandler
CCM_2_IRQHandler
GPC_IRQHandler
SRC_IRQHandler
Reserved115_IRQHandler
GPT1_IRQHandler
GPT2_IRQHandler
PWM1_0_IRQHandler
PWM1_1_IRQHandler
PWM1_2_IRQHandler
PWM1_3_IRQHandler
PWM1_FAULT_IRQHandler
SEMC_IRQHandler
USB_OTG2_IRQHandler
USB_OTG1_IRQHandler
XBAR1_IRQ_0_1_IRQHandler
XBAR1_IRQ_2_3_IRQHandler
ADC_ETC_IRQ0_IRQHandler
ADC_ETC_IRQ1_IRQHandler
ADC_ETC_IRQ2_IRQHandler
ADC_ETC_ERROR_IRQ_IRQHandler
PIT_IRQHandler
ACMP1_IRQHandler
ACMP2_IRQHandler
ACMP3_IRQHandler
ACMP4_IRQHandler
Reserved143_IRQHandler
Reserved144_IRQHandler
ENC1_IRQHandler
ENC2_IRQHandler
ENC3_IRQHandler
ENC4_IRQHandler
TMR1_IRQHandler
TMR2_IRQHandler
TMR3_IRQHandler
TMR4_IRQHandler
PWM2_0_IRQHandler
PWM2_1_IRQHandler
PWM2_2_IRQHandler
PWM2_3_IRQHandler
PWM2_FAULT_IRQHandler
PWM3_0_IRQHandler
PWM3_1_IRQHandler
PWM3_2_IRQHandler
PWM3_3_IRQHandler
PWM3_FAULT_IRQHandler
PWM4_0_IRQHandler
PWM4_1_IRQHandler
PWM4_2_IRQHandler
PWM4_3_IRQHandler
PWM4_FAULT_IRQHandler
Reserved171_IRQHandler
GPIO6_7_8_9_IRQHandler*/
