"""Test production VOFA parsing, PIT stop confirmation and steering together."""
import argparse
from pathlib import Path
import re
import subprocess
import tempfile


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--compiler', required=True)
    args = parser.parse_args()
    demo = Path(__file__).resolve().parents[2]
    source = (demo / 'user/src/main.c').read_text(encoding='utf-8')
    steering = source[source.index('static track_ring_state_t steering_previous_state'):
                      source.index('\nint main(void)', source.index('static track_ring_state_t steering_previous_state'))]
    speed_start = source.index('static void update_track_speed(')
    speed_control = source[speed_start:source.index('\n/*', speed_start)]
    assert source.count("update_track_speed(mid_err, servo_dt, elements);") == 1
    assert source.index("Vofa_Tuning_ApplyPending();") < source.index("update_track_speed(mid_err, servo_dt, elements);")
    assert source.count("Vofa_Tuning_StopForTrack();") == 2
    command_update = re.search(r'if \(Vofa_Tuning_TakeServoUpdate\(\)\)\s+apply_steering\([^;]+;', source).group(0)
    isr = (demo / 'user/src/isr.c').read_text(encoding='utf-8')
    shared = isr[isr.index('volatile int16 encoder_data_1'):isr.index('void CSI_IRQHandler')]
    pit = isr[isr.index('void PIT_IRQHandler'):isr.index('void LPUART1_IRQHandler')]
    board = (demo / 'user/inc/main.h').read_text(encoding='utf-8')
    definitions = '\n'.join(re.search(r'^#define ' + name + r'\b.*$', board, re.M).group(0) for name in (
        'SERVO_MOTOR_L_MAX', 'SERVO_MOTOR_R_MAX', 'SERVO_MOTOR_FREQ', 'SERVO_MOTOR_DUTY',
        'MOTOR_ZEBRA_FORWARD_MS', 'MOTOR_ZEBRA_REVERSE_MS', 'MOTOR_ZEBRA_REVERSE_DUTY',
        'MOTOR1_FORWARD_DIR_LEVEL', 'MOTOR2_FORWARD_DIR_LEVEL',
        'MOTOR_SPEED_STRAIGHT_DEFAULT', 'MOTOR_SPEED_ERROR_DEADBAND_PX', 'MOTOR_SPEED_ERROR_FULL_PX',
        'MOTOR_SPEED_CURVE_PERCENT', 'MOTOR_SPEED_RING_PERCENT',
        'MOTOR_SPEED_DIFF_START_PX', 'MOTOR_SPEED_DIFF_KP', 'MOTOR_SPEED_DIFF_KI',
        'MOTOR_SPEED_DIFF_KD', 'MOTOR_SPEED_DIFF_MAX_PERCENT'))
    common = r'''
#ifndef VOFA_TEST_COMMON
#define VOFA_TEST_COMMON
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint8_t uint8;
typedef uint16_t uint16;
typedef uint32_t uint32;
typedef int16_t int16;
#define MIN(a,b) ((a)<(b)?(a):(b))
#define MAX(a,b) ((a)>(b)?(a):(b))
#define GPT_TIM_1 1
#define DEBUG_RING_BUFFER_LEN 128
#define PWM_DUTY_MAX 10000
#define SERVO_MOTOR_PWM 42
#define MOTOR1_PWM 1
#define MOTOR2_PWM 2
#define MOTOR1_DIR 3
#define MOTOR2_DIR 4
#define GPIO_LOW 0
#define GPIO_HIGH 1
#define ENCODER_1 1
#define ENCODER_2 2
#define PIT_CH0 0
#define PIT_CH1 1
#define PIT_CH2 2
#define PIT_CH3 3
#define __DSB() ((void)0)
uint32 timer_get(unsigned timer);
uint32 interrupt_global_disable(void);
void interrupt_global_enable(uint32 state);
uint32 debug_read_ring_buffer(uint8 *out,uint32 size);
unsigned pit_flag_get(unsigned channel);
void pit_flag_clear(unsigned channel);
int16 encoder_get_count(unsigned encoder);
void encoder_clear_count(unsigned encoder);
void pwm_set_duty(unsigned pin,uint32 duty);
void gpio_set_level(unsigned pin,unsigned level);
#endif
'''
    harness = r'''
#include "main.h"
#include "pid.h"
#include "isr.h"
#include "vofa_tuning.h"
#include "track_elements.h"
#include <stdlib.h>
#define CHECK(x) do {if(!(x)){fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x);exit(1);}}while(0)
static uint8 received[512];
static uint32 rx_length,clock_us,last_servo_duty,servo_writes;
static uint32 motor_duty[2];
static uint8 motor_direction[2];
static int16 encoder_left,encoder_right;
static track_elements_status_t status;
static const float servo_motor_duty_middle=(SERVO_MOTOR_L_MAX+SERVO_MOTOR_R_MAX)/2.0f;
uint32 timer_get(unsigned timer) {CHECK(timer==GPT_TIM_1);return clock_us;}
uint32 interrupt_global_disable(void) {return 0;}
void interrupt_global_enable(uint32 state) {(void)state;}
uint32 debug_read_ring_buffer(uint8 *out,uint32 size)
{
    uint32 n=rx_length<size?rx_length:size;
    memcpy(out,received,n);memmove(received,received+n,rx_length-n);rx_length-=n;return n;
}
unsigned pit_flag_get(unsigned channel) {return channel==PIT_CH0;}
void pit_flag_clear(unsigned channel) {CHECK(channel==PIT_CH0);}
int16 encoder_get_count(unsigned encoder) {return encoder==ENCODER_1?encoder_left:encoder_right;}
void encoder_clear_count(unsigned encoder) {(void)encoder;}
void gpio_set_level(unsigned pin,unsigned level)
{
    CHECK(pin==MOTOR1_DIR||pin==MOTOR2_DIR);
    unsigned wheel=pin==MOTOR1_DIR?0:1;
    CHECK(level<=1);
    if(motor_direction[wheel]!=level)CHECK(motor_duty[wheel]==0);
    motor_direction[wheel]=(uint8)level;
}
void pwm_set_duty(unsigned pin,uint32 duty)
{
    if(pin==SERVO_MOTOR_PWM)
    {
        CHECK(duty>=(uint32)SERVO_MOTOR_DUTY(MIN(SERVO_MOTOR_L_MAX,SERVO_MOTOR_R_MAX)));
        CHECK(duty<=(uint32)SERVO_MOTOR_DUTY(MAX(SERVO_MOTOR_L_MAX,SERVO_MOTOR_R_MAX)));
        last_servo_duty=duty;++servo_writes;
    }
    else
    {
        CHECK((pin==MOTOR1_PWM||pin==MOTOR2_PWM)&&duty<=5000u);
        motor_duty[pin==MOTOR1_PWM?0:1]=duty;
    }
}
const track_elements_status_t *TrackElements_Status(void) {return &status;}
void TrackElements_Init(void) {memset(&status,0,sizeof(status));}
''' + shared + pit + steering + speed_control + r'''
static void poll_main(void)
{
    Vofa_Tuning_Poll();
''' + command_update + r'''
}
static void send_command(const char *text)
{
    CHECK(strlen(text)<=sizeof(received));memcpy(received,text,strlen(text));rx_length=(uint32)strlen(text);
    do {poll_main();} while(rx_length);
}
static void tick(int16 left,int16 right)
{encoder_left=left;encoder_right=right;clock_us+=10000u;PIT_IRQHandler();}
static void near_angle(float actual,float expected)
{CHECK(actual-expected<0.001f&&expected-actual<0.001f);}
static void manual_angle(float expected)
{
    near_angle(Vofa_Tuning_StoppedServoAngle(servo_motor_duty_middle),expected);
    CHECK(last_servo_duty==(uint32)SERVO_MOTOR_DUTY(expected));
    /* A subsequent camera/PID angle cannot override a parked manual angle. */
    near_angle(apply_steering(servo_motor_duty_middle+4),expected);
}
static void check_track_speed(void)
{
    float deadband = MOTOR_SPEED_ERROR_DEADBAND_PX;
    float full_error = MOTOR_SPEED_ERROR_FULL_PX;
    float curve_scale = MOTOR_SPEED_CURVE_PERCENT / 100.0f;
    float ring_cap = MOTOR_SPEED_RING_PERCENT / 100.0f;
    send_command("target=40;");

    update_track_speed(0.0f, 0.02f, &status);
    near_angle(speed_track_scale, 1.0f);
    update_track_speed(deadband, 0.02f, &status);
    near_angle(speed_track_scale, 1.0f);
    update_track_speed(-(deadband + full_error) / 2.0f, 0.02f, &status);
    near_angle(speed_track_scale, (1.0f + curve_scale) / 2.0f);
    update_track_speed(full_error + 1.0f, 0.02f, &status);
    near_angle(speed_track_scale, curve_scale);

    const track_ring_state_t ring_states[] = {
        TRACK_RING_APPROACH, TRACK_RING_ENTER, TRACK_RING_INSIDE, TRACK_RING_EXIT, TRACK_RING_GUIDE
    };
    for (unsigned i = 0; i < sizeof(ring_states) / sizeof(ring_states[0]); ++i)
    {
        status.ring_state = ring_states[i];
        update_track_speed(0.0f, 0.02f, &status);
        near_angle(speed_track_scale, ring_cap);
        update_track_speed(-full_error, 0.02f, &status);
        near_angle(speed_track_scale, MIN(ring_cap, curve_scale));
        near_angle(speed_track_diff_ratio, 0.0f);
    }

    status.ring_state = TRACK_RING_NORMAL;
    status.stop_requested = 1;
    update_track_speed(0.0f, 0.02f, &status);
    near_angle(speed_track_scale, MIN(ring_cap, curve_scale));
    status.stop_requested = 0;

    float diff_limit = MOTOR_SPEED_DIFF_MAX_PERCENT / 100.0f;
    float ratio = MIN(MOTOR_SPEED_DIFF_KP * MAX(full_error - MOTOR_SPEED_DIFF_START_PX, 0.0f), diff_limit);
    update_track_speed(full_error, 0.02f, &status);
    tick(10, -20);
    near_angle(speed_pid_l.last_error + speed_filtered_l, 40.0f * curve_scale * (1.0f - ratio));
    near_angle(speed_pid_r.last_error + speed_filtered_r, 40.0f * curve_scale * (1.0f + ratio));

    send_command("target=30;");
    update_track_speed(-full_error, 0.02f, &status);
    tick(10, -20);
    near_angle(speed_pid_l.last_error + speed_filtered_l, 30.0f * curve_scale * (1.0f + ratio));
    near_angle(speed_pid_r.last_error + speed_filtered_r, 30.0f * curve_scale * (1.0f - ratio));

    update_track_speed(0.0f, 0.02f, &status);
    near_angle(speed_track_scale, 1.0f);
    send_command("stop;");
    update_track_speed(full_error, 0.02f, &status);
    tick(0, 0);
    CHECK(speed_target == 0.0f && motor_duty[0] == 0 && motor_duty[1] == 0);
    near_angle(speed_track_scale, 1.0f);
    puts("PASS: track speed curve, ring limits, VOFA base speed and stop priority.");
}

static void check_track_differential(void)
{
    const float dt = 0.02f;
    const float start = MOTOR_SPEED_DIFF_START_PX;
    const float limit = MOTOR_SPEED_DIFF_MAX_PERCENT / 100.0f;
    send_command("target=40;");

    update_track_speed(start, dt, &status);
    near_angle(speed_track_diff_ratio, 0.0f);
    update_track_speed(start + 2.0f, dt, &status);
    near_angle(speed_track_diff_ratio, MIN(2.0f * MOTOR_SPEED_DIFF_KP, limit));
    update_track_speed(start + 3.0f, dt, &status);
    float expected = 3.0f * MOTOR_SPEED_DIFF_KP + 3.0f * MOTOR_SPEED_DIFF_KI * dt + MOTOR_SPEED_DIFF_KD / dt;
    near_angle(speed_track_diff_ratio, MIN(expected, limit));
    update_track_speed(-(start + 2.0f), dt, &status);
    near_angle(speed_track_diff_ratio, -MIN(2.0f * MOTOR_SPEED_DIFF_KP, limit));
    update_track_speed(-(start + 50.0f), 0.25f, &status);
    near_angle(speed_track_diff_ratio, -MIN(50.0f * MOTOR_SPEED_DIFF_KP, limit));
    update_track_speed(-start, dt, &status);
    near_angle(speed_track_diff_ratio, 0.0f);

    update_track_speed(start + 4.0f, dt, &status);
    status.ring_state = TRACK_RING_APPROACH;
    update_track_speed(start + 4.0f, dt, &status);
    near_angle(speed_track_diff_ratio, 0.0f);
    status.ring_state = TRACK_RING_NORMAL;

    update_track_speed(start + 4.0f, dt, &status);
    near_angle(speed_track_diff_ratio, MIN(4.0f * MOTOR_SPEED_DIFF_KP, limit));
    status.stop_requested = 1;
    update_track_speed(0.0f, dt, &status);
    near_angle(speed_track_diff_ratio, MIN(4.0f * MOTOR_SPEED_DIFF_KP, limit));
    status.stop_requested = 0;
    send_command("stop;");
    near_angle(speed_track_diff_ratio, 0.0f);
    send_command("target=40;");
    tick(10, -20);
    near_angle(speed_pid_l.last_error + speed_filtered_l, speed_pid_r.last_error + speed_filtered_r);
    send_command("stop;");
    puts("PASS: differential PID threshold, P/I/D response, direction, limit, ring and stop/restart.");
}

static void check_differential_tuning(void)
{
    const float start = MOTOR_SPEED_DIFF_START_PX;
    const float dt = 0.02f;
    const float limit = MOTOR_SPEED_DIFF_MAX_PERCENT / 100.0f;
    float kp, ki, kd;
    send_command("target=40;");
    update_track_speed(start + 3.0f, dt, &status);
    update_track_speed(start + 4.0f, dt, &status);

    send_command("diff_kp=0.02;servo_ki=0.01;diff_ki:0.05;diff_kd=0.0005;");
    Speed_Diff_Pid_GetGains(&kp, &ki, &kd);
    near_angle(kp, MOTOR_SPEED_DIFF_KP);
    near_angle(ki, MOTOR_SPEED_DIFF_KI);
    near_angle(kd, MOTOR_SPEED_DIFF_KD);
    near_angle(servo_pid.ki, 0.02f);

    Vofa_Tuning_ApplyPending();
    send_command("diff_get;");
    Speed_Diff_Pid_GetGains(&kp, &ki, &kd);
    near_angle(kp, 0.02f);
    near_angle(ki, 0.05f);
    near_angle(kd, 0.0005f);
    near_angle(servo_pid.kp, 0.45f);
    near_angle(servo_pid.ki, 0.01f);
    near_angle(servo_pid.kd, 0.003f);
    near_angle(speed_pid_l.kp, speed_KP);
    near_angle(speed_pid_r.ki, speed_KI);

    update_track_speed(start + 2.0f, dt, &status);
    near_angle(speed_track_diff_ratio, MIN(2.0f * kp, limit)); /* Changed gains reset I/D history. */
    update_track_speed(start + 3.0f, dt, &status);
    near_angle(speed_track_diff_ratio, MIN(3.0f * kp + 3.0f * ki * dt + kd / dt, limit));
    tick(10, -20);
    float base = speed_target * speed_track_scale;
    near_angle(speed_pid_l.last_error + speed_filtered_l, base * (1.0f - speed_track_diff_ratio));
    near_angle(speed_pid_r.last_error + speed_filtered_r, base * (1.0f + speed_track_diff_ratio));

    send_command("diff_kp=-1;diff_ki=nan;diff_kd=inf;diff_bad=1;diff_kp=1e5;");
    Vofa_Tuning_ApplyPending();
    Speed_Diff_Pid_GetGains(&kp, &ki, &kd);
    near_angle(kp, 0.02f);
    near_angle(ki, 0.05f);
    near_angle(kd, 0.0005f);
    near_angle(servo_pid.ki, 0.01f);
    send_command("stop;");
    puts("PASS: VOFA differential gains, frame-boundary application, independent tuning and invalid inputs.");
}

static void start_zebra_stop(void)
{
    send_command("target=40;");tick(0,0);
    status.stop_requested=1;status.zebra_count=TRACK_ZEBRA_STOP_COUNT;
    uint32 before_left=motor_duty[0],before_right=motor_duty[1];
    float before_i=speed_pid_l.out_i;
    Vofa_Tuning_StopForTrack();poll_main();
    if(MOTOR_ZEBRA_FORWARD_MS>0)
    {
        CHECK(speed_target==40&&zebra_stop_waiting);
        CHECK(motor_duty[0]==before_left&&motor_duty[1]==before_right);
        near_angle(speed_pid_l.out_i,before_i);
        uint32 detected=clock_us;
        clock_us=detected+MOTOR_ZEBRA_FORWARD_MS*1000u-1u;
        PIT_IRQHandler();CHECK(speed_target==40&&zebra_stop_waiting);
        CHECK(motor_direction[0]==MOTOR1_FORWARD_DIR_LEVEL);
        Vofa_Tuning_StopForTrack(); /* Do not extend the forward deadline. */
        ++clock_us;PIT_IRQHandler();
    }
    CHECK(speed_target==0&&!zebra_stop_waiting);
}
static void reverse_stop_regressions(void)
{
    send_command("target=40;");tick(0,0);
    Vofa_Tuning_StopForTrack();CHECK(speed_target==40); /* No stop request. */
    status.stop_requested=1;status.zebra_count=0;
    Vofa_Tuning_StopForTrack();CHECK(speed_target==0);
    CHECK(motor_duty[0]==0&&motor_duty[1]==0); /* Other element stops clear PWM. */
    if (TRACK_ZEBRA_STOP_COUNT == 0) return;
    if(MOTOR_ZEBRA_REVERSE_MS==0||MOTOR_ZEBRA_REVERSE_DUTY==0)
    {
        start_zebra_stop();CHECK(motor_duty[0]==0&&motor_duty[1]==0);
        puts("PASS: zero-duration zebra stop clears PWM immediately.");return;
    }
    for(unsigned wrap=0;wrap<3;++wrap)
    {
        clock_us=wrap==1?0xffff0000u:wrap==2?0xffff0000u-MOTOR_ZEBRA_FORWARD_MS*1000u:1000000u;
        start_zebra_stop();uint32 started=clock_us;
        CHECK(motor_duty[0]==MOTOR_ZEBRA_REVERSE_DUTY&&motor_duty[1]==MOTOR_ZEBRA_REVERSE_DUTY);
        CHECK(motor_direction[0]!=MOTOR1_FORWARD_DIR_LEVEL&&motor_direction[1]!=MOTOR2_FORWARD_DIR_LEVEL);
        CHECK(!motors_stopped);
        if(MOTOR_ZEBRA_REVERSE_MS>60)
        {
            for(int i=0;i<5;++i)tick(0,0);
            CHECK(!motors_stopped);uint32 writes=servo_writes;
            send_command("servo=105;");CHECK(servo_writes==writes);
            CHECK(motor_duty[0]==MOTOR_ZEBRA_REVERSE_DUTY&&motor_duty[1]==MOTOR_ZEBRA_REVERSE_DUTY);
        }
        clock_us=started+MOTOR_ZEBRA_REVERSE_MS*1000u-1u;
        PIT_IRQHandler();CHECK(motor_duty[0]==MOTOR_ZEBRA_REVERSE_DUTY);
        Vofa_Tuning_StopForTrack(); /* A repeated element request cannot restart the timer. */
        clock_us=started+MOTOR_ZEBRA_REVERSE_MS*1000u;
        PIT_IRQHandler();CHECK(motor_duty[0]==0&&motor_duty[1]==0);
        for(int i=0;i<5;++i)tick(0,0);
        CHECK(motors_stopped);send_command("servo=93;");manual_angle(93);
    }
    if(MOTOR_ZEBRA_FORWARD_MS>0)
    {
        send_command("target=40;");tick(0,0);
        status.stop_requested=1;status.zebra_count=TRACK_ZEBRA_STOP_COUNT;
        Vofa_Tuning_StopForTrack();CHECK(zebra_stop_waiting);
        send_command("stop;");CHECK(!zebra_stop_waiting&&motor_duty[0]==0&&motor_duty[1]==0);
        clock_us+=MOTOR_ZEBRA_FORWARD_MS*1000u;tick(0,0);
        CHECK(motor_duty[0]==0&&motor_duty[1]==0);
        send_command("target=40;");tick(0,0);
        status.stop_requested=1;status.zebra_count=TRACK_ZEBRA_STOP_COUNT;
        Vofa_Tuning_StopForTrack();send_command("target=25;");
        CHECK(!zebra_stop_waiting&&speed_target==25&&!status.stop_requested);
        clock_us+=MOTOR_ZEBRA_FORWARD_MS*1000u;tick(0,0);CHECK(speed_target==25);
    }
    start_zebra_stop();send_command("stop;");
    CHECK(motor_duty[0]==0&&motor_duty[1]==0);
    tick(40,-40);CHECK(motor_duty[0]==0&&motor_duty[1]==0);
    start_zebra_stop();send_command("target=40;");
    CHECK(motor_duty[0]==0&&motor_duty[1]==0);
    tick(0,0);CHECK(motor_duty[0]>0&&motor_duty[1]>0);
    CHECK(motor_direction[0]==MOTOR1_FORWARD_DIR_LEVEL&&motor_direction[1]==MOTOR2_FORWARD_DIR_LEVEL);
    start_zebra_stop(); /* Reverse continues for the requested time even with reverse encoder counts. */
    if(MOTOR_ZEBRA_REVERSE_MS>10)
    {
        tick(-40,40);CHECK(motor_duty[0]==MOTOR_ZEBRA_REVERSE_DUTY&&motor_duty[1]==MOTOR_ZEBRA_REVERSE_DUTY);
    }
    send_command("stop;");
    puts("PASS: forward delay followed by configured-duration zebra reverse, constant PWM, timeout/wrap, repeated trigger, manual-stop/restart cancellation and parked-only servo guard.");
}
int main(void)
{
    My_Pid_Init();Servo_Pid_Init(12);Vofa_Tuning_Init();
    resume_steering_after_tick(TRACK_RING_NORMAL);
    send_command("servo=105;");CHECK(!servo_writes);
    tick(0,0);CHECK(motor_duty[0]>0&&motor_duty[1]>0);
    send_command("stop;");CHECK(speed_target==0);
    CHECK(motor_duty[0]==0&&motor_duty[1]==0); /* No PIT tick between stop and this check. */
    uint32 stopped_writes=servo_writes;
    for(int i=0;i<4;++i)tick(0,0);
    CHECK(!motors_stopped);send_command("servo=105;");CHECK(servo_writes==stopped_writes);
    tick(0,0);CHECK(motors_stopped);
    send_command("servo=81.25;");manual_angle(81.25f);
    uint32 writes=servo_writes;
    char invalid_commands[160];
    snprintf(invalid_commands,sizeof(invalid_commands),
             "servo=%.2f;servo=%.2f;servo=nan;servo=inf;servo=-inf;servo=1e99;servo=93x;",
             (double)MIN(SERVO_MOTOR_L_MAX,SERVO_MOTOR_R_MAX)-1,
             (double)MAX(SERVO_MOTOR_L_MAX,SERVO_MOTOR_R_MAX)+1);
    send_command(invalid_commands);
    CHECK(servo_writes==writes);manual_angle(81.25f);
    send_command("servo=105;");manual_angle(105);
    servo_pid.out_i=3;servo_pid.integrator=4;
    send_command("servo=auto;");manual_angle(servo_motor_duty_middle);
    CHECK(servo_pid.out_i==0&&servo_pid.integrator==0);
    send_command("servo=105;");manual_angle(105);
    tick(1,0);CHECK(!motors_stopped);
    near_angle(Vofa_Tuning_StoppedServoAngle(servo_motor_duty_middle),servo_motor_duty_middle);
    poll_main();manual_angle(servo_motor_duty_middle);
    for(int i=0;i<5;++i)tick(0,0);
    send_command("servo?;");manual_angle(servo_motor_duty_middle);
    send_command("servo:81;");manual_angle(81);
    tick(0,1);CHECK(!motors_stopped);poll_main();manual_angle(servo_motor_duty_middle);
    for(int i=0;i<5;++i)tick(0,0);
    send_command("servo=105;");servo_pid.out_i=3;servo_pid.integrator=4;
    send_command("target=40;");CHECK(speed_target==40&&!motors_stopped);
    CHECK(servo_pid.out_i==0&&servo_pid.integrator==0);
    CHECK(last_servo_duty==(uint32)SERVO_MOTOR_DUTY(steering_follow_angle));
    near_angle(apply_steering(servo_motor_duty_middle-3),servo_motor_duty_middle-3);
    writes=servo_writes;send_command("servo=81;");CHECK(servo_writes==writes);
    tick(0,0);CHECK(!motors_stopped);
    CHECK(motor_duty[0]>0&&motor_duty[1]>0);
    send_command("target=0;");CHECK(motor_duty[0]==0&&motor_duty[1]==0);
    for(int i=0;i<5;++i)tick(0,0);
    send_command("servo?;");manual_angle(servo_motor_duty_middle);
    send_command("servo=93;kp=0.42;");Vofa_Tuning_ApplyPending();near_angle(servo_pid.kp,0.42f);
    send_command("servo?;");manual_angle(93);
    send_command("servo_kp=0.45;servo_ki=0.02;servo_kd=0.003;");
    near_angle(servo_pid.kp,0.42f); /* Gains are applied at the next image. */
    Vofa_Tuning_ApplyPending();
    near_angle(servo_pid.kp,0.45f);
    near_angle(servo_pid.ki,0.02f);
    near_angle(servo_pid.kd,0.003f);
    send_command("get;");
    check_track_speed();
    check_track_differential();
    check_differential_tuning();
    reverse_stop_regressions();
    puts("PASS: real VOFA commands, actual PIT 50ms parked confirmation, moving/coasting rejection, frame override prevention, no-frame PWM, range/non-finite input, auto/restart and PID commands.");
    return 0;
}
'''
    with tempfile.TemporaryDirectory(prefix='smartcar_vofa_manual_') as folder:
        work = Path(folder)
        (work / 'zf_common_headfile.h').write_text(common, encoding='utf-8')
        (work / 'main.h').write_text('#include "zf_common_headfile.h"\n' + definitions, encoding='utf-8')
        (work / 'manual.c').write_text(harness, encoding='utf-8')
        exe = work / 'manual.exe'
        subprocess.run([args.compiler, '-std=c99', '-Wall', '-Werror', '-ffast-math',
                        f'-I{work}', f'-I{demo / "code"}', f'-I{demo / "user/inc"}',
                        str(work / 'manual.c'), str(demo / 'code/vofa_tuning.c'),
                        str(demo / 'user/src/pid.c'), '-o', str(exe)], check=True)
        result = subprocess.run([str(exe)], check=True, text=True, stdout=subprocess.PIPE)
        print(result.stdout, end='')
        assert '# DIFF kp=0.020000 ki=0.050000 kd=0.000500' in result.stdout


if __name__ == '__main__':
    main()
