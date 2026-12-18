'''Exercise the real per-frame steering helper with mocked PWM and clock.'''
import argparse
import re
import subprocess
import tempfile
from pathlib import Path


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--compiler', required=True)
    parser.add_argument('--staged-dir', type=Path)
    args = parser.parse_args()
    demo = Path(__file__).resolve().parents[2]
    code = args.staged_dir or demo / 'code'
    source = (code / 'main.c' if args.staged_dir else demo / 'user/src/main.c').read_text(encoding='utf-8')
    manual_enabled = bool(re.search(r'^\s*command_angle = Vofa_Tuning_StoppedServoAngle', source, re.M))
    start = source.index('static track_ring_state_t steering_previous_state')
    helper = source[start:source.index('\nint main(void)', start)]
    board = (demo / 'user/inc/main.h').read_text(encoding='utf-8')
    definitions = '\n'.join(re.search(r'^#define ' + name + r'\b.*$', board, re.M).group(0) for name in (
        'SERVO_MOTOR_L_MAX', 'SERVO_MOTOR_R_MAX', 'SERVO_MOTOR_FREQ', 'SERVO_MOTOR_DUTY', 'SERVO_DIR',
        'MOTOR_SPEED_DIFF_MAX_PERCENT'))
    harness = r'''
#include "track_elements.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef uint8_t uint8;
typedef uint32_t uint32;
#define MIN(a,b) ((a)<(b)?(a):(b))
#define MAX(a,b) ((a)>(b)?(a):(b))
#define PWM_DUTY_MAX 10000
#define SERVO_MOTOR_PWM 42
#define GPT_TIM_1 1
#define CHECK(x) do { if(!(x)) { fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#x);exit(1); } } while(0)
''' + definitions + r'''
#if REVERSE_ENDPOINTS
static const float left_endpoint=SERVO_MOTOR_R_MAX,right_endpoint=SERVO_MOTOR_L_MAX;
#undef SERVO_MOTOR_L_MAX
#undef SERVO_MOTOR_R_MAX
#define SERVO_MOTOR_L_MAX left_endpoint
#define SERVO_MOTOR_R_MAX right_endpoint
#endif
static track_elements_status_t status;
static volatile float speed_target;
static float servo_motor_duty_middle;
static uint32_t clock_us,last_duty;
static unsigned writes;
static struct { float outmax,out; } servo_pid;
static unsigned pid_resets;
static void Servo_Pid_Init(float limit)
{ servo_pid.outmax=limit; servo_pid.out=0.0f; ++pid_resets; }
static void Servo_Pid_PresetIntegral(float ratio)
{ Servo_Pid_Init(servo_pid.outmax); servo_pid.out=ratio*servo_pid.outmax; }
static float diff_preset, speed_track_diff_ratio;
static void Speed_Diff_Pid_Reset(void) { diff_preset=0.0f; speed_track_diff_ratio=0.0f; }
static void Speed_Diff_Pid_PresetIntegral(float ratio) { diff_preset=ratio; }
static uint32_t interrupt_global_disable(void) {return 0;}
static void interrupt_global_enable(uint32_t state) {(void)state;}
#if VOFA_MANUAL_ENABLE
static unsigned manual_active;
static float manual_angle;
static float Vofa_Tuning_StoppedServoAngle(float center)
{ return manual_active && speed_target==0 ? manual_angle : center; }
#endif
const track_elements_status_t *TrackElements_Status(void) {return &status;}
const track_ring_photo_profile_t *TrackElements_RingProfile(void)
{
    static const track_ring_photo_profile_t profiles[] = TRACK_RING_PHOTO_PROFILE_TABLE;
    return &profiles[status.ring_profile_index];
}
static uint32_t timer_get(unsigned timer)
{uint32_t before=clock_us;CHECK(timer==GPT_TIM_1);clock_us+=100;return before;}
static void pwm_set_duty(unsigned pin,uint32_t duty)
{
    CHECK(pin==SERVO_MOTOR_PWM);
    CHECK(duty>=(uint32_t)SERVO_MOTOR_DUTY(MIN(SERVO_MOTOR_L_MAX,SERVO_MOTOR_R_MAX)));
    CHECK(duty<=(uint32_t)SERVO_MOTOR_DUTY(MAX(SERVO_MOTOR_L_MAX,SERVO_MOTOR_R_MAX)));
    last_duty=duty;++writes;
}
''' + helper + r'''
static void near_angle(float actual,float expected)
{CHECK(actual-expected<0.001f && expected-actual<0.001f);}
static float command(float target)
{
    unsigned before=writes;uint32_t before_us=clock_us;
    float actual=apply_steering(target);
    CHECK(writes==before+1);
    CHECK((uint32_t)(clock_us-before_us)==100u); /* A call must return without timing loops or TFT waits. */
    CHECK(last_duty==(uint32_t)SERVO_MOTOR_DUTY(actual));
    return actual;
}
static void setup(unsigned side,uint32_t start)
{
    memset(&status,0,sizeof(status));status.ring_state=TRACK_RING_ENTER;
    status.ring_side=(track_side_t)side;status.turn_count=1;
    status.entry_source=TRACK_RING_PHOTO_ENABLE?3u:1u;
    speed_target=40;clock_us=start;writes=0;
    steering_previous_state=TRACK_RING_NORMAL;last_control_state=TRACK_RING_NORMAL;diff_preset=0.0f;
    steering_blend_active=steering_initialized=steering_turn_count=0;
}
#if !TRACK_RING_PHOTO_ENABLE
static void lifecycle(unsigned side,uint32_t guide_start)
{
    float endpoint=side==TRACK_SIDE_LEFT?SERVO_MOTOR_L_MAX:SERVO_MOTOR_R_MAX;
    float turn=servo_motor_duty_middle+(endpoint-servo_motor_duty_middle)*TRACK_RING_TURN_PERCENT/100.0f;
    float target=servo_motor_duty_middle-(turn-servo_motor_duty_middle)/2.0f;
    unsigned i;
    setup(side,0xffffffffu-500u);
    for(i=0;i<100;++i)
    {
        clock_us+=20000u;near_angle(command(target),turn);
    } /* More than 1200 ms never releases circle without the element state. */
    status.ring_state=TRACK_RING_EXIT;
    for(i=0;i<20;++i)
    {
        clock_us+=20000u;near_angle(command(target),turn);
    }
    status.ring_state=TRACK_RING_GUIDE;clock_us=guide_start;
    near_angle(command(target),turn);
    clock_us=guide_start+TRACK_RING_BLEND_MS*500u;
    near_angle(command(target),turn+(target-turn)/2.0f);
    target=servo_motor_duty_middle-(turn-servo_motor_duty_middle)/3.0f;
    clock_us=guide_start+TRACK_RING_BLEND_MS*1000u;
    near_angle(command(target),target);
    status.ring_state=TRACK_RING_NORMAL;
    near_angle(command(servo_motor_duty_middle),servo_motor_duty_middle);
}
#else
static void pulse_lifecycle(unsigned side,uint32_t start,unsigned index)
{
    setup(side,start);
    status.ring_profile_index=index;
    const track_ring_photo_profile_t *profile=TrackElements_RingProfile();
    float endpoint=side==TRACK_SIDE_LEFT?SERVO_MOTOR_L_MAX:SERVO_MOTOR_R_MAX;
    float turn=servo_motor_duty_middle+(endpoint-servo_motor_duty_middle)*profile->entry_turn_percent/100.0f;
    float exit_turn=servo_motor_duty_middle+(endpoint-servo_motor_duty_middle)*profile->exit_turn_percent/100.0f;
    float target=servo_motor_duty_middle-(turn-servo_motor_duty_middle)/3.0f;
    const float preset=(endpoint-servo_motor_duty_middle)*profile->inside_servo_i_percent/100.0f;
    status.ring_state=TRACK_RING_APPROACH;
    near_angle(command(target),target);
    status.ring_state=TRACK_RING_ENTER;
    unsigned start_writes=writes;
    apply_steering_after_tick(TRACK_RING_APPROACH);
    CHECK(writes==start_writes+1 && last_duty==(uint32_t)SERVO_MOTOR_DUTY(turn));
    clock_us+=profile->entry_turn_ms*1000u;
    status.ring_state=TRACK_RING_INSIDE;
    unsigned before=writes, resets=pid_resets;
    apply_steering_after_tick(TRACK_RING_ENTER);
    CHECK(writes==before+1 && pid_resets==resets+1);
    CHECK(last_duty==(uint32_t)SERVO_MOTOR_DUTY(servo_motor_duty_middle+preset));
    near_angle(diff_preset,(side==TRACK_SIDE_LEFT?1.0f:-1.0f)*profile->inside_diff_i_percent/100.0f);

    /* Servo command already includes the PID integral. No extra fixed bias is added. */
    near_angle(command(servo_motor_duty_middle+preset),servo_motor_duty_middle+preset);
    near_angle(command(target),target);
    target=servo_motor_duty_middle+(turn-servo_motor_duty_middle)/4.0f;
    clock_us+=TRACK_RING_TIMEOUT_MS*1000u;
    near_angle(command(target),target);
    near_angle(command(endpoint),endpoint);
    near_angle(command(servo_motor_duty_middle),servo_motor_duty_middle);
    near_angle(command(target),target);
    status.ring_state=TRACK_RING_EXIT;
    start_writes=writes;
    apply_steering_after_tick(TRACK_RING_INSIDE);
    CHECK(writes==start_writes+1 && last_duty==(uint32_t)SERVO_MOTOR_DUTY(exit_turn));
    near_angle(diff_preset,0.0f);
    near_angle(speed_track_diff_ratio,(side==TRACK_SIDE_LEFT?1.0f:-1.0f)*
               MIN(profile->exit_diff_percent,MOTOR_SPEED_DIFF_MAX_PERCENT)/100.0f);
    near_angle(servo_pid.out,0.0f);
    clock_us+=profile->exit_turn_ms*1000u;
    status.ring_state=TRACK_RING_NORMAL;
    before=writes;
    apply_steering_after_tick(TRACK_RING_EXIT);
    CHECK(writes==before+1);
    near_angle(speed_track_diff_ratio,0.0f);
    CHECK(last_duty==(uint32_t)SERVO_MOTOR_DUTY(servo_motor_duty_middle));
    near_angle(command(target),target);
}
#endif
int main(void)
{
    servo_motor_duty_middle=(SERVO_MOTOR_L_MAX+SERVO_MOTOR_R_MAX)/2.0f;
    Servo_Pid_Init((MAX(SERVO_MOTOR_L_MAX,SERVO_MOTOR_R_MAX)-MIN(SERVO_MOTOR_L_MAX,SERVO_MOTOR_R_MAX))/2.0f);
    apply_steering_after_tick(TRACK_RING_NORMAL);
#if TRACK_RING_PHOTO_ENABLE
    for (unsigned i=0;i<TRACK_RING_COUNT;++i)
    {
        pulse_lifecycle(TRACK_SIDE_LEFT,0,i);pulse_lifecycle(TRACK_SIDE_RIGHT,0,i);
        pulse_lifecycle(TRACK_SIDE_LEFT,0xffff0000u,i);pulse_lifecycle(TRACK_SIDE_RIGHT,0xffff0000u,i);
    }
#else
    lifecycle(TRACK_SIDE_LEFT,3000000u);lifecycle(TRACK_SIDE_RIGHT,3000000u);
    lifecycle(TRACK_SIDE_LEFT,0xffff0000u);lifecycle(TRACK_SIDE_RIGHT,0xffff0000u);
#endif
    setup(TRACK_SIDE_LEFT,0);command(servo_motor_duty_middle);speed_target=0;
    near_angle(command(servo_motor_duty_middle-4),servo_motor_duty_middle-4);
    near_angle(command(servo_motor_duty_middle+3),servo_motor_duty_middle+3);
    speed_target=40;status.ring_state=TRACK_RING_NORMAL;status.turn_count=0;
    near_angle(command(servo_motor_duty_middle-4),servo_motor_duty_middle-4);
    setup(TRACK_SIDE_RIGHT,0);command(servo_motor_duty_middle);status.stop_requested=1;
    near_angle(command(servo_motor_duty_middle-4),servo_motor_duty_middle-4);
    setup(TRACK_SIDE_LEFT,0);status.ring_state=TRACK_RING_APPROACH;
    near_angle(command(servo_motor_duty_middle-4),servo_motor_duty_middle-4);
    setup(TRACK_SIDE_LEFT,0);command(servo_motor_duty_middle);
    status.ring_state=TRACK_RING_NORMAL;status.zebra_blocked=1;
    near_angle(command(servo_motor_duty_middle-4),servo_motor_duty_middle-4);
    setup(TRACK_SIDE_LEFT,0);status.ring_state=TRACK_RING_NORMAL;
    near_angle(command(servo_motor_duty_middle+100),MAX(SERVO_MOTOR_L_MAX,SERVO_MOTOR_R_MAX));
    near_angle(command(servo_motor_duty_middle-100),MIN(SERVO_MOTOR_L_MAX,SERVO_MOTOR_R_MAX));
#if VOFA_MANUAL_ENABLE
    speed_target=0;manual_active=1;manual_angle=MIN(SERVO_MOTOR_L_MAX,SERVO_MOTOR_R_MAX);
    near_angle(command(servo_motor_duty_middle+4),manual_angle);
    manual_angle=MAX(SERVO_MOTOR_L_MAX,SERVO_MOTOR_R_MAX);
    near_angle(command(servo_motor_duty_middle-4),manual_angle);
#endif
    speed_target=40;status.ring_state=TRACK_RING_NORMAL;
    near_angle(command(servo_motor_duty_middle-4),servo_motor_duty_middle-4);
    printf("PASS: actual steering, photo mode=%u, timed-pulse release without frames, inside integral preset and release, FOLLOW/STOP, legacy blend, rollover, bounds, endpoints %s.\n",TRACK_RING_PHOTO_ENABLE,REVERSE_ENDPOINTS?"reversed":"normal");
    return 0;
}
'''
    with tempfile.TemporaryDirectory(prefix='smartcar_continuous_steering_') as temporary:
        temporary = Path(temporary)
        cfile = temporary / 'test.c'
        cfile.write_text(harness, encoding='utf-8')
        for photo in (0, 1):
            for reverse in (0, 1):
                exe = temporary / f'steering_{photo}_{reverse}.exe'
                subprocess.run([args.compiler, '-std=c99', '-Wall', '-Werror',
                                f'-DTRACK_RING_PHOTO_ENABLE={photo}', f'-DREVERSE_ENDPOINTS={reverse}',
                                f'-DVOFA_MANUAL_ENABLE={int(manual_enabled)}',
                                f'-I{code}', str(cfile), '-o', str(exe)], check=True)
                subprocess.run([str(exe)], check=True)


if __name__ == '__main__':
    main()
