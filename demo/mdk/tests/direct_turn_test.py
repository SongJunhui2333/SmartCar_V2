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
    start = source.index('static const char *steering_mode')
    helper = source[start:source.index('\nint main(void)', start)]
    board = (demo / 'user/inc/main.h').read_text(encoding='utf-8')
    definitions = '\n'.join(re.search(r'^#define ' + name + r'\b.*$', board, re.M).group(0) for name in (
        'SERVO_MOTOR_L_MAX', 'SERVO_MOTOR_R_MAX', 'SERVO_MOTOR_FREQ', 'SERVO_MOTOR_DUTY'))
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
const track_elements_status_t *TrackElements_Status(void) {return &status;}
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
    speed_target=40;clock_us=start;writes=0;
    steering_previous_state=TRACK_RING_NORMAL;
    steering_blend_active=steering_initialized=steering_turn_count=0;
    steering_mode="MODE:FOLLOW";
}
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
        CHECK(!strcmp(steering_mode,"MODE:CIRCLE"));
    } /* More than 1200 ms never releases circle without the element state. */
    status.ring_state=TRACK_RING_EXIT;
    for(i=0;i<20;++i)
    {
        clock_us+=20000u;near_angle(command(target),turn);
        CHECK(!strcmp(steering_mode,"MODE:EXIT  "));
    }
    status.ring_state=TRACK_RING_GUIDE;clock_us=guide_start;
    near_angle(command(target),turn);CHECK(!strcmp(steering_mode,"MODE:GUIDE "));
    clock_us=guide_start+TRACK_RING_BLEND_MS*500u;
    near_angle(command(target),turn+(target-turn)/2.0f);
    target=servo_motor_duty_middle-(turn-servo_motor_duty_middle)/3.0f;
    clock_us=guide_start+TRACK_RING_BLEND_MS*1000u;
    near_angle(command(target),target);CHECK(!strcmp(steering_mode,"MODE:GUIDE "));
    status.ring_state=TRACK_RING_NORMAL;
    near_angle(command(servo_motor_duty_middle),servo_motor_duty_middle);
    CHECK(!strcmp(steering_mode,"MODE:FOLLOW"));
}
int main(void)
{
    servo_motor_duty_middle=(SERVO_MOTOR_L_MAX+SERVO_MOTOR_R_MAX)/2.0f;
    lifecycle(TRACK_SIDE_LEFT,3000000u);lifecycle(TRACK_SIDE_RIGHT,3000000u);
    lifecycle(TRACK_SIDE_LEFT,0xffff0000u);lifecycle(TRACK_SIDE_RIGHT,0xffff0000u);
    setup(TRACK_SIDE_LEFT,0);command(servo_motor_duty_middle);speed_target=0;
    near_angle(command(servo_motor_duty_middle-4),servo_motor_duty_middle);
    CHECK(!strcmp(steering_mode,"MODE:STOP  "));
    speed_target=40;status.ring_state=TRACK_RING_NORMAL;status.turn_count=0;
    near_angle(command(servo_motor_duty_middle-4),servo_motor_duty_middle-4);
    setup(TRACK_SIDE_RIGHT,0);command(servo_motor_duty_middle);status.stop_requested=1;
    near_angle(command(servo_motor_duty_middle),servo_motor_duty_middle);
    CHECK(!strcmp(steering_mode,"MODE:STOP  "));
    setup(TRACK_SIDE_LEFT,0);status.ring_state=TRACK_RING_APPROACH;
    near_angle(command(servo_motor_duty_middle-4),servo_motor_duty_middle-4);
    CHECK(!strcmp(steering_mode,"MODE:CHECK "));
    setup(TRACK_SIDE_LEFT,0);command(servo_motor_duty_middle);
    status.ring_state=TRACK_RING_NORMAL;status.zebra_blocked=1;
    near_angle(command(servo_motor_duty_middle-4),servo_motor_duty_middle-4);
    setup(TRACK_SIDE_LEFT,0);status.ring_state=TRACK_RING_NORMAL;
    near_angle(command(servo_motor_duty_middle+100),MAX(SERVO_MOTOR_L_MAX,SERVO_MOTOR_R_MAX));
    near_angle(command(servo_motor_duty_middle-100),MIN(SERVO_MOTOR_L_MAX,SERVO_MOTOR_R_MAX));
    printf("PASS: actual nonblocking steering, sustained CIRCLE/EXIT, live GUIDE blend, FOLLOW/STOP, restart, rollover, bounds, endpoints %s.\n",REVERSE_ENDPOINTS?"reversed":"normal");
    return 0;
}
'''
    with tempfile.TemporaryDirectory(prefix='smartcar_continuous_steering_') as temporary:
        temporary = Path(temporary)
        cfile = temporary / 'test.c'
        cfile.write_text(harness, encoding='utf-8')
        for reverse in (0, 1):
            exe = temporary / f'steering_{reverse}.exe'
            subprocess.run([args.compiler, '-std=c99', '-Wall', '-Werror', f'-DREVERSE_ENDPOINTS={reverse}',
                            f'-I{code}', str(cfile), '-o', str(exe)], check=True)
            subprocess.run([str(exe)], check=True)


if __name__ == '__main__':
    main()
