#include "vofa_tuning.h"
#include "pid.h"
#include "main.h"
#include "isr.h"
#include "track_elements.h"
#include <stdlib.h>

/* Software validation bound, not a mechanically validated gain range. */
#define VOFA_GAIN_MAX   (10000.0f)
#define VOFA_TARGET_MAX (1000.0f)
#define VOFA_LINE_SIZE  (64U)
#define VOFA_CHANNELS   (7U)
#define VOFA_SEND_US    (20000U)

typedef struct
{
    float kp;
    float ki;
    float kd;
    uint8 pending;
} tuning_params_t;

/* All tuning/telemetry operations now run in main, never in the motor ISR. */
static tuning_params_t servo_tuning;
static tuning_params_t diff_tuning;
static uint8 applied_event;
static float sample[VOFA_CHANNELS];
static uint8 sample_ready;
static uint32 last_send_us;
static char command_line[VOFA_LINE_SIZE];
static uint32 command_length;
static uint8 discard_line;
static uint8 manual_servo_enabled, manual_servo_update;
static float manual_servo_angle;

void Vofa_Tuning_Init(void)
{
    servo_tuning = (tuning_params_t){.kp = servo_pid.kp, .ki = servo_pid.ki, .kd = servo_pid.kd};
    Speed_Diff_Pid_GetGains(&diff_tuning.kp, &diff_tuning.ki, &diff_tuning.kd);
    diff_tuning.pending = 0;
    applied_event = 0;
    sample_ready = 0;
    last_send_us = timer_get(GPT_TIM_1);
    command_length = 0;
    discard_line = 0;
    manual_servo_enabled = manual_servo_update = 0;
    manual_servo_angle = (SERVO_MOTOR_L_MAX + SERVO_MOTOR_R_MAX) / 2.0f;
}

/* Main-loop consumers: command updates work even when no image frame arrives. */
int Vofa_Tuning_TakeServoUpdate(void)
{
    int update = manual_servo_update;
    manual_servo_update = 0;
    return update;
}

float Vofa_Tuning_StoppedServoAngle(float follow_angle)
{
    return manual_servo_enabled && speed_target == 0.0f && motors_stopped ? manual_servo_angle : follow_angle;
}

/* Apply queued gains before the next camera frame's track controllers run. */
void Vofa_Tuning_ApplyPending(void)
{
    if (servo_tuning.pending)
    {
        servo_tuning.pending = 0;
        servo_KP = servo_tuning.kp;
        servo_KI = servo_tuning.ki;
        servo_KD = servo_tuning.kd;
        if (servo_pid.kp != servo_KP || servo_pid.ki != servo_KI || servo_pid.kd != servo_KD)
        {
            /* Reset I/D history on gain changes, retaining the calibrated offset bound. */
            Servo_Pid_Init(servo_pid.outmax);
        }
        applied_event = 1;
    }
    if (diff_tuning.pending)
    {
        diff_tuning.pending = 0;
        Speed_Diff_Pid_SetGains(diff_tuning.kp, diff_tuning.ki, diff_tuning.kd);
        applied_event = 1;
    }
}

/* Same-frame preview-region means: error and left/right column coordinates. */
void Vofa_Tuning_Publish(float mid_error, float left_edge, float right_edge, float servo_angle)
{
    sample[0] = mid_error;
    sample[1] = left_edge;
    sample[2] = right_edge;
    sample[3] = servo_angle;
    sample[4] = servo_pid.kp;
    sample[5] = servo_pid.ki;
    sample[6] = servo_pid.kd;
    sample_ready = 1;
}

static char *skip_spaces(char *text)
{
    while (*text == ' ' || *text == '\t')
    {
        ++text;
    }
    return text;
}

/* Update both motors' common target atomically; never change the tuned gains. */
static void set_motor_target(float target, uint32 reverse_ms)
{
    uint8 restart = target > 0.0f && (speed_target == 0.0f || zebra_stop_waiting);
    uint32 state = interrupt_global_disable();
    if (target == 0.0f || speed_target == 0.0f)
    {
        Pid_Param_Init(&speed_pid_l, speed_pid_l.kp, speed_pid_l.ki, speed_pid_l.kd,
                       speed_pid_l.imax, speed_pid_l.outmax);
        Pid_Param_Init(&speed_pid_r, speed_pid_r.kp, speed_pid_r.ki, speed_pid_r.kd,
                       speed_pid_r.imax, speed_pid_r.outmax);
    }
    if (target > 0.0f)
    {
        manual_servo_update = manual_servo_enabled;
        if (manual_servo_enabled) Servo_Pid_Init(servo_pid.outmax);
        manual_servo_enabled = 0;
        motors_stopped = 0;
    }
    else manual_servo_update = 1;
    speed_target = target;
    if (target == 0.0f || restart)
        Motor_SetReverseStop(target == 0.0f ? reverse_ms : 0);
    interrupt_global_enable(state);
    /* Reset on an explicit restart even if no camera frame observed target=0. */
    if (restart) TrackElements_Init();
}

void Vofa_Tuning_StopMotors(void)
{
    set_motor_target(0.0f, 0);
    /* Both PWM outputs have been cleared before the acknowledgement. */
    printf("# STOP\n");
}

/* The latched zebra-related stop request runs the configured reverse-stop sequence. */
void Vofa_Tuning_StopForTrack(void)
{
    const track_elements_status_t *elements = TrackElements_Status();
    uint8 started = 1;
    if (!elements->stop_requested || speed_target <= 0.0f) return;
    if (elements->zebra_stop_requested)
    {
        uint32 state = interrupt_global_disable();
        started = Motor_StartZebraStop();
        interrupt_global_enable(state);
    }
    else set_motor_target(0.0f, 0);
    if (started) printf("# STOP\n");
}

static void process_command(char *line)
{
    char *name = skip_spaces(line);
    char *end = name + strlen(name);
    char *value_text;
    char *number_end;
    float value;
    uint32 value_bits;

    while (end > name && (end[-1] == ' ' || end[-1] == '\t'))
    {
        *--end = '\0';
    }
    if (!*name)
    {
        return;
    }
    if (!strcmp(name, "servo?"))
    {
        if (manual_servo_enabled && speed_target == 0.0f && motors_stopped)
            printf("# SERVO_MANUAL angle=%.2f\n", manual_servo_angle);
        else
            printf("# SERVO_AUTO\n");
        return;
    }
    if (!strcmp(name, "get"))
    {
        printf("# SERVO kp=%.6f ki=%.6f kd=%.6f\n", servo_pid.kp, servo_pid.ki, servo_pid.kd);
        return;
    }
    if (!strcmp(name, "diff_get"))
    {
        float kp, ki, kd;
        Speed_Diff_Pid_GetGains(&kp, &ki, &kd);
        printf("# DIFF kp=%.6f ki=%.6f kd=%.6f\n", (double)kp, (double)ki, (double)kd);
        return;
    }
    if (!strcmp(name, "elements"))
    {
        const track_elements_status_t *elements = TrackElements_Status();
        printf("# ELEMENT state=%u side=%u zebra=%u present=%u stop=%u turns=%u last_side=%u turn_ms=%u jump=%u jump_side=%u zebra_blocked=%u transitions=%u exit_votes=%u exit_armed=%u corner=%u guide_valid=%u guide_mid=%u timeouts=%u opening=%u path=%u blocked=%c travel=%lu measured=%.2f entry_source=%u geo_frames=%u geo_side=%u geo_x=%u geo_y=%u geo_reason=%c ring=%u/%u\n",
               (unsigned)elements->ring_state, (unsigned)elements->ring_side,
               (unsigned)elements->zebra_count, (unsigned)elements->zebra_present,
               (unsigned)elements->stop_requested, (unsigned)elements->turn_count,
               (unsigned)elements->last_turn_side, (unsigned)TRACK_RING_TURN_MS,
               (unsigned)elements->last_jump_type, (unsigned)elements->last_jump_side,
               (unsigned)elements->zebra_blocked, (unsigned)elements->zebra_transitions,
               (unsigned)elements->exit_votes, (unsigned)elements->exit_armed,
               (unsigned)elements->exit_corner_row, (unsigned)elements->exit_guide_valid,
               (unsigned)elements->exit_guide_mid, (unsigned)elements->ring_timeouts,
               (unsigned)elements->exit_opening, (unsigned)elements->exit_path_valid,
               (int)elements->exit_block_reason, (unsigned long)elements->ring_travel_counts,
               (double)elements->speed_counts_10ms, (unsigned)elements->entry_source,
               (unsigned)elements->entry_geometry_frames, (unsigned)elements->entry_geometry_side,
               (unsigned)elements->entry_geometry_x, (unsigned)elements->entry_geometry_y,
               (int)elements->entry_geometry_reason,
               (unsigned)elements->ring_profile_index + 1u, (unsigned)TRACK_RING_COUNT);
        return;
    }
    if (!strcmp(name, "stop"))
    {
        Vofa_Tuning_StopMotors();
        return;
    }
    end = strpbrk(name, ":=");
    if (!end)
    {
        goto invalid;
    }
    *end = '\0';
    value_text = skip_spaces(end + 1);
    while (end > name && (end[-1] == ' ' || end[-1] == '\t'))
    {
        *--end = '\0';
    }
    if (!strcmp(name, "servo") && !strcmp(value_text, "auto"))
    {
        if (manual_servo_enabled) Servo_Pid_Init(servo_pid.outmax);
        manual_servo_enabled = 0;
        manual_servo_update = speed_target == 0.0f;
        printf("# SERVO_AUTO\n");
        return;
    }
    value = strtof(value_text, &number_end);
    /* Reject non-finite IEEE-754 input even with finite-math compiler options. */
    memcpy(&value_bits, &value, sizeof(value_bits));
    if ((value_bits & 0x7f800000u) == 0x7f800000u) goto invalid;
    if (number_end == value_text || *skip_spaces(number_end) ||
        !(value >= 0.0f && value <= VOFA_GAIN_MAX))
    {
        goto invalid;
    }
    if (!strcmp(name, "servo"))
    {
        if (!(speed_target == 0.0f && motors_stopped))
        {
            printf("# ERR wait until motors stop\n");
            return;
        }
        if (!(value >= MIN(SERVO_MOTOR_L_MAX, SERVO_MOTOR_R_MAX) &&
              value <= MAX(SERVO_MOTOR_L_MAX, SERVO_MOTOR_R_MAX)))
        {
            printf("# ERR servo range %.1f..%.1f\n",
                   (double)MIN(SERVO_MOTOR_L_MAX, SERVO_MOTOR_R_MAX),
                   (double)MAX(SERVO_MOTOR_L_MAX, SERVO_MOTOR_R_MAX));
            return;
        }
        manual_servo_angle = value;
        manual_servo_enabled = manual_servo_update = 1;
        printf("# SERVO_MANUAL angle=%.2f\n", manual_servo_angle);
        return;
    }
    if (!strcmp(name, "target"))
    {
        if (value > VOFA_TARGET_MAX)
        {
            goto invalid;
        }
        set_motor_target(value, 0);
        printf("# TARGET_SET\n");
        return;
    }
    tuning_params_t *tuning = &servo_tuning;
    if (!strncmp(name, "diff_", 5))
    {
        tuning = &diff_tuning;
        name += 5;
    }
    else if (!strncmp(name, "servo_", 6))
    {
        name += 6;
    }

    if (!strcmp(name, "kp"))
        tuning->kp = value;
    else if (!strcmp(name, "ki"))
        tuning->ki = value;
    else if (!strcmp(name, "kd"))
        tuning->kd = value;
    else
        goto invalid;

    tuning->pending = 1;
    printf("# QUEUED\n");
    return;

invalid:
    printf("# ERR command or range\n");
}

void Vofa_Tuning_Poll(void)
{
    uint8 received[DEBUG_RING_BUFFER_LEN];
    uint32 length;
    uint32 i;
    uint32 state;
    uint32 now_us;

    if (manual_servo_enabled && !(speed_target == 0.0f && motors_stopped))
    {
        Servo_Pid_Init(servo_pid.outmax);
        manual_servo_enabled = 0;
        manual_servo_update = 1;
    }
    /* Only RX FIFO access crosses the UART interrupt/main boundary. */
    state = interrupt_global_disable();
    length = debug_read_ring_buffer(received, sizeof(received));
    interrupt_global_enable(state);
    for (i = 0; i < length; ++i)
    {
        uint8 byte = received[i];
        if (byte == ';' || byte == '\n' || byte == '\r')
        {
            if (discard_line)
            {
                printf("# ERR line too long or invalid byte\n");
            }
            else if (command_length)
            {
                command_line[command_length] = '\0';
                process_command(command_line);
            }
            command_length = 0;
            discard_line = 0;
        }
        else if (!discard_line)
        {
            if ((byte < 32 && byte != '\t') || byte > 126 ||
                command_length >= sizeof(command_line) - 1)
            {
                discard_line = 1;
            }
            else
            {
                command_line[command_length++] = (char)byte;
            }
        }
    }
    if (applied_event)
    {
        applied_event = 0;
        printf("# APPLIED\n");
    }
    now_us = timer_get(GPT_TIM_1);
    if (sample_ready && (uint32)(now_us - last_send_us) >= VOFA_SEND_US)
    {
        last_send_us = now_us;
        sample_ready = 0;
        printf("track:%.1f,%.1f,%.1f,%.2f,%.6f,%.6f,%.6f\n",
               sample[0], sample[1], sample[2], sample[3], sample[4], sample[5], sample[6]);
    }
}
