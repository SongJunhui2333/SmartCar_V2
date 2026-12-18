// #include "camera_stream.h"
#include "vofa_tuning.h"
#include "main.h" // 所有引脚信息更改在main.h里改宏
#include "track_elements.h"

static void init_board(void)
{
    clock_init(SYSTEM_CLOCK_600M);
#if !SMARTCAR_SCREEN_ENABLE
    // 熄灭背光并保持屏幕复位，避免重启时显示上一次的画面。
    gpio_init(TFT180_BL_PIN, GPO, GPIO_LOW, GPO_PUSH_PULL);
    gpio_init(TFT180_RES_PIN, GPO, GPIO_LOW, GPO_PUSH_PULL);
#endif
    debug_init();
    system_delay_ms(300); // 等待主板其他外设上电完成。
#if SMARTCAR_SCREEN_ENABLE
    tft180_init();
#endif
}

#if CAMERA_RAW_TEST

// 摄像头原始灰度图测试，不启动电机、舵机及速度环。
#if SMARTCAR_SCREEN_ENABLE
static uint8 raw_image[MT9V03X_H][MT9V03X_W];
#endif

int main(void)
{
    init_board();
    while (mt9v03x_init())
    {
        system_delay_ms(1000);
    }
    interrupt_global_enable(0);

    while (1)
    {
        if (mt9v03x_finish_flag)
        {
#if SMARTCAR_SCREEN_ENABLE
            // 保留原始灰度值；使用库内不带二值化的显示例程。
            memcpy(raw_image, mt9v03x_image, sizeof(raw_image));
            tft180_displayimage03x(raw_image[0], 125, 100);
#endif
            mt9v03x_finish_flag = 0;
        }
    }
}

#else

#if SERVO_PREVIEW_START_ROW < IMG_TRACK_FIRST_ROW(MT9V03X_H)
#error "Servo preview overlaps excluded background"
#endif

// *************************** 例程硬件连接说明 ***************************
/*

            连接好电机、主板、驱动板、摄像头、编码器
            (请确保全部正确连接后在使用此例程，所有外设均会使用)
*/
// *************************** 例程测试说明 ***************************
/*
            本例程包含功能：
            1.初始化摄像头并采集图像进行大津法二值化
            2.启用屏幕时显示摄像头图像和环岛状态
            3.根据图像中线偏差通过独立 PID 计算舵机打角
            4.运用最基本pid参数和pid算法使电机旋转 (pid参数在pid.c中)


            注意！注意！注意！注意！
            注意！注意！注意！注意！
            注意！注意！注意！注意！

            1.请仔细阅读main.h的所有注释，确保所有宏都和自己的硬件连接对应
            2.若屏幕显示二值化后的图像有缺陷，可能不能正常走直线，
            可以自行更改二值化算法或找光环境良好且均匀的环境测试例程（例程不提供更多的二值化算法）

*/

// **************************** 代码区域 ****************************

// 舵机动作角度中值
const float servo_motor_duty_middle = (SERVO_MOTOR_R_MAX + SERVO_MOTOR_L_MAX) / 2.f;

void Init()
{

    // 初始化flash, 储存参数. 一个扇区有8页, 一页可以储存4096字节, 一个参数占4个字节, 因此一页最多只能存64个参数
    flash_init();

    // mt9v03x摄像头初始化
    while (mt9v03x_init())
    {
        system_delay_ms(1000);
    }

    // 编码器初始化
    encoder_quad_init(ENCODER_1, ENCODER_1_A, ENCODER_1_B); // 初始化编码器模块与引脚 正交解码编码器模式
    encoder_quad_init(ENCODER_2, ENCODER_2_A, ENCODER_2_B); // 初始化编码器模块与引脚 正交解码编码器模式

    // 电机初始化
    pwm_init(MOTOR1_PWM, 17000, 0);                       // PWM 通道初始化频率 17KHz 占空比初始为 0
    gpio_init(MOTOR1_DIR, GPO, MOTOR1_FORWARD_DIR_LEVEL, GPO_PUSH_PULL); // 按标定的前进方向初始化
    pwm_init(MOTOR2_PWM, 17000, 0);                       // PWM 通道初始化频率 17KHz 占空比初始为 0
    gpio_init(MOTOR2_DIR, GPO, MOTOR2_FORWARD_DIR_LEVEL, GPO_PUSH_PULL); // 按标定的前进方向初始化

    // 舵机
    pwm_init(SERVO_MOTOR_PWM, SERVO_MOTOR_FREQ, 0);

    // PID初始化
    My_Pid_Init();
    Servo_Pid_Init((MAX(SERVO_MOTOR_L_MAX, SERVO_MOTOR_R_MAX) - MIN(SERVO_MOTOR_L_MAX, SERVO_MOTOR_R_MAX)) / 2.0f);
    // GPT1 仅测量舵机控制更新间隔；库延时使用 GPT2，电机仍使用 PIT_CH0。
    timer_init(GPT_TIM_1, TIMER_US);
    timer_start(GPT_TIM_1);

    // 定时器0初始化，10ms可调
    pit_ms_init(PIT_CH0, 10);
}

uint8_t image[MT9V03X_H][MT9V03X_W];
uint32_t hist_gram[256];
uint8_t left_line[MT9V03X_H];
uint8_t mid_line[MT9V03X_H];
uint8_t right_line[MT9V03X_H];

#if SMARTCAR_SCREEN_ENABLE
enum
{
    TRACK_DISPLAY_WIDTH = 125,
    TRACK_DISPLAY_HEIGHT = 100
};

static void display_track_lines(void)
{
    // 红色原始边界、青色原始控制中线；不显示人工补线。
    for (uint16 y = 0; y < TRACK_DISPLAY_HEIGHT; ++y)
    {
        uint16 row = (uint32)y * MT9V03X_H / TRACK_DISPLAY_HEIGHT;
        if (row < IMG_TRACK_FIRST_ROW(MT9V03X_H))
            continue;
        uint16 left = left_line[row], right = right_line[row];
        if (left > 1 && left < MT9V03X_W - 2)
            tft180_draw_point((uint32)left * TRACK_DISPLAY_WIDTH / MT9V03X_W, y, RGB565_RED);
        if (right > 1 && right < MT9V03X_W - 2)
            tft180_draw_point((uint32)right * TRACK_DISPLAY_WIDTH / MT9V03X_W, y, RGB565_RED);
        tft180_draw_point((uint32)mid_line[row] * TRACK_DISPLAY_WIDTH / MT9V03X_W, y, RGB565_CYAN);
    }
}

static void display_preview_bounds(uint16 start_row, uint16 end_row)
{
    const uint16 red = RGB565_RED;
    const uint16 thickness = 3u;
    // 显示行 y 对应原图的 floor(y * 原图高度 / 显示高度)。
    // 将计算范围的两个边界向上取整，结束边界对应的显示行不包含在范围内。
    uint16 top_y = ((uint32)start_row * TRACK_DISPLAY_HEIGHT + MT9V03X_H - 1u) / MT9V03X_H;
    uint16 bottom_end_y = ((uint32)end_row * TRACK_DISPLAY_HEIGHT + MT9V03X_H - 1u) / MT9V03X_H;
    top_y = MIN(top_y, TRACK_DISPLAY_HEIGHT - thickness);
    uint16 bottom_y = MAX(bottom_end_y, thickness) - thickness;

    // 将一个红色像素扩展为整条色带，每条只设置一次屏幕写入区域。
    tft180_show_rgb565_image(0, top_y, &red, 1, 1, TRACK_DISPLAY_WIDTH, thickness, 0);
    tft180_show_rgb565_image(0, bottom_y, &red, 1, 1, TRACK_DISPLAY_WIDTH, thickness, 0);
}

/* State text occupies the unused rows below the 125x100 camera image. */
static void display_ring_state(void)
{
    static uint8 last_state = 254, last_side = 255;
    const track_elements_status_t *elements = TrackElements_Status();
    uint8 state = (speed_target <= 0.0f || elements->stop_requested) ? 255 : (uint8)elements->ring_state;
    uint8 side = (uint8)elements->ring_side;
    const char *state_text;
    const char *side_text;

    if (state == last_state && side == last_side)
        return;

    switch (state)
    {
        case TRACK_RING_NORMAL:   state_text = "RING:FOLLOW  "; break;
        case TRACK_RING_APPROACH: state_text = "RING:PREVIEW "; break;
        case TRACK_RING_ENTER:    state_text = "RING:ENTER   "; break;
        case TRACK_RING_INSIDE:   state_text = "RING:INSIDE  "; break;
        case TRACK_RING_EXIT:     state_text = "RING:EXIT    "; break;
        case TRACK_RING_GUIDE:    state_text = "RING:GUIDE   "; break;
        case 255:                state_text = "RING:STOP    "; break;
        default:                 state_text = "RING:UNKNOWN "; break;
    }
    switch (side)
    {
        case TRACK_SIDE_LEFT:  side_text = "SIDE:LEFT "; break;
        case TRACK_SIDE_RIGHT: side_text = "SIDE:RIGHT"; break;
        default:               side_text = "SIDE:NONE "; break;
    }
    tft180_show_string(0, 104, state_text);
    tft180_show_string(0, 124, side_text);
    last_state = state;
    last_side = side;
}
#endif // SMARTCAR_SCREEN_ENABLE

/* 在状态判断前复制实际累计计数和最新速度，保证同一 PIT 采样的一致性。 */
static void update_track_motion(void)
{
    uint32 irq_state = interrupt_global_disable();
    int16 left_count = encoder_data_1;
    int16 right_count = encoder_data_2;
    int64_t total_counts = encoder_sum_counts;
    interrupt_global_enable(irq_state);
    TrackElements_SetSpeed(((float)left_count + (float)right_count) * 0.5f);
    TrackElements_SetEncoderTotal(total_counts);
}

// 远处仅用于提前减速，双侧同时丢线的行不参与远处偏差计算。
static float speed_preview_error(const uint8 *left, const uint8 *mid, const uint8 *right)
{
    uint32 error_sum = 0;
    uint16 valid_rows = 0;
    for (uint16 row = MOTOR_SPEED_PREVIEW_START_ROW; row < MOTOR_SPEED_PREVIEW_END_ROW; ++row)
    {
        if (left[row] <= 1 && right[row] >= MT9V03X_W - 2)
            continue;

        // 逐行取绝对值，避免 S 弯左右偏差相互抵消。
        int error = MT9V03X_W / 2 - (int)mid[row];
        error_sum += error < 0 ? -error : error;
        ++valid_rows;
    }
    // 远处完全丢线时，只使用原来的舵机区域偏差调速。
    return valid_rows ? error_sum / (float)valid_rows : 0.0f;
}

// 基础速度使用远近两处中较大的偏差；差速仍根据原舵机取样区域计算。
static void update_track_speed(float mid_error_px, float far_error_px, float dt,
                               const track_elements_status_t *elements)
{
    // 斑马线延时前进期间沿用触发前的两轮目标。
    if (elements->stop_requested || speed_target <= 0.0f)
        return;

    float error_px = mid_error_px < 0.0f ? -mid_error_px : mid_error_px;
    float speed_error_px = MAX(error_px, far_error_px);
    float curve_ratio = constrain_float((speed_error_px - MOTOR_SPEED_ERROR_DEADBAND_PX) /
                                        (float)(MOTOR_SPEED_ERROR_FULL_PX - MOTOR_SPEED_ERROR_DEADBAND_PX),
                                        0.0f, 1.0f);
    float curve_min_scale = MOTOR_SPEED_CURVE_PERCENT / 100.0f;
    float scale = 1.0f - curve_ratio * (1.0f - curve_min_scale);

    float diff_error = 0.0f;
    if (elements->ring_state != TRACK_RING_NORMAL)
    {
        // 环岛维持限速；INSIDE 使用完整中线偏差，EXIT 使用固定差速。
        scale = MIN(scale, MOTOR_SPEED_RING_PERCENT / 100.0f);
    }
    else if (error_px > MOTOR_SPEED_DIFF_START_PX)
    {
        // 图像中线在左侧时误差为正，只用超出阈值的部分计算差速。
        float excess_px = error_px - MOTOR_SPEED_DIFF_START_PX;
        diff_error = mid_error_px > 0.0f ? excess_px : -excess_px;
    }

    // 两个比例一起更新，避免 PIT 读取一新一旧，或覆盖中断刚执行的停车。
    uint32 irq_state = interrupt_global_disable();
    if (speed_target > 0.0f)
    {
        speed_track_scale = scale;
        if (TRACK_RING_PHOTO_ENABLE && elements->ring_state == TRACK_RING_INSIDE)
            Speed_Diff_Pid_UpdateInside(mid_error_px, dt);
        else if (!(TRACK_RING_PHOTO_ENABLE && elements->ring_state == TRACK_RING_EXIT))
            Speed_Diff_Pid_Update(diff_error, dt);
        // EXIT 的差速由 update_ring_control_state 下发，图像偏差不覆盖它。
    }
    interrupt_global_enable(irq_state);
}

/* 入环和出环阶段短时固定打角，环内使用积分预置后的巡线和差速 PID。
 * 停车后继续使用图像巡线，保留 PID 状态并退出固定打角。 */
static track_ring_state_t steering_previous_state = TRACK_RING_NORMAL;
static uint8 steering_blend_active, steering_initialized, steering_turn_count;
static uint32 steering_blend_started_us;
static float steering_blend_from_angle, steering_last_angle, steering_follow_angle;

static float apply_steering(float follow_angle)
{
    const track_elements_status_t *elements = TrackElements_Status();
    track_ring_state_t state = elements->ring_state;
    uint8 stopping = speed_target <= 0.0f || elements->stop_requested;
    float command_angle = follow_angle;
    uint32 now_us = timer_get(GPT_TIM_1);
    if (!steering_initialized)
    {
        steering_last_angle = servo_motor_duty_middle;
        steering_follow_angle = servo_motor_duty_middle;
        steering_initialized = 1;
    }
    if (stopping || (state != TRACK_RING_ENTER && state != TRACK_RING_EXIT))
        steering_follow_angle = follow_angle;
    if (TRACK_RING_PHOTO_ENABLE)
        steering_blend_active = 0;
    if (stopping)
    {
        steering_blend_active = 0;
        steering_previous_state = TRACK_RING_NORMAL;
        steering_turn_count = elements->turn_count;
        // 电机停车与舵机巡线独立；只有停车后明确开启的手动控制才覆盖巡线角。
        command_angle = Vofa_Tuning_StoppedServoAngle(follow_angle);
    }
    else
    {
        if (elements->turn_count != steering_turn_count)
        {
            steering_blend_active = 0;
            steering_previous_state = TRACK_RING_NORMAL;
            steering_turn_count = elements->turn_count;
        }
        if (state == TRACK_RING_ENTER || state == TRACK_RING_EXIT)
        {
            float endpoint = elements->ring_side == TRACK_SIDE_LEFT ? SERVO_MOTOR_L_MAX : SERVO_MOTOR_R_MAX;
            uint32 turn_percent = TRACK_RING_TURN_PERCENT;
            if (TRACK_RING_PHOTO_ENABLE && elements->entry_source == 3)
            {
                const track_ring_photo_profile_t *profile = TrackElements_RingProfile();
                turn_percent = state == TRACK_RING_ENTER ? profile->entry_turn_percent : profile->exit_turn_percent;
            }
            command_angle =
                servo_motor_duty_middle + (endpoint - servo_motor_duty_middle) * turn_percent / 100.0f;
            steering_blend_active = 0;
        }
        else
        {
            if (!TRACK_RING_PHOTO_ENABLE &&
                (steering_previous_state == TRACK_RING_ENTER || steering_previous_state == TRACK_RING_EXIT) &&
                !(elements->zebra_blocked && state == TRACK_RING_NORMAL))
            {
                steering_blend_from_angle = steering_last_angle;
                steering_blend_started_us = now_us;
                steering_blend_active = 1;
            }
            if (elements->zebra_blocked && state == TRACK_RING_NORMAL)
                steering_blend_active = 0;
            if (steering_blend_active)
            {
                uint32 elapsed_us = (uint32)(now_us - steering_blend_started_us);
                if (elapsed_us < TRACK_RING_BLEND_MS * 1000u)
                {
                    float weight = elapsed_us / (TRACK_RING_BLEND_MS * 1000.0f);
                    command_angle = steering_blend_from_angle + (follow_angle - steering_blend_from_angle) * weight;
                }
                else
                    steering_blend_active = 0;
            }
        }
        steering_previous_state = state;
    }
    command_angle = MAX(command_angle, MIN(SERVO_MOTOR_L_MAX, SERVO_MOTOR_R_MAX));
    command_angle = MIN(command_angle, MAX(SERVO_MOTOR_L_MAX, SERVO_MOTOR_R_MAX));
    pwm_set_duty(SERVO_MOTOR_PWM, SERVO_MOTOR_DUTY(command_angle));
    steering_last_angle = command_angle;
    return command_angle;
}

// 图像帧与无图像 Tick 共用同一状态记录，确保每次入环只预置一次积分。
static track_ring_state_t last_control_state = TRACK_RING_NORMAL;

static void update_ring_control_state(const track_elements_status_t *elements)
{
    uint32 irq_state = interrupt_global_disable();
    track_ring_state_t state = elements->ring_state;
    if (speed_target <= 0.0f || elements->stop_requested)
    {
        // 停车时结束固定打角，下一帧到来前保持实际输出角度。
        if (last_control_state == TRACK_RING_ENTER || last_control_state == TRACK_RING_EXIT)
            steering_follow_angle = steering_last_angle;

        // 斑马线后的入环刚打角完成便触发停车，舵机仍需按入环方向预置积分。
        // 元素识别可能已清除环岛状态，最近的入环方向和本环岛参数仍然有效。
        if (TRACK_RING_PHOTO_ENABLE && last_control_state == TRACK_RING_ENTER &&
            elements->zebra_stop_requested && elements->last_turn_side != TRACK_SIDE_NONE)
        {
            float direction = elements->last_turn_side == TRACK_SIDE_LEFT ? 1.0f : -1.0f;
            const track_ring_photo_profile_t *profile = TrackElements_RingProfile();
            Servo_Pid_PresetIntegral(direction * profile->inside_servo_i_percent / 100.0f);
        }
        // 保留舵机积分与巡线历史，电机的差速由原停车流程清理。
        last_control_state = TRACK_RING_NORMAL;
    }
    else if (state != last_control_state)
    {
        if (TRACK_RING_PHOTO_ENABLE && state == TRACK_RING_INSIDE &&
            elements->ring_side != TRACK_SIDE_NONE)
        {
            float direction = elements->ring_side == TRACK_SIDE_LEFT ? 1.0f : -1.0f;
            const track_ring_photo_profile_t *profile = TrackElements_RingProfile();
            Servo_Pid_PresetIntegral(direction * profile->inside_servo_i_percent / 100.0f);
            Speed_Diff_Pid_PresetIntegral(direction * profile->inside_diff_i_percent / 100.0f);
        }
        else if (state >= TRACK_RING_ENTER || last_control_state >= TRACK_RING_ENTER)
        {
            Servo_Pid_Init(servo_pid.outmax);
            if (last_control_state == TRACK_RING_INSIDE || last_control_state == TRACK_RING_EXIT)
                Speed_Diff_Pid_Reset();
            if (last_control_state == TRACK_RING_INSIDE)
                steering_follow_angle = servo_motor_duty_middle;
        }
        last_control_state = state;
    }
    if (TRACK_RING_PHOTO_ENABLE && state == TRACK_RING_EXIT &&
        speed_target > 0.0f && !elements->stop_requested)
    {
        // 出环舵机固定打角期间施加同向固定差速；无新图像时也立即生效。
        const track_ring_photo_profile_t *profile = TrackElements_RingProfile();
        float ratio = MIN(profile->exit_diff_percent, MOTOR_SPEED_DIFF_MAX_PERCENT) / 100.0f;
        if (elements->ring_side == TRACK_SIDE_LEFT)
            speed_track_diff_ratio = ratio;
        else if (elements->ring_side == TRACK_SIDE_RIGHT)
            speed_track_diff_ratio = -ratio;
        else
            speed_track_diff_ratio = 0.0f;
    }
    interrupt_global_enable(irq_state);
}

/* 在没有新图像时，也立即执行或结束计时触发的固定打角。 */
static void apply_steering_after_tick(track_ring_state_t previous_state)
{
    const track_elements_status_t *elements = TrackElements_Status();
    track_ring_state_t state = elements->ring_state;
    update_ring_control_state(elements);
    // 停车后等待下一帧图像继续巡线，避免无图像时改变当前舵机角度。
    if (speed_target <= 0.0f || elements->stop_requested || !TRACK_RING_PHOTO_ENABLE || state == previous_state)
        return;

    if (state == TRACK_RING_ENTER || state == TRACK_RING_EXIT)
        apply_steering(steering_follow_angle);
    else if (previous_state == TRACK_RING_ENTER || previous_state == TRACK_RING_EXIT)
    {
        if (state == TRACK_RING_INSIDE)
            apply_steering(servo_motor_duty_middle - servo_pid.out * SERVO_DIR);
        else
            apply_steering(steering_follow_angle);
    }
}

int main(void)
{
    init_board();
    Init();
    Vofa_Tuning_Init();
    TrackElements_Init();
    // CameraStream_Init();
    interrupt_global_enable(0);

    uint32 servo_last_time_us = timer_get(GPT_TIM_1);

    uart_init(UART_4, 115200, UART4_TX_C16, UART4_RX_C17); // 初始化串口1，波特率115200

    while (1)
    {
        Vofa_Tuning_Poll();
        uint32 motion_now_us = timer_get(GPT_TIM_1);
        // CameraStream_Poll(motion_now_us);
        track_ring_state_t previous_ring_state = TrackElements_Status()->ring_state;
        if (!mt9v03x_finish_flag)
        {
            update_track_motion();
            TrackElements_Tick(motion_now_us, speed_target > 0.0f);
        }
        if (TrackElements_Status()->stop_requested && speed_target > 0.0f)
            Vofa_Tuning_StopForTrack();
        apply_steering_after_tick(previous_ring_state);
        if (Vofa_Tuning_TakeServoUpdate())
            apply_steering(steering_initialized ? steering_follow_angle : servo_motor_duty_middle);

        //  mt9v03x摄像头
        if (mt9v03x_finish_flag)
        {
            // 另寻空间将图像保存下来，以免产生因读写冲突带来的未知后果
            memcpy((uint8_t *)image, (uint8_t *)mt9v03x_image, sizeof(uint8_t) * MT9V03X_H * MT9V03X_W);
            // CameraStream_Submit(image[0], MT9V03X_W, MT9V03X_H, CAMERA_STREAM_GRAY8, timer_get(GPT_TIM_1));
            // 仅统计赛道有效区域，避免顶部杂物改变下方赛道的二值化阈值。
            const uint16 track_top = IMG_TRACK_FIRST_ROW(MT9V03X_H);
            get_hist_gram(image[track_top], MT9V03X_H - track_top, MT9V03X_W, hist_gram);
            unsigned char threshold = get_threshold_otsu(hist_gram);
            // 二值化处理
            binaryzation_process((uint8_t *)image, MT9V03X_H, MT9V03X_W, threshold);
            // CameraStream_Submit(image[0], MT9V03X_W, MT9V03X_H, CAMERA_STREAM_MONO1, timer_get(GPT_TIM_1));
            // 此时像素已为 0/255；扫线固定按 128 区分黑白，不复用原始灰度阈值。
            auxiliary_process((uint8_t *)image, MT9V03X_H, MT9V03X_W, 128, left_line, mid_line, right_line);
            // 元素识别只读图像及三条线；逐帧运行环内、出口保持和支路引导。
            update_track_motion();
            TrackElements_Process(image[0], MT9V03X_H, MT9V03X_W, left_line, mid_line, right_line, timer_get(GPT_TIM_1),
                                  speed_target > 0.0f);
            const track_elements_status_t *elements = TrackElements_Status();
            if (elements->stop_requested && speed_target > 0.0f)
            {
                Vofa_Tuning_StopForTrack();
            }

            // 普通巡线保留原有前瞻；出环引导单独使用锁定支路目标，不改原始线。
            uint16 preview_start = SERVO_PREVIEW_START_ROW, preview_end = SERVO_PREVIEW_END_ROW;
            uint16 preview_rows = preview_end - preview_start;
            uint32 mid_sum = 0;
            uint32 left_sum = 0, right_sum = 0;
            for (uint16 row = preview_start; row < preview_end; ++row)
            {
                mid_sum += mid_line[row];
                left_sum += left_line[row];
                right_sum += right_line[row];
            }
            // 舵机与差速 PID 共用实际帧间隔，uint32 差值可处理计时器回绕。
            uint32 servo_now_us = timer_get(GPT_TIM_1);
            float servo_dt = (uint32)(servo_now_us - servo_last_time_us) * 0.000001f;
            servo_last_time_us = servo_now_us;
            float mid_err = (MT9V03X_W / 2) - mid_sum / (float)preview_rows;
            Vofa_Tuning_ApplyPending();
            update_ring_control_state(elements);
            float far_error = speed_preview_error(left_line, mid_line, right_line);
            update_track_speed(mid_err, far_error, servo_dt, elements);
            if (elements->ring_state == TRACK_RING_GUIDE)
                mid_err = (MT9V03X_W / 2) - (float)elements->exit_guide_mid;
            float left_mean = left_sum / (float)preview_rows;
            float right_mean = right_sum / (float)preview_rows;
            // 行驶中的固定打角暂停巡线 PID；制动和停车后的每一帧继续计算中线偏差。
            uint8 fixed_turn = speed_target > 0.0f && !elements->stop_requested &&
                               (elements->ring_state == TRACK_RING_ENTER || elements->ring_state == TRACK_RING_EXIT);
            float servo_offset = fixed_turn ? 0.0f : Servo_Pid_Ctrl(mid_err, servo_dt);
            float tmp_duty = servo_motor_duty_middle - servo_offset * SERVO_DIR;
            tmp_duty = apply_steering(tmp_duty);
            // 回传同一帧前瞻区域的平均误差和左右边线平均列坐标。
            Vofa_Tuning_Publish(mid_err, left_mean, right_mean, tmp_duty);

#if SMARTCAR_SCREEN_ENABLE
            // 在扫线结果上叠加粗红线，使中线偏差的取样范围清晰可见。
            tft180_displayimage03x((uint8_t *)image, TRACK_DISPLAY_WIDTH, TRACK_DISPLAY_HEIGHT);
            display_track_lines();
            display_preview_bounds(preview_start, preview_end);
#endif

            mt9v03x_finish_flag = 0;
        }
#if SMARTCAR_SCREEN_ENABLE
        display_ring_state();
#endif
    }
}

#endif // CAMERA_RAW_TEST
