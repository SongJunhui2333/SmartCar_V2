#include "vofa_tuning.h"
#include "track_elements.h"
#include "main.h" // 所有引脚信息更改在main.h里改宏

#if CAMERA_RAW_TEST

// 摄像头原始灰度图测试：仅初始化屏幕和摄像头，不启动电机、舵机及速度环。
static uint8 raw_image[MT9V03X_H][MT9V03X_W];

int main(void)
{
    clock_init(SYSTEM_CLOCK_600M);
    debug_init();
    system_delay_ms(300);

    tft180_init();
    tft180_show_string(0, 112, "MT9V03X RAW");
    tft180_show_string(0, 128, "Initializing...");
    while (mt9v03x_init())
    {
        tft180_show_string(0, 128, "Init failed!   ");
        system_delay_ms(1000);
    }
    tft180_show_string(0, 128, "Init success.  ");
    interrupt_global_enable(0);

    while (1)
    {
        if (mt9v03x_finish_flag)
        {
            // 保留原始灰度值；使用库内不带二值化的显示例程。
            memcpy(raw_image, mt9v03x_image, sizeof(raw_image));
            tft180_displayimage03x(raw_image[0], 125, 100);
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
            2.初始化屏幕并显示关键信息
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

    // tft180_set_dir(TFT180_CROSSWISE);                                           // 需要先横屏 不然显示不下
    tft180_init();

    // mt9v03x摄像头初始化
    while (1)
    {
        if (mt9v03x_init())
            tft180_show_string(0, 16, "mt9v03x reinit.");
        else
            break;
        system_delay_ms(1000);
    }
    tft180_show_string(0, 16, "init success.");

    // 编码器初始化
    encoder_quad_init(ENCODER_1, ENCODER_1_A, ENCODER_1_B); // 初始化编码器模块与引脚 正交解码编码器模式
    encoder_quad_init(ENCODER_2, ENCODER_2_A, ENCODER_2_B); // 初始化编码器模块与引脚 正交解码编码器模式

    // 电机初始化
    pwm_init(MOTOR1_PWM, 17000, 0);                       // PWM 通道初始化频率 17KHz 占空比初始为 0
    gpio_init(MOTOR1_DIR, GPO, GPIO_HIGH, GPO_PUSH_PULL); // GPIO 初始化为输出 默认上拉输出高
    pwm_init(MOTOR2_PWM, 17000, 0);                       // PWM 通道初始化频率 17KHz 占空比初始为 0
    gpio_init(MOTOR2_DIR, GPO, GPIO_HIGH, GPO_PUSH_PULL); // GPIO 初始化为输出 默认上拉输出高

    // 舵机
    pwm_init(SERVO_MOTOR_PWM, SERVO_MOTOR_FREQ, 0);

    // PID初始化
    My_Pid_Init();
    Servo_Pid_Init((MAX(SERVO_MOTOR_L_MAX, SERVO_MOTOR_R_MAX) -
                    MIN(SERVO_MOTOR_L_MAX, SERVO_MOTOR_R_MAX)) / 2.0f);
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

enum { TRACK_DISPLAY_WIDTH = 125, TRACK_DISPLAY_HEIGHT = 100 };

static void display_track_lines(const track_elements_status_t *elements)
{
    // 红色原始边界、青色原始控制中线；不显示人工补线。
    for (uint16 y = 0; y < TRACK_DISPLAY_HEIGHT; ++y)
    {
        uint16 row = (uint32)y * MT9V03X_H / TRACK_DISPLAY_HEIGHT;
        if (row < IMG_TRACK_FIRST_ROW(MT9V03X_H)) continue;
        uint16 left = left_line[row], right = right_line[row];
        if (left > 1 && left < MT9V03X_W - 2)
            tft180_draw_point((uint32)left * TRACK_DISPLAY_WIDTH / MT9V03X_W, y, RGB565_RED);
        if (right > 1 && right < MT9V03X_W - 2)
            tft180_draw_point((uint32)right * TRACK_DISPLAY_WIDTH / MT9V03X_W, y, RGB565_RED);
        tft180_draw_point((uint32)mid_line[row] * TRACK_DISPLAY_WIDTH / MT9V03X_W, y, RGB565_CYAN);
    }
    // J/D 保留最近确认的跳变及方向；B 表示本帧斑马线是否屏蔽环岛。
    tft180_show_string(0, 0, "J:");
    tft180_show_uint(16, 0, elements->last_jump_type, 1);
    tft180_show_string(24, 0, "D:");
    tft180_show_uint(40, 0, elements->last_jump_side, 1);
    tft180_show_string(48, 0, "B:");
    tft180_show_uint(64, 0, elements->zebra_blocked, 1);
    tft180_show_string(80, 0, "K:");
    tft180_show_uint(96, 0, elements->turn_count, 3);
}

/* 只复制两轮最新 10 ms 编码器快照；短临界区不做图像、浮点运算或输出。 */
static void update_track_motion(uint32 now_us)
{
    static uint32 last_sample_us;
    if ((uint32)(now_us - last_sample_us) < 10000u) return;
    last_sample_us = now_us;
    uint32 irq_state = interrupt_global_disable();
    int16 left_count = encoder_data_1;
    int16 right_count = encoder_data_2;
    interrupt_global_enable(irq_state);
    TrackElements_SetSpeed(((float)left_count + (float)right_count) * 0.5f);
}

/* 每帧调用一次，不等待外设或计时：环内/出口保持固定角，随后交给出口引导。
 * 原始线只读；MODE 与实际下发角度同步，停止或重新起跑清除过渡状态。 */
static const char *steering_mode = "MODE:FOLLOW";
static track_ring_state_t steering_previous_state = TRACK_RING_NORMAL;
static uint8 steering_blend_active, steering_initialized, steering_turn_count;
static uint32 steering_blend_started_us;
static float steering_blend_from_angle, steering_last_angle;

static float apply_steering(float follow_angle)
{
    const track_elements_status_t *elements = TrackElements_Status();
    track_ring_state_t state = elements->ring_state;
    float command_angle = follow_angle;
    uint32 now_us = timer_get(GPT_TIM_1);
    if (!steering_initialized)
    {
        steering_last_angle = servo_motor_duty_middle;
        steering_initialized = 1;
    }
    if (speed_target <= 0.0f || elements->stop_requested)
    {
        steering_blend_active = 0;
        steering_previous_state = TRACK_RING_NORMAL;
        steering_turn_count = elements->turn_count;
        command_angle = servo_motor_duty_middle;
        steering_mode = "MODE:STOP  ";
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
            command_angle = servo_motor_duty_middle +
                            (endpoint - servo_motor_duty_middle) * TRACK_RING_TURN_PERCENT / 100.0f;
            steering_blend_active = 0;
            steering_mode = state == TRACK_RING_ENTER ? "MODE:CIRCLE" : "MODE:EXIT  ";
        }
        else
        {
            if ((steering_previous_state == TRACK_RING_ENTER || steering_previous_state == TRACK_RING_EXIT) &&
                !(elements->zebra_blocked && state == TRACK_RING_NORMAL))
            {
                steering_blend_from_angle = steering_last_angle;
                steering_blend_started_us = now_us;
                steering_blend_active = 1;
            }
            if (elements->zebra_blocked && state == TRACK_RING_NORMAL) steering_blend_active = 0;
            steering_mode = state == TRACK_RING_GUIDE ? "MODE:GUIDE " :
                            (state == TRACK_RING_APPROACH ? "MODE:CHECK " : "MODE:FOLLOW");
            if (steering_blend_active)
            {
                uint32 elapsed_us = (uint32)(now_us - steering_blend_started_us);
                if (elapsed_us < TRACK_RING_BLEND_MS * 1000u)
                {
                    float weight = elapsed_us / (TRACK_RING_BLEND_MS * 1000.0f);
                    command_angle = steering_blend_from_angle + (follow_angle - steering_blend_from_angle) * weight;
                    if (state != TRACK_RING_GUIDE) steering_mode = "MODE:BLEND ";
                }
                else steering_blend_active = 0;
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

int main(void)
{
    clock_init(SYSTEM_CLOCK_600M); // 不可删除
    debug_init();                  // 调试端口初始化
    system_delay_ms(300);          // 等待主板其他外设上电完成

    Init();
    Vofa_Tuning_Init();
    TrackElements_Init();
    interrupt_global_enable(0);

    uint32 servo_last_time_us = timer_get(GPT_TIM_1);
    track_ring_state_t last_control_state = TRACK_RING_NORMAL;

    uart_init(UART_4, 115200, UART4_TX_C16, UART4_RX_C17); // 初始化串口1，波特率115200

    while (1)
    {
        Vofa_Tuning_Poll();
        uint32 motion_now_us = timer_get(GPT_TIM_1);
        update_track_motion(motion_now_us);
        TrackElements_Tick(motion_now_us, speed_target > 0.0f);
        if (TrackElements_Status()->stop_requested && speed_target > 0.0f)
            Vofa_Tuning_StopMotors();

        //  mt9v03x摄像头
        if (mt9v03x_finish_flag)
        {
            // 另寻空间将图像保存下来，以免产生因读写冲突带来的未知后果
            memcpy((uint8_t *)image, (uint8_t *)mt9v03x_image, sizeof(uint8_t) * MT9V03X_H * MT9V03X_W);
            // 仅统计赛道有效区域，避免顶部杂物改变下方赛道的二值化阈值。
            const uint16 track_top = IMG_TRACK_FIRST_ROW(MT9V03X_H);
            get_hist_gram(image[track_top], MT9V03X_H - track_top, MT9V03X_W, hist_gram);
            unsigned char threshold = get_threshold_otsu(hist_gram);
            // 二值化处理
            binaryzation_process((uint8_t *)image, MT9V03X_H, MT9V03X_W, threshold);
            // 此时像素已为 0/255；扫线固定按 128 区分黑白，不复用原始灰度阈值。
            auxiliary_process((uint8_t *)image, MT9V03X_H, MT9V03X_W, 128, left_line, mid_line, right_line);
            // 元素识别只读图像及三条线；逐帧运行环内、出口保持和支路引导。
            TrackElements_Process(image[0], MT9V03X_H, MT9V03X_W,
                                  left_line, mid_line, right_line, timer_get(GPT_TIM_1), speed_target > 0.0f);
            const track_elements_status_t *elements = TrackElements_Status();
            if (elements->stop_requested && speed_target > 0.0f)
            {
                Vofa_Tuning_StopMotors();
            }

            // 普通巡线保留原有前瞻；出环引导单独使用锁定支路目标，不改原始线。
            uint16 preview_start = SERVO_PREVIEW_START_ROW, preview_end = SERVO_PREVIEW_END_ROW;
            uint16 preview_rows = preview_end - preview_start;
            uint32 mid_sum = 0, left_sum = 0, right_sum = 0;
            for (uint16 row = preview_start; row < preview_end; ++row)
            {
                mid_sum += mid_line[row];
                left_sum += left_line[row];
                right_sum += right_line[row];
            }
            float mid_err = (MT9V03X_W / 2) - mid_sum / (float)preview_rows;
            if (elements->ring_state == TRACK_RING_GUIDE)
                mid_err = (MT9V03X_W / 2) - (float)elements->exit_guide_mid;
            float left_mean = left_sum / (float)preview_rows;
            float right_mean = right_sum / (float)preview_rows;
            // 按实际处理帧间隔计算 PID；uint32 差值可处理计时器回绕。
            uint32 servo_now_us = timer_get(GPT_TIM_1);
            float servo_dt = (uint32)(servo_now_us - servo_last_time_us) * 0.000001f;
            servo_last_time_us = servo_now_us;
            Vofa_Tuning_ApplyPending();
            if (elements->ring_state != last_control_state)
            {
                // CHECK 与普通巡线使用同一控制器，不能因普通 A 候选清掉 I/D。
                if (elements->ring_state >= TRACK_RING_ENTER || last_control_state >= TRACK_RING_ENTER)
                    Servo_Pid_Init(servo_pid.outmax);
                last_control_state = elements->ring_state;
            }
            // 固定打角期间不积累巡线 PID 状态，避免退出时的积分/微分突跳。
            float servo_offset = elements->ring_state == TRACK_RING_ENTER || elements->ring_state == TRACK_RING_EXIT ?
                                 0.0f : Servo_Pid_Ctrl(mid_err, servo_dt);
            float tmp_duty = servo_motor_duty_middle - servo_offset * SERVO_DIR;
            tmp_duty = apply_steering(tmp_duty);
            // 回传同一帧前瞻区域的平均误差和左右边线平均列坐标。
            Vofa_Tuning_Publish(mid_err, left_mean, right_mean, tmp_duty);

            // 红色边界和青色中线均来自原始扫线，未做环岛补线。
            tft180_displayimage03x((uint8_t *)image, TRACK_DISPLAY_WIDTH, TRACK_DISPLAY_HEIGHT);
            display_track_lines(elements);
            // 图像刷新会覆盖标记；CIRCLE 环内、EXIT 出口保持、GUIDE 出口引导。
            tft180_show_string(0, 16, steering_mode);
            // 直接 V 版本关闭几何入口；E/F 始终为出口确认帧数/门控原因。
            tft180_show_string(96, 16, "E:");
            tft180_show_uint(112, 16, elements->exit_votes, 1);
            // A/C/P/O 为出口门控；这里的 A 不是入环 A 跳变。
            tft180_show_string(0, 32, "A");
            tft180_show_uint(8, 32, elements->exit_armed, 1);
            tft180_show_string(24, 32, "C");
            tft180_show_uint(32, 32, elements->exit_corner_row != 0, 1);
            tft180_show_string(48, 32, "P");
            tft180_show_uint(56, 32, elements->exit_path_valid, 1);
            tft180_show_string(72, 32, "O");
            tft180_show_uint(80, 32, elements->exit_opening != 0, 1);
            tft180_show_string(96, 32, "F:");
            tft180_show_char(112, 32, (char)elements->exit_block_reason);

            // 显示关键信息
            tft180_show_string(0, 100, "L:");
            tft180_show_int(16, 100, encoder_data_1, 3);
            tft180_show_string(64, 100, "R:");
            tft180_show_int(80, 100, encoder_data_2, 3);
            // S: 0 巡线、1 入口候选(不大打角)、2 环内、4 出口保持、5 引导。
            // 非负状态用无符号显示，不预留符号位；最右侧 x=120 只容纳一个 8 像素字符。
            tft180_show_string(0, 120, "S:");
            tft180_show_uint(16, 120, elements->ring_state, 1);
            tft180_show_string(32, 120, "D:");
            tft180_show_uint(48, 120, elements->ring_side, 1);
            tft180_show_string(64, 120, "Z:");
            tft180_show_uint(80, 120, elements->zebra_count, 3);
            tft180_show_string(104, 120, "X:");
            tft180_show_uint(120, 120, elements->stop_requested, 1);
            // A: commanded servo angle after limiting; E: image error in pixels.
            tft180_show_string(0, 140, "A:");
            tft180_show_float(16, 140, tmp_duty, 3, 1);
            tft180_show_string(64, 140, "E:");
            tft180_show_float(80, 140, mid_err, 3, 1);

            mt9v03x_finish_flag = 0;
        }
    }
}

#endif // CAMERA_RAW_TEST
