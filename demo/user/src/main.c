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
    track_ring_state_t last_ring_state = TRACK_RING_NORMAL;

    uart_init(UART_4, 115200, UART4_TX_C16, UART4_RX_C17); // 初始化串口1，波特率115200

    while (1)
    {
        Vofa_Tuning_Poll();

        //  mt9v03x摄像头
        if (mt9v03x_finish_flag)
        {
            // 另寻空间将图像保存下来，以免产生因读写冲突带来的未知后果
            memcpy((uint8_t *)image, (uint8_t *)mt9v03x_image, sizeof(uint8_t) * MT9V03X_H * MT9V03X_W);
            // 获取直方图
            get_hist_gram((uint8_t *)image, MT9V03X_H, MT9V03X_W, hist_gram);
            unsigned char threshold = get_threshold_otsu(hist_gram);
            // 二值化处理
            binaryzation_process((uint8_t *)image, MT9V03X_H, MT9V03X_W, threshold);
            // 此时像素已为 0/255；扫线固定按 128 区分黑白，不复用原始灰度阈值。
            auxiliary_process((uint8_t *)image, MT9V03X_H, MT9V03X_W, 128, left_line, mid_line, right_line);
            // 原始二值图先识别斑马线，再识别环岛并修正边线；不在中断中处理。
            TrackElements_Process(image[0], MT9V03X_H, MT9V03X_W,
                                  left_line, mid_line, right_line, timer_get(GPT_TIM_1), speed_target > 0.0f);
            const track_elements_status_t *elements = TrackElements_Status();
            if (elements->stop_requested && speed_target > 0.0f)
            {
                Vofa_Tuning_StopMotors();
            }

            // 对 main.h 配置的前瞻区域等权平均，保留平均值的小数部分。
            uint16 preview_rows = SERVO_PREVIEW_END_ROW - SERVO_PREVIEW_START_ROW;
            uint32 mid_sum = 0, left_sum = 0, right_sum = 0;
            for (uint16 row = SERVO_PREVIEW_START_ROW; row < SERVO_PREVIEW_END_ROW; ++row)
            {
                mid_sum += mid_line[row];
                left_sum += left_line[row];
                right_sum += right_line[row];
            }
            float mid_err = (MT9V03X_W / 2) - mid_sum / (float)preview_rows;
            float left_mean = left_sum / (float)preview_rows;
            float right_mean = right_sum / (float)preview_rows;
            // 按实际处理帧间隔计算 PID；uint32 差值可处理计时器回绕。
            uint32 servo_now_us = timer_get(GPT_TIM_1);
            float servo_dt = (uint32)(servo_now_us - servo_last_time_us) * 0.000001f;
            servo_last_time_us = servo_now_us;
            Vofa_Tuning_ApplyPending();
            if (elements->ring_state != last_ring_state)
            {
                // 补线策略切换时清除 I/D 历史，避免人工中线跳变触发微分突跳。
                Servo_Pid_Init(servo_pid.outmax);
                last_ring_state = elements->ring_state;
            }
            float servo_offset = Servo_Pid_Ctrl(mid_err, servo_dt);
            float tmp_duty = servo_motor_duty_middle - servo_offset * SERVO_DIR;
            // 限幅
            tmp_duty = MAX(tmp_duty, MIN(SERVO_MOTOR_L_MAX, SERVO_MOTOR_R_MAX));
            tmp_duty = MIN(tmp_duty, MAX(SERVO_MOTOR_L_MAX, SERVO_MOTOR_R_MAX));
            pwm_set_duty(SERVO_MOTOR_PWM, SERVO_MOTOR_DUTY(tmp_duty));
            // 回传同一帧前瞻区域的平均误差和左右边线平均列坐标。
            Vofa_Tuning_Publish(mid_err, left_mean, right_mean, tmp_duty);

            // 先更新舵机，再叠加边线和刷屏，缩短当前帧到转向输出的延迟。
            for (uint8_t _i = 0; _i < MT9V03X_H; ++_i)
            {
                // 将边界线也显示出来
                image[_i][left_line[_i]] = 0;
                image[_i][mid_line[_i]] = 0;
                image[_i][right_line[_i]] = 0;
            }
            // 显示图像
            tft180_displayimage03x((uint8_t *)image, 125, 100);

            // 显示关键信息
            tft180_show_string(0, 100, "L:");
            tft180_show_int(16, 100, encoder_data_1, 3);
            tft180_show_string(64, 100, "R:");
            tft180_show_int(80, 100, encoder_data_2, 3);
            // S: 环岛阶段 0~4；D: 左/右 1/2；Z: 斑马线次数；X: 停车锁存。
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

            // 处理完一帧图像后务必把该标志位清零！
            mt9v03x_finish_flag = 0;
        }
    }
}

#endif // CAMERA_RAW_TEST
