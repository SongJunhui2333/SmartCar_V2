#include "img_process.h"
#include "zf_common_headfile.h"

// TFT180 屏幕显示开关：0 关闭并熄灭背光；1 恢复图像、叠线和环岛状态显示。
#define SMARTCAR_SCREEN_ENABLE (0)

// 1：仅测试摄像头原始灰度图；0：恢复原有行车程序。
#define CAMERA_RAW_TEST (0)

// 编码器引脚信息
// 请确保两轮编码器前进时回传值都为正数，若回传为负请isr.c中encoder_get_count前修改正负号
// 左轮编码器
#define ENCODER_1 (QTIMER1_ENCODER1)
#define ENCODER_1_A (QTIMER1_ENCODER1_CH1_C0)
#define ENCODER_1_B (QTIMER1_ENCODER1_CH2_C1)
// 右轮编码器
#define ENCODER_2 (QTIMER1_ENCODER2)
#define ENCODER_2_A (QTIMER1_ENCODER2_CH1_C2)
#define ENCODER_2_B (QTIMER1_ENCODER2_CH2_C24)

// 电机参数设置
// !!! 请确保dir和pwm脚不要弄反了，否则电机会疯转 !!!
// 左轮电机
#define MOTOR1_PWM (PWM2_MODULE0_CHA_C6)
#define MOTOR1_DIR (C7)
// 左电机前进需要的DIR脚的电平 (GPIO_HIGH or GPIO_LOW) 请自行测试
#define MOTOR1_FORWARD_DIR_LEVEL (GPIO_HIGH)
// 右轮电机
#define MOTOR2_PWM (PWM2_MODULE1_CHA_C8)
#define MOTOR2_DIR (C9)
// 右电机前进需要的DIR脚的电平 (GPIO_HIGH or GPIO_LOW) 请自行测试
#define MOTOR2_FORWARD_DIR_LEVEL (GPIO_LOW)

// 巡线调速参数：速度单位为编码器计数/10 ms。
#define MOTOR_SPEED_STRAIGHT_DEFAULT (90u)  // 直道目标速度，VOFA+ 的 target 可在运行时调整
#define MOTOR_SPEED_ERROR_DEADBAND_PX (10u) // 中线偏差不超过此值时保持直道速度，单位像素
#define MOTOR_SPEED_ERROR_FULL_PX (30u)     // 偏差达到此值时用最低弯道速度，单位像素
#define MOTOR_SPEED_CURVE_PERCENT (70u)     // 最低弯道速度占直道目标的百分比
#define MOTOR_SPEED_RING_PERCENT (65u)      // 环岛预告至出环的速度上限，占直道目标的百分比

#if MOTOR_SPEED_STRAIGHT_DEFAULT <= 0 || MOTOR_SPEED_ERROR_DEADBAND_PX < 0 ||                                          \
    MOTOR_SPEED_ERROR_FULL_PX <= MOTOR_SPEED_ERROR_DEADBAND_PX || MOTOR_SPEED_CURVE_PERCENT < 1 ||                     \
    MOTOR_SPEED_CURVE_PERCENT > 100 || MOTOR_SPEED_RING_PERCENT < 1 || MOTOR_SPEED_RING_PERCENT > 100
#error "Invalid track speed configuration"
#endif

// 减速前瞻：在舵机取样区域上方提前观察弯道，行号从 0 开始。
#define MOTOR_SPEED_PREVIEW_START_ROW (30) // 起始行包含
#define MOTOR_SPEED_PREVIEW_END_ROW (50)   // 结束行不包含

#if MOTOR_SPEED_PREVIEW_START_ROW < IMG_TRACK_FIRST_ROW(MT9V03X_H) || MOTOR_SPEED_PREVIEW_END_ROW > MT9V03X_H ||       \
    MOTOR_SPEED_PREVIEW_START_ROW >= MOTOR_SPEED_PREVIEW_END_ROW
#error "Invalid motor speed preview row range"
#endif

// 正常行驶采用原 PID，超速较大时立即切换为主动反向制动。速度单位：编码器计数/10 ms。
#define MOTOR_SPEED_BRAKE_ENABLE (1)        // 1：开启行驶中主动制动；0：恢复原速度 PID
#define MOTOR_SPEED_BRAKE_START_ERROR (10u) // 实际速度超过目标多少才反打
#define MOTOR_SPEED_BRAKE_FULL_ERROR (20u)  // 达到最大反向 PWM 所需的超速量
#define MOTOR_SPEED_BRAKE_MAX_DUTY (7000u)  // 最大反向制动占空比，3000=30%；按实车逐渐调节

#if MOTOR_SPEED_BRAKE_ENABLE < 0 || MOTOR_SPEED_BRAKE_ENABLE > 1 || MOTOR_SPEED_BRAKE_START_ERROR < 0 ||               \
    MOTOR_SPEED_BRAKE_FULL_ERROR <= MOTOR_SPEED_BRAKE_START_ERROR || MOTOR_SPEED_BRAKE_MAX_DUTY < 0 ||                 \
    MOTOR_SPEED_BRAKE_MAX_DUTY > PWM_DUTY_MAX
#error "Invalid driving brake configuration"
#endif

// 大弯道差速参数。增益默认值可在 VOFA+ 用 diff_kp、diff_ki、diff_kd 临时调整。
#define MOTOR_SPEED_DIFF_START_PX (20u)    // 偏差超过此像素数才介入，调小会更早介入
#define MOTOR_SPEED_DIFF_KP (0.100f)       // 比例增益，调大使相同偏差产生更大的差速
#define MOTOR_SPEED_DIFF_KI (0.005f)       // 积分增益，补偿持续的大弯道偏差
#define MOTOR_SPEED_DIFF_KD (0.000f)       // 微分增益，偏差回落时提前收小差速
#define MOTOR_SPEED_DIFF_MAX_PERCENT (40u) // 单轮最多增减基础速度的百分比

#if MOTOR_SPEED_DIFF_START_PX < 0 || MOTOR_SPEED_DIFF_START_PX >= MT9V03X_W / 2 || MOTOR_SPEED_DIFF_MAX_PERCENT < 1 || \
    MOTOR_SPEED_DIFF_MAX_PERCENT >= 100
#error "Invalid differential speed configuration"
#endif

// 停车请求发出后额外前进的时间（ms）；0 表示入环打角结束即反转。
#define MOTOR_ZEBRA_FORWARD_MS (200u)
// Reverse duration in milliseconds; zero skips the reverse stage.
#define MOTOR_ZEBRA_REVERSE_MS (400u)
#define MOTOR_ZEBRA_REVERSE_DUTY (5000u) // PWM_DUTY_MAX=10000，1000 为 10%

// Keep the duration within half of the 32-bit microsecond timer range.
#if MOTOR_ZEBRA_FORWARD_MS < 0 || MOTOR_ZEBRA_FORWARD_MS > 2147483u || MOTOR_ZEBRA_REVERSE_MS < 0 ||                   \
    MOTOR_ZEBRA_REVERSE_MS > 2147483u || MOTOR_ZEBRA_REVERSE_DUTY < 0 || MOTOR_ZEBRA_REVERSE_DUTY > 5000u
#error "Invalid zebra reverse-stop configuration"
#endif

// 舵机参数设置
#define SERVO_MOTOR_PWM (PWM4_MODULE2_CHA_C30) // 定义主板上舵机对应引脚
#define SERVO_MOTOR_FREQ (50)                  // 定义主板上舵机频率  请务必注意范围 50-300
#define SERVO_MOTOR_L_MAX (107)                // 定义主板上舵机活动范围(左打方向的极限值) 角度 自行标定
#define SERVO_MOTOR_R_MAX (79)                 // 定义主板上舵机活动范围(右打方向的极限值) 角度 自行标定
#define SERVO_DIR (SERVO_MOTOR_L_MAX > SERVO_MOTOR_R_MAX ? -1.f : 1.f) // 根据左右duty的大小自动决定舵机方向

// 转向前瞻区域：行号从 0 开始，向图像上方前移可增加前瞻。
// 起始行包含、结束行不包含；保留当前已设置的参考行范围。
#define SERVO_PREVIEW_START_ROW (MT9V03X_H / 2)
#define SERVO_PREVIEW_END_ROW (MT9V03X_H - 20)

#if (SERVO_PREVIEW_START_ROW < 0 || SERVO_PREVIEW_END_ROW > MT9V03X_H ||                                               \
     SERVO_PREVIEW_START_ROW >= SERVO_PREVIEW_END_ROW)
#error "Invalid servo preview row range"
#endif

// 以下宏在初步测试例程时不可更改，后面若需更改舵机算法可以自行更改
// ------------------ 舵机占空比计算方式 ------------------
//
// 舵机对应的 0-180 活动角度对应 控制脉冲的 0.5ms-2.5ms 高电平
//
// 那么不同频率下的占空比计算方式就是
// PWM_DUTY_MAX/(1000/freq)*(1+Angle/180) 在 50hz 时就是 PWM_DUTY_MAX/(1000/50)*(1+Angle/180)
//
// 那么 100hz 下 90度的打角 即高电平时间1.5ms 计算套用为
// PWM_DUTY_MAX/(1000/100)*(1+90/180) = PWM_DUTY_MAX/10*1.5
//
// ------------------ 舵机占空比计算方式 ------------------
#define SERVO_MOTOR_DUTY(x) ((float)PWM_DUTY_MAX / (1000.0 / (float)SERVO_MOTOR_FREQ) * (0.5 + (float)(x) / 90.0))

#if (SERVO_MOTOR_FREQ < 50 || SERVO_MOTOR_FREQ > 300)
#error "SERVO_MOTOR_FREQ ERROE!"
#endif
