/* 改编自 SmartCar.zip。Copyright (c) 2025 huihui; MIT, see track_elements.LICENSE. */
#ifndef TRACK_ELEMENTS_CONFIG_H
#define TRACK_ELEMENTS_CONFIG_H

/* 默认按实拍图的下方尖角、入口开口及出口宽白通路顺序识别。原始三条线只读。 */
/* Photo sequence: lower tip -> side-connected lobe -> wide transverse exit opening.
 * Set to 0 to use the retained legacy A/V implementation. */
#ifndef TRACK_RING_PHOTO_ENABLE
#define TRACK_RING_PHOTO_ENABLE 1
#endif
/* 以下实拍模式宏为各环岛参数表的默认值。可在下方逐个环岛单独修改。 */
#define TRACK_RING_PHOTO_PREVIEW_FRAMES 2
#define TRACK_RING_PHOTO_ENTRY_FRAMES 1
/* 进入环岛预告后，连续这么久未识别到匹配的预告或入口特征，就退出预告（毫秒）。 */
#define TRACK_RING_PHOTO_APPROACH_TIMEOUT_MS 6000u

/* 实拍模式兜底行程，两轮实际编码器累计计数的平均值。图像先确认时立即打角。
 * 初值 3465 对应 82×65% 计数/10 ms 行驶约 650 ms 的名义行程。设为 0 关闭对应兜底。 */
#ifndef TRACK_RING_PHOTO_ENTRY_FALLBACK_COUNTS
#define TRACK_RING_PHOTO_ENTRY_FALLBACK_COUNTS (3465u - 500u) // 从进入 PREVIEW 起累计，达到此值按预告方向入环
#endif
#ifndef TRACK_RING_PHOTO_EXIT_FALLBACK_COUNTS
#define TRACK_RING_PHOTO_EXIT_FALLBACK_COUNTS 3465u // 从入环打角结束、进入 INSIDE 起重新累计，达到此值同向出环
#endif

/* 入环和出环确认后固定打角的持续时间（毫秒），按时间计时，与轮速无关。 */
#define TRACK_RING_PHOTO_ENTRY_TURN_MS 250u    // 入环打角时间
#define TRACK_RING_PHOTO_EXIT_TURN_MS 500u     // 出环打角时间
#define TRACK_RING_PHOTO_EXIT_DIFF_PERCENT 30u // 出环打角期间内轮减速、外轮加速，占基础速度的百分比；0 关闭

/* 进入 INSIDE 时按环岛方向预置一次积分，此后由图像 PID 更新，出环时清零。
 * 设为 100 表示积分限幅的 100%；0 表示从零积分开始。 */
#define TRACK_RING_PHOTO_INSIDE_SERVO_I_PERCENT 100      // 舵机积分初值，占角度积分上限的百分比
#define TRACK_RING_PHOTO_INSIDE_DIFF_I_PERCENT (80 + 10) // 差速积分初值，占差速积分上限的百分比

/* 出环白带按二值图像判定，连续行数和宽度差以 188×120 为基准随分辨率缩放。 */
#define TRACK_RING_PHOTO_EXIT_WHITE_PERCENT 80 // 每行从环岛侧量起的连续白色宽度至少占图像宽度的百分比
#define TRACK_RING_PHOTO_EXIT_OPEN_ROWS 3      // 符合上述白色宽度条件的最少连续行数
#define TRACK_RING_PHOTO_EXIT_WIDTH_GAIN_PX 20 // 中部白带平均宽度至少比下方近处车道平均宽度多出的像素数

#define TRACK_RING_ENABLE 1
#define TRACK_ZEBRA_ENABLE 1
/* A 阈值保留现场设置；本版 TRACK_RING_REQUIRE_AV=0，A 完全不参与跳变识别。 */
#define TRACK_JUMP_A_PX 10
/* V 要求严格大于 20 个横向像素（至少 21）；连续确认后直接进入 CIRCLE。 */
#define TRACK_JUMP_V_PX 10
#define TRACK_RING_REQUIRE_AV 0
/* A→V 兼容参数，本版不用此候选等待时间。 */
#define TRACK_RING_APPROACH_TIMEOUT_MS 1500u
/* 检测上沿占原图高度百分比：34 对应 120 行原图第 40 行。
 * 保留两帧确认、双侧跳变排除与顶部背景屏蔽。 */
#define TRACK_JUMP_SCAN_TOP_PERCENT 34
/* V 位置回到共同扫描上沿：34%，120 行时特征 y=40..117，取消此前 65% 限制。
 * 调整上面的 TRACK_JUMP_SCAN_TOP_PERCENT：增大更靠下/更晚，减小更靠上/更早。 */
#define TRACK_JUMP_V_MIN_ROW_PERCENT TRACK_JUMP_SCAN_TOP_PERCENT
#define TRACK_EVENT_FRAMES 2
/* 连续帧必须跟踪同一位置的跳变，单位为 188×120 原图像素。 */
#define TRACK_JUMP_TRACK_X_PX 12
#define TRACK_JUMP_TRACK_Y_PX 8
/* A→V 兼容参数，本版不要求 A/V 位置关联；V 自身仍需逐帧位置连续。 */
#define TRACK_RING_AV_MAX_X_PX 32
#define TRACK_RING_AV_MAX_Y_PX 32
/* 关闭几何入口候选，直接 V 模式不使用 G 或几何尖端作为入环条件。 */
#define TRACK_RING_GEOM_ENABLE 0
#define TRACK_RING_GEOM_CONFIRM_FRAMES 3
/* 以下像素阈值按 188×120 原图缩放。 */
#define TRACK_RING_GEOM_MIN_TIP_PX 12
#define TRACK_RING_GEOM_SHOULDER_ROWS 10
#define TRACK_RING_GEOM_MIN_RISE_PX 4
#define TRACK_RING_GEOM_OPEN_ROWS 6
#define TRACK_RING_GEOM_OUTER_SPAN 20
#define TRACK_RING_GEOM_OUTER_ERROR_PX 4
#define TRACK_RING_GEOM_WHITE_PERCENT 85
/* 起跑屏蔽 1 s；一次动作后冷却 1 s，还需两侧特征先连续消失才能再次触发。 */
#define TRACK_STARTUP_US 1000000u
#define TRACK_RING_COOLDOWN_US 1000000u

/* 打角幅度（不是舵机动作速度）：从中位到该侧标定端点的百分比，100 为端点。
 * 已是 100 且端点已实测，不能继续增大；触发早晚调 TRACK_JUMP_SCAN_TOP_PERCENT。 */
#define TRACK_RING_TURN_PERCENT 100
/* 按参考速度计的等效环内行程：40 计数/10 ms 时约 1200 ms。
 * 使用实际编码器反馈累积；车速变化时不会把固定毫秒数当固定位置。
 * 这是无厘米换算时的初始试验值，不等于已标定的完整一圈行程。
 * 调大=更晚允许出环，调小=更早允许出环；到达此行程仍须确认出口才退出 CIRCLE。 */
#define TRACK_RING_REFERENCE_SPEED 40
#define TRACK_RING_TURN_MS 1200u
/* 入环后至少 300 ms 不确认出口，防止把入口立即当出口。 */
#define TRACK_RING_ENTRY_GUARD_MS 300u
/* 出口确认后再走参考速度下 300 ms 的等效行程，再交给出口引导。
 * 调大=确认出口后继续打角更久；调小=更早进入 GUIDE。 */
#define TRACK_RING_EXIT_HOLD_MS 300u
#define TRACK_RING_EXIT_CONFIRM_FRAMES 3
#define TRACK_RING_ENTRY_CLEAR_FRAMES 3
#define TRACK_RING_RECOVER_FRAMES 4
/* 路径最多跨过连续 2 行、总计 3 行缺失；长黑区仍拒绝。 */
#define TRACK_RING_EXIT_MAX_GAP_ROWS 2
#define TRACK_RING_EXIT_MAX_MISSING_ROWS 3
#define TRACK_RING_EXIT_MIN_COVER_PERCENT 85
/* 1 优先延续车前近处道路方向，适用于相切环岛主路出口；0 用下面的左右支规则。 */
#define TRACK_RING_EXIT_SELECT_FORWARD 1
/* 防止找不到出口而持续绕圈：超时请求停车；不是自动恢复普通巡线。 */
#define TRACK_RING_TIMEOUT_MS 6000u
/* 当前试验：左环优先左支、右环优先右支；0 则镜像选择另一支。需实车核对出口。 */
#define TRACK_RING_EXIT_TOWARD_RING 1
/* 出口保持结束后，向实时出口引导角度平滑交接的时间。 */
#define TRACK_RING_BLEND_MS 300u

/* 每圈环岛数量：1 使用第 1 组，2 依次使用第 1、2 组。
 * 完整出环后才切换下一组，最后一组完成后回到第 1 组；重新发车从第 1 组开始。
 * 直接将各组等号右侧的默认宏替换为实车参数即可独立调节。
 * 增加环岛时复制下面一组配置并增加 TRACK_RING_COUNT。 */
#ifndef TRACK_RING_COUNT
#define TRACK_RING_COUNT 1
#endif
#if TRACK_RING_COUNT < 1 || TRACK_RING_COUNT > 255
#error "Invalid TRACK_RING_COUNT"
#endif

#ifndef TRACK_RING_PHOTO_PROFILE_TABLE
#define TRACK_RING_PHOTO_PROFILE_TABLE                                                                                 \
    {                                                                                                                  \
        {                                                                                                              \
            /* 第 1 个环岛（按发车后的遇见顺序） */                                                                    \
            .entry_fallback_counts =                                                                                   \
                TRACK_RING_PHOTO_ENTRY_FALLBACK_COUNTS, /* 入环兜底：PREVIEW 后的平均编码器计数，0 禁用 */             \
            .exit_fallback_counts =                                                                                    \
                TRACK_RING_PHOTO_EXIT_FALLBACK_COUNTS,               /* 出环兜底：INSIDE 后的平均编码器计数，0 禁用 */ \
            .entry_turn_ms = TRACK_RING_PHOTO_ENTRY_TURN_MS,         /* 入环固定打角时间（ms） */                      \
            .exit_turn_ms = TRACK_RING_PHOTO_EXIT_TURN_MS,           /* 出环固定打角时间（ms） */                      \
            .entry_turn_percent = TRACK_RING_TURN_PERCENT,           /* 入环打角幅度（1~100%，100 为打满） */          \
            .exit_turn_percent = TRACK_RING_TURN_PERCENT,            /* 出环打角幅度（1~100%） */                      \
            .exit_diff_percent = TRACK_RING_PHOTO_EXIT_DIFF_PERCENT, /* 出环差速百分比，受全局差速上限限制 */          \
            .inside_servo_i_percent = TRACK_RING_PHOTO_INSIDE_SERVO_I_PERCENT, /* 环内舵机积分预置百分比（0~100） */   \
            .inside_diff_i_percent = TRACK_RING_PHOTO_INSIDE_DIFF_I_PERCENT,   /* 环内差速积分预置百分比（0~100） */   \
            .preview_frames = TRACK_RING_PHOTO_PREVIEW_FRAMES,                 /* 预告确认帧数（2~10） */              \
            .entry_frames = TRACK_RING_PHOTO_ENTRY_FRAMES,                     /* 入环确认帧数（1~10） */              \
            .entry_clear_frames = TRACK_RING_ENTRY_CLEAR_FRAMES,               /* 入口特征消失确认帧数 */              \
            .exit_confirm_frames = TRACK_RING_EXIT_CONFIRM_FRAMES,             /* 出环确认帧数 */                      \
            .approach_timeout_ms = TRACK_RING_PHOTO_APPROACH_TIMEOUT_MS,       /* 预告超时（ms） */                    \
            .exit_white_percent = TRACK_RING_PHOTO_EXIT_WHITE_PERCENT,         /* 出环连续白色宽度百分比（60~95） */   \
            .exit_open_rows = TRACK_RING_PHOTO_EXIT_OPEN_ROWS,                 /* 出环白带最少连续行数（3~20） */      \
            .exit_width_gain_px = TRACK_RING_PHOTO_EXIT_WIDTH_GAIN_PX, /* 出环中部与近处白带宽度差（像素，5~80） */    \
        },                                                                                                             \
        {                                                                                                              \
            /* 第 2 个环岛（按发车后的遇见顺序） */                                                                    \
            .entry_fallback_counts =                                                                                   \
                TRACK_RING_PHOTO_ENTRY_FALLBACK_COUNTS, /* 入环兜底：PREVIEW 后的平均编码器计数，0 禁用 */             \
            .exit_fallback_counts =                                                                                    \
                TRACK_RING_PHOTO_EXIT_FALLBACK_COUNTS,               /* 出环兜底：INSIDE 后的平均编码器计数，0 禁用 */ \
            .entry_turn_ms = TRACK_RING_PHOTO_ENTRY_TURN_MS,         /* 入环固定打角时间（ms） */                      \
            .exit_turn_ms = TRACK_RING_PHOTO_EXIT_TURN_MS,           /* 出环固定打角时间（ms） */                      \
            .entry_turn_percent = TRACK_RING_TURN_PERCENT,           /* 入环打角幅度（1~100%，100 为打满） */          \
            .exit_turn_percent = TRACK_RING_TURN_PERCENT,            /* 出环打角幅度（1~100%） */                      \
            .exit_diff_percent = TRACK_RING_PHOTO_EXIT_DIFF_PERCENT, /* 出环差速百分比，受全局差速上限限制 */          \
            .inside_servo_i_percent = TRACK_RING_PHOTO_INSIDE_SERVO_I_PERCENT, /* 环内舵机积分预置百分比（0~100） */   \
            .inside_diff_i_percent = TRACK_RING_PHOTO_INSIDE_DIFF_I_PERCENT,   /* 环内差速积分预置百分比（0~100） */   \
            .preview_frames = TRACK_RING_PHOTO_PREVIEW_FRAMES,                 /* 预告确认帧数（2~10） */              \
            .entry_frames = TRACK_RING_PHOTO_ENTRY_FRAMES,                     /* 入环确认帧数（1~10） */              \
            .entry_clear_frames = TRACK_RING_ENTRY_CLEAR_FRAMES,               /* 入口特征消失确认帧数 */              \
            .exit_confirm_frames = TRACK_RING_EXIT_CONFIRM_FRAMES,             /* 出环确认帧数 */                      \
            .approach_timeout_ms = TRACK_RING_PHOTO_APPROACH_TIMEOUT_MS,       /* 预告超时（ms） */                    \
            .exit_white_percent = TRACK_RING_PHOTO_EXIT_WHITE_PERCENT,         /* 出环连续白色宽度百分比（60~95） */   \
            .exit_open_rows = TRACK_RING_PHOTO_EXIT_OPEN_ROWS,                 /* 出环白带最少连续行数（3~20） */      \
            .exit_width_gain_px = TRACK_RING_PHOTO_EXIT_WIDTH_GAIN_PX, /* 出环中部与近处白带宽度差（像素，5~80） */    \
        },                                                                                                             \
    }
#endif

/* 斑马线参数：候选或已确认时抑制环岛触发，保留现有计数/停车行为。 */
/* 搜索图像下方 55%~90% 高度，120 行图像对应第 66~108 行，含两端。 */
#define TRACK_ZEBRA_SCAN_TOP_PERCENT 55
#define TRACK_ZEBRA_SCAN_BOTTOM_PERCENT 90
/* 至少连续 5 行各有 7 次黑白跳变，排除单行噪声和过薄的横向干扰。 */
#define TRACK_ZEBRA_MIN_ROWS 5
#define TRACK_ZEBRA_TRANSITIONS 7
/* 只在估计赛道内部窗口统计跳变，不把整幅图的路外杂物计为斑马线。 */
#define TRACK_ZEBRA_ROI_PERCENT 75
/* 斑马线连续 3 帧确认：增大减少短噪声计数，但未确认的候选帧也会抑制环岛。 */
#define TRACK_ZEBRA_CONFIRM_FRAMES 3
/* 连续 3 帧未达标才判离开：同一区域重复计数可增大，邻近两处被合并可减小。 */
#define TRACK_ZEBRA_CLEAR_FRAMES 3
/* 两次计数至少间隔 700 ms，且需先确认离开：重复计数可增大，相邻区域漏计可减小。 */
#define TRACK_ZEBRA_REARM_US 700000u
/* 斑马线确认时计数，停车后保留，重新起跑时清零。0 关闭本轮斑马线相关停车。 */
#define TRACK_ZEBRA_STOP_COUNT 1
/* 1：实拍模式累计达到次数后，等待下一次入环 ENTER 打角结束再停车；0：直接斑马线停车。 */
#define TRACK_ZEBRA_STOP_AFTER_RING 1

#if TRACK_ZEBRA_SCAN_TOP_PERCENT < 0 || TRACK_ZEBRA_SCAN_TOP_PERCENT >= TRACK_ZEBRA_SCAN_BOTTOM_PERCENT ||             \
    TRACK_ZEBRA_SCAN_BOTTOM_PERCENT >= 100 || TRACK_ZEBRA_MIN_ROWS < 1 || TRACK_ZEBRA_MIN_ROWS > 255 ||                \
    TRACK_ZEBRA_TRANSITIONS < 1 || TRACK_ZEBRA_TRANSITIONS > 255
#error "Invalid zebra scan configuration"
#endif

#if TRACK_RING_TURN_PERCENT < 1 || TRACK_RING_TURN_PERCENT > 100 || TRACK_RING_TURN_MS < 1 ||                          \
    TRACK_RING_TURN_MS > 10000 || TRACK_RING_REFERENCE_SPEED < 1 || TRACK_RING_REFERENCE_SPEED > 1000 ||               \
    TRACK_RING_ENTRY_GUARD_MS < 1 || TRACK_RING_ENTRY_GUARD_MS > 10000 || TRACK_RING_BLEND_MS < 1 ||                   \
    TRACK_RING_BLEND_MS > 10000 || TRACK_RING_EXIT_HOLD_MS < 1 || TRACK_RING_EXIT_HOLD_MS > 10000 ||                   \
    TRACK_RING_TIMEOUT_MS <= TRACK_RING_TURN_MS + TRACK_RING_EXIT_HOLD_MS || TRACK_RING_TIMEOUT_MS > 60000 ||          \
    TRACK_RING_EXIT_TOWARD_RING < 0 || TRACK_RING_EXIT_TOWARD_RING > 1 || TRACK_RING_EXIT_SELECT_FORWARD < 0 ||        \
    TRACK_RING_EXIT_SELECT_FORWARD > 1 || TRACK_RING_EXIT_MAX_GAP_ROWS < 0 || TRACK_RING_EXIT_MAX_GAP_ROWS > 5 ||      \
    TRACK_RING_EXIT_MAX_MISSING_ROWS < TRACK_RING_EXIT_MAX_GAP_ROWS || TRACK_RING_EXIT_MAX_MISSING_ROWS > 10 ||        \
    TRACK_RING_EXIT_MIN_COVER_PERCENT < 50 || TRACK_RING_EXIT_MIN_COVER_PERCENT > 100
#error "Invalid direct ring turn configuration"
#endif

#if TRACK_RING_GEOM_ENABLE < 0 || TRACK_RING_GEOM_ENABLE > 1 || TRACK_RING_GEOM_CONFIRM_FRAMES < 3 ||                  \
    TRACK_RING_GEOM_CONFIRM_FRAMES > 255 || TRACK_RING_GEOM_MIN_TIP_PX < 3 || TRACK_RING_GEOM_MIN_TIP_PX > 100 ||      \
    TRACK_RING_GEOM_SHOULDER_ROWS < 3 || TRACK_RING_GEOM_SHOULDER_ROWS > 30 || TRACK_RING_GEOM_MIN_RISE_PX < 1 ||      \
    TRACK_RING_GEOM_MIN_RISE_PX > 50 || TRACK_RING_GEOM_OPEN_ROWS < 3 || TRACK_RING_GEOM_OPEN_ROWS > 20 ||             \
    TRACK_RING_GEOM_OUTER_SPAN < 10 || TRACK_RING_GEOM_OUTER_SPAN > 40 || TRACK_RING_GEOM_OUTER_ERROR_PX < 1 ||        \
    TRACK_RING_GEOM_OUTER_ERROR_PX > 20 || TRACK_RING_GEOM_WHITE_PERCENT < 50 ||                                       \
    TRACK_RING_GEOM_WHITE_PERCENT > 100 || TRACK_RING_REQUIRE_AV < 0 || TRACK_RING_REQUIRE_AV > 1 ||                   \
    TRACK_RING_APPROACH_TIMEOUT_MS < 1 || TRACK_RING_APPROACH_TIMEOUT_MS > 10000 || TRACK_ZEBRA_ROI_PERCENT < 25 ||    \
    TRACK_ZEBRA_ROI_PERCENT > 100 || TRACK_JUMP_SCAN_TOP_PERCENT < 1 || TRACK_JUMP_SCAN_TOP_PERCENT > 90 ||            \
    TRACK_JUMP_V_MIN_ROW_PERCENT < TRACK_JUMP_SCAN_TOP_PERCENT || TRACK_JUMP_V_MIN_ROW_PERCENT > 90 ||                 \
    TRACK_JUMP_TRACK_X_PX < 1 || TRACK_JUMP_TRACK_X_PX > 254 || TRACK_JUMP_TRACK_Y_PX < 1 ||                           \
    TRACK_JUMP_TRACK_Y_PX > 254 || TRACK_RING_AV_MAX_X_PX < 1 || TRACK_RING_AV_MAX_X_PX > 254 ||                       \
    TRACK_RING_AV_MAX_Y_PX < 1 || TRACK_RING_AV_MAX_Y_PX > 254 || TRACK_JUMP_A_PX < 1 || TRACK_JUMP_A_PX > 254 ||      \
    TRACK_JUMP_V_PX < 1 || TRACK_JUMP_V_PX > 254 || TRACK_EVENT_FRAMES < 1 || TRACK_EVENT_FRAMES > 255 ||              \
    TRACK_ZEBRA_CONFIRM_FRAMES < 1 || TRACK_ZEBRA_CONFIRM_FRAMES > 255 || TRACK_ZEBRA_CLEAR_FRAMES < 1 ||              \
    TRACK_ZEBRA_CLEAR_FRAMES > 255 || TRACK_ZEBRA_STOP_COUNT < 0 || TRACK_ZEBRA_STOP_COUNT > 255 ||                    \
    TRACK_ZEBRA_STOP_AFTER_RING < 0 || TRACK_ZEBRA_STOP_AFTER_RING > 1 || TRACK_RING_EXIT_CONFIRM_FRAMES < 1 ||        \
    TRACK_RING_EXIT_CONFIRM_FRAMES > 255 || TRACK_RING_ENTRY_CLEAR_FRAMES < 1 ||                                       \
    TRACK_RING_ENTRY_CLEAR_FRAMES > 255 || TRACK_RING_RECOVER_FRAMES < 1 || TRACK_RING_RECOVER_FRAMES > 255
#error "Invalid track element confirmation/count configuration"
#endif

#if TRACK_RING_PHOTO_ENABLE < 0 || TRACK_RING_PHOTO_ENABLE > 1 || TRACK_RING_PHOTO_PREVIEW_FRAMES < 2 ||               \
    TRACK_RING_PHOTO_PREVIEW_FRAMES > 10 || TRACK_RING_PHOTO_ENTRY_FRAMES < 1 || TRACK_RING_PHOTO_ENTRY_FRAMES > 10 || \
    TRACK_RING_PHOTO_APPROACH_TIMEOUT_MS < 100 || TRACK_RING_PHOTO_APPROACH_TIMEOUT_MS > 60000 ||                      \
    TRACK_RING_PHOTO_ENTRY_TURN_MS < 1 || TRACK_RING_PHOTO_ENTRY_TURN_MS > 2000 ||                                     \
    TRACK_RING_PHOTO_EXIT_TURN_MS < 1 || TRACK_RING_PHOTO_EXIT_TURN_MS > 2000 ||                                       \
    TRACK_RING_PHOTO_INSIDE_SERVO_I_PERCENT < 0 || TRACK_RING_PHOTO_INSIDE_SERVO_I_PERCENT > 100 ||                    \
    TRACK_RING_PHOTO_INSIDE_DIFF_I_PERCENT < 0 || TRACK_RING_PHOTO_INSIDE_DIFF_I_PERCENT > 100 ||                      \
    TRACK_RING_PHOTO_EXIT_DIFF_PERCENT < 0 || TRACK_RING_PHOTO_EXIT_DIFF_PERCENT >= 100
#error "Invalid photo ring configuration"
#endif

#if TRACK_RING_PHOTO_ENTRY_FALLBACK_COUNTS < 0 || TRACK_RING_PHOTO_ENTRY_FALLBACK_COUNTS > 0xffffffffu ||              \
    TRACK_RING_PHOTO_EXIT_FALLBACK_COUNTS < 0 || TRACK_RING_PHOTO_EXIT_FALLBACK_COUNTS > 0xffffffffu
#error "Invalid photo ring fallback counts"
#endif

#if TRACK_RING_PHOTO_EXIT_WHITE_PERCENT < 60 || TRACK_RING_PHOTO_EXIT_WHITE_PERCENT > 95 ||                            \
    TRACK_RING_PHOTO_EXIT_OPEN_ROWS < 3 || TRACK_RING_PHOTO_EXIT_OPEN_ROWS > 20 ||                                     \
    TRACK_RING_PHOTO_EXIT_WIDTH_GAIN_PX < 5 || TRACK_RING_PHOTO_EXIT_WIDTH_GAIN_PX > 80
#error "Invalid photo exit opening configuration"
#endif

#endif
