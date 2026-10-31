/* 改编自 SmartCar.zip。Copyright (c) 2025 huihui; MIT, see track_elements.LICENSE. */
#ifndef TRACK_ELEMENTS_CONFIG_H
#define TRACK_ELEMENTS_CONFIG_H

/* 环岛调参表：像素阈值对应当前 188×120 原始图像；改分辨率/视角需重新核对。
 * 建议先记录屏幕 S/D、原始边线和补线，再按卡住阶段每次只改一个参数。
 * “增大/减小”仅说明当前判定逻辑的方向，不代表实车一定更稳定。
 * PX 为像素；FRAMES 为实际处理的连续图像帧；US 为微秒，1000000 us = 1 s。
 * 帧数不能直接当作毫秒：帧率随采集、处理和显示耗时变化。
 * 这里只改注释，下面所有默认数值保持原样。 */
/* 环岛识别/补线总开关：1 开，0 关；调参前先确认已开启。 */
#define TRACK_RING_ENABLE          1
/* 斑马线总开关：1 开，0 关；斑马线候选/已确认时会抑制环岛。 */
#define TRACK_ZEBRA_ENABLE         1
/* 遇环 A 跳变阈值：S=0 漏检可减小，弯道误入 S=1 可增大；使用严格 >。 */
#define TRACK_JUMP_A_PX            30
/* 普通/遇环 V 阈值：S=1 卡住且 V 幅度不足可减小，噪声误入 S=2 可增大。 */
#define TRACK_JUMP_V_PX            20
/* 入环 V 阈值：S=2 后续 V 漏检可减小；仍需独立新事件，持续同一 V 不重复计数。 */
#define TRACK_JUMP_V_ENTER_PX      15
/* 环内/出环 V 阈值：减小更易检出 V，但残留跳变可能拖延 S=3->4 或 S=4->0。 */
#define TRACK_JUMP_V_INSIDE_PX     10
/* 跳变事件及环内出口确认帧数：增大抗抖但更慢，减小响应快但易误判；范围 1~255。 */
#define TRACK_EVENT_FRAMES         2
/* 出环恢复连续帧数：S=4 过早归零可增大；迟迟不归零先查 lane_recovered()，再考虑减小。 */
#define TRACK_EXIT_CLEAR_FRAMES    6
/* 起跑后环岛屏蔽 1 s：起点误判可增大，起跑很快遇环却漏检可减小；不屏蔽斑马线。 */
#define TRACK_STARTUP_US           1000000u
/* S=2、3、4 各阶段最短停留 200 ms：过早切换可增大，真实特征已满足仍等待可减小。 */
#define TRACK_MIN_STAGE_US         200000u
/* 任一非普通阶段超过 6 s 强制复位：先查识别为何卡住，正常慢速确实超时再增大。 */
#define TRACK_STAGE_TIMEOUT_US     6000000u
/* 从遇环起总时长超过 15 s 强制复位：两个超时条件任一满足即复位，不会自动停车。 */
#define TRACK_RING_TIMEOUT_US      15000000u
/* 正常出环/超时后屏蔽 1 s：同一环重复识别可增大，相邻环太近被漏检可减小。 */
#define TRACK_RING_COOLDOWN_US     1000000u
/* 补线锚点最长沿用 150 ms：短暂丢点造成断补线可增大，旧线拖尾/拉偏可减小。 */
#define TRACK_PATCH_HOLD_US        150000u

/* 斑马线参数：若环岛 S 无超时却突然归零，也要排查斑马线误检。 */
/* 每条检测行至少 7 次黑白跳变：误检可增大，漏检可减小；三行中至少两行满足。 */
#define TRACK_ZEBRA_TRANSITIONS    7
/* 斑马线连续 3 帧确认：增大减少短噪声计数，但未确认的候选帧也会抑制环岛。 */
#define TRACK_ZEBRA_CONFIRM_FRAMES 3
/* 连续 3 帧未达标才判离开：同一区域重复计数可增大，邻近两处被合并可减小。 */
#define TRACK_ZEBRA_CLEAR_FRAMES   3
/* 两次计数至少间隔 700 ms，且需先确认离开：重复计数可增大，相邻区域漏计可减小。 */
#define TRACK_ZEBRA_REARM_US       700000u
/* 计数在确认进入斑马线区域时发生，停车后保留显示，重新起跑时清零。 */
/* 0 只检测计数；1 首次确认即请求停车；2 第二次确认请求停车，按实际发车位置选择。 */
#define TRACK_ZEBRA_STOP_COUNT     2

#if TRACK_EVENT_FRAMES < 1 || TRACK_EVENT_FRAMES > 255 || \
    TRACK_EXIT_CLEAR_FRAMES < 1 || TRACK_EXIT_CLEAR_FRAMES > 255 || \
    TRACK_ZEBRA_CONFIRM_FRAMES < 1 || TRACK_ZEBRA_CONFIRM_FRAMES > 255 || \
    TRACK_ZEBRA_CLEAR_FRAMES < 1 || TRACK_ZEBRA_CLEAR_FRAMES > 255 || \
    TRACK_ZEBRA_STOP_COUNT < 0 || TRACK_ZEBRA_STOP_COUNT > 255
#error "Invalid track element confirmation/count configuration"
#endif

#endif
