/* 改编自 SmartCar.zip。Copyright (c) 2025 huihui; MIT, see track_elements.LICENSE. */
#ifndef TRACK_ELEMENTS_H
#define TRACK_ELEMENTS_H

#include <stdint.h>
#include "track_elements_config.h"

typedef enum
{
    TRACK_RING_NORMAL = 0, /* 普通巡线，等待单侧 A 跳变 */
    TRACK_RING_APPROACH = 1, /* 遇环，等待同侧 V 跳变 */
    TRACK_RING_ENTER = 2, /* 入环，修同侧边线并等待后续独立事件 */
    TRACK_RING_INSIDE = 3, /* 环内，修对侧边线并寻找出口拐点 */
    TRACK_RING_EXIT = 4 /* 出环，等待两侧边线连续恢复 */
} track_ring_state_t;

typedef enum
{
    TRACK_SIDE_NONE = 0,
    TRACK_SIDE_LEFT = 1,
    TRACK_SIDE_RIGHT = 2
} track_side_t;

typedef struct
{
    track_ring_state_t ring_state; /* 环岛阶段，对应屏幕 S：0~4 */
    track_side_t ring_side; /* 环岛方向，对应屏幕 D：0 无、1 左、2 右 */
    uint16_t jump_count; /* 确认的新跳变事件累计次数，不是环岛个数 */
    uint8_t zebra_present; /* 斑马线已确认，离开连续确认后清除 */
    uint8_t zebra_count; /* 本次运行确认的斑马线区域次数 */
    uint8_t zebra_transitions; /* 本帧三条检测行中的最大黑白跳变次数 */
    uint8_t stop_requested; /* 停车请求锁存，由主循环调用电机停车接口 */
    uint8_t ring_timeouts; /* 环岛超时累计次数，最多 255 次 */
} track_elements_status_t;

/* 所有调用及状态读取均在主循环中进行，不放入电机/CSI 中断。 */
void TrackElements_Init(void);
const track_elements_status_t *TrackElements_Status(void);
/* image 为叠加显示线之前的只读 0/255 二值图，行列范围均为 24~255。
 * 边线来自 auxiliary_process；本模块只修复边线和中线，不改原图。
 * now_us 使用现有 GPT1 微秒计数器，支持无符号差值处理计数回绕。
 * running 对应 speed_target > 0；停止时清环岛，重新起跑时重置本轮识别状态。
 * stop_requested 为锁存请求，调用者需通过现有电机接口执行停车。 */
void TrackElements_Process(const uint8_t *image, uint16_t rows, uint16_t cols,
                           uint8_t *left, uint8_t *mid, uint8_t *right,
                           uint32_t now_us, uint8_t running);

#endif
