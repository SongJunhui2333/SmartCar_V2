/* 改编自 SmartCar.zip。Copyright (c) 2025 huihui; MIT, see track_elements.LICENSE. */
#ifndef TRACK_ELEMENTS_H
#define TRACK_ELEMENTS_H

#include <stdint.h>
#include "track_elements_config.h"

typedef enum
{
    TRACK_RING_NORMAL = 0, /* 普通巡线 */
    TRACK_RING_APPROACH = 1, /* 入口预告，继续巡线，等待同侧入环开口 */
    TRACK_RING_ENTER = 2, /* 实拍模式短时打角入环，旧模式持续打角 */
    TRACK_RING_INSIDE = 3, /* 环内正常中线巡线，逐帧等待出口 */
    TRACK_RING_EXIT = 4,  /* 出口确认后短时同方向打角 */
    TRACK_RING_GUIDE = 5  /* 锁定出口支路引导，恢复后才回普通巡线 */
} track_ring_state_t;

typedef enum
{
    TRACK_SIDE_NONE = 0,
    TRACK_SIDE_LEFT = 1,
    TRACK_SIDE_RIGHT = 2
} track_side_t;

typedef struct
{
    track_ring_state_t ring_state;
    track_side_t ring_side;
    uint16_t jump_count; /* 确认的新 A/V 事件数，不是环岛个数 */
    uint8_t entry_source; /* 0 无，1 传统跳变，2 旧几何候选，3 实拍尖角/开口序列 */
    uint8_t entry_geometry_frames;
    uint8_t entry_geometry_side;
    uint8_t entry_geometry_x, entry_geometry_y;
    uint8_t entry_geometry_reason; /* - 通过，N 无内部尖端，S 下方轮廓，C 对侧曲线，W 非白色开口，X 双侧歧义 */
    uint8_t exit_votes;
    uint8_t exit_armed;
    uint8_t exit_opening; /* bit0 分叉，bit1 变宽，bit2 实拍横向宽白带及侧向连通开口 */
    uint8_t exit_path_valid;
    uint8_t exit_block_reason; /* T 行程/时间，A 入口残留，B 斑马，P 路径，O 开口，C 拐点，D 目标跳变，- 通过 */
    uint32_t ring_travel_counts;
    float speed_counts_10ms;
    uint8_t exit_corner_row;
    uint8_t exit_guide_valid;
    uint8_t exit_guide_mid; /* 出口支路目标列，不改原始中线 */
    uint8_t ring_timeouts;
    uint8_t zebra_present;
    uint8_t zebra_blocked; /* 本帧斑马线候选或存在，实际屏蔽环岛；与累计 Z 区分 */
    uint8_t zebra_count;
    uint8_t zebra_transitions;
    uint8_t stop_requested;
    uint8_t turn_count; /* 本轮触发大转角的次数，最多 255；屏幕 K */
    track_side_t last_turn_side; /* 最近一次触发方向，恢复巡线后仍保留 */
    uint8_t last_jump_type; /* 最近确认 A=1/V=2；清环岛状态后仍保留，重启清零 */
    track_side_t last_jump_side; /* 最近确认跳变方向；屏幕顶部 J/D */
} track_elements_status_t;

/* 所有调用均在主循环，不在电机/CSI 中断内处理图像或等待。 */
void TrackElements_Init(void);
const track_elements_status_t *TrackElements_Status(void);
/* 实拍模式出环打角到期，或旧模式引导完成后结束环岛并进入冷却。 */
void TrackElements_FinishTurn(uint32_t now_us);
/* 主循环每次轮询调用，推进短时打角计时及旧模式的环岛总超时。 */
void TrackElements_Tick(uint32_t now_us, uint8_t running);
/* 主循环短临界区获取两轮快照后调用，单位为编码器计数/10 ms。 */
void TrackElements_SetSpeed(float counts_per_10ms);
/* 图像及三条线全部只读，running 对应 speed_target>0；停止后清环岛，重启清本轮状态。 */
void TrackElements_Process(const uint8_t *image, uint16_t rows, uint16_t cols,
                           const uint8_t *left, const uint8_t *mid, const uint8_t *right,
                           uint32_t now_us, uint8_t running);

#endif
