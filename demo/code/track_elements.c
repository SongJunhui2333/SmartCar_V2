/*
 * 改编自 SmartCar.zip/demo/code/imageProcess.c 和 zebra.c。
 * Copyright (c) 2025 huihui. MIT license: see track_elements.LICENSE.
 * 移植保留 A/V 跳变、对侧边线极值拐点和插值补线；
 * 修正坐标越界、事件去抖、左右出环对称处理及状态恢复。
 *
 * 环岛调参入口：track_elements_config.h；这里负责识别、状态切换和补线。
 * 屏幕 S：0 普通巡线 -> 1 遇环 -> 2 入环 -> 3 环内 -> 4 出环 -> 0；
 * 屏幕 D：0 无方向、1 左环、2 右环。串口 elements; 可查询状态及超时次数。
 * 调试时先看卡在哪个阶段，再看原始边线和补线，每次只改一个参数。
 * 阈值单位为原始图像像素（当前 188×120），不是屏幕缩放后的像素；
 * 帧数按实际处理的图像计数，时间单位为微秒（1000000 us = 1 s）。
 *
 * 常见现象与排查位置：
 * 1. 始终 S=0：检查启动屏蔽、冷却、斑马线抑制和单侧 A 跳变；
 *    对应 TRACK_STARTUP_US、TRACK_RING_COOLDOWN_US、TRACK_JUMP_A_PX。
 * 2. 直道/弯道误入 S=1：先核对二值图与扫线，再适当增大 A 阈值或
 *    TRACK_EVENT_FRAMES；双侧同时跳变会被屏蔽，不作为入环依据。
 * 3. 卡在 S=1：检查同侧 V 跳变，调 TRACK_JUMP_V_PX。
 * 4. 卡在 S=2：检查后续独立事件，调 TRACK_JUMP_V_ENTER_PX、
 *    TRACK_EVENT_FRAMES；阶段等待过长再检查 TRACK_MIN_STAGE_US。
 * 5. S=3 不出环：检查对侧拐点 find_extremum()，以及环内跳变阈值
 *    TRACK_JUMP_V_INSIDE_PX；残留跳变会阻止出环确认。
 * 6. S=4 不恢复：检查 lane_recovered() 的边线有效性/平滑性条件，
 *    再看 TRACK_EXIT_CLEAR_FRAMES；不要用缩短超时掩盖边线丢失。
 * 7. 补线时有时无/旧线拖尾：检查锚点与 TRACK_PATCH_HOLD_US。
 * 8. 状态突然回 0 且 ring_timeouts 增加：查阶段/总时长超时参数。
 * 9. 状态、补线均正常但转向不足或振荡：再核对 main.h 的前瞻范围、
 *    舵机 PID 和车速；环岛识别阈值不直接控制舵机转角。
 * 以上为按当前逻辑推导的排查方向，具体阈值需结合实车图像逐项验证。
 */
#include "track_elements.h"
#include <string.h>

typedef struct
{
    uint8_t type; /* 0：无跳变；1：A 跳变；2：V 跳变，方向按左右边线统一 */
    uint8_t side;
    uint16_t x;
    uint16_t y;
} jump_t;

/* 运行状态由主循环更新；候选事件、补线锚点均跨帧保存。 */
static track_elements_status_t status;
static uint8_t was_running;
static uint32_t start_us, ring_start_us, stage_start_us, cooldown_start_us;
static uint8_t cooldown_active;
static uint8_t candidate_key, candidate_frames, stable_key;
static uint8_t exit_frames, exit_clear_frames, enter_events, enter_ready;
static uint8_t zebra_seen_frames, zebra_clear_frames;
static uint32_t zebra_last_us;
static uint16_t patch_x, patch_y;
static uint32_t patch_us;
static uint8_t patch_valid;

static uint8_t increment(uint8_t value)
{
    return value < 255u ? (uint8_t)(value + 1u) : value;
}

/* 只清环岛状态，不清斑马线计数、停车锁存和累计超时次数。 */
static void reset_ring(void)
{
    status.ring_state = TRACK_RING_NORMAL;
    status.ring_side = TRACK_SIDE_NONE;
    candidate_key = candidate_frames = stable_key = 0;
    exit_frames = exit_clear_frames = enter_events = enter_ready = patch_valid = 0;
}

void TrackElements_Init(void)
{
    memset(&status, 0, sizeof(status));
    reset_ring();
    was_running = cooldown_active = 0;
    zebra_seen_frames = zebra_clear_frames = 0;
    start_us = ring_start_us = stage_start_us = cooldown_start_us = 0;
    zebra_last_us = patch_us = 0;
    patch_x = patch_y = 0;
}

const track_elements_status_t *TrackElements_Status(void)
{
    return &status;
}

/* 斑马线跳变：交界两侧各需连续两个同色像素，减少孤立噪点。 */
static uint8_t row_transitions(const uint8_t *row, uint16_t cols)
{
    uint16_t x;
    uint8_t count = 0;
    for (x = 2; x + 1 < cols; ++x)
    {
        if ((row[x - 2] == 0 && row[x - 1] == 0 && row[x] == 255 && row[x + 1] == 255) ||
            (row[x - 2] == 255 && row[x - 1] == 255 && row[x] == 0 && row[x + 1] == 0))
        {
            count = increment(count);
        }
    }
    return count;
}

/* 在图像 5/6 高度及上下各 3 行投票，三行中至少两行达标。
 * 环岛附近误检斑马线时，先检查这些行的二值图，再调斑马线阈值/确认帧数。 */
static uint8_t update_zebra(const uint8_t *image, uint16_t rows, uint16_t cols, uint32_t now_us)
{
    uint16_t center = rows * 5u / 6u;
    uint8_t votes = 0, maximum = 0, count;
    int offset;
    for (offset = -3; offset <= 3; offset += 3)
    {
        count = row_transitions(image + (center + offset) * cols, cols);
        if (count > maximum) maximum = count;
        if (count >= TRACK_ZEBRA_TRANSITIONS) ++votes;
    }
    status.zebra_transitions = maximum;
    if (votes >= 2)
    {
        zebra_clear_frames = 0;
        zebra_seen_frames = increment(zebra_seen_frames);
        if (!status.zebra_present && zebra_seen_frames >= TRACK_ZEBRA_CONFIRM_FRAMES)
        {
            status.zebra_present = 1;
            if (!status.zebra_count || (uint32_t)(now_us - zebra_last_us) >= TRACK_ZEBRA_REARM_US)
            {
                status.zebra_count = increment(status.zebra_count);
                zebra_last_us = now_us;
                if (TRACK_ZEBRA_STOP_COUNT > 0 && status.zebra_count >= TRACK_ZEBRA_STOP_COUNT)
                    status.stop_requested = 1;
            }
        }
    }
    else
    {
        zebra_seen_frames = 0;
        zebra_clear_frames = increment(zebra_clear_frames);
        if (zebra_clear_frames >= TRACK_ZEBRA_CLEAR_FRAMES)
            status.zebra_present = 0;
    }
    return votes >= 2 || status.zebra_present;
}

/* 左右分别保存跳变类型和坐标，避免原实现 pointSide 被另一侧覆盖。
 * 从上往下扫描，返回最后一个有效跳变（即位置更靠下、离车更近的点）。
 * A：归一化后 delta > TRACK_JUMP_A_PX；V：-delta > 当前阶段 V 阈值。
 * 漏检可小幅减小对应阈值，误检可增大；先确认原始边线确实有跳变。 */
static jump_t find_jump(const uint8_t *line, uint16_t rows, uint16_t cols,
                        uint8_t side, int v_threshold)
{
    jump_t jump = {0, 0, 0, 0};
    uint16_t y;
    for (y = rows / 4; y + 1 < rows; ++y)
    {
        // 差值两端都必须有真实边线，缺线默认坐标不能参与 A/V 判定。
        if (line[y] <= 1 || line[y] >= cols - 2 ||
            line[y - 1] <= 1 || line[y - 1] >= cols - 2)
            continue;
        int delta = (int)line[y] - line[y - 1];
        uint8_t type = 0;
        uint16_t point_y;
        if (side == TRACK_SIDE_RIGHT) delta = -delta;
        if (delta > TRACK_JUMP_A_PX) type = 1;
        else if (-delta > v_threshold) type = 2;
        if (!type) continue;
        point_y = type == 1 ? y : y - 1;
        /* 排除上方远处区域和贴边的丢线回退坐标，避免用假锚点补线。
         * 若跳变只出现在上方 1/3 内，会被这里过滤；先核对摄像头视角，
         * 确需改变有效区域时再调 rows / 3，并同时检查扫描起点 rows / 4。 */
        if (point_y <= rows / 3 || line[point_y] <= 1 || line[point_y] >= cols - 2)
            continue;
        jump.type = type;
        jump.side = side;
        jump.x = line[point_y];
        jump.y = point_y;
    }
    return jump;
}

/* 检测对侧边线极值拐点：左侧取局部最大、右侧取局部最小列坐标。
 * 上下各比较 1~5 行，其中第 4、5 行必须严格高于/低于候选点。
 * S=3 找不到出口：看真实拐点是否落在约 rows/8 至 3*rows/4 内，
 * 再检查平台形拐点是否被严格比较排除。误出环则检查噪声极值。
 * 这里的 5、4 和行范围是源码内的几何条件，不在配置头文件中；
 * 调整窗口时须同时核对 y 的起止位置，保证 line[y±d] 不越界。 */
static uint16_t find_extremum(const uint8_t *line, uint16_t rows, uint16_t cols, uint8_t side)
{
    int y, d;
    for (y = (int)rows - 6; y >= 5 && y > (int)rows / 8; --y)
    {
        int good = 1;
        if (y >= (int)rows * 3 / 4 || line[y] <= 1 || line[y] >= cols - 2) continue;
        for (d = 1; d <= 5; ++d)
        {
            int a = (int)line[y] - line[y - d];
            int b = (int)line[y] - line[y + d];
            if (side == TRACK_SIDE_RIGHT) { a = -a; b = -b; }
            if (a < 0 || b < 0 || (d >= 4 && (a == 0 || b == 0)))
            {
                good = 0;
                break;
            }
        }
        if (good) return (uint16_t)y;
    }
    return 0;
}

/* 同一侧、同一类型连续 TRACK_EVENT_FRAMES 帧后只生成一次事件。
 * A -> V 即使中间没有空白帧，也算新事件；同一 V 一直存在不会反复计数。
 * 同类型再次触发前，需先稳定切换到无特征或其他特征。
 * 状态跳得太快/误触发可增加确认帧；短暂真特征被漏掉可适当减小。 */
static uint8_t new_event(jump_t jump)
{
    uint8_t key = jump.type ? (uint8_t)(jump.side * 3u + jump.type) : 0;
    if (key != candidate_key)
    {
        candidate_key = key;
        candidate_frames = 1;
    }
    else candidate_frames = increment(candidate_frames);
    if (candidate_frames >= TRACK_EVENT_FRAMES && key != stable_key)
    {
        stable_key = key;
        if (key)
        {
            if (status.jump_count < 65535u) ++status.jump_count;
            return 1;
        }
    }
    return 0;
}

static void set_state(track_ring_state_t state, uint32_t now_us)
{
    status.ring_state = state;
    stage_start_us = now_us;
    patch_valid = exit_frames = exit_clear_frames = enter_ready = 0;
}

/* 两锚点间做整数直线插值；有符号运算、行列限幅并防止除零。
 * 若补线会穿过对侧边线，该行保留原边线，不生成左右颠倒的赛道。
 * 补线局部断开时先检查两锚点及对侧边线，不能只增大保持时间。 */
static void repair(uint8_t *line, const uint8_t *other, uint16_t rows, uint16_t cols,
                   uint8_t side, uint16_t y0, int x0, uint16_t y1, int x1)
{
    uint16_t y;
    if (y0 >= rows || y1 >= rows || y0 == y1) return;
    if (y0 > y1)
    {
        uint16_t temp_y = y0;
        int temp_x = x0;
        y0 = y1; x0 = x1; y1 = temp_y; x1 = temp_x;
    }
    for (y = y0; y <= y1; ++y)
    {
        int x = x0 + (x1 - x0) * (int)(y - y0) / (int)(y1 - y0);
        if (x < 0) x = 0;
        if (x >= cols) x = cols - 1;
        if ((side == TRACK_SIDE_LEFT && x < other[y]) ||
            (side == TRACK_SIDE_RIGHT && x > other[y]))
            line[y] = (uint8_t)x;
    }
}

/* 出环后近处两侧边线均恢复，才允许回到普通巡线。
 * 检查范围：3/5 图像高度到倒数第 6 行；边线不能贴边，宽度至少 6 像素，
 * 相邻行单侧变化不超过 5 像素。S=4 长时间不退时先看哪条条件未满足。
 * 这里的 6（宽度）、5（平滑阈值）和行范围可按图像核对后调整；
 * 放宽会更早恢复巡线，也可能在边线尚未稳定时提前结束出环。 */
static uint8_t lane_recovered(const uint8_t *left, const uint8_t *right, uint16_t rows, uint16_t cols)
{
    uint16_t y;
    for (y = rows * 3 / 5; y + 5 < rows; ++y)
    {
        if (left[y] <= 1 || right[y] >= cols - 2 || (int)right[y] - left[y] < 6)
            return 0;
        if (y > rows * 3 / 5 &&
            (((int)left[y] - left[y - 1] > 5) || ((int)left[y - 1] - left[y] > 5) ||
             ((int)right[y] - right[y - 1] > 5) || ((int)right[y - 1] - right[y] > 5)))
            return 0;
    }
    return 1;
}

static void update_ring(uint16_t rows, uint16_t cols, uint8_t *left, uint8_t *right, uint32_t now_us)
{
    /* V 阈值分阶段：遇环前/遇环用 V_PX，入环用 V_ENTER_PX，
     * 环内和出环用 V_INSIDE_PX。减小会检出更多跳变，不一定更容易出环。 */
    int v_threshold = status.ring_state >= TRACK_RING_INSIDE ? TRACK_JUMP_V_INSIDE_PX :
                      status.ring_state == TRACK_RING_ENTER ? TRACK_JUMP_V_ENTER_PX : TRACK_JUMP_V_PX;
    jump_t lj = find_jump(left, rows, cols, TRACK_SIDE_LEFT, v_threshold);
    jump_t rj = find_jump(right, rows, cols, TRACK_SIDE_RIGHT, v_threshold);
    jump_t jump = {0, 0, 0, 0};
    uint8_t event, opposite_side;
    uint16_t corner = 0;
    uint8_t *opposite;

    /* 双侧同时跳变更像交叉口，不用于环岛跳变事件。
     * 若真环岛也出现双侧跳变，先看扫线是否异常，不要直接取消此过滤。 */
    if (!!lj.type != !!rj.type) jump = lj.type ? lj : rj;
    event = new_event(jump);
    opposite_side = status.ring_side == TRACK_SIDE_LEFT ? TRACK_SIDE_RIGHT : TRACK_SIDE_LEFT;
    opposite = opposite_side == TRACK_SIDE_LEFT ? left : right;
    if (status.ring_side != TRACK_SIDE_NONE)
        corner = find_extremum(opposite, rows, cols, opposite_side);

    /* 超时会退出环岛并进入冷却，不会自动停车。
     * 正常过环也超时：先查卡住阶段，再按实测耗时核对两个超时值。 */
    if (status.ring_state != TRACK_RING_NORMAL &&
        ((uint32_t)(now_us - stage_start_us) > TRACK_STAGE_TIMEOUT_US ||
         (uint32_t)(now_us - ring_start_us) > TRACK_RING_TIMEOUT_US))
    {
        status.ring_timeouts = increment(status.ring_timeouts);
        reset_ring();
        cooldown_active = 1;
        cooldown_start_us = now_us;
        return;
    }

    switch (status.ring_state)
    {
    case TRACK_RING_NORMAL:
        /* S=0 -> 1：单侧 A 跳变被连续确认，锁定左环/右环方向。 */
        if (event && jump.type == 1)
        {
            status.ring_side = (track_side_t)jump.side;
            ring_start_us = now_us;
            set_state(TRACK_RING_APPROACH, now_us);
        }
        break;
    case TRACK_RING_APPROACH:
        /* S=1 -> 2：同侧 V 跳变确认；卡在这里优先查 TRACK_JUMP_V_PX。 */
        if (event && jump.side == status.ring_side && jump.type == 2)
            set_state(TRACK_RING_ENTER, now_us);
        break;
    case TRACK_RING_ENTER:
        /* S=2 -> 3：后续同侧新事件为 V，或累计两个新事件，再满足最短停留时间。
         * 进入 S=2 的那次 V 不在这里重复计数，持续不变的 V 也不是新事件。 */
        if (event && jump.side == status.ring_side)
        {
            enter_events = increment(enter_events);
            if (jump.type == 2 || enter_events >= 2) enter_ready = 1;
        }
        /* 提前确认的事件保留到最短阶段时间结束，避免短间隔特征被丢掉。 */
        if (enter_ready && (uint32_t)(now_us - stage_start_us) >= TRACK_MIN_STAGE_US)
            set_state(TRACK_RING_INSIDE, now_us);
        break;
    case TRACK_RING_INSIDE:
        /* S=3 -> 4：有效单侧跳变消失且对侧存在拐点，连续确认并满足最短时间。
         * V_INSIDE_PX 太小可能持续检出跳变、延迟出环；太大可能提前判无跳变。
         * jump.type=0 也可能是双侧跳变被过滤，需结合 lj/rj 和边线图判断。 */
        exit_frames = !jump.type && corner ? increment(exit_frames) : 0;
        if (exit_frames >= TRACK_EVENT_FRAMES &&
            (uint32_t)(now_us - stage_start_us) >= TRACK_MIN_STAGE_US)
            set_state(TRACK_RING_EXIT, now_us);
        break;
    case TRACK_RING_EXIT:
        /* S=4 -> 0：两侧跳变及对侧拐点均消失、边线恢复，连续确认后结束。
         * 过早结束可增大 TRACK_EXIT_CLEAR_FRAMES；太晚先查恢复条件再减小。 */
        exit_clear_frames = !lj.type && !rj.type && !corner && lane_recovered(left, right, rows, cols) ?
                            increment(exit_clear_frames) : 0;
        if (exit_clear_frames >= TRACK_EXIT_CLEAR_FRAMES &&
            (uint32_t)(now_us - stage_start_us) >= TRACK_MIN_STAGE_US)
        {
            reset_ring();
            cooldown_active = 1;
            cooldown_start_us = now_us;
        }
        break;
    default:
        reset_ring();
        break;
    }

    /* 入环修环岛同侧，环内修对侧；锚点连到该侧图像底角。
     * 丢特征时最多沿用 TRACK_PATCH_HOLD_US：短则容易断补线，长则旧线拖尾。
     * 补线方向不合理时先查 ring_side 和锚点，保持时间不能修正错误几何。 */
    if (status.ring_state == TRACK_RING_ENTER || status.ring_state == TRACK_RING_INSIDE)
    {
        uint8_t side = status.ring_state == TRACK_RING_ENTER ? (uint8_t)status.ring_side : opposite_side;
        if (jump.type && (status.ring_state == TRACK_RING_INSIDE || jump.side == status.ring_side))
        {
            patch_x = jump.x; patch_y = jump.y; patch_us = now_us; patch_valid = 1;
        }
        if (patch_valid && (uint32_t)(now_us - patch_us) <= TRACK_PATCH_HOLD_US)
            repair(side == TRACK_SIDE_LEFT ? left : right, side == TRACK_SIDE_LEFT ? right : left,
                   rows, cols, side, rows - 1, side == TRACK_SIDE_LEFT ? 0 : cols - 1, patch_y, patch_x);
    }
    else if (status.ring_state == TRACK_RING_EXIT)
    {
        /* 修复原版把列坐标当行下标的问题，左右出环使用对称补线。
         * 拐点短暂丢失只保留旧锚点，不随意画整幅斜线。
         * 出口补线锚点需在 rows/4 下方，另一端指向 rows/4 行的对面图像边缘；
         * 出环补线过陡/过缓时核对这两个端点，调行比例会改变几何形状，
         * 应结合画面验证，不要直接用舵机增益掩盖补线错误。 */
        if (corner > rows / 4)
        {
            patch_x = opposite[corner]; patch_y = corner; patch_us = now_us; patch_valid = 1;
        }
        if (patch_valid && (uint32_t)(now_us - patch_us) <= TRACK_PATCH_HOLD_US)
            repair(opposite, opposite_side == TRACK_SIDE_LEFT ? right : left, rows, cols,
                   opposite_side, patch_y, patch_x, rows / 4,
                   opposite_side == TRACK_SIDE_RIGHT ? 0 : cols - 1);
    }
}

void TrackElements_Process(const uint8_t *image, uint16_t rows, uint16_t cols,
                           uint8_t *left, uint8_t *mid, uint8_t *right,
                           uint32_t now_us, uint8_t running)
{
    uint16_t y;
    uint8_t left_before[255], right_before[255];
    uint8_t zebra = 0;
    if (!image || !left || !mid || !right || rows < 24 || rows > 255 || cols < 24 || cols > 255)
        return;
    if (!running)
    {
        was_running = 0;
        reset_ring();
        return; /* 停车后保留斑马线次数和停车锁存，显式重新起跑时才清除。 */
    }
    if (!was_running)
    {
        TrackElements_Init();
        was_running = 1;
        start_us = now_us;
    }
    memcpy(left_before, left, rows);
    memcpy(right_before, right, rows);
    /* 斑马线检测优先：检测到斑马线（含候选帧）或停车锁存时，清除环岛状态。
     * 若 S 异常归零但超时数未增加，检查斑马线误检及 running 是否变为 0。 */
    if (TRACK_ZEBRA_ENABLE) zebra = update_zebra(image, rows, cols, now_us);
    if (zebra || status.stop_requested)
        reset_ring();
    else if (TRACK_RING_ENABLE && (uint32_t)(now_us - start_us) >= TRACK_STARTUP_US)
    {
        if (cooldown_active && (uint32_t)(now_us - cooldown_start_us) >= TRACK_RING_COOLDOWN_US)
            cooldown_active = 0;
        if (!cooldown_active) update_ring(rows, cols, left, right, now_us);
    }
    /* 双边有效或本行实际被环岛补线修改时才重算均值。
     * 缺线且未补线的行保留扫线估计中线，不能用 (0+cols-1)/2 强制回正。 */
    for (y = 0; y < rows; ++y)
        if ((left[y] > 1 && right[y] < cols - 2) ||
            left[y] != left_before[y] || right[y] != right_before[y])
            mid[y] = (uint8_t)(((uint16_t)left[y] + right[y]) / 2u);
}
