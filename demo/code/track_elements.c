/*
 * 改编自 SmartCar.zip/demo/code/imageProcess.c 和 zebra.c。
 * Copyright (c) 2025 huihui. MIT license: see track_elements.LICENSE.
 * 默认按实拍特征确认预告、短时入环打角、环内巡线和短时出环打角。
 * 图像与原始左右边线/中线全部只读，舵机 PWM 仅在 main.c 下发。
 */
#include "track_elements.h"
#include <string.h>

typedef struct
{
    uint8_t type; /* 0 无；1 A；2 V，左右方向已统一 */
    uint8_t side;
    uint16_t y;
    uint8_t x;
} jump_t;

static track_elements_status_t status;
static const track_ring_photo_profile_t ring_profiles[] = TRACK_RING_PHOTO_PROFILE_TABLE;
_Static_assert(TRACK_RING_COUNT <= sizeof(ring_profiles) / sizeof(ring_profiles[0]),
               "TRACK_RING_COUNT exceeds configured ring profiles");

const track_ring_photo_profile_t *TrackElements_RingProfile(void)
{
    return &ring_profiles[status.ring_profile_index];
}
static uint8_t was_running, cooldown_active, ring_armed, ring_clear_frames;
static uint32_t start_us, cooldown_start_us, ring_started_us, stage_started_us;
static uint8_t entry_clear_frames, exit_frames, recover_frames;
static uint8_t reference_width[255];
static jump_t entry_jump, approach_jump, candidate_jump, geometry_candidate;
static uint32_t approach_started_us;
static float motion_speed = TRACK_RING_REFERENCE_SPEED;
static uint32_t motion_half_speed = TRACK_RING_REFERENCE_SPEED * 2u;
/* 半计数速度 × 微秒；用整数累积，避免长时间浮点累加和门限舍入。 */
static uint64_t ring_motion_units, stage_motion_units;
static uint32_t motion_last_us;
// 两轮实际累计计数之和；每次进入 PREVIEW 或 INSIDE 时单独记录起点。
static int64_t encoder_total_counts, photo_stage_start_counts;
static uint8_t motion_tick_ready;
static uint8_t candidate_key, candidate_frames, stable_key;
static uint8_t zebra_seen_frames, zebra_clear_frames;
static uint8_t ring_stop_pending; // 达到斑马线次数后，本次入环完成时停车
static uint32_t zebra_last_us;
static uint8_t photo_preview_frames, photo_entry_frames;
static jump_t photo_preview, photo_entry;

static uint8_t increment(uint8_t value)
{
    return value < 255u ? (uint8_t)(value + 1u) : value;
}

/* 保留本轮斑马线和打角计数；不在这里重新武装 V。 */
static void reset_ring(void)
{
    status.ring_state = TRACK_RING_NORMAL;
    status.ring_side = TRACK_SIDE_NONE;
    ring_stop_pending = 0;
    candidate_key = candidate_frames = stable_key = ring_clear_frames = 0;
    entry_clear_frames = exit_frames = recover_frames = 0;
    status.exit_votes = status.exit_armed = status.exit_corner_row = status.exit_guide_valid = 0;
    status.entry_source = status.entry_geometry_frames = status.entry_geometry_side = 0;
    status.entry_geometry_x = status.entry_geometry_y = 0;
    status.entry_geometry_reason = 'N';
    memset(&geometry_candidate, 0, sizeof(geometry_candidate));
    status.exit_opening = status.exit_path_valid = 0;
    status.exit_block_reason = '-';
    status.ring_travel_counts = 0;
    ring_motion_units = stage_motion_units = 0;
    photo_stage_start_counts = encoder_total_counts;
    memset(&entry_jump, 0, sizeof(entry_jump));
    memset(&approach_jump, 0, sizeof(approach_jump));
    memset(&candidate_jump, 0, sizeof(candidate_jump));
    photo_preview_frames = photo_entry_frames = 0;
    memset(&photo_preview, 0, sizeof(photo_preview));
    memset(&photo_entry, 0, sizeof(photo_entry));
}

void TrackElements_Init(void)
{
    memset(&status, 0, sizeof(status));
    memset(reference_width, 0, sizeof(reference_width));
    motion_speed = TRACK_RING_REFERENCE_SPEED;
    motion_half_speed = TRACK_RING_REFERENCE_SPEED * 2u;
    status.speed_counts_10ms = motion_speed;
    motion_tick_ready = 0;
    reset_ring();
    was_running = cooldown_active = 0;
    ring_armed = 1;
    zebra_seen_frames = zebra_clear_frames = 0;
    start_us = cooldown_start_us = zebra_last_us = ring_started_us = stage_started_us = 0;
}

const track_elements_status_t *TrackElements_Status(void)
{
    return &status;
}

/* 出环短时打角或旧模式出口引导完成后进入冷却。 */
void TrackElements_FinishTurn(uint32_t now_us)
{
    if (status.ring_state == TRACK_RING_NORMAL) return;
    // 只有完整出环才消耗一组参数；预告超时、误入环取消、停车均不推进。
    if (TRACK_RING_PHOTO_ENABLE && status.entry_source == 3 &&
        status.ring_state == TRACK_RING_EXIT && !status.stop_requested)
    {
        status.ring_profile_index = (uint8_t)((status.ring_profile_index + 1u) % TRACK_RING_COUNT);
    }
    reset_ring();
    ring_armed = 0;
    cooldown_active = 1;
    cooldown_start_us = now_us;
}

void TrackElements_SetSpeed(float counts_per_10ms)
{
    motion_speed = counts_per_10ms >= 0.0f && counts_per_10ms <= 32767.0f ? counts_per_10ms : 0.0f;
    motion_half_speed = (uint32_t)(motion_speed * 2.0f + 0.5f);
    status.speed_counts_10ms = motion_speed;
}

void TrackElements_SetEncoderTotal(int64_t sum_counts)
{
    encoder_total_counts = sum_counts;
}

static void advance_track_clock(uint32_t now_us, uint8_t running)
{
    uint32_t dt_us = motion_tick_ready ? (uint32_t)(now_us - motion_last_us) : 0;
    motion_last_us = now_us;
    motion_tick_ready = 1;
    const track_ring_photo_profile_t *profile = TrackElements_RingProfile();
    uint32_t approach_timeout_ms = TRACK_RING_PHOTO_ENABLE && status.entry_source == 3 ?
        profile->approach_timeout_ms : TRACK_RING_APPROACH_TIMEOUT_MS;
    if (!running)
    {
        was_running = 0;
        status.zebra_blocked = 0;
        reset_ring();
    }
    else if (status.ring_state == TRACK_RING_APPROACH &&
             (uint32_t)(now_us - approach_started_us) >= approach_timeout_ms * 1000u)
    {
        reset_ring();
        ring_armed = 0; // 持续 A 不重复候选，先恢复无特征才能再次确认。
    }
    else if (status.ring_state >= TRACK_RING_ENTER &&
             !(TRACK_RING_PHOTO_ENABLE && status.entry_source == 3) &&
             (uint32_t)(now_us - ring_started_us) >= TRACK_RING_TIMEOUT_MS * 1000u)
    {
        status.ring_timeouts = increment(status.ring_timeouts);
        status.stop_requested = 1;
        reset_ring();
    }
    else if (status.ring_state >= TRACK_RING_ENTER)
    {
        ring_motion_units += (uint64_t)motion_half_speed * dt_us;
        status.ring_travel_counts = (uint32_t)(ring_motion_units / 20000u);
        if (TRACK_RING_PHOTO_ENABLE && status.entry_source == 3)
        {
            uint32_t elapsed_us = (uint32_t)(now_us - stage_started_us);
            if (status.ring_state == TRACK_RING_ENTER &&
                elapsed_us >= profile->entry_turn_ms * 1000u)
            {
                status.ring_state = TRACK_RING_INSIDE;
                stage_started_us = now_us;
                photo_stage_start_counts = encoder_total_counts;
                entry_clear_frames = exit_frames = 0;
                if (ring_stop_pending)
                {
                    // ENTER 固定打角已经完成，此时才触发反向停车。
                    status.zebra_stop_requested = status.stop_requested = 1;
                    ring_stop_pending = 0;
                }
            }
            else if (status.ring_state == TRACK_RING_EXIT &&
                     elapsed_us >= profile->exit_turn_ms * 1000u)
            {
                TrackElements_FinishTurn(now_us);
            }
        }
    }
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

/* 实拍条纹位于第 74~90 行；在下方区域逐行搜索连续条纹带。
 * 条纹会让本行扫线落入白色间隙，窗口中心使用最下方近车道路中线。 */
static uint8_t update_zebra(const uint8_t *image, const uint8_t *mid, uint16_t rows, uint16_t cols, uint32_t now_us)
{
    uint16_t first_row = rows * TRACK_ZEBRA_SCAN_TOP_PERCENT / 100u;
    uint16_t last_row = rows * TRACK_ZEBRA_SCAN_BOTTOM_PERCENT / 100u;
    uint8_t stripe_rows = 0, candidate = 0, maximum = 0, count;
    int middle = mid[rows - 1] < cols ? mid[rows - 1] : cols / 2;
    for (uint16_t y = first_row; y <= last_row; ++y)
    {
        int lane_width = reference_width[y] ? reference_width[y] : cols / 2;
        int half = lane_width * TRACK_ZEBRA_ROI_PERCENT / 200;
        int begin = middle - half, end = middle + half;
        if (begin < 0) begin = 0;
        if (end >= cols) end = cols - 1;
        count = row_transitions(image + y * cols + begin, (uint16_t)(end - begin + 1));
        if (count > maximum) maximum = count;
        stripe_rows = count >= TRACK_ZEBRA_TRANSITIONS ? increment(stripe_rows) : 0;
        if (stripe_rows >= TRACK_ZEBRA_MIN_ROWS) candidate = 1;
    }
    status.zebra_transitions = maximum;
    if (candidate)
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
                if (TRACK_ZEBRA_STOP_COUNT > 0 && status.zebra_count >= TRACK_ZEBRA_STOP_COUNT &&
                    !(TRACK_RING_PHOTO_ENABLE && TRACK_ZEBRA_STOP_AFTER_RING))
                    status.zebra_stop_requested = status.stop_requested = 1;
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
    return candidate || status.zebra_present;
}

/* 左右分别保存跳变类型和坐标，避免原实现 pointSide 被另一侧覆盖。
 * 从上往下扫描，返回最后一个有效跳变（即位置更靠下、离车更近的点）。
 * A：归一化后 delta > TRACK_JUMP_A_PX；V：-delta > TRACK_JUMP_V_PX。
 * 漏检可小幅减小对应阈值，误检可增大；先确认原始边线确实有跳变。 */
static jump_t find_jump(const uint8_t *line, uint16_t rows, uint16_t cols,
                        uint8_t side, int v_threshold, uint16_t v_min_row)
{
    jump_t jump = {0};
    uint16_t y;
    uint16_t top_row = rows * TRACK_JUMP_SCAN_TOP_PERCENT / 100u;
    for (y = top_row ? top_row : 1u; y + 1 < rows; ++y)
    {
        // 差值两端都必须有真实边线，缺线默认坐标不能参与 A/V 判定。
        if (line[y] <= 1 || line[y] >= cols - 2 ||
            line[y - 1] <= 1 || line[y - 1] >= cols - 2)
            continue;
        int delta = (int)line[y] - line[y - 1];
        uint8_t type = 0;
        uint16_t point_y;
        if (side == TRACK_SIDE_RIGHT) delta = -delta;
        if (TRACK_RING_REQUIRE_AV && delta > TRACK_JUMP_A_PX) type = 1;
        else if (-delta > v_threshold) type = 2;
        if (!type) continue;
        point_y = type == 1 ? y : y - 1;
        // V 纵向门限来自配置；直接 V 模式下 A 不生成结果，也不会覆盖先找到的 V。
        if (type == 2 && point_y < v_min_row) continue;
        if (point_y < top_row || line[point_y] <= 1 || line[point_y] >= cols - 2)
            continue;
        jump.type = type;
        jump.side = side;
        jump.y = point_y;
        jump.x = line[point_y];
    }
    return jump;
}

/* 同一侧、同一类型且位置连续的跳变持续 TRACK_EVENT_FRAMES 帧后才生成事件。
 * A -> V 即使中间没有空白帧，也算新事件；同一 V 一直存在不会反复计数。
 * 同类型再次触发前，需先稳定切换到无特征或其他特征。
 * 状态跳得太快/误触发可增加确认帧；短暂真特征被漏掉可适当减小。 */
static uint16_t scaled_tolerance(uint16_t pixels, uint16_t size, uint16_t reference)
{
    uint16_t tolerance = pixels * size / reference;
    return tolerance ? tolerance : 1u;
}

static uint8_t new_event(jump_t jump, uint16_t rows, uint16_t cols)
{
    uint8_t key = jump.type ? (uint8_t)(jump.side * 3u + jump.type) : 0;
    int dx = (int)jump.x - candidate_jump.x, dy = (int)jump.y - candidate_jump.y;
    int tx = scaled_tolerance(TRACK_JUMP_TRACK_X_PX, cols, 188u);
    int ty = scaled_tolerance(TRACK_JUMP_TRACK_Y_PX, rows, 120u);
    // 不能把连续两帧中位置完全不同、仅类型/侧别相同的折点累计为同一事件。
    if (key != candidate_key || (key && (dx > tx || dx < -tx || dy > ty || dy < -ty)))
    {
        candidate_key = key;
        candidate_frames = 1;
    }
    else candidate_frames = increment(candidate_frames);
    candidate_jump = jump;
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

/* 环岛入口A识别：左侧内收尖端上方缺边，但图像确为向左的白色开口。
 * 与普通弯道贴边消失区分：尖端须在画面内部，下方有平滑内收轮廓，
 * 对侧长窗口须接近直线。缺失坐标仍不作为普通 A/V 跳变参与判定。 */
static uint8_t edge_visible(uint8_t x, uint16_t cols)
{
    return x > 1 && x < cols - 2;
}

static jump_t geometry_tip_side(const uint8_t *image, const uint8_t *inner, const uint8_t *outer,
                               uint16_t rows, uint16_t cols, uint8_t side, uint8_t *reason)
{
    jump_t tip = {0};
    int y, d;
    int top = rows * TRACK_JUMP_SCAN_TOP_PERCENT / 100u;
    int shoulder = scaled_tolerance(TRACK_RING_GEOM_SHOULDER_ROWS, rows, 120u);
    int open_rows = scaled_tolerance(TRACK_RING_GEOM_OPEN_ROWS, rows, 120u);
    int span = scaled_tolerance(TRACK_RING_GEOM_OUTER_SPAN, rows, 120u);
    int margin = scaled_tolerance(TRACK_RING_GEOM_MIN_TIP_PX, cols, 188u);
    int rise = scaled_tolerance(TRACK_RING_GEOM_MIN_RISE_PX, cols, 188u);
    int step = scaled_tolerance(4u, cols, 188u);
    int error = scaled_tolerance(TRACK_RING_GEOM_OUTER_ERROR_PX, cols, 188u);
    *reason = 'N';
    for (y = rows - 2 - shoulder; y >= top + open_rows; --y)
    {
        int x = inner[y], inward = side == TRACK_SIDE_LEFT ? x : cols - 1 - x;
        int missing = 0, valid = 1, previous = inward, lowest = inward;
        int lo, hi, extent, count = 0, whites = 0, pixels = 0;
        if (!edge_visible((uint8_t)x, cols) || inward < margin) continue;
        for (d = 1; d <= open_rows; ++d)
            if (side == TRACK_SIDE_LEFT ? inner[y - d] <= 1 : inner[y - d] >= cols - 2) ++missing;
        if (missing * 100 < open_rows * 80) continue;
        *reason = 'S';
        for (d = 1; d <= shoulder; ++d)
        {
            int v = side == TRACK_SIDE_LEFT ? inner[y + d] : cols - 1 - inner[y + d];
            if (!edge_visible(inner[y + d], cols) || v > previous + 1 || previous - v > step) valid = 0;
            previous = lowest = v;
        }
        if (!valid || inward - lowest < rise) continue;
        // 边界必须确实落在二值图中的三黑边缘，不采用人工补出的坐标。
        for (d = 0; d < 3; ++d)
            if (image[y * cols + (side == TRACK_SIDE_LEFT ? x - d : x + d)] != 0) valid = 0;
        for (d = 1; d <= 2; ++d)
            if (image[y * cols + (side == TRACK_SIDE_LEFT ? x + d : x - d)] != 255) valid = 0;
        if (!valid) continue;
        *reason = 'C';
        lo = y - span; if (lo < top) lo = top;
        hi = y + span; if (hi > rows - 2) hi = rows - 2;
        extent = hi - lo;
        if (extent < span || !edge_visible(outer[lo], cols) || !edge_visible(outer[hi], cols)) continue;
        for (d = lo; d <= hi; ++d)
        {
            int residual;
            if (!edge_visible(outer[d], cols)) continue;
            ++count;
            residual = ((int)outer[d] - outer[lo]) * extent -
                       ((int)outer[hi] - outer[lo]) * (d - lo);
            if (residual > error * extent || residual < -error * extent) valid = 0;
        }
        if (!valid || count * 100 < (extent + 1) * 90) continue;
        *reason = 'W';
        for (d = 1; d <= open_rows; ++d)
        {
            int q, begin = side == TRACK_SIDE_LEFT ? 1 : x + 3;
            int end = side == TRACK_SIDE_LEFT ? x - 3 : cols - 2;
            for (q = begin; q <= end; ++q)
            {
                ++pixels;
                if (image[(y - d) * cols + q] == 255) ++whites;
            }
        }
        if (!pixels || whites * 100 < pixels * TRACK_RING_GEOM_WHITE_PERCENT) continue;
        tip.type = 1; tip.side = side; tip.x = (uint8_t)x; tip.y = (uint16_t)y;
        *reason = '-';
        return tip;
    }
    return tip;
}

static jump_t find_entry_geometry(const uint8_t *image, const uint8_t *left, const uint8_t *right,
                                  uint16_t rows, uint16_t cols, uint8_t *reason)
{
    uint8_t lr = 'N', rr = 'N';
    jump_t l = geometry_tip_side(image, left, right, rows, cols, TRACK_SIDE_LEFT, &lr);
    jump_t r = geometry_tip_side(image, right, left, rows, cols, TRACK_SIDE_RIGHT, &rr);
    jump_t none = {0};
    if (l.type && r.type) { *reason = 'X'; return none; }
    if (l.type || r.type) { *reason = '-'; return l.type ? l : r; }
    *reason = lr != 'N' ? lr : rr;
    return none;
}

static void begin_ring(jump_t entry, uint32_t now_us, uint8_t source)
{
    status.ring_state = TRACK_RING_ENTER;
    // 只在斑马线之后新进入的环岛生效，已在环内时识别斑马线需等待下一次入环。
    ring_stop_pending = TRACK_RING_PHOTO_ENABLE && TRACK_ZEBRA_STOP_AFTER_RING && source == 3 &&
        TRACK_ZEBRA_STOP_COUNT > 0 && status.zebra_count >= TRACK_ZEBRA_STOP_COUNT;
    status.ring_side = (track_side_t)entry.side;
    status.last_turn_side = (track_side_t)entry.side;
    status.turn_count = increment(status.turn_count);
    status.entry_source = source;
    ring_armed = 0;
    ring_clear_frames = 0;
    ring_started_us = stage_started_us = now_us;
    ring_motion_units = stage_motion_units = 0;
    entry_jump = entry;
}

static void begin_photo_exit(uint32_t now_us)
{
    status.ring_state = TRACK_RING_EXIT;
    stage_started_us = now_us;
}

static void check_photo_turn_fallback(uint32_t now_us)
{
    if (!TRACK_RING_PHOTO_ENABLE || status.entry_source != 3 || status.zebra_blocked || status.stop_requested)
        return;

    const track_ring_photo_profile_t *profile = TrackElements_RingProfile();
    // 实际两轮净前进行程的平均值。反转会扣减计数，静止不会触发兜底。
    int64_t traveled_sum = encoder_total_counts - photo_stage_start_counts;
    if (status.ring_state == TRACK_RING_APPROACH && profile->entry_fallback_counts != 0u &&
        traveled_sum >= (int64_t)profile->entry_fallback_counts * 2)
        begin_ring(approach_jump, now_us, 3);
    else if (status.ring_state == TRACK_RING_INSIDE && profile->exit_fallback_counts != 0u &&
             traveled_sum >= (int64_t)profile->exit_fallback_counts * 2)
        begin_photo_exit(now_us);
}

/* 无图像时也从主循环推进计时。 */
void TrackElements_Tick(uint32_t now_us, uint8_t running)
{
    advance_track_clock(now_us, running);
    if (running) check_photo_turn_fallback(now_us);
}

static void observe_entry_geometry(const uint8_t *image, const uint8_t *left, const uint8_t *right,
                                   uint16_t rows, uint16_t cols, uint32_t now_us)
{
    jump_t tip = {0};
    int dx, dy, tx = scaled_tolerance(TRACK_JUMP_TRACK_X_PX, cols, 188u);
    int ty = scaled_tolerance(TRACK_JUMP_TRACK_Y_PX, rows, 120u);
    if (TRACK_RING_GEOM_ENABLE)
        tip = find_entry_geometry(image, left, right, rows, cols, &status.entry_geometry_reason);
    if (!tip.type)
    {
        status.entry_geometry_frames = status.entry_geometry_side = 0;
        memset(&geometry_candidate, 0, sizeof(geometry_candidate));
        return; // 已确认的几何候选保留至 V 到来或超时，不因尖端移出画面立即取消。
    }
    dx = (int)tip.x - geometry_candidate.x; dy = (int)tip.y - geometry_candidate.y;
    if (tip.side != geometry_candidate.side || dx > tx || dx < -tx || dy > ty || dy < -ty)
        status.entry_geometry_frames = 1;
    else if (status.entry_geometry_frames < TRACK_RING_GEOM_CONFIRM_FRAMES)
        ++status.entry_geometry_frames;
    geometry_candidate = tip;
    status.entry_geometry_side = tip.side;
    status.entry_geometry_x = tip.x; status.entry_geometry_y = (uint8_t)tip.y;
    if (status.entry_geometry_frames < TRACK_RING_GEOM_CONFIRM_FRAMES) return;
    if (status.ring_state == TRACK_RING_NORMAL)
    {
        status.ring_state = TRACK_RING_APPROACH;
        status.ring_side = (track_side_t)tip.side;
        status.entry_source = 2;
        approach_jump = tip; approach_started_us = now_us;
    }
    else if (status.entry_source == 2)
    {
        dx = (int)tip.x - approach_jump.x; dy = (int)tip.y - approach_jump.y;
        tx = scaled_tolerance(TRACK_RING_AV_MAX_X_PX, cols, 188u);
        ty = scaled_tolerance(TRACK_RING_AV_MAX_Y_PX, rows, 120u);
        if (tip.side == approach_jump.side && dx <= tx && dx >= -tx && dy <= ty && dy >= -ty)
            approach_jump = tip; // 同位置尖端可移动，但不延长等待 V 的超时。
    }
}

/* 出口对侧真实边界的局部拐点；窗口内任一点丢线都不算拐点。 */
static uint16_t exit_corner(const uint8_t *line, uint16_t rows, uint16_t cols, uint8_t side)
{
    int y, d;
    for (y = rows * 3 / 4 - 1; y >= (int)rows / 3 + 5; --y)
    {
        int good = 1;
        if (y + 5 >= rows) continue;
        for (d = -5; d <= 5; ++d)
            if (line[y + d] <= 1 || line[y + d] >= cols - 2) good = 0;
        for (d = 1; good && d <= 5; ++d)
        {
            int a = (int)line[y] - line[y - d], b = (int)line[y] - line[y + d];
            if (side == TRACK_SIDE_RIGHT) { a = -a; b = -b; }
            if (a < 0 || b < 0 || (d == 5 && (a < 3 || b < 3))) good = 0;
        }
        if (good) return (uint16_t)y;
    }
    return 0;
}

/* 从车前近处向上追踪相邻行相连的白段。分岔时按锁定环向选择同一支，
 * 不把两条路平均；宽白区沿目标侧边界和入环前的逐行宽度估算目标。
 * 此选择规则为本次试验假设，左环选左支、右环选右支，可在配置中镜像。 */
static uint8_t exit_path(const uint8_t *image, const uint8_t *mid, uint16_t rows, uint16_t cols,
                         uint8_t side, uint8_t *target, uint8_t *opening, uint8_t *recovered)
{
    int y, prev_l = 0, prev_r = cols - 1, total = 0, samples = 0;
    int split_rows = 0, wide_rows = 0, good_rows = 0, previous_center = -1;
    int gap = cols / 16, min_width = cols / 16;
    int missing_rows = 0, consecutive_missing = 0, have_path = 0;
    int forward_center = mid[rows - 2], junction_l = 0, junction_r = cols - 1;
    uint8_t prefer_left = side == TRACK_SIDE_LEFT;
    if (!TRACK_RING_EXIT_TOWARD_RING) prefer_left = !prefer_left;
    if (gap < 3) gap = 3;
    if (min_width < 3) min_width = 3;
    *opening = *recovered = 0;
    for (y = rows - 2; y >= (int)rows / 2; --y)
    {
        const uint8_t *row = image + y * cols;
        int x = 0, chosen_l = -1, chosen_r = -1, visible_choices = 0, best_distance = cols + 1;
        while (x < cols)
        {
            int l, r, distance;
            while (x < cols && row[x] != 255) ++x;
            l = x;
            while (x < cols && row[x] == 255) ++x;
            r = x - 1;
            if (r - l + 1 < min_width) continue;
            if (have_path && r + gap >= junction_l && l - gap <= junction_r) ++visible_choices;
            if (r + gap < prev_l || l - gap > prev_r) continue;
            distance = (l + r) / 2 - (have_path ? forward_center : mid[y]);
            if (distance < 0) distance = -distance;
            if (chosen_l < 0 ||
                (!have_path || TRACK_RING_EXIT_SELECT_FORWARD ? distance < best_distance :
                 (prefer_left ? l < chosen_l : r > chosen_r)))
            {
                chosen_l = l; chosen_r = r; best_distance = distance;
            }
        }
        if (chosen_l < 0)
        {
            ++consecutive_missing; ++missing_rows;
            if (!have_path || consecutive_missing > TRACK_RING_EXIT_MAX_GAP_ROWS ||
                missing_rows > TRACK_RING_EXIT_MAX_MISSING_ROWS) return 0;
            continue; // 保留最后一行真实白段，只跨短缺口，不扩大横向搜索区。
        }
        consecutive_missing = 0;
        if (!have_path) { junction_l = chosen_l; junction_r = chosen_r; }
        else
        {
            if (chosen_l < junction_l) junction_l = chosen_l;
            if (chosen_r > junction_r) junction_r = chosen_r;
        }
        have_path = 1;
        prev_l = chosen_l; prev_r = chosen_r;
        if (y > rows * 5 / 6 &&
            (chosen_r - chosen_l + 1) * 4 <= (reference_width[y] ? reference_width[y] : cols / 2) * 5)
            forward_center = (chosen_l + chosen_r) / 2;
        if (y <= rows * 3 / 4)
        {
            int width = chosen_r - chosen_l + 1;
            int ref = reference_width[y] ? reference_width[y] : cols / 2;
            int center = (chosen_l + chosen_r) / 2;
            int continuous = previous_center < 0 ||
                             (center - previous_center <= gap && previous_center - center <= gap);
            // 分叉存在性与已选支路连通性分开：选定一支后，另一支仍是出口几何证据。
            if (visible_choices > 1) ++split_rows;
            if (width * 4 > ref * 5)
            {
                if (chosen_l > 0 && chosen_r + 1 < cols) ++wide_rows;
                center = TRACK_RING_EXIT_SELECT_FORWARD ? forward_center :
                         (prefer_left ? chosen_l + ref / 2 : chosen_r - ref / 2);
            }
            if (center < chosen_l) center = chosen_l;
            if (center > chosen_r) center = chosen_r;
            if (chosen_l > 0 && chosen_r + 1 < cols && visible_choices == 1 && continuous &&
                width * 5 >= ref * 3 && width * 5 <= ref * 7 &&
                (int)mid[y] - center <= gap && center - (int)mid[y] <= gap)
                ++good_rows;
            previous_center = center;
            total += center; ++samples;
        }
    }
    if (!samples || samples * 100 < (rows * 3 / 4 - rows / 2 + 1) * TRACK_RING_EXIT_MIN_COVER_PERCENT) return 0;
    *target = (uint8_t)(total / samples);
    *opening = (split_rows >= 3 ? 1u : 0u) | (wide_rows >= 3 ? 2u : 0u);
    *recovered = good_rows == samples && !*opening && missing_rows == 0;
    return 1;
}

/* Normalize either side to a left-facing image without copying pixels. */
static uint8_t photo_pixel(const uint8_t *image, int y, int x, int cols, uint8_t side)
{
    return image[y * cols + (side == TRACK_SIDE_LEFT ? x : cols - 1 - x)];
}

/* Confirm the photographed lower tip using its contour and surrounding opening. */
static jump_t photo_preview_side(const uint8_t *image, const uint8_t *inner, const uint8_t *outer,
                                 uint16_t rows, uint16_t cols, uint8_t side)
{
    uint8_t reason;
    return geometry_tip_side(image, inner, outer, rows, cols, side, &reason);
}

/* Side-connected lobe followed by a white opening and a smooth opposite edge. */
static jump_t photo_entry_side(const uint8_t *image, const uint8_t *inner, const uint8_t *outer,
                               uint16_t rows, uint16_t cols, uint8_t side)
{
    jump_t result = {0};
    int top = -1, bottom = 0, peak = 0, peak_y = 0, last_width = 0;
    for (int y = rows / 5; y < rows * 3 / 5; ++y)
    {
        int width = 0;
        while (width < cols && photo_pixel(image, y, width, cols, side) == 0) ++width;
        if (width >= cols / 8 && width <= cols * 3 / 5)
        {
            if (top < 0) top = y;
            bottom = y;
            last_width = width;
            if (width > peak) { peak = width; peak_y = y; }
        }
        else if (top >= 0)
        {
            if (bottom - top + 1 >= rows / 15) break;
            top = -1;
            peak = 0;
        }
    }
    if (top < rows / 5 + 3 || bottom - top + 1 < rows / 15 ||
        bottom - top + 1 > rows / 3 || peak - last_width < cols / 40) return result;
    int whites = 0, samples = 0, missing = 0, edge_rows = 0;
    for (int y = top - 3; y < top; ++y)
        for (int x = 2; x < peak; ++x)
        { whites += photo_pixel(image, y, x, cols, side) == 255; ++samples; }
    /* The first rounded lobe row can precede its contact with the side. */
    if (!samples || whites * 100 < samples * 70) return result;
    whites = samples = 0;
    for (int y = bottom + 3; y < rows - 1; ++y)
    {
        missing += !edge_visible(inner[y], cols);
        ++edge_rows;
        for (int x = 2; x < cols / 16; ++x)
        { whites += photo_pixel(image, y, x, cols, side) == 255; ++samples; }
    }
    if (edge_rows < rows / 4 || missing * 100 < edge_rows * 80 ||
        !samples || whites * 100 < samples * 90) return result;
    int lo = rows * 3 / 5, hi = rows - rows / 12 - 1, visible = 0;
    if (!edge_visible(outer[lo], cols) || !edge_visible(outer[hi], cols)) return result;
    for (int y = lo; y <= hi; ++y)
    {
        if (!edge_visible(outer[y], cols)) continue;
        ++visible;
        int residual = ((int)outer[y] - outer[lo]) * (hi - lo) -
                       ((int)outer[hi] - outer[lo]) * (y - lo);
        int tolerance = scaled_tolerance(4, cols, 188u) * (hi - lo);
        if (residual > tolerance || residual < -tolerance) return result;
    }
    if (visible * 100 < (hi - lo + 1) * 90) return result;
    result.type = 2;
    result.side = side;
    result.y = (uint16_t)peak_y;
    result.x = (uint8_t)(side == TRACK_SIDE_LEFT ? peak - 1 : cols - peak);
    return result;
}

static uint8_t photo_track(jump_t current, jump_t *previous, uint8_t votes,
                           uint16_t rows, uint16_t cols)
{
    if (!current.type) { memset(previous, 0, sizeof(*previous)); return 0; }
    int dx = (int)current.x - previous->x, dy = (int)current.y - previous->y;
    int tx = scaled_tolerance(TRACK_JUMP_TRACK_X_PX, cols, 188u);
    int ty = scaled_tolerance(TRACK_JUMP_TRACK_Y_PX, rows, 120u);
    votes = current.side == previous->side && dx <= tx && dx >= -tx && dy <= ty && dy >= -ty ?
            increment(votes) : 1;
    *previous = current;
    return votes;
}

/* Continuous white width measured from the ring side toward the opposite side. */
static uint16_t photo_open_width(const uint8_t *image, int row, uint16_t cols, uint8_t side)
{
    int x = 2;
    while (x < cols - 2 && photo_pixel(image, row, x, cols, side) == 255) ++x;
    return (uint16_t)(x - 2);
}

/* A wide transverse white band leads into a narrower, side-open near road.
 * Measure this region directly so a local boundary apex can move out of view. */
static uint8_t photo_exit(const uint8_t *image, uint16_t rows, uint16_t cols, uint8_t side)
{
    const track_ring_photo_profile_t *profile = TrackElements_RingProfile();
    int run = 0, run_width = 0, best_run = 0, band_width = 0, band_bottom = 0;
    int required_rows = scaled_tolerance(profile->exit_open_rows, rows, 120u);
    for (int y = rows / 3; y <= rows * 2 / 3; ++y)
    {
        int width = photo_open_width(image, y, cols, side);
        if (width * 100 >= cols * (int)profile->exit_white_percent)
        {
            ++run;
            run_width += width;
            if (run > best_run)
            {
                best_run = run;
                band_width = run_width / run;
                band_bottom = y;
            }
        }
        else
        {
            run = 0;
            run_width = 0;
        }
    }
    if (best_run < required_rows) return 0;

    int total_width = 0, bounded_rows = 0;
    int lower_top = rows * 3 / 4, lower_bottom = rows * 5 / 6;
    for (int y = lower_top; y <= lower_bottom; ++y)
    {
        int width = photo_open_width(image, y, cols, side);
        if (width >= cols / 4 && width < cols - 4)
        {
            total_width += width;
            ++bounded_rows;
        }
    }
    if (bounded_rows * 100 < (lower_bottom - lower_top + 1) * 80) return 0;
    int required_gain = scaled_tolerance(profile->exit_width_gain_px, cols, 188u);
    if (band_width - total_width / bounded_rows < required_gain) return 0;

    /* Two columns inside the exit route must connect the band to the near road. */
    int gap_rows = 0, missing_rows = 0;
    for (int y = band_bottom + 1; y <= lower_bottom; ++y)
    {
        if (photo_pixel(image, y, cols / 6, cols, side) != 255 ||
            photo_pixel(image, y, cols / 3, cols, side) != 255)
        {
            ++gap_rows;
            ++missing_rows;
            if (gap_rows > TRACK_RING_EXIT_MAX_GAP_ROWS ||
                missing_rows > TRACK_RING_EXIT_MAX_MISSING_ROWS) return 0;
        }
        else gap_rows = 0;
    }
    return 1;
}

static void update_photo_ring(const uint8_t *image, const uint8_t *left, const uint8_t *mid,
                              const uint8_t *right, uint16_t rows, uint16_t cols, uint32_t now_us)
{
    const track_ring_photo_profile_t *profile = TrackElements_RingProfile();
    /* Timed entry/exit transitions run in Tick, including between camera frames. */
    if (status.ring_state == TRACK_RING_ENTER || status.ring_state == TRACK_RING_EXIT)
        return;
    if (status.ring_state == TRACK_RING_INSIDE)
    {
        uint8_t side = (uint8_t)status.ring_side, target = 0, opening = 0, recovered = 0;
        const uint8_t *inner = side == TRACK_SIDE_LEFT ? left : right;
        const uint8_t *outer = side == TRACK_SIDE_LEFT ? right : left;
        uint8_t valid = exit_path(image, mid, rows, cols, side, &target, &opening, &recovered);
        uint8_t exit_seen = photo_exit(image, rows, cols, side);
        jump_t entrance = photo_entry_side(image, inner, outer, rows, cols, side);
        entry_clear_frames = !entrance.type && !status.zebra_blocked ? increment(entry_clear_frames) : 0;
        if (entry_clear_frames >= profile->entry_clear_frames) status.exit_armed = 1;
        status.exit_corner_row = 0;
        status.exit_path_valid = valid;
        status.exit_opening = exit_seen ? 4u : 0u;
        status.exit_block_reason = '-';
        if (!status.exit_armed) status.exit_block_reason = 'A';
        else if (status.zebra_blocked) status.exit_block_reason = 'B';
        else if (!valid) status.exit_block_reason = 'P';
        else if (!exit_seen) status.exit_block_reason = 'O';
        exit_frames = status.exit_block_reason == '-' ? increment(exit_frames) : 0;
        status.exit_votes = exit_frames;
        if (exit_frames >= profile->exit_confirm_frames)
            begin_photo_exit(now_us);
        return;
    }
    jump_t l = photo_preview_side(image, left, right, rows, cols, TRACK_SIDE_LEFT);
    jump_t r = photo_preview_side(image, right, left, rows, cols, TRACK_SIDE_RIGHT);
    jump_t preview = {0};
    if (l.type && !r.type) preview = l;
    if (r.type && !l.type) preview = r;
    if (status.ring_state == TRACK_RING_NORMAL && !preview.type)
        for (uint16_t y = 0; y < rows; ++y)
            if (left[y] > 1 && right[y] < cols - 2 && right[y] > left[y] &&
                right[y] - left[y] >= cols / 8 && right[y] - left[y] <= cols * 4 / 5)
                reference_width[y] = right[y] - left[y];
    if (!ring_armed)
    {
        ring_clear_frames = !l.type && !r.type ? increment(ring_clear_frames) : 0;
        if (ring_clear_frames < TRACK_EVENT_FRAMES) return;
        ring_armed = 1;
    }
    if (cooldown_active)
    {
        if ((uint32_t)(now_us - cooldown_start_us) < TRACK_RING_COOLDOWN_US) return;
        cooldown_active = 0;
    }
    if (status.ring_state == TRACK_RING_NORMAL)
    {
        photo_preview_frames = photo_track(preview, &photo_preview, photo_preview_frames, rows, cols);
        status.entry_geometry_frames = photo_preview_frames;
        if (photo_preview_frames >= profile->preview_frames)
        {
            status.ring_state = TRACK_RING_APPROACH;
            status.ring_side = (track_side_t)preview.side;
            status.entry_source = 3;
            approach_jump = preview;
            approach_started_us = stage_started_us = now_us;
            photo_stage_start_counts = encoder_total_counts;
            photo_entry_frames = 0;
        }
        return;
    }
    /* Renew only the same spatially associated lower tip, preserving its side. */
    if (preview.type && preview.side == status.ring_side)
    {
        int dx = (int)preview.x - approach_jump.x;
        int dy = (int)preview.y - approach_jump.y;
        int tx = scaled_tolerance(TRACK_RING_AV_MAX_X_PX, cols, 188u);
        int ty = scaled_tolerance(TRACK_RING_AV_MAX_Y_PX, rows, 120u);
        if (dx <= tx && dx >= -tx && dy <= ty && dy >= -ty)
        {
            approach_jump = preview;
            approach_started_us = now_us;
        }
    }
    uint8_t side = (uint8_t)status.ring_side;
    jump_t entry = photo_entry_side(image, side == TRACK_SIDE_LEFT ? left : right,
                                    side == TRACK_SIDE_LEFT ? right : left, rows, cols, side);
    jump_t other = photo_entry_side(image, side == TRACK_SIDE_LEFT ? right : left,
                                    side == TRACK_SIDE_LEFT ? left : right, rows, cols,
                                    side == TRACK_SIDE_LEFT ? TRACK_SIDE_RIGHT : TRACK_SIDE_LEFT);
    if (other.type) memset(&entry, 0, sizeof(entry));
    if (entry.type) approach_started_us = now_us;
    photo_entry_frames = photo_track(entry, &photo_entry, photo_entry_frames, rows, cols);
    if (photo_entry_frames >= profile->entry_frames) begin_ring(entry, now_us, 3);
}

static void update_ring(const uint8_t *image, const uint8_t *left, const uint8_t *mid,
                        const uint8_t *right, uint16_t rows, uint16_t cols, uint32_t now_us)
{
    if (TRACK_RING_PHOTO_ENABLE)
    {
        update_photo_ring(image, left, mid, right, rows, cols, now_us);
        return;
    }
    uint16_t v_min_row = status.ring_state < TRACK_RING_ENTER ?
        rows * TRACK_JUMP_V_MIN_ROW_PERCENT / 100u : 0u;
    jump_t lj = find_jump(left, rows, cols, TRACK_SIDE_LEFT, TRACK_JUMP_V_PX, v_min_row);
    jump_t rj = find_jump(right, rows, cols, TRACK_SIDE_RIGHT, TRACK_JUMP_V_PX, v_min_row);
    jump_t jump = {0};
    uint8_t event;
    if (status.ring_state >= TRACK_RING_ENTER)
    {
        uint8_t target = 0, opening = 0, recovered = 0;
        uint8_t opposite_side = status.ring_side == TRACK_SIDE_LEFT ? TRACK_SIDE_RIGHT : TRACK_SIDE_LEFT;
        const uint8_t *opposite = opposite_side == TRACK_SIDE_LEFT ? left : right;
        uint16_t corner = exit_corner(opposite, rows, cols, opposite_side);
        uint8_t valid = exit_path(image, mid, rows, cols, status.ring_side, &target, &opening, &recovered);
        status.exit_corner_row = (uint8_t)corner;
        status.exit_opening = opening;
        status.exit_path_valid = valid;
        status.exit_block_reason = '-';
        if (status.ring_state == TRACK_RING_ENTER)
        {
            jump_t same_side = status.ring_side == TRACK_SIDE_LEFT ? lj : rj;
            int dy = (int)same_side.y - entry_jump.y, dx = (int)same_side.x - entry_jump.x;
            uint8_t entrance_present = same_side.type == 2 &&
                dy <= rows / 12 && dy >= -(int)(rows / 12) &&
                dx <= cols / 12 && dx >= -(int)(cols / 12);
            entry_clear_frames = !entrance_present && !status.zebra_blocked ? increment(entry_clear_frames) : 0;
            if (entry_clear_frames >= TRACK_RING_ENTRY_CLEAR_FRAMES) status.exit_armed = 1;
            if ((uint32_t)(now_us - ring_started_us) < TRACK_RING_ENTRY_GUARD_MS * 1000u ||
                ring_motion_units < (uint64_t)TRACK_RING_REFERENCE_SPEED * TRACK_RING_TURN_MS * 2000u)
                status.exit_block_reason = 'T';
            else if (!status.exit_armed) status.exit_block_reason = 'A';
            else if (status.zebra_blocked) status.exit_block_reason = 'B';
            else if (!valid) status.exit_block_reason = 'P';
            else if (!opening) status.exit_block_reason = 'O';
            else if (!corner && !(opening & 1u)) status.exit_block_reason = 'C';
            // 明确分叉可独立作几何证据；仅变宽仍需拐点，不把整块白区当出口。
            exit_frames = status.exit_block_reason == '-' ? increment(exit_frames) : 0;
            status.exit_votes = exit_frames;
            if (exit_frames >= TRACK_RING_EXIT_CONFIRM_FRAMES)
            {
                status.ring_state = TRACK_RING_EXIT;
                stage_started_us = now_us;
                stage_motion_units = ring_motion_units;
                status.exit_guide_mid = target;
                status.exit_guide_valid = 1;
            }
        }
        else
        {
            int delta = (int)target - status.exit_guide_mid;
            if (!valid || delta > cols / 8 || delta < -(int)(cols / 8)) valid = 0;
            status.exit_guide_valid = valid;
            if (!valid) status.exit_block_reason = status.exit_path_valid ? 'D' : 'P';
            if (valid) status.exit_guide_mid = target;
            if (status.ring_state == TRACK_RING_EXIT)
            {
                if (ring_motion_units - stage_motion_units >=
                    (uint64_t)TRACK_RING_REFERENCE_SPEED * TRACK_RING_EXIT_HOLD_MS * 2000u)
                {
                    status.ring_state = TRACK_RING_GUIDE;
                    stage_started_us = now_us;
                    recover_frames = 0;
                }
            }
            else
            {
                recover_frames = valid && recovered && !corner && !lj.type && !rj.type &&
                                 !status.zebra_blocked ? increment(recover_frames) : 0;
                if (recover_frames >= TRACK_RING_RECOVER_FRAMES &&
                    (uint32_t)(now_us - stage_started_us) >= TRACK_RING_BLEND_MS * 1000u)
                    TrackElements_FinishTurn(now_us);
            }
        }
        return;
    }
    // 入环前缓存可信宽度；检测到跳变的帧不覆盖，避免拿岔路宽度当正常赛道。
    if (status.ring_state == TRACK_RING_NORMAL && !lj.type && !rj.type)
    {
        uint16_t y;
        for (y = 0; y < rows; ++y)
            if (left[y] > 1 && right[y] < cols - 2 && right[y] > left[y] &&
                right[y] - left[y] >= cols / 8 && right[y] - left[y] <= cols * 4 / 5)
                reference_width[y] = right[y] - left[y];
    }
    if (!ring_armed)
    {
        ring_clear_frames = !lj.type && !rj.type ? increment(ring_clear_frames) : 0;
        if (ring_clear_frames < TRACK_EVENT_FRAMES) { status.entry_geometry_frames = 0; return; }
        ring_armed = 1;
    }
    if (cooldown_active)
    {
        if ((uint32_t)(now_us - cooldown_start_us) < TRACK_RING_COOLDOWN_US) { status.entry_geometry_frames = 0; return; }
        cooldown_active = 0;
    }
    if (lj.type && rj.type)
    {
        candidate_key = candidate_frames = 0;
        status.entry_geometry_frames = 0;
        return;
    }
    observe_entry_geometry(image, left, right, rows, cols, now_us);
    if (lj.type || rj.type) jump = lj.type ? lj : rj;
    if (status.ring_state == TRACK_RING_APPROACH && jump.type)
    {
        int dx = (int)jump.x - approach_jump.x, dy = (int)jump.y - approach_jump.y;
        int tx = scaled_tolerance(TRACK_RING_AV_MAX_X_PX, cols, 188u);
        int ty = scaled_tolerance(TRACK_RING_AV_MAX_Y_PX, rows, 120u);
        if (jump.side != approach_jump.side ||
            dx > tx || dx < -tx || dy > ty || dy < -ty)
        {
            candidate_key = candidate_frames = 0;
            memset(&candidate_jump, 0, sizeof(candidate_jump));
            return; // 不用另一侧或相距很远的结构续接已锁定的 A。
        }
    }
    event = new_event(jump, rows, cols);
    if (status.ring_state == TRACK_RING_APPROACH && jump.type == 1 &&
        jump.side == approach_jump.side && candidate_frames >= TRACK_EVENT_FRAMES)
        approach_jump = jump; // 同一 A 在画面中缓慢移动时继续跟踪，不刷新超时时间。
    if (event)
    {
        status.last_jump_type = jump.type;
        status.last_jump_side = (track_side_t)jump.side;
    }
    if (event && jump.type == 1 && TRACK_RING_REQUIRE_AV)
    {
        status.ring_state = TRACK_RING_APPROACH;
        status.ring_side = (track_side_t)jump.side;
        approach_jump = jump;
        approach_started_us = now_us;
        status.entry_source = 1;
    }
    if (event && jump.type == 2 &&
        (!TRACK_RING_REQUIRE_AV || (status.ring_state == TRACK_RING_APPROACH && status.entry_source != 0 &&
         jump.side == approach_jump.side &&
         (uint32_t)(now_us - approach_started_us) < TRACK_RING_APPROACH_TIMEOUT_MS * 1000u)))
    {
        begin_ring(jump, now_us, status.entry_source ? status.entry_source : 1u);
    }
}

void TrackElements_Process(const uint8_t *image, uint16_t rows, uint16_t cols,
                           const uint8_t *left, const uint8_t *mid, const uint8_t *right,
                           uint32_t now_us, uint8_t running)
{
    uint8_t zebra = 0;
    if (!image || !left || !mid || !right || rows < 24 || rows > 255 || cols < 24 || cols > 255)
        return;
    advance_track_clock(now_us, running);
    if (!running) return;
    if (!was_running)
    {
        TrackElements_Init();
        was_running = 1;
        start_us = now_us;
    }
    if (TRACK_ZEBRA_ENABLE) zebra = update_zebra(image, mid, rows, cols, now_us);
    status.zebra_blocked = zebra;
    if (status.stop_requested) reset_ring();
    else if (zebra && status.ring_state < TRACK_RING_ENTER)
        reset_ring(); // 候选阶段遇斑马线立即取消，不能跨过 B=1 累积 A/V。
    else if (zebra && status.ring_state == TRACK_RING_ENTER &&
             (uint32_t)(now_us - ring_started_us) <= TRACK_RING_ENTRY_GUARD_MS * 1000u)
        TrackElements_FinishTurn(now_us); // 初始验证期出现斑马线，取消误入环而不继续锁舵。
    else if (TRACK_RING_ENABLE && (uint32_t)(now_us - start_us) >= TRACK_STARTUP_US &&
             (!zebra || status.ring_state != TRACK_RING_NORMAL))
        update_ring(image, left, mid, right, rows, cols, now_us);
    // 先用当前帧判断图像特征和斑马线，再检查行程兜底。
    check_photo_turn_fallback(now_us);
    /* 不修改任何图像、边线或中线，普通巡线完全使用扫线输出。 */
}
