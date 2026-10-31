/* Offline regression for the production module in demo/code.
 * These synthetic frames check software behavior, not real track recognition. */
#include "track_elements.h"
#include "img_process.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Use a console failure, avoiding the Windows CRT assertion dialog. */
#undef assert
#define assert(condition) do { if (!(condition)) { \
    fprintf(stderr, "FAIL: %s (%s:%d)\n", #condition, __FILE__, __LINE__); exit(1); \
} } while (0)

#define H 120
#define W 188
#define MAX_DIM 255
#define GUARD 16
static uint8_t image[MAX_DIM * MAX_DIM], saved[MAX_DIM * MAX_DIM];
static uint8_t lb[MAX_DIM + 2 * GUARD], mb[MAX_DIM + 2 * GUARD], rb[MAX_DIM + 2 * GUARD];
static uint8_t *left = lb + GUARD, *mid = mb + GUARD, *right = rb + GUARD;
static uint32_t now;
static unsigned checks;

enum { NORMAL, A_JUMP, V_JUMP, EXIT_CORNER, CROSS, ZEBRA, ONE_ROW_ZEBRA };

static void normal(unsigned rows, unsigned cols)
{
    unsigned y, x;
    memset(lb, 0xa5, sizeof(lb));
    memset(mb, 0xa5, sizeof(mb));
    memset(rb, 0xa5, sizeof(rb));
    for (y = 0; y < rows; ++y)
    {
        left[y] = (uint8_t)(cols / 5);
        right[y] = (uint8_t)(cols - 1 - cols / 5);
        mid[y] = (uint8_t)((left[y] + right[y]) / 2);
        for (x = 0; x < cols; ++x)
            image[y * cols + x] = x > left[y] && x < right[y] ? 255 : 0;
    }
}

static void verify(unsigned rows, unsigned cols, int recomputed)
{
    unsigned i;
    for (i = 0; i < GUARD; ++i)
        assert(lb[i] == 0xa5 && mb[i] == 0xa5 && rb[i] == 0xa5);
    for (i = GUARD + rows; i < sizeof(lb); ++i)
        assert(lb[i] == 0xa5 && mb[i] == 0xa5 && rb[i] == 0xa5);
    for (i = 0; i < rows; ++i)
    {
        assert(left[i] < cols && right[i] < cols && mid[i] < cols);
        assert(left[i] <= right[i]);
        /* Missing, unpatched edges retain the extractor's estimated centerline. */
        if (recomputed && left[i] > 1 && right[i] < cols - 2)
            assert(mid[i] == (left[i] + right[i]) / 2);
    }
    assert(!memcmp(image, saved, rows * cols));
    ++checks;
}

static void frame(int kind, int mirror, uint32_t delta, int running)
{
    int y, x;
    normal(H, W);
    for (y = 0; y < H; ++y)
    {
        /* 60-pixel events also cover the earlier A=50 tuning configuration. */
        if (kind == A_JUMP || kind == CROSS) left[y] = y < 60 ? 30 : 90;
        if (kind == CROSS) right[y] = y < 60 ? 157 : 97;
        if (kind == V_JUMP) left[y] = y < 60 ? 90 : 30;
        if (kind == EXIT_CORNER)
        {
            int value = 140 + (y < 70 ? 70 - y : y - 70);
            right[y] = (uint8_t)(value > 185 ? 185 : value);
        }
        if (mirror)
        {
            uint8_t old_l = left[y];
            left[y] = (uint8_t)(W - 1 - right[y]);
            right[y] = (uint8_t)(W - 1 - old_l);
        }
        for (x = 0; x < W; ++x)
            image[y * W + x] = x > left[y] && x < right[y] ? 255 : 0;
    }
    if (kind == ZEBRA || kind == ONE_ROW_ZEBRA)
        for (y = 97; y <= 103; y += 3)
            if (kind == ZEBRA || y == 100)
                for (x = 0; x < W; ++x) image[y * W + x] = (x / 6) % 2 ? 255 : 0;
    memcpy(saved, image, H * W);
    /* Run the real D-drive edge extractor before the real element module. */
    auxiliary_process(image, H, W, 128, left, mid, right);
    now += delta;
    TrackElements_Process(image, H, W, left, mid, right, now, (uint8_t)running);
    verify(H, W, running);
}

static void begin(uint32_t initial)
{
    TrackElements_Init();
    now = initial;
    frame(NORMAL, 0, 0, 1);
}

static void approach(int mirror)
{
    frame(A_JUMP, mirror, TRACK_STARTUP_US + 1u, 1);
    assert(TrackElements_Status()->ring_state == TRACK_RING_NORMAL);
    frame(A_JUMP, mirror, 20000, 1);
    assert(TrackElements_Status()->ring_state == TRACK_RING_APPROACH);
    assert(TrackElements_Status()->ring_side == (mirror ? TRACK_SIDE_RIGHT : TRACK_SIDE_LEFT));
}

static void ring_cycle(int mirror)
{
    unsigned i;
    begin(0);
    approach(mirror);
    /* A -> V without a blank frame must be a distinct, confirmed event. */
    frame(V_JUMP, mirror, 20000, 1);
    frame(V_JUMP, mirror, 20000, 1);
    assert(TrackElements_Status()->ring_state == TRACK_RING_ENTER);
    assert(mirror ? right[100] != 157 : left[100] != 30);
    frame(NORMAL, mirror, TRACK_MIN_STAGE_US + 1u, 1);
    frame(NORMAL, mirror, 20000, 1);
    frame(V_JUMP, mirror, 20000, 1);
    frame(V_JUMP, mirror, 20000, 1);
    assert(TrackElements_Status()->ring_state == TRACK_RING_INSIDE);
    frame(EXIT_CORNER, mirror, TRACK_MIN_STAGE_US + 1u, 1);
    frame(EXIT_CORNER, mirror, 20000, 1);
    assert(TrackElements_Status()->ring_state == TRACK_RING_EXIT);
    for (i = 0; i < TRACK_EXIT_CLEAR_FRAMES; ++i)
        frame(NORMAL, mirror, i ? 20000 : TRACK_MIN_STAGE_US + 1u, 1);
    assert(TrackElements_Status()->ring_state == TRACK_RING_NORMAL);
    assert(TrackElements_Status()->ring_side == TRACK_SIDE_NONE);
    /* Cooldown prevents immediately re-entering; a later ring still works. */
    frame(A_JUMP, mirror, 20000, 1);
    frame(A_JUMP, mirror, 20000, 1);
    assert(TrackElements_Status()->ring_state == TRACK_RING_NORMAL);
    approach(mirror);
    frame(NORMAL, 0, 20000, 0);
    assert(TrackElements_Status()->ring_state == TRACK_RING_NORMAL);
    frame(A_JUMP, mirror, 20000, 1);
    assert(TrackElements_Status()->ring_state == TRACK_RING_NORMAL);
    assert(TrackElements_Status()->jump_count == 0);
}

static void rejection_and_timeout(void)
{
    unsigned i;
    begin(0);
    for (i = 0; i < 4; ++i) frame(CROSS, 0, TRACK_STARTUP_US, 1);
    assert(TrackElements_Status()->ring_state == TRACK_RING_NORMAL);
    for (i = 0; i < 5; ++i)
    {
        frame(A_JUMP, 0, 20000, 1);
        frame(NORMAL, 0, 20000, 1);
    }
    assert(TrackElements_Status()->ring_state == TRACK_RING_NORMAL);
    approach(0);
    frame(V_JUMP, 1, 20000, 1);
    frame(V_JUMP, 1, 20000, 1);
    assert(TrackElements_Status()->ring_state == TRACK_RING_APPROACH);
    frame(NORMAL, 0, TRACK_STAGE_TIMEOUT_US + 1u, 1);
    assert(TrackElements_Status()->ring_state == TRACK_RING_NORMAL);
    assert(TrackElements_Status()->ring_timeouts == 1);
    begin(0xffffffffu - TRACK_STARTUP_US / 2u);
    approach(0); /* GPT1 rollover */
    assert(TrackElements_Status()->ring_state == TRACK_RING_APPROACH);
}

static void zebra_counting(void)
{
    unsigned i;
    begin(0);
    for (i = 0; i < 5; ++i) frame(ONE_ROW_ZEBRA, 0, 20000, 1);
    assert(TrackElements_Status()->zebra_count == 0);
    frame(ZEBRA, 0, 20000, 1);
    frame(ZEBRA, 0, 20000, 1);
    frame(NORMAL, 0, 20000, 1);
    assert(TrackElements_Status()->zebra_count == 0);
    for (i = 0; i < TRACK_ZEBRA_CONFIRM_FRAMES; ++i) frame(ZEBRA, 0, 20000, 1);
    assert(TrackElements_Status()->zebra_count == 1 && !TrackElements_Status()->stop_requested);
    for (i = 0; i < 40; ++i) frame(ZEBRA, 0, 20000, 1);
    frame(NORMAL, 0, 20000, 1); /* one missing frame is still the same stripe zone */
    for (i = 0; i < 4; ++i) frame(ZEBRA, 0, 20000, 1);
    assert(TrackElements_Status()->zebra_count == 1);
    for (i = 0; i < TRACK_ZEBRA_CLEAR_FRAMES; ++i) frame(NORMAL, 0, 20000, 1);
    for (i = 0; i < TRACK_ZEBRA_CONFIRM_FRAMES; ++i) frame(ZEBRA, 0, 20000, 1);
    assert(TrackElements_Status()->zebra_count == 2 && TrackElements_Status()->stop_requested);
    frame(NORMAL, 0, 20000, 0);
    assert(TrackElements_Status()->zebra_count == 2 && TrackElements_Status()->stop_requested);
    frame(NORMAL, 0, 20000, 1); /* explicit target restart starts a fresh lap */
    assert(TrackElements_Status()->zebra_count == 0 && !TrackElements_Status()->stop_requested);
    begin(0xffffffffu - 40000u);
    for (i = 0; i < TRACK_ZEBRA_CONFIRM_FRAMES; ++i) frame(ZEBRA, 0, 20000, 1);
    for (i = 0; i < TRACK_ZEBRA_CLEAR_FRAMES; ++i) frame(NORMAL, 0, TRACK_ZEBRA_REARM_US, 1);
    for (i = 0; i < TRACK_ZEBRA_CONFIRM_FRAMES; ++i) frame(ZEBRA, 0, 20000, 1);
    assert(TrackElements_Status()->stop_requested);
}

static void close_entry_events(void)
{
    unsigned i;
    begin(0);
    approach(0);
    frame(V_JUMP, 0, 20000, 1);
    frame(V_JUMP, 0, 20000, 1);
    assert(TrackElements_Status()->ring_state == TRACK_RING_ENTER);
    frame(NORMAL, 0, 20000, 1);
    frame(NORMAL, 0, 20000, 1);
    frame(V_JUMP, 0, 20000, 1);
    frame(V_JUMP, 0, 20000, 1);
    assert(TrackElements_Status()->ring_state == TRACK_RING_ENTER);
    for (i = 0; i < 10; ++i) frame(V_JUMP, 0, 20000, 1);
    assert(TrackElements_Status()->ring_state == TRACK_RING_INSIDE);
}

static uint32_t rng = 0x4d495458u;
static uint32_t random_value(void)
{
    rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
    return rng;
}

static void fuzz_bounds(void)
{
    unsigned test, y;
    begin(0);
    for (test = 0; test < 20000; ++test)
    {
        unsigned rows = 24 + random_value() % 232;
        unsigned cols = 24 + random_value() % 232;
        normal(rows, cols);
        for (y = 0; y < rows; ++y)
        {
            left[y] = (uint8_t)(random_value() % (cols - 1));
            right[y] = (uint8_t)(left[y] + 1 + random_value() % (cols - left[y] - 1));
        }
        memcpy(saved, image, rows * cols);
        now += 20000;
        TrackElements_Process(image, (uint16_t)rows, (uint16_t)cols, left, mid, right, now, 1);
        verify(rows, cols, 1);
    }
    normal(H, W);
    TrackElements_Process(0, H, W, left, mid, right, now, 1);
    TrackElements_Process(image, 0, W, left, mid, right, now, 1);
    TrackElements_Process(image, H, 256, left, mid, right, now, 1);
    assert(left[0] == W / 5);
}

int main(void)
{
    ring_cycle(0);
    ring_cycle(1);
    rejection_and_timeout();
    zebra_counting();
    close_entry_events();
    fuzz_bounds();
    printf("PASS: left/right ring cycles, event rejection, timeout/restart, zebra stop, timer rollover; %u guarded frames.\n", checks);
    return 0;
}
