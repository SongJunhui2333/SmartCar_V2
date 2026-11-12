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

enum { NORMAL, A_JUMP, V_JUMP, V_PROGRESS, EXIT_CORNER, CROSS_EXIT_CORNER, SHALLOW_CORNER, FAR_CORNER, BROKEN_CORNER, CURVE, WHITE_FRAME, CROSS, CROSS_V, ZEBRA, ONE_ROW_ZEBRA, EARLY_V, WEAK_V, TOO_HIGH_V, EARLY_CROSS_V, EARLY_LOST_EDGE, OUTSIDE_STRIPES, WEAK_A, A_HIGH, A_LOW, V_HIGH, V_LOW, V_FAR_X, V_FAR_Y, V_NEAR, A_FAR, V_EQUAL, V_ABOVE_LIMIT, V_AT_LIMIT, V_WITH_NEAR_A, GEOMETRY_TIP };
static uint8_t raw_left[H], raw_right[H], raw_mid[H];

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
    (void)recomputed; /* Element recognition now never rewrites input lines. */
    for (i = 0; i < GUARD; ++i)
        assert(lb[i] == 0xa5 && mb[i] == 0xa5 && rb[i] == 0xa5);
    for (i = GUARD + rows; i < sizeof(lb); ++i)
        assert(lb[i] == 0xa5 && mb[i] == 0xa5 && rb[i] == 0xa5);
    for (i = 0; i < rows; ++i)
    {
        assert(left[i] < cols && right[i] < cols && mid[i] < cols);
        assert(left[i] <= right[i]);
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
        if (kind == V_JUMP || kind == CROSS_V) left[y] = y < 80 ? 90 : 30;
        if (kind == V_PROGRESS) left[y] = y < 100 ? 90 : 30;
        if (kind == V_EQUAL) left[y] = y < 60 ? 30 + TRACK_JUMP_V_PX : 30;
        if (kind == V_ABOVE_LIMIT || kind == V_AT_LIMIT)
            left[y] = y < H * TRACK_JUMP_V_MIN_ROW_PERCENT / 100 + (kind == V_AT_LIMIT) ? 90 : 30;
        if (kind == V_WITH_NEAR_A) left[y] = y < 50 ? 90 : y < 85 ? 30 : 90;
        if (kind == GEOMETRY_TIP) { left[y] = y < 76 ? 0 : 40 - (y - 76) * 2 / 3; right[y] = 120 + y / 2; }

        if (kind == WEAK_A) { left[y] = y < 60 ? 65 : 90; right[y] = 157; }
        if (kind == A_HIGH || kind == A_LOW) { left[y] = y < (kind == A_HIGH ? 45 : 85) ? 30 : 90; right[y] = 157; }
        if (kind == V_HIGH || kind == V_LOW) { left[y] = y < (kind == V_HIGH ? 80 : 90) ? 90 : 30; right[y] = 157; }
        if (kind == V_FAR_X) { left[y] = y < 80 ? 140 : 30; right[y] = 180; }
        if (kind == V_FAR_Y) { left[y] = y < 110 ? 90 : 30; right[y] = 157; }
        if (kind == V_NEAR) { left[y] = y < 83 ? 90 : 30; right[y] = 157; }
        if (kind == A_FAR) { left[y] = y < 60 ? 100 : 160; right[y] = 185; }
        if (kind == EARLY_V || kind == EARLY_CROSS_V) left[y] = y < 35 ? 90 : 30;
        if (kind == WEAK_V) left[y] = y < 80 ? 30 + TRACK_JUMP_V_PX + 1 : 30; /* One pixel beyond the configured strict threshold. */
        if (kind == TOO_HIGH_V) left[y] = y < 29 ? 90 : 30; /* V point 28 is outside scan ROI. */
        if (kind == EARLY_LOST_EDGE) left[y] = y < 35 ? 0 : 30;
        if (kind == EARLY_CROSS_V) right[y] = y < 35 ? 97 : 157;
        if (kind == CROSS_V) right[y] = y < 80 ? 97 : 157;
        if (kind == EXIT_CORNER || kind == BROKEN_CORNER)
        {
            int value = 140 + (y < 70 ? 70 - y : y - 70);
            right[y] = (uint8_t)(value > 185 ? 185 : value);
        }
        if (kind == BROKEN_CORNER && y == 65) right[y] = W - 1;
        if (kind == CROSS_EXIT_CORNER)
        {
            left[y] = y < 60 ? 30 : 90;
            right[y] = (uint8_t)(100 + abs(y - 75) + (y < 60 ? 40 : 0));
        }
        if (kind == SHALLOW_CORNER) right[y] = y == 70 ? 140 : 141;
        if (kind == FAR_CORNER)
        {
            int value = 110 + abs(y - 20);
            right[y] = (uint8_t)(value > 185 ? 185 : value);
        }
        if (kind == CURVE)
        {
            left[y] = (uint8_t)(20 + (y - 60) * (y - 60) / 180);
            right[y] = (uint8_t)(left[y] + 100);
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
        for (y = 97; y <= 103; ++y)
            if (kind == ZEBRA || y == 100)
                for (x = 0; x < W; ++x) image[y * W + x] = (x / 6) % 2 ? 255 : 0;
    if (kind == OUTSIDE_STRIPES)
        for (y = 97; y <= 103; y += 3)
            for (x = 0; x < W; ++x)
                if (x < 25 || x > 163) image[y * W + x] = (x / 3) % 2 ? 255 : 0;
    if (kind == WHITE_FRAME) memset(image, 255, H * W);
    memcpy(saved, image, H * W);
    /* Run the real D-drive edge extractor before the real element module. */
    auxiliary_process(image, H, W, 128, left, mid, right);
    memcpy(raw_left, left, H); memcpy(raw_right, right, H); memcpy(raw_mid, mid, H);
    now += delta;
    TrackElements_Process(image, H, W, left, mid, right, now, (uint8_t)running);
    assert(!memcmp(left, raw_left, H));
    assert(!memcmp(right, raw_right, H));
    assert(!memcmp(mid, raw_mid, H));
    verify(H, W, running);
}

static void begin(uint32_t initial)
{
    TrackElements_Init();
    now = initial;
    frame(NORMAL, 0, 0, 1);
}

static void enter_ring(int mirror)
{
    uint8_t before = TrackElements_Status()->turn_count;
#if TRACK_RING_REQUIRE_AV
    frame(A_JUMP, mirror, TRACK_STARTUP_US + 1u, 1);
    assert(TrackElements_Status()->ring_state == TRACK_RING_NORMAL);
    frame(A_JUMP, mirror, 20000, 1);
    assert(TrackElements_Status()->ring_state == TRACK_RING_APPROACH && TrackElements_Status()->turn_count == before);
    frame(V_JUMP, mirror, 20000, 1);
    assert(TrackElements_Status()->ring_state == TRACK_RING_APPROACH);
    frame(V_JUMP, mirror, 20000, 1);
#else
    frame(NORMAL, mirror, TRACK_STARTUP_US + 1u, 1);
    frame(V_JUMP, mirror, 20000, 1);
    assert(TrackElements_Status()->ring_state == TRACK_RING_NORMAL && TrackElements_Status()->turn_count == before);
    frame(V_JUMP, mirror, 20000, 1);
#endif
    assert(TrackElements_Status()->ring_state == TRACK_RING_ENTER);
    assert(TrackElements_Status()->ring_side == (mirror ? TRACK_SIDE_RIGHT : TRACK_SIDE_LEFT));
    assert(TrackElements_Status()->last_turn_side == TrackElements_Status()->ring_side);
    assert(TrackElements_Status()->last_jump_type == 2);
    assert(TrackElements_Status()->last_jump_side == TrackElements_Status()->ring_side);
    assert(TrackElements_Status()->turn_count == before + 1);
}

static void direct_turn_lifecycle(int mirror, uint32_t initial)
{
    unsigned i;
    begin(initial);enter_ring(mirror);
    frame(NORMAL, mirror, TRACK_RING_TURN_MS * 1000u + 10000u, 1);
    assert(TrackElements_Status()->ring_state == TRACK_RING_ENTER);
    TrackElements_FinishTurn(now);
    assert(TrackElements_Status()->ring_state == TRACK_RING_NORMAL);
    assert(TrackElements_Status()->ring_side == TRACK_SIDE_NONE);
    assert(TrackElements_Status()->turn_count == 1);
    for (i=0;i<6;++i) frame(V_JUMP,mirror,TRACK_RING_COOLDOWN_US+1u,1);
    assert(TrackElements_Status()->ring_state == TRACK_RING_NORMAL && TrackElements_Status()->turn_count == 1);
    frame(NORMAL,mirror,20000,1);frame(NORMAL,mirror,20000,1);
    enter_ring(mirror);
    assert(TrackElements_Status()->turn_count == 2);
    TrackElements_FinishTurn(now);
    frame(NORMAL,mirror,20000,1);frame(NORMAL,mirror,20000,1);
    frame(A_JUMP,mirror,20000,1);frame(A_JUMP,mirror,20000,1);
    frame(V_JUMP,mirror,20000,1);frame(V_JUMP,mirror,20000,1);
    assert(TrackElements_Status()->ring_state == TRACK_RING_NORMAL); /* cooldown blocks entire sequence */
    frame(NORMAL,mirror,TRACK_RING_COOLDOWN_US,1);frame(NORMAL,mirror,20000,1);
    enter_ring(mirror);
    frame(NORMAL,mirror,20000,0);
    assert(TrackElements_Status()->ring_state == TRACK_RING_NORMAL);
    frame(V_JUMP,mirror,TRACK_STARTUP_US+1u,1);frame(V_JUMP,mirror,20000,1);
    assert(TrackElements_Status()->turn_count == 0 && TrackElements_Status()->ring_state == TRACK_RING_NORMAL);
}

static void rejection_and_raw_lines(void)
{
    unsigned i;
    int mirror;
    begin(0);
    frame(V_JUMP, 0, 20000, 1);
    frame(V_JUMP, 0, 20000, 1);
    assert(TrackElements_Status()->ring_state == TRACK_RING_NORMAL);
    for (i = 0; i < 4; ++i) frame(CROSS_V, 0, TRACK_STARTUP_US, 1);
    assert(TrackElements_Status()->ring_state == TRACK_RING_NORMAL);
    frame(A_JUMP, 0, 20000, 1);
    frame(A_JUMP, 0, 20000, 1);
    assert(TrackElements_Status()->ring_state == TRACK_RING_APPROACH);
    assert(TrackElements_Status()->turn_count == 0);
    assert(TrackElements_Status()->last_jump_type == 1);
    assert(TrackElements_Status()->last_jump_side == TRACK_SIDE_LEFT);
    for (i = 0; i < 5; ++i)
    {
        frame(V_JUMP, 0, 20000, 1);
        frame(NORMAL, 0, 20000, 1);
    }
    assert(TrackElements_Status()->ring_state != TRACK_RING_ENTER);
    for (mirror = 0; mirror < 2; ++mirror)
    {
        begin(0);
        for (i = 0; i < 20; ++i) frame(CURVE, mirror, i ? 20000 : TRACK_STARTUP_US + 1u, 1);
        assert(TrackElements_Status()->ring_state == TRACK_RING_NORMAL);
        assert(TrackElements_Status()->turn_count == 0);
        /* Every synthetic shape must leave all three scan lines byte-for-byte unchanged. */
        for (i = NORMAL; i <= ONE_ROW_ZEBRA; ++i) frame((int)i, mirror, 20000, 1);
    }
    begin(0); enter_ring(0);
    frame(ZEBRA, 0, 20000, 1);
    assert(TrackElements_Status()->ring_state == TRACK_RING_NORMAL); /* Early B cancels a just-triggered turn. */
}

static void zebra_counting(void)
{
    unsigned i;
    begin(0);
    for (i = 0; i < 5; ++i) frame(ONE_ROW_ZEBRA, 0, 20000, 1);
    assert(TrackElements_Status()->zebra_count == 0);
    frame(ZEBRA, 0, 20000, 1);
    assert(TrackElements_Status()->zebra_blocked == 1);
    assert(TrackElements_Status()->zebra_present == 0);
    assert(TrackElements_Status()->zebra_count == 0);
    frame(ZEBRA, 0, 20000, 1);
    frame(NORMAL, 0, 20000, 1);
    assert(TrackElements_Status()->zebra_blocked == 0);
    assert(TrackElements_Status()->zebra_count == 0);
    for (i = 0; i < TRACK_ZEBRA_CONFIRM_FRAMES; ++i) frame(ZEBRA, 0, 20000, 1);
    assert(TrackElements_Status()->zebra_count == 1);
    assert(TrackElements_Status()->stop_requested == (TRACK_ZEBRA_STOP_COUNT == 1));
    for (i = 0; i < 40; ++i) frame(ZEBRA, 0, 20000, 1);
    frame(NORMAL, 0, 20000, 1); /* one missing frame is still the same stripe zone */
    for (i = 0; i < 4; ++i) frame(ZEBRA, 0, 20000, 1);
    assert(TrackElements_Status()->zebra_count == 1);
    for (i = 0; i < TRACK_ZEBRA_CLEAR_FRAMES; ++i) frame(NORMAL, 0, 20000, 1);
    for (i = 0; i < TRACK_ZEBRA_CONFIRM_FRAMES; ++i) frame(ZEBRA, 0, 20000, 1);
    assert(TrackElements_Status()->zebra_count == 2);
    assert(TrackElements_Status()->stop_requested == (TRACK_ZEBRA_STOP_COUNT > 0 && TRACK_ZEBRA_STOP_COUNT <= 2));
    frame(NORMAL, 0, 20000, 0);
    assert(TrackElements_Status()->zebra_count == 2);
    assert(TrackElements_Status()->stop_requested == (TRACK_ZEBRA_STOP_COUNT > 0 && TRACK_ZEBRA_STOP_COUNT <= 2));
    frame(NORMAL, 0, 20000, 1); /* explicit target restart starts a fresh lap */
    assert(TrackElements_Status()->zebra_count == 0 && !TrackElements_Status()->stop_requested);
    begin(0xffffffffu - 40000u);
    for (i = 0; i < TRACK_ZEBRA_CONFIRM_FRAMES; ++i) frame(ZEBRA, 0, 20000, 1);
    for (i = 0; i < TRACK_ZEBRA_CLEAR_FRAMES; ++i) frame(NORMAL, 0, TRACK_ZEBRA_REARM_US, 1);
    for (i = 0; i < TRACK_ZEBRA_CONFIRM_FRAMES; ++i) frame(ZEBRA, 0, 20000, 1);
    assert(TrackElements_Status()->stop_requested == (TRACK_ZEBRA_STOP_COUNT > 0 && TRACK_ZEBRA_STOP_COUNT <= 2));
}

/* Z is a cumulative count; only current candidates/presence gate ring detection. */
static void ring_after_first_zebra(int mirror)
{
    unsigned i;
    begin(0);
    frame(NORMAL, mirror, TRACK_STARTUP_US + 1u, 1);
    for (i = 0; i < TRACK_ZEBRA_CONFIRM_FRAMES; ++i)
        frame(ZEBRA, mirror, 20000, 1);
    assert(TrackElements_Status()->zebra_count == 1);
    assert(TrackElements_Status()->zebra_present == 1);
    assert(TrackElements_Status()->zebra_blocked == 1);
    assert(TrackElements_Status()->stop_requested == (TRACK_ZEBRA_STOP_COUNT == 1));
    if (TRACK_ZEBRA_STOP_COUNT == 1) return; /* First-count parking ends this lap. */
    for (i = 1; i < TRACK_ZEBRA_CLEAR_FRAMES; ++i)
    {
        frame(V_JUMP, mirror, 20000, 1);
        assert(TrackElements_Status()->zebra_present == 1);
        assert(TrackElements_Status()->ring_state == TRACK_RING_NORMAL);
    }
    frame(NORMAL, mirror, 20000, 1);
    assert(TrackElements_Status()->zebra_present == 0);
    assert(TrackElements_Status()->zebra_blocked == 0);
    assert(TrackElements_Status()->zebra_count == 1);
    enter_ring(mirror);
    assert(TrackElements_Status()->zebra_count == 1);
    TrackElements_FinishTurn(now);
}

/* A V-shaped edge alone is not enough; outside scenery is not a zebra candidate. */
static void earlier_entry_regression(void)
{
    int mirror, kind, i;
    for (mirror=0;mirror<2;++mirror)
    {
        for(kind=EARLY_V;kind<=EARLY_LOST_EDGE;++kind)
        {
            begin(0);
            for(i=0;i<4;++i)frame(kind,mirror,TRACK_STARTUP_US+1u,1);
            assert(TrackElements_Status()->ring_state==TRACK_RING_NORMAL && !TrackElements_Status()->turn_count);
        }
        begin(0);
        for(i=0;i<6;++i)frame(V_JUMP,mirror,TRACK_STARTUP_US+1u,1);
        assert(TrackElements_Status()->ring_state==TRACK_RING_NORMAL && !TrackElements_Status()->turn_count);
        begin(0);
        frame(A_JUMP,mirror,TRACK_STARTUP_US+1u,1);frame(A_JUMP,mirror,20000,1);
        assert(TrackElements_Status()->ring_state==TRACK_RING_APPROACH && !TrackElements_Status()->turn_count);
        frame(NORMAL,mirror,TRACK_RING_APPROACH_TIMEOUT_MS*1000u+1u,1);
        assert(TrackElements_Status()->ring_state==TRACK_RING_NORMAL && !TrackElements_Status()->turn_count);
        begin(0);
        frame(A_JUMP,mirror,TRACK_STARTUP_US+1u,1);frame(A_JUMP,mirror,20000,1);
        frame(V_JUMP,!mirror,20000,1);frame(V_JUMP,!mirror,20000,1);
        assert(TrackElements_Status()->ring_state==TRACK_RING_APPROACH && !TrackElements_Status()->turn_count);
        begin(0);
        for(i=0;i<5;++i)frame(OUTSIDE_STRIPES,mirror,TRACK_STARTUP_US+1u,1);
        assert(!TrackElements_Status()->zebra_blocked && !TrackElements_Status()->zebra_count);
        enter_ring(mirror);
    }
}

/* Regress real extractor discontinuities that the old type/side-only matcher accepted. */
static void spatial_entry_regression(void)
{
    int mirror, i, kind;
    for(mirror=0;mirror<2;++mirror)
    {
        begin(0);
        frame(WEAK_A,mirror,TRACK_STARTUP_US+1u,1);frame(WEAK_A,mirror,20000,1);
        frame(V_JUMP,mirror,20000,1);frame(V_JUMP,mirror,20000,1);
        assert(TrackElements_Status()->turn_count==0); /* 25 px A must not arm with restored A=30. */
        begin(0);
        for(i=0;i<6;++i)frame(i&1?A_LOW:A_HIGH,mirror,i?20000:TRACK_STARTUP_US+1u,1);
        assert(TrackElements_Status()->ring_state==TRACK_RING_NORMAL && !TrackElements_Status()->turn_count);
        begin(0);
        frame(A_JUMP,mirror,TRACK_STARTUP_US+1u,1);frame(A_JUMP,mirror,20000,1);
        for(i=0;i<6;++i)frame(i&1?V_LOW:V_HIGH,mirror,20000,1);
        assert(TrackElements_Status()->ring_state==TRACK_RING_APPROACH && !TrackElements_Status()->turn_count);
        for(kind=V_FAR_X;kind<=V_FAR_Y;++kind)
        {
            begin(0);
            frame(A_JUMP,mirror,TRACK_STARTUP_US+1u,1);frame(A_JUMP,mirror,20000,1);
            for(i=0;i<3;++i)frame(kind,mirror,20000,1);
            assert(TrackElements_Status()->ring_state==TRACK_RING_APPROACH && !TrackElements_Status()->turn_count);
        }
        begin(0);
        frame(A_JUMP,mirror,TRACK_STARTUP_US+1u,1);frame(A_JUMP,mirror,20000,1);
        frame(A_FAR,mirror,20000,1);frame(A_FAR,mirror,20000,1);
        frame(V_FAR_X,mirror,20000,1);frame(V_FAR_X,mirror,20000,1);
        assert(TrackElements_Status()->ring_state==TRACK_RING_APPROACH && !TrackElements_Status()->turn_count);
        frame(V_JUMP,mirror,20000,1);frame(V_JUMP,mirror,20000,1);
        assert(TrackElements_Status()->ring_state==TRACK_RING_ENTER && TrackElements_Status()->turn_count==1);
        begin(0);
        frame(A_JUMP,mirror,TRACK_STARTUP_US+1u,1);frame(A_JUMP,mirror,20000,1);
        frame(V_JUMP,mirror,20000,1);frame(V_NEAR,mirror,20000,1);
        assert(TrackElements_Status()->ring_state==TRACK_RING_ENTER && TrackElements_Status()->turn_count==1);
    }
}

/* Current rollback: no A/geometric candidate, direct spatially stable single-side V. */
static void direct_v_regression(void)
{
    int mirror, kind, i;
    for (mirror=0; mirror<2; ++mirror)
    {
        for (kind=V_EQUAL; kind<=GEOMETRY_TIP; ++kind)
        {
            begin(0);
            for(i=0;i<4;++i) frame(kind,mirror,i?20000:TRACK_STARTUP_US+1u,1);
            if(kind==V_AT_LIMIT || kind==V_WITH_NEAR_A)
            {
                assert(TrackElements_Status()->ring_state==TRACK_RING_ENTER);
                assert(TrackElements_Status()->turn_count==1 && TrackElements_Status()->last_jump_type==2);
            }
            else
            {
                assert(TrackElements_Status()->ring_state==TRACK_RING_NORMAL);
                assert(!TrackElements_Status()->turn_count && !TrackElements_Status()->last_jump_type);
            }
            assert(!TrackElements_Status()->entry_geometry_frames);
        }
        begin(0);
        for(i=0;i<6;++i)frame(A_JUMP,mirror,i?20000:TRACK_STARTUP_US+1u,1);
        assert(!TrackElements_Status()->last_jump_type && TrackElements_Status()->ring_state==TRACK_RING_NORMAL);
        frame(WEAK_V,mirror,20000,1);
        assert(!TrackElements_Status()->turn_count); /* First qualifying V frame alone is insufficient. */
        frame(WEAK_V,mirror,20000,1);
        assert(TrackElements_Status()->ring_state==TRACK_RING_ENTER && TrackElements_Status()->turn_count==1);
        assert(TrackElements_Status()->ring_side==(mirror?TRACK_SIDE_RIGHT:TRACK_SIDE_LEFT));
        assert(TrackElements_Status()->last_jump_type==2);
        for(i=0;i<6;++i)frame(WEAK_V,mirror,20000,1);
        assert(TrackElements_Status()->turn_count==1);
        begin(0);
        for(i=0;i<8;++i)frame(i&1?V_LOW:V_HIGH,mirror,i?20000:TRACK_STARTUP_US+1u,1);
        assert(!TrackElements_Status()->turn_count); /* Unrelated V rows cannot form a pair. */
        begin(0);
        for(i=0;i<8;++i)frame(CROSS_V,mirror,i?20000:TRACK_STARTUP_US+1u,1);
        assert(!TrackElements_Status()->turn_count); /* Simultaneous left/right V stays blocked. */
        begin(0);
        for(i=0;i<4;++i)frame(ZEBRA,mirror,i?20000:TRACK_STARTUP_US+1u,1);
        frame(V_JUMP,mirror,20000,1);
        assert(!TrackElements_Status()->turn_count && TrackElements_Status()->zebra_blocked);
        frame(V_JUMP,mirror,20000,1);
        assert(!TrackElements_Status()->turn_count);
        frame(V_JUMP,mirror,20000,1);
        assert(!TrackElements_Status()->turn_count); /* Third clear frame is the first unblocked V. */
        frame(V_JUMP,mirror,20000,1);
        /* A latched parking request prevents a later V from entering a ring. */
        assert(TrackElements_Status()->ring_state ==
               (TRACK_ZEBRA_STOP_COUNT == 1 ? TRACK_RING_NORMAL : TRACK_RING_ENTER));
        begin(0);
        for(i=0;i<12;++i)frame(CURVE,mirror,i?20000:TRACK_STARTUP_US+1u,1);
        assert(!TrackElements_Status()->turn_count); /* Smooth bends still cannot make a V. */
    }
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
        uint8_t old_left[MAX_DIM], old_mid[MAX_DIM], old_right[MAX_DIM];
        memcpy(old_left, left, rows); memcpy(old_mid, mid, rows); memcpy(old_right, right, rows);
        now += 20000;
        TrackElements_Process(image, (uint16_t)rows, (uint16_t)cols, left, mid, right, now, 1);
        assert(!memcmp(left, old_left, rows));
        assert(!memcmp(mid, old_mid, rows));
        assert(!memcmp(right, old_right, rows));
        assert(TrackElements_Status()->ring_state == TRACK_RING_NORMAL || TrackElements_Status()->ring_state == TRACK_RING_APPROACH || TrackElements_Status()->ring_state == TRACK_RING_ENTER ||
               TrackElements_Status()->ring_state == TRACK_RING_EXIT || TrackElements_Status()->ring_state == TRACK_RING_GUIDE);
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
    direct_turn_lifecycle(0, 0);
    direct_turn_lifecycle(1, 0);
    direct_turn_lifecycle(0, 0xffffffffu - TRACK_STARTUP_US / 2u);
    direct_turn_lifecycle(1, 0xffffffffu - TRACK_STARTUP_US / 2u);
#if TRACK_RING_REQUIRE_AV
    rejection_and_raw_lines();
    zebra_counting();
    ring_after_first_zebra(0);
    ring_after_first_zebra(1);
    earlier_entry_regression();
    spatial_entry_regression();
#else
    direct_v_regression();
    zebra_counting();
#endif
    fuzz_bounds();
#if TRACK_RING_REQUIRE_AV
    printf("PASS: A=30/V=20, spatially tracked A-then-lower-same-side-V, unrelated-corner rejection, V-only curve rejection, lane-only zebra ROI, early zebra cancellation, sustained circle, explicit completion, cooldown/rearm, startup/restart, bilateral and smooth-curve rejection, read-only image/edges/mid, zebra, timer rollover; %u guarded frames.\n", checks);
#else
    printf("PASS: direct V without A/geometry, exact row/amplitude boundaries, closer A cannot mask V, continuous-frame and bilateral rejection, startup/restart, cooldown/rearm, zebra ROI, read-only bounds, rollover; %u guarded frames.\n", checks);
#endif
    return 0;
}
