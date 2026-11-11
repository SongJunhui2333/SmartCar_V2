/* Regression scenes for near-to-far edge tracking. Synthetic, not camera replay. */
#include "img_process.h"
#include "track_elements.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define H 120
#define W 188
#define GUARD 16
#define MAX_DIM 255
#define CHECK(c) do { if (!(c)) { \
    fprintf(stderr, "FAIL: %s (line %d)\n", #c, __LINE__); exit(1); \
} } while (0)

static uint8_t pixels[MAX_DIM * MAX_DIM + 2 * GUARD], saved[sizeof(pixels)];
static uint8_t lb[MAX_DIM + 2 * GUARD], mb[sizeof(lb)], rb[sizeof(lb)];
static uint8_t *image = pixels + GUARD;
static uint8_t *left = lb + GUARD, *mid = mb + GUARD, *right = rb + GUARD;
static unsigned checks;

static void clear_scene(void)
{
    memset(pixels, 0xa5, sizeof(pixels));
    memset(lb, 0xa5, sizeof(lb));
    memset(mb, 0xa5, sizeof(mb));
    memset(rb, 0xa5, sizeof(rb));
}

static void lane(unsigned y, unsigned cols, int l, int r, int mirror)
{
    unsigned x;
    for (x = 0; x < cols; ++x)
    {
        unsigned dst = mirror ? cols - 1 - x : x;
        image[y * cols + dst] = (int)x > l && (int)x < r ? 255 : 0;
    }
}

static void extract(unsigned rows, unsigned cols)
{
    unsigned i;
    memcpy(saved, pixels, sizeof(pixels));
    auxiliary_process(image, (uint8_t)rows, (uint8_t)cols, 128, left, mid, right);
    CHECK(!memcmp(saved, pixels, sizeof(pixels)));
    for (i = 0; i < GUARD; ++i)
        CHECK(lb[i] == 0xa5 && mb[i] == 0xa5 && rb[i] == 0xa5);
    for (i = GUARD + rows; i < sizeof(lb); ++i)
        CHECK(lb[i] == 0xa5 && mb[i] == 0xa5 && rb[i] == 0xa5);
    for (i = 0; i < rows; ++i)
    {
        CHECK(left[i] < cols && right[i] < cols && left[i] <= right[i]);
        CHECK(mid[i] >= left[i] && mid[i] <= right[i]);
        if (left[i] > 1 && right[i] < cols - 2)
            CHECK(mid[i] == (left[i] + right[i]) / 2);
    }
    ++checks;
}

static void clipped_curve(int mirror)
{
    unsigned y, n;
    TrackElements_Init();
    for (n = 0; n < 3; ++n)
    {
        clear_scene();
        /* Inner contour disappears above the apex; outside edge is off-camera.
         * The old scan takes the distant left edge at x=5 as a new valid edge. */
        for (y = 0; y < H; ++y)
            lane(y, W, y < 60 ? 5 : 30 + H - 1 - (int)y, W - 1, mirror);
        extract(H, W);
        CHECK(left[59] == 0 && right[59] == W - 1);
        CHECK(mirror ? right[70] == W - 1 - 79 : left[70] == 79);
        TrackElements_Process(image, H, W, left, mid, right,
                              n ? TRACK_STARTUP_US + n * 20000u : 0, 1);
        CHECK(TrackElements_Status()->ring_state == TRACK_RING_NORMAL);
    }
}

static void black_seed_relocation(int mirror)
{
    unsigned y;
    clear_scene();
    /* Old midpoint x=100 lies in black on row 69, seven pixels from a white seed. */
    for (y = 0; y < H; ++y) lane(y, W, 40, y < 70 ? 95 : 160, mirror);
    extract(H, W);
    CHECK(left[69] == (mirror ? W - 1 - 95 : 40));
    CHECK(right[69] == (mirror ? W - 1 - 40 : 95));
    CHECK(left[68] < mid[68] && mid[68] < right[68]);
}

static void black_gap_and_distractor(int mirror)
{
    unsigned y;
    clear_scene();
    for (y = 0; y < H; ++y)
        lane(y, W, y < 60 ? 5 : 70, y < 60 ? 45 : 150, mirror);
    /* A black row disconnects the visible road from distant white scenery. */
    memset(image + 60 * W, 0, W);
    extract(H, W);
    CHECK(left[61] == (mirror ? W - 1 - 150 : 70));
    for (y = 0; y <= 60; ++y) CHECK(left[y] == 0 && right[y] == W - 1);
}

static void resume_after_gap(int mirror)
{
    unsigned y;
    clear_scene();
    for (y = 0; y < H; ++y) lane(y, W, 100, 160, mirror);
    memset(image + 100 * W, 0, W);
    extract(H, W);
    /* A single blind row must not discard every row above it. */
    CHECK(left[99] == (mirror ? W - 1 - 160 : 100));
    CHECK(right[99] == (mirror ? W - 1 - 100 : 160));
    CHECK(mid[100] == mid[101]);
    CHECK(mid[100] != (W - 1) / 2);
}

static void wide_seed_relocation(int mirror)
{
    unsigned y;
    clear_scene();
    /* Midpoint 100 needs to move 22 pixels to a three-white seed at x=78. */
    for (y = 0; y < H; ++y) lane(y, W, 40, y < 70 ? 80 : 160, mirror);
    extract(H, W);
    CHECK(left[69] == (mirror ? W - 1 - 80 : 40));
    CHECK(right[69] == (mirror ? W - 1 - 40 : 80));
    CHECK(left[50] < mid[50] && mid[50] < right[50]);
}

static void white_bottom_and_white_frame(int mirror)
{
    unsigned y;
    uint8_t expected[H];
    /* Establish a path away from the image center, including its width. */
    clear_scene();
    for (y = 0; y < H; ++y) lane(y, W, 100, 160, mirror);
    extract(H, W);
    memcpy(expected, mid, H);
    clear_scene();
    for (y = 0; y < H; ++y) lane(y, W, 100, 160, mirror);
    memset(image + 110 * W, 255, 10 * W);
    extract(H, W);
    CHECK(left[109] == (mirror ? W - 1 - 160 : 100));
    for (y = 110; y < H; ++y) CHECK(mid[y] == expected[y]);
    TrackElements_Init();
    TrackElements_Process(image, H, W, left, mid, right, 0, 1);
    for (y = 110; y < H; ++y) CHECK(mid[y] == expected[y]);
    clear_scene();
    memset(image, 255, H * W);
    extract(H, W);
    for (y = 0; y < H; ++y) CHECK(mid[y] == expected[y]);
    TrackElements_Process(image, H, W, left, mid, right, TRACK_STARTUP_US + 1u, 1);
    for (y = 0; y < H; ++y) CHECK(mid[y] == expected[y]);
}

static void one_edge_uses_recent_width(int mirror)
{
    unsigned y;
    int expected = mirror ? W - 1 - 140 : 140;
    clear_scene();
    for (y = 0; y < H; ++y) lane(y, W, 100, 160, mirror);
    extract(H, W);
    clear_scene();
    for (y = 0; y < H; ++y)
        lane(y, W, y < 110 ? 110 : 100, y < 110 ? W - 1 : 160, mirror);
    extract(H, W);
    CHECK(mid[109] == expected);
    TrackElements_Init();
    TrackElements_Process(image, H, W, left, mid, right, 0, 1);
    CHECK(mid[109] == expected);
}

static void unpaired_real_a_35(int mirror)
{
    unsigned y, n;
    TrackElements_Init();
    for (n = 0; n < 3; ++n)
    {
        clear_scene();
        for (y = 0; y < H; ++y) lane(y, W, y < 60 ? 30 : 65, W - 1, mirror);
        extract(H, W);
        CHECK(mirror ? right[59] - right[60] == 35 : left[60] - left[59] == 35);
        TrackElements_Process(image, H, W, left, mid, right,
                              n ? TRACK_STARTUP_US + n * 20000u : 0, 1);
    }
#if TRACK_RING_REQUIRE_AV
    CHECK(TrackElements_Status()->ring_state == TRACK_RING_APPROACH);
    CHECK(TrackElements_Status()->turn_count == 0); /* A only starts a non-steering check phase. */
    CHECK(TrackElements_Status()->ring_side == (mirror ? TRACK_SIDE_RIGHT : TRACK_SIDE_LEFT));
#else
    CHECK(TrackElements_Status()->ring_state == TRACK_RING_NORMAL);
    CHECK(!TrackElements_Status()->turn_count && !TrackElements_Status()->last_jump_type);
#endif
}

static void valid_ring_jump(int mirror)
{
    unsigned y;
    clear_scene();
    for (y = 0; y < H; ++y) lane(y, W, y < 60 ? 30 : 90, 157, mirror);
    extract(H, W);
    /* Genuine 60-pixel A remains when both boundaries are visible. */
    CHECK(mirror ? right[59] - right[60] == 60 : left[60] - left[59] == 60);
}

static void missing_edge_is_not_a_jump(int mirror)
{
    unsigned n, y;
    TrackElements_Init();
    for (n = 0; n < 3; ++n)
    {
        clear_scene();
        for (y = 0; y < H; ++y)
        {
            lane(y, W, 30, 157, 0);
            left[y] = y < 60 ? 0 : 90;
            right[y] = 157;
            if (mirror)
            {
                uint8_t old_l = left[y];
                left[y] = W - 1 - right[y];
                right[y] = W - 1 - old_l;
            }
            mid[y] = (left[y] + right[y]) / 2;
        }
        TrackElements_Process(image, H, W, left, mid, right,
                              n ? TRACK_STARTUP_US + n * 20000u : 0, 1);
        CHECK(TrackElements_Status()->ring_state == TRACK_RING_NORMAL);
    }
}

static void excluded_top_background(int mirror)
{
    unsigned y, n, top = IMG_TRACK_FIRST_ROW(H);
    uint8_t expected_left[H], expected_mid[H], expected_right[H];
    CHECK(top == 24); /* User's upper one fifth of the 120-row camera image. */
    clear_scene();
    for (y = 0; y < H; ++y) lane(y, W, 60, 140, mirror);
    extract(H, W);
    memcpy(expected_left, left, H);
    memcpy(expected_mid, mid, H);
    memcpy(expected_right, right, H);
    for (n = 0; n < 4; ++n)
    {
        clear_scene();
        for (y = 0; y < H; ++y)
            lane(y, W, y < top ? (y & 1 ? 100 : 5) : 60,
                 y < top ? (y & 1 ? 180 : 45) : 140, mirror);
        extract(H, W);
        /* No valid boundaries in scenery; remaining road and history unchanged. */
        for (y = 0; y < top; ++y) CHECK(left[y] == 0 && right[y] == W - 1);
        CHECK(!memcmp(left, expected_left, H));
        CHECK(!memcmp(mid, expected_mid, H));
        CHECK(!memcmp(right, expected_right, H));
    }
    CHECK(left[top] == (mirror ? W - 1 - 140 : 60));
    CHECK(right[top] == (mirror ? W - 1 - 60 : 140));
}

static void background_does_not_set_threshold(void)
{
    unsigned x, y, top = IMG_TRACK_FIRST_ROW(H);
    uint32_t road_hist[256], full_hist[256];
    unsigned char road_threshold;
    clear_scene();
    for (y = 0; y < H; ++y)
        for (x = 0; x < W; ++x)
            image[y * W + x] = y < top ? 255 : (x > 60 && x < 140 ? 120 : 40);
    get_hist_gram(image + top * W, H - top, W, road_hist);
    get_hist_gram(image, H, W, full_hist);
    road_threshold = get_threshold_otsu(road_hist);
    CHECK(road_threshold == 79);
    CHECK(road_threshold != get_threshold_otsu(full_hist));
    memset(image, 0, top * W); /* Change only the excluded scenery. */
    get_hist_gram(image + top * W, H - top, W, full_hist);
    CHECK(!memcmp(road_hist, full_hist, sizeof(road_hist)));
    CHECK(road_threshold == get_threshold_otsu(full_hist));
}

static uint32_t rng = 0x45444745u;
static uint32_t random_value(void)
{
    rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
    return rng;
}

static void bounds_and_extremes(void)
{
    unsigned n, rows, cols, i;
    for (n = 0; n < 2000; ++n)
    {
        clear_scene();
        rows = 1 + random_value() % MAX_DIM;
        cols = 3 + random_value() % (MAX_DIM - 2);
        for (i = 0; i < rows * cols; ++i) image[i] = random_value() & 1 ? 255 : 0;
        extract(rows, cols);
    }
    for (n = 0; n < 2; ++n)
    {
        clear_scene();
        memset(image, n ? 255 : 0, H * W);
        extract(H, W);
        for (i = 0; i < H; ++i) CHECK(left[i] == 0 && right[i] == W - 1);
    }
    clear_scene();
    auxiliary_process(0, H, W, 128, left, mid, right);
    auxiliary_process(image, H, 2, 128, left, mid, right);
    CHECK(left[0] == 0xa5 && right[0] == 0xa5);
}

int main(void)
{
    int mirror;
    for (mirror = 0; mirror <= 1; ++mirror)
    {
        excluded_top_background(mirror);
        resume_after_gap(mirror);
        wide_seed_relocation(mirror);
        white_bottom_and_white_frame(mirror);
        one_edge_uses_recent_width(mirror);
        unpaired_real_a_35(mirror);
        clipped_curve(mirror);
        black_seed_relocation(mirror);
        black_gap_and_distractor(mirror);
        valid_ring_jump(mirror);
        missing_edge_is_not_a_jump(mirror);
    }
    background_does_not_set_threshold();
    bounds_and_extremes();
    printf("PASS: excluded top scenery and road-only Otsu, continuous scanning, white-band/frame direction retention, one-edge width recovery, mirrored 35px A events, clipped bends, seed relocation, disconnected scenery, bounds; %u guarded extractions.\n", checks);
    return 0;
}
