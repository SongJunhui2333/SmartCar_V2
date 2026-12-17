/* Replay the supplied 188x120 binary camera frames through production scanning. */
#include "track_elements.h"
#include "img_process.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define H 120
#define W 188
#define CHECK(condition) do { if (!(condition)) { \
    const track_elements_status_t *s = TrackElements_Status(); \
    fprintf(stderr, "FAIL %d: %s state=%u side=%u preview=%u exit=%u corner=%u path=%u reason=%c\n", \
            __LINE__, #condition, s->ring_state, s->ring_side, s->entry_geometry_frames, \
            s->exit_votes, s->exit_corner_row, s->exit_path_valid, s->exit_block_reason); exit(1); \
} } while (0)

static uint8_t photos[3][H * W];
static uint8_t guarded[H * W + 2], saved[H * W];
static uint8_t left[H + 2], mid[H + 2], right[H + 2], old_lines[3 * H];
static uint32_t now;
static unsigned frames;

static void load_photos(const char *folder)
{
    for (int i = 0; i < 3; ++i)
    {
        char path[1024], header[128];
        snprintf(path, sizeof(path), "%s/camera_%d.pgm", folder, i + 1);
        FILE *file = fopen(path, "rb");
        CHECK(file);
        CHECK(fgets(header, sizeof(header), file) && !strcmp(header, "P5\n"));
        CHECK(fgets(header, sizeof(header), file) && !strcmp(header, "188 120\n"));
        CHECK(fgets(header, sizeof(header), file) && !strcmp(header, "255\n"));
        CHECK(fread(photos[i], 1, H * W, file) == H * W);
        fclose(file);
    }
}

/* kind=-1 is an ordinary road, -2 white, -3 black, 0/1/2 are real photos. */
static void frame(int kind, int mirror, int shift, uint32_t delta, int running)
{
    uint8_t *image = guarded + 1;
    for (int y = 0; y < H; ++y)
        for (int x = 0; x < W; ++x)
        {
            int source_x = x - shift;
            int sample_x = source_x < 0 ? 0 : source_x >= W ? W - 1 : source_x;
            uint8_t value = kind >= 0 ? photos[kind][y * W + sample_x] :
                            kind == -2 ? 255 : kind == -3 ? 0 :
                            (x > 44 && x < 144 ? 255 : 0);
            image[y * W + (mirror ? W - 1 - x : x)] = value;
        }
    guarded[0] = guarded[H * W + 1] = 0xa5;
    left[0] = left[H + 1] = mid[0] = mid[H + 1] = right[0] = right[H + 1] = 0xa5;
    auxiliary_process(image, H, W, 128, left + 1, mid + 1, right + 1);
    memcpy(saved, image, H * W);
    memcpy(old_lines, left + 1, H);
    memcpy(old_lines + H, mid + 1, H);
    memcpy(old_lines + 2 * H, right + 1, H);
    now += delta;
    TrackElements_Process(image, H, W, left + 1, mid + 1, right + 1, now, (uint8_t)running);
    CHECK(!memcmp(saved, image, H * W));
    CHECK(!memcmp(old_lines, left + 1, H) && !memcmp(old_lines + H, mid + 1, H) &&
          !memcmp(old_lines + 2 * H, right + 1, H));
    CHECK(guarded[0] == 0xa5 && guarded[H * W + 1] == 0xa5);
    CHECK(left[0] == 0xa5 && left[H + 1] == 0xa5 && mid[0] == 0xa5 &&
          mid[H + 1] == 0xa5 && right[0] == 0xa5 && right[H + 1] == 0xa5);
    ++frames;
}

static void begin(int mirror, uint32_t start)
{
    TrackElements_Init();
    now = start;
    frame(-1, mirror, 0, 0, 1);
    frame(-1, mirror, 0, TRACK_STARTUP_US + 1u, 1);
}

static void enter(int mirror, int shift)
{
    frame(0, mirror, shift, 20000, 1);
    CHECK(TrackElements_Status()->ring_state == TRACK_RING_NORMAL);
    frame(0, mirror, shift, 20000, 1);
    CHECK(TrackElements_Status()->ring_state == TRACK_RING_APPROACH);
    CHECK(!TrackElements_Status()->turn_count);
    for (int i = 0; i < 5; ++i) frame(0, mirror, shift, 20000, 1);
    CHECK(TrackElements_Status()->ring_state == TRACK_RING_APPROACH);
    frame(1, mirror, shift, 20000, 1);
    CHECK(TrackElements_Status()->ring_state == TRACK_RING_ENTER);
    CHECK(TrackElements_Status()->ring_side == (mirror ? TRACK_SIDE_RIGHT : TRACK_SIDE_LEFT));
    CHECK(TrackElements_Status()->entry_source == 3 && TrackElements_Status()->turn_count == 1);
}

static void lifecycle(int mirror, int shift, uint32_t start)
{
    begin(mirror, start);
    enter(mirror, shift);
    uint32_t entered = now;
    /* Fixed entry duration is checked without delivering another camera frame. */
    TrackElements_Tick(entered + TRACK_RING_PHOTO_ENTRY_TURN_MS * 1000u - 1u, 1);
    CHECK(TrackElements_Status()->ring_state == TRACK_RING_ENTER);
    now = entered + TRACK_RING_PHOTO_ENTRY_TURN_MS * 1000u;
    TrackElements_Tick(now, 1);
    CHECK(TrackElements_Status()->ring_state == TRACK_RING_INSIDE);
    for (int i = 0; i < 4; ++i) frame(1, mirror, shift, 20000, 1);
    CHECK(!TrackElements_Status()->exit_armed);
    CHECK(TrackElements_Status()->ring_state == TRACK_RING_INSIDE);
    for (int i = 0; i < 3; ++i) frame(-2, mirror, 0, 100000, 1);
    CHECK(TrackElements_Status()->exit_armed);
    CHECK(!TrackElements_Status()->exit_votes);
    if (TRACK_RING_PHOTO_EXIT_FALLBACK_MS == 0u)
    {
        /* Without a fallback, photo mode can exceed the legacy travel timeout. */
        now += TRACK_RING_TIMEOUT_MS * 1000u + 1u;
        TrackElements_Tick(now, 1);
        CHECK(TrackElements_Status()->ring_state == TRACK_RING_INSIDE);
        CHECK(!TrackElements_Status()->stop_requested);
    }
    for (int i = 1; i < TRACK_RING_EXIT_CONFIRM_FRAMES; ++i)
    {
        frame(2, mirror, shift, 20000, 1);
        CHECK(TrackElements_Status()->ring_state == TRACK_RING_INSIDE);
    }
    frame(2, mirror, shift, 20000, 1);
    CHECK(TrackElements_Status()->ring_state == TRACK_RING_EXIT);
    CHECK(TrackElements_Status()->ring_side == (mirror ? TRACK_SIDE_RIGHT : TRACK_SIDE_LEFT));
    uint32_t exited = now;
    TrackElements_SetSpeed(0);
    TrackElements_Tick(exited + TRACK_RING_PHOTO_EXIT_TURN_MS * 1000u - 1u, 1);
    CHECK(TrackElements_Status()->ring_state == TRACK_RING_EXIT);
    now = exited + TRACK_RING_PHOTO_EXIT_TURN_MS * 1000u;
    TrackElements_Tick(now, 1);
    CHECK(TrackElements_Status()->ring_state == TRACK_RING_NORMAL);
    CHECK(!TrackElements_Status()->stop_requested && TrackElements_Status()->turn_count == 1);
    for (int i = 0; i < 5; ++i) frame(2, mirror, shift, 20000, 1);
    CHECK(TrackElements_Status()->ring_state == TRACK_RING_NORMAL);
}

static void rejection(int mirror)
{
    for (int kind = 1; kind <= 2; ++kind)
    {
        begin(mirror, 0);
        for (int i = 0; i < 10; ++i) frame(kind, mirror, 0, 20000, 1);
        CHECK(TrackElements_Status()->ring_state == TRACK_RING_NORMAL);
    }
    begin(mirror, 0);
    frame(0, mirror, 0, 20000, 1);
    frame(-1, mirror, 0, 20000, 1);
    frame(0, mirror, 0, 20000, 1);
    CHECK(TrackElements_Status()->ring_state == TRACK_RING_NORMAL);
    frame(0, mirror, 0, 20000, 1);
    CHECK(TrackElements_Status()->ring_state == TRACK_RING_APPROACH);
    for (int i = 0; i < 3; ++i) frame(1, !mirror, 0, 20000, 1);
    CHECK(TrackElements_Status()->ring_state == TRACK_RING_APPROACH);
    if (TRACK_RING_PHOTO_ENTRY_FALLBACK_MS == 0u)
    {
        frame(-1, mirror, 0, TRACK_RING_PHOTO_APPROACH_TIMEOUT_MS * 1000u, 1);
        CHECK(TrackElements_Status()->ring_state == TRACK_RING_NORMAL);
    }
    begin(mirror, 0);
    enter(mirror, 0);
    TrackElements_SetSpeed(0);
    now += TRACK_RING_PHOTO_ENTRY_TURN_MS * 1000u;
    TrackElements_Tick(now, 1);
    CHECK(TrackElements_Status()->ring_state == TRACK_RING_INSIDE);
    for (int i = 0; i < 3; ++i) frame(-1, mirror, 0, 20000, 1);
    for (int i = 0; i < TRACK_RING_EXIT_CONFIRM_FRAMES; ++i) frame(2, mirror, 0, 20000, 1);
    CHECK(TrackElements_Status()->ring_state == TRACK_RING_EXIT);
    now += TRACK_RING_PHOTO_EXIT_TURN_MS * 1000u;
    TrackElements_Tick(now, 1);
    CHECK(TrackElements_Status()->ring_state == TRACK_RING_NORMAL);
    CHECK(!TrackElements_Status()->stop_requested);
    frame(-1, mirror, 0, 20000, 0);
    CHECK(TrackElements_Status()->ring_state == TRACK_RING_NORMAL);
}

static void preview_tip_regression(int mirror)
{
    uint8_t original[H * W];
    memcpy(original, photos[0], sizeof(original));
    /* The lower tip must confirm PREVIEW even when the closed island is absent. */
    for (int y = 27; y <= 41; ++y)
        for (int x = 20; x <= 74; ++x) photos[0][y * W + x] = 255;
    begin(mirror, 0);
    for (int i = 0; i < 5; ++i) frame(0, mirror, 0, 20000, 1);
    CHECK(TrackElements_Status()->ring_state == TRACK_RING_APPROACH);
    CHECK(!TrackElements_Status()->turn_count);
    frame(1, mirror, 0, 20000, 1);
    CHECK(TrackElements_Status()->ring_state == TRACK_RING_ENTER);
    memcpy(photos[0], original, sizeof(original));
    /* Keep the island, remove the lower wedge. */
    for (int y = 60; y < H; ++y)
        for (int x = 0; x <= 55; ++x) photos[0][y * W + x] = 255;
    begin(mirror, 0);
    for (int i = 0; i < 5; ++i) frame(0, mirror, 0, 20000, 1);
    CHECK(TrackElements_Status()->ring_state == TRACK_RING_NORMAL);
    memcpy(photos[0], original, sizeof(original));
    begin(mirror, 0);
    for (int i = 0; i < 20; ++i) frame(i % 2 ? -2 : -3, mirror, 0, 20000, 1);
    CHECK(TrackElements_Status()->ring_state == TRACK_RING_NORMAL);
    /* Stop/restart clears an entrance candidate and its confirmation history. */
    frame(0, mirror, 0, 20000, 1);
    frame(0, mirror, 0, 20000, 1);
    CHECK(TrackElements_Status()->ring_state == TRACK_RING_APPROACH);
    frame(-1, mirror, 0, 20000, 0);
    frame(1, mirror, 0, 20000, 1);
    frame(1, mirror, 0, TRACK_STARTUP_US + 1u, 1);
    CHECK(TrackElements_Status()->ring_state == TRACK_RING_NORMAL);
}

static void dimension_and_noise_bounds(void)
{
    enum { MAX_DIM = 255, CAPACITY = MAX_DIM * MAX_DIM };
    static uint8_t data[CAPACITY + 2], copy[CAPACITY];
    static uint8_t l[MAX_DIM + 2], m[MAX_DIM + 2], r[MAX_DIM + 2], old[MAX_DIM * 3];
    uint32_t random = 1064;
    TrackElements_Init();
    now = 0;
    for (unsigned test = 0; test < 3000; ++test)
    {
        random = random * 1664525u + 1013904223u;
        unsigned rows = 24u + random % 232u;
        random = random * 1664525u + 1013904223u;
        unsigned cols = 24u + random % 232u;
        for (unsigned i = 0; i < rows * cols; ++i)
        {
            random = random * 1664525u + 1013904223u;
            data[i + 1] = (random >> 24) > 127 ? 255 : 0;
        }
        data[0] = data[rows * cols + 1] = 0xa5;
        l[0] = l[rows + 1] = m[0] = m[rows + 1] = r[0] = r[rows + 1] = 0xa5;
        auxiliary_process(data + 1, (uint8_t)rows, (uint8_t)cols, 128, l + 1, m + 1, r + 1);
        memcpy(copy, data + 1, rows * cols);
        memcpy(old, l + 1, rows);
        memcpy(old + rows, m + 1, rows);
        memcpy(old + 2 * rows, r + 1, rows);
        now += 20000;
        TrackElements_Process(data + 1, (uint16_t)rows, (uint16_t)cols, l + 1, m + 1, r + 1, now, 1);
        CHECK(data[0] == 0xa5 && data[rows * cols + 1] == 0xa5);
        CHECK(l[0] == 0xa5 && l[rows + 1] == 0xa5 && m[0] == 0xa5 &&
              m[rows + 1] == 0xa5 && r[0] == 0xa5 && r[rows + 1] == 0xa5);
        CHECK(!memcmp(copy, data + 1, rows * cols));
        CHECK(!memcmp(old, l + 1, rows) && !memcmp(old + rows, m + 1, rows) &&
              !memcmp(old + rows * 2, r + 1, rows));
    }
}

static void slow_approach(int mirror, uint32_t start)
{
    begin(mirror, start);
    frame(0, mirror, 0, 20000, 1);
    frame(0, mirror, 0, 20000, 1);
    CHECK(TrackElements_Status()->ring_state == TRACK_RING_APPROACH);
    /* Four seconds of a valid preview must keep the candidate alive. */
    for (int i = 0; i < 100; ++i)
    {
        frame(0, mirror, 0, 40000, 1);
        CHECK(TrackElements_Status()->ring_state == TRACK_RING_APPROACH);
        CHECK(!TrackElements_Status()->turn_count);
    }
    /* The transition between the two photographed poses can lose both cues. */
    for (int i = 0; i < 50; ++i)
    {
        frame(-1, mirror, 0, 40000, 1);
        CHECK(TrackElements_Status()->ring_state == TRACK_RING_APPROACH);
    }
    frame(1, mirror, 0, 40000, 1);
    CHECK(TrackElements_Status()->ring_state == TRACK_RING_ENTER);
    CHECK(TrackElements_Status()->ring_side == (mirror ? TRACK_SIDE_RIGHT : TRACK_SIDE_LEFT));
}

static void preview_expiry(int mirror)
{
    begin(mirror, 0);
    frame(0, mirror, 0, 20000, 1);
    frame(0, mirror, 0, 20000, 1);
    frame(0, mirror, 0, TRACK_RING_APPROACH_TIMEOUT_MS * 1000u - 1u, 1);
    CHECK(TrackElements_Status()->ring_state == TRACK_RING_APPROACH);
    frame(-1, mirror, 0, TRACK_RING_PHOTO_APPROACH_TIMEOUT_MS * 1000u - 1u, 1);
    CHECK(TrackElements_Status()->ring_state == TRACK_RING_APPROACH);
    frame(-1, mirror, 0, 1, 1);
    CHECK(TrackElements_Status()->ring_state == TRACK_RING_NORMAL);
    CHECK(!TrackElements_Status()->turn_count);
}

static void timed_fallback(int mirror)
{
    const uint32_t entry_delay = TRACK_RING_PHOTO_ENTRY_FALLBACK_MS * 1000u;
    const uint32_t exit_delay = TRACK_RING_PHOTO_EXIT_FALLBACK_MS * 1000u;
    const track_side_t side = mirror ? TRACK_SIDE_RIGHT : TRACK_SIDE_LEFT;

    if (entry_delay)
    {
        /* Make the PREVIEW deadline land after the microsecond clock wraps. */
        begin(mirror, UINT32_MAX - TRACK_STARTUP_US - 40001u - entry_delay / 2u);
        frame(0, mirror, 0, 20000, 1);
        frame(0, mirror, 0, 20000, 1);
        CHECK(TrackElements_Status()->ring_state == TRACK_RING_APPROACH);
        uint32_t preview_started = now;
        frame(0, mirror, 0, entry_delay - 1u, 1);
        CHECK(TrackElements_Status()->ring_state == TRACK_RING_APPROACH);
        CHECK(!TrackElements_Status()->turn_count);
        now = preview_started + entry_delay;
        TrackElements_Tick(now, 1);
        CHECK(TrackElements_Status()->ring_state == TRACK_RING_ENTER);
        CHECK(TrackElements_Status()->ring_side == side);
        CHECK(TrackElements_Status()->turn_count == 1);
    }
    else
    {
        begin(mirror, 0);
        enter(mirror, 0);
    }

    uint32_t entry_turn_ends = now + TRACK_RING_PHOTO_ENTRY_TURN_MS * 1000u;
    TrackElements_Tick(entry_turn_ends - 1u, 1);
    CHECK(TrackElements_Status()->ring_state == TRACK_RING_ENTER);
    now = entry_turn_ends;
    TrackElements_Tick(now, 1);
    CHECK(TrackElements_Status()->ring_state == TRACK_RING_INSIDE);

    if (exit_delay)
    {
        uint32_t exit_started = now + exit_delay;
        TrackElements_Tick(exit_started - 1u, 1);
        CHECK(TrackElements_Status()->ring_state == TRACK_RING_INSIDE);
        CHECK(!TrackElements_Status()->exit_votes);
        TrackElements_Tick(exit_started, 1);
        CHECK(TrackElements_Status()->ring_state == TRACK_RING_EXIT);
        CHECK(TrackElements_Status()->ring_side == side);
        CHECK(!TrackElements_Status()->exit_votes);
        uint32_t exit_turn_ends = exit_started + TRACK_RING_PHOTO_EXIT_TURN_MS * 1000u;
        TrackElements_Tick(exit_turn_ends - 1u, 1);
        CHECK(TrackElements_Status()->ring_state == TRACK_RING_EXIT);
        TrackElements_Tick(exit_turn_ends, 1);
        CHECK(TrackElements_Status()->ring_state == TRACK_RING_NORMAL);
        CHECK(!TrackElements_Status()->stop_requested && TrackElements_Status()->turn_count == 1);
    }
    else
    {
        TrackElements_Tick(now + TRACK_RING_TIMEOUT_MS * 1000u, 1);
        CHECK(TrackElements_Status()->ring_state == TRACK_RING_INSIDE);
    }

    if (entry_delay)
    {
        begin(mirror, 0);
        frame(0, mirror, 0, 20000, 1);
        frame(0, mirror, 0, 20000, 1);
        CHECK(TrackElements_Status()->ring_state == TRACK_RING_APPROACH);
        TrackElements_Tick(now + entry_delay, 0);
        CHECK(TrackElements_Status()->ring_state == TRACK_RING_NORMAL);
        CHECK(!TrackElements_Status()->turn_count);
    }
}

static void cornerless_exit(int mirror)
{
    uint8_t original[H * W], cornerless[H * W];
    memcpy(original, photos[2], sizeof(original));
    /* Simulate the exit after its apex has left view: a monotone opposite edge. */
    for (int y = 60; y < H; ++y)
        for (int x = 0; x < W; ++x)
            photos[2][y * W + x] = x < 130 + (y - 60) * 3 / 4 ? 255 : 0;
    memcpy(cornerless, photos[2], sizeof(cornerless));
    for (int offset = -6; offset <= 6; offset += 6)
    {
        for (int y = 0; y < H; ++y)
        {
            int source_y = y - offset;
            if (source_y < 0) source_y = 0;
            if (source_y >= H) source_y = H - 1;
            memcpy(photos[2] + y * W, cornerless + source_y * W, W);
        }
        begin(mirror, offset ? 0xffffffffu - TRACK_STARTUP_US / 2u : 0);
        enter(mirror, 0);
        now += TRACK_RING_PHOTO_ENTRY_TURN_MS * 1000u;
        TrackElements_Tick(now, 1);
        for (int i = 0; i < 3; ++i) frame(-1, mirror, 0, 20000, 1);
        CHECK(TrackElements_Status()->ring_state == TRACK_RING_INSIDE);
        CHECK(TrackElements_Status()->exit_armed);
        for (int i = 1; i < TRACK_RING_EXIT_CONFIRM_FRAMES; ++i)
        {
            frame(2, mirror, 0, 20000, 1);
            CHECK(TrackElements_Status()->ring_state == TRACK_RING_INSIDE);
        }
        frame(2, mirror, 0, 20000, 1);
        CHECK(TrackElements_Status()->exit_corner_row == 0);
        CHECK(TrackElements_Status()->ring_state == TRACK_RING_EXIT);
        CHECK(TrackElements_Status()->ring_side == (mirror ? TRACK_SIDE_RIGHT : TRACK_SIDE_LEFT));
    }
    memcpy(photos[2], original, sizeof(original));
}

static void exit_opening_rejection(int mirror)
{
    uint8_t original[H * W];
    memcpy(original, photos[2], sizeof(original));
    for (int variant = 0; variant < 4; ++variant)
    {
        memcpy(photos[2], original, sizeof(original));
        if (variant == 0)
        {
            /* Keep the original apex but remove the wide transverse white band. */
            for (int y = 40; y <= 80; ++y)
                for (int x = 140; x < W; ++x) photos[2][y * W + x] = 0;
        }
        else if (variant == 1)
        {
            /* A white lower field has no bounded road below the white band. */
            memset(photos[2] + 90 * W, 255, (H - 90) * W);
        }
        else if (variant == 2)
        {
            /* A long black break separates the candidate opening from the car. */
            memset(photos[2] + 68 * W, 0, 4 * W);
        }
        else memcpy(photos[2], photos[1], sizeof(original));
        begin(mirror, 0);
        enter(mirror, 0);
        now += TRACK_RING_PHOTO_ENTRY_TURN_MS * 1000u;
        TrackElements_Tick(now, 1);
        for (int i = 0; i < 3; ++i) frame(-1, mirror, 0, 20000, 1);
        for (int i = 0; i < 5; ++i) frame(2, mirror, 0, 20000, 1);
        CHECK(TrackElements_Status()->ring_state == TRACK_RING_INSIDE);
        CHECK(!TrackElements_Status()->exit_votes);
    }
    memcpy(photos[2], original, sizeof(original));
}

int main(int argc, char **argv)
{
    CHECK(argc == 2);
    load_photos(argv[1]);
    for (int mirror = 0; mirror <= 1; ++mirror)
    {
        lifecycle(mirror, 0, 0);
        lifecycle(mirror, -3, 0xffffffffu - TRACK_STARTUP_US / 2u);
        lifecycle(mirror, 3, 0);
        rejection(mirror);
        preview_tip_regression(mirror);
        if (TRACK_RING_PHOTO_ENTRY_FALLBACK_MS == 0u)
        {
            slow_approach(mirror, 0);
            slow_approach(mirror, 0xffffffffu - TRACK_STARTUP_US / 2u);
            preview_expiry(mirror);
        }
        if (TRACK_RING_PHOTO_ENTRY_FALLBACK_MS || TRACK_RING_PHOTO_EXIT_FALLBACK_MS)
            timed_fallback(mirror);
        cornerless_exit(mirror);
        exit_opening_rejection(mirror);
    }
    dimension_and_noise_bounds();
    printf("PASS: real photo sequence, mirrored/shifted cornerless exit, wide-band and path rejection, tip-only preview, timed entry/exit and their fallback deadlines, inside following, exit direction, preview timeout, speed-independent durations, rollover and read-only guards; %u sequence frames + 3000 variable-size noise frames.\n", frames);
    return 0;
}
