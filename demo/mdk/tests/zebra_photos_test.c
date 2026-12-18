/* Replay the supplied stopping image through production scanning and detection. */
#include "track_elements.h"
#include "img_process.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define H 120
#define W 188
#define CHECK(condition) do { if (!(condition)) { \
    const track_elements_status_t *s = TrackElements_Status(); \
    fprintf(stderr, "FAIL %d: %s count=%u present=%u blocked=%u transitions=%u stop=%u\n", \
            __LINE__, #condition, s->zebra_count, s->zebra_present, s->zebra_blocked, \
            s->zebra_transitions, s->stop_requested); exit(1); \
} } while (0)

static uint8_t photo[H * W], road[H * W], variant[H * W];
static uint8_t ring_photos[2][H * W];
static uint8_t guarded[H * W + 2], left[H + 2], mid[H + 2], right[H + 2];
static uint8_t saved[H * W], saved_lines[H * 3];
static uint32_t now;
static unsigned frames;

static void load_photo(const char *path, uint8_t *pixels)
{
    char header[128];
    FILE *file = fopen(path, "rb");
    CHECK(file);
    CHECK(fgets(header, sizeof(header), file) && !strcmp(header, "P5\n"));
    CHECK(fgets(header, sizeof(header), file) && !strcmp(header, "188 120\n"));
    CHECK(fgets(header, sizeof(header), file) && !strcmp(header, "255\n"));
    CHECK(fread(pixels, 1, H * W, file) == H * W);
    fclose(file);
}

static void frame(const uint8_t *pixels, int running)
{
    memcpy(guarded + 1, pixels, H * W);
    guarded[0] = guarded[H * W + 1] = 0xa5;
    left[0] = left[H + 1] = mid[0] = mid[H + 1] = right[0] = right[H + 1] = 0xa5;
    auxiliary_process(guarded + 1, H, W, 128, left + 1, mid + 1, right + 1);
    memcpy(saved, guarded + 1, sizeof(saved));
    memcpy(saved_lines, left + 1, H);
    memcpy(saved_lines + H, mid + 1, H);
    memcpy(saved_lines + H * 2, right + 1, H);
    now += 20000u;
    TrackElements_Process(guarded + 1, H, W, left + 1, mid + 1, right + 1, now, (uint8_t)running);
    CHECK(!memcmp(saved, guarded + 1, sizeof(saved)));
    CHECK(!memcmp(saved_lines, left + 1, H));
    CHECK(!memcmp(saved_lines + H, mid + 1, H));
    CHECK(!memcmp(saved_lines + H * 2, right + 1, H));
    CHECK(guarded[0] == 0xa5 && guarded[H * W + 1] == 0xa5);
    CHECK(left[0] == 0xa5 && left[H + 1] == 0xa5 && mid[0] == 0xa5 &&
          mid[H + 1] == 0xa5 && right[0] == 0xa5 && right[H + 1] == 0xa5);
    ++frames;
}

static void begin(uint32_t start, int warm)
{
    TrackElements_Init();
    now = start;
    if (warm)
        for (int i = 0; i < 4; ++i) frame(road, 1);
}

static void confirm_stop(const uint8_t *pixels)
{
    for (int i = 1; i <= TRACK_ZEBRA_CONFIRM_FRAMES; ++i)
    {
        frame(pixels, 1);
        CHECK(TrackElements_Status()->zebra_blocked);
        CHECK(TrackElements_Status()->zebra_count == (i == TRACK_ZEBRA_CONFIRM_FRAMES));
        const int stop_now = i == TRACK_ZEBRA_CONFIRM_FRAMES &&
            !(TRACK_RING_PHOTO_ENABLE && TRACK_ZEBRA_STOP_AFTER_RING);
        CHECK(TrackElements_Status()->stop_requested == stop_now);
        CHECK(TrackElements_Status()->zebra_stop_requested == stop_now);
    }
    CHECK(TrackElements_Status()->zebra_present);
}

static void reject(const uint8_t *pixels)
{
    begin(0, 1);
    for (int i = 0; i < 8; ++i)
    {
        frame(pixels, 1);
        CHECK(!TrackElements_Status()->zebra_blocked);
        CHECK(!TrackElements_Status()->zebra_count && !TrackElements_Status()->stop_requested);
    }
}

static void photo_variants(void)
{
    for (int warm = 0; warm <= 1; ++warm)
        for (int mirror = 0; mirror <= 1; ++mirror)
            for (int dy = -12; dy <= 12; dy += 12)
                for (int dx = -18; dx <= 18; dx += 18)
                {
                    for (int y = 0; y < H; ++y)
                        for (int x = 0; x < W; ++x)
                        {
                            int sx = x - dx, sy = y - dy;
                            if (sx < 0) sx = 0;
                            if (sx >= W) sx = W - 1;
                            if (sy < 0) sy = 0;
                            if (sy >= H) sy = H - 1;
                            variant[y * W + x] = photo[sy * W + (mirror ? W - 1 - sx : sx)];
                        }
                    begin(warm ? 0xffff0000u : 0, warm);
                    confirm_stop(variant);
                }
    /* A missing bar and a damaged row still leave a multi-row stripe band. */
    memcpy(variant, photo, sizeof(variant));
    for (int y = 73; y <= 90; ++y)
        memset(variant + y * W + 91, 255, 8);
    memset(variant + 82 * W + 44, 255, 99);
    begin(0, 1);
    confirm_stop(variant);
}

static void confirmation_and_restart(void)
{
    begin(0, 1);
    for (int i = 1; i < TRACK_ZEBRA_CONFIRM_FRAMES; ++i) frame(photo, 1);
    frame(road, 1);
    CHECK(!TrackElements_Status()->zebra_blocked && !TrackElements_Status()->zebra_count);
    confirm_stop(photo);
    for (int i = 0; i < 40; ++i) frame(photo, 1);
    CHECK(TrackElements_Status()->zebra_count == 1);
    frame(photo, 0);
    CHECK(TrackElements_Status()->zebra_count == 1);
    CHECK(TrackElements_Status()->stop_requested == !(TRACK_RING_PHOTO_ENABLE && TRACK_ZEBRA_STOP_AFTER_RING));
    frame(road, 1);
    CHECK(!TrackElements_Status()->zebra_count && !TrackElements_Status()->stop_requested);
    confirm_stop(photo);
}

static void enter_ring(int mirror, int fallback)
{
    for (int image = 0; image < 2; ++image)
    {
        if (image && fallback)
        {
            TrackElements_SetEncoderTotal((int64_t)TRACK_RING_PHOTO_ENTRY_FALLBACK_COUNTS * 2);
            TrackElements_Tick(++now, 1);
        }
        else
        {
            for (int y = 0; y < H; ++y)
                for (int x = 0; x < W; ++x)
                    variant[y * W + x] = ring_photos[image][y * W + (mirror ? W - 1 - x : x)];
            for (int i = 0; i < (image ? TRACK_RING_PHOTO_ENTRY_FRAMES : TRACK_RING_PHOTO_PREVIEW_FRAMES); ++i)
                frame(variant, 1);
        }
        CHECK(TrackElements_Status()->ring_state == (image ? TRACK_RING_ENTER : TRACK_RING_APPROACH));
        CHECK(!TrackElements_Status()->stop_requested);
    }
    CHECK(TrackElements_Status()->ring_side == (mirror ? TRACK_SIDE_RIGHT : TRACK_SIDE_LEFT));
}

static void after_zebra_ring_stop(void)
{
    if (!(TRACK_RING_PHOTO_ENABLE && TRACK_ZEBRA_STOP_AFTER_RING)) return;
    for (int mirror = 0; mirror < 2; ++mirror)
    {
        begin(0, 1);
        TrackElements_SetEncoderTotal(0);
        confirm_stop(photo);
        now += TRACK_STARTUP_US;
        for (int i = 0; i < TRACK_ZEBRA_CLEAR_FRAMES; ++i) frame(road, 1);
        CHECK(TrackElements_Status()->zebra_count == 1 && !TrackElements_Status()->stop_requested);
        enter_ring(mirror, mirror && TRACK_RING_PHOTO_ENTRY_FALLBACK_COUNTS != 0u);
        const uint32_t entered = now;
        TrackElements_Tick(entered + TRACK_RING_PHOTO_ENTRY_TURN_MS * 1000u - 1u, 1);
        CHECK(TrackElements_Status()->ring_state == TRACK_RING_ENTER);
        CHECK(!TrackElements_Status()->stop_requested);
        TrackElements_Tick(entered + TRACK_RING_PHOTO_ENTRY_TURN_MS * 1000u, 1);
        CHECK(TrackElements_Status()->ring_state == TRACK_RING_INSIDE);
        CHECK(TrackElements_Status()->stop_requested && TrackElements_Status()->zebra_stop_requested);
        TrackElements_Tick(entered + TRACK_RING_PHOTO_ENTRY_TURN_MS * 1000u + 1000u, 0);
        CHECK(TrackElements_Status()->stop_requested && TrackElements_Status()->zebra_stop_requested);

        /* A fresh run must forget the previous stripe and pending stop. */
        begin(0, 1);
        TrackElements_SetEncoderTotal(0);
        now += TRACK_STARTUP_US;
        frame(road, 1);
        CHECK(!TrackElements_Status()->zebra_count);
        enter_ring(mirror, 0);
        now += TRACK_RING_PHOTO_ENTRY_TURN_MS * 1000u;
        TrackElements_Tick(now, 1);
        CHECK(TrackElements_Status()->ring_state == TRACK_RING_INSIDE);
        CHECK(!TrackElements_Status()->stop_requested);
        /* A zebra first seen while already inside must arm only a subsequent entry. */
        confirm_stop(photo);
        CHECK(TrackElements_Status()->ring_state == TRACK_RING_INSIDE);
        CHECK(!TrackElements_Status()->stop_requested);
        TrackElements_FinishTurn(now);
        now += TRACK_RING_COOLDOWN_US;
        for (int i = 0; i < TRACK_ZEBRA_CLEAR_FRAMES + TRACK_EVENT_FRAMES; ++i) frame(road, 1);
        enter_ring(mirror, 0);
        /* A real camera frame at the entry deadline also triggers the stop. */
        now += TRACK_RING_PHOTO_ENTRY_TURN_MS * 1000u - 20000u;
        frame(road, 1);
        CHECK(TrackElements_Status()->stop_requested && TrackElements_Status()->zebra_stop_requested);
    }
}

static void noise_rejection(void)
{
    /* Fewer than the required consecutive rows cannot trigger parking. */
    for (int height = 1; height <= TRACK_ZEBRA_MIN_ROWS; ++height)
    {
        memcpy(variant, road, sizeof(variant));
        for (int y = 75; y < 75 + height; ++y)
            for (int x = 45; x < 144; ++x) variant[y * W + x] = (x / 5) % 2 ? 255 : 0;
        if (height < TRACK_ZEBRA_MIN_ROWS) reject(variant);
        else
        {
            begin(0, 1);
            confirm_stop(variant);
        }
    }
    memcpy(variant, road, sizeof(variant));
    for (int y = 60; y < 110; ++y)
        for (int x = 45; x < 144; ++x) variant[y * W + x] = x % 4 ? 255 : 0;
    reject(variant); /* One-pixel noise fails the two-pixel edge requirement. */
    memcpy(variant, road, sizeof(variant));
    for (int y = 60; y < 110; ++y)
        for (int x = 0; x < W; ++x)
            if (x < 35 || x > 153) variant[y * W + x] = (x / 4) % 2 ? 255 : 0;
    reject(variant); /* Roadside stripes remain outside the road ROI. */
    memcpy(variant, road, sizeof(variant));
    for (int y = 20; y < 45; ++y)
        for (int x = 45; x < 144; ++x) variant[y * W + x] = (x / 5) % 2 ? 255 : 0;
    reject(variant); /* Distant background is outside the stopping scan band. */
    reject(road);
    memset(variant, 255, sizeof(variant));
    reject(variant);
    memset(variant, 0, sizeof(variant));
    reject(variant);
}

int main(int argc, char **argv)
{
    CHECK(argc == 3);
    CHECK(TRACK_ZEBRA_ENABLE == 1 && TRACK_ZEBRA_STOP_COUNT == 1);
    load_photo(argv[1], photo);
    for (int y = 0; y < H; ++y)
        for (int x = 0; x < W; ++x) road[y * W + x] = x > 44 && x < 144 ? 255 : 0;
    for (int i = 0; i < 2; ++i)
    {
        char path[1024];
        snprintf(path, sizeof(path), "%s/camera_%d.pgm", argv[2], i + 1);
        load_photo(path, ring_photos[i]);
    }
    photo_variants();
    confirmation_and_restart();
    after_zebra_ring_stop();
    noise_rejection();
    for (int i = 1; i <= 3; ++i)
    {
        char path[1024];
        snprintf(path, sizeof(path), "%s/camera_%d.pgm", argv[2], i);
        load_photo(path, variant);
        reject(variant);
    }
    printf("PASS: real zebra photo, shifted/mirrored frames, cold/warm ROI, damaged stripes, confirmation, zebra-armed ring-entry stop, restart, noise/ring-photo rejection and read-only bounds; %u frames.\n", frames);
    return 0;
}
