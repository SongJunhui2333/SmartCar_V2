/* Schematic entrance shaped after the supplied TFT photograph, NOT raw camera replay.
 * Exercise the production extractor and module together, including mirrored scenes. */
#include "track_elements.h"
#include "img_process.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define H 120
#define W 188
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x);exit(1); } } while (0)
enum { ROAD, TIP, CLIPPED_CURVE, STRAIGHT_LOSS, CURVED_OUTER, SHADOW, BORDER_TIP, WHITE, V_ONLY, BOTH, V_EQUAL, V_OVER };
static uint8_t image[H*W], saved[H*W], left[H], mid[H], right[H], old[3*H];
static uint32_t now;
static unsigned frames;

static void frame(int kind, int mirror, int shift)
{
    int x,y,apex=76+shift;
    for(y=0;y<H;++y)
    {
        int l=40,r=120+y/2;
        if(kind==TIP || kind==CURVED_OUTER || kind==SHADOW)
            l=y<apex?-1:40-(y-apex)*2/3;
        if(kind==STRAIGHT_LOSS) l=y<apex?-1:40;
        if(kind==BORDER_TIP) l=y<apex?-1:6-(y-apex)/3;
        if(kind==CLIPPED_CURVE) l=(y-apex)/2;
        if(kind==V_ONLY || kind==V_EQUAL || kind==V_OVER)
            l=y<apex?60:(kind==V_EQUAL?60-TRACK_JUMP_V_PX:kind==V_OVER?59-TRACK_JUMP_V_PX:20);
        if(kind==BOTH) l=y<60?20:y<apex?60:20;
        if(kind==CURVED_OUTER) r=130+(y-76)*(y-76)/70;
        if(r>185)r=185;
        for(x=0;x<W;++x)
        {
            int white=x>l && x<r;
            if(kind==WHITE)white=1;
            if(kind==SHADOW && y<apex && x<37)white=0;
            image[y*W+(mirror?W-1-x:x)]=white?255:0;
        }
    }
    auxiliary_process(image,H,W,128,left,mid,right);
    if(kind==SHADOW)
        for(y=apex-6;y<apex;++y)
            if(mirror)right[y]=W-1;else left[y]=0; /* A lost tracker over black cannot mean an opening. */
    memcpy(saved,image,sizeof(image));
    memcpy(old,left,H);memcpy(old+H,mid,H);memcpy(old+2*H,right,H);
    now+=20000;
    TrackElements_Process(image,H,W,left,mid,right,now,1);
    CHECK(!memcmp(saved,image,sizeof(image)));
    CHECK(!memcmp(old,left,H) && !memcmp(old+H,mid,H) && !memcmp(old+2*H,right,H));
    ++frames;
}

static void start(int mirror)
{
    now=0;TrackElements_Init();frame(ROAD,mirror,0);
    now+=TRACK_STARTUP_US;frame(ROAD,mirror,0);
}

int main(void)
{
#if !TRACK_RING_REQUIRE_AV || !TRACK_RING_GEOM_ENABLE
    printf("SKIP: A/geometry candidate regression requires both features enabled; direct-V behavior is covered by track_elements_test.c.\n");
    return 0;
#else
    int side,kind,i;
    int gate=H*TRACK_JUMP_V_MIN_ROW_PERCENT/100;
    const track_elements_status_t *s=TrackElements_Status();
    for(side=0;side<2;++side)
    {
        start(side);
        for(i=1;i<=TRACK_RING_GEOM_CONFIRM_FRAMES;++i)
        {
            frame(TIP,side,0);
            CHECK(s->entry_geometry_frames==i);
            CHECK(s->entry_geometry_reason=='-');
            CHECK(s->last_jump_type==0);
            CHECK(!s->turn_count); /* Even a confirmed tip cannot turn on its own. */
        }
        CHECK(s->ring_state==TRACK_RING_APPROACH && s->entry_source==2);
        CHECK(s->ring_side==(side?TRACK_SIDE_RIGHT:TRACK_SIDE_LEFT));
        for(i=0;i<8;++i)frame(TIP,side,0);
        CHECK(s->ring_state==TRACK_RING_APPROACH && !s->turn_count);
        CHECK(s->entry_geometry_frames==TRACK_RING_GEOM_CONFIRM_FRAMES);
        /* The V point is apex-1: one row ABOVE the gate must never turn. */
        for(i=0;i<4;++i)frame(V_ONLY,side,gate-76);
        CHECK(s->ring_state==TRACK_RING_APPROACH && !s->turn_count);
        CHECK(s->last_jump_type==0);
        frame(V_ONLY,side,gate+1-76);
        CHECK(s->ring_state==TRACK_RING_APPROACH && !s->turn_count);
        frame(V_ONLY,side,gate+1-76);
        CHECK(s->ring_state==TRACK_RING_ENTER && s->entry_source==2 && s->turn_count==1);
        CHECK(s->last_jump_type==2);
        for(i=0;i<TRACK_RING_ENTRY_CLEAR_FRAMES+1;++i)frame(V_ONLY,side,gate+1-76);
        CHECK(!s->exit_armed); /* The actual triggering V must disappear first. */
        for(i=0;i<TRACK_RING_ENTRY_CLEAR_FRAMES;++i)frame(ROAD,side,0);
        CHECK(s->exit_armed);

        /* Both A and high V in EVERY frame: preserve A, suppress premature V. */
        start(side);
        for(i=0;i<6;++i)frame(BOTH,side,gate-76);
        CHECK(s->ring_state==TRACK_RING_APPROACH && s->entry_source==1 && !s->turn_count);
        CHECK(s->last_jump_type==1);
        frame(BOTH,side,gate+1-76);
        CHECK(!s->turn_count);
        frame(BOTH,side,gate+1-76);
        CHECK(s->ring_state==TRACK_RING_ENTER && s->entry_source==1 && s->turn_count==1);

        start(side);
        for(i=0;i<TRACK_RING_GEOM_CONFIRM_FRAMES;++i)frame(TIP,side,i*2);
        CHECK(s->ring_state==TRACK_RING_APPROACH && !s->turn_count);
        for(i=0;i<4;++i)frame(V_EQUAL,side,gate+1-76);
        CHECK(!s->turn_count); /* Threshold is strict >20, not >=20. */
        frame(V_OVER,side,gate+1-76);frame(V_OVER,side,gate+1-76);
        CHECK(s->ring_state==TRACK_RING_ENTER && s->turn_count==1);

        for(kind=CLIPPED_CURVE;kind<=WHITE;++kind)
        {
            start(side);
            for(i=0;i<12;++i)frame(kind,side,0);
            CHECK(!s->turn_count && s->ring_state!=TRACK_RING_APPROACH);
            CHECK(!s->entry_geometry_frames);
        }
        start(side);
        for(i=0;i<12;++i)
        {
            frame(TIP,side,0);frame(ROAD,side,0);
            CHECK(!s->turn_count);
            CHECK(s->ring_state==TRACK_RING_NORMAL && !s->entry_source);
        }
        start(side);frame(TIP,side,0);frame(TIP,side,0);
        for(i=0;i<4;++i)frame(V_ONLY,side,gate+1-76);
        CHECK(!s->turn_count); /* Partial geometry cannot arm V. */
        start(side);
        for(i=0;i<12;++i)frame(TIP,side,i%2?12:0);
        CHECK(!s->turn_count && s->ring_state==TRACK_RING_NORMAL);
        start(side);
        for(i=0;i<TRACK_RING_GEOM_CONFIRM_FRAMES;++i)frame(TIP,side,0);
        now+=TRACK_RING_APPROACH_TIMEOUT_MS*1000u;
        frame(ROAD,side,0);frame(ROAD,side,0);
        frame(V_ONLY,side,gate+1-76);frame(V_ONLY,side,gate+1-76);
        CHECK(!s->turn_count); /* Geometry cannot keep renewing the V waiting timeout. */
        start(side);frame(TIP,side,0);frame(TIP,side,0);
        TrackElements_Process(image,H,W,left,mid,right,now+1,0);
        CHECK(s->entry_source==0 && !s->entry_geometry_frames && !s->turn_count);
        frame(TIP,side,0);CHECK(!s->turn_count);
    }
    printf("PASS: mirrored geometric A candidates wait for lower V, exact V row/amplitude boundaries, simultaneous A+high V, 2-frame V, position continuity, timeout/restart, curve/shadow rejection, actual V disappearance, read-only inputs; %u frames.\n",frames);
    return 0;
#endif
}
