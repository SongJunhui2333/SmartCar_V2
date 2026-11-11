/* Synthetic regressions for the production extractor and continuous ring module. */
#include "track_elements.h"
#include "img_process.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define H 120
#define W 188
#define CHECK(x) do { if(!(x)) { fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x);exit(1); } } while(0)
static uint8_t image[H*W], saved[H*W], left[H], mid[H], right[H], old[3*H];
static uint32_t now;
static unsigned frames;
enum { ROAD, V_ENTRY, OPEN_EXIT, WHITE, FORK, STRAIGHT_ROAD, BROKEN_CORNER, SHORT_GAP, TWO_GAPS, LONG_GAP, MOVED_ENTRY, OPPOSITE_ENTRY, FORK_WRONG_RAW, A_ENTRY };
static void frame(unsigned kind,int mirror,uint32_t delta)
{
    int x,y;
    for(y=0;y<H;++y)
    {
        int l=60,r=130;
        if(kind==V_ENTRY) { l=y<80?90:30;r=157; }
        if(kind==A_ENTRY) { l=y<60?30:90;r=157; }
        if(kind==OPEN_EXIT || kind==BROKEN_CORNER || kind==SHORT_GAP || kind==TWO_GAPS || kind==LONG_GAP) { l=20;r=140+abs(y-70);if(r>185)r=185; }
        if(kind==STRAIGHT_ROAD) {l=90;r=160;}
        if(kind==MOVED_ENTRY) {l=y<100?90:30;r=157;}
        if(kind==OPPOSITE_ENTRY) {l=30;r=y<80?97:157;}
        for(x=0;x<W;++x)
        {
            int white=x>l && x<r;
            if(kind==WHITE) white=1;
            if(kind==FORK || kind==FORK_WRONG_RAW)
                white=y>=105?(x>100 && x<140):y>=95?(x>20 && x<150):
                      ((x>20 && x<70)||(x>90 && x<150));
            if((kind==SHORT_GAP && y==110) || (kind==TWO_GAPS && y>=109 && y<=110) ||
               (kind==LONG_GAP && y>=109 && y<=111)) white=0;
            image[y*W+(mirror?W-1-x:x)]=white?255:0;
        }
    }
    auxiliary_process(image,H,W,128,left,mid,right);
    if(kind==BROKEN_CORNER) { if(mirror)left[65]=0;else right[65]=W-1; }
    if(kind==FORK_WRONG_RAW)
        for(y=60;y<95;++y)
        { /* Both are real white branches; simulate raw scan selecting the returning one. */
            left[y]=mirror?W-1-70:20;right[y]=mirror?W-1-20:70;mid[y]=(left[y]+right[y])/2;
        }
    memcpy(saved,image,sizeof(image));memcpy(old,left,H);memcpy(old+H,mid,H);memcpy(old+2*H,right,H);
    now+=delta;
    TrackElements_Process(image,H,W,left,mid,right,now,1);
    CHECK(!memcmp(saved,image,sizeof(image)));
    CHECK(!memcmp(old,left,H) && !memcmp(old+H,mid,H) && !memcmp(old+2*H,right,H));
    ++frames;
}
static void enter(int mirror,uint32_t start)
{
    now=start;TrackElements_Init();frame(ROAD,mirror,0);
    frame(ROAD,mirror,TRACK_STARTUP_US+1u);
#if TRACK_RING_REQUIRE_AV
    frame(A_ENTRY,mirror,20000);frame(A_ENTRY,mirror,20000);
    CHECK(TrackElements_Status()->ring_state==TRACK_RING_APPROACH && !TrackElements_Status()->turn_count);
#endif
    frame(V_ENTRY,mirror,20000);frame(V_ENTRY,mirror,20000);
    CHECK(TrackElements_Status()->ring_state==TRACK_RING_ENTER);
    CHECK(TrackElements_Status()->ring_side==(mirror?TRACK_SIDE_RIGHT:TRACK_SIDE_LEFT));
}
static void lifecycle(int mirror,uint32_t start)
{
    unsigned i;
    uint32_t began,exit_at;
    enter(mirror,start);began=now;
    for(i=0;i<TRACK_RING_ENTRY_CLEAR_FRAMES;++i)frame(OPEN_EXIT,mirror,20000);
    CHECK(TrackElements_Status()->exit_armed);
    CHECK(TrackElements_Status()->ring_state==TRACK_RING_ENTER); /* No early timed release. */
    CHECK(TrackElements_Status()->exit_block_reason=='T');
    frame(WHITE,mirror,TRACK_RING_TURN_MS*1000u-(uint32_t)(now-began));
    CHECK(TrackElements_Status()->ring_state==TRACK_RING_ENTER);
    for(i=0;i<TRACK_RING_EXIT_CONFIRM_FRAMES+1u;++i)frame(BROKEN_CORNER,mirror,20000);
    CHECK(TrackElements_Status()->exit_votes==0); /* Missing edge is not a corner. */
    CHECK(TrackElements_Status()->exit_block_reason=='C');
    for(i=1;i<TRACK_RING_EXIT_CONFIRM_FRAMES;++i)
    { frame(OPEN_EXIT,mirror,20000);CHECK(TrackElements_Status()->ring_state==TRACK_RING_ENTER); }
    frame(OPEN_EXIT,mirror,20000);exit_at=now;
    CHECK(TrackElements_Status()->ring_state==TRACK_RING_EXIT);
    CHECK(TrackElements_Status()->exit_corner_row>=65 && TrackElements_Status()->exit_corner_row<=75);
    CHECK(mirror?TrackElements_Status()->exit_guide_mid<W/2:TrackElements_Status()->exit_guide_mid>W/2);
    frame(OPEN_EXIT,mirror,TRACK_RING_EXIT_HOLD_MS*1000u-1u);
    CHECK(TrackElements_Status()->ring_state==TRACK_RING_EXIT);
    frame(OPEN_EXIT,mirror,1u);
    CHECK((uint32_t)(now-exit_at)==TRACK_RING_EXIT_HOLD_MS*1000u);
    CHECK(TrackElements_Status()->ring_state==TRACK_RING_GUIDE);
    for(i=0;i<TRACK_RING_RECOVER_FRAMES+1u;++i)frame(FORK_WRONG_RAW,mirror,20000);
    CHECK(TrackElements_Status()->ring_state==TRACK_RING_GUIDE); /* Don't hand back to wrong raw branch. */
    CHECK(TrackElements_Status()->exit_guide_valid);
    CHECK(mirror?TrackElements_Status()->exit_guide_mid<W/2:TrackElements_Status()->exit_guide_mid>W/2);
    CHECK(mirror?mid[70]>W/2:mid[70]<W/2); /* Raw extractor takes opposite branch in this scene. */
    for(i=0;i<TRACK_RING_RECOVER_FRAMES+1u;++i)
        frame(STRAIGHT_ROAD,mirror,TRACK_RING_BLEND_MS*1000u/TRACK_RING_RECOVER_FRAMES+1u);
    CHECK(TrackElements_Status()->ring_state==TRACK_RING_NORMAL);
    CHECK(TrackElements_Status()->ring_side==TRACK_SIDE_NONE);
    CHECK(TrackElements_Status()->turn_count==1 && !TrackElements_Status()->stop_requested);
}
static void guard_and_timeout(int mirror)
{
    unsigned i;
    enter(mirror,0);
    for(i=0;i<3;++i)frame(V_ENTRY,mirror,TRACK_RING_TURN_MS*1000u/2u);
    CHECK(!TrackElements_Status()->exit_armed);
    CHECK(TrackElements_Status()->ring_state==TRACK_RING_ENTER);
    CHECK(TrackElements_Status()->exit_block_reason=='A');
    for(i=0;i<3;++i)frame(WHITE,mirror,20000);
    CHECK(TrackElements_Status()->ring_state==TRACK_RING_ENTER);
    CHECK(TrackElements_Status()->exit_votes==0);
    TrackElements_Tick(now+TRACK_RING_TIMEOUT_MS*1000u,1); /* No camera frames needed to stop. */
    CHECK(TrackElements_Status()->stop_requested && TrackElements_Status()->ring_timeouts==1);
    CHECK(TrackElements_Status()->ring_state==TRACK_RING_NORMAL);
    TrackElements_Tick(now+TRACK_RING_TIMEOUT_MS*2000u,1);
    CHECK(TrackElements_Status()->ring_timeouts==1);
    TrackElements_Tick(now,0);
    frame(ROAD,mirror,20000);
    CHECK(!TrackElements_Status()->stop_requested && !TrackElements_Status()->turn_count);
}
static void tolerate_gaps_and_forks(int mirror)
{
    unsigned kind,i;
    for(kind=SHORT_GAP;kind<=TWO_GAPS;++kind)
    {
        enter(mirror,0);
        for(i=0;i<TRACK_RING_ENTRY_CLEAR_FRAMES;++i)frame(ROAD,mirror,20000);
        for(i=0;i<TRACK_RING_EXIT_CONFIRM_FRAMES;++i)
            frame(kind,mirror,i?20000:TRACK_RING_TURN_MS*1000u);
        CHECK(TrackElements_Status()->ring_state==TRACK_RING_EXIT);
        CHECK(TrackElements_Status()->exit_path_valid && TrackElements_Status()->exit_opening);
        CHECK(TrackElements_Status()->exit_block_reason=='-');
    }
    enter(mirror,0);
    for(i=0;i<TRACK_RING_ENTRY_CLEAR_FRAMES;++i)frame(ROAD,mirror,20000);
    for(i=0;i<TRACK_RING_EXIT_CONFIRM_FRAMES+1u;++i)
        frame(LONG_GAP,mirror,i?20000:TRACK_RING_TURN_MS*1000u);
    CHECK(TrackElements_Status()->ring_state==TRACK_RING_ENTER);
    CHECK(TrackElements_Status()->exit_block_reason=='P' && !TrackElements_Status()->exit_votes);
    for(i=0;i<TRACK_RING_EXIT_CONFIRM_FRAMES;++i)frame(FORK,mirror,20000);
    CHECK(TrackElements_Status()->ring_state==TRACK_RING_EXIT);
    CHECK(!TrackElements_Status()->exit_corner_row && (TrackElements_Status()->exit_opening&1u));
    CHECK(mirror?TrackElements_Status()->exit_guide_mid<W/2:TrackElements_Status()->exit_guide_mid>W/2);
}
static void entry_identity(int mirror)
{
    unsigned i,kind;
    for(kind=MOVED_ENTRY;kind<=OPPOSITE_ENTRY;++kind)
    {
        enter(mirror,0);
        for(i=0;i<TRACK_RING_ENTRY_CLEAR_FRAMES;++i)
            frame(kind,mirror,i?20000:TRACK_RING_TURN_MS*1000u);
        CHECK(TrackElements_Status()->exit_armed); /* Other/moved jumps no longer mean entrance remains. */
        CHECK(TrackElements_Status()->ring_side==(mirror?TRACK_SIDE_RIGHT:TRACK_SIDE_LEFT));
        for(i=0;i<TRACK_RING_EXIT_CONFIRM_FRAMES;++i)frame(OPEN_EXIT,mirror,20000);
        CHECK(TrackElements_Status()->ring_state==TRACK_RING_EXIT);
    }
}
static void speed_scaled_gates(unsigned speed)
{
    unsigned i;
    uint32_t started,required=TRACK_RING_TURN_MS*1000u*TRACK_RING_REFERENCE_SPEED/speed;
    uint32_t hold=TRACK_RING_EXIT_HOLD_MS*1000u*TRACK_RING_REFERENCE_SPEED/speed;
    enter(0,0);started=now;TrackElements_SetSpeed((float)speed);
    for(i=0;i<TRACK_RING_ENTRY_CLEAR_FRAMES;++i)frame(ROAD,0,20000);
    if(speed<TRACK_RING_REFERENCE_SPEED)
    {
        frame(OPEN_EXIT,0,TRACK_RING_TURN_MS*1000u-(uint32_t)(now-started));
        CHECK(TrackElements_Status()->exit_block_reason=='T');
        CHECK(TrackElements_Status()->ring_state==TRACK_RING_ENTER);
    }
    frame(OPEN_EXIT,0,required-(uint32_t)(now-started)-1u);
    CHECK(TrackElements_Status()->exit_block_reason=='T');
    frame(OPEN_EXIT,0,1u);
    CHECK(TrackElements_Status()->exit_votes==1);
    for(i=1;i<TRACK_RING_EXIT_CONFIRM_FRAMES;++i)frame(OPEN_EXIT,0,20000);
    CHECK(TrackElements_Status()->ring_state==TRACK_RING_EXIT);
    CHECK(TrackElements_Status()->ring_travel_counts>=TRACK_RING_REFERENCE_SPEED*TRACK_RING_TURN_MS/10u);
    frame(OPEN_EXIT,0,hold-1u);CHECK(TrackElements_Status()->ring_state==TRACK_RING_EXIT);
    frame(OPEN_EXIT,0,1u);CHECK(TrackElements_Status()->ring_state==TRACK_RING_GUIDE);
}
static void stopped_motion_cannot_pass_distance_gate(void)
{
    unsigned i;
    enter(0,0);TrackElements_SetSpeed(0.0f);
    for(i=0;i<TRACK_RING_ENTRY_CLEAR_FRAMES;++i)frame(ROAD,0,20000);
    frame(OPEN_EXIT,0,TRACK_RING_TURN_MS*1000u);
    CHECK(TrackElements_Status()->exit_block_reason=='T');
    CHECK(TrackElements_Status()->ring_travel_counts==0);
    CHECK(TrackElements_Status()->ring_state==TRACK_RING_ENTER);
    TrackElements_Tick(now+TRACK_RING_TIMEOUT_MS*1000u,1);
    CHECK(TrackElements_Status()->stop_requested && TrackElements_Status()->ring_timeouts==1);
}
int main(void)
{
    lifecycle(0,0);lifecycle(1,0);
    lifecycle(0,0xffffffffu-TRACK_STARTUP_US/2u);lifecycle(1,0xffffffffu-TRACK_STARTUP_US/2u);
    guard_and_timeout(0);guard_and_timeout(1);
    tolerate_gaps_and_forks(0);tolerate_gaps_and_forks(1);
    entry_identity(0);entry_identity(1);
    speed_scaled_gates(20);speed_scaled_gates(40);speed_scaled_gates(60);
    stopped_motion_cannot_pass_distance_gate();
    printf("PASS: real extractor + ring lifecycle, motion-scaled 20/40/60 speed gates, short gaps/long-gap rejection, fork without corner, entry identity, forward continuation, wrong raw branch rejection, recovery, timeout without frames, rollover, read-only inputs; %u frames.\n",frames);
    return 0;
}
