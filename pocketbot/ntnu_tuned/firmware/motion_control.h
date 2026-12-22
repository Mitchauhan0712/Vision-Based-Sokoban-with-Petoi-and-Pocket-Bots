#ifndef POCKETBOT_MOTION_CONTROL_H
#define POCKETBOT_MOTION_CONTROL_H
/* Production V2, A calibration: shared by normal and boundary routes. */
static NavResult test_stop(NavResult r) {drive(0,0);return r;}

/* V2: use the falling shoulder of the actual detected crossbar as
 * a repeatable reference; preserve nominal 270ms unless observed.
 * Limit longitudinal correction to +/-30ms. */
static NavResult adaptive_center(const AdaptiveModel *m)
{
    uint32_t start=clockMillis(), target=270;
    uint8_t s[3], low=0, found=0;
    uint16_t exit_level=m->threshold-5;
    drive(CENTER_SPEED,CENTER_SPEED);
    for(uint16_t i=0;i<200;++i){
        if(stop_requested()) return test_stop(NAV_ABORTED);
        read_darkness(s);
        if(stop_requested()) return test_stop(NAV_ABORTED);
        uint32_t elapsed=clockMillis()-start;
        if(!found){
            if(darkness_sum(s)<exit_level) ++low;else low=0;
            if(low>=2 && elapsed<=270){
                target=clamp(elapsed+120UL,240UL,300UL);
                found=1;
            }
        }
        if(elapsed>=target) return test_stop(NAV_OK);
    }
    return test_stop(NAV_JUNCTION_TIMEOUT);
}
static NavResult position_edge(const AdaptiveModel *m)
{
    if(!valid_model(m)) return NAV_TEACH_INVALID;
    if(stop_requested()) return NAV_ABORTED;
    uint8_t s[3],stable=0,retrying=0;
    /* CHANGED (not NTNU): a crossing on the border has one side arm and is less dark. There half-way between line and
     * threshold is enough, but two sensors must see black, so that an ordinary stripe under one sensor does not count. */
    uint8_t along=(current_boundary_flags&BOUNDARY_ALONG)!=0;
    uint16_t threshold=along?m->line+(m->threshold-m->line)/2U:m->threshold;
    uint32_t start=clockMillis();
    /* Only the upper window changes. Keep the learned arrival_ms,
     * lower limit, crossing threshold, two samples, and V2 center. */
    uint32_t normal_end=(uint32_t)m->arrival_ms*150UL/100UL;
    uint32_t hard_end=normal_end+200UL;
    PDState pd={0,0,start};
    drive(FOLLOW_SPEED,FOLLOW_SPEED);
    for(uint16_t n=0;n<TEACH_MAX_SAMPLES;++n){
        if(stop_requested()) return test_stop(NAV_ABORTED);
        if(clockMillis()-start>=hard_end) return test_stop(NAV_JUNCTION_TIMEOUT);
        read_darkness(s);
        if(stop_requested()) return test_stop(NAV_ABORTED);
        uint32_t now=clockMillis(),elapsed=now-start;
        if(elapsed>hard_end) return test_stop(NAV_JUNCTION_TIMEOUT);
        if(elapsed>=normal_end && !retrying){
            retrying=1;
            serialTX("JUNCTION RETRY 200ms\r\n");
        }
        /* The original adaptive_crossing hard-codes 1.30T; use the
         * identical two-consecutive-sample rule with this extended window. */
        uint8_t dark=(s[0]>=LINE_DARK)+(s[1]>=LINE_DARK)+(s[2]>=LINE_DARK);
        if(elapsed>=window_start(m) && darkness_sum(s)>=threshold && (!along || dark>=2)){
            if(++stable>=2)return adaptive_center(m);
        }else stable=0;
        /* CHANGED (not NTNU): on the border the robot can drive beside the one-armed crossing without seeing it. At the learned
         * arrival time it counts as reached, but only if the line was seen just now. */
        if(along && elapsed>=m->arrival_ms && now-pd.last_line<=150UL)return adaptive_center(m);
        if(elapsed>=hard_end)return test_stop(NAV_JUNCTION_TIMEOUT);
        NavResult r=pd_follow(&pd,s,now);
        if(r!=NAV_OK) return test_stop(r); /* no blind retry after line loss */
    }
    return test_stop(NAV_JUNCTION_TIMEOUT);
}

#include "boundary_control.h"

#endif
