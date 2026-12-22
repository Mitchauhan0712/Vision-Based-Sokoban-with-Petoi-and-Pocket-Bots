#ifndef BOUNDARY_CONTROL_H
#define BOUNDARY_CONTROL_H
/* Safe terminal approach experimental: geometry describes the planned node,
 * not measured pose. Do not blindly extend beyond an outward-facing node. */
#define BOUNDARY_SPEED 16
static uint16_t boundary_threshold(const AdaptiveModel *m)
{
    uint16_t limit=m->threshold*90U/100U;
    uint16_t floor=m->line+5U;
    if(limit<floor)limit=floor;
    if(limit>m->threshold)limit=m->threshold;
    return limit;
}
static NavResult boundary_slow_follow(PDState *pd,const uint8_t s[3],uint32_t now)
{
    if(on_line(s)){
        pd->last_line=now;
        if(steering_pause(s)){
            pd->last_error=0;pd->correction=0;
            drive(BOUNDARY_SPEED,BOUNDARY_SPEED);
        }else{
            uint16_t sum=darkness_sum(s);
            int16_t error=(int16_t)(100L*((int16_t)s[2]-s[0])/sum);
            int16_t c=(25*error+10*(error-pd->last_error))/100;
            pd->last_error=error;
            pd->correction=clamp(c,-7,7); /* CHANGED (not NTNU): was 8, which stopped one wheel */
            int8_t mag=pd->correction<0?-pd->correction:pd->correction;
            int8_t base=BOUNDARY_SPEED-mag;
            drive(base+pd->correction,base-pd->correction);
        }
        return NAV_OK;
    }
    if(now-pd->last_line>=MAX_GAP_MS)return NAV_LINE_LOST;
    int8_t c=clamp(pd->correction,-GAP_STEERING_LIMIT,GAP_STEERING_LIMIT);
    drive(14+c,14-c);
    return NAV_OK;
}
static NavResult boundary_edge(const AdaptiveModel *m)
{
    if(!valid_model(m))return NAV_TEACH_INVALID;
    if(stop_requested())return NAV_ABORTED;
    uint32_t start=clockMillis(),last=start,scaled=0;
    uint32_t slow_at=(uint32_t)m->arrival_ms*70UL/100UL;
    uint32_t deadline=window_end(m); /* restore 1.30T at terminal, no 200ms retry */
    uint32_t wall_cap=deadline*FOLLOW_SPEED/BOUNDARY_SPEED+100UL;
    uint16_t threshold=boundary_threshold(m);
    uint8_t speed=FOLLOW_SPEED,s[3],stable=0;
    PDState pd={0,0,start};
    drive(FOLLOW_SPEED,FOLLOW_SPEED);
    for(uint16_t n=0;n<TEACH_MAX_SAMPLES;++n){
        if(stop_requested())return test_stop(NAV_ABORTED);
        if(clockMillis()-start>=wall_cap)return test_stop(NAV_JUNCTION_TIMEOUT);
        read_darkness(s);
        if(stop_requested())return test_stop(NAV_ABORTED);
        uint32_t now=clockMillis();
        scaled+=(now-last)*speed;last=now;
        uint32_t equivalent=scaled/FOLLOW_SPEED;
        if(equivalent>deadline || now-start>=wall_cap)return test_stop(NAV_JUNCTION_TIMEOUT);
        /* Distinguish a crossbar from a single dark sensor on a straight stripe. */
        uint8_t dark=(s[0]>=LINE_DARK)+(s[1]>=LINE_DARK)+(s[2]>=LINE_DARK);
        if(equivalent>=window_start(m) && dark>=2 && darkness_sum(s)>=threshold){
            if(++stable>=2)return adaptive_center(m); /* exactly the ordinary V2 center routine */
        }else stable=0;
        if(equivalent>=deadline)return test_stop(NAV_JUNCTION_TIMEOUT);
        if(equivalent>=slow_at)speed=BOUNDARY_SPEED;
        NavResult r=speed==BOUNDARY_SPEED?boundary_slow_follow(&pd,s,now):pd_follow(&pd,s,now);
        if(r!=NAV_OK)return test_stop(r);
    }
    return test_stop(NAV_JUNCTION_TIMEOUT);
}
#endif
