#ifndef POCKETBOT_ADAPTIVE_CONTROL_H
#define POCKETBOT_ADAPTIVE_CONTROL_H
/* Shared production and standalone test motion. Preserve EEPROM record
 * layout/version from the hardware-tested Teach Mode. */
#include "adaptive_model.h"
#include <avr/eeprom.h>
#include <stddef.h>
#include <string.h>

#define TEACH_MAGIC 0xA73C
#define TEACH_VERSION 1
#define TEACH_EEPROM_ADDR 0x40U /* outside original vendor store 0x00..0x20 */
#define TEACH_PRESS_ABORT_MS 600UL
#define TEACH_IDLE_RELEARN_MS 1500UL
#define TEACH_RING 48U
#define TEACH_TAP_BEFORE 320U
#define TEACH_TAP_AFTER 90U

typedef struct {
    uint16_t magic, version, speed, compensation;
    AdaptiveModel model;
    uint16_t white_ref[3], black_ref[3];
    uint16_t checksum;
} TeachRecord;

#ifdef TEACH_HOST_TEST
static TeachRecord fake_eeprom;
#define TEACH_EEPROM (&fake_eeprom)
#else
#define TEACH_EEPROM ((TeachRecord *)(uintptr_t)TEACH_EEPROM_ADDR)
#endif

static uint16_t record_checksum(const TeachRecord *r)
{
    const uint8_t *p=(const uint8_t*)r;
    uint16_t crc=0xFFFF;
    for(size_t i=0;i<offsetof(TeachRecord,checksum);++i) {
        crc^=p[i];
        for(uint8_t b=0;b<8;++b) crc=(crc&1)?(crc>>1)^0xA001:crc>>1;
    }
    return crc;
}
static uint8_t load_teach_model(AdaptiveModel *model)
{
    TeachRecord r;
    eeprom_read_block(&r,TEACH_EEPROM,sizeof(r));
    if(r.magic!=TEACH_MAGIC || r.version!=TEACH_VERSION ||
       r.speed!=FOLLOW_SPEED || r.compensation!=CENTER_ADVANCE_MS ||
       r.checksum!=record_checksum(&r) || !valid_model(&r.model)) return 0;
    for(uint8_t i=0;i<3;++i) {
        if(r.white_ref[i]>1023 || r.black_ref[i]>1023) return 0;
        int16_t d=(int16_t)r.black_ref[i]-(int16_t)r.white_ref[i];
        if(d<MIN_CONTRAST && d>-MIN_CONTRAST) return 0;
    }
    memcpy(white,r.white_ref,sizeof(white));
    memcpy(black,r.black_ref,sizeof(black));
    *model=r.model;
    return 1;
}
static uint8_t save_teach_model(const AdaptiveModel *model)
{
    if(!valid_model(model) || !valid_calibration()) return 0;
    TeachRecord r={0};
    r.magic=TEACH_MAGIC; r.version=TEACH_VERSION;
    r.speed=FOLLOW_SPEED; r.compensation=CENTER_ADVANCE_MS; r.model=*model;
    memcpy(r.white_ref,white,sizeof(white)); memcpy(r.black_ref,black,sizeof(black));
    r.checksum=record_checksum(&r);
    eeprom_update_word(&TEACH_EEPROM->magic,0);
    eeprom_update_block((const uint8_t*)&r+sizeof(r.magic),
        (uint8_t*)TEACH_EEPROM+sizeof(r.magic),sizeof(r)-sizeof(r.magic));
    eeprom_update_word(&TEACH_EEPROM->magic,TEACH_MAGIC);
    AdaptiveModel verified;
    return load_teach_model(&verified) && memcmp(&verified,model,sizeof(verified))==0;
}

typedef struct {int16_t last_error; int8_t correction; uint32_t last_line;} PDState;
static uint8_t on_line(const uint8_t s[3])
{
    return s[0]>=LINE_DARK || s[1]>=LINE_DARK || s[2]>=LINE_DARK;
}
/* Centroid error as in vendor gridnav.c: [-100,+100], P=.25, D=.10.
 * Preserve tested nominal speed 23; bound steering to keep both wheels
 * forward, use equal wheel commands in gaps, and drive straight over wide junctions.
 * The same controller is used to teach and to execute. */
static NavResult pd_follow(PDState *pd,const uint8_t s[3],uint32_t now)
{
    if(on_line(s)) {
        pd->last_line=now;
        if(edge_junction(s)) {
            pd->last_error=0; pd->correction=0;
            drive(FOLLOW_SPEED,FOLLOW_SPEED);
        } else {
            uint16_t sum=darkness_sum(s);
            int16_t error=(int16_t)((100L*((int16_t)s[2]-s[0]))/sum);
            int16_t correction=(25*error+10*(error-pd->last_error))/100;
            pd->last_error=error;
            int8_t limit=7;
            pd->correction=clamp(correction,-limit,limit);
            int8_t mag=pd->correction<0?-pd->correction:pd->correction;
            int8_t base=FOLLOW_SPEED-mag;
            drive(base+pd->correction,base-pd->correction);
        }
        return NAV_OK;
    }
    if(now-pd->last_line>=MAX_GAP_MS) return NAV_LINE_LOST;
    pd->correction=0;
    pd->last_error=0;
    drive(GAP_SPEED,GAP_SPEED);
    return NAV_OK;
}

typedef struct {uint16_t t, peak;} PeakSample;
typedef struct {
    PeakSample entries[TEACH_RING];
    uint8_t next,count;
    uint16_t previous,t_prev;
    uint8_t have_prev;
} PeakHistory;
static void push_sample(PeakHistory *h,uint16_t t,uint16_t sum)
{
    if(h->have_prev && t-h->t_prev<=150U) {
        uint16_t v=sum<h->previous?sum:h->previous;
        h->entries[h->next]=(PeakSample){t,v};
        h->next=(h->next+1)%TEACH_RING;
        if(h->count<TEACH_RING) ++h->count;
    }
    h->have_prev=1; h->previous=sum; h->t_prev=t;
}
static uint8_t nearest_peak(const PeakHistory *h,uint16_t tap,uint16_t earliest,PeakSample *result)
{
    uint8_t found=0;
    uint16_t distance=UINT16_MAX;
    uint16_t lo=tap>TEACH_TAP_BEFORE?tap-TEACH_TAP_BEFORE:0;
    if(lo<earliest) lo=earliest;
    uint16_t hi=tap+TEACH_TAP_AFTER;
    for(uint8_t i=0;i<h->count;++i) {
        PeakSample p=h->entries[i];
        if(p.t<lo || p.t>hi) continue;
        uint16_t d=p.t>tap?p.t-tap:tap-p.t;
        if(!found || p.peak>result->peak || (p.peak==result->peak && d<distance)) {
            *result=p; distance=d; found=1;
        }
    }
    return found;
}
typedef struct {uint8_t raw,stable;uint32_t change;} TeachButton;
/* 1: debounced press, 2: long press abort. Short press is a mark. */
static uint8_t teach_button_event(TeachButton *b,uint32_t now)
{
    uint8_t down=buttonDown();
    if(down!=b->raw) {b->raw=down;b->change=now;}
    if(down && now-b->change>=TEACH_PRESS_ABORT_MS) return 2;
    if(b->raw!=b->stable && now-b->change>=BUTTON_DEBOUNCE_MS) {
        b->stable=b->raw;
        if(b->stable) return 1;
    }
    return 0;
}
static uint8_t serial_abort(void)
{
    for(uint8_t i=0;i<8 && serialRXAvailable();++i) if(serialRX()=='!') return 1;
    return 0;
}
static void teach_progress(uint8_t marks)
{
    ledClear();
    for(uint8_t i=0;i<marks;++i) ledSet(i,0,26,26);
    ledSet(4,0,32,0);ledRefresh();
}

static NavResult teach_run(AdaptiveModel *m)
{
    uint8_t s[3], marks=0, pending=0;
    uint16_t hist[TEACH_BINS]={0}, times[3]={0}, peaks[3]={0};
    PeakHistory history={0};
    TeachButton b={0};
    uint16_t tap=0, samples=0;
    uint32_t start=clockMillis(), last_mark=start;
    PDState pd={0,0,start};
    teach_progress(0);
    if(buttonDown()) return NAV_ABORTED;
    drive(FOLLOW_SPEED,FOLLOW_SPEED);
    NavResult result=NAV_OK;
    for(;;) {
        check_power();
        if(serial_abort()) {result=NAV_ABORTED;break;}
        read_darkness(s);
        uint32_t now=clockMillis(), elapsed=now-start;
        if(elapsed>=3UL*TEACH_MAX_EDGE_MS || now-last_mark>=TEACH_MAX_EDGE_MS ||
           ++samples>=TEACH_MAX_SAMPLES) {result=NAV_JUNCTION_TIMEOUT;break;}
        uint8_t event=teach_button_event(&b,now);
        if(event==2) {result=NAV_ABORTED;break;}
        uint16_t sum=darkness_sum(s);
        push_sample(&history,(uint16_t)elapsed,sum);
        if(elapsed>=300 && on_line(s)) ++hist[sum/10];
        if(event==1 && !pending) {
            tap=(uint16_t)(b.change-start);
            uint16_t prev=marks?times[marks-1]:0;
            if(tap>=prev+TEACH_MIN_MS) pending=1;
        }
        if(pending && elapsed>=tap+TEACH_TAP_AFTER) {
            PeakSample peak={0,0};
            uint16_t earliest=marks?times[marks-1]+TEACH_MIN_MS:TEACH_MIN_MS;
            if(!nearest_peak(&history,tap,earliest,&peak)) {
                result=NAV_TEACH_INVALID;break;
            }
            times[marks]=peak.t; peaks[marks]=peak.peak;
            ++marks; pending=0; last_mark=now;teach_progress(marks);
            if(marks==3) break;
        }
        result=pd_follow(&pd,s,now);
        if(result!=NAV_OK) break;
    }
    drive(0,0);
    if(result!=NAV_OK) return result;
    if(marks!=3 || !make_model(m,times,peaks,hist)) return NAV_TEACH_INVALID;
    return NAV_OK;
}

static NavResult adaptive_edge(const AdaptiveModel *m)
{
    if(!valid_model(m)) return NAV_TEACH_INVALID;
    if(stop_requested()) return NAV_ABORTED;
    uint8_t s[3], stable=0;
    uint16_t n=0;
    uint32_t start=clockMillis();
    PDState pd={0,0,start};
    drive(FOLLOW_SPEED,FOLLOW_SPEED);
    NavResult result;
    for(;;) {
        if(stop_requested()){result=NAV_ABORTED;break;}
        read_darkness(s);
        uint32_t now=clockMillis(), elapsed=now-start;
        if(stop_requested()){result=NAV_ABORTED;break;}
        if(elapsed>window_end(m) || ++n>=TEACH_MAX_SAMPLES) {
            result=NAV_JUNCTION_TIMEOUT;break;
        }
        /* Two normalized-sum readings inside the learned time window. */
        if(adaptive_crossing(m,&stable,elapsed,darkness_sum(s))) {
            result=timed_drive(CENTER_SPEED,CENTER_ADVANCE_MS);
            break;
        }
        result=pd_follow(&pd,s,now);
        if(result!=NAV_OK) break;
    }
    drive(0,0);
    return result;
}
static NavResult learned_square(const AdaptiveModel *m)
{
    for(uint8_t i=0;i<4;++i) {
        ledClear();status_led(0,32,0);
        NavResult r=adaptive_edge(m);
        if(r!=NAV_OK) return r;
        for(uint8_t t=0;t<75;++t) {
            if(stop_requested()) return NAV_ABORTED;
            _delay_ms(2);
        }
        status_led(0,0,32);
        r=turn_motion('R',1); /* measured 900ms, no sensor-only trim */
        drive(0,0);
        if(r!=NAV_OK) return r;
        for(uint8_t t=0;t<75;++t) {
            if(stop_requested()) return NAV_ABORTED;
            _delay_ms(2);
        }
    }
    return NAV_OK;
}
static void teach_error(NavResult r)
{
    drive(0,0);
    ledClear();ledRefresh();
    serialTX("ERR RUN %u\r\n",(unsigned)r);
    start_error_signal(r);
    for(;;) {check_power();update_error_signal();_delay_ms(5);}
}
/* Idle long press => explicitly re-learn; short press starts the square.
 * Returned only after releasing the button, so the run cannot self-abort
 * due to the start button still being held. */
static uint8_t ready_press(void)
{
    wait_for_button_state(0);
    wait_for_button_state(1);
    uint32_t start=clockMillis();
    wait_for_button_state(0);
    return clockMillis()-start>=TEACH_IDLE_RELEARN_MS;
}
/* Same learned forward routine and EEPROM layout. Push test adds a
 * bounded extra forward motion and matched reverse, without turning. */
static NavResult push_pause(void)
{
    drive(0,0);
    for (uint8_t n=0;n<75;++n) {
        if(stop_requested()) return NAV_ABORTED;
        _delay_ms(2);
    }
    return NAV_OK;
}
static NavResult push_and_return(const AdaptiveModel *m)
{
    NavResult r=adaptive_edge(m);
    if(r!=NAV_OK) return r; /* Never push after localization failure. */
    uint32_t forward_ms=(uint32_t)m->cell_ms*PUSH_FORWARD_PERCENT/100UL;
    uint32_t reverse_ms=(uint32_t)m->cell_ms*PUSH_REVERSE_PERCENT/100UL;
    r=push_pause();
    if(r!=NAV_OK || stop_requested()) return NAV_ABORTED;
    status_led(0,32,0);
    r=timed_drive(FOLLOW_SPEED,forward_ms);
    drive(0,0);
    if(r!=NAV_OK) return r;
    r=push_pause();
    if(r!=NAV_OK || stop_requested()) return NAV_ABORTED;
    status_led(26,0,26);
    r=timed_drive(-FOLLOW_SPEED,reverse_ms);
    drive(0,0);
    return r;
}
static NavResult run_adaptive_motion(const AdaptiveModel *m)
{
#if POCKETBOT_TEST_ACTION == 'S'
    for(uint8_t i=0;i<2;++i) {
        ledClear();status_led(0,32,0);
        NavResult r=adaptive_edge(m);
        if(r!=NAV_OK) return r;
        r=push_pause();
        if(r!=NAV_OK) return r;
    }
    return NAV_OK;
#elif POCKETBOT_TEST_ACTION == 'P'
    ledClear();status_led(0,32,0);
    NavResult r=push_and_return(m);
    if(r!=NAV_OK) return r;
    r=push_pause();
    if(r!=NAV_OK) return r;
    status_led(0,0,32);
    r=turn_motion('R',1);
    drive(0,0);
    if(r!=NAV_OK) return r;
    r=push_pause();
    if(r!=NAV_OK) return r;
    status_led(0,32,0);
    return adaptive_edge(m); /* empty edge, no extra push or reverse */
#else
    return learned_square(m);
#endif
}

static void teach_new_profile(AdaptiveModel *m)
{
    drive(0,0);
    /* A failed explicit re-teach must not silently fall back to a profile
     * from another field. No writes occur while the robot is moving. */
    eeprom_update_word(&TEACH_EEPROM->magic,0);
    ledClear();ledRefresh();
    calibrate();
    status_led(0,0,32);
    wait_for_tap();
    NavResult r=teach_run(m);
    if(r!=NAV_OK) teach_error(r);
    wait_for_button_state(0);
    if(!save_teach_model(m)) teach_error(NAV_TEACH_INVALID);
    serialTX("TEACH CELL=%u ARRIVAL=%u LINE=%u CROSS=%u THRESH=%u\r\n",
        (unsigned)m->cell_ms,(unsigned)m->arrival_ms,(unsigned)m->line,
        (unsigned)m->crossing,(unsigned)m->threshold);
}

static void run_adaptive_square_mode(void)
{
    AdaptiveModel m;
    uint8_t have=load_teach_model(&m);
    for(;;) {
        if(!have) {
            teach_new_profile(&m);
            have=1;
        }
        ledClear();status_led(0,26,26);
        if(ready_press()) {
            eeprom_update_word(&TEACH_EEPROM->magic,0);
            have=0;
            continue;
        }
        NavResult result=run_adaptive_motion(&m);
        if(result!=NAV_OK) teach_error(result);
        ledClear();status_led(0,26,26);
#if POCKETBOT_TEST_ACTION == 'P'
        serialTX("PUSH RETURN RIGHT FORWARD DONE\r\n");
#else
        #if POCKETBOT_TEST_ACTION == 'S'
        serialTX("STRAIGHT TWO EDGES DONE\r\n");
#else
        serialTX("SQUARE DONE\r\n");
#endif
#endif
    }
}
#endif
