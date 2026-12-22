"""Simulate the exact standalone teach/square firmware's C routines."""
from pathlib import Path
import subprocess
import tempfile
import unittest
from test_navigation import STUBS, CC, ROOT

EEPROM_STUB = r'''
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
static inline void eeprom_read_block(void *d,const void *s,size_t n){memcpy(d,s,n);}
static inline void eeprom_update_block(const void *s,void *d,size_t n){memcpy(d,s,n);}
static inline void eeprom_update_word(uint16_t *p,uint16_t value){*p=value;}
'''
HARNESS = r'''
#include <assert.h>
#include <stdio.h>
#include <stdint.h>
#if !defined(POCKETBOT_TEST_ACTION) && !defined(TEACH_PRODUCTION_SIM)
#define POCKETBOT_TEST_ACTION 'T'
#endif
#define TEACH_HOST_TEST
#define main robot_main
#include "main.c"
#undef main
static uint32_t now, origin, abort_at;
static int mode, frozen, left_motor, right_motor, starts, straights, turns, reverses;
static uint32_t turn_times[4], edge_times[4], edge_start;
static char actions[16];
static uint8_t scheduled_token, sent_token, sent_count;
static uint32_t token_at;
static uint8_t token_pending;
static uint32_t action_times[16];

uint32_t clockMillis(void){return frozen?0:now;}
void _delay_ms(double ms){now+=(uint32_t)ms;}
uint8_t buttonDown(void){
    if(now>=abort_at) return 1;
    if(mode==1 || mode==2 || mode==3){
        if(mode==3) return now>=1000 && now<1800;
        for(uint32_t t=1000;t<=3400;t+=1200)
            if(now>=t && now<t+90) return 1;
    }
    return 0;
}
void check_dummy(void){}
void utilHandleLowPower(void){}
uint8_t serialRXAvailable(void){return 0;}
uint8_t serialRX(void){return 0;}
void serialTX(const char *fmt,...){(void)fmt;}
uint8_t irmHasRX(void) {
    if(token_pending && now>=token_at) {
        ir_buffer[0]=IR_MAGIC;ir_buffer[1]=run_id>>24;ir_buffer[2]=run_id>>16;
        ir_buffer[3]=run_id>>8;ir_buffer[4]=run_id;ir_buffer[5]=scheduled_token;
        return 1;
    }
    return 0;
}
uint8_t irmGetRXLength(void){return IR_BYTES;}
void irmClearRX(void){token_pending=0;}
void irmShutdown(void){}
void clockResume(void){}
void irmInit(uint8_t *buf,uint8_t len){(void)buf;(void)len;}
void irmSendBlocking(uint8_t *buf,uint8_t len){
    assert(len==IR_BYTES && buf[0]==IR_MAGIC && !left_motor && !right_motor);
    if(!sent_count || sent_token!=buf[5]){
        sent_token=buf[5];
        if(mode==8 && (sent_token==1 || sent_token==2)){
            scheduled_token=sent_token+1;token_pending=1;token_at=now+1000;
        }
    }
    ++sent_count;
}
void ledSet(uint8_t a,uint8_t b,uint8_t c,uint8_t d){(void)a;(void)b;(void)c;(void)d;}
void ledRefresh(void){}
void ledClear(void){}
void motorLeft(int8_t s){left_motor=s;}
void motorRight(int8_t s){
    if(!right_motor && s){
        edge_start=now;
        assert(starts<16);
        if(s>0){actions[starts]='F';++straights;}
        else if(left_motor>0){actions[starts]='R';++turns;}
        else{assert(left_motor<0);actions[starts]='B';++reverses;}
        ++starts;
    }
    if(!s && right_motor) action_times[starts-1]=now-edge_start;
    if(!s && right_motor<0 && actions[starts-1]=='R'){
        assert(turns>=1 && turns<=4);
        turn_times[turns-1]=now-edge_start;
    }
    if(!s && right_motor>0 && straights<=4){
        edge_times[straights-1]=now-edge_start;
    }
    right_motor=s;
}
void lineSensorRead(uint16_t *raw){
    raw[0]=100;raw[1]=900;raw[2]=100;
    uint32_t t=now-edge_start;
    if(mode==1 || mode==2 || mode==3){
        t=now-origin;
        /* Partial T nodes; no all-three-dark requirement. */
        for(uint32_t start=850;start<=3250;start+=1200){
            if(t>=start && t<start+200 && mode!=2) raw[0]=850;
        }
        /* A white break shorter than 600 ms and a side wobble. */
        if((t%1200)>=200 && (t%1200)<300) raw[0]=raw[1]=raw[2]=0;
        if((t%1200)>=450 && (t%1200)<500){raw[0]=700;raw[1]=300;raw[2]=100;}
    }
    if(mode==4 || mode==5 || mode==7 || mode==8){
        if(right_motor>0){
            if(t>=100 && t<350) raw[0]=900; /* sustained early false node */
            if(t>=500 && t<550) raw[0]=raw[1]=raw[2]=0;
            if(t>=850 && t<1000 && (mode==4 || mode==8 || (mode==7 && starts==1))) raw[2]=850; /* opposite-side real T */
        }
    }
    if(mode==6)raw[0]=raw[1]=raw[2]=0;
    now+=25;
}
static void reset(int m) {
    now=origin=0;sent_count=sent_token=token_pending=0;scheduled_token=0;token_at=0;abort_at=UINT32_MAX;mode=m;frozen=0;last_power_check=0;
    left_motor=right_motor=starts=straights=turns=reverses=0;edge_start=0;
    memset(actions,0,sizeof(actions));memset(action_times,0,sizeof(action_times));
    memset(turn_times,0,sizeof(turn_times));memset(edge_times,0,sizeof(edge_times));
    for(int i=0;i<3;++i){white[i]=0;black[i]=1000;}
}
#ifdef TEACH_PRODUCTION_SIM
static void install_plan(unsigned slot,const char *commands) {
    int n=snprintf(payload,sizeof(payload),"A1234567%u%s",slot,commands);
    uint16_t crc=crc16(payload,n);
    snprintf(payload+n,sizeof(payload)-n,"%04X",crc);
    load_length=n+4;
    assert(accept_payload());
}
#endif
int main(void){
    AdaptiveModel m, loaded;
    memset(&fake_eeprom,0xff,sizeof(fake_eeprom));
    assert(!load_teach_model(&loaded));
    reset(1);
    assert(teach_run(&m)==NAV_OK);
    assert(!left_motor && !right_motor && starts==1 && now>=3400 && now<3600);
    assert(m.cell_ms>=1150 && m.cell_ms<=1250);
    assert(m.arrival_ms>=850 && m.arrival_ms<=1050);
    assert(m.line==119 && m.crossing==185 && m.threshold==152);
    assert(save_teach_model(&m));
    memset(white,0xff,sizeof(white));memset(black,0xff,sizeof(black));
    assert(load_teach_model(&loaded) && memcmp(&m,&loaded,sizeof(m))==0);
    assert(white[0]==0 && black[0]==1000);
    fake_eeprom.model.threshold^=1;
    assert(!load_teach_model(&loaded)); /* corrupt record is rejected */
    assert(save_teach_model(&m));
    reset(2);assert(teach_run(&loaded)==NAV_TEACH_INVALID && !left_motor && !right_motor);
    reset(3);assert(teach_run(&loaded)==NAV_ABORTED && !left_motor && !right_motor);
    reset(6);assert(teach_run(&loaded)==NAV_LINE_LOST && !left_motor && !right_motor);
    reset(0);assert(teach_run(&loaded)==NAV_JUNCTION_TIMEOUT && now==6000 && !left_motor && !right_motor);
    reset(0);frozen=1;assert(teach_run(&loaded)==NAV_JUNCTION_TIMEOUT && !left_motor && !right_motor);

    uint8_t stable=0;
    assert(!adaptive_crossing(&m,&stable,250,300)&&stable==0);
    uint16_t when=window_start(&m);
    assert(!adaptive_crossing(&m,&stable,when,300)&&stable==1);
    assert(!adaptive_crossing(&m,&stable,when+25,0)&&stable==0);
    assert(!adaptive_crossing(&m,&stable,when+50,160)&&stable==1);
    assert(adaptive_crossing(&m,&stable,when+75,160));
    reset(4);
    assert(adaptive_edge(&m)==NAV_OK && !left_motor && !right_motor);
    assert(now>=1150 && now<=1225); /* late true T plus 270 ms, not early one */
    reset(5);
    assert(adaptive_edge(&m)==NAV_JUNCTION_TIMEOUT && !left_motor && !right_motor);
    assert(now>window_end(&m) && now<=window_end(&m)+25);
    reset(6);assert(adaptive_edge(&m)==NAV_LINE_LOST && !left_motor && !right_motor);
    reset(4);abort_at=400;assert(adaptive_edge(&m)==NAV_ABORTED && !left_motor && !right_motor);
    reset(4);abort_at=1000;assert(adaptive_edge(&m)==NAV_ABORTED && !left_motor && !right_motor);
    reset(4);frozen=1;assert(adaptive_edge(&m)==NAV_JUNCTION_TIMEOUT && !left_motor && !right_motor);
    reset(4);
    assert(learned_square(&m)==NAV_OK && !left_motor && !right_motor);
    assert(starts==8 && straights==4 && turns==4);
    for(int i=0;i<8;++i) assert(actions[i]==(i%2?'R':'F'));
    for(int i=0;i<4;++i){
        assert(turn_times[i]==1000);
        assert(edge_times[i]>=1150 && edge_times[i]<=1225);
    }
    reset(5);assert(learned_square(&m)==NAV_JUNCTION_TIMEOUT && starts==1 && !left_motor && !right_motor);
    reset(4);
    assert(run_adaptive_motion(&m)==NAV_OK && !left_motor && !right_motor);
#if POCKETBOT_TEST_ACTION == 'P'
    assert(starts==5 && straights==3 && turns==1 && reverses==1);
    assert(actions[0]=='F' && actions[1]=='F' && actions[2]=='B' && actions[3]=='R' && actions[4]=='F');
    assert(action_times[3]==1000 && turn_times[0]==1000);
    assert(action_times[4]>=1150 && action_times[4]<=1225);
    assert(action_times[0]>=1150 && action_times[0]<=1225);
    assert(action_times[1]==m.cell_ms*50/100 && action_times[2]==m.cell_ms*50/100);
    reset(5);
    assert(run_adaptive_motion(&m)==NAV_JUNCTION_TIMEOUT && starts==1 && turns==0 && reverses==0);
    reset(4);abort_at=1400;
    assert(run_adaptive_motion(&m)==NAV_ABORTED && starts==2 && reverses==0 && !left_motor && !right_motor);
    reset(4);abort_at=2100;
    assert(run_adaptive_motion(&m)==NAV_ABORTED && starts==3 && reverses==1 && !left_motor && !right_motor);
    reset(7);
    assert(run_adaptive_motion(&m)==NAV_JUNCTION_TIMEOUT && starts==5 && turns==1 && !left_motor && !right_motor);
    reset(4);abort_at=2900;
    assert(run_adaptive_motion(&m)==NAV_ABORTED && starts==4 && turns==1 && !left_motor && !right_motor);
#else
    assert(starts==8 && straights==4 && turns==4);
#endif
#ifdef TEACH_PRODUCTION_SIM
    reset(4);
    active_model=m;model_ready=1;install_plan(0,"0f0R");
    assert(execute_plan()==NAV_OK && !left_motor && !right_motor);
    assert(starts==5 && actions[0]=='F' && actions[1]=='F' && actions[2]=='B' &&
           actions[3]=='R' && actions[4]=='F' && sent_count==0);
    assert(action_times[1]==m.cell_ms*50/100 && action_times[2]==m.cell_ms*50/100);
    reset(4);active_model=m;model_ready=1;install_plan(0,"0U");
    assert(execute_plan()==NAV_OK && starts==5 && !left_motor && !right_motor);
    assert(memcmp(actions,"FRFRF",5)==0);
    assert(action_times[0]==200 && action_times[1]==1000);
    assert(action_times[2]==200 && action_times[3]==1000);
    assert(action_times[4]>=1150 && action_times[4]<=1225);
    reset(4);active_model=m;model_ready=1;install_plan(0,"0u");
    assert(execute_plan()==NAV_OK && starts==7 && !left_motor && !right_motor);
    assert(memcmp(actions,"FRFRFFB",7)==0);
    assert(action_times[0]==200 && action_times[1]==1000);
    assert(action_times[2]==200 && action_times[3]==1000);
    assert(action_times[5]==m.cell_ms*50/100 && action_times[6]==m.cell_ms*50/100);
    for(uint32_t t=100;t<2850;t+=125){
        reset(4);active_model=m;model_ready=1;install_plan(0,"0U");
        abort_at=t;
        assert(execute_plan()==NAV_ABORTED && !left_motor && !right_motor);
    }
    reset(8);active_model=m;model_ready=1;install_plan(0,"0f1F0R");
    assert(execute_plan()==NAV_OK && starts==5 && sent_token==3 && sent_count==14);
    reset(8);active_model=m;model_ready=1;install_plan(1,"0f1F0R");
    scheduled_token=1;token_pending=1;token_at=50;
    assert(execute_plan()==NAV_OK && starts==1 && sent_token==2 && sent_count==7);
    reset(4);active_model=m;model_ready=1;install_plan(0,"0f");
    scheduled_token=IR_STOP;token_pending=1;token_at=500;
    assert(execute_plan()==NAV_ABORTED && !left_motor && !right_motor && starts==1);
    reset(4);model_ready=0;install_plan(0,"0F");
    assert(execute_plan()==NAV_TEACH_INVALID && starts==0);
    reset(4);active_model=m;model_ready=1;install_plan(0,"0F");
    payload[10]='X';assert(!accept_payload());
#endif
    printf("learned T=%u ms, first=%u ms, line=%u, crossing=%u, threshold=%u\n",m.cell_ms,m.arrival_ms,m.line,m.crossing,m.threshold);
    return 0;
}
'''
@unittest.skipUnless(CC,"Host C compiler not available")
class AdaptiveSquareTests(unittest.TestCase):
    def test_teach_eeprom_time_window_square_stops(self):
        with tempfile.TemporaryDirectory() as folder:
            p=Path(folder)
            (p/"stubs.h").write_text("#pragma once\n"+STUBS)
            for h in ("drivers/adc.h","drivers/battery.h","drivers/button.h",
                      "drivers/clock.h","drivers/led.h","drivers/linesensor.h",
                      "drivers/motor.h","drivers/serial.h","irmini/irmini.h",
                      "util/util.h","avr/io.h","avr/pgmspace.h","util/delay.h"):
                dest=p/h
                dest.parent.mkdir(parents=True,exist_ok=True)
                dest.write_text('#include "stubs.h"\n')
            (p/"avr/eeprom.h").write_text(EEPROM_STUB)
            source=p/"test.c";exe=p/"test"
            source.write_text(HARNESS)
            for action in ('T','P',None):
                subprocess.run([CC,"-std=c99","-DF_CPU=8000000UL",f"-DPOCKETBOT_TEST_ACTION={ord(action)}" if action else "-DTEACH_PRODUCTION_SIM=1","-ffunction-sections",
                            "-fdata-sections","-Wl,--gc-sections","-I",str(p),
                            "-I",str(ROOT/"firmware"),str(source),"-o",str(exe)],check=True)
                subprocess.run([str(exe)],check=True)

if __name__=="__main__": unittest.main()
