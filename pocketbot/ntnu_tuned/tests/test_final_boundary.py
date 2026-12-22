"""Run the actual embedded payload through each experimental motion variant."""
import unittest,tempfile,subprocess,json
from pathlib import Path
from test_adaptive_navigation import HARNESS, EEPROM_STUB, STUBS, CC, ROOT
BASE=HARNESS.split("#ifdef TEACH_PRODUCTION_SIM\nstatic void install_plan")[0]
BASE=BASE.replace("if(s>0){actions[starts]='F';++straights;}", "if(s>0 && left_motor<0){actions[starts]='L';++turns;}\n        else if(s>0){actions[starts]='F';++straights;}")
from load_pocketbot import encode_payload
from boundary_plan import boundary_flags
from sokoban import Board, make_plan, HEADINGS

PLAN=ROOT/"tests"/"fixtures"/"boundary_plan_24.json"
BASE=BASE.replace("turn_times[4], edge_times[4]","turn_times[128], edge_times[128]").replace("actions[16]","actions[128]").replace("action_times[16]","action_times[128]").replace("starts<16","starts<128").replace("turns<=4","turns<=128").replace("straights<=4","straights<=128")
BASE=BASE.replace("    now+=25;\n}", """    if(mode==30 && right_motor>0 && t>=1400 && t<1550)raw[2]=850;
    if(mode==31 && right_motor>0 && t>=1575 && t<1700)raw[2]=850;
    if(mode==32 && right_motor>0 && t>=1700)raw[2]=850;
    if(mode==33 && right_motor>0 && t>=1575 && t<1600)raw[2]=850;
    if(mode==40 && right_motor>0 && t>=850 && t<1000)raw[2]=500;
    if(mode==41 && right_motor>0 && t>=1600)raw[2]=900;
    if(mode==45 && t<200)raw[0]=raw[1]=raw[2]=900;
    if(mode==46)raw[0]=raw[1]=raw[2]=900;
    if(mode==48)raw[0]=raw[2]=300;
    now+=25;
}""")
SIM=BASE+r''' 
static void install(void){
    load_length=sizeof(startup_payload)-1;
    memcpy(payload,startup_payload,load_length);
    assert(accept_payload());
    assert(num_steps==24 && own_slot==0);
    /* A different tape with a valid recalculated CRC must not reuse flags. */
    char old=payload[10];payload[10]='F';
    uint16_t crc=crc16(payload,load_length-4);
    snprintf(payload+load_length-4,5,"%04X",crc);
    assert(!accept_payload());
    payload[10]=old;
    memcpy(payload,startup_payload,load_length);assert(accept_payload());
}
int main(void){
    AdaptiveModel m={1200,1000,119,185,152};
    reset(4);install();active_model=m;model_ready=1;
    assert(execute_plan()==NAV_OK && !left_motor && !right_motor);
    assert(starts==sizeof(EXPECTED)-1);
    assert(reverses==7 && sent_count==0);
    for(int i=0;i<starts;++i){
        if(EXPECTED[i]=='r'){
            assert(actions[i]=='R' && action_times[i]==1000);
        }else{
            assert(actions[i]==EXPECTED[i]);
            if(actions[i]=='R' || actions[i]=='L')assert(action_times[i]==1000);
        }
        if(actions[i]=='B') assert(action_times[i]==600);
    }
    uint32_t total=now;
    assert(current_boundary_flags==0);
    reset(4);current_boundary_flags=BOUNDARY_SKIP_FIRST;
    assert(turn_at_junction('U')==NAV_OK && starts==3 && memcmp(actions,"RFR",3)==0);
    reset(4);current_boundary_flags=BOUNDARY_SKIP_SECOND;
    assert(turn_at_junction('U')==NAV_OK && starts==3 && memcmp(actions,"FRR",3)==0);
    reset(4);current_boundary_flags=BOUNDARY_SKIP_FIRST|BOUNDARY_SKIP_SECOND;
    assert(turn_at_junction('U')==NAV_OK && starts==2 && memcmp(actions,"RR",2)==0);
    current_boundary_flags=0;
    reset(40);
    assert(boundary_edge(&m)==NAV_OK && !left_motor && !right_motor && now<=1250);
    reset(41);
    assert(boundary_edge(&m)==NAV_JUNCTION_TIMEOUT && !left_motor && !right_motor && now<1600);
    reset(40);abort_at=800;assert(boundary_edge(&m)==NAV_ABORTED && !left_motor && !right_motor);
    reset(40);assert(adaptive_center(&m)==NAV_OK && now==250);
    reset(45);assert(adaptive_center(&m)==NAV_OK && now==300);
    reset(46);assert(adaptive_center(&m)==NAV_OK && now==275);
    reset(40);abort_at=100;assert(adaptive_center(&m)==NAV_ABORTED && !left_motor && !right_motor);
    reset(40);
    assert(boundary_edge(&m)==NAV_OK && !left_motor && !right_motor);
    /* weak boundary peak detected at t=900ms, then ordinary V2 shoulder-based center. */
    assert(now>=1100 && now<=1250);

    reset(4);
    assert(turn_at_junction('U')==NAV_OK && now==2850 && starts==4);
    assert(memcmp(actions,"FRFR",4)==0);
    assert(action_times[0]==200 && action_times[1]==1000 &&
           action_times[2]==200 && action_times[3]==1000);
    assert(!left_motor && !right_motor);
    for(uint32_t t=100;t<total;t+=3777){
        reset(4);install();active_model=m;model_ready=1;abort_at=t;
        assert(execute_plan()==NAV_ABORTED && !left_motor && !right_motor);
    }
    reset(5);install();active_model=m;model_ready=1;
    assert(execute_plan()==NAV_JUNCTION_TIMEOUT && !left_motor && !right_motor);
    reset(30);
    assert(position_edge(&m)==NAV_OK && !left_motor && !right_motor && now>=1600);
    reset(31);
    assert(position_edge(&m)==NAV_OK && !left_motor && !right_motor && now>=1775);
    reset(32);
    assert(position_edge(&m)==NAV_JUNCTION_TIMEOUT && !left_motor && !right_motor && now==1700);
    reset(33);
    assert(position_edge(&m)==NAV_JUNCTION_TIMEOUT && !left_motor && !right_motor && now==1700);
    reset(5);
    assert(position_edge(&m)==NAV_JUNCTION_TIMEOUT && !left_motor && !right_motor && now==1700);
    /* CHANGED (not NTNU): the weak one-armed crossing of the border (robot 4 missed it): found only on a border step. */
    reset(40);
    assert(position_edge(&m)==NAV_JUNCTION_TIMEOUT && !left_motor && !right_motor);
    reset(40);current_boundary_flags=BOUNDARY_ALONG;
    assert(position_edge(&m)==NAV_OK && !left_motor && !right_motor && now<=1300);
    reset(48);current_boundary_flags=BOUNDARY_ALONG; /* grey on both sides, only one sensor black: a stripe, must not end the step early */
    assert(position_edge(&m)==NAV_OK && !left_motor && !right_motor && now>=1200 && now<=1350); /* not seen: counted at the learned time */
    reset(5);current_boundary_flags=BOUNDARY_ALONG;
    assert(position_edge(&m)==NAV_OK && !left_motor && !right_motor && now>=1200 && now<=1350);
    reset(6);current_boundary_flags=BOUNDARY_ALONG; /* off the line: never counted by time */
    assert(position_edge(&m)==NAV_LINE_LOST && !left_motor && !right_motor);
    current_boundary_flags=0;
    reset(31);abort_at=1550;
    assert(position_edge(&m)==NAV_ABORTED && !left_motor && !right_motor);
    reset(6);
    assert(position_edge(&m)==NAV_LINE_LOST && !left_motor && !right_motor && now<1500);
    return 0;
}
'''
@unittest.skipUnless(CC,"Host compiler unavailable")
class PlanTest(unittest.TestCase):
    def test_final_plan(self):
        plan=json.loads(PLAN.read_text())
        encoded,ack=encode_payload(plan,4)
        flags=boundary_flags(plan)
        assert [i+1 for i,f in enumerate(flags) if (ord(f)-48)&1]==[2,7,11,13,16,18]
        assert all((ord(f)-48)&~8 < 2 for f in flags)
        expected=''
        for s in plan['steps']:
            c=s['command']
            expected+=('FrFr' if c.upper()=='U' else c.upper() if c.upper() in 'RL' else '')+'F'
            if c.islower():expected+='FB'
        with tempfile.TemporaryDirectory() as temp:
            p=Path(temp)
            (p/"stubs.h").write_text("#pragma once\n"+STUBS)
            for h in ("drivers/adc.h","drivers/battery.h","drivers/button.h","drivers/clock.h","drivers/led.h","drivers/linesensor.h","drivers/motor.h","drivers/serial.h","irmini/irmini.h","util/util.h","avr/io.h","avr/pgmspace.h","util/delay.h"):
                q=p/h;q.parent.mkdir(parents=True,exist_ok=True);q.write_text('#include "stubs.h"\n')
            (p/"avr/eeprom.h").write_text(EEPROM_STUB)
            source=p/"test.c";source.write_text(SIM)
            for i in (0,):
                with self.subTest(variant=i):
                    exe=p/f"test{i}"
                    subprocess.run([CC,"-std=c99","-DF_CPU=8000000UL","-DTEACH_PRODUCTION_SIM=1",f'-DPOCKETBOT_STARTUP_PAYLOAD="{encoded.decode()}"',f'-DEXPECTED="{expected}"',f'-DPOCKETBOT_BOUNDARY_FLAGS="{flags}"',"-ffunction-sections","-fdata-sections","-Wl,--gc-sections","-I",str(p),"-I",str(ROOT/"firmware"),str(source),"-o",str(exe)],check=True)
                    subprocess.run([str(exe)],check=True)
        print(ack, len(expected),"motor segments")

class GeometryTests(unittest.TestCase):
    def test_other_sizes_and_robots(self):
        for start,expected in [([2,1],"2"),([2,0],">")]:
            b=Board.read(dict(cols=3,rows=3,coordinate_system="bottom-left-y-up",cups=[[1,start[1]]],goals=[[0,start[1]]],robots=[dict(id=4,pos=start,heading="E")]))
            p=make_plan(b,[(0,HEADINGS.index("W"))],0)
            self.assertEqual(boundary_flags(p),expected)
        b=Board.read(dict(cols=6,rows=5,coordinate_system="bottom-left-y-up",cups=[[4,1],[1,3]],goals=[[3,1],[2,3]],robots=[dict(id=4,pos=[5,1],heading="E"),dict(id=7,pos=[0,3],heading="W")]))
        p=make_plan(b,[(0,HEADINGS.index("W")),(1,HEADINGS.index("E"))],0)
        self.assertEqual(boundary_flags(p),"22")
        with self.assertRaises(ValueError):
            p["steps"][0]["from"]=[0,0];boundary_flags(p)
