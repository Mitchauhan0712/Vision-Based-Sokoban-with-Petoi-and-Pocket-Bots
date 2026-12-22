"""Host-C simulation of the exact firmware turn routine (no AVR hardware)."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
CC = shutil.which("cc") or shutil.which("gcc")

# Only declarations for the hardware APIs used by main.c. No physical I/O.
STUBS = r'''
#include <stdint.h>
extern uint8_t PORTD;
#define PD0 0
#define _BV(x) (1 << (x))
#define PROGMEM
#define pgm_read_byte(x) (*(x))
#define NUM_LINE_SENSORS 3
#define clamp(x,l,h) ((x)<(l)?(l):((x)>(h)?(h):(x)))
void adcInit(void);
void batteryInit(void);
void buttonInit(void);
uint8_t buttonDown(void);
void clockInit(void);
uint32_t clockMillis(void);
void clockResume(void);
void ledInit(void);
void ledSet(uint8_t,uint8_t,uint8_t,uint8_t);
void ledRefresh(void);
void ledClear(void);
void lineSensorInit(void);
void lineSensorRead(uint16_t *);
void motorInit(void);
void motorLeft(int8_t);
void motorRight(int8_t);
void serialInit(void);
void serialSetBaudRate(uint32_t);
void serialTX(const char *,...);
uint8_t serialRXAvailable(void);
uint8_t serialRX(void);
void irmInit(uint8_t *,uint8_t);
void irmShutdown(void);
uint8_t irmHasRX(void);
uint8_t irmGetRXLength(void);
void irmClearRX(void);
void irmSendBlocking(uint8_t *,uint8_t);
void utilHandleLowPower(void);
void _delay_ms(double);
'''

SIMULATION = r'''
#include <assert.h>
#include <stdint.h>
#define TEACH_HOST_TEST
#define main robot_main
#include "main.c"
#undef main

static uint32_t now, abort_at;
static int mode, starts, events, left_motor, right_motor;
static struct { uint32_t time; int l, r; } log_entries[16];
uint32_t clockMillis(void) { return now; }
void _delay_ms(double ms) { now += (uint32_t)ms; }
uint8_t buttonDown(void) { return now >= abort_at; }
void utilHandleLowPower(void) {}
uint8_t serialRXAvailable(void) { return 0; }
uint8_t serialRX(void) { return 0; }
uint8_t irmHasRX(void) { return 0; }
uint8_t irmGetRXLength(void) { return 0; }
void irmClearRX(void) {}
void serialTX(const char *fmt,...) { (void)fmt; }
void ledSet(uint8_t a,uint8_t b,uint8_t c,uint8_t d) {
    (void)a; (void)b; (void)c; (void)d;
}
void ledRefresh(void) {}
void motorLeft(int8_t speed) { left_motor = speed; }
void motorRight(int8_t speed) {
    if (!right_motor && speed) ++starts;
    right_motor = speed;
    assert(events < 16);
    log_entries[events].time = now;
    log_entries[events].l = left_motor;
    log_entries[events].r = right_motor;
    ++events;
}
void lineSensorRead(uint16_t *raw) {
    // A centered black line is visible even during the primary turn.
    // Time must remain authoritative despite this false early candidate.
    raw[0]=100; raw[1]=900; raw[2]=100;
    if (!left_motor && !right_motor) {
        if (mode==1 && starts==1) { raw[0]=900; raw[1]=100; }
        if (mode==2 && starts==1) { raw[2]=900; raw[1]=100; }
        if (mode==3) { raw[0]=raw[1]=raw[2]=0; }
        if (mode==4) { raw[0]=900; raw[1]=100; }
        if (mode==5) {
            raw[0] = (now/25)%2 ? 900 : 100;
            raw[2] = (now/25)%2 ? 100 : 900;
            raw[1] = 100;
        }
    }
    now += 25;
}
static void reset(int m) {
    mode=m; now=0; abort_at=UINT32_MAX; last_power_check=0;
    starts=events=left_motor=right_motor=0;
    for (int i=0;i<3;++i) { white[i]=0; black[i]=1000; }
}
static void profile(int direction, int end, int slowdown, int sign) {
    reset(0);
    assert(turn_at_junction(direction)==NAV_OK);
    assert(events==3 && starts==1);
    assert(log_entries[0].time==0 && log_entries[0].l==sign*16);
    assert(log_entries[1].time==(uint32_t)slowdown &&
           log_entries[1].l==sign*14);
    assert(log_entries[2].time==(uint32_t)end &&
           log_entries[2].l==0 && log_entries[2].r==0);
}
int main(void) {
    profile('L',1000,500,-1);
    profile('R',1000,500,1);
    /* Raw 1900ms CAL is diagnostic only; production U is composite. */
    reset(0);
    assert(turn_at_junction('U')==NAV_OK && now==2850 && starts==4);
    assert(!left_motor && !right_motor);
    reset(3);
    assert(turn_motion('U',1)==NAV_OK && now==1900 && events==3);

    // The production turn uses the physically calibrated duration even
    // when the final reading is ambiguous or white (no untested trim).
    for (int m=1;m<=5;++m) {
        reset(m);
        assert(turn_at_junction('R')==NAV_OK && now==1000 && starts==1);
        assert(!left_motor && !right_motor);
    }
    reset(0); abort_at=300;
    assert(turn_at_junction('R')==NAV_ABORTED && !left_motor && !right_motor);

    const uint8_t wide[3]={60,80,90}, ambiguous[3]={90,10,90};
    assert(turn_alignment(wide)==ALIGN_CENTER);
    assert(turn_alignment(ambiguous)==ALIGN_UNKNOWN);
    for (uint8_t code=1; code<=7; ++code) {
        uint32_t period=400UL*code+1400UL;
        int pulses=0, prev=0;
        for (uint32_t ms=0;ms<period;++ms) {
            int on=error_led_on(code,ms);
            if (on && !prev) ++pulses;
            prev=on;
        }
        assert(pulses==code);
        assert(!error_led_on(code,period-1));
        assert(error_led_on(code,period));
    }
    assert(!error_led_on(0,0));
    return 0;
}
'''


@unittest.skipUnless(CC, "Host C compiler not available")
class NavigationTests(unittest.TestCase):
    def test_calibrated_turns_and_error_patterns(self):
        with tempfile.TemporaryDirectory() as folder:
            p = Path(folder)
            (p/"stubs.h").write_text("#pragma once\n"+STUBS)
            for header in ("drivers/adc.h", "drivers/battery.h", "drivers/button.h",
                           "drivers/clock.h", "drivers/led.h", "drivers/linesensor.h",
                           "drivers/motor.h", "drivers/serial.h", "irmini/irmini.h",
                           "util/util.h", "avr/io.h", "avr/pgmspace.h", "util/delay.h"):
                dest = p/header
                dest.parent.mkdir(parents=True, exist_ok=True)
                dest.write_text('#include "stubs.h"\n')
            (p/"avr/eeprom.h").write_text(
                "#include <stdint.h>\n#include <stddef.h>\n#include <string.h>\n"
                "static inline void eeprom_read_block(void*d,const void*s,size_t n){memcpy(d,s,n);}"
                "static inline void eeprom_update_block(const void*s,void*d,size_t n){memcpy(d,s,n);}"
                "static inline void eeprom_update_word(uint16_t*p,uint16_t v){*p=v;}"
            )
            source, exe = p/"test.c", p/"test"
            source.write_text(SIMULATION)
            subprocess.run([CC, "-std=c99", "-DF_CPU=8000000UL",
                            "-ffunction-sections", "-fdata-sections", "-Wl,--gc-sections",
                            "-I", str(p), "-I", str(ROOT/"firmware"),
                            str(source), "-o", str(exe)], check=True)
            subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    unittest.main()
