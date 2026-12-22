/* Pocket Bot V1.0 Rev A. Load a complete, checked plan before arming. */
#include "drivers/adc.h"
#include "drivers/battery.h"
#include "drivers/button.h"
#include "drivers/clock.h"
#include "drivers/led.h"
#include "drivers/linesensor.h"
#include "drivers/motor.h"
#include "drivers/serial.h"
#include "irmini/irmini.h"
#include "util/util.h"
#include "navigation.h"

#include <avr/io.h>
#include <avr/pgmspace.h>
#include <stdint.h>
#include <util/delay.h>

#if !defined(F_CPU) || F_CPU != 8000000UL
#error "Build for the Pocket Bot stock 8 MHz clock."
#endif

/* Tune these using the printed course and the actual robot. */
#ifndef FOLLOW_SPEED
#define FOLLOW_SPEED                23
#endif
#ifndef PUSH_SPEED
#define PUSH_SPEED                  24
#endif
#define CENTER_SPEED                18
#ifndef TURN_SPEED
#define TURN_SPEED                  16
#endif
#ifndef TURN_SLOW_SPEED
#define TURN_SLOW_SPEED             14
#endif
#define GAP_SPEED                   21
#define MAX_STEERING                14
#define GAP_STEERING_LIMIT           5
#define LINE_DARK                   35
#define CENTER_DARK                 50
#define JUNCTION_DARK               65
#define EXIT_DARK                   30
#define STABLE_READS                 2
#define MIN_CONTRAST                24
#define SENSOR_SAMPLES               6
#define BUTTON_DEBOUNCE_MS          25
#ifndef MAX_GAP_MS
#define MAX_GAP_MS                 600UL
#endif
#define NEXT_JUNCTION_TIMEOUT_MS  6000UL
#ifndef CENTER_ADVANCE_MS
#define CENTER_ADVANCE_MS          270UL
#endif
/* Measured on the user's robot: 90 degrees in 900 ms, 180 originally in 1600 ms; requested trial 1900 ms.
 * Preserve the speed profiles used for those successful measurements. */
#ifndef TURN_TIMEOUT_MS
#define TURN_TIMEOUT_MS            1250UL
#endif
#ifndef UTURN_TIMEOUT_MS
#define UTURN_TIMEOUT_MS           2100UL
#endif
#ifndef TURN_SLOW_AFTER_MS
#define TURN_SLOW_AFTER_MS          500UL
#endif
#ifndef UTURN_SLOW_AFTER_MS
#define UTURN_SLOW_AFTER_MS        1000UL
#endif
#ifndef TURN_CAL_MS
#define TURN_CAL_MS                 1000UL
#endif
/* CHANGED (not NTNU): separate times for a left and a right quarter turn, set per robot in robot_tuning.json. */
#ifndef TURN_LEFT_MS
#define TURN_LEFT_MS                TURN_CAL_MS
#endif
#ifndef TURN_RIGHT_MS
#define TURN_RIGHT_MS               TURN_CAL_MS
#endif
#if TURN_LEFT_MS <= TURN_SLOW_AFTER_MS || TURN_LEFT_MS >= TURN_TIMEOUT_MS || TURN_RIGHT_MS <= TURN_SLOW_AFTER_MS || TURN_RIGHT_MS >= TURN_TIMEOUT_MS
#error "Turn times must be after slowdown and before the turn timeout."
#endif
#ifndef UTURN_CAL_MS
#define UTURN_CAL_MS               1900UL
#endif
#ifndef TURN_TRIM_PULSE_MS
#define TURN_TRIM_PULSE_MS           75UL
#endif
#define TURN_TRIM_MAX_PULSES           2
#define TURN_TRIM_TIMEOUT_MS        600UL
#define TURN_TRIM_SETTLE_MS          20UL
#if TURN_SLOW_SPEED > TURN_SPEED || TURN_SLOW_SPEED <= 0
#error "Slow turn speed must be positive and no higher than normal turn speed."
#endif
#if TURN_CAL_MS <= TURN_SLOW_AFTER_MS || TURN_CAL_MS >= TURN_TIMEOUT_MS
#error "Calibration time must be after slowdown and before the turn timeout."
#endif
#if UTURN_CAL_MS <= UTURN_SLOW_AFTER_MS || UTURN_CAL_MS >= UTURN_TIMEOUT_MS
#error "U-turn calibration time must be after slowdown and before the turn timeout."
#endif
#if TURN_TRIM_PULSE_MS < 20 || TURN_TRIM_PULSE_MS > 100
#error "Trim must remain a short, bounded correction."
#endif
#if defined(POCKETBOT_TEST_ACTION) && defined(POCKETBOT_STARTUP_PAYLOAD)
#error "A motion-test build must not contain a Sokoban route."
#endif
#ifndef PUSH_FORWARD_PERCENT
#define PUSH_FORWARD_PERCENT           50UL
#endif
#ifndef PUSH_REVERSE_PERCENT
#define PUSH_REVERSE_PERCENT           50UL
#endif
#if PUSH_FORWARD_PERCENT < 1 || PUSH_FORWARD_PERCENT > 100 || PUSH_REVERSE_PERCENT < 1 || PUSH_REVERSE_PERCENT > 100
#error "Push travel percentages must be 1..100."
#endif
#define LOW_POWER_PERIOD_MS         250UL
#define MAX_STEPS                   220
#define LOAD_CAPACITY               (9 + 2 * MAX_STEPS + 4)
#define IR_MAGIC                    0xB3
#define IR_BYTES                    6
#define IR_STOP                     0xFF
#define IR_TIMEOUT_MS               180000UL
#define IR_QUIET_MS                 240UL

#ifdef POCKETBOT_STARTUP_PAYLOAD
static const char startup_payload[] PROGMEM = POCKETBOT_STARTUP_PAYLOAD;
#ifdef POCKETBOT_BOUNDARY_FLAGS
static const char boundary_flags[] PROGMEM = POCKETBOT_BOUNDARY_FLAGS;
#endif
#endif

typedef enum {
    NAV_OK,
    NAV_ABORTED,
    NAV_LINE_LOST,
    NAV_JUNCTION_TIMEOUT,
    NAV_TURN_TIMEOUT,
    NAV_IR_TIMEOUT,
    NAV_BAD_PLAN,
    NAV_TEACH_INVALID
} NavResult;

static uint16_t white[NUM_LINE_SENSORS];
static uint16_t black[NUM_LINE_SENSORS];
static uint32_t last_power_check;
static char payload[LOAD_CAPACITY];
static uint16_t load_length;
static uint32_t run_id;
static uint8_t own_slot;
static uint8_t num_steps;
static uint8_t loaded;
static uint8_t ir_buffer[IR_BYTES];
static uint8_t error_code;
static uint8_t last_error_led;
static uint32_t error_started;

static void drive(int8_t left, int8_t right)
{
    motorLeft(left);
    motorRight(right);
}

static void status_led(uint8_t r, uint8_t g, uint8_t b)
{
    ledSet(2, r, g, b);
    ledRefresh();
}

static void start_error_signal(uint8_t code)
{
    error_code = code;
    error_started = clockMillis();
    last_error_led = 1;
    status_led(40, 0, 0);
}

static void update_error_signal(void)
{
    if (!error_code) return;
    uint8_t on = error_led_on(error_code, clockMillis() - error_started);
    if (on != last_error_led) {
        last_error_led = on;
        status_led(on ? 40 : 0, 0, 0);
    }
}

static void check_power(void)
{
    uint32_t now = clockMillis();

    if (now - last_power_check >= LOW_POWER_PERIOD_MS) {
        last_power_check = now;
        utilHandleLowPower();
    }
}

static void wait_for_button_state(uint8_t pressed)
{
    do {
        while (buttonDown() != pressed) {
            check_power();
            _delay_ms(5);
        }
        _delay_ms(BUTTON_DEBOUNCE_MS);
    } while (buttonDown() != pressed);
}

static void wait_for_tap(void)
{
    wait_for_button_state(0);
    wait_for_button_state(1);
    wait_for_button_state(0);
}

static void sample_reference(uint16_t reference[NUM_LINE_SENSORS])
{
    uint16_t raw[NUM_LINE_SENSORS];
    uint16_t sum[NUM_LINE_SENSORS] = {0};

    for (uint8_t sample = 0; sample < SENSOR_SAMPLES; sample++) {
        lineSensorRead(raw);
        for (uint8_t i = 0; i < NUM_LINE_SENSORS; i++) {
            sum[i] += raw[i];
        }
    }

    for (uint8_t i = 0; i < NUM_LINE_SENSORS; i++) {
        reference[i] = sum[i] / SENSOR_SAMPLES;
    }
}

static uint8_t valid_calibration(void)
{
    for (uint8_t i = 0; i < NUM_LINE_SENSORS; i++) {
        int16_t contrast = (int16_t)black[i] - (int16_t)white[i];
        if (contrast > -MIN_CONTRAST && contrast < MIN_CONTRAST) {
            return 0;
        }
    }
    return 1;
}

static void calibrate(void)
{
    for (;;) {
        status_led(26, 26, 26);
        wait_for_tap();
        sample_reference(white);

        status_led(32, 12, 0);
        wait_for_tap();
        sample_reference(black);

        if (valid_calibration()) {
            return;
        }

        status_led(40, 0, 0);
        wait_for_tap();
    }
}

/* Black becomes 100 and white becomes 0 for either ADC polarity. */
static uint8_t darkness(uint16_t raw, uint8_t sensor)
{
    int16_t span = (int16_t)black[sensor] - (int16_t)white[sensor];
    int16_t offset = (int16_t)raw - (int16_t)white[sensor];
    int32_t value = (int32_t)offset * 100 / span;
    return (uint8_t)clamp(value, 0, 100);
}

static void read_darkness(uint8_t values[NUM_LINE_SENSORS])
{
    uint16_t raw[NUM_LINE_SENSORS];
    lineSensorRead(raw);

    for (uint8_t i = 0; i < NUM_LINE_SENSORS; i++) {
        values[i] = darkness(raw[i], i);
    }
}

static uint8_t received_token(uint8_t *position)
{
    if (!irmHasRX()) {
        return 0;
    }
    uint8_t matches = irmGetRXLength() == IR_BYTES && ir_buffer[0] == IR_MAGIC &&
                      ir_buffer[1] == (uint8_t)(run_id >> 24) &&
                      ir_buffer[2] == (uint8_t)(run_id >> 16) &&
                      ir_buffer[3] == (uint8_t)(run_id >> 8) &&
                      ir_buffer[4] == (uint8_t)run_id;
    *position = ir_buffer[5];
    irmClearRX();
    return matches;
}

static uint8_t stop_requested(void)
{
    check_power();
    if (buttonDown()) {
        return 1;
    }
    for (uint8_t i = 0; i < 8 && serialRXAvailable(); i++) {
        if (serialRX() == '!') {
            return 1;
        }
    }

#if defined(POCKETBOT_TEST_ACTION) && (POCKETBOT_TEST_ACTION == 'T' || POCKETBOT_TEST_ACTION == 'P')
    return 0; /* Test modes are standalone, no external IR signals. */
#else
    uint8_t token;
    return received_token(&token) && token == IR_STOP;
#endif
}

static NavResult timed_drive(int8_t speed, uint32_t duration)
{
    uint32_t start = clockMillis();
    drive(speed, speed);
    uint32_t samples = 0;
    while (clockMillis() - start < duration) {
        if (stop_requested()) {
            drive(0, 0);
            return NAV_ABORTED;
        }
        if (++samples > duration / 2 + 10) {
            drive(0, 0);
            return NAV_JUNCTION_TIMEOUT;
        }
        _delay_ms(2);
    }

    return NAV_OK;
}

/* After the calibrated rotation is finished and the wheels are braked,
 * use two agreeing sensor readings to decide whether a small trim is needed.
 * Never rotate blindly through a featureless gap looking for another arm. */
static NavResult trim_turn(void)
{
    uint8_t sensors[NUM_LINE_SENSORS];
    uint32_t start = clockMillis();
    uint8_t pulses = 0;

    for (;;) {
        TurnAlignment previous = ALIGN_UNKNOWN;
        TurnAlignment alignment = ALIGN_UNKNOWN;
        _delay_ms(TURN_TRIM_SETTLE_MS);
        for (uint8_t sample = 0; sample < 4; ++sample) {
            if (stop_requested()) return NAV_ABORTED;
            if (clockMillis() - start >= TURN_TRIM_TIMEOUT_MS) return NAV_TURN_TIMEOUT;
            read_darkness(sensors);
            if (stop_requested()) return NAV_ABORTED;
            if (clockMillis() - start >= TURN_TRIM_TIMEOUT_MS) return NAV_TURN_TIMEOUT;
            alignment = turn_alignment(sensors);
            if (alignment != ALIGN_UNKNOWN && alignment == previous) break;
            previous = alignment;
            alignment = ALIGN_UNKNOWN; /* no two agreeing samples yet */
        }
        if (alignment == ALIGN_CENTER) return NAV_OK;
        if (alignment == ALIGN_UNKNOWN || pulses >= TURN_TRIM_MAX_PULSES) {
            return NAV_TURN_TIMEOUT;
        }

        /* Turn toward the side on which the target stripe is detected. */
        int8_t sign = alignment == ALIGN_LEFT ? -1 : 1;
        if (stop_requested()) return NAV_ABORTED;
        if (clockMillis() - start >= TURN_TRIM_TIMEOUT_MS) return NAV_TURN_TIMEOUT;
        drive(sign * TURN_SLOW_SPEED, -sign * TURN_SLOW_SPEED);
        uint32_t pulse_start = clockMillis();
        while (clockMillis() - pulse_start < TURN_TRIM_PULSE_MS) {
            if (stop_requested()) {
                drive(0, 0);
                return NAV_ABORTED;
            }
            if (clockMillis() - start >= TURN_TRIM_TIMEOUT_MS) {
                drive(0, 0);
                return NAV_TURN_TIMEOUT;
            }
            _delay_ms(2);
        }
        drive(0, 0);
        ++pulses;
    }
}

/* Primary rotation exactly follows the tested timed calibration profile.
 * Sensor readings cannot end it early. CAL tests skip only the final trim. */
static NavResult turn_motion(char direction, uint8_t timed_calibration)
{
    uint8_t sensors[NUM_LINE_SENSORS];
    int8_t sign = direction == 'L' ? -1 : 1;
    uint32_t timeout = direction == 'U' ? UTURN_TIMEOUT_MS : TURN_TIMEOUT_MS;
    uint32_t slow_after = direction == 'U' ? UTURN_SLOW_AFTER_MS : TURN_SLOW_AFTER_MS;
    /* Internal X denotes a right mini-turn used only inside the
     * composite U-turn: 1000ms per right turn, keep ramp unchanged. */
    uint32_t cal_duration = direction == 'U' ? UTURN_CAL_MS :
                            (direction == 'L' ? TURN_LEFT_MS : TURN_RIGHT_MS); /* R and X (half a U-turn) */
    uint8_t slowed = 0;
    uint16_t turn_samples = 0; /* independent guard if clock stalls */

    status_led(28, 12, 0);
    drive(sign * TURN_SPEED, -sign * TURN_SPEED);
    uint32_t start = clockMillis();

    for (;;) {
        if (stop_requested()) {
            drive(0, 0);
            return NAV_ABORTED;
        }
        /* Keep the same sampling cadence as the empirically tested CAL HEX. */
        read_darkness(sensors);
        uint32_t elapsed = clockMillis() - start;
        if (elapsed >= timeout || ++turn_samples >= 240U) {
            drive(0, 0);
            return NAV_TURN_TIMEOUT;
        }
        if (elapsed >= cal_duration) {
            drive(0, 0);
            if (timed_calibration) {
                serialTX("CAL %u ms\r\n", (unsigned)elapsed);
                return NAV_OK; /* Physical angle is measured by the operator. */
            }
            NavResult result = trim_turn();
            if (result == NAV_OK) {
                serialTX("TURN %u ms aligned\r\n", (unsigned)elapsed);
            }
            return result;
        }
        if (!slowed && elapsed >= slow_after) {
            drive(sign * TURN_SLOW_SPEED, -sign * TURN_SLOW_SPEED);
            slowed = 1;
        }
    }
}

static NavResult push_pause(void);
#define BOUNDARY_TERMINAL 1U
#define BOUNDARY_SKIP_FIRST 2U
#define BOUNDARY_SKIP_SECOND 4U
#define BOUNDARY_ALONG 8U /* CHANGED (not NTNU): the step runs along the border of the field */
static uint8_t current_boundary_flags; /* zero on standalone commands */


/* Final A: only a U-turn gets the two 200 ms pre-rolls,
 * suppressed if the planned heading points outside the board. */
static NavResult uturn_preroll(void)
{
    if(stop_requested()) return NAV_ABORTED;
    NavResult r=timed_drive(FOLLOW_SPEED,200UL);
    drive(0,0);
    if(r!=NAV_OK) return r;
    return push_pause();
}

static NavResult turn_at_junction(char direction)
{
    if(direction!='U') return turn_motion(direction,1);
    NavResult r=(current_boundary_flags&BOUNDARY_SKIP_FIRST)?push_pause():uturn_preroll();
    if(r==NAV_OK) r=turn_motion('X',1);
    if(r==NAV_OK) r=push_pause();
    if(r==NAV_OK) r=(current_boundary_flags&BOUNDARY_SKIP_SECOND)?push_pause():uturn_preroll();
    if(r==NAV_OK) r=turn_motion('X',1);
    drive(0,0);
    return r;
}

#include "adaptive_control.h"
#include "motion_control.h"
static AdaptiveModel active_model;
static uint8_t model_ready;

static void ensure_profile(void)
{
    if(!model_ready) {
        if(!load_teach_model(&active_model)) teach_new_profile(&active_model);
        model_ready=1;
    }
}

static NavResult move_one_edge(char action)
{
    uint8_t pushing=action>='a' && action<='z';
    if(pushing) action-='a'-'A';
    if(!model_ready || !valid_model(&active_model)) return NAV_TEACH_INVALID;
    if(stop_requested()) return NAV_ABORTED;
    if(action=='L' || action=='R' || action=='U') {
        NavResult r=turn_at_junction(action);
        drive(0,0);
        if(r!=NAV_OK) return r;
        r=push_pause();
        if(r!=NAV_OK) return r;
    } else if(action!='F') return NAV_BAD_PLAN;
    ledClear();status_led(0,32,0);
    NavResult result=(current_boundary_flags&BOUNDARY_TERMINAL)
        ?boundary_edge(&active_model):position_edge(&active_model);
    if(result==NAV_OK && pushing) result=push_extra_and_return(&active_model);
    drive(0,0);
    if(result!=NAV_OK) return result;
    return push_pause(); /* settle before next action or releasing IR token */
}

static int8_t hex_digit(char value)
{
    if (value >= '0' && value <= '9') {
        return value - '0';
    }
    if (value >= 'A' && value <= 'F') {
        return value - 'A' + 10;
    }
    return -1;
}

static uint8_t parse_hex(const char *input, uint8_t length, uint32_t *output)
{
    *output = 0;
    for (uint8_t i = 0; i < length; ++i) {
        int8_t digit = hex_digit(input[i]);
        if (digit < 0) {
            return 0;
        }
        *output = (*output << 4) | (uint8_t)digit;
    }
    return 1;
}

static uint16_t crc16(const char *bytes, uint16_t length)
{
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < length; ++i) {
        crc ^= (uint16_t)(uint8_t)bytes[i] << 8;
        for (uint8_t bit = 0; bit < 8; ++bit) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static uint8_t accept_payload(void)
{
    uint32_t expected_crc;
    if (load_length < 13 || (load_length - 13) % 2 != 0 ||
        payload[8] < '0' || payload[8] > '7' ||
        !parse_hex(payload, 8, &run_id) ||
        !parse_hex(payload + load_length - 4, 4, &expected_crc) ||
        crc16(payload, load_length - 4) != expected_crc) {
        return 0;
    }
    num_steps = (load_length - 13) / 2;
    own_slot = payload[8] - '0';
#ifdef POCKETBOT_BOUNDARY_FLAGS
    /* Flags describe exactly this verified tape, not subsequently uploaded routes. */
    if(sizeof(boundary_flags)-1!=num_steps || sizeof(startup_payload)-1!=load_length)return 0;
    for(uint16_t i=0;i<load_length;++i)
        if(payload[i]!=pgm_read_byte(startup_payload+i))return 0;
    for(uint8_t i=0;i<num_steps;++i){
        uint8_t f=pgm_read_byte(boundary_flags+i);
        if(f<'0'||f>'?')return 0;
    }
#endif
    for (uint8_t i = 0; i < num_steps; ++i) {
        const char *step = payload + 9 + 2 * i;
        char command = step[1] & 0xDF;
        if (step[0] < '0' || step[0] > '7' ||
            (command != 'F' && command != 'L' && command != 'R' && command != 'U')) {
            return 0;
        }
    }
    return 1;
}

static uint8_t owner(uint8_t step)
{
    return payload[9 + 2 * step] - '0';
}

static void send_token(uint8_t position)
{
    uint8_t message[IR_BYTES] = { IR_MAGIC, run_id >> 24, run_id >> 16, run_id >> 8,
                                  (uint8_t)run_id, position };
    drive(0, 0);
    /* The vendor receiver shares Timer 1 with clock and IR transmission. */
    irmShutdown();
    clockResume();
    for (uint8_t repeats = 0; repeats < 7; ++repeats) {
        check_power();
        irmSendBlocking(message, IR_BYTES);
        _delay_ms(80);
    }
    /* Finish listening after the transmitter's own signal has decayed. */
    irmInit(ir_buffer, IR_BYTES);
}

static NavResult wait_token(uint8_t expected)
{
    uint32_t start = clockMillis();
    uint32_t last_match = start;
    uint8_t granted = 0;
    status_led(18, 0, 28);
    while (clockMillis() - start < IR_TIMEOUT_MS) {
        if (buttonDown() || (serialRXAvailable() && serialRX() == '!')) {
            return NAV_ABORTED;
        }
        check_power();
        uint8_t token;
        if (received_token(&token)) {
            if (token == IR_STOP) {
                return NAV_ABORTED;
            }
            if (token == expected) {
                last_match = clockMillis();
                granted = 1;
            }
        }
        if (granted && clockMillis() - last_match >= IR_QUIET_MS) {
            return NAV_OK;
        }
        _delay_ms(2);
    }
    return NAV_IR_TIMEOUT;
}

static NavResult execute_plan(void)
{
    uint8_t cursor = 0;
    if (num_steps == 0) {
        return NAV_OK;
    }
    uint8_t actor_mask = 0;
    for (uint8_t i = 0; i < num_steps; ++i) {
        actor_mask |= (uint8_t)(1U << owner(i));
    }
    if ((actor_mask & (actor_mask - 1)) == 0 && owner(0) != own_slot) {
        /* The observer confirms completion when just one bot has moves. */
        return NAV_OK;
    }
    uint8_t uses_ir = (actor_mask & (actor_mask - 1)) != 0;
    uint8_t first_group = 1;
    for (;;) {
        while (cursor < num_steps && owner(cursor) != own_slot) {
            ++cursor;
        }
        if (!first_group || cursor != 0) {
            NavResult result = wait_token(cursor);
            if (result != NAV_OK || cursor == num_steps) {
                return result;
            }
        }
        first_group = 0;
        while (cursor < num_steps && owner(cursor) == own_slot) {
#ifdef POCKETBOT_BOUNDARY_FLAGS
            current_boundary_flags=(uint8_t)(pgm_read_byte(boundary_flags+cursor)-'0');
#endif
            NavResult result = move_one_edge(payload[10 + 2 * cursor]);
            current_boundary_flags=0;
            if (result != NAV_OK) {
                return result;
            }
            ++cursor;
            serialTX("STEP %u\r\n", (unsigned)cursor);
        }
        if (uses_ir) {
            send_token(cursor);
        }
        if (cursor == num_steps) {
            return NAV_OK;
        }
    }
}

static void wait_for_start(void)
{
    uint8_t receiving = 0;
    uint8_t overflow = 0;
    serialTX("READY\r\n");
    for (;;) {
        check_power();
        update_error_signal();
        if (buttonDown() && loaded && !receiving) {
            wait_for_button_state(1);
            uint32_t press_start=clockMillis();
            wait_for_button_state(0);
            if(clockMillis()-press_start>=TEACH_IDLE_RELEARN_MS) {
                /* Only at idle: no plan motion or IR ownership while teaching.
                 * Reposition at the plan's original start before a fresh tap. */
                teach_new_profile(&active_model);
                model_ready=1;
                status_led(0,26,26);
                continue;
            }
            return;
        }
        if (!serialRXAvailable()) {
            continue;
        }
        char ch = serialRX();
        if (ch == 'P') {
            receiving = 1;
            overflow = 0;
            loaded = 0;
            error_code = 0;
            status_led(0, 0, 10);
            load_length = 0;
        } else if (ch == '?') {
            serialTX("READY\r\n");
        } else if (ch == '!') {
            receiving = 0;
            loaded = 0;
            error_code = 0;
            status_led(0, 0, 10);
        } else if (receiving) {
            if (ch == '\n') {
                receiving = 0;
                loaded = !overflow && accept_payload();
                if (loaded) {
                    serialTX("LOADED %08lX %u %u\r\n", (unsigned long)run_id,
                             (unsigned)own_slot, (unsigned)num_steps);
                    status_led(0, 26, 26);
                } else {
                    serialTX("ERR BAD_PLAN\r\n");
                    start_error_signal(NAV_BAD_PLAN);
                }
            } else if (ch != '\r') {
                if (load_length < LOAD_CAPACITY) {
                    payload[load_length++] = ch;
                } else {
                    overflow = 1;
                }
            }
        }
    }
}

int main(void)
{
    motorInit();
    drive(0, 0);
    buttonInit();
    clockInit();
    adcInit();
    batteryInit();
    lineSensorInit();
    ledInit();
    PORTD |= _BV(PD0);
    serialInit();
    serialSetBaudRate(9600);
#if defined(POCKETBOT_TEST_ACTION) && (POCKETBOT_TEST_ACTION == 'T' || POCKETBOT_TEST_ACTION == 'P')
    run_adaptive_square_mode();
    return 0;
#endif

#ifdef POCKETBOT_TEST_ACTION
    /* Standalone CAL turns need black/white references but no teach run. */
    if (POCKETBOT_TEST_ACTION == 'F') ensure_profile();
    else if (!load_teach_model(&active_model)) calibrate();
    status_led(0, 0, 32);
    wait_for_tap();
    irmInit(ir_buffer, IR_BYTES);
    NavResult test_result;
    if (POCKETBOT_TEST_ACTION == 'F') {
        status_led(0, 32, 0);
        test_result = adaptive_edge(&active_model);
    } else if (POCKETBOT_TEST_ACTION == 'l' || POCKETBOT_TEST_ACTION == 'r' || POCKETBOT_TEST_ACTION == 'u') {
        test_result = turn_motion(POCKETBOT_TEST_ACTION == 'l' ? 'L' : (POCKETBOT_TEST_ACTION == 'r' ? 'R' : 'U'), 1);
    } else {
        test_result = turn_at_junction(POCKETBOT_TEST_ACTION);
    }
    drive(0, 0);
    irmShutdown();
    clockResume();
    if (test_result == NAV_OK) {
        status_led(0, 26, 26);
        serialTX("TEST DONE\r\n");
    } else {
        serialTX("ERR RUN %u\r\n", (unsigned)test_result);
        start_error_signal(test_result);
    }
    /* For safety, restart power to run the test again. No automatic motion. */
    for (;;) {
        check_power();
        update_error_signal();
        _delay_ms(5);
    }
#else
#ifdef POCKETBOT_STARTUP_PAYLOAD
    load_length = sizeof(startup_payload) - 1;
    if (load_length <= LOAD_CAPACITY) {
        for (uint16_t i = 0; i < load_length; ++i) {
            payload[i] = pgm_read_byte(startup_payload + i);
        }
        loaded = accept_payload();
    }
#endif

    ensure_profile();
    if(loaded) status_led(0,26,26);
    else status_led(0,0,10);
#ifdef POCKETBOT_STARTUP_PAYLOAD
    if (!loaded) start_error_signal(NAV_BAD_PLAN);
#endif
    for (;;) {
        wait_for_start();
        loaded = 0;
        irmInit(ir_buffer, IR_BYTES);
        serialTX("START\r\n");
        NavResult result = execute_plan();
        drive(0, 0);
        if (result == NAV_OK) {
            serialTX("DONE\r\n");
            status_led(0, 26, 26);
        } else {
            send_token(IR_STOP);
            serialTX("ERR RUN %u\r\n", (unsigned)result);
        }
        irmShutdown();
        clockResume();
        if (result != NAV_OK) start_error_signal(result);
        wait_for_button_state(0);
    }
#endif
}
