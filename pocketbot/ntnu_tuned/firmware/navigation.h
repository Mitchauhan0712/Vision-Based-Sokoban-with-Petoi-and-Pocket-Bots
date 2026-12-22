#ifndef POCKETBOT_NAVIGATION_H
#define POCKETBOT_NAVIGATION_H

#include <stdint.h>

/* Classify the stripe after the time-controlled turn has stopped.
 * This cannot prove absolute heading; a bounded correction is only allowed
 * when a clear side signal provides a direction. */
typedef enum {
    ALIGN_UNKNOWN,
    ALIGN_CENTER,
    ALIGN_WHITE,
    ALIGN_LEFT,
    ALIGN_RIGHT
} TurnAlignment;

static inline TurnAlignment turn_alignment(const uint8_t values[3])
{
    int16_t left = values[0], middle = values[1], right = values[2];
    int16_t balance = left - right;
    if (left <= 25 && middle <= 25 && right <= 25) {
        return ALIGN_WHITE; /* no directional evidence after timed rotation */
    }
    if (middle >= 45 && balance >= -40 && balance <= 40 &&
            middle + 20 >= left && middle + 20 >= right) {
        return ALIGN_CENTER;
    }
    if (left >= 45 && left - right >= 25 && left - middle > 20) {
        return ALIGN_LEFT;
    }
    if (right >= 45 && right - left >= 25 && right - middle > 20) {
        return ALIGN_RIGHT;
    }
    return ALIGN_UNKNOWN;
}

/* Identify the next junction without requiring two complete white gaps.
 * LED sensor diagnostic: red >=45, yellow 26..44, green <=25.
 * The center plus either side is a junction candidate. First require
 * three consecutive centered road samples (sides not red) to arm.
 * Ignore junction candidates in the first 300 ms; then two agreeing
 * junction samples finish one edge. */
#define EDGE_ACCEPT_MIN_MS 300UL
typedef enum {
    EDGE_LEAVE_NODE,
    EDGE_SEEK_NODE,
    EDGE_DONE
} EdgePhase;

typedef struct {
    EdgePhase phase;
    uint8_t stable;
} EdgeTracker;

static inline uint8_t edge_junction(const uint8_t v[3])
{
    return v[1] >= 45 && (v[0] >= 45 || v[2] >= 45);
}

/* CHANGED (not NTNU): the steering pauses only on a real crossbar (black on BOTH sides). With one side sensor the robot is simply beside
 * the line and must steer back; pausing there left it crooked at every crossing (seen on film, 21 Dec 2026). */
static inline uint8_t steering_pause(const uint8_t v[3])
{
    return v[0] >= 45 && v[1] >= 45 && v[2] >= 45;
}

static inline uint8_t edge_centered_road(const uint8_t v[3])
{
    return v[1] >= 45 && v[0] < 45 && v[2] < 45;
}

static inline uint8_t edge_sample(EdgeTracker *state, const uint8_t values[3], uint32_t elapsed_ms)
{
    if (state->phase == EDGE_DONE) return 1;
    if (state->phase == EDGE_SEEK_NODE && elapsed_ms < EDGE_ACCEPT_MIN_MS) {
        state->stable = 0;
        return 0;
    }
    uint8_t matches = state->phase == EDGE_LEAVE_NODE ?
                      edge_centered_road(values) : edge_junction(values);
    if (!matches) {
        state->stable=0;
        return 0;
    }
    uint8_t needed = state->phase == EDGE_LEAVE_NODE ? 3 : 2;
    if (++state->stable >= needed) {
        state->stable=0;
        state->phase=(EdgePhase)(state->phase+1);
    }
    return state->phase == EDGE_DONE;
}

/* n short red flashes and a long pause; independently testable. */
static inline uint8_t error_led_on(uint8_t code, uint32_t elapsed)
{
    if (!code) return 0;
    uint32_t pulse_window = 400UL * code;
    uint32_t phase = elapsed % (pulse_window + 1400UL);
    return phase < pulse_window && phase % 400UL < 180UL;
}

#endif
