#ifndef POCKETBOT_ADAPTIVE_MODEL_H
#define POCKETBOT_ADAPTIVE_MODEL_H
#include <stdint.h>

#define TEACH_MIN_MS 350U
#define TEACH_MAX_MS 4500U
#define TEACH_BINS 31U
#define TEACH_MIN_CONTRAST 15U
#define TEACH_MAX_EDGE_MS 6000UL
#define TEACH_MAX_SAMPLES 600U

typedef struct {
    uint16_t cell_ms, arrival_ms, line, crossing, threshold;
} AdaptiveModel;

static inline uint16_t darkness_sum(const uint8_t v[3])
{
    return (uint16_t)v[0] + v[1] + v[2];
}
static inline uint8_t valid_model(const AdaptiveModel *p)
{
    return p->cell_ms >= TEACH_MIN_MS && p->cell_ms <= TEACH_MAX_MS &&
           p->arrival_ms >= TEACH_MIN_MS && p->arrival_ms <= TEACH_MAX_MS &&
           (uint32_t)p->arrival_ms*100 >= (uint32_t)p->cell_ms*35 &&
           (uint32_t)p->arrival_ms*100 <= (uint32_t)p->cell_ms*150 &&
           p->crossing <= 300 && p->line <= 300 &&
           p->crossing >= p->line + TEACH_MIN_CONTRAST &&
           p->threshold > p->line && p->threshold <= p->crossing;
}

/* Only learn from three mutually consistent, human-labelled crossings.
 * Low/white gap samples are omitted from the straight-road histogram.
 * Use its 70th percentile and the weakest two-reading crossing peak. */
static inline uint8_t make_model(AdaptiveModel *p, const uint16_t t[3],
    const uint16_t peak[3], const uint16_t hist[TEACH_BINS])
{
    if (t[0] >= t[1] || t[1] >= t[2]) return 0;
    uint16_t d1=t[1]-t[0], d2=t[2]-t[1];
    if (d1<TEACH_MIN_MS || d2<TEACH_MIN_MS || d1>TEACH_MAX_MS || d2>TEACH_MAX_MS) return 0;
    uint16_t avg=(d1+d2)/2;
    uint16_t difference=d1>d2?d1-d2:d2-d1;
    if ((uint32_t)difference*100 > (uint32_t)avg*40) return 0;
    uint16_t count=0, c=0;
    for (uint8_t i=0;i<TEACH_BINS;++i) count+=hist[i];
    if (count<10) return 0;
    uint16_t quantile=(uint16_t)(((uint32_t)count*70+99)/100);
    uint16_t line=300;
    for (uint8_t i=0;i<TEACH_BINS;++i) {
        c+=hist[i];
        if(c>=quantile) {line=i==30?300:i*10+9;break;}
    }
    uint16_t crossing=peak[0];
    for(uint8_t i=1;i<3;++i) if(peak[i]<crossing) crossing=peak[i];
    if (crossing<line+TEACH_MIN_CONTRAST || crossing>300) return 0;
    p->cell_ms=avg; p->arrival_ms=t[0]; p->line=line; p->crossing=crossing;
    p->threshold=line+(crossing-line)/2;
    return valid_model(p);
}
static inline uint16_t window_start(const AdaptiveModel *p)
{
    uint16_t a=(uint16_t)((uint32_t)p->arrival_ms*60/100); /* CHANGED (not NTNU): was 75; a robot that drives straighter arrives earlier */
    return a<300?300:a;
}
static inline uint16_t window_end(const AdaptiveModel *p)
{
    return (uint16_t)((uint32_t)p->arrival_ms*130/100);
}
/* No fixed per-sensor crossing criterion, no time-only success. */
static inline uint8_t adaptive_crossing(const AdaptiveModel *p, uint8_t *stable,
                                        uint32_t elapsed, uint16_t sum)
{
    if(elapsed<window_start(p) || elapsed>window_end(p) || sum<p->threshold) {
        *stable=0;
        return 0;
    }
    if(*stable<2) ++*stable;
    return *stable==2;
}
#endif
