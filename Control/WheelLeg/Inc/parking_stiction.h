#ifndef PARKING_STICTION_H
#define PARKING_STICTION_H

#include <math.h>
#include <stdint.h>

#define PARK_STICTION_MAX_NM 0.008f
#define PARK_STICTION_FRACTION 0.90f
#define PARK_STICTION_BEGIN_IQ_A 0.040f
#define PARK_STICTION_FULL_IQ_A  0.080f
#define PARK_STICTION_OPPOSING_IQ_A 0.020f
#define PARK_STICTION_MAX_ANGLE_RAD 0.0016f
#define PARK_STICTION_MAX_SPEED_RAD_S 0.15f
#define PARK_STICTION_REARM_SPEED_RAD_S 0.080f
#define PARK_STICTION_BOOST_MS 90U
#define PARK_STICTION_RISE_S 0.020f
#define PARK_STICTION_FADE_S 0.020f

typedef struct {
    float angle_rad, speed_rad_s, actual_iq_a;
    uint32_t tick_ms, frame_count;
} ParkingStictionSample;

typedef struct {
    float angle_rad, last_angle_rad, boost_nm;
    uint32_t last_frame, last_tick_ms, boost_since_ms;
    int direction;
    unsigned sampled, assisting, exhausted;
} ParkingStiction;

static inline float ParkingStiction_Cap(float base_nm, float headroom_nm)
{
    return fminf(headroom_nm,fminf(PARK_STICTION_MAX_NM,PARK_STICTION_FRACTION*fabsf(base_nm)));
}

static inline float ParkingStiction_Slew(float boost_nm, float target_nm, float cap_nm, uint32_t period_ms)
{
    const float dt=period_ms*.001f;
    if(boost_nm<target_nm) boost_nm=fminf(target_nm,boost_nm+(PARK_STICTION_MAX_NM/PARK_STICTION_RISE_S)*dt);
    else boost_nm=fmaxf(target_nm,boost_nm-(PARK_STICTION_MAX_NM/PARK_STICTION_FADE_S)*dt);
    return fminf(cap_nm,boost_nm);
}

/* Return aid in the existing model torque direction. Motor current polarity
 * has already been applied to base_iq by the caller. At near-zero speed,
 * help a meaningful correction immediately, even if actual Iq is still rising. */
static inline float ParkingStiction_Update(ParkingStiction *s, const ParkingStictionSample *sample,
                                            float base_nm, float base_iq_a, float headroom_nm,
                                            uint32_t period_ms)
{
    if(!sample || !period_ms || period_ms>10U ||
       !isfinite(sample->angle_rad) || !isfinite(sample->speed_rad_s) ||
       !isfinite(sample->actual_iq_a) || !isfinite(base_nm) || !isfinite(base_iq_a) ||
       !isfinite(headroom_nm) || headroom_nm<=0 || base_nm==0.0f || base_iq_a==0.0f ||
       sample->actual_iq_a * copysignf(1.0f,base_iq_a)<-PARK_STICTION_OPPOSING_IQ_A) {
        *s=(ParkingStiction){0};
        return 0;
    }
    const int direction=base_nm>0 ? 1 : -1;
    if(s->direction!=direction) {
        *s=(ParkingStiction){.direction=direction};
    }
    const float demand=fminf(1.0f,fmaxf(0.0f,
        (fabsf(base_iq_a)-PARK_STICTION_BEGIN_IQ_A)/(PARK_STICTION_FULL_IQ_A-PARK_STICTION_BEGIN_IQ_A)));
    if(!s->sampled || sample->frame_count!=s->last_frame) {
        if(s->sampled && (sample->tick_ms-s->last_tick_ms)>15U)
            *s=(ParkingStiction){.direction=direction};

        const float speed=fabsf(sample->speed_rad_s);
        const unsigned stepped=s->sampled &&
            fabsf(remainderf(sample->angle_rad-s->last_angle_rad,6.28318530718f))>
                PARK_STICTION_MAX_ANGLE_RAD;
        const unsigned moved=s->assisting &&
            fabsf(remainderf(sample->angle_rad-s->angle_rad,6.28318530718f))>
                PARK_STICTION_MAX_ANGLE_RAD;
        s->last_frame=sample->frame_count;
        s->last_tick_ms=sample->tick_ms;
        s->last_angle_rad=sample->angle_rad;
        s->sampled=1U;

        if(speed>PARK_STICTION_MAX_SPEED_RAD_S || moved || stepped) {
            s->assisting=0U;
            s->exhausted=0U;
        } else if(!s->assisting && !s->exhausted && s->boost_nm==0.0f &&
                  speed<=PARK_STICTION_REARM_SPEED_RAD_S && demand>0.0f) {
            s->angle_rad=sample->angle_rad;
            s->boost_since_ms=sample->tick_ms;
            s->assisting=1U;
        }
        if(s->assisting && sample->tick_ms-s->boost_since_ms>=PARK_STICTION_BOOST_MS) {
            s->assisting=0U;
            s->exhausted=1U;
        }
    }

    if(demand==0.0f && s->boost_nm==0.0f) s->assisting=s->exhausted=0U;
    const float cap=ParkingStiction_Cap(base_nm,headroom_nm);
    const float target=s->assisting ? demand*cap : 0.0f;
    s->boost_nm=ParkingStiction_Slew(s->boost_nm,target,cap,period_ms);
    return direction*s->boost_nm;
}

#endif
