#ifndef LF_CALIB_H
#define LF_CALIB_H

/* ==========================================================
   CALIBRARE AUTOMATĂ (fără dependențe hardware)

   Robotul stă pe linie, apoi se rotește singur pe loc: întâi într-o parte
   până linia ajunge sub senzorul de margine, apoi în cealaltă parte până
   ajunge sub senzorul de pe marginea opusă, apoi revine pe centru. Între timp:
     - fiecare senzor își învață nivelul de fundal (cel mai des văzut)
       și deci nivelul de linie (celălalt);
     - senzorii care nu au văzut niciodată linia (blocați, prag greșit)
       sunt excluși;
     - se verifică în ce parte se mișcă linia când robotul virează. Dacă se
       mișcă invers (motoare inversate stânga/dreapta sau senzori în ordine
       inversă), direcția de virare se corectează automat.

   Intrare : octetul brut al pinilor, bit0 = S10 … bit7 = S17.
   Ieșire  : comanda motoarelor (stânga, dreapta) pe durata calibrării.
   ========================================================== */

#include <stdint.h>
#include "Config.h"
#include "lf_control.h"

/* Senzorii permiși (bit0 = S10): toți, minus cei din DEAD_SENSORS. */
#define LF_ENABLED_RAW ((uint8_t)(~(uint32_t)(DEAD_SENSORS) & 0xFFU))

typedef enum
{
    LF_CAL_STILL = 0,   /* stă pe loc: polaritate preliminară */
    LF_CAL_SWEEP1,      /* rotire într-o parte până iese linia */
    LF_CAL_SWEEP2,      /* rotire înapoi până iese linia prin partea opusă */
    LF_CAL_CENTER,      /* revine cu linia pe centru */
    LF_CAL_DONE
} lf_cal_phase_t;

typedef struct
{
    lf_cal_phase_t phase;
    uint32_t       phaseMs;      /* când a început faza curentă */
    uint32_t       samples;      /* eșantioane cu robotul în mișcare */
    uint32_t       ones[8];      /* de câte ori a fost 1 fiecare pin (în mișcare) */
    uint32_t       stillSamples;
    uint32_t       stillOnes[8]; /* de câte ori a fost 1 fiecare pin cât stă pe loc */
    uint8_t        onLine;       /* la sfârșitul fazei STILL linia era sub senzori */
    uint8_t        prelimInvert; /* 0x00 / 0xFF, din faza STILL */
    int8_t         edge1;        /* partea pe unde a ieșit linia în SWEEP1: -1 stânga, +1 dreapta, 0 deloc */
    uint8_t        seen;         /* linia a fost văzută măcar o dată */
    int32_t        lastPos;      /* ultima poziție a liniei (-350..350) */
    uint8_t        lost;         /* linia nu se vede acum */
    uint32_t       lostMs;       /* de când nu se vede */
    uint8_t        swept;        /* a ajuns pe ambele margini */
    uint32_t       sweep1Ms;     /* cât a durat SWEEP1 (centru -> margine) */
    uint32_t       sweep2Ms;     /* cât a durat SWEEP2 */
    lf_filter_t    filt;         /* același filtru anti-zgomot ca în cursă */
} lf_cal_t;

typedef struct
{
    uint8_t invert;    /* biți pe 1 = senzorul dă 0 pe linie (fundalul e 1); bit0 = S10 */
    uint8_t valid;     /* biți pe 1 = senzor folosit; bit0 = S10 */
    int8_t  steer;     /* +1 = virare ca în Config.h, -1 = virare inversată automat */
    uint8_t steerOk;   /* 1 = direcția de virare a fost verificată */
    uint8_t swept;     /* 1 = a trecut linia pe sub toți senzorii (margine la margine) */
    uint8_t fallback;  /* 1 = niciun senzor n-a văzut linia: doar polaritate globală */
    uint8_t onLine;    /* 0 = la început linia nu era sub senzori (robotul nu s-a rotit) */
} lf_cal_result_t;

/* Ordinea fizică: bit0 = senzorul din STÂNGA (aplică SENSORS_REVERSED). */
static inline uint8_t lf_order(uint8_t v)
{
#if SENSORS_REVERSED
    uint8_t r = 0U;
    for (uint32_t i = 0U; i < 8U; i++)
    {
        r = (uint8_t)((uint32_t)r | ((((uint32_t)v >> i) & 1U) << (7U - i)));
    }
    return r;
#else
    return v;
#endif
}

static inline uint32_t lf_popcount8(uint8_t v)
{
    uint32_t n = 0U;
    for (uint32_t i = 0U; i < 8U; i++)
    {
        n += ((uint32_t)v >> i) & 1U;
    }
    return n;
}

static inline void lf_cal_init(lf_cal_t *c, uint32_t nowMs)
{
    c->phase        = LF_CAL_STILL;
    c->phaseMs      = nowMs;
    c->samples      = 0U;
    for (uint32_t i = 0U; i < 8U; i++)
    {
        c->ones[i] = 0U;
    }
    c->stillSamples = 0U;
    for (uint32_t i = 0U; i < 8U; i++)
    {
        c->stillOnes[i] = 0U;
    }
    c->onLine       = 0U;
    c->prelimInvert = 0x00U;
    c->edge1        = 0;
    c->seen         = 0U;
    c->lastPos      = 0;
    c->lost         = 1U;
    c->lostMs       = nowMs;
    c->swept        = 0U;
    c->sweep1Ms     = 0U;
    c->sweep2Ms     = 0U;
    c->filt.a       = 0U;
    c->filt.b       = 0U;
}

static inline void lf_cal_enter(lf_cal_t *c, lf_cal_phase_t p, uint32_t nowMs)
{
    c->phase   = p;
    c->phaseMs = nowMs;
}

/* Rotire pe loc: dir = +1 -> stânga înainte, dreapta înapoi ("spre dreapta"). */
static inline lf_out_t lf_cal_rotate(int32_t dir)
{
    lf_out_t o;
    o.left  = (int16_t)(dir * CALIB_SPEED);
    o.right = (int16_t)(-dir * CALIB_SPEED);
    return o;
}

/* Un pas de calibrare. Se apelează la fiecare CONTROL_PERIOD_MS. */
static inline lf_out_t lf_cal_step(lf_cal_t *c, uint8_t raw, uint32_t nowMs)
{
    lf_out_t stop = {0, 0};
    uint32_t inPhase = nowMs - c->phaseMs;

    if (c->phase == LF_CAL_DONE)
    {
        return stop;
    }

    if (c->phase == LF_CAL_STILL)
    {
        for (uint32_t i = 0U; i < 8U; i++)
        {
            c->stillOnes[i] += ((uint32_t)raw >> i) & 1U;
        }
        c->stillSamples++;
        if (inPhase < CALIB_STILL_MS)
        {
            return stop;
        }

        /* nivelul stabil al fiecărui senzor cât a stat pe loc */
        uint8_t  level = 0x00U;
        uint32_t total = 0U;
        for (uint32_t i = 0U; i < 8U; i++)
        {
            total += c->stillOnes[i];
            if ((c->stillOnes[i] * 2U) > c->stillSamples)
            {
                level = (uint8_t)(level | (1U << i));
            }
        }
        /* polaritatea: din Config.h dacă e cunoscută; altfel majoritatea senzorilor BUNI
         * (fără cei din DEAD_SENSORS, care pot sta blocați) văd fundalul */
#if SENSOR_POLARITY == 1
        c->prelimInvert = 0x00U;
        (void)total;
#elif SENSOR_POLARITY == 2
        c->prelimInvert = 0xFFU;
        (void)total;
#else
        total = 0U;
        for (uint32_t i = 0U; i < 8U; i++)
        {
            if ((((uint32_t)LF_ENABLED_RAW >> i) & 1U) != 0U)
            {
                total += c->stillOnes[i];
            }
        }
        c->prelimInvert = (total * 2U > c->stillSamples * lf_popcount8(LF_ENABLED_RAW)) ? 0xFFU : 0x00U;
#endif

        /* linia trebuie să fie sub senzori, altfel nu se rotește */
        uint8_t line = lf_order((uint8_t)((uint8_t)(level ^ c->prelimInvert) & LF_ENABLED_RAW));
        int32_t gapPos;
        if (lf_popcount8(line) >= CROSS_MIN_SENSORS)
        {
            lf_cal_enter(c, LF_CAL_DONE, nowMs);
            return stop;
        }
        if (line != 0U)
        {
            (void)lf_position_masked(line, lf_order(LF_ENABLED_RAW), 0, &c->lastPos);
        }
        else if (lf_gap_position(lf_order(LF_ENABLED_RAW), 0, &gapPos) != 0U)
        {
            c->lastPos = gapPos;   /* linia e sub senzorii morți din mijloc */
        }
        else
        {
            lf_cal_enter(c, LF_CAL_DONE, nowMs);   /* nu e pe linie */
            return stop;
        }
        c->onLine = 1U;
        c->seen = 1U;
        c->lost = 0U;
        lf_cal_enter(c, LF_CAL_SWEEP1, nowMs);
        inPhase = 0U;
    }

    /* ---------- statistici pe fiecare senzor (doar în mișcare) ---------- */
    c->samples++;
    for (uint32_t i = 0U; i < 8U; i++)
    {
        c->ones[i] += ((uint32_t)raw >> i) & 1U;
    }

    /* ---------- poziția liniei, cu polaritatea preliminară și filtrul anti-zgomot ---------- */
    uint8_t line = lf_filter(&c->filt, lf_order((uint8_t)((uint8_t)(raw ^ c->prelimInvert) & LF_ENABLED_RAW)));
    int32_t edge = 0;   /* linia a ajuns pe margine: -1 stânga, +1 dreapta */

    int32_t pos = 0;
    int32_t gapPos;
    if ((line == 0U) && (lf_gap_position(lf_order(LF_ENABLED_RAW), c->lastPos, &gapPos) != 0U))
    {
        line = 0x01U;   /* trece pe sub senzorii morți: nu e pierdută, e la mijlocul golului */
        pos  = gapPos;
    }
    else if (line != 0U)
    {
        (void)lf_position_masked(line, lf_order(LF_ENABLED_RAW), c->lastPos, &pos);   /* senzorii morți nu rup linia */
        if (lf_abs(pos - c->lastPos) > CALIB_MAX_JUMP)
        {
            line = 0U;   /* salt brusc = zgomot, nu linia (linia se mișcă treptat) */
        }
    }

    if (line != 0U)
    {
        c->lastPos = pos;
        c->seen    = 1U;
        c->lost    = 0U;
        if (lf_abs(pos) >= CALIB_EDGE_ERR)
        {
            edge = (pos > 0) ? 1 : -1;   /* linia e sub senzorul de margine */
        }
    }
    else
    {
        if (c->lost == 0U)
        {
            c->lost   = 1U;
            c->lostMs = nowMs;
        }
        /* senzorul de margine nu a văzut-o (ex. defect), dar linia a ieșit pe partea aceea */
        if ((c->seen != 0U) && ((nowMs - c->lostMs) >= CALIB_LOST_MS) && (lf_abs(c->lastPos) >= CALIB_EDGE_ERR / 2))
        {
            edge = (c->lastPos > 0) ? 1 : -1;
        }
    }

    switch (c->phase)
    {
        case LF_CAL_SWEEP1:
            if (edge != 0)
            {
                c->edge1    = (int8_t)edge;
                c->sweep1Ms = inPhase;
                lf_cal_enter(c, LF_CAL_SWEEP2, nowMs);
                return lf_cal_rotate(-1);
            }
            if (inPhase >= CALIB_TURN_MS)
            {
                lf_cal_enter(c, LF_CAL_DONE, nowMs);   /* nu s-a rotit sau nu vede linia */
                return stop;
            }
            return lf_cal_rotate(1);

        case LF_CAL_SWEEP2:
        {
            /* de la o margine la cealaltă ~2 x SWEEP1; peste 3 x înseamnă că a pierdut urma liniei */
            uint32_t limit = 3U * c->sweep1Ms + 100U;
            if (limit > 2U * CALIB_TURN_MS)
            {
                limit = 2U * CALIB_TURN_MS;
            }
            if ((edge == -c->edge1) || (inPhase >= limit))
            {
                c->swept    = (edge == -c->edge1) ? 1U : 0U;
                c->sweep2Ms = inPhase;
                lf_cal_enter(c, LF_CAL_CENTER, nowMs);
                return lf_cal_rotate(1);
            }
            return lf_cal_rotate(-1);
        }

        case LF_CAL_CENTER:
            /* revine cel mult cât s-a rotit în SWEEP2 (adică înapoi la marginea din SWEEP1) */
            if (((c->lost == 0U) && (lf_abs(c->lastPos) <= CALIB_CENTER_ERR)) || (inPhase >= c->sweep2Ms))
            {
                lf_cal_enter(c, LF_CAL_DONE, nowMs);
                return stop;
            }
            return lf_cal_rotate(1);

        default:
            lf_cal_enter(c, LF_CAL_DONE, nowMs);
            return stop;
    }
}

static inline lf_cal_result_t lf_cal_result(const lf_cal_t *c)
{
    lf_cal_result_t r;
    uint8_t bg    = 0x00U;
    uint8_t valid = 0x00U;

    for (uint32_t i = 0U; i < 8U; i++)
    {
        uint32_t ones     = c->ones[i];
        uint32_t zeros    = c->samples - ones;
        uint32_t minority = (ones < zeros) ? ones : zeros;

        if (ones > zeros)
        {
            bg = (uint8_t)(bg | (1U << i));
        }
        if (minority >= CALIB_MIN_SAMPLES)
        {
            valid = (uint8_t)(valid | (1U << i));   /* a văzut și fundal, și linie */
        }
    }

    r.swept   = c->swept;
    r.onLine  = c->onLine;
    r.steerOk = (c->edge1 != 0) ? 1U : 0U;
    /* rotire "spre dreapta" (dir = +1) -> linia trebuie să iasă prin STÂNGA (edge1 = -1) */
    r.steer   = (c->edge1 > 0) ? (int8_t)-1 : (int8_t)1;

    if (valid == 0x00U)
    {
        /* robotul nu s-a mișcat sau nu a văzut linia: doar polaritatea globală */
        r.fallback = 1U;
        r.invert   = c->prelimInvert;
        r.valid    = (uint8_t)~DEAD_SENSORS;
    }
    else
    {
        r.fallback = 0U;
        r.invert   = bg;
        r.valid    = (uint8_t)(valid & (uint8_t)~DEAD_SENSORS);
        if (c->swept == 0U)
        {
            /* linia n-a trecut pe sub toți senzorii: cei nevăzuți nu sunt neapărat defecți */
            r.valid = (uint8_t)~DEAD_SENSORS;
        }
    }

#if SENSOR_POLARITY == 1
    r.invert = 0x00U;
#elif SENSOR_POLARITY == 2
    r.invert = 0xFFU;
#endif
#if !CALIB_AUTO_STEER
    r.steer = 1;
#else
    if (r.steerOk == 0U)
    {
        r.steer = STEER_INVERT ? (int8_t)-1 : (int8_t)1;   /* rotirea n-a putut afla: ca în Config.h */
    }
#endif

    return r;
}

/* ==========================================================
   CALIBRARE MANUALĂ: robotul ținut pe NEGRU, apoi pe ALB
   ========================================================== */

typedef struct
{
    uint32_t samples;
    uint32_t ones[8];   /* de câte ori a fost 1 fiecare pin; bit0 = S10 */
} lf_cal_acc_t;

static inline void lf_acc_reset(lf_cal_acc_t *a)
{
    a->samples = 0U;
    for (uint32_t i = 0U; i < 8U; i++)
    {
        a->ones[i] = 0U;
    }
}

static inline void lf_acc_add(lf_cal_acc_t *a, uint8_t raw)
{
    a->samples++;
    for (uint32_t i = 0U; i < 8U; i++)
    {
        a->ones[i] += ((uint32_t)raw >> i) & 1U;
    }
}

/* Nivelul majoritar al pinului i (1 sau 0). */
static inline uint32_t lf_acc_level(const lf_cal_acc_t *a, uint32_t i)
{
    return ((a->ones[i] * 2U) > a->samples) ? 1U : 0U;
}

/* 1 = pinul i a stat pe același nivel în cel puțin CALIB_STABLE_PCT % din citiri. */
static inline uint32_t lf_acc_stable(const lf_cal_acc_t *a, uint32_t i)
{
    uint32_t ones  = a->ones[i];
    uint32_t major = (ones * 2U > a->samples) ? ones : (a->samples - ones);
    return ((major * 100U) >= (a->samples * CALIB_STABLE_PCT)) ? 1U : 0U;
}

/* Un senzor e bun dacă dă niveluri diferite pe negru și pe alb, stabil pe fiecare.
 * onLine = 1 dacă măcar un senzor e bun (calibrarea e valabilă). */
static inline lf_cal_result_t lf_cal_manual(const lf_cal_acc_t *black, const lf_cal_acc_t *white)
{
    lf_cal_result_t r;
    uint8_t valid    = 0x00U;
    uint8_t blackLvl = 0x00U;
    uint8_t whiteLvl = 0x00U;

    for (uint32_t i = 0U; i < 8U; i++)
    {
        uint32_t b = lf_acc_level(black, i);
        uint32_t w = lf_acc_level(white, i);

        blackLvl = (uint8_t)(blackLvl | (b << i));
        whiteLvl = (uint8_t)(whiteLvl | (w << i));
        if ((b != w) && (lf_acc_stable(black, i) != 0U) && (lf_acc_stable(white, i) != 0U))
        {
            valid = (uint8_t)(valid | (1U << i));
        }
    }

    /* linie = pinul are nivelul culorii liniei; invert = nivelul fundalului */
#if LINE_IS_BLACK
    r.invert = whiteLvl;
#else
    r.invert = blackLvl;
#endif
    valid      = (uint8_t)(valid & (uint8_t)~DEAD_SENSORS);
    r.valid    = (valid != 0x00U) ? valid : (uint8_t)~DEAD_SENSORS;
    r.onLine   = (valid != 0x00U) ? 1U : 0U;
    r.fallback = 0U;
    r.steer    = 1;     /* fără rotire: virajul rămâne cel din Config.h */
    r.steerOk  = 0U;
    r.swept    = 0U;

#if SENSOR_POLARITY == 1
    r.invert = 0x00U;
#elif SENSOR_POLARITY == 2
    r.invert = 0xFFU;
#endif

    return r;
}

/* Octet de linie calibrat: bit = 1 înseamnă linie, bit0 = senzorul din stânga. */
static inline uint8_t lf_cal_line(const lf_cal_result_t *r, uint8_t raw)
{
    return lf_order((uint8_t)((uint8_t)(raw ^ r->invert) & r->valid));
}

#endif /* LF_CALIB_H */
