#ifndef LF_CONTROL_H
#define LF_CONTROL_H

/* ==========================================================
   ALGORITMUL DE URMĂRIRE A LINIEI (fără dependențe hardware)
   Intrare : octetul senzorilor, bit0 = senzorul din STÂNGA,
             bit = 1 înseamnă "linie detectată".
   Ieșire  : viteza roții stângi și a roții drepte (-100..100).
   ========================================================== */

#include <stdint.h>
#include "Config.h"

#define LF_ERR_MAX   350
#define LF_D_SAMPLES ((D_WINDOW_MS / CONTROL_PERIOD_MS) > 0U ? (D_WINDOW_MS / CONTROL_PERIOD_MS) : 1U)
#define LF_HIST_SIZE 32U   /* putere a lui 2, >= LF_D_SAMPLES */

#if (LF_D_SAMPLES >= LF_HIST_SIZE)
#error "D_WINDOW_MS / CONTROL_PERIOD_MS trebuie sa fie < 32"
#endif

typedef struct
{
    int16_t  hist[LF_HIST_SIZE]; /* istoric erori pentru derivată */
    uint32_t histIdx;
    int16_t  lastErr;            /* ultima eroare validă (linie văzută) */
    uint32_t lostSinceMs;        /* momentul în care s-a pierdut linia */
    uint32_t straightMs;         /* de cât timp merge drept */
    int32_t  baseQ8;             /* viteza de bază curentă (x256), pentru accelerare lină */
    uint8_t  lost;               /* 1 = linia nu e văzută acum */
} lf_state_t;

typedef struct
{
    int16_t left;
    int16_t right;
} lf_out_t;

static inline int32_t lf_clamp(int32_t v, int32_t lo, int32_t hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static inline int32_t lf_abs(int32_t v)
{
    return (v < 0) ? -v : v;
}

static inline void lf_init(lf_state_t *s)
{
    for (uint32_t i = 0U; i < LF_HIST_SIZE; i++)
    {
        s->hist[i] = 0;
    }
    s->histIdx     = 0U;
    s->lastErr     = 0;
    s->lostSinceMs = 0U;
    s->straightMs  = 0U;
    s->baseQ8      = 0;     /* pornește de la 0 și accelerează */
    s->lost        = 0U;
}

/* Limitează vitezele păstrând diferența dintre roți (direcția virajului). */
static inline lf_out_t lf_limit(int32_t left, int32_t right)
{
    lf_out_t o;

    if (left > MAX_SPEED)  { right -= left - MAX_SPEED;  left  = MAX_SPEED; }
    if (right > MAX_SPEED) { left  -= right - MAX_SPEED; right = MAX_SPEED; }

    o.left  = (int16_t)lf_clamp(left,  -MAX_REVERSE, MAX_SPEED);
    o.right = (int16_t)lf_clamp(right, -MAX_REVERSE, MAX_SPEED);
    return o;
}

/* Compensează zona moartă a motoarelor: 1..100 -> DEADBAND..100. */
static inline int16_t lf_deadband(int16_t v)
{
    if (v == 0)
    {
        return 0;
    }
    int32_t mag = lf_abs(v);
    mag = MOTOR_DEADBAND + (mag * (100 - MOTOR_DEADBAND)) / 100;
    if (mag > 100)
    {
        mag = 100;
    }
    return (int16_t)((v > 0) ? mag : -mag);
}

/* Filtru anti-zgomot: fiecare senzor = majoritatea ultimelor 3 citiri (întârziere 1 ciclu). */
typedef struct
{
    uint8_t a;
    uint8_t b;
} lf_filter_t;

static inline uint8_t lf_filter(lf_filter_t *f, uint8_t c)
{
    uint8_t m = (uint8_t)((f->a & f->b) | (f->b & c) | (f->a & c));
    f->a = f->b;
    f->b = c;
    return m;
}

/* Poziția liniei din senzori.
 * Dacă apar mai multe grupuri de senzori activi (zgomot, marcaje laterale, ramificații),
 * se alege grupul cel mai apropiat de poziția anterioară.
 * Returnează numărul total de senzori activi. */
static inline uint32_t lf_position(uint8_t sensors, int32_t prevPos, int32_t *pos)
{
    static const int16_t kWeight[8] = {-350, -250, -150, -50, 50, 150, 250, 350};

    uint32_t total    = 0U;
    int32_t  bestPos  = 0;
    int32_t  bestDist = 0x7FFFFFFF;
    int32_t  runSum   = 0;
    int32_t  runLen   = 0;

    for (uint32_t i = 0U; i <= 8U; i++)
    {
        uint32_t on = (i < 8U) ? ((sensors >> i) & 1U) : 0U;
        if (on != 0U)
        {
            runSum += kWeight[i];
            runLen++;
            total++;
        }
        else if (runLen > 0)
        {
            int32_t c = runSum / runLen;
            int32_t d = lf_abs(c - prevPos);
            if (d < bestDist)
            {
                bestDist = d;
                bestPos  = c;
            }
            runSum = 0;
            runLen = 0;
        }
    }

    *pos = bestPos;
    return total;
}

/* Viteza de bază: accelerare lină, boost pe drept, încetinire în curbe. */
static inline int32_t lf_base_speed(lf_state_t *s, int32_t err)
{
    if (lf_abs(err) <= BOOST_ERR)
    {
        if (s->straightMs < 0xFFFF0000U)
        {
            s->straightMs += CONTROL_PERIOD_MS;
        }
    }
    else
    {
        s->straightMs = 0U;
    }

    int32_t targetQ8 = ((s->straightMs >= BOOST_AFTER_MS) ? BOOST_SPEED : BASE_SPEED) * 256;
    const int32_t stepQ8 = (ACCEL_PER_S * 256 * (int32_t)CONTROL_PERIOD_MS) / 1000;

    if (s->baseQ8 < targetQ8)
    {
        s->baseQ8 += (stepQ8 > 0) ? stepQ8 : 1;     /* accelerează treptat */
        if (s->baseQ8 > targetQ8)
        {
            s->baseQ8 = targetQ8;
        }
    }
    else
    {
        s->baseQ8 = targetQ8;                       /* încetinește imediat */
    }

    return (s->baseQ8 / 256) - (lf_abs(err) * CURVE_SLOWDOWN) / LF_ERR_MAX;
}

/* Un pas de control. Se apelează la fiecare CONTROL_PERIOD_MS. */
static inline lf_out_t lf_step(lf_state_t *s, uint8_t sensors, uint32_t nowMs)
{
    lf_out_t out;

    /* ---------- Linia nu se vede ---------- */
    if (sensors == 0U)
    {
        if (s->lost == 0U)
        {
            s->lost        = 1U;
            s->lostSinceMs = nowMs;
        }

        uint32_t lostMs = nowMs - s->lostSinceMs;
        s->straightMs   = 0U;

        if (lostMs >= LOST_STOP_MS)
        {
            s->baseQ8 = 0;   /* la regăsire pornește din nou lin */
            out.left  = 0;   /* robot ridicat sau ieșit de pe traseu: oprește */
            out.right = 0;
            return out;
        }

        if ((lf_abs(s->lastErr) < LOST_CENTER_ERR) && (lostMs < LOST_STRAIGHT_MS))
        {
            int16_t v = (int16_t)(s->baseQ8 / 256);   /* gol scurt în linie: continuă drept */
            out.left  = v;
            out.right = v;
            return out;
        }

        /* rotire pe loc spre partea unde a fost văzută linia ultima dată */
        if (s->baseQ8 > BASE_SPEED * 256)
        {
            s->baseQ8 = BASE_SPEED * 256;
        }
        if (s->lastErr >= 0)
        {
            out.left  = SEARCH_SPEED;
            out.right = -SEARCH_SPEED;
        }
        else
        {
            out.left  = -SEARCH_SPEED;
            out.right = SEARCH_SPEED;
        }
        return out;
    }

    s->lost = 0U;

    /* ---------- Poziția liniei ---------- */
    int32_t  pos;
    uint32_t cnt = lf_position(sensors, s->lastErr, &pos);
    int32_t  err;

    if (cnt >= CROSS_MIN_SENSORS)
    {
        err = 0;                    /* intersecție: mergi drept, păstrează lastErr */
    }
    else
    {
        err = pos;                  /* -350 .. +350, pozitiv = linia e în dreapta */
        s->lastErr = (int16_t)err;
    }

    /* ---------- Regulator PD (derivată pe fereastra D_WINDOW_MS) ---------- */
    uint32_t oldIdx = (s->histIdx - LF_D_SAMPLES) & (LF_HIST_SIZE - 1U);
    int32_t  dErr   = err - s->hist[oldIdx];
    s->hist[s->histIdx & (LF_HIST_SIZE - 1U)] = (int16_t)err;
    s->histIdx++;

    int32_t corr = (KP * err + KD * dErr) / 100;
    int32_t base = lf_base_speed(s, err);

    /* linia în dreapta (err > 0) -> roata stângă mai repede -> virează dreapta */
    return lf_limit(base + corr, base - corr);
}

#endif /* LF_CONTROL_H */
