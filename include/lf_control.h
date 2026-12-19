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
    uint8_t  mask;               /* senzori funcționali, bit0 = stânga (0 = senzor mort, ignorat) */
    uint32_t crossMin;           /* câți senzori activi înseamnă intersecție */
    int32_t  boostErr;           /* |eroare| sub asta = "drept" (mai mare dacă mijlocul e mort) */
    int32_t  errFQ8;             /* eroarea filtrată (x256) */
    int32_t  iAcc;               /* integrala erorii filtrate (eroare x ms) */
    int32_t  corrPrev;           /* corecția din ciclul anterior (pentru limitarea vitezei de viraj) */
    int32_t  setpoint;           /* unde ține linia (0 = centru; deplasat dacă un senzor din mijloc e mort) */
    int32_t  fixedBase;          /* > 0: viteză de bază fixă (maze), fără boost */
    uint32_t gapMaxMs;           /* cât timp poate fi linia "sub senzorii morți" până e pierdută */
    uint8_t  dark;               /* 1 = niciun senzor bun nu vede linia acum */
    uint32_t darkSinceMs;        /* de când nu se vede */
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
    s->mask        = 0xFFU;
    s->crossMin    = CROSS_MIN_SENSORS;
    s->boostErr    = BOOST_ERR;
    s->errFQ8      = 0;
    s->iAcc        = 0;
    s->corrPrev    = 0;
    s->setpoint    = 0;
    s->fixedBase   = 0;
    s->gapMaxMs    = DEAD_GAP_MS;
    s->dark        = 0U;
    s->darkSinceMs = 0U;
}

/* Senzorii funcționali (bit0 = stânga). Cei lipsă sunt ignorați: nu rup linia în două,
 * iar când linia trece pe sub ei, poziția e estimată (vezi lf_gap_position). */
static inline void lf_set_mask(lf_state_t *s, uint8_t mask)
{
    uint32_t n = 0U;
    for (uint32_t i = 0U; i < 8U; i++)
    {
        n += ((uint32_t)mask >> i) & 1U;
    }
    s->mask     = (n > 0U) ? mask : 0xFFU;
    s->crossMin = ((n > 0U) && (n < CROSS_MIN_SENSORS)) ? n : CROSS_MIN_SENSORS;

    /* mijlocul mort (S13 sau S14): pe drept linia sare între gol (0) și vecini (~±116),
     * deci "drept" trebuie să accepte și erorile astea, altfel boost-ul nu intră niciodată */
    s->boostErr = BOOST_ERR;
    s->setpoint = 0;

    /* un singur senzor din mijloc mort (S13 sau S14): linia ținută sub perechea bună de
     * lângă centru (de ex. S14+S15), ca să fie văzută mereu, nu pe marginea golului */
    uint32_t c3 = ((uint32_t)s->mask >> 3) & 1U;   /* poziția -50 */
    uint32_t c4 = ((uint32_t)s->mask >> 4) & 1U;   /* poziția +50 */
    if ((c3 == 0U) && (c4 != 0U) && ((((uint32_t)s->mask >> 5) & 1U) != 0U))
    {
        s->setpoint = CENTER_SHIFT;
    }
    else if ((c4 == 0U) && (c3 != 0U) && ((((uint32_t)s->mask >> 2) & 1U) != 0U))
    {
        s->setpoint = -CENTER_SHIFT;
    }
    else if (((s->mask & 0x18U) != 0x18U) && (DEAD_GAP_ERR > BOOST_ERR))
    {
        /* ambii senzori din mijloc morți: linia sare între gol și vecini, "drept" mai tolerant */
        s->boostErr = DEAD_GAP_ERR;
    }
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

static const int16_t kLfWeight[8] = {-350, -250, -150, -50, 50, 150, 250, 350};

/* Poziția liniei din senzori.
 * Dacă apar mai multe grupuri de senzori activi (zgomot, marcaje laterale, ramificații),
 * se alege grupul cel mai apropiat de poziția anterioară.
 * Senzorii lipsă din `mask` sunt "transparenți": nu despart un grup (linia peste un
 * senzor mort rămâne o singură linie). Un senzor mort chiar lângă marginea unui grup
 * contează cu jumătate de pondere (linia e probabil parțial și sub el): așa poziția
 * nu sare brusc când linia iese de sub golul senzorilor morți.
 * Returnează numărul total de senzori activi. */
static inline uint32_t lf_position_masked(uint8_t sensors, uint8_t mask, int32_t prevPos, int32_t *pos)
{
    uint32_t total    = 0U;
    int32_t  bestPos  = 0;
    int32_t  bestDist = 0x7FFFFFFF;
    int32_t  runSum   = 0;    /* suma ponderilor x2 */
    int32_t  runLen   = 0;    /* număr de senzori x2 */
    int32_t  pendDead = 0;    /* ponderea senzorului mort chiar înaintea grupului (0 = niciunul) */
    uint32_t hasDead  = 0U;
    uint32_t lastDead = 0U;   /* senzorul anterior a fost mort */
    int32_t  deadW    = 0;

    sensors = (uint8_t)(sensors & mask);

    for (uint32_t i = 0U; i <= 8U; i++)
    {
        if ((i < 8U) && ((((uint32_t)mask >> i) & 1U) == 0U))
        {
            /* senzor mort: nu întrerupe grupul; dacă grupul se termină lângă el,
             * linia e probabil și sub el -> contează cu jumătate de pondere */
            if ((runLen > 0) && (hasDead == 0U))
            {
                hasDead = 1U;             /* primul mort după grup = cel lipit de el */
                deadW   = kLfWeight[i];
            }
            lastDead = 1U;
            pendDead = kLfWeight[i];
            continue;
        }
        uint32_t on = (i < 8U) ? (((uint32_t)sensors >> i) & 1U) : 0U;
        if (on != 0U)
        {
            if ((runLen == 0) && (lastDead != 0U))
            {
                runSum += pendDead;   /* mort chiar în stânga grupului */
                runLen += 1;
            }
            if (hasDead != 0U)
            {
                hasDead = 0U;         /* mortul a fost în interiorul grupului: nu contează */
            }
            runSum += 2 * kLfWeight[i];
            runLen += 2;
            total++;
        }
        else if (runLen > 0)
        {
            if (hasDead != 0U)
            {
                runSum += deadW;      /* mort chiar în dreapta grupului */
                runLen += 1;
            }
            int32_t c = runSum / runLen;
            int32_t d = lf_abs(c - prevPos);
            if (d < bestDist)
            {
                bestDist = d;
                bestPos  = c;
            }
            runSum  = 0;
            runLen  = 0;
            hasDead = 0U;
        }
        lastDead = 0U;
    }

    *pos = bestPos;
    return total;
}

static inline uint32_t lf_position(uint8_t sensors, int32_t prevPos, int32_t *pos)
{
    return lf_position_masked(sensors, 0xFFU, prevPos, pos);
}

/* Linia nu se vede, dar ultima dată era lângă un grup de senzori morți:
 * probabil e chiar sub ei. Returnează 1 și poziția estimată (mijlocul grupului mort). */
static inline uint32_t lf_gap_position(uint8_t mask, int32_t lastPos, int32_t *pos)
{
    uint32_t i = 0U;

    while (i < 8U)
    {
        if ((((uint32_t)mask >> i) & 1U) != 0U)
        {
            i++;
            continue;
        }
        uint32_t a = i;   /* grup mort: senzorii a..b */
        while ((i < 8U) && ((((uint32_t)mask >> i) & 1U) == 0U))
        {
            i++;
        }
        uint32_t b = i - 1U;

        /* ultima poziție aproape de grup: cel mult DEAD_GAP_ERR față de centrul lui, plus
         * jumătatea lui de lățime minus un senzor (pentru S13+S14 morți: |poziție| <= 150) */
        int32_t center = (kLfWeight[a] + kLfWeight[b]) / 2;
        int32_t half   = (kLfWeight[b] - kLfWeight[a]) / 2;
        if (lf_abs(lastPos - center) <= (DEAD_GAP_ERR + half - 50))
        {
            *pos = center;
            return 1U;
        }
    }
    return 0U;
}

/* Viteza de bază: accelerare lină, boost pe drept, încetinire în curbe. */
static inline int32_t lf_base_speed(lf_state_t *s, int32_t err)
{
    if (lf_abs(err) <= s->boostErr)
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
    if (s->fixedBase > 0)
    {
        targetQ8 = s->fixedBase * 256;   /* maze: viteză constantă */
    }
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

/* Urmărire: linia e la `pos` (din senzori sau estimată), `cnt` senzori activi. */
static inline lf_out_t lf_follow(lf_state_t *s, int32_t pos, uint32_t cnt)
{
    int32_t err;

    s->lost = 0U;

    if (cnt >= s->crossMin)
    {
        err = 0;                    /* intersecție: mergi drept, păstrează lastErr */
    }
    else
    {
        s->lastErr = (int16_t)pos;  /* poziția liniei: pentru căutare și golul senzorilor morți */
        err = pos - s->setpoint;    /* -350 .. +350, pozitiv = linia e în dreapta */
    }

    /* ---------- Regulator PID neted ----------
     * Senzorii sunt digitali: eroarea sare în trepte de 50-100. Fără filtrare, P și mai
     * ales D transformă fiecare treaptă într-o smucitură stânga-dreapta. */

    /* 1. filtru pe eroare (trece-jos, constanta ERR_FILTER_MS): treptele devin o curbă lină */
#if ERR_FILTER_MS > 0
    s->errFQ8 += ((err * 256 - s->errFQ8) * (int32_t)CONTROL_PERIOD_MS) / (int32_t)(ERR_FILTER_MS + CONTROL_PERIOD_MS);
#else
    s->errFQ8 = err * 256;
#endif
    int32_t ef = s->errFQ8 / 256;

    /* 2. D pe eroarea filtrată, pe fereastra D_WINDOW_MS */
    uint32_t oldIdx = (s->histIdx - LF_D_SAMPLES) & (LF_HIST_SIZE - 1U);
    int32_t  dErr   = ef - s->hist[oldIdx];
    s->hist[s->histIdx & (LF_HIST_SIZE - 1U)] = (int16_t)ef;
    s->histIdx++;

    /* 3. I mic, limitat la I_LIMIT; se descarcă repede când eroarea schimbă semnul
     *    (altfel, la ieșirea din curbă, ar împinge robotul peste linie) */
    int32_t corrI = 0;
#if KI > 0
    s->iAcc += ef * (int32_t)CONTROL_PERIOD_MS;
    if (((ef > 0) && (s->iAcc < 0)) || ((ef < 0) && (s->iAcc > 0)))
    {
        s->iAcc -= s->iAcc / 16;
    }
    const int32_t iMax = (I_LIMIT * 100000) / KI;
    s->iAcc = lf_clamp(s->iAcc, -iMax, iMax);
    corrI   = (KI * s->iAcc) / 100000;
#endif

    int32_t corr = (KP * ef + KD * dErr) / 100 + corrI;

    /* 4. viteza de viraj limitată: corecția se schimbă cu cel mult CORR_SLEW_PER_S pe secundă */
#if CORR_SLEW_PER_S > 0
    const int32_t maxStep = ((CORR_SLEW_PER_S * (int32_t)CONTROL_PERIOD_MS) / 1000 > 0)
                                ? (CORR_SLEW_PER_S * (int32_t)CONTROL_PERIOD_MS) / 1000 : 1;
    corr = lf_clamp(corr, s->corrPrev - maxStep, s->corrPrev + maxStep);
#endif
    s->corrPrev = corr;

    int32_t base = lf_base_speed(s, ef);

    /* linia în dreapta (err > 0) -> roata stângă mai repede -> virează dreapta */
    return lf_limit(base + corr, base - corr);
}

/* Un pas de control. Se apelează la fiecare CONTROL_PERIOD_MS. */
static inline lf_out_t lf_step(lf_state_t *s, uint8_t sensors, uint32_t nowMs)
{
    lf_out_t out;

    sensors = (uint8_t)(sensors & s->mask);

    /* ---------- Linia nu se vede ---------- */
    if (sensors == 0U)
    {
        if (s->dark == 0U)
        {
            s->dark        = 1U;
            s->darkSinceMs = nowMs;
        }

        /* linia e probabil sub senzorii morți: urmărește poziția estimată */
        int32_t gapPos;
        if (((nowMs - s->darkSinceMs) < s->gapMaxMs) && (lf_gap_position(s->mask, s->lastErr, &gapPos) != 0U))
        {
            return lf_follow(s, gapPos, 1U);
        }

        if (s->lost == 0U)
        {
            s->lost        = 1U;
            s->lostSinceMs = s->darkSinceMs;
            s->iAcc        = 0;   /* integrala nu mai are sens fără linie */
            s->corrPrev    = 0;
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

    s->dark = 0U;

    /* ---------- Poziția liniei ---------- */
    int32_t  pos;
    uint32_t cnt = lf_position_masked(sensors, s->mask, s->lastErr, &pos);
    return lf_follow(s, pos, cnt);
}

#endif /* LF_CONTROL_H */
