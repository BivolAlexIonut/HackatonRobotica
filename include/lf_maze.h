#ifndef LF_MAZE_H
#define LF_MAZE_H

/* ==========================================================
   MAZE DIN LINII (fără dependențe hardware)

   Tura 1 (explorare): urmărește linia; la fiecare intersecție avansează până
   ajunge cu roțile pe ea, vede ce drumuri există și alege după regula mâinii
   (MAZE_HAND). La fundătură se întoarce. Drumul ales e ținut minte și
   simplificat din mers (ocolișurile prin fundături dispar).

   Fără encodere, viteza se află din linie: la fiecare intersecție se măsoară
   cât durează trecerea peste linia perpendiculară (lățime MAZE_LINE_MM).
   Din asta: avansul până la roți = trecerea x MAZE_AXLE_MM / MAZE_LINE_MM,
   iar finalul = totul negru mult mai mult decât trecerea peste o linie
   (banda groasă), nu un timp fix -> merge la orice viteză.
   Tura 2 (rezolvare): același traseu, dar la fiecare intersecție ia direct
   următoarea mișcare din drumul simplificat = drumul cel mai scurt.

   Toate direcțiile din drum (L, S, R, B) sunt FIZICE: stânga / înainte /
   dreapta / întoarcere, așa cum le vezi pe robot. Intern, senzorii sunt în
   ordinea lf_order (bit0 = partea A); `aIsLeft` spune dacă partea A e
   stânga fizică (depinde de montajul senzorilor și de STEER_INVERT).

   Ieșirea (left, right) e în același sistem ca lf_step: apelantul o
   inversează la fel ca în cursă dacă virajul e inversat.
   ========================================================== */

#include <stdint.h>
#include <stdbool.h>
#include "Config.h"
#include "lf_control.h"

typedef enum
{
    MZ_FOLLOW = 0,   /* urmărește linia între intersecții */
    MZ_CROSS,        /* avansează peste intersecție și vede ce drumuri are */
    MZ_STOP,         /* se oprește scurt înainte de rotire (fără inerție -> rotire pe loc) */
    MZ_TURN,         /* se rotește pe loc spre drumul ales */
    MZ_FINISHED,     /* a ajuns pe pata neagră */
    MZ_ERROR         /* rotirea nu a găsit linia: oprit */
} mz_phase_t;

/* Ce s-a întâmplat la ultimul pas (pentru afișare pe serial). */
typedef enum
{
    MZ_EV_NONE = 0,
    MZ_EV_DECISION,  /* a ales o mișcare la o intersecție / fundătură */
    MZ_EV_FINISH,
    MZ_EV_ERROR
} mz_event_t;

typedef struct
{
    mz_phase_t  phase;
    uint32_t    phaseMs;
    lf_state_t  st;          /* urmărirea liniei (PID, senzori morți) */
    uint8_t     mask;        /* senzori buni, bit0 = partea A */
    uint8_t     sideA;       /* ultimul senzor bun din marginea A (ramificația trebuie să ajungă până la el) */
    uint8_t     sideB;       /* ultimul senzor bun din marginea B */
    uint8_t     center;      /* senzorii buni fără cei doi de pe fiecare margine */
    int8_t      aIsLeft;     /* 1 = partea A e stânga fizică */
    uint8_t     solving;     /* 1 = tura 2: urmează drumul memorat */

    uint32_t    edgeCnt;     /* debounce pentru detectarea unei ramificații */
    uint32_t    ignoreUntil; /* după o mișcare: nu detecta intersecții până atunci */
    uint32_t    lostMs;      /* de cât timp linia lipsește (fundătură) */
    uint8_t     seenA;       /* la intersecție: ramificație pe partea A */
    uint8_t     seenB;
    int32_t     turnDir;     /* -1 spre A, +1 spre B */
    uint32_t    lineMs;      /* cât durează trecerea peste o linie perpendiculară (învățat la intersecții) */
    uint32_t    allMs;       /* la intersecția curentă: de cât timp totul e negru, fără întrerupere */
    uint8_t     allBroken;   /* 1 = acum nu e totul negru (următorul "totul negru" pornește de la 0) */
    uint32_t    allStart;    /* când a început "totul negru" curent */
    uint8_t     crossDone;   /* senzorii de margine au trecut de linia perpendiculară */
    uint32_t    crossMs;     /* cât a durat trecerea peste ea (măsurat) */
    uint32_t    inchMs;      /* cât avansează în total, din momentul în care a văzut intersecția */
    uint8_t     turnLeft;    /* rotirea a ieșit de pe linia veche */
    uint8_t     turnSeen;    /* rotirea a văzut linia nouă (rămâne pe viteza mică) */
    uint32_t    goodCross;   /* câte treceri peste linie au fost măsurate bine */

    char        path[MAZE_PATH_MAX + 1U];
    uint32_t    len;
    uint32_t    idx;         /* tura 2: următoarea mișcare */

    /* ultima decizie, pentru afișare */
    uint8_t     availL;
    uint8_t     availS;
    uint8_t     availR;
    char        move;
} lf_maze_t;

static inline uint32_t mz_popcount8(uint8_t v)
{
    uint32_t n = 0U;
    for (uint32_t i = 0U; i < 8U; i++)
    {
        n += ((uint32_t)v >> i) & 1U;
    }
    return n;
}

/* ---------- Drumul: adăugare + simplificare ---------- */

static inline int32_t mz_angle(char m)
{
    return (m == 'R') ? 90 : ((m == 'B') ? 180 : ((m == 'L') ? 270 : 0));
}

static inline char mz_from_angle(int32_t a)
{
    a %= 360;
    return (a == 90) ? 'R' : ((a == 180) ? 'B' : ((a == 270) ? 'L' : 'S'));
}

/* Adaugă o mișcare; o fundătură între două mișcări (x B y) se înlocuiește
 * cu mișcarea echivalentă (ex. L B L = S, L B R = B, S B L = R). */
static inline void mz_path_add(lf_maze_t *m, char move)
{
    if (m->len < MAZE_PATH_MAX)
    {
        m->path[m->len++] = move;
        m->path[m->len]   = '\0';
    }
    while ((m->len >= 3U) && (m->path[m->len - 2U] == 'B'))
    {
        int32_t a = mz_angle(m->path[m->len - 3U]) + 180 + mz_angle(m->path[m->len - 1U]);
        m->len -= 3U;
        m->path[m->len++] = mz_from_angle(a);
        m->path[m->len]   = '\0';
    }
}

/* ---------- Inițializare ---------- */

/* Urmărirea liniei cu setările de maze. Folosită la start și după fiecare rotire:
 * lf_init pune valorile de cursă (golul D3/D4 de 1500 ms), care în maze fac robotul
 * să se rotească după o linie "fantomă" la fundături. */
static inline void mz_follow_reset(lf_maze_t *m, uint8_t mask)
{
    lf_init(&m->st);
    lf_set_mask(&m->st, mask);
    m->st.fixedBase = MAZE_SPEED;
    m->st.baseQ8    = MAZE_SPEED * 256;   /* fără rampă: viteza constantă face măsurarea liniei corectă */
    m->st.gapMaxMs  = MAZE_GAP_MS;        /* în maze, linia sub D3/D4 doar o clipă; altfel e fundătură */
#if MAZE_CENTERED
    m->st.setpoint  = 0;   /* în maze: linia pe centru, margini la fel de departe în ambele părți */
#endif
}

/* mask: senzorii buni în ordinea lf_order (bit0 = partea A).
 * aIsLeft: 1 dacă partea A e stânga fizică.
 * solving: 0 = explorare (șterge drumul), 1 = rezolvare (folosește drumul memorat). */
static inline void lf_maze_start(lf_maze_t *m, uint8_t mask, int8_t aIsLeft, uint8_t solving, uint32_t nowMs)
{
    lf_init(&m->st);
    lf_set_mask(&m->st, mask);
    m->st.fixedBase = MAZE_SPEED;
    m->st.baseQ8    = MAZE_SPEED * 256;   /* fără rampă: viteza constantă face măsurarea liniei corectă */
    m->st.gapMaxMs  = MAZE_GAP_MS;        /* în maze, linia sub D3/D4 doar o clipă; altfel e fundătură */
#if MAZE_CENTERED
    m->st.setpoint  = 0;   /* în maze: linia pe centru, margini la fel de departe în ambele părți */
#endif

    m->mask    = m->st.mask;
    m->aIsLeft = aIsLeft;
    m->solving = solving;

    /* marginile: primul / ultimul senzor bun (o ramificație reală ajunge până la ele;
     * oscilația normală pe linie nu) și centrul = fără primii doi / ultimii doi */
    uint8_t  edge2 = 0U;
    uint32_t n     = 0U;
    m->sideA = 0U;
    m->sideB = 0U;
    for (uint32_t i = 0U; (i < 8U) && (n < 2U); i++)
    {
        if ((((uint32_t)m->mask >> i) & 1U) != 0U)
        {
            if (n == 0U)
            {
                m->sideA = (uint8_t)(1U << i);
            }
            edge2 = (uint8_t)(edge2 | (1U << i));
            n++;
        }
    }
    n = 0U;
    for (int32_t i = 7; (i >= 0) && (n < 2U); i--)
    {
        if ((((uint32_t)m->mask >> (uint32_t)i) & 1U) != 0U)
        {
            if (n == 0U)
            {
                m->sideB = (uint8_t)(1U << (uint32_t)i);
            }
            edge2 = (uint8_t)(edge2 | (1U << (uint32_t)i));
            n++;
        }
    }
    m->center = (uint8_t)(m->mask & (uint8_t)~(uint32_t)edge2);

    m->phase       = MZ_FOLLOW;
    m->phaseMs     = nowMs;
    m->edgeCnt     = 0U;
    m->ignoreUntil = nowMs + MAZE_IGNORE_MS;
    m->lostMs      = 0U;
    m->seenA       = 0U;
    m->seenB       = 0U;
    m->turnDir     = 0;
    m->allMs       = 0U;
    m->allBroken   = 1U;
    m->allStart    = 0U;
    m->crossDone   = 0U;
    m->crossMs     = 0U;
    m->inchMs      = MAZE_INCH_MS;
    if ((solving == 0U) || (m->lineMs == 0U))
    {
        m->lineMs    = MAZE_LINE_MS_INIT;   /* estimare inițială; se corectează la prima intersecție */
        m->goodCross = 0U;
    }
    m->turnLeft    = 0U;
    m->turnSeen    = 0U;
    m->idx         = 0U;
    m->move        = ' ';
    if (solving == 0U)
    {
        m->len     = 0U;
        m->path[0] = '\0';
    }
}

static inline void mz_enter(lf_maze_t *m, mz_phase_t p, uint32_t nowMs)
{
    m->phase   = p;
    m->phaseMs = nowMs;
}

static inline lf_out_t mz_out(int32_t left, int32_t right)
{
    lf_out_t o;
    o.left  = (int16_t)left;
    o.right = (int16_t)right;
    return o;
}

/* Ce mișcare face la intersecția curentă. */
static inline char mz_choose(lf_maze_t *m, uint8_t availL, uint8_t availS, uint8_t availR)
{
    if ((m->solving != 0U) && (m->idx < m->len))
    {
        char next = m->path[m->idx++];
        /* mișcarea din drum trebuie să existe; altfel (detectare greșită) regula mâinii */
        if (((next == 'L') && availL) || ((next == 'R') && availR) || ((next == 'S') && availS))
        {
            return next;
        }
    }
#if MAZE_HAND == 0
    if (availL) { return 'L'; }
    if (availS) { return 'S'; }
    if (availR) { return 'R'; }
#else
    if (availR) { return 'R'; }
    if (availS) { return 'S'; }
    if (availL) { return 'L'; }
#endif
    return 'B';
}

/* Execută mișcarea aleasă. */
static inline void mz_do(lf_maze_t *m, char move, uint32_t nowMs)
{
    m->move = move;
    if (m->solving == 0U)
    {
        mz_path_add(m, move);   /* explorare: ține minte orice alegere, și "înainte" la intersecții */
    }

    if (move == 'S')
    {
        mz_enter(m, MZ_FOLLOW, nowMs);
        m->ignoreUntil = nowMs + MAZE_IGNORE_MS;
        return;
    }

    /* stânga / dreapta / întoarcere: rotire pe loc (întoarcerea spre partea regulii) */
    int32_t physLeft = ((move == 'L') || ((move == 'B') && (MAZE_HAND == 0))) ? 1 : 0;
    int32_t towardA  = (physLeft == (m->aIsLeft ? 1 : 0)) ? 1 : 0;
    m->turnDir  = towardA ? -1 : 1;
    m->turnLeft = 0U;
    m->turnSeen = 0U;
    mz_enter(m, MZ_STOP, nowMs);
}

/* Un pas (la fiecare CONTROL_PERIOD_MS). line = senzorii filtrați, bit0 = partea A. */
static inline lf_out_t lf_maze_step(lf_maze_t *m, uint8_t line, uint32_t nowMs, mz_event_t *ev)
{
    uint32_t inPhase = nowMs - m->phaseMs;
    uint8_t  act     = (uint8_t)(line & m->mask);

    *ev = MZ_EV_NONE;

    switch (m->phase)
    {
        case MZ_FOLLOW:
        {
            lf_out_t out = lf_step(&m->st, act, nowMs);

            /* ramificație: linia ajunge până la ultimul senzor de margine, cu centrul încă pe
             * linie și cel puțin MAZE_BRANCH_SENSORS senzori aprinși (linia normală are 1-2) */
            uint8_t wide  = (uint8_t)(mz_popcount8(act) >= MAZE_BRANCH_SENSORS);
            uint8_t edgeA = (uint8_t)(wide && ((act & m->sideA) != 0U) && ((act & m->center) != 0U));
            uint8_t edgeB = (uint8_t)(wide && ((act & m->sideB) != 0U) && ((act & m->center) != 0U));
            if ((nowMs >= m->ignoreUntil) && (edgeA || edgeB))
            {
                if (++m->edgeCnt >= MAZE_EDGE_SAMPLES)
                {
                    m->seenA     = edgeA;
                    m->seenB     = edgeB;
                    m->edgeCnt   = 0U;
                    m->allMs     = 0U;
                    m->allBroken = 1U;
                    m->allStart  = 0U;
                    m->crossDone = 0U;
                    m->crossMs   = 0U;
                    m->inchMs    = MAZE_INCH_MAX_MS;   /* până se măsoară trecerea */
                    mz_enter(m, MZ_CROSS, nowMs);
                    return mz_out(MAZE_SPEED, MAZE_SPEED);
                }
            }
            else
            {
                m->edgeCnt = 0U;
            }

            /* fundătură: linia a dispărut (nu e doar sub senzorii morți) */
            if (m->st.lost != 0U)
            {
                m->lostMs += CONTROL_PERIOD_MS;
                if ((m->lostMs >= MAZE_LOST_MS) && (nowMs >= m->ignoreUntil))
                {
                    m->lostMs = 0U;
                    m->availL = 0U;
                    m->availS = 0U;
                    m->availR = 0U;
                    mz_do(m, 'B', nowMs);
                    *ev = MZ_EV_DECISION;
                    return mz_out(0, 0);
                }
            }
            else
            {
                m->lostMs = 0U;
            }
            return out;
        }

        case MZ_CROSS:
        {
            /* timpul de la începutul intersecției (detectarea a durat MAZE_EDGE_SAMPLES citiri) */
            uint32_t t       = inPhase + MAZE_EDGE_SAMPLES * CONTROL_PERIOD_MS;
            uint8_t  allNow  = (uint8_t)(act == m->mask);
            uint8_t  edgeNow = (uint8_t)((act & (uint8_t)(m->sideA | m->sideB)) != 0U);

            /* ramificațiile pot apărea pe rând cât trece peste ele */
            m->seenA = (uint8_t)(m->seenA | ((act & m->sideA) != 0U));
            m->seenB = (uint8_t)(m->seenB | ((act & m->sideB) != 0U));

            /* bandă de final: totul negru, fără întrerupere, mult mai mult decât trecerea
             * peste o linie normală (MAZE_FINISH_PCT % din lineMs); independent de viteză.
             * Durata se măsoară de când chiar sunt toți negri (robotul poate intra strâmb). */
            if (allNow)
            {
                if (m->allBroken != 0U)
                {
                    m->allBroken = 0U;
                    m->allStart  = t;
                }
                uint32_t allDur = t - m->allStart;
                if (allDur > m->allMs)
                {
                    m->allMs = allDur;
                }
                if ((allDur * 100U) >= (m->lineMs * MAZE_FINISH_PCT))
                {
                    mz_enter(m, MZ_FINISHED, nowMs);
                    *ev = MZ_EV_FINISH;
                    return mz_out(0, 0);
                }
            }
            else
            {
                m->allBroken = 1U;
            }

            /* senzorii de margine au trecut de linia perpendiculară: de aici știm viteza.
             * Trecerea peste MAZE_LINE_MM a durat t, deci până ajung roțile pe intersecție
             * (MAZE_AXLE_MM) trebuie în total t * MAZE_AXLE_MM / MAZE_LINE_MM */
            if ((m->crossDone == 0U) && (edgeNow == 0U) && (inPhase >= 2U * CONTROL_PERIOD_MS))
            {
                m->crossDone = 1U;
                m->crossMs   = t;

                /* măsurătoare aberantă (robot strâmb, ramificație oblică): după ce avem o medie
                 * bună, o trecere de peste 2x media se înlocuiește cu media */
                uint32_t tUse = t;
                if ((m->goodCross > 0U) && (t > 2U * m->lineMs))
                {
                    tUse = m->lineMs;
                }
                uint32_t inch = (tUse * MAZE_AXLE_MM) / MAZE_LINE_MM;
                m->inchMs    = (inch < MAZE_INCH_MIN_MS) ? MAZE_INCH_MIN_MS
                             : ((inch > MAZE_INCH_MAX_MS) ? MAZE_INCH_MAX_MS : inch);

                /* învață durata trecerii peste o linie (medie, fără valori aberante) */
                if ((t * 3U >= m->lineMs) && (t <= m->lineMs * 3U) && ((m->goodCross == 0U) || (t <= 2U * m->lineMs)))
                {
                    m->lineMs = (m->goodCross == 0U) ? t : ((m->lineMs * 3U + t) / 4U);
                    m->goodCross++;
                }
            }

            if (t < m->inchMs)
            {
                return mz_out(MAZE_SPEED, MAZE_SPEED);
            }

            /* roțile sunt pe intersecție: încă totul negru = zonă neagră mare = final */
            if (allNow)
            {
                mz_enter(m, MZ_FINISHED, nowMs);
                *ev = MZ_EV_FINISH;
                return mz_out(0, 0);
            }

            /* ce e înainte? */
            uint8_t availS = (uint8_t)((act & m->center) != 0U);
            m->availL = m->aIsLeft ? m->seenA : m->seenB;
            m->availR = m->aIsLeft ? m->seenB : m->seenA;
            m->availS = availS;
            mz_do(m, mz_choose(m, m->availL, availS, m->availR), nowMs);
            *ev = MZ_EV_DECISION;
            return (m->phase == MZ_FOLLOW) ? mz_out(MAZE_SPEED, MAZE_SPEED) : mz_out(0, 0);
        }

        case MZ_STOP:
            if (inPhase >= MAZE_STOP_MS)
            {
                mz_enter(m, MZ_TURN, nowMs);
            }
            return mz_out(0, 0);

        case MZ_TURN:
        {
            /* întâi iese de pe linia veche (MAZE_TURN_MIN_MS + centrul liber), apoi, când
             * linia nouă apare la margine, încetinește și se oprește când ajunge spre centru
             * (sau a trecut puțin de el: de acolo o centrează urmărirea), fără inerție în plus */
            if (inPhase >= MAZE_TURN_MAX_MS)
            {
                mz_enter(m, MZ_ERROR, nowMs);
                *ev = MZ_EV_ERROR;
                return mz_out(0, 0);
            }

            int32_t speed = MAZE_TURN_SPEED;
            if (inPhase >= MAZE_TURN_MIN_MS)
            {
                if ((act & m->center) == 0U)
                {
                    m->turnLeft = 1U;
                }
                if ((m->turnLeft != 0U) && (act != 0U))
                {
                    m->turnSeen = 1U;
                }
                if (m->turnSeen != 0U)
                {
                    speed = MAZE_TURN_SLOW;   /* linia nouă a apărut: mai încet (și cât trece pe sub golul D3/D4) */
                }
                if ((m->turnLeft != 0U) && (act != 0U))
                {
                    int32_t pos;
                    (void)lf_position_masked(act, m->mask, (m->turnDir < 0) ? -LF_ERR_MAX : LF_ERR_MAX, &pos);
                    /* rotire spre A: linia vine din partea A (negativ) spre B (pozitiv) și invers */
                    bool reached = (m->turnDir < 0) ? (pos >= (m->st.setpoint - MAZE_ALIGN_ERR))
                                                    : (pos <= (m->st.setpoint + MAZE_ALIGN_ERR));
                    if (reached && ((act & m->center) != 0U))
                    {
                        uint8_t mask = m->mask;
                        int32_t base = m->st.fixedBase;
                        lf_init(&m->st);          /* fără "lovitură" de D după rotire */
                        lf_set_mask(&m->st, mask);
                        m->st.fixedBase = base;
                        m->st.baseQ8    = base * 256;   /* fără rampă după rotire */
#if MAZE_CENTERED
                        m->st.setpoint  = 0;
#endif
                        m->st.lastErr   = (int16_t)pos;
                        m->ignoreUntil  = nowMs + MAZE_IGNORE_MS;
                        m->lostMs       = 0U;
                        mz_enter(m, MZ_FOLLOW, nowMs);
                        return mz_out(0, 0);
                    }
                }
            }
            return mz_out(m->turnDir * speed, -m->turnDir * speed);
        }

        default:
            return mz_out(0, 0);
    }
}

#endif /* LF_MAZE_H */
