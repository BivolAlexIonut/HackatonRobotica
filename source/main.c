#include "fsl_device_registers.h"
#include "fsl_debug_console.h"
#include "board.h"
#include "app.h"
#include "peripherals.h"
#include "pin_mux.h"
#include "fsl_common.h"
#include "fsl_gpio.h"
#include "fsl_port.h"
#include "hbridge.h"
#include "Config.h"
#include "lf_control.h"
#if TEST_MODE != 3
#include "lf_uart.h"
#endif
#if (TEST_MODE == 0) || (TEST_MODE == 5)
#include "lf_calib.h"
#if (TEST_MODE == 0) && MAZE_MODE
#include "lf_maze.h"
#endif
#endif
#include <stdint.h>
#include <stdbool.h>

/* Butonul SW2 e folosit la start/stop în cursă și în testele 1 și 2. */
#define USE_BUTTON (((TEST_MODE == 0) && START_WITH_BUTTON) || (TEST_MODE == 1) || (TEST_MODE == 2) || (TEST_MODE == 4) || (TEST_MODE == 5))

/* ==========================================================
   TIMP — SysTick la 1 ms
   ========================================================== */

static volatile uint32_t s_msTicks = 0U;

void SysTick_Handler(void)
{
    s_msTicks++;
}

static inline uint32_t millis(void)
{
    return s_msTicks;
}

#if !TEST_MODE
static void wait_ms(uint32_t ms)
{
    uint32_t start = millis();
    while ((millis() - start) < ms)
    {
        __WFI();
    }
}
#endif

/* ==========================================================
   LED ROȘU (stare) și BUTON SW2 (start/stop)
   LED verde (P0_27) și albastru (P1_2) sunt folosiți de motor / senzori.
   ========================================================== */

static void ui_init(void)
{
    /* LED roșu P0_10: GPIO, ieșire, stins (LED-ul e activ pe 0) */
    PORT_SetPinMux(PORT0, BOARD_LED_RED_GPIO_PIN, kPORT_MuxAlt0);
    gpio_pin_config_t ledCfg = {kGPIO_DigitalOutput, LOGIC_LED_OFF};
    GPIO_PinInit(BOARD_LED_RED_GPIO, BOARD_LED_RED_GPIO_PIN, &ledCfg);

#if USE_BUTTON
    /* SW2 P0_23: GPIO, intrare cu pull-up, activ pe 0 */
    PORT0->PCR[BOARD_SW2_GPIO_PIN] = PORT_PCR_MUX(0U) | PORT_PCR_IBE(1U) | PORT_PCR_PE(1U) | PORT_PCR_PS(1U);
    gpio_pin_config_t swCfg = {kGPIO_DigitalInput, 0U};
    GPIO_PinInit(BOARD_SW2_GPIO, BOARD_SW2_GPIO_PIN, &swCfg);
#endif
}

static inline void led_set(bool on)
{
    GPIO_PinWrite(BOARD_LED_RED_GPIO, BOARD_LED_RED_GPIO_PIN, (uint8_t)(on ? LOGIC_LED_ON : LOGIC_LED_OFF));
}

#if USE_BUTTON
static inline bool button_down(void)
{
    return GPIO_PinRead(BOARD_SW2_GPIO, BOARD_SW2_GPIO_PIN) == 0U;
}

#if (TEST_MODE == 1) || (TEST_MODE == 2) || (TEST_MODE == 4) || (TEST_MODE == 5)
/* Detectează o apăsare (front descendent stabil, cu debounce de 20 ms). Nu blochează. */
static bool button_pressed(void)
{
    static bool     stable   = false;
    static bool     lastRaw  = false;
    static uint32_t changeMs = 0U;

    bool     raw = button_down();
    uint32_t now = millis();

    if (raw != lastRaw)
    {
        lastRaw  = raw;
        changeMs = now;
    }
    if ((raw != stable) && ((now - changeMs) >= 20U))
    {
        stable = raw;
        return stable;   /* true doar la apăsare, nu la eliberare */
    }
    return false;
}
#endif
#endif

/* ==========================================================
   SENZORI S10…S17
   ========================================================== */

static inline uint8_t raw_S10(void) { return (uint8_t)GPIO_PinRead(BOARD_INITPINS_S10_GPIO, BOARD_INITPINS_S10_GPIO_PIN); }
static inline uint8_t raw_S11(void) { return (uint8_t)GPIO_PinRead(BOARD_INITPINS_S11_GPIO, BOARD_INITPINS_S11_GPIO_PIN); }
static inline uint8_t raw_S12(void) { return (uint8_t)GPIO_PinRead(BOARD_INITPINS_S12_GPIO, BOARD_INITPINS_S12_GPIO_PIN); }
static inline uint8_t raw_S13(void) { return (uint8_t)GPIO_PinRead(BOARD_INITPINS_S13_GPIO, BOARD_INITPINS_S13_GPIO_PIN); }
static inline uint8_t raw_S14(void) { return (uint8_t)GPIO_PinRead(BOARD_INITPINS_S14_GPIO, BOARD_INITPINS_S14_GPIO_PIN); }
static inline uint8_t raw_S15(void) { return (uint8_t)GPIO_PinRead(BOARD_INITPINS_S15_GPIO, BOARD_INITPINS_S15_GPIO_PIN); }
static inline uint8_t raw_S16(void) { return (uint8_t)GPIO_PinRead(BOARD_INITPINS_S16_GPIO, BOARD_INITPINS_S16_GPIO_PIN); }
static inline uint8_t raw_S17(void) { return (uint8_t)GPIO_PinRead(BOARD_INITPINS_S17_GPIO, BOARD_INITPINS_S17_GPIO_PIN); }

#if SENSOR_PULLUP
static inline void pullup(PORT_Type *port, uint32_t pin)
{
    port->PCR[pin] |= PORT_PCR_PE(1U) | PORT_PCR_PS(1U);
}

static void sensors_pullup_init(void)
{
    pullup(BOARD_INITPINS_S10_PORT, BOARD_INITPINS_S10_PIN);
    pullup(BOARD_INITPINS_S11_PORT, BOARD_INITPINS_S11_PIN);
    pullup(BOARD_INITPINS_S12_PORT, BOARD_INITPINS_S12_PIN);
    pullup(BOARD_INITPINS_S13_PORT, BOARD_INITPINS_S13_PIN);
    pullup(BOARD_INITPINS_S14_PORT, BOARD_INITPINS_S14_PIN);
    pullup(BOARD_INITPINS_S15_PORT, BOARD_INITPINS_S15_PIN);
    pullup(BOARD_INITPINS_S16_PORT, BOARD_INITPINS_S16_PIN);
    pullup(BOARD_INITPINS_S17_PORT, BOARD_INITPINS_S17_PIN);
}
#endif

/* Octet brut: bit0 = S10 … bit7 = S17 (0bS17_S16_..._S10) */
static inline uint8_t read_sensors(void)
{
    return (uint8_t)(raw_S10()
                   | (raw_S11() << 1)
                   | (raw_S12() << 2)
                   | (raw_S13() << 3)
                   | (raw_S14() << 4)
                   | (raw_S15() << 5)
                   | (raw_S16() << 6)
                   | (raw_S17() << 7));
}

/* Ordinea fizică: bit0 = senzorul din stânga (aplică SENSORS_REVERSED). */
static inline uint8_t sensors_left_to_right(uint8_t v)
{
#if SENSORS_REVERSED
    v = (uint8_t)(__RBIT((uint32_t)v) >> 24);
#endif
    return v;
}

/* ==========================================================
   MOTOARE
   ========================================================== */

static int16_t s_last1 = 0x7FFF;   /* ultima valoare trimisă la motorul 1 (dreapta) */
static int16_t s_last2 = 0x7FFF;   /* ultima valoare trimisă la motorul 2 (stânga) */

#if !TEST_MODE
static inline void motors_invalidate(void)   /* forțează rescrierea la următorul apel */
{
    s_last1 = 0x7FFF;
    s_last2 = 0x7FFF;
}
#endif

/* Echilibrarea motoarelor, în %. Pornesc din Config.h; TEST_MODE 5 le reglează la rulare. */
static int32_t s_gainL = MOTOR_LEFT_GAIN;
static int32_t s_gainR = MOTOR_RIGHT_GAIN;

static void motors_raw(int16_t speed1, int16_t speed2)
{
    if ((speed1 != s_last1) || (speed2 != s_last2))   /* scrie în registre doar la schimbare */
    {
        s_last1 = speed1;
        s_last2 = speed2;
        HbridgeSpeed(&g_hbridge, speed1, speed2);
    }
}

static void motors_set(int16_t left, int16_t right)
{
    left  = lf_deadband(left);
    right = lf_deadband(right);

    /* echilibrare: motorul mai puternic primește mai puțin (în %) */
    left  = (int16_t)(((int32_t)left * s_gainL) / 100);
    right = (int16_t)(((int32_t)right * s_gainR) / 100);

#if MOTOR_LEFT_INVERT
    left = (int16_t)-left;
#endif
#if MOTOR_RIGHT_INVERT
    right = (int16_t)-right;
#endif

#if MOTORS_SWAPPED
    motors_raw(left, right);
#else
    motors_raw(right, left);   /* speed1 = dreapta, speed2 = stânga */
#endif
}

#if TEST_MODE == 3
/* ==========================================================
   TEST MINIM AL MOTOARELOR
   Fără buton, fără deadband, fără flag-uri din Config.h: imediat după pornire
   ambele motoare primesc 100% înainte, direct în registre. LED roșu aprins.
   Dacă nici așa nu se învârt roțile, problema e la alimentare sau cablaj.
   ========================================================== */

static void fullpower_run(void)
{
    HbridgeSpeed(&g_hbridge, 100, 100);   /* M1 și M2: direcție 0, PWM 100% */
    led_set(true);

    while (1)
    {
        __WFI();
    }
}

#elif TEST_MODE == 4
/* ==========================================================
   TEST VITEZĂ EGALĂ
   Ambele motoare primesc aceeași comandă înainte (TEST_FWD_SPEED), prin
   motors_set (cu deadband și flag-urile din Config.h). Dacă roțile nu se
   învârt la fel de repede, diferența e din motoare/drivere: reglează din
   potențiometre. Pornește după 1 s; SW2 = oprește / pornește.
   LED aprins = motoarele merg.
   ========================================================== */

static void samespeed_run(void)
{
    bool     running = false;
    uint32_t t0      = millis();

    motors_set(0, 0);

    while (1)
    {
        __WFI();
        uint32_t now = millis();

        if (!running && (t0 != 0U) && ((now - t0) >= 1000U))
        {
            running = true;   /* pornire automată după 1 s */
            t0      = 0U;
        }
        if (button_pressed())
        {
            running = !running;
            t0      = 0U;
        }

        motors_set(running ? (int16_t)TEST_FWD_SPEED : 0, running ? (int16_t)TEST_FWD_SPEED : 0);
        led_set(running);
    }
}

#elif TEST_MODE == 5
/* ==========================================================
   ECHILIBRARE AUTOMATĂ A MOTOARELOR (pe o linie dreaptă)
   Robotul nu are senzori de turație, așa că abaterea se măsoară cu senzorii
   de linie: robotul merge drept, fără corecție, cu aceeași comandă pe ambele
   roți. Dacă o roată e mai rapidă, robotul trage într-o parte și linia
   "alunecă" sub senzori în partea opusă. După fiecare cursă factorul de
   echilibrare se ajustează; pasul se înjumătățește când abaterea schimbă
   partea (căutare binară), până merge drept.

   Folosire: robotul pe o linie DREAPTĂ, centrat și ALINIAT cu ea; SW2 = o cursă.
   Repune robotul la start după fiecare cursă și apasă iar SW2.
   Rezultatul (valorile pentru Config.h) apare pe portul serial.
   LED: 1 clipire = ajustat, mai fă o cursă; aprins 3 s = echilibrat;
        clipește repede 1 s = nu vede linia la start.
   ========================================================== */

static lf_text_t s_bout;   /* static: nu ocupă stiva */

static void bal_wait(uint32_t ms)
{
    uint32_t start = millis();
    while ((millis() - start) < ms)
    {
        __WFI();
    }
}

static void bal_print_gains(lf_text_t *o)
{
    lf_text_str(o, "MOTOR_LEFT_GAIN=");
    lf_text_int(o, s_gainL, 0U);
    lf_text_str(o, " MOTOR_RIGHT_GAIN=");
    lf_text_int(o, s_gainR, 0U);
}

/* Roata stângă mai repede cu `step` % (negativ = mai încet); nicio roată peste 100 %. */
static void bal_adjust(int32_t step)
{
    if (step > 0)
    {
        if (s_gainR < 100)
        {
            s_gainR -= step;   /* dreapta era redusă: o mai reduc, nu cresc stânga */
        }
        else
        {
            s_gainL += step;
        }
    }
    else
    {
        if (s_gainL < 100)
        {
            s_gainL += step;
        }
        else
        {
            s_gainR -= step;   /* step < 0: cresc dreapta... */
        }
    }
    /* niciuna peste 100: surplusul trece ca reducere pe cealaltă */
    if (s_gainL > 100)
    {
        s_gainR -= s_gainL - 100;
        s_gainL  = 100;
    }
    if (s_gainR > 100)
    {
        s_gainL -= s_gainR - 100;
        s_gainR  = 100;
    }
    s_gainL = lf_clamp(s_gainL, 20, 100);
    s_gainR = lf_clamp(s_gainR, 20, 100);
}

/* O cursă dreaptă. Returnează false dacă linia nu se vede la start.
 * *drift = cât s-a mutat linia (pozitiv = spre dreapta senzorilor), *ms = cât a mers. */
static bool bal_run(int32_t *drift, uint32_t *ms)
{
    /* polaritate: cât stă, majoritatea senzorilor văd fundalul */
    uint32_t ones[8] = {0U};
    uint32_t n       = 0U;
    uint32_t start   = millis();
    while ((millis() - start) < 300U)
    {
        __WFI();
        uint8_t raw = read_sensors();
        for (uint32_t i = 0U; i < 8U; i++)
        {
            ones[i] += ((uint32_t)raw >> i) & 1U;
        }
        n++;
    }
    uint8_t  level = 0x00U;
    uint32_t total = 0U;
    for (uint32_t i = 0U; i < 8U; i++)
    {
        total += ones[i];
        if ((ones[i] * 2U) > n)
        {
            level = (uint8_t)(level | (1U << i));
        }
    }
    uint8_t invert = (total * 2U > n * 8U) ? 0xFFU : 0x00U;
    uint8_t line0  = lf_order((uint8_t)((uint8_t)(level ^ invert) & LF_ENABLED_RAW));
    if ((line0 == 0U) || (lf_popcount8(line0) >= CROSS_MIN_SENSORS))
    {
        return false;
    }

    int32_t p0;
    (void)lf_position_masked(line0, lf_order(LF_ENABLED_RAW), 0, &p0);
    int32_t     pos    = p0;
    lf_filter_t filt   = {0U, 0U};
    uint32_t    lostMs = 0U;

    start = millis();
    uint32_t t = 0U;
    while (t < BAL_RUN_MS)
    {
        __WFI();
        t = millis() - start;
        motors_set((int16_t)BAL_SPEED, (int16_t)BAL_SPEED);

        uint8_t line = lf_filter(&filt, lf_order((uint8_t)((uint8_t)(read_sensors() ^ invert) & LF_ENABLED_RAW)));
        if (line != 0U)
        {
            (void)lf_position_masked(line, lf_order(LF_ENABLED_RAW), pos, &pos);
            lostMs = 0U;
        }
        else if (++lostMs >= 30U)
        {
            break;   /* linia a ieșit de sub senzori */
        }
        if (lf_abs(pos - p0) >= BAL_STOP_ERR)
        {
            break;
        }
    }

    HbridgeBrake(&g_hbridge);
    s_last1 = 0x7FFF;   /* forțează rescrierea motoarelor la următorul motors_set */
    s_last2 = 0x7FFF;
    bal_wait(300U);
    motors_set(0, 0);

    *drift = pos - p0;
    *ms    = (t > 0U) ? t : 1U;
    return true;
}

static void balance_run(void)
{
    lf_text_t *o       = &s_bout;
    int32_t    step    = BAL_START_STEP;
    int32_t    lastDir = 0;      /* partea în care a tras la cursa anterioară */
    int32_t    flip    = 1;      /* -1 dacă semnul abaterii pare inversat */
    uint32_t   lastBad = 0U;     /* cât de rău a fost la cursa anterioară */
    uint32_t   runNo   = 0U;

    lf_uart_init(SERIAL_BAUD);
    lf_text_clear(o);
    lf_text_str(o, "\r\nEchilibrare motoare: robotul pe o linie DREAPTA, aliniat, apoi SW2.\r\nStart: ");
    bal_print_gains(o);
    lf_text_str(o, "\r\n");
    lf_text_send(o);

    motors_set(0, 0);

    while (1)
    {
        /* așteaptă SW2; LED: o clipire pe secundă */
        uint32_t t0 = millis();
        while (!button_pressed())
        {
            __WFI();
            led_set(((millis() - t0) % 1000U) < 100U);
        }
        led_set(true);
        bal_wait(700U);   /* ia mâna de pe robot */
        led_set(false);

        int32_t  drift;
        uint32_t ms;
        if (!bal_run(&drift, &ms))
        {
            lf_text_clear(o);
            lf_text_str(o, "Nu vad linia: pune robotul cu senzorii pe linie si apasa iar SW2.\r\n");
            lf_text_send(o);
            uint32_t t1 = millis();
            while ((millis() - t1) < 1000U)
            {
                __WFI();
                led_set(((millis() / 100U) % 2U) == 0U);
            }
            led_set(false);
            continue;
        }
        runNo++;

        /* abatere pe secundă la pătrat: comparabilă între curse oprite la momente diferite */
        uint32_t bad = (uint32_t)lf_abs(drift) * 1000000U / (ms * ms);
        bool     ok  = (ms >= BAL_RUN_MS) && (lf_abs(drift) <= BAL_OK_ERR);

        /* linia spre DREAPTA senzorilor (drift > 0) = robotul trage spre STÂNGA = stânga prea lentă */
        int32_t dir = ((drift > 0) ? 1 : -1) * flip;

        lf_text_clear(o);
        lf_text_str(o, "Cursa ");
        lf_text_int(o, (int32_t)runNo, 0U);
        lf_text_str(o, ": linia s-a mutat ");
        lf_text_sint(o, drift, 0U);
        lf_text_str(o, " in ");
        lf_text_int(o, (int32_t)ms, 0U);
        lf_text_str(o, " ms -> ");

        if (ok)
        {
            lf_text_str(o, "ECHILIBRAT.\r\nPune in Config.h: ");
            bal_print_gains(o);
            lf_text_str(o, "\r\n");
            lf_text_send(o);
            led_set(true);
            bal_wait(3000U);
            led_set(false);
            continue;
        }

        /* aceeași parte și mai rău după o ajustare: semnul e probabil inversat */
        if ((lastDir != 0) && (dir == lastDir) && (bad > lastBad + lastBad / 4U))
        {
            flip    = -flip;
            dir     = -dir;
            lf_text_str(o, "(semn inversat, corectez) ");
        }
        else if ((lastDir != 0) && (dir != lastDir) && (step > 1))
        {
            step /= 2;   /* a trecut de punctul bun: pas mai mic */
        }

        lf_text_str(o, (dir > 0) ? "trage spre STANGA, stanga mai repede cu " : "trage spre DREAPTA, stanga mai incet cu ");
        lf_text_int(o, step, 0U);
        lf_text_str(o, "% -> ");
        bal_adjust(dir * step);
        bal_print_gains(o);
        lf_text_str(o, "\r\nRepune robotul la start si apasa SW2.\r\n");
        lf_text_send(o);

        lastDir = dir;
        lastBad = bad;

        led_set(true);   /* o clipire = ajustat, mai fă o cursă */
        bal_wait(200U);
        led_set(false);
    }
}

#elif TEST_MODE
/* ==========================================================
   MOD TEST: motoare + monitor senzori pe portul serial
   ========================================================== */

typedef struct
{
    const char *name;
    const char *check;   /* ce trebuie să se întâmple */
    const char *fix;     /* ce schimbi în Config.h dacă nu se întâmplă */
    int8_t      left;    /* -1 înapoi, 0 oprit, +1 înainte */
    int8_t      right;
} test_step_t;

static const test_step_t kSteps[] = {
    {"STOP",            "ambele roti stau",
                        "",                                                                     0,  0},
    {"STANGA inainte",  "se invarte DOAR roata STANGA, spre fata",
                        "se invarte dreapta -> MOTORS_SWAPPED 1; merge inapoi -> MOTOR_LEFT_INVERT 1",   1,  0},
    {"STANGA inapoi",   "se invarte DOAR roata STANGA, spre spate",
                        "",                                                                    -1,  0},
    {"DREAPTA inainte", "se invarte DOAR roata DREAPTA, spre fata",
                        "se invarte stanga -> MOTORS_SWAPPED 1; merge inapoi -> MOTOR_RIGHT_INVERT 1",   0,  1},
    {"DREAPTA inapoi",  "se invarte DOAR roata DREAPTA, spre spate",
                        "",                                                                     0, -1},
    {"AMBELE inainte",  "ambele spre fata, cam la fel de repede",
                        "una porneste greu -> mareste MOTOR_DEADBAND",                          1,  1},
    {"AMBELE inapoi",   "ambele spre spate",
                        "",                                                                    -1, -1},
    {"ROTIRE stanga",   "stanga inapoi + dreapta inainte (robotul s-ar roti spre stanga)",
                        "",                                                                    -1,  1},
    {"ROTIRE dreapta",  "stanga inainte + dreapta inapoi (robotul s-ar roti spre dreapta)",
                        "",                                                                     1, -1},
};

#define TEST_STEPS ((uint32_t)(sizeof(kSteps) / sizeof(kSteps[0])))

#if TEST_MODE == 1

static const char *const kPolName[3] = {"auto", "activ HIGH (1 = linie)", "activ LOW (0 = linie)"};

typedef struct
{
    uint32_t step;
    uint32_t stepMs;       /* când a început pasul curent */
    bool     autoStopped;  /* oprit de TEST_MOTOR_MS */
    int32_t  speed;
    uint32_t pol;          /* 0 auto, 1 activ HIGH, 2 activ LOW */
    uint8_t  raw;          /* pinii, bit0 = S10 */
    uint8_t  line;         /* 1 = linie, bit0 = stânga */
    bool     activeLow;
    uint32_t changes[8];   /* schimbări pe fiecare pin (bit0 = S10) de la ultima afișare */
    int32_t  pos;
    uint32_t count;
} test_t;

/* Normalizează: bit = 1 înseamnă linie, bit0 = senzorul din stânga. */
static uint8_t test_line(uint8_t raw, uint32_t pol, bool *activeLow)
{
    bool low = (pol == 2U) || ((pol == 0U) && (__builtin_popcount(raw) > 4));

    *activeLow = low;
    return sensors_left_to_right(low ? (uint8_t)~raw : raw);
}

/* Numărul senzorului (10..17) aflat pe poziția `i` de la stânga. */
static inline uint32_t sensor_at(uint32_t i)
{
#if SENSORS_REVERSED
    return 17U - i;
#else
    return 10U + i;
#endif
}

static void test_select(test_t *t, uint32_t step, uint32_t now)
{
    t->step        = step % TEST_STEPS;
    t->stepMs      = now;
    t->autoStopped = false;
}

static void test_key(test_t *t, int32_t c, uint32_t now, bool *fullRedraw)
{
    if ((c >= '0') && (c < (int32_t)('0' + TEST_STEPS)))
    {
        test_select(t, (uint32_t)(c - '0'), now);
        return;
    }

    switch (c)
    {
        case ' ':
        case 'x':
        case 'X':
            test_select(t, 0U, now);
            break;
        case 'n':
        case 'N':
            test_select(t, t->step + 1U, now);
            break;
        case 'b':
        case 'B':
            test_select(t, t->step + TEST_STEPS - 1U, now);
            break;
        case 'w':
        case 'W':
            test_select(t, 5U, now);
            break;
        case 's':
        case 'S':
            test_select(t, 6U, now);
            break;
        case 'a':
        case 'A':
            test_select(t, 7U, now);
            break;
        case 'd':
        case 'D':
            test_select(t, 8U, now);
            break;
        case '+':
        case '=':
            t->speed = (t->speed + 5 > 100) ? 100 : t->speed + 5;
            break;
        case '-':
        case '_':
            t->speed = (t->speed - 5 < 5) ? 5 : t->speed - 5;
            break;
        case 'p':
        case 'P':
            t->pol = (t->pol + 1U) % 3U;
            break;
        case 'c':
        case 'C':
            *fullRedraw = true;
            break;
        default:
            break;
    }
}

/* clearScreen: șterge tot ecranul înainte; withHelp: trimite și partea fixă (pași, taste). */
static void test_draw(lf_text_t *o, const test_t *t, uint32_t now, bool clearScreen, bool withHelp)
{
    lf_text_clear(o);
    lf_text_str(o, clearScreen ? "\x1b[?25l\x1b[2J\x1b[H" : "\x1b[H");

    lf_text_str(o, "HackatonRobotica - TEST motoare + senzori      t=");
    lf_text_int(o, (int32_t)(now / 1000U), 5U);
    lf_text_char(o, '.');
    lf_text_int(o, (int32_t)((now / 100U) % 10U), 0U);
    lf_text_str(o, " s");
    lf_text_eol(o);
    lf_text_str(o, "---------------------------------------------------------------------");
    lf_text_eol(o);

    /* ---------- Senzori ---------- */
    lf_text_str(o, "SENZORI (stanga -> dreapta)");
    lf_text_eol(o);

    lf_text_str(o, "  senzor  :");
    for (uint32_t i = 0U; i < 8U; i++)
    {
        lf_text_str(o, "  S");
        lf_text_int(o, (int32_t)sensor_at(i), 0U);
    }
    lf_text_eol(o);

    lf_text_str(o, "  pin     :");
    for (uint32_t i = 0U; i < 8U; i++)
    {
        lf_text_str(o, "    ");
        lf_text_char(o, (((t->raw >> (sensor_at(i) - 10U)) & 1U) != 0U) ? '1' : '0');
    }
    lf_text_eol(o);

    lf_text_str(o, "  linie   :");
    for (uint32_t i = 0U; i < 8U; i++)
    {
        lf_text_str(o, "    ");
        lf_text_char(o, (((t->line >> i) & 1U) != 0U) ? '#' : '.');
    }
    lf_text_eol(o);

    lf_text_str(o, "  schimb. :");
    for (uint32_t i = 0U; i < 8U; i++)
    {
        uint32_t n = t->changes[sensor_at(i) - 10U];
        lf_text_int(o, (int32_t)((n > 999U) ? 999U : n), 5U);
    }
    lf_text_str(o, "   (robot nemiscat: tot 0, altfel e zgomot)");
    lf_text_eol(o);

    lf_text_str(o, "  polaritate: ");
    lf_text_str(o, kPolName[t->pol]);
    if (t->pol == 0U)
    {
        lf_text_str(o, t->activeLow ? " -> activ LOW" : " -> activ HIGH");
    }
    lf_text_str(o, "  [p]    activi: ");
    lf_text_int(o, (int32_t)t->count, 0U);
    lf_text_eol(o);

    lf_text_str(o, "  pozitie :");
    if (t->count == 0U)
    {
        lf_text_str(o, " linia nu se vede");
    }
    else
    {
        lf_text_int(o, t->pos, 5U);
        lf_text_str(o, "  [");
        uint32_t col = (uint32_t)((t->pos + LF_ERR_MAX) * 28 / (2 * LF_ERR_MAX));
        for (uint32_t i = 0U; i <= 28U; i++)
        {
            lf_text_char(o, (i == col) ? '^' : ((i == 14U) ? '|' : '.'));
        }
        lf_text_str(o, "]");
        if (t->count >= CROSS_MIN_SENSORS)
        {
            lf_text_str(o, "  INTERSECTIE");
        }
    }
    lf_text_eol(o);
    lf_text_str(o, "---------------------------------------------------------------------");
    lf_text_eol(o);

    /* ---------- Motoare ---------- */
    const test_step_t *st = &kSteps[t->step];
    int32_t l = st->left * t->speed;
    int32_t r = st->right * t->speed;

    lf_text_str(o, "MOTOARE   viteza test: ");
    lf_text_int(o, t->speed, 0U);
    lf_text_str(o, " [+/-]");
    if (TEST_MOTOR_MS > 0U)
    {
        lf_text_str(o, "   oprire automata dupa ");
        lf_text_int(o, (int32_t)(TEST_MOTOR_MS / 1000U), 0U);
        lf_text_char(o, '.');
        lf_text_int(o, (int32_t)((TEST_MOTOR_MS / 100U) % 10U), 0U);
        lf_text_str(o, " s");
    }
    lf_text_eol(o);

    lf_text_str(o, "  pas ");
    lf_text_int(o, (int32_t)t->step, 0U);
    lf_text_str(o, ": ");
    lf_text_str(o, st->name);
    if ((t->step != 0U) && (TEST_MOTOR_MS > 0U))
    {
        uint32_t el   = now - t->stepMs;
        uint32_t left = (el < TEST_MOTOR_MS) ? (TEST_MOTOR_MS - el) : 0U;
        lf_text_str(o, "   (mai merge ");
        lf_text_int(o, (int32_t)(left / 1000U), 0U);
        lf_text_char(o, '.');
        lf_text_int(o, (int32_t)((left / 100U) % 10U), 0U);
        lf_text_str(o, " s)");
    }
    if (t->autoStopped)
    {
        lf_text_str(o, "   (oprit automat)");
    }
    lf_text_eol(o);

    lf_text_str(o, "  comanda : stanga=");
    lf_text_sint(o, l, 4U);
    lf_text_str(o, "  dreapta=");
    lf_text_sint(o, r, 4U);
    lf_text_str(o, "   -> trimis: M1(dr)=");
    lf_text_sint(o, s_last1, 4U);
    lf_text_str(o, "  M2(st)=");
    lf_text_sint(o, s_last2, 4U);
    lf_text_eol(o);

    lf_text_str(o, "  verifica: ");
    lf_text_str(o, st->check);
    lf_text_eol(o);
    lf_text_str(o, "  daca nu : ");
    lf_text_str(o, (st->fix[0] != '\0') ? st->fix : "-");
    lf_text_eol(o);
    lf_text_str(o, "---------------------------------------------------------------------");
    lf_text_eol(o);

    /* ---------- Ajutor: nu se schimbă, se retrimite rar (terminal deschis mai târziu) ---------- */
    if (withHelp)
    {
        lf_text_str(o, "PASI:");
        for (uint32_t i = 0U; i < TEST_STEPS; i++)
        {
            lf_text_str(o, "  ");
            lf_text_int(o, (int32_t)i, 0U);
            lf_text_char(o, ' ');
            lf_text_str(o, kSteps[i].name);
            if (((i % 3U) == 2U) && ((i + 1U) < TEST_STEPS))
            {
                lf_text_eol(o);
                lf_text_str(o, "     ");
            }
        }
        lf_text_eol(o);
        lf_text_str(o, "TASTE: 0-8 alege pasul | n / SW2 urmatorul | b anteriorul | spatiu STOP");
        lf_text_eol(o);
        lf_text_str(o, "       w/s/a/d inainte/inapoi/rotire | +/- viteza | p polaritate | c reafiseaza");
        lf_text_eol(o);
        lf_text_str(o, "LED rosu aprins = cel putin un senzor vede linia.");
        lf_text_eol(o);
        lf_text_str(o, "\x1b[J");
    }

    lf_text_send(o);
}

static void test_run(void)
{
    static lf_text_t out;   /* static: nu ocupă stiva */
    test_t t = {0};

    lf_uart_init(SERIAL_BAUD);

    t.speed = TEST_SPEED;
    t.pol   = (SENSOR_POLARITY <= 2) ? (uint32_t)SENSOR_POLARITY : 0U;
    t.raw   = read_sensors();

    uint32_t lastDraw   = millis();
    uint32_t frames     = 0U;
    bool     fullRedraw = true;

    motors_set(0, 0);

    while (1)
    {
        __WFI();   /* SysTick trezește procesorul la fiecare 1 ms */
        uint32_t now = millis();

        /* ---------- Senzori ---------- */
        uint8_t raw  = read_sensors();
        uint8_t diff = (uint8_t)(raw ^ t.raw);
        t.raw = raw;
        for (uint32_t i = 0U; i < 8U; i++)
        {
            if (((((uint32_t)diff >> i) & 1U) != 0U) && (t.changes[i] < 0xFFFFU))
            {
                t.changes[i]++;
            }
        }
        t.line = test_line(raw, t.pol, &t.activeLow);
        if (t.line != 0U)
        {
            t.count = lf_position(t.line, t.pos, &t.pos);
        }
        else
        {
            t.count = 0U;
        }
        led_set(t.line != 0U);

        /* ---------- Comenzi ---------- */
        if (button_pressed())
        {
            test_select(&t, t.step + 1U, now);
        }
        for (int32_t c = lf_uart_getc(); c >= 0; c = lf_uart_getc())
        {
            test_key(&t, c, now, &fullRedraw);
        }

        if ((t.step != 0U) && (TEST_MOTOR_MS > 0U) && ((now - t.stepMs) >= TEST_MOTOR_MS))
        {
            t.step        = 0U;
            t.autoStopped = true;
        }

        const test_step_t *st = &kSteps[t.step];
        motors_set((int16_t)(st->left * t.speed), (int16_t)(st->right * t.speed));

        /* ---------- Afișare ---------- */
        if (fullRedraw || ((now - lastDraw) >= TEST_PRINT_MS))
        {
            lastDraw = now;
            test_draw(&out, &t, now, fullRedraw, fullRedraw || ((frames % 10U) == 0U));
            frames++;
            fullRedraw = false;
            for (uint32_t i = 0U; i < 8U; i++)
            {
                t.changes[i] = 0U;
            }
        }
    }
}

#endif /* TEST_MODE == 1 */

#if TEST_MODE == 2
/* ==========================================================
   TEST AUTOMAT AL ROȚILOR (fără terminal)
   SW2 = pornește / oprește. Pașii 1..8 rulează în buclă, fiecare câte
   AUTOTEST_RUN_MS, cu AUTOTEST_PAUSE_MS de pauză între ei.
   LED clipește = așteaptă SW2; LED aprins = roțile se învârt.
   Dacă portul serial e deschis, se afișează fiecare pas.
   ========================================================== */

static lf_text_t s_out;   /* static: nu ocupă stiva */

static void autotest_print(const char *msg)
{
    lf_text_clear(&s_out);
    lf_text_str(&s_out, msg);
    lf_text_str(&s_out, "\r\n");
    lf_text_send(&s_out);
}

static void autotest_print_step(uint32_t step)
{
    const test_step_t *st = &kSteps[step];

    lf_text_clear(&s_out);
    lf_text_str(&s_out, "Pas ");
    lf_text_int(&s_out, (int32_t)step, 0U);
    lf_text_char(&s_out, '/');
    lf_text_int(&s_out, (int32_t)(TEST_STEPS - 1U), 0U);
    lf_text_str(&s_out, ": ");
    lf_text_str(&s_out, st->name);
    lf_text_str(&s_out, "   (stanga=");
    lf_text_sint(&s_out, st->left * TEST_SPEED, 0U);
    lf_text_str(&s_out, " dreapta=");
    lf_text_sint(&s_out, st->right * TEST_SPEED, 0U);
    lf_text_str(&s_out, ")\r\n  verifica: ");
    lf_text_str(&s_out, st->check);
    lf_text_str(&s_out, "\r\n");
    if (st->fix[0] != '\0')
    {
        lf_text_str(&s_out, "  daca nu : ");
        lf_text_str(&s_out, st->fix);
        lf_text_str(&s_out, "\r\n");
    }
    lf_text_send(&s_out);
}

static void autotest_run(void)
{
    bool     running = false;   /* secvența e pornită */
    bool     moving  = false;   /* roțile se învârt acum (altfel e pauză) */
    uint32_t step    = 1U;
    uint32_t phaseMs = millis();

    lf_uart_init(SERIAL_BAUD);
    autotest_print("\r\nTest automat roti: apasa SW2 ca sa porneasca / sa opreasca.");

    motors_set(0, 0);

    while (1)
    {
        __WFI();   /* SysTick trezește procesorul la fiecare 1 ms */
        uint32_t now = millis();

        if (button_pressed())
        {
            running = !running;
            moving  = running;
            step    = 1U;
            phaseMs = now;
            if (running)
            {
                autotest_print_step(step);
            }
            else
            {
                autotest_print("Oprit. SW2 = porneste din nou.");
            }
        }

        if (running)
        {
            uint32_t el = now - phaseMs;
            if (moving && (el >= AUTOTEST_RUN_MS))
            {
                moving  = false;   /* pauză între pași */
                phaseMs = now;
            }
            else if (!moving && (el >= AUTOTEST_PAUSE_MS))
            {
                step    = (step % (TEST_STEPS - 1U)) + 1U;   /* 1..8, apoi iar 1 */
                moving  = true;
                phaseMs = now;
                autotest_print_step(step);
            }
        }

        const test_step_t *st = &kSteps[(running && moving) ? step : 0U];
        motors_set((int16_t)(st->left * TEST_SPEED), (int16_t)(st->right * TEST_SPEED));

        led_set(running ? moving : ((now % 1000U) < 100U));
    }
}
#endif /* TEST_MODE == 2 */

#else /* !TEST_MODE */

/* ==========================================================
   CURSA: calibrare, start/stop, bucla de control
   ========================================================== */

/* Până la prima calibrare: polaritate activ LOW pe toți senzorii, virare ca în Config.h. */
#if CALIB_SAVED
/* Calibrare salvată în Config.h: robotul e gata de start imediat după pornire. */
static lf_cal_result_t s_cal        = {(uint8_t)(CALIB_SAVED_INVERT),
                                       (uint8_t)((CALIB_SAVED_VALID) & ~(uint32_t)(DEAD_SENSORS)),
                                       1, 0U, 0U, 0U, 1U};
static bool            s_calibrated = true;
#else
static lf_cal_result_t s_cal        = {0xFFU, 0xFFU, 1, 0U, 0U, 1U, 0U};
static bool            s_calibrated = false;
#endif
static lf_text_t       s_txt;   /* static: nu ocupă stiva */
#if MAZE_MODE
static bool            s_mazeSolved = false;   /* există drumul optim din tura de explorare */
#endif

/* Așteaptă următorul ciclu de control (CPU în sleep între cicluri). Returnează timpul curent. */
static uint32_t tick_wait(uint32_t *nextTick)
{
    while ((int32_t)(millis() - *nextTick) < 0)
    {
        __WFI();
    }
    *nextTick += CONTROL_PERIOD_MS;

    /* dacă bucla a rămas în urmă (ex. afișare), nu recupera în rafală */
    uint32_t now = millis();
    if ((int32_t)(now - *nextTick) > (int32_t)CONTROL_PERIOD_MS)
    {
        *nextTick = now + CONTROL_PERIOD_MS;
    }
    return now;
}

static void serial_print(const char *s)
{
    lf_text_clear(&s_txt);
    lf_text_str(&s_txt, s);
    lf_text_send(&s_txt);
}

#if SERIAL_LIVE
/* Flux live (cât așteaptă / calibrează), o linie la LIVE_PERIOD_MS:
 *   LIVE <ms> <faza> pin=<S10..S17> linie=<stânga..dreapta>
 * pin  : nivelul electric al fiecărui senzor, în ordinea S10 … S17
 * linie: '#' = senzorul vede linia după calibrarea curentă, '.' = fundal, 'x' = senzor exclus */
static lf_text_t s_live;

static void live_print(const char *phase)
{
    static uint32_t last = 0U;
    uint32_t        now  = millis();

    if ((now - last) < LIVE_PERIOD_MS)
    {
        return;
    }
    last = now;

    uint8_t raw  = read_sensors();
    uint8_t line = lf_cal_line(&s_cal, raw);
    uint8_t ok   = lf_order(s_cal.valid);

    lf_text_t *o = &s_live;
    lf_text_clear(o);
    lf_text_str(o, "LIVE ");
    lf_text_int(o, (int32_t)now, 0U);
    lf_text_char(o, ' ');
    lf_text_str(o, phase);
    lf_text_str(o, " pin=");
    for (uint32_t i = 0U; i < 8U; i++)
    {
        lf_text_char(o, ((((uint32_t)raw >> i) & 1U) != 0U) ? '1' : '0');
    }
    lf_text_str(o, " linie=");
    for (uint32_t i = 0U; i < 8U; i++)
    {
        char c = '.';
        if ((((uint32_t)ok >> i) & 1U) == 0U)
        {
            c = 'x';
        }
        else if ((((uint32_t)line >> i) & 1U) != 0U)
        {
            c = '#';
        }
        lf_text_char(o, c);
    }
    lf_text_str(o, s_calibrated ? " calibrat\r\n" : " necalibrat\r\n");
    lf_text_send(o);
}
#else
static inline void live_print(const char *phase)
{
    (void)phase;
}
#endif

/* ---------- Buton: apăsare / eliberare scurtă / eliberare lungă ---------- */

#if START_WITH_BUTTON
typedef enum
{
    BTN_NONE = 0,
    BTN_PRESS,   /* tocmai a fost apăsat */
    BTN_SHORT,   /* eliberat după mai puțin de LONG_PRESS_MS */
    BTN_LONG     /* eliberat după cel puțin LONG_PRESS_MS */
} btn_event_t;

static bool     s_btnStable   = false;
static bool     s_btnLastRaw  = false;
static uint32_t s_btnChangeMs = 0U;
static uint32_t s_btnDownMs   = 0U;

/* Debounce 20 ms. Nu blochează. */
static btn_event_t button_event(void)
{
    bool     raw = button_down();
    uint32_t now = millis();

    if (raw != s_btnLastRaw)
    {
        s_btnLastRaw  = raw;
        s_btnChangeMs = now;
    }
    if ((raw != s_btnStable) && ((now - s_btnChangeMs) >= 20U))
    {
        s_btnStable = raw;
        if (raw)
        {
            s_btnDownMs = now;
            return BTN_PRESS;
        }
        return ((now - s_btnDownMs) >= LONG_PRESS_MS) ? BTN_LONG : BTN_SHORT;
    }
    return BTN_NONE;
}

static inline bool button_held_long(void)
{
    return s_btnStable && ((millis() - s_btnDownMs) >= LONG_PRESS_MS);
}

/* Așteaptă eliberarea butonului și înghite evenimentul de eliberare. */
static void button_wait_release(void)
{
    while (s_btnStable || button_down())
    {
        (void)button_event();
        __WFI();
    }
}
#endif

/* ---------- Calibrare ---------- */

#if CALIB_MODE == 1
static void cal_report(const lf_cal_t *c)
{
    lf_text_t *o = &s_txt;

    lf_text_clear(o);
    lf_text_str(o, "\r\nCALIBRARE\r\n");
    for (uint32_t i = 0U; i < 8U; i++)
    {
        uint32_t bgBit   = ((uint32_t)s_cal.invert >> i) & 1U;
        uint32_t ones    = c->ones[i];
        uint32_t lineCnt = (bgBit != 0U) ? (c->samples - ones) : ones;

        lf_text_str(o, "  S");
        lf_text_int(o, (int32_t)(10U + i), 0U);
        lf_text_str(o, ": fundal=");
        lf_text_int(o, (int32_t)bgBit, 0U);
        lf_text_str(o, " linie=");
        lf_text_int(o, (int32_t)(bgBit ^ 1U), 0U);
        lf_text_str(o, "  linie vazuta in ");
        lf_text_int(o, (int32_t)lineCnt, 4U);
        lf_text_str(o, " / ");
        lf_text_int(o, (int32_t)c->samples, 0U);
        lf_text_str(o, " citiri  ");
        if (s_cal.fallback != 0U)
        {
            lf_text_str(o, "(robotul nu s-a miscat)");
        }
        else if ((((uint32_t)s_cal.valid >> i) & 1U) != 0U)
        {
            lf_text_str(o, "OK");
        }
        else
        {
            lf_text_str(o, "EXCLUS: nu a vazut linia (blocat sau prag gresit)");
        }
        lf_text_str(o, "\r\n");
    }

    lf_text_str(o, "  senzori folositi: ");
    lf_text_int(o, (int32_t)((s_cal.fallback != 0U) ? 8U : lf_popcount8(s_cal.valid)), 0U);
    lf_text_str(o, "/8\r\n");

    if (s_cal.onLine == 0U)
    {
        lf_text_str(o, "  NU VEDE LINIA: pune robotul cu senzorii pe linie si apasa iar SW2.\r\n");
        lf_text_send(o);
        return;
    }
    else if (s_cal.steerOk == 0U)
    {
        lf_text_str(o, "  ROTIRE ESUATA: linia nu a iesit de sub senzori.\r\n"
                       "  Verifica: robotul pe linie, bateria, motoarele (TEST_MODE 2).\r\n");
    }
    else if (s_cal.steer < 0)
    {
        lf_text_str(o, CALIB_AUTO_STEER ? "  virare: era INVERSATA -> corectata automat\r\n"
                                        : "  virare: INVERSATA -> pune MOTORS_SWAPPED 1 sau SENSORS_REVERSED 1\r\n");
    }
    else
    {
        lf_text_str(o, "  virare: corecta\r\n");
    }
    if ((s_cal.steerOk != 0U) && (s_cal.swept == 0U))
    {
        lf_text_str(o, "  atentie: linia nu a trecut pe sub toti senzorii\r\n");
    }
    lf_text_str(o, "SW2 scurt = start, SW2 lung = calibreaza din nou\r\n");
    lf_text_send(o);
}

#endif /* CALIB_MODE == 1 */

/* Ține LED-ul în starea dată `ms` milisecunde. Returnează true dacă între timp s-a apăsat SW2. */
static bool led_hold(bool on, uint32_t ms)
{
    led_set(on);
    uint32_t start = millis();
    while ((millis() - start) < ms)
    {
        __WFI();
#if START_WITH_BUTTON
        if (button_event() == BTN_PRESS)
        {
            return true;
        }
#endif
    }
    return false;
}

/* Rezultatul pe LED: 2 s aprins = problemă, apoi câte o clipire pentru fiecare senzor bun.
 * O apăsare pe SW2 întrerupe afișarea (eliberarea ei contează ca start / recalibrare). */
static void cal_show_led(void)
{
    if (led_hold(false, 400U))
    {
        return;
    }
    if ((s_cal.onLine == 0U) || ((CALIB_MODE == 1) && (s_cal.steerOk == 0U)) || (s_cal.fallback != 0U))
    {
        if (led_hold(true, 2000U) || led_hold(false, 500U))
        {
            return;
        }
    }
    uint32_t n = ((s_cal.onLine == 0U) || (s_cal.fallback != 0U)) ? 0U : lf_popcount8(s_cal.valid);
    for (uint32_t i = 0U; i < n; i++)
    {
        if (led_hold(true, 150U) || led_hold(false, 250U))
        {
            return;
        }
    }
    (void)led_hold(false, 500U);
}

#if CALIB_MODE == 1
/* Robotul se rotește singur pe linie. Returnează false dacă a fost oprită cu SW2. */
static bool calibrate(void)
{
    motors_set(0, 0);
    serial_print("\r\nCalibrare: robotul se roteste pe linie...\r\n");

    led_set(true);
    wait_ms(CALIB_DELAY_MS);   /* ia mâna de pe robot */

    lf_cal_t cal;
    lf_cal_init(&cal, millis());
    uint32_t nextTick = millis();

    while (cal.phase != LF_CAL_DONE)
    {
        uint32_t now = tick_wait(&nextTick);

#if START_WITH_BUTTON
        if (button_event() == BTN_PRESS)   /* SW2 = oprește calibrarea */
        {
            motors_set(0, 0);
            button_wait_release();
            serial_print("Calibrare oprita.\r\n");
            return false;
        }
#endif
        lf_out_t out = lf_cal_step(&cal, read_sensors(), now);
        motors_set(out.left, out.right);
        led_set(((now / 100U) % 2U) == 0U);   /* clipește repede cât calibrează */
        live_print("ROTIRE");
    }

    motors_set(0, 0);
    lf_cal_result_t r       = lf_cal_result(&cal);
    lf_cal_result_t prev    = s_cal;
    bool            prevCal = s_calibrated;
    /* valabilă doar dacă a văzut linia ȘI rotirea a ajuns pe margine (sensul virajului e sigur) */
    bool            good    = (r.onLine != 0U) && (r.steerOk != 0U);

    s_cal = r;            /* raportul și LED-ul arată rezultatul acestei încercări */
    cal_report(&cal);
    cal_show_led();

    if (good)
    {
        s_calibrated = true;
    }
    else
    {
        s_cal        = prev;      /* rămâne calibrarea de dinainte (sau niciuna) */
        s_cal.onLine = r.onLine;
        s_calibrated = prevCal;
        serial_print("Calibrarea NU a reusit: pune robotul cu senzorii pe o linie dreapta si apasa SW2 din nou.\r\n");
    }
    return true;
}

#else /* CALIB_MODE == 0: manual, pe NEGRU apoi pe ALB */

static void cal_text_hex8(lf_text_t *o, uint8_t v)
{
    static const char kHex[] = "0123456789ABCDEF";
    lf_text_str(o, "0x");
    lf_text_char(o, kHex[(v >> 4) & 0x0FU]);
    lf_text_char(o, kHex[v & 0x0FU]);
}

static void cal_report_manual(const lf_cal_acc_t *black, const lf_cal_acc_t *white)
{
    lf_text_t *o = &s_txt;

    lf_text_clear(o);
    lf_text_str(o, "\r\nCALIBRARE (negru / alb)\r\n");
    for (uint32_t i = 0U; i < 8U; i++)
    {
        uint32_t b = lf_acc_level(black, i);
        uint32_t w = lf_acc_level(white, i);

        lf_text_str(o, "  S");
        lf_text_int(o, (int32_t)(10U + i), 0U);
        lf_text_str(o, ": negru=");
        lf_text_int(o, (int32_t)b, 0U);
        lf_text_str(o, " alb=");
        lf_text_int(o, (int32_t)w, 0U);
        lf_text_str(o, "  ");
        if (b == w)
        {
            lf_text_str(o, "EXCLUS: la fel pe negru si pe alb (blocat sau prag gresit)");
        }
        else if ((lf_acc_stable(black, i) == 0U) || (lf_acc_stable(white, i) == 0U))
        {
            lf_text_str(o, "EXCLUS: instabil (robotul s-a miscat sau prag la limita)");
        }
        else
        {
            lf_text_str(o, "OK");
        }
        lf_text_str(o, "\r\n");
    }

    if (s_cal.onLine == 0U)
    {
        lf_text_str(o, "  ESUATA: niciun senzor nu face diferenta intre negru si alb.\r\n"
                       "  Verifica alimentarea shield-ului / pragul senzorilor. SW2 = incearca din nou.\r\n");
    }
    else
    {
        lf_text_str(o, "  senzori folositi: ");
        lf_text_int(o, (int32_t)lf_popcount8(s_cal.valid), 0U);
        lf_text_str(o, "/8\r\nPune robotul pe traseu. SW2 scurt = start, SW2 lung = calibreaza din nou\r\n");
        /* rândurile de copiat în Config.h, ca să nu mai calibrezi la fiecare pornire */
        lf_text_str(o, "Pentru Config.h (CALIB_SAVED 1):\r\n#define CALIB_SAVED_INVERT      ");
        cal_text_hex8(o, s_cal.invert);
        lf_text_str(o, "U\r\n#define CALIB_SAVED_VALID       ");
        cal_text_hex8(o, s_cal.valid);
        lf_text_str(o, "U\r\n");
    }
    lf_text_send(o);
}

/* Citește senzorii CALIB_SAMPLE_MS, cu robotul nemișcat. LED aprins cât citește. */
static void cal_sample(lf_cal_acc_t *acc, const char *phase)
{
    led_set(true);
    wait_ms(CALIB_DELAY_MS);   /* ia mâna de pe robot */
    lf_acc_reset(acc);
    uint32_t start = millis();
    while ((millis() - start) < CALIB_SAMPLE_MS)
    {
        __WFI();
        lf_acc_add(acc, read_sensors());
        live_print(phase);
    }
    led_set(false);
}

/* Pasul 1: pe NEGRU. Pasul 2 (după SW2): pe ALB. Returnează false dacă a fost anulată. */
static bool calibrate(void)
{
    lf_cal_acc_t black;
    lf_cal_acc_t white;

    motors_set(0, 0);
    serial_print("\r\nCalibrare: tine robotul cu senzorii pe NEGRU...\r\n");
    cal_sample(&black, "NEGRU");

    serial_print("Acum pune robotul pe ALB si apasa SW2 (SW2 lung = anuleaza).\r\n");
#if START_WITH_BUTTON
    while (1)   /* LED clipește repede: aștept robotul pe alb */
    {
        __WFI();
        btn_event_t e = button_event();
        if (e == BTN_SHORT)
        {
            break;
        }
        if (e == BTN_LONG)
        {
            serial_print("Calibrare anulata.\r\n");
            return false;
        }
        led_set(button_held_long() || (((millis() / 100U) % 2U) == 0U));
        live_print("MUTA_PE_ALB");
    }
#else
    uint32_t t0 = millis();
    while ((millis() - t0) < CALIB_MOVE_MS)
    {
        __WFI();
        led_set(((millis() / 100U) % 2U) == 0U);
    }
#endif
    serial_print("Calibrare: tine robotul pe ALB...\r\n");
    cal_sample(&white, "ALB");

    lf_cal_result_t r = lf_cal_manual(&black, &white);
    if (r.onLine != 0U)   /* niciun senzor bun: rămâne calibrarea veche */
    {
        s_cal        = r;
        s_calibrated = true;
    }
    else
    {
        s_cal.onLine = 0U;
    }
    cal_report_manual(&black, &white);
    cal_show_led();
    return true;
}

#endif /* CALIB_MODE */

/* ---------- Cutia neagră: ultimele BB_SAMPLES citiri din cursă, descărcate pe serial ---------- */

#if BLACKBOX
typedef struct
{
    uint16_t t10;     /* timp de la start, în unități de 10 ms */
    uint8_t  line;    /* senzori, bit0 = stânga (după calibrare) */
    uint8_t  flags;   /* bit0 = linie pierdută, bit1 = linia sub senzorii morți (estimată),
                         bit4..6 = faza maze + 1 (0 = cursă) */
    int16_t  err;     /* ultima eroare (-350..350) */
    int8_t   left;    /* comanda roții stângi */
    int8_t   right;   /* comanda roții drepte */
} bb_sample_t;

static bb_sample_t s_bb[BB_SAMPLES];
static uint32_t    s_bbHead    = 0U;
static uint32_t    s_bbCount   = 0U;
static uint32_t    s_bbStartMs = 0U;

static void bb_reset(uint32_t now)
{
    s_bbHead    = 0U;
    s_bbCount   = 0U;
    s_bbStartMs = now;
}

static void bb_add(uint32_t now, uint8_t line, const lf_state_t *st, lf_out_t out, uint32_t mazePhase)
{
    bb_sample_t *e = &s_bb[s_bbHead];

    e->t10   = (uint16_t)((now - s_bbStartMs) / 10U);
    e->line  = line;
    e->flags = (uint8_t)(((st->lost != 0U) ? 1U : 0U) | (((st->dark != 0U) && (st->lost == 0U)) ? 2U : 0U)
                       | ((mazePhase & 7U) << 4));
    e->err   = st->lastErr;
    e->left  = (int8_t)out.left;
    e->right = (int8_t)out.right;

    s_bbHead = (s_bbHead + 1U) % BB_SAMPLES;
    if (s_bbCount < BB_SAMPLES)
    {
        s_bbCount++;
    }
}

#if START_WITH_BUTTON   /* descărcarea se cere cât robotul așteaptă startul */
/* Format: "B <ms> <linie stânga->dreapta> <err> <L> <R> <stare>", stare: V vede, G gol (estimat), P pierdută */
static void bb_dump(void)
{
    lf_text_t *o = &s_txt;

    lf_text_clear(o);
    lf_text_str(o, "BB START n=");
    lf_text_int(o, (int32_t)s_bbCount, 0U);
    lf_text_str(o, " perioada_ms=");
    lf_text_int(o, (int32_t)BB_PERIOD_MS, 0U);
    lf_text_str(o, " KP=");
    lf_text_int(o, KP, 0U);
    lf_text_str(o, " KD=");
    lf_text_int(o, KD, 0U);
    lf_text_str(o, " BASE=");
    lf_text_int(o, BASE_SPEED, 0U);
    lf_text_str(o, " BOOST=");
    lf_text_int(o, BOOST_SPEED, 0U);
    lf_text_str(o, "\r\n");
    lf_text_send(o);
    lf_text_clear(o);

    for (uint32_t k = 0U; k < s_bbCount; k++)
    {
        const bb_sample_t *e = &s_bb[(s_bbHead + BB_SAMPLES - s_bbCount + k) % BB_SAMPLES];

        if (o->len > (sizeof(o->buf) - 64U))
        {
            lf_text_send(o);
            lf_text_clear(o);
        }
        lf_text_str(o, "B ");
        lf_text_int(o, (int32_t)e->t10 * 10, 0U);
        lf_text_char(o, ' ');
        for (uint32_t i = 0U; i < 8U; i++)
        {
            lf_text_char(o, ((((uint32_t)e->line >> i) & 1U) != 0U) ? '#' : '.');
        }
        lf_text_char(o, ' ');
        lf_text_int(o, e->err, 0U);
        lf_text_char(o, ' ');
        lf_text_int(o, e->left, 0U);
        lf_text_char(o, ' ');
        lf_text_int(o, e->right, 0U);
        lf_text_char(o, ' ');
        lf_text_char(o, ((e->flags & 1U) != 0U) ? 'P' : (((e->flags & 2U) != 0U) ? 'G' : 'V'));
        {
            /* faza maze: U urmărește, X peste intersecție, O oprit, R rotire, F final, E eroare */
            static const char kPh[8] = {' ', 'U', 'X', 'O', 'R', 'F', 'E', '?'};
            uint32_t ph = ((uint32_t)e->flags >> 4) & 7U;
            if (ph != 0U)
            {
                lf_text_char(o, ' ');
                lf_text_char(o, kPh[ph]);
            }
        }
        lf_text_str(o, "\r\n");
    }
    lf_text_str(o, "BB END\r\n");
    lf_text_send(o);
}
#endif /* START_WITH_BUTTON */
#endif

/* ---------- Așteptare start ---------- */

static void wait_for_start(void)
{
    motors_set(0, 0);

#if START_WITH_BUTTON
    /* LED: 1 clipire pe secundă = necalibrat, 2 clipiri = calibrat, aprins = apăsare lungă */
    uint32_t t0 = millis();
    while (1)
    {
        __WFI();
        btn_event_t e = button_event();

        if ((e == BTN_LONG) || ((e == BTN_SHORT) && !s_calibrated))
        {
            bool calOk = calibrate();
#if MAZE_MODE
            s_mazeSolved = false;   /* calibrare nouă = explorare nouă */
#endif
#if CALIB_AUTO_START && (CALIB_MODE == 1)
            /* calibrarea automată a reușit (a văzut linia și sensul virajului): pornește direct */
            if (calOk && s_calibrated && (s_cal.onLine != 0U) && (s_cal.steerOk != 0U))
            {
                break;
            }
#else
            (void)calOk;
#endif
            t0 = millis();
            continue;
        }
        if (e == BTN_SHORT)
        {
            break;   /* start */
        }

        uint32_t ph = (millis() - t0) % 1000U;
        bool     on;
        if (button_held_long())
        {
            on = true;
        }
        else if (!s_calibrated)
        {
            on = (ph < 100U);
        }
        else
        {
            on = (ph < 100U) || ((ph >= 250U) && (ph < 350U));
        }
        led_set(on);
        live_print(s_calibrated ? "GATA_DE_START" : "ASTEPT");
#if BLACKBOX
        if (lf_uart_getc() == 'd')   /* cerere de pe laptop: descarcă ultima cursă */
        {
            bb_dump();
        }
#endif
    }
#else
    wait_ms(START_DELAY_MS);
    if (!s_calibrated)
    {
        (void)calibrate();
    }
#endif

    /* pauza de start: LED aprins */
    led_set(true);
    wait_ms(START_DELAY_MS);
    led_set(false);
    serial_print("Start\r\n");
}

/* ---------- Debug pe portul serial ---------- */

#if DEBUG_LF
static void debug_print(uint8_t line, const lf_state_t *s, lf_out_t out)
{
    lf_text_t *o = &s_txt;

    lf_text_clear(o);
    lf_text_str(o, "S=");
    for (uint32_t i = 0U; i < 8U; i++)   /* de la stânga la dreapta */
    {
        lf_text_char(o, ((((uint32_t)line >> i) & 1U) != 0U) ? '#' : '.');
    }
    lf_text_str(o, " err=");
    lf_text_int(o, s->lastErr, 4U);
    lf_text_str(o, " L=");
    lf_text_sint(o, out.left, 4U);
    lf_text_str(o, " R=");
    lf_text_sint(o, out.right, 4U);
    lf_text_str(o, (s->lost != 0U) ? " PIERDUTA\r\n" : "\r\n");
    lf_text_send(o);
}
#endif

/* ---------- Maze ---------- */

#if MAZE_MODE
static lf_maze_t s_maze;   /* static: drumul rămâne între ture */

static void maze_print_decision(const lf_maze_t *m)
{
    lf_text_t *o = &s_txt;

    lf_text_clear(o);
    if ((m->availL == 0U) && (m->availS == 0U) && (m->availR == 0U))
    {
        lf_text_str(o, "MAZE fundatura -> B");
    }
    else
    {
        lf_text_str(o, "MAZE intersectie: stanga=");
        lf_text_int(o, m->availL, 0U);
        lf_text_str(o, " inainte=");
        lf_text_int(o, m->availS, 0U);
        lf_text_str(o, " dreapta=");
        lf_text_int(o, m->availR, 0U);
        lf_text_str(o, " -> ");
        lf_text_char(o, m->move);
    }
    lf_text_str(o, "   drum: ");
    lf_text_str(o, m->path);
    if (m->crossMs > 0U)
    {
        lf_text_str(o, "   [trecere linie ");
        lf_text_int(o, (int32_t)m->crossMs, 0U);
        lf_text_str(o, " ms, totul negru ");
        lf_text_int(o, (int32_t)m->allMs, 0U);
        lf_text_str(o, " ms, avans ");
        lf_text_int(o, (int32_t)m->inchMs, 0U);
        lf_text_str(o, " ms, linie medie ");
        lf_text_int(o, (int32_t)m->lineMs, 0U);
        lf_text_str(o, " ms]");
    }
    lf_text_str(o, "\r\n");
    lf_text_send(o);
}

/* O tură de maze: explorare (prima) sau rezolvare (după o explorare reușită). */
static void maze_run(void)
{
    const int32_t eff     = s_cal.steer * STEER_SIGN;
    const bool    solving = s_mazeSolved;
    lf_filter_t   filt    = {0U, 0U};
    uint32_t      nextTick = millis();
#if BLACKBOX
    uint32_t      bbLast   = nextTick;
    bb_reset(nextTick);
#endif

    /* partea A a senzorilor (bit0, S10) e stânga fizică dacă virajul nu e inversat */
    lf_maze_start(&s_maze, lf_order(s_cal.valid), (int8_t)((eff > 0) ? 1 : 0), solving ? 1U : 0U, nextTick);

    lf_text_t *o = &s_txt;
    lf_text_clear(o);
    lf_text_str(o, solving ? "MAZE tura 2: drumul optim " : "MAZE tura 1: explorare (mana ");
    lf_text_str(o, solving ? s_maze.path : (MAZE_HAND ? "dreapta)" : "stanga)"));
    lf_text_str(o, "\r\n");
    lf_text_send(o);

    while (1)
    {
        uint32_t now = tick_wait(&nextTick);

#if START_WITH_BUTTON
        if (button_event() == BTN_PRESS)   /* SW2 = stop */
        {
            serial_print("MAZE oprit cu SW2\r\n");
            break;
        }
#endif

        uint8_t    line = lf_filter(&filt, lf_cal_line(&s_cal, read_sensors()));
        mz_event_t ev;
        lf_out_t   out  = lf_maze_step(&s_maze, line, now, &ev);

        if (eff < 0)   /* virare inversată, ca în cursă */
        {
            int16_t tmp = out.left;
            out.left    = out.right;
            out.right   = tmp;
        }
        motors_set(out.left, out.right);
        led_set(s_maze.phase != MZ_FOLLOW);   /* LED aprins = intersecție / rotire */

#if BLACKBOX
        if ((now - bbLast) >= BB_PERIOD_MS)
        {
            bbLast = now;
            bb_add(now, line, &s_maze.st, out, (uint32_t)s_maze.phase + 1U);
        }
#endif

        if (ev == MZ_EV_DECISION)
        {
            maze_print_decision(&s_maze);
        }
        else if (ev == MZ_EV_FINISH)
        {
            HbridgeBrake(&g_hbridge);
            lf_text_clear(o);
            lf_text_str(o, "MAZE FINAL (totul negru ");
            lf_text_int(o, (int32_t)s_maze.allMs, 0U);
            lf_text_str(o, " ms, linie medie ");
            lf_text_int(o, (int32_t)s_maze.lineMs, 0U);
            lf_text_str(o, " ms). Drum optim: ");
            lf_text_str(o, s_maze.path);
            lf_text_str(o, solving ? "\r\n" : "\r\nPune robotul la start: SW2 = tura 2 pe drumul optim (SW2 lung = explorare noua)\r\n");
            lf_text_send(o);
            if (!solving)
            {
                s_mazeSolved = (s_maze.len > 0U);
            }
            led_set(true);
            wait_ms(FINISH_BRAKE_MS);
            break;
        }
        else if (ev == MZ_EV_ERROR)
        {
            serial_print("MAZE eroare: rotirea nu a gasit linia. Oprit.\r\n");
            break;
        }
    }

    HbridgeBrake(&g_hbridge);
    motors_invalidate();
#if START_WITH_BUTTON
    button_wait_release();
#endif
    wait_ms(300U);
}
#endif /* MAZE_MODE */

/* ---------- Cursa ---------- */

static void race_run(void)
{
    lf_uart_init(SERIAL_BAUD);
    serial_print("\r\nHackatonRobotica - line follower\r\n");
#if CALIB_SAVED
    serial_print(MAZE_MODE ? "Calibrare fixa (linie neagra pe alb). MAZE: pune robotul la start pe linie si apasa SW2.\r\n"
                           : "Calibrare fixa (linie neagra pe alb). Pune robotul pe linie si apasa SW2 = start.\r\n");
#else
    serial_print(CALIB_MODE ? "Pune robotul cu senzorii pe linie (pe un tronson drept) si apasa SW2: calibrare.\r\n"
                            : "Pune robotul cu senzorii pe NEGRU si apasa SW2: calibrare.\r\n");
#endif

    while (1)
    {
        wait_for_start();

#if MAZE_MODE
        maze_run();   /* maze în loc de cursă */
        continue;
#endif

        lf_state_t  state;
        lf_filter_t filt = {0U, 0U};
        lf_init(&state);
        lf_set_mask(&state, lf_order(s_cal.valid));   /* senzorii morți: ignorați, golul lor estimat */

        uint32_t nextTick = millis();
#if DEBUG_LF
        uint32_t lastPrint = nextTick;
#endif
#if BLACKBOX
        uint32_t bbLast = nextTick;
        bb_reset(nextTick);
#endif
#if FINISH_STOP
        /* finish = toți senzorii buni (cel mult FINISH_MIN_SENSORS) pe negru, FINISH_HOLD_MS fără întrerupere */
        const uint32_t finValid  = lf_popcount8(s_cal.valid);
        const uint32_t finMin    = (FINISH_MIN_SENSORS < finValid) ? FINISH_MIN_SENSORS : finValid;
        const uint32_t raceStart = nextTick;
        uint32_t       finSince  = 0U;
        bool           finOn     = false;
        bool           finished  = false;
#endif

        while (1)
        {
            uint32_t now = tick_wait(&nextTick);

#if START_WITH_BUTTON
            if (button_event() == BTN_PRESS)   /* SW2 în timpul cursei = stop */
            {
                break;
            }
#endif

            uint8_t  line = lf_filter(&filt, lf_cal_line(&s_cal, read_sensors()));

#if FINISH_STOP
            if ((finMin > 0U) && ((now - raceStart) >= FINISH_ARM_MS) && (lf_popcount8(line) >= finMin))
            {
                if (!finOn)
                {
                    finOn    = true;
                    finSince = now;
                }
                else if ((now - finSince) >= FINISH_HOLD_MS)
                {
                    finished = true;   /* linie groasă transversală = finish: oprește */
                    break;
                }
            }
            else
            {
                finOn = false;
            }
#endif

            lf_out_t out  = lf_step(&state, line, now);

            if ((s_cal.steer * STEER_SIGN) < 0)   /* virare inversată: din Config.h și/sau detectată la calibrare */
            {
                int16_t tmp = out.left;
                out.left    = out.right;
                out.right   = tmp;
            }
            motors_set(out.left, out.right);

            led_set(state.lost != 0U);   /* LED aprins = linia pierdută */

#if BLACKBOX
            if ((now - bbLast) >= BB_PERIOD_MS)
            {
                bbLast = now;
                bb_add(now, line, &state, out, 0U);
            }
#endif

#if DEBUG_LF
            if ((now - lastPrint) >= DEBUG_PERIOD_MS)
            {
                lastPrint = now;
                debug_print(line, &state, out);
            }
#endif
        }

#if START_WITH_BUTTON
        HbridgeBrake(&g_hbridge);
        motors_invalidate();
        button_wait_release();
        wait_ms(300U);
#if FINISH_STOP
        if (finished)
        {
            serial_print("FINISH\r\n");
        }
#endif
        serial_print(BLACKBOX ? "Stop (trimite 'd' pentru inregistrarea cursei)\r\n" : "Stop\r\n");
#elif FINISH_STOP
        if (finished)   /* fără buton: după finish rămâne oprit până la resetare */
        {
            HbridgeBrake(&g_hbridge);
            serial_print("FINISH\r\n");
            while (1)
            {
                __WFI();
            }
        }
#endif
    }
}

#endif /* TEST_MODE */

/* ==========================================================
   MAIN
   ========================================================== */

int main(void)
{
    BOARD_InitHardware();
    BOARD_InitBootPins();
    BOARD_InitBootPeripherals();

    (void)SysTick_Config(SystemCoreClock / 1000U);

    HbridgeInit(&g_hbridge,
                CTIMER0_PERIPHERAL,
                CTIMER0_PWM_PERIOD_CH,
                CTIMER0_PWM_1_CHANNEL,
                CTIMER0_PWM_2_CHANNEL,
                GPIO0, 24U,
                GPIO0, 27U);

    motors_set(0, 0);   /* motoare oprite până la start */

#if SENSOR_PULLUP
    sensors_pullup_init();
#endif
    ui_init();

#if TEST_MODE == 1
    test_run();       /* nu se întoarce */
#elif TEST_MODE == 2
    autotest_run();   /* nu se întoarce */
#elif TEST_MODE == 3
    fullpower_run();  /* nu se întoarce */
#elif TEST_MODE == 4
    samespeed_run();  /* nu se întoarce */
#elif TEST_MODE == 5
    balance_run();    /* nu se întoarce */
#else
    race_run();   /* nu se întoarce */
#endif

    return 0;
}
