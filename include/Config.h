#ifndef CONFIG_H
#define CONFIG_H

/* ==========================================================
   CONFIGURARE LINE FOLLOWER
   Toți parametrii de reglaj sunt aici.
   ========================================================== */

/* ---------- Debug ----------
 * 1 = afișează senzorii/eroarea/vitezele prin semihosting (doar cu debugger conectat).
 * Lasă 0 pentru cursă: PRINTF prin semihosting oprește procesorul la fiecare apel. */
#define DEBUG_LF                0
#define DEBUG_PERIOD_MS         200U    /* cât de des se afișează (ms) */

/* ---------- Start / stop ----------
 * START_WITH_BUTTON 1: robotul așteaptă apăsarea butonului SW2; încă o apăsare = stop.
 *                      LED-ul roșu clipește cât timp așteaptă.
 * START_WITH_BUTTON 0: pornește singur după START_DELAY_MS. */
#define START_WITH_BUTTON       1
#define START_DELAY_MS          2000U   /* pauza după apăsare (sau după pornire, fără buton) */

/* ---------- Timp ---------- */
#define CONTROL_PERIOD_MS       2U      /* bucla de control: 2 ms = 500 Hz */
#define D_WINDOW_MS             10U     /* derivata se calculează pe ultimele 10 ms */

/* ---------- Senzori ----------
 * SENSOR_POLARITY:
 *   0 = auto-detect la pornire (majoritatea senzorilor văd fundalul)
 *   1 = senzorul dă 1 pe linie (active HIGH)
 *   2 = senzorul dă 0 pe linie (active LOW)
 * SENSORS_REVERSED: pune 1 dacă S10 este în DREAPTA robotului.
 * SENSOR_PULLUP: 1 = activează pull-up intern pe pinii senzorilor
 *                (ieșirile LM339 sunt open-collector; nu strică dacă shield-ul are deja pull-up). */
#define SENSOR_POLARITY         0
#define SENSORS_REVERSED        0
#define SENSOR_PULLUP           1
#define CROSS_MIN_SENSORS       6U      /* >= atâția senzori activi = intersecție -> mergi drept */

/* ---------- Viteze (interval -100 .. 100) ---------- */
#define BASE_SPEED              45      /* viteza normală */
#define BOOST_SPEED             60      /* viteza pe linie dreaptă lungă (pune = BASE_SPEED ca să dezactivezi) */
#define BOOST_ERR               60      /* |eroare| sub asta = "drept" */
#define BOOST_AFTER_MS          300U    /* după cât timp de mers drept intră boost-ul */
#define ACCEL_PER_S             150     /* cât de repede crește viteza de bază (unități/secundă) */
#define MAX_SPEED               100     /* limită superioară pe roată */
#define MAX_REVERSE             50      /* cât de tare are voie o roată să meargă înapoi în viraje */
#define CURVE_SLOWDOWN          20      /* cât scade viteza de bază la eroare maximă */
#define MOTOR_DEADBAND          15      /* sub această valoare motoarele nu pornesc (compensare) */

/* ---------- Regulator PD ----------
 * eroare: -350 (linia complet în stânga) .. +350 (complet în dreapta)
 * corecție = (KP * eroare + KD * (eroare - eroarea de acum D_WINDOW_MS)) / 100 */
#define KP                      20
#define KD                      90

/* ---------- Pierdere linie ---------- */
#define LOST_STRAIGHT_MS        150U    /* linia pierdută din centru: continuă drept atât (gol în linie) */
#define LOST_CENTER_ERR         100     /* |ultima eroare| sub asta = linia era "pe centru" */
#define SEARCH_SPEED            50      /* viteza de rotire când caută linia */
#define LOST_STOP_MS            1500U   /* după atât timp fără linie -> oprește motoarele */

/* ---------- Motoare ----------
 * Conform ghidului: motor 1 (speed1) = dreapta, motor 2 (speed2) = stânga.
 * Dacă robotul virează invers decât trebuie, pune MOTORS_SWAPPED 1.
 * Dacă o roată merge înapoi când ar trebui înainte, pune INVERT pe 1 pentru ea. */
#define MOTORS_SWAPPED          0
#define MOTOR_LEFT_INVERT       0
#define MOTOR_RIGHT_INVERT      0

#endif /* CONFIG_H */
