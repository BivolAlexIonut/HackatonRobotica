#ifndef CONFIG_H
#define CONFIG_H

/* ==========================================================
   CONFIGURARE LINE FOLLOWER
   Toți parametrii de reglaj sunt aici.
   ========================================================== */

/* ---------- Mod test ----------
 * TEST_MODE 0: cursă normală. PUNE 0 ÎNAINTE DE CONCURS.
 * TEST_MODE 1: testul de motoare + monitorul de senzori, pe portul serial al MCU-LINK
 *   (J17): /dev/ttyACM0, SERIAL_BAUD baud. Comenzi: tastatura din terminal sau SW2.
 * TEST_MODE 2: test automat al roților, fără terminal. SW2 = pornește / oprește;
 *   pașii (stânga, dreapta, ambele, rotiri) rulează singuri în buclă.
 * TEST_MODE 3: test minim: ambele motoare 100% înainte imediat după pornire,
 *   fără buton și fără flag-uri. Doar cu roțile ridicate!
 * TEST_MODE 4: viteză egală: ambele motoare înainte cu TEST_FWD_SPEED, pornesc după 1 s;
 *   SW2 = oprește / pornește. Pentru reglajul din potențiometre.
 * TEST_MODE 5: echilibrare automată: robotul pe o linie dreaptă, SW2 = o cursă dreaptă
 *   fără corecție; după fiecare cursă ajustează MOTOR_*_GAIN. Repeți până scrie
 *   "ECHILIBRAT" pe portul serial (sau LED aprins 3 s), apoi treci valorile mai jos. */
#define TEST_MODE               0
#define TEST_FWD_SPEED          45      /* TEST_MODE 4: viteza ambelor motoare */
#define BAL_SPEED               45      /* TEST_MODE 5: viteza cursei drepte */
#define BAL_RUN_MS              1500U   /* TEST_MODE 5: durata maximă a unei curse */
#define BAL_STOP_ERR            250     /* TEST_MODE 5: se oprește dacă linia s-a mutat atât */
#define BAL_OK_ERR              50      /* TEST_MODE 5: mutare sub atât pe toată cursa = echilibrat */
#define BAL_START_STEP          8       /* TEST_MODE 5: primul pas de ajustare (%) */
#define TEST_SPEED              40      /* viteza motoarelor în test (se schimbă cu +/-) */
#define TEST_MOTOR_MS           3000U   /* motoarele se opresc singure după atât (0 = nu se opresc) */
#define TEST_PRINT_MS           200U    /* cât de des se redesenează monitorul */
#define AUTOTEST_RUN_MS         2000U   /* TEST_MODE 2: cât merge fiecare pas */
#define AUTOTEST_PAUSE_MS       1000U   /* TEST_MODE 2: pauza dintre pași */

/* ---------- Port serial (MCU-LINK, J17 -> /dev/ttyACM0) ----------
 * În cursă se afișează aici raportul de calibrare (și debug-ul, dacă DEBUG_LF 1).
 * Merge și fără debugger; dacă nu e nimic conectat, nu deranjează. */
#define SERIAL_BAUD             115200U
#define SERIAL_LIVE             1       /* 1 = cât așteaptă / calibrează trimite senzorii live (nu și în cursă) */
#define LIVE_PERIOD_MS          100U    /* cât de des (ms) */
#define BLACKBOX                1       /* 1 = înregistrează cursa (ultimele BB_SAMPLES citiri); 'd' pe serial = descarcă */
#define BB_PERIOD_MS            10U     /* o citire la 10 ms */
#define BB_SAMPLES              1500U   /* 1500 x 10 ms = ultimele 15 s din cursă */

/* ---------- Debug ----------
 * 1 = în cursă afișează pe portul serial senzorii/eroarea/vitezele.
 * Fiecare afișare ține bucla ~4 ms; lasă 0 pentru concurs. */
#define DEBUG_LF                0
#define DEBUG_PERIOD_MS         200U    /* cât de des se afișează (ms) */

/* ---------- Start / stop ----------
 * START_WITH_BUTTON 1 (cu SW2):
 *   - prima apăsare scurtă = calibrare (vezi CALIB_MODE)
 *   - următoarea apăsare scurtă = start; în cursă orice apăsare = stop
 *   - apăsare lungă (ține LONG_PRESS_MS) = calibrează din nou
 * START_WITH_BUTTON 0: după START_DELAY_MS calibrează singur și pornește. */
#define START_WITH_BUTTON       1
#define START_DELAY_MS          1000U   /* pauza dintre start și plecare (ia mâna de pe robot) */
#define LONG_PRESS_MS           1000U   /* apăsare lungă = recalibrare */

/* ---------- Calibrare ----------
 * CALIB_MODE 0 = manuală pe foaie (implicit):
 *   SW2 -> robotul ținut pe NEGRU (LED aprins, CALIB_SAMPLE_MS)
 *   LED clipește repede -> mută robotul pe ALB și apasă SW2 -> citește pe alb
 *   apoi pune robotul pe traseu și SW2 = start.
 *   Un senzor e folosit doar dacă dă niveluri diferite pe negru și pe alb.
 * CALIB_MODE 1 = automată: robotul se rotește singur pe linie (vezi mai jos). */
#define CALIB_MODE              0       /* 0 = manuală: robotul ținut pe NEGRU, apoi pe ALB */
#define LINE_IS_BLACK           1       /* 1 = linie neagră pe fundal alb, 0 = linie albă pe negru */
#define CALIB_SAMPLE_MS         1500U   /* cât citește pe negru / pe alb */
#define CALIB_STABLE_PCT        90U     /* senzorul trebuie să stea pe același nivel în atâtea % din citiri */
#define CALIB_MOVE_MS           3000U   /* doar fără buton: timp pentru mutarea de pe negru pe alb */

/* ---------- Calibrare salvată (o singură calibrare, apoi doar start) ----------
 * CALIB_SAVED 0: robotul se calibrează pe foaie după fiecare pornire (ca până acum).
 * CALIB_SAVED 1: la pornire folosește valorile de mai jos și e direct "gata de start"
 *   (SW2 scurt = start). SW2 lung recalibrează tot oricând, doar până la oprire.
 * Cum le obții: calibrezi o dată cu CALIB_SAVED 0, cu cablul conectat
 *   (screen /dev/tty.usbmodem* 115200). La sfârșitul raportului apar două rânduri
 *   "#define CALIB_SAVED_INVERT ..." și "#define CALIB_SAVED_VALID ...": copiază-le aici,
 *   pune CALIB_SAVED 1, Build și încarcă programul. Recalibrează dacă se schimbă
 *   pista, lumina, înălțimea senzorilor sau potențiometrele RV1/RV2. */
#define CALIB_SAVED             0       /* 0 = calibrare la pornire (SW2 pe negru, SW2 pe alb) */
#define CALIB_SAVED_INVERT      0x00U   /* negru = 1 la toți senzorii -> nimic inversat */
#define CALIB_SAVED_VALID       0xF3U   /* toți, fără D3 + D4 (S12 + S13) */

/* ---------- Calibrare automată (CALIB_MODE 1) ----------
 * Robotul se pune cu senzorii PE LINIE, pe un tronson drept. Se rotește pe loc
 * într-o parte până linia ajunge sub senzorul de margine, apoi în cealaltă, apoi revine pe centru.
 * Învață pentru fiecare senzor ce înseamnă linie/fundal, exclude senzorii care nu
 * văd linia și, dacă virajul e invers (CALIB_AUTO_STEER 1), îl corectează singur. */
#define CALIB_DELAY_MS          500U    /* după apăsare, până începe să citească (ia mâna de pe robot) */
#define CALIB_SPEED             40      /* viteza de rotire la calibrare (era 30: prea încet cu echilibrarea 86/65) */
#define CALIB_STILL_MS          300U    /* cât stă pe loc la început */
#define CALIB_TURN_MS           2500U   /* timp maxim pentru o rotire (era 1000: expira înainte să ajungă linia pe margine) */
#define CALIB_EDGE_ERR          300     /* |poziție| >= asta = linia e sub senzorul de margine */
#define CALIB_CENTER_ERR        100     /* |poziție| sub asta = robotul e pe centru */
#define CALIB_LOST_MS           30U     /* linie pierdută atât după |poziție| >= CALIB_EDGE_ERR/2 = a ieșit pe margine */
#define CALIB_MAX_JUMP          200     /* salt de poziție mai mare într-o citire = zgomot, ignorat */
#define CALIB_MIN_SAMPLES       5U      /* un senzor e bun dacă a văzut linia măcar atâtea citiri */
#define CALIB_AUTO_STEER        1       /* 1 = corectează automat virajul invers */
#define CALIB_AUTO_START        1       /* 1 = după o calibrare automată reușită pornește direct (o apăsare pe SW2) */

/* ---------- Timp ---------- */
#define CONTROL_PERIOD_MS       2U      /* bucla de control: 2 ms = 500 Hz */
#define D_WINDOW_MS             20U     /* derivata se calculează pe ultimele 20 ms (era 10) */

/* ---------- Senzori ----------
 * SENSOR_POLARITY:
 *   0 = din calibrare, separat pentru fiecare senzor (recomandat)
 *   1 = senzorul dă 1 pe linie (active HIGH)
 *   2 = senzorul dă 0 pe linie (active LOW)
 * SENSORS_REVERSED: pune 1 dacă S10 este în DREAPTA robotului.
 * SENSOR_PULLUP: 1 = activează pull-up intern pe pinii senzorilor
 *                (ieșirile LM339 sunt open-collector; nu strică dacă shield-ul are deja pull-up). */
#define SENSOR_POLARITY         0       /* 0 = din calibrare (negru/alb), pentru fiecare senzor */
#define SENSORS_REVERSED        0
#define SENSOR_PULLUP           1
/* Senzori defecți (bit0 = S10 … bit7 = S17): excluși mereu, oricare ar fi calibrarea.
 * Placa de senzori a fost schimbată: toți cei 8 senzori merg -> 0x00 (niciun senzor exclus).
 * Dacă un senzor se strică din nou, pune bitul lui aici (ex. 0x18 = S13 + S14).
 * Golul senzorilor excluși (DEAD_GAP_*) se folosește doar dacă există senzori excluși
 * (aici sau la calibrare); cu toți senzorii buni nu are niciun efect. */
#define DEAD_SENSORS            0x0CU   /* D3 + D4 (S12 + S13): LED-urile lor IR nu se aprind */
#define DEAD_GAP_ERR            150
#define DEAD_GAP_MS             1500U
#define CENTER_SHIFT            100     /* senzor mort la mijloc (S13 sau S14): linia ținută sub perechea bună vecină */
#define CROSS_MIN_SENSORS       5U      /* >= atâția senzori activi = intersecție -> mergi drept */

/* ---------- Maze (labirint din linii) ----------
 * MAZE_MODE 1: în loc de cursă, robotul rezolvă un maze din linii negre:
 *   SW2 (calibrat)  -> tura 1: explorează cu regula mâinii (MAZE_HAND) până la pata neagră;
 *                      la final afișează pe serial drumul simplificat
 *   SW2 din nou     -> tura 2: de la start, direct pe drumul cel mai scurt
 *   SW2 lung        -> recalibrează și uită drumul (explorare nouă)
 * Reglaj:
 *   la intersecții se rotește prea devreme / prea târziu -> MAZE_AXLE_MM (avansul se
 *     calculează singur din viteză: trecerea peste linie x MAZE_AXLE_MM / MAZE_LINE_MM)
 *   rotirea se oprește înainte de linie / trece de ea   -> MAZE_TURN_SPEED, MAZE_ALIGN_ERR
 *   nu se oprește pe banda de final -> scade MAZE_FINISH_PCT (ex. 160)
 *   se oprește la o intersecție (crede că e final) -> crește MAZE_FINISH_PCT (ex. 250)
 *   vede intersecții false în curbe -> MAZE_EDGE_SAMPLES mai mare */
#define MAZE_MODE               1
#define MAZE_HAND               0       /* 0 = mâna stângă, 1 = mâna dreaptă */
#define MAZE_SPEED              30      /* viteza în maze (mai mică decât în cursă) */
#define MAZE_TURN_SPEED         38      /* viteza de rotire pe loc la intersecții */
#define MAZE_STOP_MS            250U    /* oprire scurtă înainte de rotire (altfel inerția o face curbă) */
#define MAZE_TURN_SLOW          28      /* viteza după ce linia nouă apare (mai mică = se poate bloca roata dreaptă, 65 %) */
#define MAZE_GAP_MS             150U    /* linia poate sta sub D3/D4 cel mult atât; apoi e fundătură (în cursă: DEAD_GAP_MS) */
#define MAZE_AXLE_MM            100U    /* MĂSOARĂ: distanța de la senzori până la axul roților (mm) */
#define MAZE_LINE_MM            22U     /* lățimea liniei (19 mm) + ~3 mm cât "vede" un senzor */
#define MAZE_LINE_MS_INIT       100U    /* estimare inițială: cât durează trecerea peste o linie (ms);
                                           se corectează singură la fiecare intersecție */
#define MAZE_FINISH_PCT         160U    /* final = totul negru cel puțin 160 % din trecerea peste o linie
                                           (banda groasă); o intersecție în cruce dă ~100 % */
#define MAZE_INCH_MS            250U    /* avans folosit doar dacă trecerea nu se poate măsura */
#define MAZE_INCH_MIN_MS        80U     /* limitele avansului calculat */
#define MAZE_INCH_MAX_MS        1500U
#define MAZE_EDGE_SAMPLES       3U      /* câte citiri la rând (x 2 ms) trebuie să vadă ramificația */
#define MAZE_BRANCH_SENSORS     3U      /* ramificație = cel puțin atâția senzori aprinși (linia normală are 1-2) */
#define MAZE_CENTERED           0       /* 1 = în maze linia ținută pe centru (ignoră CENTER_SHIFT) */
#define MAZE_LOST_MS            60U     /* linia lipsește atât = fundătură -> întoarcere */
#define MAZE_TURN_MIN_MS        150U    /* la rotire: cel puțin atât până caută linia nouă */
#define MAZE_TURN_MAX_MS        5000U   /* rotire mai lungă = eroare, se oprește */
#define MAZE_ALIGN_ERR          120     /* rotirea se oprește când linia e la atât de centru */
#define MAZE_IGNORE_MS          150U    /* după o mișcare: nu caută intersecții atât timp (era 250) */
#define MAZE_PATH_MAX           100U    /* câte mișcări ține minte */
#define FINISH_BRAKE_MS         500U    /* cât frânează pe pata de final */

/* ---------- Linia de finish ----------
 * FINISH_STOP 1: robotul se oprește singur când trece peste o linie neagră groasă,
 * transversală (toți senzorii buni pe negru), adică linia de finish.
 * Ca să nu confunde finish-ul cu o intersecție sau cu o linie transversală subțire,
 * senzorii trebuie să stea toți pe negru cel puțin FINISH_HOLD_MS fără întrerupere.
 *   - se oprește la intersecții / linii subțiri -> crește FINISH_HOLD_MS;
 *   - trece peste finish fără să se oprească  -> scade FINISH_HOLD_MS.
 * În înregistrarea cursei (cutia neagră, o citire la 10 ms) numără câte rânduri
 * "########" (sau toți senzorii buni) are finish-ul: FINISH_HOLD_MS ≈ jumătate x 10 ms.
 * FINISH_ARM_MS: în primele atâtea ms după plecare finish-ul e ignorat
 * (dacă robotul pleacă de pe linia de start / finish). */
#define FINISH_STOP             1
#define FINISH_MIN_SENSORS      8U      /* câți senzori pe negru = finish (limitat la câți senzori buni ai) */
#define FINISH_HOLD_MS          60U
#define FINISH_ARM_MS           1500U

/* ---------- Viteze (interval -100 .. 100) ---------- */
#define BASE_SPEED              40      /* viteza normală (era 45) */
#define BOOST_SPEED             50      /* viteza pe linie dreaptă lungă (pune = BASE_SPEED ca să dezactivezi) */
#define BOOST_ERR               60      /* |eroare| sub asta = "drept" */
#define BOOST_AFTER_MS          300U    /* după cât timp de mers drept intră boost-ul */
#define ACCEL_PER_S             150     /* cât de repede crește viteza de bază (unități/secundă) */
#define MAX_SPEED               100     /* limită superioară pe roată */
#define MAX_REVERSE             60      /* cât de tare are voie o roată să meargă înapoi în viraje */
#define CURVE_SLOWDOWN          30      /* cât scade viteza de bază la eroare maximă (era 20) */
#define MOTOR_DEADBAND          15      /* sub această valoare motoarele nu pornesc (compensare) */

/* ---------- Regulator PID neted ----------
 * eroare: -350 (linia complet în stânga) .. +350 (complet în dreapta)
 * eroarea e întâi filtrată (ERR_FILTER_MS), apoi:
 *   corecție = (KP * e + KD * (e - e de acum D_WINDOW_MS)) / 100 + KI * integrală / 100000
 * iar corecția se poate schimba cu cel mult CORR_SLEW_PER_S pe secundă.
 * Reglaj:
 *   încă smucește stânga-dreapta  -> crește ERR_FILTER_MS (20-30) sau scade CORR_SLEW_PER_S
 *   iese din curbe / reacționează târziu -> crește KP sau CORR_SLEW_PER_S, scade ERR_FILTER_MS
 *   oscilează (zig-zag lent)       -> crește KD sau scade KP
 *   în curbe lungi stă lângă linie -> crește KI (I_LIMIT limitează efectul) */
#define KP                      18      /* era 25: oscila amplu stânga-dreapta */
#define KD                      70      /* amortizare: frânează oscilația */
#define KI                      0       /* 0 = fără termen I (I întârzie și mărește oscilația) */
#define I_LIMIT                 20      /* cât poate adăuga I la corecție, maxim */
#define ERR_FILTER_MS           20U     /* filtrul pe eroare (0 = fără filtru); mai mare = mai lin, dar mai târziu */
#define CORR_SLEW_PER_S         3500    /* corecția se schimbă cu cel mult atât pe secundă (0 = fără limită) */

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
/* STEER_INVERT 1: inversează doar virajul din cursă (linia în dreapta -> virează dreapta).
 * Pune 1 dacă robotul virează în partea opusă liniei și iese de pe traseu.
 * Nu schimbă motoarele, echilibrarea (MOTOR_*_GAIN) sau testele. */
#define STEER_INVERT            1
/* Cu calibrarea automată (CALIB_MODE 1, CALIB_AUTO_STEER 1) sensul virajului se află din
 * rotire, deci STEER_INVERT se folosește doar dacă rotirea nu l-a putut determina. */
#define STEER_AUTO              ((CALIB_MODE == 1) && CALIB_AUTO_STEER && !CALIB_SAVED)
#define STEER_SIGN              ((STEER_INVERT && !STEER_AUTO) ? -1 : 1)
#define MOTOR_LEFT_INVERT       0
#define MOTOR_RIGHT_INVERT      1

/* Echilibrare motoare (în %, 100 = neschimbat). Se aplică după compensarea deadband.
 * Măsurat la aceeași comandă (TEST_MODE 4, viteza 45), dreapta 4.40 V:
 *   stânga 100 % -> 6.30 V, 70 % -> 5.03 V  => ~0.042 V/%, pentru 4.40 V -> 55 %.
 *   La 55 % robotul trage spre STÂNGA (roata stângă prea lentă) -> 63 %.
 * Reglaj după cum merge robotul pus jos (contează turația, nu tensiunea):
 *   trage spre STÂNGA  -> crește MOTOR_LEFT_GAIN
 *   trage spre DREAPTA -> scade  MOTOR_LEFT_GAIN */
#define MOTOR_LEFT_GAIN         86
#define MOTOR_RIGHT_GAIN        65

#endif /* CONFIG_H */
