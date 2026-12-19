# HackatonRobotica — Line Follower (FRDM-MCXN947)

Robot line follower bazat pe placa **NXP FRDM-MCXN947**, cu 8 senzori IR (S10–S17) și două motoare DC comandate prin drivere DRV8833.

## Cerințe

- **MCUXpresso IDE** (testat cu v25.6)
- **SDK pentru FRDM-MCXN947** (instalat din IDE: *Download and Install SDKs* → caută `mcxn947`)
- Cablu USB-C pentru portul **J17 (MCU-LINK)**

## Import în MCUXpresso

1. Clonează repo-ul:
   ```bash
   git clone https://github.com/BivolAlexIonut/HackatonRobotica.git
   ```
2. În IDE: **File → Import → General → Existing Projects into Workspace**
3. *Select root directory* → folderul clonat → **Finish**
   (nu bifa *Copy projects into workspace*)

Dacă IDE-ul cere un SDK la deschidere, alege versiunea instalată de FRDM-MCXN947 și lasă bifat *Make SDK persistent*.

## Build și încărcare pe placă

1. Selectează proiectul în *Project Explorer* → **Build** (Quickstart Panel)
2. Conectează placa pe **J17 (MCU-LINK)**
3. **Debug** → alege probe-ul *MCU-LINK CMSIS-DAP* → **OK**
4. **Resume (F8)** ca să pornească programul

Programul rămâne în flash după deconectare; la alimentare pornește singur.

> **Atenție:** la primul test ține roțile ridicate.

## Utilizare

Calibrarea manuală, pe foaie, e cea implicită (`CALIB_MODE 0`):

1. Ține robotul cu senzorii **pe negru** și apasă **SW2 scurt**. LED-ul se aprinde și robotul citește senzorii 1,5 s. Nu-l mișca.
2. LED-ul clipește repede. Mută robotul **pe alb** și apasă **SW2 scurt**. LED-ul se aprinde din nou, pentru încă 1,5 s de citire.
3. LED-ul arată rezultatul:
   - câte o clipire pentru fiecare senzor bun. 8 clipiri înseamnă că toți senzorii sunt OK;
   - 2 s aprins înseamnă că niciun senzor nu face diferența între negru și alb.
4. Pune robotul pe traseu și apasă **SW2 scurt**. LED-ul stă aprins 1 s, apoi robotul pleacă.
5. **SW2** în timpul cursei îl oprește. **SW2 scurt** după oprire îl repornește, fără să recalibreze.
6. **SW2 lung** (ține apăsat 1 s, până se aprinde LED-ul) recalibrează. Dacă ții lung în timp ce LED-ul clipește la pasul 2, calibrarea se anulează.

| Stare | LED roșu |
|---|---|
| Necalibrat, așteaptă | o clipire pe secundă |
| Citește pe negru / pe alb | aprins |
| Așteaptă robotul pe alb | clipește repede |
| Calibrat, gata de start | două clipiri pe secundă |
| Rulează, linia e văzută | stins |
| Rulează, linia e pierdută | aprins |

Un senzor e folosit doar dacă dă niveluri diferite pe negru și pe alb, stabil pe fiecare. Cu cablul conectat (`screen /dev/ttyACM0 115200`) vezi raportul pentru fiecare senzor: nivelul pe negru, nivelul pe alb, OK sau motivul pentru care e exclus.

Pentru linie albă pe fundal negru, pune `LINE_IS_BLACK 0`.

Cu `CALIB_MODE 1` se folosește calibrarea automată, descrisă mai jos.

### Calibrarea automată (`CALIB_MODE 1`)

Senzorii sunt digitali: comparatoarele LM339 de pe shield dau doar 0 sau 1, deci programul nu poate citi nuanța culorii. Pragul dintre alb și negru se reglează din trimmer-ul de pe shield, dacă există. Calibrarea află din rotire:

- **pentru fiecare senzor**, ce nivel înseamnă fundal și ce nivel înseamnă linie. Merge cu linie neagră pe alb, cu linie albă pe negru și cu senzori amestecați;
- **ce senzori nu văd linia**: senzorii blocați pe 0/1 sau cu pragul greșit sunt excluși din calcul;
- **sensul virajului**. Dacă la rotire linia se mișcă invers decât ar trebui (motoare inversate stânga/dreapta sau senzori în ordine inversă), virarea se corectează automat. Cauza tipică a robotului care se învârte în cerc e exact asta.

Calibrarea pornește de la presupunerea că ambele roți merg înainte când primesc „înainte”. Verifică asta o dată cu `TEST_MODE 2`. Dacă o roată are sensul greșit, robotul nu se poate roti pe loc, iar calibrarea nu are cum să-și dea seama.

| LED după calibrare | Ce înseamnă | Ce faci |
|---|---|---|
| 8 clipiri | totul e OK | SW2 scurt pentru start |
| mai puțin de 8 clipiri | unii senzori nu văd linia | reglează trimmer-ul lor, sau mergi așa cu cei rămași |
| 2 s aprins, fără clipiri | nu vedea linia la început | pune robotul pe linie și apasă iar SW2 |
| 2 s aprins, apoi clipiri | linia n-a ajuns pe margine în timpul rotirii | verifică bateria și roțile (`TEST_MODE 2`) |

Cu cablul conectat (`screen /dev/ttyACM0 115200`) apare și un raport complet: fiecare senzor, de câte ori a văzut linia, dacă e exclus și dacă virajul a fost corectat.

## Structura codului

| Fișier | Rol |
|---|---|
| `source/main.c` | inițializare, citire senzori, buton/LED, bucla de control la 500 Hz, modul de test |
| `include/lf_control.h` | algoritmul: poziția liniei, regulator PD, boost, căutare linie |
| `include/lf_calib.h` | calibrarea automată: polaritate pe fiecare senzor, senzori excluși, sensul virajului |
| `include/Config.h` | **toți parametrii de reglaj** |
| `include/lf_uart.h` | portul serial prin MCU-LINK: raport de calibrare, debug, monitorul de test |
| `source/hbridge.c` | comanda motoarelor (PWM CTIMER0 + pini de direcție) |
| `board/` | cod generat de Config Tools (pini, ceasuri, periferice) |

### Algoritm, pe scurt

- Senzorii sunt interpretați după calibrare (polaritatea fiecăruia, cei defecți excluși) și filtrați (majoritate pe ultimele 3 citiri).
- Poziția liniei: media ponderată a grupului de senzori activi cel mai apropiat de poziția anterioară (eroare între -350 și +350).
- Regulator **PD**: `corecție = (KP·eroare + KD·Δeroare_10ms) / 100`.
- Viteza crește lin la start, scade în curbe și crește (*boost*) pe porțiunile drepte.
- Linie pierdută: dacă era pe centru merge drept 150 ms (gol în linie), altfel se rotește spre ultima poziție cunoscută; după 1,5 s se oprește.
- Intersecție (≥ 6 senzori activi): merge drept.

## Mod test (motoare + monitor senzori)

În `include/Config.h`, cu `TEST_MODE 1`, placa nu face cursa. În schimb rulează un program de test:
- un monitor live al senzorilor;
- comanda fiecărei roți separat.

Monitorul vine pe portul serial al MCU-LINK, același cablu USB pe **J17**. Merge și fără debugger: e de ajuns ca placa să fie programată și conectată la PC.

**Pune `TEST_MODE 0` înainte de cursă.**

### Deschide monitorul

```bash
screen /dev/ttyACM0 115200
```

Ieși cu `Ctrl+A`, apoi `K`, apoi `y`. Merge și cu alt terminal serial (picocom, minicom, PuTTY), setat la 115200 8N1. Dacă `/dev/ttyACM0` nu apare, rulează `ls /dev/ttyACM*` după ce conectezi placa. Dacă primești „Permission denied”, contul tău trebuie să fie în grupul `dialout`.

### Ce afișează

| Rând | Semnificație |
|---|---|
| `pin` | nivelul electric al fiecărui senzor (1/0), în ordine stânga → dreapta |
| `linie` | `#` = senzorul vede linia, după polaritatea aleasă |
| `schimb.` | de câte ori s-a schimbat pinul de la ultima afișare. Cu robotul nemișcat trebuie să fie 0, altfel e zgomot |
| `polaritate` | `auto` (majoritatea senzorilor = fundal), activ HIGH sau activ LOW. Tasta `p` le schimbă |
| `pozitie` | eroarea calculată exact ca în cursă (-350 … +350), cu un indicator grafic |
| `MOTOARE` | pasul curent, comanda pe fiecare roată, valorile trimise la M1 (dreapta) și M2 (stânga), ce trebuie să vezi și ce schimbi dacă nu se întâmplă |

LED-ul roșu e aprins când cel puțin un senzor vede linia. Așa poți verifica senzorii și fără terminal.

### Comenzi

| Tastă | Acțiune |
|---|---|
| `0`–`8` | alege pasul: 0 STOP, 1/2 stânga înainte/înapoi, 3/4 dreapta înainte/înapoi, 5/6 ambele înainte/înapoi, 7/8 rotire stânga/dreapta |
| `n` sau **SW2** | pasul următor (merge și fără terminal) |
| `b` | pasul anterior |
| spațiu / `x` | STOP |
| `w` `s` `a` `d` | ambele înainte / ambele înapoi / rotire stânga / rotire dreapta |
| `+` / `-` | viteza de test ±5 |
| `p` | schimbă polaritatea afișată |
| `c` | redesenează ecranul |

Motoarele se opresc singure după `TEST_MOTOR_MS` (implicit 3 s). Viteza de pornire e `TEST_SPEED`.

### Ordinea testului (cu roțile ridicate)

1. Pașii **1** și **3**: trebuie să se învârtă doar roata numită, spre față. Dacă se învârte cealaltă roată, pune `MOTORS_SWAPPED 1`. Dacă merge înapoi, pune `MOTOR_LEFT_INVERT 1` sau `MOTOR_RIGHT_INVERT 1`.
2. Pașii **5**–**8**: verifică că direcțiile au sens.
3. Senzorii: plimbă linia (sau o bandă neagră) pe sub robot, de la stânga la dreapta.
   - `#` trebuie să se miște tot de la stânga la dreapta, iar `pozitie` trebuie să crească de la -350 la +350.
   - Dacă merge invers, pune `SENSORS_REVERSED 1`.
   - Dacă `#` apare pe fundal și nu pe linie, fixează `SENSOR_POLARITY` la valoarea pe care ai găsit-o cu tasta `p`.

## Test automat al roților (`TEST_MODE 2`)

Pornește roțile pe rând, fără terminal și fără debugger.

1. În `include/Config.h` pune `TEST_MODE 2`, apoi fă Build și încarcă programul pe placă.
2. Ridică roțile, apoi conectează bateria.
3. LED-ul roșu clipește lent cât așteaptă. Apasă **SW2** ca să pornească testul.
4. Pașii rulează în buclă. Fiecare durează `AUTOTEST_RUN_MS` (2 s), cu pauză `AUTOTEST_PAUSE_MS` (1 s) între ei:
   1. stânga înainte
   2. stânga înapoi
   3. dreapta înainte
   4. dreapta înapoi
   5. ambele înainte
   6. ambele înapoi
   7. rotire spre stânga
   8. rotire spre dreapta
5. LED-ul e aprins cât timp roțile se învârt. **SW2** din nou oprește testul.

Viteza e `TEST_SPEED`. Dacă portul serial e deschis (`screen /dev/ttyACM0 115200`), la fiecare pas apare ce trebuie să vezi și ce flag schimbi dacă nu se întâmplă așa.

### Test minim (`TEST_MODE 3`)

Imediat după pornire, ambele motoare primesc 100% înainte, direct în registre. Nu folosește butonul și nici flag-urile din `Config.h`. Dacă nici așa nu se învârt roțile, problema e la alimentare sau la cablaj. Rulează-l doar cu roțile ridicate.

**Pune `TEST_MODE 0` înainte de cursă.**

## Reglaj (`include/Config.h`)

### Prima rulare — verificări

| Problemă | Soluție |
|---|---|
| Robotul virează în sens opus liniei | `MOTORS_SWAPPED 1` |
| O roată merge înapoi când ar trebui înainte | `MOTOR_LEFT_INVERT 1` / `MOTOR_RIGHT_INVERT 1` |
| S10 este în dreapta robotului | `SENSORS_REVERSED 1` |
| Polaritatea senzorilor e detectată greșit | `SENSOR_POLARITY 1` (1 pe linie) sau `2` (0 pe linie). Implicit (`0`) e învățată la calibrare, pentru fiecare senzor |
| Vrei pornire fără buton | `START_WITH_BUTTON 0` |

Cele de mai sus se verifică cel mai ușor din [modul de test](#mod-test-motoare--monitor-senzori).

Cu `CALIB_AUTO_STEER 1` (implicit), virajul invers e corectat automat la calibrare, deci `MOTORS_SWAPPED` și `SENSORS_REVERSED` contează doar dacă îl dezactivezi.

Pentru a vedea senzorii și vitezele în timpul cursei, pune `DEBUG_LF 1`. Datele apar pe portul serial (`screen /dev/ttyACM0 115200`) și merg și fără debugger. Pune înapoi **0** pentru concurs.

### Parametri principali

| Parametru | Implicit | Efect |
|---|---|---|
| `BASE_SPEED` | 45 | viteza normală |
| `BOOST_SPEED` | 60 | viteza pe drept (= `BASE_SPEED` dezactivează boost-ul) |
| `KP` | 20 | cât de tare corectează eroarea |
| `KD` | 90 | amortizare, reduce oscilațiile |
| `CURVE_SLOWDOWN` | 20 | cât încetinește în curbe |
| `MAX_REVERSE` | 50 | cât poate merge o roată înapoi în viraje strânse |
| `MOTOR_DEADBAND` | 15 | compensare pentru viteze mici la care motorul nu pornește |

### Cum reglezi

1. Începe cu viteza implicită și verifică că urmărește linia.
2. **Zig-zag / oscilații** → scade `KP` sau crește `KD`.
3. **Iese din viraje** → crește `KP` sau `CURVE_SLOWDOWN`.
4. Crește treptat `BASE_SPEED` și `BOOST_SPEED` (pași de 5–10) și repetă.

Modifică un singur parametru odată și notează ce s-a schimbat.

## Hardware

| Semnal | Pin |
|---|---|
| S10, S11, S12, S13 | P3_21, P3_19, P3_17, P3_18 |
| S14, S15, S16, S17 | P1_21, P3_20, P4_13, P3_16 |
| PWM motor 1 (dreapta) / motor 2 (stânga) | P0_25 (CT0_MAT1) / P0_26 (CT0_MAT2) |
| Direcție motor 1 / motor 2 | P0_24 / P0_27 |
| Buton start/stop | SW2 (P0_23) |
| LED stare | LED roșu (P0_10) |

## Lucru în echipă

- `git pull` înainte să începi lucrul.
- Commit-uri mici, cu mesaje clare.
- Fișierele de build (`Debug/`, `*.launch`) nu se urcă — fiecare le generează local.
- Stabiliți cine modifică `Config.h` ca să evitați conflictele.
