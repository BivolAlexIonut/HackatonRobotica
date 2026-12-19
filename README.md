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

| Stare | LED roșu |
|---|---|
| Așteaptă start | clipește lent |
| Calibrare (2 s) — robotul trebuie să stea pe linie | aprins |
| Rulează, linia e văzută | stins |
| Rulează, linia e pierdută | aprins |

- **SW2** → start (după 2 s de calibrare)
- **SW2** în timpul cursei → stop

## Structura codului

| Fișier | Rol |
|---|---|
| `source/main.c` | inițializare, citire senzori, buton/LED, bucla de control la 500 Hz |
| `include/lf_control.h` | algoritmul: poziția liniei, regulator PD, boost, căutare linie |
| `include/Config.h` | **toți parametrii de reglaj** |
| `source/hbridge.c` | comanda motoarelor (PWM CTIMER0 + pini de direcție) |
| `board/` | cod generat de Config Tools (pini, ceasuri, periferice) |

### Algoritm, pe scurt

- Senzorii sunt filtrați (majoritate pe ultimele 3 citiri).
- Poziția liniei: media ponderată a grupului de senzori activi cel mai apropiat de poziția anterioară (eroare între -350 și +350).
- Regulator **PD**: `corecție = (KP·eroare + KD·Δeroare_10ms) / 100`.
- Viteza crește lin la start, scade în curbe și crește (*boost*) pe porțiunile drepte.
- Linie pierdută: dacă era pe centru merge drept 150 ms (gol în linie), altfel se rotește spre ultima poziție cunoscută; după 1,5 s se oprește.
- Intersecție (≥ 6 senzori activi): merge drept.

## Reglaj (`include/Config.h`)

### Prima rulare — verificări

| Problemă | Soluție |
|---|---|
| Robotul virează în sens opus liniei | `MOTORS_SWAPPED 1` |
| O roată merge înapoi când ar trebui înainte | `MOTOR_LEFT_INVERT 1` / `MOTOR_RIGHT_INVERT 1` |
| S10 este în dreapta robotului | `SENSORS_REVERSED 1` |
| Polaritatea senzorilor e detectată greșit | `SENSOR_POLARITY 1` (1 pe linie) sau `2` (0 pe linie) |
| Vrei pornire fără buton | `START_WITH_BUTTON 0` |

Pentru a vedea senzorii și vitezele în consolă: `DEBUG_LF 1` (doar cu debugger conectat; pune înapoi **0** pentru cursă).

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
