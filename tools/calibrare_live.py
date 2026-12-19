#!/usr/bin/env python3
"""Ghid live de calibrare: citește portul serial al MCU-LINK și arată, în timp real,
ce ai de făcut (pune pe negru, mută pe alb, start) și ce măsoară fiecare senzor.
După fiecare cursă (și la conectare) cere placii înregistrarea cursei (cutia neagră,
BLACKBOX 1) și o salvează în bb_<ora>.txt, lângă fișierul de log.

Firmware-ul trebuie să aibă SERIAL_LIVE 1 (Config.h).

Folosire:  python3 tools/calibrare_live.py [fisier_log]
Ieșire:    Ctrl+C
"""
import glob
import os
import sys
import time
from collections import deque

try:
    import serial
except ImportError:
    sys.exit("Lipseste pyserial: pip install pyserial")

BAUD = 115200
LOG_PATH = sys.argv[1] if len(sys.argv) > 1 else None

INSTR = {
    None: ("Conecteaza placa pe J17 si porneste programul (Build + Debug + Resume).", "33"),
    "ASTEPT": ("PASUL 1: pune robotul cu senzorii pe NEGRU, apoi apasa SW2.", "33"),
    "NEGRU": ("Tine robotul NEMISCAT pe NEGRU... citesc.", "36"),
    "MUTA_PE_ALB": ("PASUL 2: MUTA robotul pe ALB, apoi apasa SW2.", "33"),
    "ALB": ("Tine robotul NEMISCAT pe ALB... citesc.", "36"),
    "GATA_DE_START": ("PASUL 3: pune robotul pe LINIE si apasa SW2 = START.  (SW2 lung = calibreaza din nou)", "32"),
    "ROTIRE": ("Calibrare automata: robotul se roteste pe linie, nu-l atinge.", "36"),
    "CURSA": ("Ruleaza (cursa). SW2 = stop.", "32"),
}


def find_port():
    ports = sorted(glob.glob("/dev/ttyACM*"))
    return ports[0] if ports else None


class State:
    def __init__(self):
        self.port = None
        self.phase = None
        self.pins = None
        self.line = None
        self.calibrated = False
        self.last_live = 0.0
        self.history = deque()          # (timp, pins) ultimele 2 s, pentru stabilitate
        self.report = []                # ultimul raport de calibrare
        self.in_report = False
        self.messages = deque(maxlen=4)
        self.phase_stats = {}           # faza -> [număr citiri, număr de 1 pe fiecare pin]
        self.want_dump = False          # cere placii înregistrarea cursei
        self.dumped_on_connect = False
        self.bb = None                  # înregistrarea în curs de primire
        self.bb_info = None

    def feed(self, text):
        now = time.time()
        if text.startswith("BB START"):
            self.bb = [text]
            return
        if self.bb is not None:
            if text == "BB END":
                n = len(self.bb) - 1
                folder = os.path.dirname(LOG_PATH) if LOG_PATH else "."
                path = os.path.join(folder, time.strftime("bb_%H%M%S.txt"))
                with open(path, "w") as f:
                    f.write("\n".join(self.bb) + "\n")
                self.bb_info = "Inregistrarea cursei: %d citiri salvate in %s" % (n, path)
                self.bb = None
            elif text.startswith("B "):
                self.bb.append(text)
            return
        if text.startswith("Stop"):
            self.want_dump = True
        if text.startswith("LIVE ") and not self.dumped_on_connect:
            self.dumped_on_connect = True
            self.want_dump = True
        if text.startswith("LIVE "):
            parts = text.split()
            fields = dict(p.split("=", 1) for p in parts if "=" in p)
            phase = parts[2] if len(parts) > 2 else None
            if phase == "NEGRU" and self.phase != "NEGRU":
                for key in ("NEGRU", "ALB"):      # calibrare nouă
                    self.phase_stats.pop(key, None)
            self.phase = phase
            self.pins = fields.get("pin")
            self.line = fields.get("linie")
            self.calibrated = parts[-1] == "calibrat"
            self.last_live = now
            if self.pins and len(self.pins) == 8:
                self.history.append((now, self.pins))
                st = self.phase_stats.setdefault(self.phase, [0, [0] * 8])
                st[0] += 1
                for i, c in enumerate(self.pins):
                    st[1][i] += c == "1"
            while self.history and now - self.history[0][0] > 2.0:
                self.history.popleft()
            return
        if text.startswith("CALIBRARE"):
            self.report = [text]
            self.in_report = True
            return
        if self.in_report:
            if text.startswith("  "):
                self.report.append(text)
                return
            self.in_report = False
        if text == "Start":
            self.phase = "CURSA"
        self.messages.append(text)

    def current_phase(self):
        if self.port is None:
            return None
        if self.phase == "CURSA":
            return "CURSA"
        if time.time() - self.last_live > 1.5:
            return "CURSA" if self.calibrated else None
        return self.phase


def stability(history):
    """Câte schimbări a avut fiecare pin în ultimele 2 s."""
    changes = [0] * 8
    prev = None
    for _, pins in history:
        if prev is not None:
            for i in range(8):
                changes[i] += pins[i] != prev[i]
        prev = pins
    return changes


def draw(st):
    out = ["\x1b[H\x1b[2J"]
    out.append("\x1b[1m=== CALIBRARE LIVE - HackatonRobotica ===\x1b[0m   port: %s\n\n" % (st.port or "-"))
    phase = st.current_phase()
    text, color = INSTR.get(phase, ("Faza: %s" % phase, "37"))
    out.append("\x1b[1;%sm>>> %s <<<\x1b[0m\n\n" % (color, text))

    names = ["S1%d" % i for i in range(8)]
    out.append("          " + " ".join("%4s" % n for n in names) + "\n")
    if st.pins:
        out.append("  pin     " + " ".join("%4s" % c for c in st.pins) + "\n")
    if st.line:
        out.append("  linie   " + " ".join("%4s" % c for c in st.line) + "   (# = linie, . = fundal, x = exclus)\n")
        out.append("  " + ("calibrat" if st.calibrated else "necalibrat: 'linie' e doar o presupunere") + "\n")
    ch = stability(st.history)
    if st.history:
        marks = ["%4d" % c for c in ch]
        out.append("  schimb. " + " ".join(marks) + "   (ultimele 2 s; nemiscat = 0)\n")
        noisy = [names[i] for i in range(8) if ch[i] > 2]
        if noisy and phase in ("NEGRU", "ALB"):
            out.append("\x1b[1;31m  ATENTIE: %s se schimba singur (zgomot sau prag la limita)\x1b[0m\n" % ", ".join(noisy))

    neg = st.phase_stats.get("NEGRU")
    alb = st.phase_stats.get("ALB")
    if neg or alb:
        out.append("\n  medie pe faza (cat % din timp pinul a fost 1):\n")
        for label, s in (("NEGRU", neg), ("ALB", alb)):
            if s and s[0]:
                out.append("  %-7s " % label + " ".join("%3d%%" % round(100 * k / s[0]) for k in s[1]) + "\n")

    if st.report:
        out.append("\n\x1b[1mUltimul raport de calibrare:\x1b[0m\n")
        for line in st.report:
            if "EXCLUS" in line or "ESUATA" in line:
                out.append("\x1b[31m" + line + "\x1b[0m\n")
            elif line.rstrip().endswith("OK"):
                out.append("\x1b[32m" + line + "\x1b[0m\n")
            else:
                out.append(line + "\n")
    if st.bb is not None:
        out.append("\n\x1b[1;36mDescarc inregistrarea cursei... %d citiri\x1b[0m\n" % (len(st.bb) - 1))
    elif st.bb_info:
        out.append("\n\x1b[36m%s\x1b[0m\n" % st.bb_info)
    if st.messages:
        out.append("\nMesaje de la placa:\n")
        for m in st.messages:
            out.append("  " + m + "\n")
    out.append("\nCtrl+C = iesire\n")
    sys.stdout.write("".join(out))
    sys.stdout.flush()


def main():
    st = State()
    logf = open(LOG_PATH, "a", buffering=1) if LOG_PATH else None

    def log(text):
        if logf:
            logf.write(time.strftime("%H:%M:%S ") + text + "\n")

    log("# ghid pornit")
    last_draw = 0.0
    while True:
        port = find_port()
        if port is None:
            st.port = None
            if time.time() - last_draw > 0.3:
                draw(st)
                last_draw = time.time()
            time.sleep(0.3)
            continue
        try:
            with serial.Serial(port, BAUD, timeout=0.1) as s:
                st.port = port
                st.dumped_on_connect = False
                log("# conectat la " + port)
                buf = b""
                while True:
                    chunk = s.read(512)
                    if chunk:
                        buf += chunk
                        while b"\n" in buf:
                            raw, buf = buf.split(b"\n", 1)
                            text = raw.decode("utf-8", "replace").rstrip("\r")
                            if text:
                                log(text)
                                st.feed(text)
                    if st.want_dump and st.bb is None:
                        st.want_dump = False
                        s.write(b"d")
                    if time.time() - last_draw > 0.1:
                        draw(st)
                        last_draw = time.time()
        except (serial.SerialException, OSError) as e:
            log("# deconectat: %s" % e.__class__.__name__)
            st.port = None
            time.sleep(0.5)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nIesire.")
