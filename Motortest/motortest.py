"""Motortest mit Oberflaeche: die vier Fahrmotoren in Tempo und Richtung steuern.

  python3 motortest.py [PORT]

Auf dem Teller muss Motortest.ino laufen (Befehle wie die Schrittmotor-
Steuerung: v f b r a s g ?, dazu "M v1 v2 v3 v4" fuer dieses Programm).

Links: Draufsicht auf den Teller. Die Raeder drehen sich so schnell und in die
Richtung, die der Teller gerade wirklich ausgibt (gruen = vorwaerts, orange =
rueckwaerts). Rad anklicken waehlt den Motor rechts aus.
Rechts: ein Balken pro Motor. Klicken/Ziehen setzt das Tempo (rechts von der
Mitte = vorwaerts), Doppelklick = 0, Mausrad = fein. Der gelbe Bereich ist die
Anfahrschwelle aus Teller.ino - darin brummt der Motor am Boden nur.
Darunter Fahrmuster als Knoepfe; gehalten auch per Tastatur:
  W/S oder Pfeil hoch/runter   vorwaerts/rueckwaerts
  A/D oder Pfeil links/rechts  seitwaerts
  Q/E                          drehen
  Leertaste/Esc                STOPP
Rechts unten "Enable D27": Knopf polt um, bei welchem Pegel der Treiber
freigegeben ist (HIGH oder LOW); darunter der Pegel, der gerade am Pin liegt.
"Diagnose" laesst den Schrittmotor 10 s langsam ticken und meldet die Pin-Pegel.
Fenster schliessen oder Kabel ziehen stoppt den Teller nach 0,5 s von selbst.
"""
import sys, time
import tkinter as tk
from tkinter import ttk
import serial
import serial.tools.list_ports

NAMEN = ["M1 vorne links", "M2 vorne rechts", "M3 hinten links", "M4 hinten rechts"]
# Anfahrschwellen am Boden aus Teller.ino (motorMinPWM / motorMinPWMRev)
SCHWELLE_VOR = [214, 219, 212, 214]
SCHWELLE_RUECK = [205, 228, 203, 223]
# Fahrmuster: + = Rad rollt vorwaerts, Reihenfolge M1..M4. Drehen und
# seitwaerts wie drive() in Teller.ino (omega bzw. vy positiv).
MUSTER = {
    "vor":         (1, 1, 1, 1),
    "zurueck":     (-1, -1, -1, -1),
    "rechts":      (1, -1, -1, 1),
    "links":       (-1, 1, 1, -1),
    "dreh_rechts": (1, -1, 1, -1),
    "dreh_links":  (-1, 1, -1, 1),
}
TASTEN = {"w": "vor", "Up": "vor", "s": "zurueck", "Down": "zurueck",
          "d": "rechts", "Right": "rechts", "a": "links", "Left": "links",
          "e": "dreh_rechts", "q": "dreh_links"}
SENDE_INTERVALL = 100  # ms, muss deutlich unter dem Watchdog (500 ms) liegen
BILD_INTERVALL = 40    # ms, Animation

HG = "#1e2329"
FELD = "#272e36"
TEXT = "#e8eaed"
GRAU = "#8a939c"
VOR = "#43a047"
RUECK = "#fb8c00"
TOT = "#5c4d1a"
AUSWAHL = "#42a5f5"
ROT = "#c62828"


def farbe(v):
    return GRAU if v == 0 else (VOR if v > 0 else RUECK)


def richtung(v, skala=0):
    """Text fuer einen Wert; mit skala (Schrittmotor) in Schritten/s."""
    wert = "%d/s" % (abs(v) * skala) if skala else "%d" % abs(v)
    return "steht" if v == 0 else ("vorw. " if v > 0 else "rueckw. ") + wert


class Balken:
    """Waagrechter Regler -255..255 mit Totbereich und Ist-Marke."""
    W, H, RAND = 500, 62, 16

    def __init__(self, master, app, i):
        self.app, self.i = app, i
        self.c = tk.Canvas(master, width=self.W, height=self.H, bg=FELD,
                           highlightthickness=2, highlightbackground=FELD, cursor="hand2")
        self.c.bind("<Button-1>", self.maus)
        self.c.bind("<B1-Motion>", self.maus)
        self.c.bind("<Double-Button-1>", lambda _: app.setze(i, 0))
        self.c.bind("<Button-4>", lambda _: app.setze(i, app.soll[i] + 5))
        self.c.bind("<Button-5>", lambda _: app.setze(i, app.soll[i] - 5))
        self.c.bind("<MouseWheel>", lambda e: app.setze(i, app.soll[i] + (5 if e.delta > 0 else -5)))

    def x(self, v):
        return self.RAND + (v + 255) / 510 * (self.W - 2 * self.RAND)

    def maus(self, e):
        v = round((e.x - self.RAND) / (self.W - 2 * self.RAND) * 510 - 255)
        self.app.muster = None
        self.app.setze(self.i, 0 if abs(v) < 10 else v)

    def zeichnen(self, soll, ist, gewaehlt):
        c, i = self.c, self.i
        c.delete("all")
        c.config(highlightbackground=AUSWAHL if gewaehlt else FELD)
        skala = self.app.skala if self.app.schritt == i else 0
        c.create_text(8, 11, text=NAMEN[i] + ("  (Schrittmotor)" if skala else ""),
                      anchor="w", fill=TEXT, font=("", 10, "bold"))
        c.create_text(self.W - 8, 11, text="soll %s   ist %s" % (richtung(soll, skala), richtung(ist, skala)),
                      anchor="e", fill=TEXT, font=("", 10))
        y0, y1 = 26, 50
        c.create_rectangle(self.x(-255), y0, self.x(255), y1, fill="#14181c", outline="")
        if not skala:  # Schrittmotoren haben keine Anfahrschwelle
            c.create_rectangle(self.x(-SCHWELLE_RUECK[i]), y0, self.x(SCHWELLE_VOR[i]), y1, fill=TOT, outline="")
            c.create_text(self.x(0), y1 + 7, text="brummt nur", fill="#b39b45", font=("", 7))
        m = self.app.max_tempo.get()
        if m < 255:  # gesperrter Bereich jenseits des Max. Tempos
            for a, b in ((-255, -m), (m, 255)):
                c.create_rectangle(self.x(a), y0, self.x(b), y1, fill="#3a1d1d", outline="")
            for v in (-m, m):
                c.create_line(self.x(v), y0 - 3, self.x(v), y1 + 3, fill=ROT, width=2)
        for v in (-255, -128, 128, 255):
            c.create_line(self.x(v), y1, self.x(v), y1 + 4, fill=GRAU)
        c.create_text(self.x(-255), y1 + 7, text="rueckw.", anchor="w", fill=RUECK, font=("", 7))
        c.create_text(self.x(255), y1 + 7, text="vorw.", anchor="e", fill=VOR, font=("", 7))
        if soll:
            c.create_rectangle(self.x(0), y0 + 4, self.x(soll), y1 - 4, fill=farbe(soll), outline="")
        c.create_line(self.x(0), y0 - 2, self.x(0), y1 + 2, fill=TEXT, width=2)
        xi = self.x(ist)
        c.create_polygon(xi - 6, y0 - 6, xi + 6, y0 - 6, xi, y0 + 2, fill="white")


class MotorTest:
    def __init__(self, root, port):
        self.root = root
        self.ser = None
        self.puffer = b""
        self.soll = [0, 0, 0, 0]
        self.ist = [0, 0, 0, 0]
        self.akku = None
        self.gewaehlt = None
        self.muster = None
        self.taste_los = None
        self.letzte_antwort = 0
        self.falscher_sketch = False
        self.accel_senden = True
        self.frei_pegel = None   # 1 = HIGH gibt frei, 0 = LOW gibt frei (vom Teller gemeldet)
        self.pegel_d27 = None
        self.schritt = None      # Index des Schrittmotors (vom Teller gemeldet)
        self.skala = 0           # Schritte/s je Tempo-Stufe
        self.profil = [0.0] * 4  # Verschiebung der Profilstreifen

        root.title("Teller Motortest")
        root.configure(bg=HG)
        stil = ttk.Style()
        stil.theme_use("clam")
        stil.configure(".", background=HG, foreground=TEXT, fieldbackground=FELD)
        stil.configure("TButton", background=FELD, padding=6)
        stil.map("TButton", background=[("active", "#37414b")])
        stil.configure("TLabelframe", background=HG)
        stil.configure("TLabelframe.Label", background=HG, foreground=GRAU)

        # --- Verbindung ---
        oben = ttk.Frame(root, padding=(10, 8))
        oben.pack(fill="x")
        ttk.Label(oben, text="Port").pack(side="left")
        self.port = tk.StringVar(value=port or "")
        self.portwahl = ttk.Combobox(oben, textvariable=self.port, width=14, postcommand=self.ports_suchen)
        self.portwahl.pack(side="left", padx=4)
        ttk.Button(oben, text="Verbinden", command=self.verbinden).pack(side="left")
        self.punkt = tk.Canvas(oben, width=14, height=14, bg=HG, highlightthickness=0)
        self.punkt.pack(side="left", padx=(12, 4))
        self.status = ttk.Label(oben, text="nicht verbunden")
        self.status.pack(side="left")

        haupt = ttk.Frame(root, padding=(10, 0))
        haupt.pack(fill="both", expand=True)

        # --- Draufsicht ---
        self.bild = tk.Canvas(haupt, width=360, height=500, bg=HG, highlightthickness=0)
        self.bild.grid(row=0, column=0, rowspan=2, sticky="n", padx=(0, 10))
        self.bild.bind("<Button-1>", self.rad_klick)

        # --- Balken ---
        rechts = ttk.Frame(haupt)
        rechts.grid(row=0, column=1, sticky="n")
        self.balken = []
        for i in range(4):
            b = Balken(rechts, self, i)
            b.c.pack(pady=3)
            self.balken.append(b)

        # --- Fahrmuster und Einstellungen ---
        unten = ttk.Frame(haupt)
        unten.grid(row=1, column=1, sticky="nw", pady=(8, 0))
        knoepfe = ttk.LabelFrame(unten, text=" Fahrmuster ", padding=6)
        knoepfe.grid(row=0, column=0, sticky="n")
        for text, name, r, s in [("↺ drehen", "dreh_links", 0, 0), ("▲ vor", "vor", 0, 1),
                                 ("drehen ↻", "dreh_rechts", 0, 2), ("◀ seitw.", "links", 1, 0),
                                 ("seitw. ▶", "rechts", 1, 2), ("▼ zurueck", "zurueck", 2, 1)]:
            ttk.Button(knoepfe, text=text, width=10,
                       command=lambda n=name: self.muster_setzen(n)).grid(row=r, column=s, padx=2, pady=2)
        tk.Button(knoepfe, text="■", bg=ROT, fg="white", activebackground="#e53935", relief="flat",
                  font=("", 12, "bold"), command=self.stopp).grid(row=1, column=1, sticky="nsew", padx=2, pady=2)

        regler = ttk.LabelFrame(unten, text=" Einstellungen ", padding=6)
        regler.grid(row=0, column=1, sticky="n", padx=(10, 0))
        ttk.Label(regler, text="Tempo fuer Fahrmuster").grid(row=0, column=0, sticky="w")
        self.tempo = tk.IntVar(value=230)
        tk.Scale(regler, from_=0, to=255, orient="horizontal", length=190, variable=self.tempo,
                 bg=HG, fg=TEXT, troughcolor=FELD, highlightthickness=0,
                 command=lambda _: self.muster and self.muster_setzen(self.muster)).grid(row=1, column=0)
        ttk.Label(regler, text="Beschleunigung (PWM/s, 0 = sofort)").grid(row=2, column=0, sticky="w")
        self.accel = tk.IntVar(value=400)
        tk.Scale(regler, from_=0, to=1000, resolution=50, orient="horizontal", length=190,
                 variable=self.accel, bg=HG, fg=TEXT, troughcolor=FELD, highlightthickness=0,
                 command=lambda _: setattr(self, "accel_senden", True)).grid(row=3, column=0)
        self.max_text = ttk.Label(regler)
        self.max_text.grid(row=4, column=0, sticky="w")
        self.max_tempo = tk.IntVar(value=255)
        tk.Scale(regler, from_=0, to=255, orient="horizontal", length=190, variable=self.max_tempo,
                 bg=HG, fg=TEXT, troughcolor=FELD, highlightthickness=0,
                 command=lambda _: self.begrenzen()).grid(row=5, column=0)
        self.max_anzeigen()

        enable = ttk.LabelFrame(unten, text=" Enable D27 ", padding=6)
        enable.grid(row=0, column=2, sticky="n", padx=(10, 0))
        ttk.Label(enable, text="Motor frei bei").grid(row=0, column=0, sticky="w")
        self.pol_knopf = tk.Button(enable, text="?", width=12, relief="flat", bg=FELD, fg=TEXT,
                                   activebackground="#37414b", font=("", 12, "bold"),
                                   command=self.enable_umpolen)
        self.pol_knopf.grid(row=1, column=0, pady=(2, 8))
        ttk.Label(enable, text="D27 gerade").grid(row=2, column=0, sticky="w")
        self.pegel_anzeige = tk.Label(enable, text="-", width=16, bg=FELD, fg=TEXT, font=("", 10, "bold"))
        self.pegel_anzeige.grid(row=3, column=0, pady=2)
        ttk.Button(enable, text="Diagnose (10 s)", command=self.diagnose).grid(row=4, column=0, pady=(8, 0))

        # --- STOPP und Meldungen ---
        tk.Button(root, text="STOPP   (Leertaste)", bg=ROT, fg="white", activebackground="#e53935",
                  relief="flat", font=("", 16, "bold"), command=self.stopp).pack(fill="x", padx=10, pady=8)
        self.log = tk.Text(root, height=7, bg=FELD, fg=GRAU, relief="flat", font=("monospace", 9))
        self.log.pack(fill="x", padx=10, pady=(0, 10))

        root.bind("<space>", lambda _: self.stopp())
        root.bind("<Escape>", lambda _: self.stopp())
        root.bind("<KeyPress>", self.taste_runter)
        root.bind("<KeyRelease>", self.taste_hoch)
        root.protocol("WM_DELETE_WINDOW", self.beenden)

        self.ports_suchen()
        if not self.port.get() and self.portwahl["values"]:
            self.port.set(self.portwahl["values"][0])
        if self.port.get():
            self.verbinden()
        root.after(SENDE_INTERVALL, self.takt)
        root.after(BILD_INTERVALL, self.animieren)

    # ---------- Bedienung ----------
    def setze(self, i, v):
        m = self.max_tempo.get()
        self.soll[i] = max(-m, min(m, int(v)))
        self.gewaehlt = i

    def muster_setzen(self, name):
        self.muster = name
        for i, s in enumerate(MUSTER[name]):
            self.soll[i] = s * min(self.tempo.get(), self.max_tempo.get())

    def begrenzen(self):
        """Max. Tempo geaendert: laufende Sollwerte sofort mitkappen."""
        m = self.max_tempo.get()
        self.soll = [max(-m, min(m, v)) for v in self.soll]
        self.max_anzeigen()

    def max_anzeigen(self):
        m = self.max_tempo.get()
        extra = "  = %d Schritte/s" % (m * self.skala) if self.skala else ""
        self.max_text.config(text="Max. Tempo (alle Motoren)%s" % extra)

    def diagnose(self):
        """Schrittmotor-Test der Firmware; Ausgabe erscheint unten im Meldungsfeld."""
        if self.ser:
            self.stopp()
            self.meldung("Diagnose laeuft 10 s - Motor sollte 2x pro Sekunde ticken")
            self.senden("d")

    def enable_umpolen(self):
        if self.ser and self.frei_pegel is not None:
            self.senden("e %d" % (0 if self.frei_pegel else 1))

    def enable_zeichnen(self):
        if self.frei_pegel is None:
            self.pol_knopf.config(text="?")
            self.pegel_anzeige.config(text="-", bg=FELD)
            return
        self.pol_knopf.config(text="%s  ⇄" % ("HIGH" if self.frei_pegel else "LOW"))
        frei = self.pegel_d27 == self.frei_pegel
        self.pegel_anzeige.config(text="%s = %s" % ("HIGH" if self.pegel_d27 else "LOW",
                                                     "frei" if frei else "gesperrt"),
                                  bg=VOR if frei else ROT)

    def stopp(self):
        self.muster = None
        self.soll = [0, 0, 0, 0]
        if self.ser:
            self.senden("s")

    def taste_runter(self, e):
        name = TASTEN.get(e.keysym)
        if not name or isinstance(e.widget, (tk.Entry, ttk.Combobox, tk.Text)):
            return
        if self.taste_los:  # Tastenwiederholung: Loslassen war nur gespielt
            self.root.after_cancel(self.taste_los)
            self.taste_los = None
        if self.muster != name:
            self.muster_setzen(name)

    def taste_hoch(self, e):
        if TASTEN.get(e.keysym) == self.muster:
            self.taste_los = self.root.after(80, self.taste_vorbei)

    def taste_vorbei(self):
        self.taste_los = None
        self.muster = None
        self.soll = [0, 0, 0, 0]

    def rad_klick(self, e):
        for i, (x0, y0, x1, y1) in enumerate(self.rad_rechtecke()):
            if x0 - 10 <= e.x <= x1 + 10 and y0 <= e.y <= y1:
                self.gewaehlt = i

    # ---------- Verbindung ----------
    def ports_suchen(self):
        self.portwahl["values"] = [p.device for p in serial.tools.list_ports.comports()]

    def verbinden(self):
        self.trennen()
        self.falscher_sketch = False
        try:
            s = serial.Serial()
            s.port, s.baudrate, s.timeout = self.port.get(), 115200, 0
            s.dtr = s.rts = False  # sonst haelt der ESP32 im Reset
            s.open()
            self.ser = s
            self.accel_senden = True
            self.letzte_antwort = time.time()
            self.status.config(text="verbunden mit " + s.port + ", warte auf Antwort ...")
        except serial.SerialException as e:
            self.status.config(text="Fehler: %s" % e)

    def trennen(self):
        if self.ser:
            try:
                self.senden("s")
                self.ser.close()
            except (serial.SerialException, OSError):
                pass
        self.ser = None

    def senden(self, zeile):
        self.ser.write((zeile + "\n").encode())

    def takt(self):
        if self.ser:
            try:
                if not self.falscher_sketch:
                    if self.accel_senden:
                        self.senden("a %d" % self.accel.get())
                        self.accel_senden = False
                    self.senden("M %d %d %d %d" % tuple(self.soll))
                self.puffer += self.ser.read(8192)
                *zeilen, self.puffer = self.puffer.split(b"\n")
                for z in zeilen:
                    self.zeile(z.decode("utf-8", "replace").strip())
            except (serial.SerialException, OSError) as e:
                self.status.config(text="Verbindung verloren: %s" % e)
                self.ser = None
        self.status_punkt()
        self.root.after(SENDE_INTERVALL, self.takt)

    def zeile(self, z):
        if z.startswith("@"):
            teile = z[1:].split()
            if len(teile) >= 13:
                self.schritt = int(teile[11]) - 1 if int(teile[11]) else None
                if int(teile[12]) != self.skala:
                    self.skala = int(teile[12])
                    self.max_anzeigen()
            if len(teile) >= 11:
                self.frei_pegel, self.pegel_d27 = int(teile[9]), int(teile[10])
            if len(teile) >= 9:
                self.ist = [int(t) for t in teile[:4]]
                self.akku = int(teile[8]) / 1000
                self.letzte_antwort = time.time()
            return
        if not z:
            return
        if "Schrittmotor-Steuerung" in z or "Unbekannter Befehl: M" in z:  # der alte Sketch
            if not self.falscher_sketch:
                self.falscher_sketch = True
                self.senden("s")  # andere Firmware: wenigstens anhalten
                self.meldung("Auf dem Board laeuft nicht Motortest.ino - bitte zuerst flashen!")
            return
        if "Motortest" in z:
            self.falscher_sketch = False
        if not self.falscher_sketch:
            self.meldung(z)

    def meldung(self, text):
        self.log.insert("end", time.strftime("%H:%M:%S ") + text + "\n")
        self.log.see("end")

    def status_punkt(self):
        if not self.ser:
            f, t = ROT, None
        elif self.falscher_sketch:
            f, t = ROT, "falscher Sketch auf dem Board (Motortest.ino flashen)"
        elif time.time() - self.letzte_antwort > 1:
            f, t = RUECK, "keine Antwort vom Teller"
        else:
            f, t = VOR, "verbunden mit " + self.ser.port
        self.punkt.delete("all")
        self.punkt.create_oval(2, 2, 12, 12, fill=f, outline="")
        if t:
            self.status.config(text=t)

    # ---------- Draufsicht ----------
    def rad_rechtecke(self):
        l, r, o, u = (22, 66), (294, 338), (80, 190), (320, 430)
        return [(l[0], o[0], l[1], o[1]), (r[0], o[0], r[1], o[1]),
                (l[0], u[0], l[1], u[1]), (r[0], u[0], r[1], u[1])]

    def bewegung(self):
        w = [v / 255 for v in self.ist]
        vx = sum(w) / 4
        om = (w[0] - w[1] + w[2] - w[3]) / 4
        vy = (w[0] - w[1] - w[2] + w[3]) / 4
        groesst = max((abs(vx), "vorwaerts" if vx > 0 else "rueckwaerts"),
                      (abs(om), "dreht rechts" if om > 0 else "dreht links"),
                      (abs(vy), "seitwaerts rechts" if vy > 0 else "seitwaerts links"))
        if groesst[0] < 0.05:
            return "steht"
        rest = abs(vx) + abs(om) + abs(vy) - groesst[0]
        return groesst[1] + (" (gemischt)" if rest > 0.3 * groesst[0] else "")

    def animieren(self):
        c = self.bild
        c.delete("all")
        c.create_polygon(180, 6, 172, 18, 188, 18, fill=GRAU)
        c.create_text(180, 32, text="VORNE", fill=GRAU, font=("", 10, "bold"))
        c.create_rectangle(70, 50, 290, 460, fill="#2f3842", outline="#46515c", width=2)
        for i, (x0, y0, x1, y1) in enumerate(self.rad_rechtecke()):
            ist, soll = self.ist[i], self.soll[i]
            links = i in (0, 2)
            # Rad mit laufendem Profil
            self.profil[i] = (self.profil[i] - ist / 255 * 7) % 14
            rand = AUSWAHL if self.gewaehlt == i else "#11151a"
            c.create_rectangle(x0, y0, x1, y1, fill="#15191e", outline=rand, width=3)
            for k in range(-1, (y1 - y0) // 14 + 1):
                y = y0 + k * 14 + self.profil[i]
                if y0 + 2 < y < y1 - 2:
                    c.create_line(x0 + 4, y, x1 - 4, y, fill=farbe(ist), width=4)
            # Pfeil fuer die Ist-Richtung, Strich fuer den Sollwert
            xp = x1 + 24 if links else x0 - 24
            ym = (y0 + y1) / 2
            if ist:
                laenge = 18 + abs(ist) / 255 * 42
                c.create_line(xp, ym, xp, ym - laenge if ist > 0 else ym + laenge,
                              fill=farbe(ist), width=8, arrow="last", arrowshape=(14, 16, 7))
            else:
                c.create_oval(xp - 5, ym - 5, xp + 5, ym + 5, fill=GRAU, outline="")
            if soll != ist:
                ys = ym - (18 + abs(soll) / 255 * 42) * (1 if soll >= 0 else -1) if soll else ym
                c.create_line(xp - 12, ys, xp + 12, ys, fill=TEXT, width=2, dash=(3, 2))
            # Beschriftung
            xt = x1 + 8 if links else x0 - 8
            skala = self.skala if self.schritt == i else 0
            c.create_text(xt, y1 + 14, text="M%d  %s" % (i + 1, richtung(ist, skala)),
                          anchor="w" if links else "e", fill=TEXT, font=("", 9, "bold"))
            schwelle = SCHWELLE_VOR[i] if ist > 0 else SCHWELLE_RUECK[i]
            if ist and abs(ist) < schwelle and not skala:
                c.create_text(xt, y1 + 28, text="< Schwelle", anchor="w" if links else "e",
                              fill="#d4b44a", font=("", 8))
        c.create_text(180, 268, text=self.bewegung(), fill=TEXT, font=("", 13, "bold"), width=180)
        if self.akku is not None:
            c.create_text(180, 305, text="Akku %.2f V" % self.akku, fill=GRAU, font=("", 11))
        c.create_text(180, 490, text="Rad anklicken = Motor waehlen", fill=GRAU, font=("", 8))
        for i, b in enumerate(self.balken):
            b.zeichnen(self.soll[i], self.ist[i], self.gewaehlt == i)
        self.enable_zeichnen()
        self.root.after(BILD_INTERVALL, self.animieren)

    def beenden(self):
        self.stopp()
        self.trennen()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    app = MotorTest(root, sys.argv[1] if len(sys.argv) > 1 else None)
    try:
        root.mainloop()
    except KeyboardInterrupt:  # Strg+C im Terminal: Motoren stoppen, Treiber sperren
        app.beenden()
