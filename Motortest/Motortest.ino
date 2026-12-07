// ==========================================================
// Motortest: die vier Fahrmotoren einzeln ueber USB-Serial ansteuern
// (kein Bluetooth, keine Kalibrierung). Bedienung mit motortest.py oder
// direkt im Seriellen Monitor (115200 Baud, Zeilenende "Neue Zeile").
//
// Befehle wie bei der Schrittmotor-Steuerung auf dem Test-ESP32:
//   m <0..4>   Motor waehlen (0 = alle), gilt fuer die folgenden Befehle
//   v <0..255> Tempo (roher PWM-Wert)
//   f | b | r  Richtung vorwaerts | rueckwaerts | umkehren
//   a <wert>   Beschleunigung in PWM-Stufen pro Sekunde (0 = sofort)
//   g | s      Start | Stopp (s stoppt immer alle Motoren sofort)
//   e [0|1]    Freigabe-Pegel an D27: e 1 = HIGH frei, e 0 = LOW frei, e = umschalten
//   ?          Status
// "vorwaerts" heisst: das Rad rollt vorwaerts (Einbaurichtung wie in Teller.ino).
// Die Motoren laufen erst oberhalb der Anfahrschwelle (am Boden ~200..230).
//
// Fuer motortest.py:  M v1 v2 v3 v4   (je -255..255, + = Rad vorwaerts)
// setzt alle Sollwerte auf einmal. Danach gilt ein Watchdog: kommt 500 ms
// lang kein M-Befehl (Kabel ab, Fenster zu), stoppen alle Motoren und der
// Treiber wird ueber ENABLE_PIN (GPIO 27) gesperrt.
// Solange das laeuft, kommt alle 100 ms
// "@ ist1..ist4 soll1..soll4 akku_mV freipegel pegel_d27 schrittmotor(1..4) skala"
// zurueck (Schritte/s = Tempo * skala).
// ==========================================================

// Am Test-ESP32 haengt an M1 ein Schrittmotor-Treiber (STEP/DIR/Enable) statt
// eines DC-Motors. GPIO 27 und 14 sind in Teller.ino die Pins von M4, M4 ist
// darum nicht angeschlossen (-1).
const int motorPinA[4] = { -1, 5, 25, -1 };   // M1, M2, M3, M4
const int motorPinB[4] = { -1, 17, 26, -1 };  // m1, m2, m3, m4

// Schrittmotor an M1: Tempo 1 entspricht STEP_SCALE Schritten/s
// (255 -> 1020 Schritte/s). Takt per LEDC mit 50 % Tastgrad.
// GPIO 12 ist ein Strapping-Pin: ist er beim Booten HIGH, startet der ESP32
// nicht (Flash-Spannung 1,8 V). Der Treibereingang darf ihn nicht hochziehen.
const int STEP_MOTOR = 0;                    // Index des Schrittmotors (M1)
const int STEP_PIN = 12;
const int DIR_PIN = 14;
const int STEP_SCALE = 4;
const int STEP_RES = 12;                     // Bit, erlaubt ~20 Hz .. 19 kHz
const int STEP_MIN_HZ = 20;                  // darunter steht der Motor
uint32_t stepHz = 0;

// Freigabe des Treibers (Pegel per Befehl e umschaltbar, Standard HIGH = frei).
// Nur frei, solange ein Motor ein Tempo > 0 bekommt oder noch auslaeuft; bei
// Tempo 0, Stopp, Watchdog oder Reset ist der Treiber gesperrt.
const int ENABLE_PIN = 27;
int enableOn = HIGH;                         // Pegel fuer "frei", per Befehl e umschaltbar
bool enabled = false;
const char *motorName[4] = { "M1 vorne links", "M2 vorne rechts",
                             "M3 hinten links", "M4 hinten rechts" };
// Vorzeichen des Roh-PWM (Pin A > 0), bei dem das Rad vorwaerts rollt;
// folgt aus wheelForward * motorInvert in Teller.ino.
const int forwardSign[4] = { 1, -1, 1, -1 };

const int BATT_PIN = 33;
const float BATT_DIVIDER = 28.0f / 10.0f;

const unsigned long WATCHDOG = 500;          // ms ohne M-Befehl -> Stopp
const unsigned long REPORT_INTERVAL = 100;

// Einstellungen pro Motor wie bei der Schrittmotor-Steuerung
int speed[4] = { 200, 200, 200, 200 };       // 0..255
int dir[4] = { 1, 1, 1, 1 };                 // +1 vorwaerts, -1 rueckwaerts
bool running = false;
float accel = 400;                           // PWM-Stufen pro Sekunde, 0 = sofort

float actual[4] = { 0, 0, 0, 0 };            // aktueller Wert (Rampe), + = vorwaerts
int selected = 0;                            // 0 = alle, sonst 1..4
bool remote = false;                         // von motortest.py gesteuert
unsigned long lastRemote = 0;
unsigned long lastReport = 0;
unsigned long lastRamp = 0;
String line;

int target(int i) {
  return running ? speed[i] * dir[i] : 0;
}

void writeStepper(int v) {
  uint32_t hz = abs(v) * STEP_SCALE;
  if (hz < STEP_MIN_HZ) hz = 0;
  if (hz == stepHz) return;
  if (hz == 0) {
    ledcWrite(STEP_PIN, 0);
  } else {
    digitalWrite(DIR_PIN, v * forwardSign[STEP_MOTOR] > 0 ? HIGH : LOW);
    ledcChangeFrequency(STEP_PIN, hz, STEP_RES);
    if (stepHz == 0) ledcWrite(STEP_PIN, 1 << (STEP_RES - 1));
  }
  stepHz = hz;
}

void writeMotor(int i, int v) {
  if (i == STEP_MOTOR) { writeStepper(v); return; }
  if (motorPinA[i] < 0) return;
  int raw = v * forwardSign[i];
  if (raw == 0) {
    analogWrite(motorPinA[i], 255);          // beide HIGH = bremsen
    analogWrite(motorPinB[i], 255);
  } else if (raw > 0) {
    analogWrite(motorPinA[i], raw);
    analogWrite(motorPinB[i], 0);
  } else {
    analogWrite(motorPinA[i], 0);
    analogWrite(motorPinB[i], -raw);
  }
}

void setEnable(bool on) {
  enabled = on;
  digitalWrite(ENABLE_PIN, on ? enableOn : !enableOn);
}

void stopAll() {
  running = false;
  setEnable(false);
  for (int i = 0; i < 4; i++) {
    actual[i] = 0;
    writeMotor(i, 0);
  }
}

void printStatus() {
  Serial.println("---------------- Status ----------------");
  Serial.printf("Laeuft:          %s\n", running ? "ja" : "nein");
  Serial.printf("Freigabe (D%d):  %s\n", ENABLE_PIN,
                enabled ? "an" : "gesperrt");
  Serial.printf("Freigabe-Pegel:  %s = frei\n", enableOn == HIGH ? "HIGH" : "LOW");
  Serial.printf("Beschleunigung:  %.0f PWM/s%s\n", accel, accel <= 0 ? " (sofort)" : "");
  Serial.printf("Gewaehlt:        %s\n", selected ? motorName[selected - 1] : "alle");
  for (int i = 0; i < 4; i++) {
    Serial.printf("%-17s %-11s Tempo %3d  jetzt %4d", motorName[i],
                  dir[i] > 0 ? "vorwaerts" : "rueckwaerts", speed[i], (int)actual[i]);
    if (i == STEP_MOTOR) Serial.printf("  (Schrittmotor, %u Schritte/s)", stepHz);
    Serial.println();
  }
  Serial.println("Befehle: m <0..4> | v <0..255> | f | b | r | a <wert> | e [0|1] | s | g | ?");
  Serial.println("----------------------------------------");
}

// Wendet f(i) auf den gewaehlten Motor bzw. alle an
template <typename F> void forSelected(F f) {
  for (int i = 0; i < 4; i++)
    if (selected == 0 || selected == i + 1) f(i);
}

void handleLine(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;
  char c = cmd[0];
  float arg = cmd.substring(1).toFloat();

  if (c == 'M') {
    int v[4];
    if (sscanf(cmd.c_str() + 1, "%d %d %d %d", &v[0], &v[1], &v[2], &v[3]) != 4) {
      Serial.println("Fehler: erwartet 'M v1 v2 v3 v4'");
      return;
    }
    for (int i = 0; i < 4; i++) {
      v[i] = constrain(v[i], -255, 255);
      speed[i] = abs(v[i]);
      if (v[i]) dir[i] = v[i] > 0 ? 1 : -1;
    }
    running = true;
    remote = true;
    lastRemote = millis();
    return;
  }

  switch (c) {
    case 'm':
      selected = constrain((int)arg, 0, 4);
      Serial.printf("Gewaehlt = %s\n", selected ? motorName[selected - 1] : "alle");
      break;
    case 'v':
      forSelected([&](int i) { speed[i] = constrain((int)arg, 0, 255); });
      Serial.printf("Tempo = %d\n", constrain((int)arg, 0, 255));
      break;
    case 'f':
      forSelected([](int i) { dir[i] = 1; });
      Serial.println("Richtung = vorwaerts");
      break;
    case 'b':
      forSelected([](int i) { dir[i] = -1; });
      Serial.println("Richtung = rueckwaerts");
      break;
    case 'r':
      forSelected([](int i) { dir[i] = -dir[i]; });
      Serial.println("Richtung umgekehrt");
      break;
    case 'a':
      accel = max(arg, 0.0f);
      Serial.printf("Beschleunigung = %.0f\n", accel);
      break;
    case 'e':
      // e 1: HIGH = frei, e 0: LOW = frei, e allein: umschalten
      enableOn = cmd.length() > 1 ? (arg != 0 ? HIGH : LOW) : (enableOn == HIGH ? LOW : HIGH);
      setEnable(enabled);                    // Zustand behalten, nur Pegel neu
      Serial.printf("Freigabe-Pegel = %s\n", enableOn == HIGH ? "HIGH" : "LOW");
      break;
    case 'g':
      running = true;
      Serial.println("Start");
      break;
    case 's':
      stopAll();
      remote = false;
      Serial.println("Stopp");
      break;
    case '?':
      printStatus();
      break;
    default:
      Serial.printf("Unbekannter Befehl: %s\n'?' fuer Hilfe\n", cmd.c_str());
  }
}

// Bewegt actual[] mit der eingestellten Beschleunigung auf den Sollwert zu.
void ramp() {
  unsigned long now = millis();
  float dt = (now - lastRamp) / 1000.0f;
  lastRamp = now;
  for (int i = 0; i < 4; i++) {
    float t = target(i);
    if (accel <= 0) {
      actual[i] = t;
    } else {
      float step = accel * dt;
      if (actual[i] < t) actual[i] = min(actual[i] + step, t);
      else actual[i] = max(actual[i] - step, t);
    }
    writeMotor(i, (int)actual[i]);
  }
}

void setup() {
  pinMode(ENABLE_PIN, OUTPUT);               // zuerst sperren, bevor irgendwas anlaeuft
  setEnable(false);
  Serial.begin(115200);
  pinMode(DIR_PIN, OUTPUT);
  ledcAttach(STEP_PIN, 1000, STEP_RES);
  ledcWrite(STEP_PIN, 0);
  for (int i = 0; i < 4; i++) {
    if (motorPinA[i] < 0) continue;
    pinMode(motorPinA[i], OUTPUT);
    pinMode(motorPinB[i], OUTPUT);
  }
  stopAll();                                 // anders als der Schrittmotor-Sketch: steht nach dem Start
  pinMode(2, OUTPUT);
  Serial.println("ESP32 Motortest (Fahrmotoren) bereit");
  printStatus();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      handleLine(line);
      line = "";
    } else if (line.length() < 64) {
      line += c;
    }
  }

  if (remote && millis() - lastRemote > WATCHDOG) {
    stopAll();
    remote = false;
    Serial.println("Watchdog: keine Verbindung, Motoren gestoppt");
  }

  ramp();
  // Freigabe nur, solange ein Motor fahren soll oder die Rampe noch auslaeuft.
  // Stehen alle Sollwerte auf 0 (oder Stopp/Watchdog), ist der Treiber gesperrt.
  bool driving = target(0) || target(1) || target(2) || target(3);
  bool moving = actual[0] || actual[1] || actual[2] || actual[3];
  setEnable(driving || moving);
  digitalWrite(2, running ? HIGH : LOW);

  // Nur fuer motortest.py, damit der Serielle Monitor lesbar bleibt
  if (remote && millis() - lastReport >= REPORT_INTERVAL) {
    lastReport = millis();
    uint32_t sum = 0;
    for (int i = 0; i < 8; i++) sum += analogReadMilliVolts(BATT_PIN);
    Serial.printf("@ %d %d %d %d %d %d %d %d %d %d %d %d %d\n",
                  (int)actual[0], (int)actual[1], (int)actual[2], (int)actual[3],
                  target(0), target(1), target(2), target(3),
                  (int)(sum / 8.0f * BATT_DIVIDER), enableOn, digitalRead(ENABLE_PIN),
                  STEP_MOTOR + 1, STEP_SCALE);
  }
}
