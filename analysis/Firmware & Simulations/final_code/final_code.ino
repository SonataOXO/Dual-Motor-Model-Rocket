#define BARO_CONNECTED 1

#include <EEPROM.h>
#include <Servo.h>
#if BARO_CONNECTED
#include <Wire.h>
#include <SparkFun_BMP581_Arduino_Library.h>
#endif

#if defined(ARDUINO_TEENSY41)
#define HAS_SD 1
#include <SD.h>
#else
#define HAS_SD 0
#endif

const uint8_t TIP_PIN = 5;
const uint8_t BASE_PIN = 6;
const uint8_t BUZZER_PIN = 2;

const int TIP_CLOSED_DEG = 180;
const int TIP_OPEN_DEG = 45;
const int BASE_CLOSED_DEG = 180;
const int BASE_OPEN_DEG = 45;

const uint32_t CLOSE_GAP_MS = 1000;
const uint32_t OPEN_GAP_MS = 500;
const uint32_t LOG_SAVE_DELAY_MS = 3000;

const uint32_t CLOSE_AT_MS = 1000;
const uint32_t ZERO_AT_MS = 14500;
const uint32_t WINDOW_START_MS = 15000;
const uint32_t GO_TONE_MS = 3000;
const uint32_t WINDOW_END_MS = 25000;
const int COUNTDOWN_FIRST_S = 12;
const uint16_t COUNTDOWN_BEEP_MS = 150;
const uint32_t LOCATOR_EVERY_MS = 2000;

const uint32_t APOGEE_TIME_MS = 4700;
const uint32_t BACKUP_MARGIN_MS = 1000;
const uint32_t LAUNCH_DETECT_LAG_MS = 1000;
const uint32_t FALLBACK_OPEN_MS = WINDOW_END_MS + APOGEE_TIME_MS + BACKUP_MARGIN_MS;
const uint32_t FALLBACK_HOLD_MAX_MS = 3000;
const float BACKUP_HOLD_VEL_MS = 3.0;
const uint32_t BACKUP_HOLD_MAX_MS = 2000;

const uint32_t SAMPLE_MS = 20;
const float DT_S = SAMPLE_MS / 1000.0;
const float FILTER_ALPHA = 0.25;
const float FILTER_BETA = 0.03;
const float OUTLIER_M = 10.0;
const uint8_t OUTLIER_RESEED = 10;
const uint8_t BARO_FAIL_LIMIT = 25;
const uint8_t GROUND_SAMPLES = 25;

const float LAUNCH_ALT_M = 15.0;
const float LAUNCH_VEL_MS = 10.0;
const float LAUNCH_ALT_HIGH_M = 40.0;
const uint8_t LAUNCH_CONFIRM = 5;
const uint32_t LAUNCH_CANCEL_WINDOW_MS = 3000;
const float LAUNCH_CANCEL_ALT_M = 5.0;

const uint32_t APOGEE_LOCKOUT_MS = 2000;
const float APOGEE_VEL_MS = 1.0;
const float APOGEE_DROP_M = 3.0;
const uint8_t APOGEE_CONFIRM = 5;
const uint32_t APOGEE_TEST_LOCKOUT_MS = 1000;

const float SIM_MASS_KG = 0.710;
const uint8_t SIM_MOTORS = 2;
const float SIM_CD = 0.6;
const float SIM_AREA_M2 = 3.14159 * 0.033 * 0.033;
const float D12_PROP_KG = 0.0211;
const float D12_BURN_S = 1.65;
const uint32_t SIM_LIFTOFF_MS = 17000;

const uint8_t D12_POINTS = 21;
const uint16_t D12_T_MS[D12_POINTS] PROGMEM = {0, 49, 116, 184, 237, 282, 297, 311, 322, 348, 386,
                                               442, 546, 718, 879, 1066, 1257, 1436, 1590, 1612, 1650};
const uint16_t D12_CN[D12_POINTS] PROGMEM = {0, 257, 937, 1728, 2426, 2973, 2701, 2259, 1799, 1413, 1210,
                                             1081, 988, 931, 911, 890, 870, 831, 829, 461, 0};

enum Mode : uint8_t { MODE_BENCH, MODE_FLIGHT, MODE_LAUNCH_TEST, MODE_APOGEE_TEST };
enum Phase : uint8_t { PH_CLOSING, PH_TERMINAL, PH_WINDOW, PH_FALLBACK, PH_FLIGHT, PH_OPENING, PH_OPEN };
enum SimMode : uint8_t { SIM_OFF, SIM_FLIGHT, SIM_NOLAUNCH, SIM_NOBARO };
enum Reason : uint8_t { R_NONE, R_APOGEE_VEL, R_APOGEE_DROP, R_BACKUP_LAUNCH, R_FALLBACK };

const uint32_t LOG_MAGIC = 0x46494E31;
const int LOG_EEPROM_ADDR = 512;
const uint16_t ANGLES_MAGIC = 0xA261;
const int ANGLES_EEPROM_ADDR = 600;

struct SavedAngles {
  uint16_t magic;
  int16_t closedDeg[2];
  int16_t openDeg[2];
};

struct FlightLog {
  uint32_t magic;
  uint8_t reason;
  uint8_t launched;
  uint8_t baroOk;
  uint32_t launchMs;
  uint32_t openMs;
  float maxAltM;
  float altAtOpenM;
  uint32_t checksum;
};

const uint8_t TIP = 0, BASE = 1;
const uint8_t SERVO_PINS[2] = {TIP_PIN, BASE_PIN};
int closedDeg[2] = {TIP_CLOSED_DEG, BASE_CLOSED_DEG};
int openDeg[2] = {TIP_OPEN_DEG, BASE_OPEN_DEG};

Servo servos[2];
int angles[2] = {90, 90};
uint8_t sel = 0;

Mode mode = MODE_BENCH;
Phase phase = PH_CLOSING;
SimMode simMode = SIM_OFF;
uint32_t seqStartMs = 0;
uint8_t closeStep = 0;
uint32_t lastTeleMs = 0;
int lastBeepSec = -1;

#if BARO_CONNECTED
BMP581 baro;
#endif
bool baroOk = false;
float groundPa = 101325.0;
uint32_t lastSampleMs = 0;
uint8_t baroFails = 0;

float fAlt = 0, fVel = 0, maxAlt = 0;
float rawAlt = 0;
float medBuf[3];
uint8_t medN = 0;
uint8_t outlierRun = 0, launchCount = 0, velCount = 0, dropCount = 0;
bool launched = false;
uint32_t launchMs = 0, openMs = 0;
float altAtOpen = 0;
Reason openReason = R_NONE;

float simH = 0, simV = 0, simT = 0;

bool anglesSet() {
  for (uint8_t i = 0; i < 2; i++) {
    if (closedDeg[i] < 0 || closedDeg[i] > 180 || openDeg[i] < 0 || openDeg[i] > 180) return false;
  }
  return true;
}

bool codeAnglesSet() {
  const int c[4] = {TIP_CLOSED_DEG, TIP_OPEN_DEG, BASE_CLOSED_DEG, BASE_OPEN_DEG};
  for (int v : c) if (v < 0 || v > 180) return false;
  return true;
}

void saveAngles() {
  SavedAngles a;
  a.magic = ANGLES_MAGIC;
  for (uint8_t i = 0; i < 2; i++) { a.closedDeg[i] = closedDeg[i]; a.openDeg[i] = openDeg[i]; }
  EEPROM.put(ANGLES_EEPROM_ADDR, a);
}

void loadAngles() {
  if (codeAnglesSet()) {
    closedDeg[TIP] = TIP_CLOSED_DEG;   openDeg[TIP] = TIP_OPEN_DEG;
    closedDeg[BASE] = BASE_CLOSED_DEG; openDeg[BASE] = BASE_OPEN_DEG;
    saveAngles();
    return;
  }
  SavedAngles a;
  EEPROM.get(ANGLES_EEPROM_ADDR, a);
  if (a.magic != ANGLES_MAGIC) return;
  for (uint8_t i = 0; i < 2; i++) { closedDeg[i] = a.closedDeg[i]; openDeg[i] = a.openDeg[i]; }
}

void printAngles() {
  Serial.print(F("TIP closed ")); Serial.print(closedDeg[TIP]); Serial.print(F(" / open ")); Serial.print(openDeg[TIP]);
  Serial.print(F(",  BASE closed ")); Serial.print(closedDeg[BASE]); Serial.print(F(" / open ")); Serial.print(openDeg[BASE]);
  Serial.println(anglesSet() ? F("   (all set)") : F("   (-1 = not set yet)"));
}

uint32_t seqT() { return millis() - seqStartMs; }

void stamp() {
  Serial.print(F("T+"));
  Serial.print(seqT() / 1000.0, 2);
  Serial.print(F("s  "));
}

uint32_t buzzStartMs = 0;
uint16_t buzzOnMs = 0, buzzOffMs = 0;
uint8_t buzzLeft = 0;
bool locatorOn = false;
uint32_t lastLocatorMs = 0;
bool logSavePending = false;
bool alarmOn = false;

void buzzPattern(uint16_t onMs, uint16_t offMs, uint8_t count) {
  if (BUZZER_PIN == 255) return;
  buzzOnMs = onMs; buzzOffMs = offMs; buzzLeft = count; buzzStartMs = millis();
  digitalWrite(BUZZER_PIN, count ? HIGH : LOW);
}

void beep(uint16_t ms) { buzzPattern(ms, 0, 1); }
void beepOk() { buzzPattern(150, 200, 3); }
void startAlarm() { alarmOn = true; buzzPattern(300, 200, 255); }
void stopBuzzer() { alarmOn = false; buzzPattern(0, 0, 0); }

void buzzerUpdate(uint32_t now) {
  if (BUZZER_PIN == 255) return;
  if (buzzLeft == 0) {
    if (!alarmOn) return;
    buzzPattern(300, 200, 255);
  }
  uint32_t e = now - buzzStartMs;
  if (e < buzzOnMs) { digitalWrite(BUZZER_PIN, HIGH); return; }
  digitalWrite(BUZZER_PIN, LOW);
  if (e >= (uint32_t)buzzOnMs + buzzOffMs) { buzzLeft--; buzzStartMs = now; }
}

void printServoName(uint8_t i) { Serial.print(i == TIP ? F("TIP") : F("BASE")); }

void writeServo(uint8_t i, int deg) {
  deg = constrain(deg, 0, 180);
  if (!servos[i].attached()) servos[i].attach(SERVO_PINS[i]);
  servos[i].write(deg);
  angles[i] = deg;
}

void printPhase(Phase p) {
  switch (p) {
    case PH_CLOSING:  Serial.print(F("CLOSING")); break;
    case PH_TERMINAL: Serial.print(F("TERMINAL COUNT")); break;
    case PH_WINDOW:   Serial.print(F("LAUNCH WINDOW")); break;
    case PH_FALLBACK: Serial.print(F("FALLBACK COUNT")); break;
    case PH_FLIGHT:   Serial.print(F("FLIGHT")); break;
    case PH_OPENING:  Serial.print(F("OPENING")); break;
    case PH_OPEN:     Serial.print(F("OPEN")); break;
  }
}

void printReason(uint8_t r) {
  switch (r) {
    case R_APOGEE_VEL:    Serial.print(F("APOGEE (descending)")); break;
    case R_APOGEE_DROP:   Serial.print(F("APOGEE (altitude drop)")); break;
    case R_BACKUP_LAUNCH: Serial.print(F("LAUNCH BACKUP TIMER")); break;
    case R_FALLBACK:      Serial.print(F("FALLBACK TIMER (no launch detected)")); break;
    default:              Serial.print(F("none")); break;
  }
}

#if HAS_SD
const uint32_t SD_FLUSH_MS = 1000;
const uint32_t SD_DESCENT_LOG_MS = 60000;
bool sdOk = false;
File logFile;
char logName[16] = "";
uint32_t lastLogRowMs = 0, lastFlushMs = 0;
bool descentLogging = false;

const char *phaseName(Phase p) {
  static const char *const names[] = {"CLOSING", "TERMINAL", "WINDOW", "FALLBACK", "FLIGHT", "OPENING", "OPEN"};
  return names[p];
}

void sdOpenLog() {
  if (!sdOk) return;
  if (logFile) logFile.close();
  descentLogging = false;
  for (int i = 0; i < 1000; i++) {
    snprintf(logName, sizeof(logName), "FLT%03d.CSV", i);
    if (!SD.exists(logName)) { logFile = SD.open(logName, FILE_WRITE); break; }
  }
  if (!logFile) { Serial.println(F("SD: couldn't create a log file")); return; }
  logFile.println(simMode == SIM_OFF ? "# fairing log: REAL run" : "# fairing log: SIMULATED run");
  logFile.println("t_s,phase,raw_m,alt_m,vel_ms,max_m,event");
  Serial.print(F("SD: logging to ")); Serial.println(logName);
}

void sdRow(const char *event) {
  if (!logFile) return;
  char buf[128];
  snprintf(buf, sizeof(buf), "%.3f,%s,%.2f,%.2f,%.2f,%.2f,%s", seqT() / 1000.0, phaseName(phase), rawAlt, fAlt, fVel, maxAlt, event);
  logFile.println(buf);
}

void sdEvent(const char *event) {
  sdRow(event);
  if (logFile) { logFile.flush(); lastFlushMs = millis(); }
}

void sdUpdate(uint32_t now) {
  if (!logFile) return;
  if (now - lastLogRowMs >= SAMPLE_MS) { lastLogRowMs = now; sdRow(""); }
  if (now - lastFlushMs >= SD_FLUSH_MS) { lastFlushMs = now; logFile.flush(); }
}

void sdClose() {
  descentLogging = false;
  if (!logFile) return;
  logFile.close();
  Serial.print(F("SD: saved ")); Serial.println(logName);
}
#else
void sdOpenLog() {}
void sdEvent(const char *) {}
void sdUpdate(uint32_t) {}
void sdClose() {}
#endif

bool systemsOk() {
#if HAS_SD
  if (!logFile) return false;
#endif
  return baroOk || simMode != SIM_OFF;
}

void setPhase(Phase p) {
  stamp();
  Serial.print(F("PHASE -> "));
  printPhase(p);
  Serial.println();
  phase = p;
  sdEvent("PHASE CHANGE");
}

#if BARO_CONNECTED
bool baroBegin() {
  Wire.begin();
  if (baro.beginI2C(BMP581_I2C_ADDRESS_DEFAULT, Wire) != BMP5_OK &&
      baro.beginI2C(BMP581_I2C_ADDRESS_SECONDARY, Wire) != BMP5_OK) {
    return false;
  }
  bmp5_osr_odr_press_config osr = {BMP5_OVERSAMPLING_1X, BMP5_OVERSAMPLING_4X, 0, 0};
  if (baro.setOSRMultipliers(&osr) != BMP5_OK) return false;
  return baro.setODRFrequency(BMP5_ODR_50_HZ) == BMP5_OK;
}

bool baroReadPa(float &pa) {
  bmp5_sensor_data d = {0, 0};
  if (baro.getSensorData(&d) != BMP5_OK) return false;
  pa = d.pressure;
  return pa > 30000.0 && pa < 120000.0;
}
#else
bool baroBegin() { return false; }
bool baroReadPa(float &) { return false; }
#endif

bool simAltitude(uint32_t t, float &agl) {
  float noise = random(-25, 26) / 100.0;
  float tl = ((long)t - (long)SIM_LIFTOFF_MS) / 1000.0;
  if (simMode == SIM_NOLAUNCH || tl < 0) { agl = noise; return true; }
  if (simMode == SIM_NOBARO && tl > 2.5) return false;

  while (simT < tl) {
    const float dt = 0.005;
    float thrust = 0;
    if (simT < D12_BURN_S) {
      uint16_t ms = simT * 1000;
      for (uint8_t i = 0; i < D12_POINTS - 1; i++) {
        uint16_t t1 = pgm_read_word(&D12_T_MS[i + 1]);
        if (ms < t1) {
          uint16_t t0 = pgm_read_word(&D12_T_MS[i]);
          float f0 = pgm_read_word(&D12_CN[i]), f1 = pgm_read_word(&D12_CN[i + 1]);
          thrust = SIM_MOTORS * (f0 + (f1 - f0) * (ms - t0) / (t1 - t0)) / 100.0;
          break;
        }
      }
    }
    float m = SIM_MASS_KG - SIM_MOTORS * D12_PROP_KG * min(simT, D12_BURN_S) / D12_BURN_S;
    float a = (thrust - m * 9.81 - 0.5 * 1.2 * simV * fabs(simV) * SIM_CD * SIM_AREA_M2) / m;
    if (simH <= 0 && a < 0) { a = 0; simV = 0; }
    simV += a * dt;
    simH += simV * dt;
    if (simH < 0) simH = 0;
    simT += dt;
  }
  agl = simH + noise;
  if (tl > 1.64 && tl < 1.70) agl -= 8.0;
  return true;
}

bool readAltitude(uint32_t t, float &agl) {
  if (simMode != SIM_OFF) return simAltitude(t, agl);
  float pa;
  if (!baroOk || !baroReadPa(pa)) return false;
  agl = 44330.0 * (1.0 - pow(pa / groundPa, 0.190295));
  return true;
}

void resetDetector() {
  fAlt = fVel = maxAlt = rawAlt = 0;
  medN = 0;
  outlierRun = launchCount = velCount = dropCount = baroFails = 0;
  launched = false;
  launchMs = openMs = 0;
  altAtOpen = 0;
  openReason = R_NONE;
}

bool zeroGround() {
  if (simMode != SIM_OFF) return true;
  if (!baroOk) return false;
  float sum = 0;
  uint8_t n = 0;
  for (uint8_t i = 0; i < GROUND_SAMPLES * 2 && n < GROUND_SAMPLES; i++) {
    float pa;
    if (baroReadPa(pa)) { sum += pa; n++; }
    delay(SAMPLE_MS);
  }
  if (n < GROUND_SAMPLES) return false;
  groundPa = sum / n;
  return true;
}

float median3(float x) {
  medBuf[0] = medBuf[1]; medBuf[1] = medBuf[2]; medBuf[2] = x;
  if (medN < 3) medN++;
  if (medN < 3) return x;
  float a = medBuf[0], b = medBuf[1], c = medBuf[2];
  return max(min(a, b), min(max(a, b), c));
}

void filterUpdate(float meas) {
  float pred = fAlt + fVel * DT_S;
  float r = meas - pred;
  if (fabs(r) > OUTLIER_M) {
    if (++outlierRun < OUTLIER_RESEED) { fAlt = pred; return; }
    fAlt = meas; fVel = 0; outlierRun = 0;
    return;
  }
  outlierRun = 0;
  fAlt = pred + FILTER_ALPHA * r;
  fVel += FILTER_BETA * r / DT_S;
}

bool takeSample(uint32_t now) {
  if (now - lastSampleMs < SAMPLE_MS) return false;
  lastSampleMs = now;
  float agl;
  if (!readAltitude(now - seqStartMs, agl)) {
    if (baroFails < BARO_FAIL_LIMIT) fAlt += fVel * DT_S;
    if (baroFails < 255) baroFails++;
    if (baroFails == BARO_FAIL_LIMIT) {
      stamp(); Serial.println(F("BARO FAILED -- detection paused, timers still running"));
      sdEvent("BARO FAILED");
    }
    return false;
  }
  if (baroFails >= BARO_FAIL_LIMIT) {
    stamp(); Serial.println(F("Baro readings back -- filter restarted"));
    fAlt = rawAlt = agl; fVel = 0;
    medN = 0;
    outlierRun = launchCount = velCount = dropCount = baroFails = 0;
    return false;
  }
  baroFails = 0;
  rawAlt = agl;
  filterUpdate(median3(agl));
  return true;
}

bool baroSaysClimbing(float v) { return baroFails == 0 && fVel > v; }

bool launchCheck() {
  bool climbing = fAlt > LAUNCH_ALT_M && fVel > LAUNCH_VEL_MS;
  bool high = fAlt > LAUNCH_ALT_HIGH_M;
  launchCount = (climbing || high) ? launchCount + 1 : 0;
  return launchCount >= LAUNCH_CONFIRM;
}

Reason apogeeCheck() {
  velCount = (fVel < -APOGEE_VEL_MS) ? velCount + 1 : 0;
  dropCount = (maxAlt - fAlt >= APOGEE_DROP_M) ? dropCount + 1 : 0;
  if (velCount >= APOGEE_CONFIRM) return R_APOGEE_VEL;
  if (dropCount >= APOGEE_CONFIRM) return R_APOGEE_DROP;
  return R_NONE;
}

void printTelemetry() {
  stamp();
  Serial.print(F("alt=")); Serial.print(fAlt, 1);
  Serial.print(F(" vel=")); Serial.print(fVel, 1);
  Serial.print(F(" max=")); Serial.print(maxAlt, 1);
  Serial.print(F("  ["));
  if (mode == MODE_FLIGHT) printPhase(phase); else Serial.print(F("TEST"));
  Serial.println(F("]"));
}

void printCountdown(uint32_t t) {
  stamp();
  Serial.print(F("["));
  printPhase(phase);
  Serial.print(F("]  "));
  if (t < WINDOW_END_MS) {
    Serial.print(F("launch window closes in ")); Serial.print((WINDOW_END_MS - t + 999) / 1000);
    Serial.print(F(" s, "));
  }
  Serial.print(F("fallback opens in ")); Serial.print((FALLBACK_OPEN_MS - t + 999) / 1000); Serial.println(F(" s"));
}

uint32_t logChecksum(const FlightLog &l) {
  const uint8_t *p = (const uint8_t *)&l;
  uint32_t sum = 0x12345678;
  for (size_t i = 0; i < offsetof(FlightLog, checksum); i++) sum = (sum << 1 | sum >> 31) ^ p[i];
  return sum;
}

void saveLog() {
  FlightLog l;
  l.magic = LOG_MAGIC;
  l.reason = openReason;
  l.launched = launched;
  l.baroOk = baroOk && baroFails < BARO_FAIL_LIMIT;
  l.launchMs = launched ? launchMs : 0;
  l.openMs = openMs;
  l.maxAltM = maxAlt;
  l.altAtOpenM = altAtOpen;
  l.checksum = logChecksum(l);
  EEPROM.put(LOG_EEPROM_ADDR, l);
  stamp(); Serial.println(F("Flight log saved to EEPROM (type \"log\" to read)."));
}

void printLog() {
  FlightLog l;
  EEPROM.get(LOG_EEPROM_ADDR, l);
  if (l.magic != LOG_MAGIC || l.checksum != logChecksum(l)) { Serial.println(F("No flight log saved.")); return; }
  Serial.println(F("--- Last real flight ---"));
  Serial.print(F("Opened by     : ")); printReason(l.reason); Serial.println();
  Serial.print(F("Open command  : T+")); Serial.print(l.openMs / 1000.0, 2); Serial.println(F(" s"));
  Serial.print(F("Launch        : "));
  if (l.launched) { Serial.print(F("detected at T+")); Serial.print(l.launchMs / 1000.0, 2); Serial.println(F(" s")); }
  else Serial.println(F("NOT detected"));
  Serial.print(F("Max altitude  : ")); Serial.print(l.maxAltM, 1); Serial.println(F(" m"));
  Serial.print(F("Alt at open   : ")); Serial.print(l.altAtOpenM, 1); Serial.println(F(" m"));
  Serial.print(F("Barometer     : ")); Serial.println(l.baroOk ? F("OK") : F("FAILED / missing"));
}

void startSequence(SimMode s) {
  if (!anglesSet()) {
    Serial.println(F("Can't start: set all 4 servo angles first (save closed / save open)."));
    return;
  }
  simMode = s;
  simH = simV = simT = 0;
  resetDetector();
  closeStep = 0;
  lastBeepSec = -1;
  stopBuzzer();
  locatorOn = false;
  logSavePending = false;
  seqStartMs = millis();
  mode = MODE_FLIGHT;
  phase = PH_CLOSING;
  Serial.println();
  Serial.print(F("=== FLIGHT SEQUENCE STARTED"));
  if (s == SIM_FLIGHT) Serial.print(F(" -- SIMULATED flight, liftoff at T+17"));
  if (s == SIM_NOLAUNCH) Serial.print(F(" -- SIMULATED, rocket never launches"));
  if (s == SIM_NOBARO) Serial.print(F(" -- SIMULATED, baro dies 2.5 s after liftoff"));
  Serial.println(F(" ==="));
  Serial.print(F("Fallback open at T+")); Serial.print(FALLBACK_OPEN_MS / 1000.0, 1);
  Serial.println(F(" s if no launch is detected. Type anything to stop."));
  if (s == SIM_OFF && !baroOk) Serial.println(F("WARNING: no barometer -- only the fallback timer will open the fairing."));
  sdOpenLog();
  sdEvent("SEQUENCE START");
}

void beginOpen(Reason r, uint32_t t) {
  openReason = r;
  openMs = t;
  altAtOpen = fAlt;
  writeServo(TIP, openDeg[TIP]);
  stamp();
  Serial.print(F("*** OPEN COMMAND SENT: ")); printReason(r);
  Serial.print(F("  alt=")); Serial.print(fAlt, 1);
  Serial.print(F(" max=")); Serial.print(maxAlt, 1);
  if (launched) { Serial.print(F("  (")); Serial.print((t - launchMs) / 1000.0, 2); Serial.print(F(" s after launch detect)")); }
  Serial.println();
  sdEvent(r == R_APOGEE_VEL    ? "OPEN COMMAND: APOGEE (descending)"
        : r == R_APOGEE_DROP   ? "OPEN COMMAND: APOGEE (altitude drop)"
        : r == R_BACKUP_LAUNCH ? "OPEN COMMAND: LAUNCH BACKUP TIMER"
                               : "OPEN COMMAND: FALLBACK TIMER");
  setPhase(PH_OPENING);
  alarmOn = false;
  beep(1000);
}

void flightUpdate(uint32_t now) {
  uint32_t t = now - seqStartMs;

  switch (phase) {
    case PH_CLOSING:
      if (closeStep == 0 && t >= CLOSE_AT_MS) {
        writeServo(BASE, closedDeg[BASE]);
        stamp(); Serial.println(F("BASE servo -> CLOSED"));
        closeStep = 1;
      } else if (closeStep == 1 && t >= CLOSE_AT_MS + CLOSE_GAP_MS) {
        writeServo(TIP, closedDeg[TIP]);
        stamp(); Serial.println(F("TIP servo -> CLOSED. Fairing locked. Walk away."));
        if (systemsOk()) beepOk();
        else { startAlarm(); stamp(); Serial.println(F("PROBLEM: baro or SD not working -- DON'T LAUNCH")); }
        lastBeepSec = t / 1000;
        setPhase(PH_TERMINAL);
      }
      return;

    case PH_TERMINAL: {
      int sec = t / 1000;
      if (sec != lastBeepSec) {
        lastBeepSec = sec;
        if (!alarmOn && sec >= COUNTDOWN_FIRST_S && sec < COUNTDOWN_FIRST_S + 3) {
          beep(COUNTDOWN_BEEP_MS);
          stamp(); Serial.println(COUNTDOWN_FIRST_S + 3 - sec);
        }
      }
      if (t >= ZERO_AT_MS) {
        bool zeroed = zeroGround();
        if (!zeroed) { stamp(); Serial.println(F("No barometer -- only the fallback timer will open")); }
        resetDetector();
        lastSampleMs = millis();
        digitalWrite(LED_BUILTIN, HIGH);
        if (zeroed && systemsOk() && !alarmOn) {
          beep(GO_TONE_MS);
          stamp(); Serial.println(F("*** GO TONE -- PRESS LAUNCH ***"));
        } else {
          startAlarm();
          stamp(); Serial.println(F("PROBLEM -- no GO tone. DON'T LAUNCH."));
        }
        setPhase(PH_WINDOW);
      }
      return;
    }

    case PH_OPENING:
      if (t - openMs >= OPEN_GAP_MS) {
        writeServo(BASE, openDeg[BASE]);
        stamp(); Serial.println(F("BASE servo -> OPEN. Parachute released."));
        setPhase(PH_OPEN);
        digitalWrite(LED_BUILTIN, LOW);
        if (simMode == SIM_OFF) {
          logSavePending = true;
          locatorOn = true;
          lastLocatorMs = millis();
          Serial.println(F("Locator beeping every 2 s -- type anything to silence it."));
        }
        Serial.println(F("Servos holding OPEN. Bench mode -- power-cycle to re-close for flight."));
        mode = MODE_BENCH;
#if HAS_SD
        descentLogging = true;
#endif
      }
      return;

    default:
      break;
  }

  if ((baroOk || simMode != SIM_OFF) && takeSample(now)) {
    if (phase == PH_WINDOW || phase == PH_FALLBACK) {
      if (launchCheck()) {
        launched = true;
        launchMs = t;
        maxAlt = fAlt;
        velCount = dropCount = 0;
        stamp(); Serial.print(F("*** LAUNCH DETECTED  alt=")); Serial.print(fAlt, 1);
        Serial.print(F(" vel=")); Serial.print(fVel, 1);
        Serial.print(F("  backup open at T+"));
        Serial.println((launchMs + APOGEE_TIME_MS + BACKUP_MARGIN_MS - LAUNCH_DETECT_LAG_MS) / 1000.0, 2);
        sdEvent("LAUNCH DETECTED");
        setPhase(PH_FLIGHT);
      }
    } else if (phase == PH_FLIGHT) {
      if (fAlt > maxAlt) maxAlt = fAlt;
      if (t - launchMs < LAUNCH_CANCEL_WINDOW_MS && fAlt < LAUNCH_CANCEL_ALT_M) {
        stamp(); Serial.println(F("FALSE LAUNCH -- altitude fell back, cancelled"));
        sdEvent("FALSE LAUNCH CANCELLED");
        launched = false;
        launchCount = 0;
        setPhase(t < WINDOW_END_MS ? PH_WINDOW : PH_FALLBACK);
      } else if (t - launchMs >= APOGEE_LOCKOUT_MS) {
        Reason r = apogeeCheck();
        if (r != R_NONE) { beginOpen(r, t); return; }
      }
    }
  }

  if (phase == PH_WINDOW && t >= WINDOW_END_MS) setPhase(PH_FALLBACK);
  if (phase == PH_FLIGHT) {
    uint32_t backupAt = launchMs + APOGEE_TIME_MS + BACKUP_MARGIN_MS - LAUNCH_DETECT_LAG_MS;
    if (t >= backupAt && (!baroSaysClimbing(BACKUP_HOLD_VEL_MS) || t >= backupAt + BACKUP_HOLD_MAX_MS)) {
      beginOpen(R_BACKUP_LAUNCH, t);
      return;
    }
  }
  if ((phase == PH_WINDOW || phase == PH_FALLBACK) && t >= FALLBACK_OPEN_MS) {
    if (!baroSaysClimbing(LAUNCH_VEL_MS) || t >= FALLBACK_OPEN_MS + FALLBACK_HOLD_MAX_MS) {
      beginOpen(R_FALLBACK, t);
      return;
    }
  }

  int sec = t / 1000;
  if (sec != lastBeepSec) {
    lastBeepSec = sec;
    if (!baroOk && simMode == SIM_OFF) printCountdown(t);
  }
  if ((baroOk || simMode != SIM_OFF) && now - lastTeleMs >= 250) { lastTeleMs = now; printTelemetry(); }
}

void startTest(Mode m) {
  if (!baroOk) { Serial.println(F("No barometer found -- can't run this test.")); return; }
  simMode = SIM_OFF;
  Serial.println(F("Zeroing the barometer, hold still..."));
  if (!zeroGround()) { Serial.println(F("Baro zero failed.")); return; }
  resetDetector();
  seqStartMs = millis();
  lastSampleMs = seqStartMs;
  mode = m;
  if (m == MODE_LAUNCH_TEST) {
    Serial.println(F("=== LAUNCH DETECTION TEST (servos don't move) ==="));
    Serial.println(F("Needs +15 m while rising fast, or +40 m. Seal the board in a zip bag and suck"));
    Serial.println(F("the air out quickly (lower pressure = higher altitude). Type anything to stop."));
  } else {
    launched = true;
    Serial.println(F("=== APOGEE DETECTION TEST (opens the fairing when apogee is detected) ==="));
    Serial.println(F("Act as if the rocket has launched: suck air out of the bag (going up), then let it"));
    Serial.println(F("back in (coming down). Or raise the board high, then lower it. Type anything to stop."));
  }
}

void openFairings() {
  writeServo(TIP, openDeg[TIP]);
  delay(OPEN_GAP_MS);
  writeServo(BASE, openDeg[BASE]);
}

void closeFairings() {
  writeServo(BASE, closedDeg[BASE]);
  delay(CLOSE_GAP_MS);
  writeServo(TIP, closedDeg[TIP]);
}

void testUpdate(uint32_t now) {
  if (takeSample(now)) {
    if (mode == MODE_LAUNCH_TEST) {
      if (launchCheck()) {
        stamp(); Serial.print(F("*** LAUNCH DETECTED  alt=")); Serial.print(fAlt, 1);
        Serial.print(F(" vel=")); Serial.println(fVel, 1);
        mode = MODE_BENCH;
        return;
      }
    } else {
      if (fAlt > maxAlt) maxAlt = fAlt;
      if (seqT() >= APOGEE_TEST_LOCKOUT_MS) {
        Reason r = apogeeCheck();
        if (r != R_NONE) {
          stamp(); Serial.print(F("*** ")); printReason(r);
          Serial.print(F(" DETECTED  max=")); Serial.print(maxAlt, 1);
          Serial.print(F(" alt=")); Serial.println(fAlt, 1);
          if (anglesSet()) { Serial.println(F("Opening: TIP, then BASE")); openFairings(); }
          else Serial.println(F("(servo angles not filled in, so nothing moves)"));
          mode = MODE_BENCH;
          return;
        }
      }
    }
  }
  if (now - lastTeleMs >= 250) { lastTeleMs = now; printTelemetry(); }
}

void printAngle() {
  Serial.print(F("servo ")); Serial.print(sel + 1); Serial.print(F(" "));
  printServoName(sel);
  Serial.print(F(" (pin ")); Serial.print(SERVO_PINS[sel]);
  Serial.print(F(") angle = ")); Serial.println(angles[sel]);
}

void goTo(int a) {
  writeServo(sel, constrain(a, 0, 180));
  printAngle();
}

void sweep() {
  Serial.println(F("Sweeping, press any key + Enter to stop..."));
  while (true) {
    for (int a = 0; a <= 180; a++) {
      writeServo(sel, a); delay(15);
      if (Serial.available()) goto done;
    }
    for (int a = 180; a >= 0; a--) {
      writeServo(sel, a); delay(15);
      if (Serial.available()) goto done;
    }
  }
done:
  while (Serial.available()) Serial.read();
  Serial.print(F("Stopped. "));
  printAngle();
}

void selectServo(int n) {
  if (n < 1 || n > 2) { Serial.println(F("Use {1} or {2}")); return; }
  sel = n - 1;
  Serial.print(F("Selected "));
  printAngle();
}

void printStatus() {
  Serial.println(F("--- Status ---"));
  Serial.print(F("Servo angles   : "));
  printAngles();
  if (!anglesSet()) Serial.println(F("                 auto flight sequence disabled until all 4 are set"));
  Serial.print(F("Barometer      : "));
  Serial.println(!BARO_CONNECTED ? F("turned off in code (BARO_CONNECTED 0)") : baroOk ? F("BMP581 OK") : F("NOT FOUND"));
#if HAS_SD
  Serial.print(F("SD card        : "));
  if (!sdOk) Serial.println(F("NOT FOUND -- flight still works, just no SD log"));
  else { Serial.print(F("OK")); if (logFile) { Serial.print(F(", logging to ")); Serial.print(logName); } Serial.println(); }
#endif
  Serial.print(F("Launch window  : T+")); Serial.print(WINDOW_START_MS / 1000); Serial.print(F(" to T+")); Serial.print(WINDOW_END_MS / 1000); Serial.println(F(" s"));
  Serial.print(F("Apogee predict : ")); Serial.print(APOGEE_TIME_MS / 1000.0, 1); Serial.println(F(" s after liftoff"));
  Serial.print(F("Fallback open  : T+")); Serial.print(FALLBACK_OPEN_MS / 1000.0, 1); Serial.println(F(" s (if no launch detected)"));
}

void printHelp() {
  Serial.println(F("--- Fairing controller (servo 1 = TIP pin 5, servo 2 = BASE pin 6) ---"));
  Serial.println(F(" {1} / {2}  select servo 1 (TIP) or 2 (BASE)"));
  Serial.println(F(" 0-180    go to that angle"));
  Serial.println(F(" + / -    nudge 1 deg"));
  Serial.println(F(" ] / [    nudge 10 deg"));
  Serial.println(F(" c        center (90)"));
  Serial.println(F(" s        sweep (any key stops)"));
  Serial.println(F(" ?        this help"));
  Serial.println(F(" -- setting the angles (select the servo with {1}/{2} and move it first) --"));
  Serial.println(F(" save closed  this servo's current angle = its CLOSED angle (saved, survives power-off)"));
  Serial.println(F(" save open    this servo's current angle = its OPEN angle"));
  Serial.println(F(" clear angles forget all saved angles"));
  Serial.println(F(" -- flight / tests --"));
  Serial.println(F(" open         open fairing (TIP then BASE)"));
  Serial.println(F(" close        close fairing (BASE then TIP)"));
  Serial.println(F(" launch       live launch detection test (servos don't move)"));
  Serial.println(F(" apogee       live apogee detection test (opens when detected)"));
  Serial.println(F(" flight       full countdown with the real baro (same as power-on)"));
  Serial.println(F(" sim          full countdown + SIMULATED flight (launch + apogee detection)"));
  Serial.println(F(" sim nolaunch full countdown, rocket never launches (tests the fallback timer)"));
  Serial.println(F(" sim nobaro   simulated flight where the baro dies (tests the launch backup timer)"));
  Serial.println(F(" status       angles, baro, timeline       log   last real flight log"));
  Serial.println(F(" Type anything while a sequence or test is running to stop it."));
}

void handleLine(String s) {
  s.trim();
  s.toLowerCase();
  if (s.length() == 0) return;

  if (s == "open")         { if (anglesSet()) { openFairings(); Serial.println(F("Fairing OPEN")); } else Serial.println(F("Set all 4 angles first (save closed / save open).")); return; }
  if (s == "close")        { if (anglesSet()) { closeFairings(); Serial.println(F("Fairing CLOSED")); } else Serial.println(F("Set all 4 angles first (save closed / save open).")); return; }
  if (s == "launch")       { startTest(MODE_LAUNCH_TEST); return; }
  if (s == "apogee")       { startTest(MODE_APOGEE_TEST); return; }
  if (s == "flight")       { startSequence(SIM_OFF); return; }
  if (s == "sim")          { startSequence(SIM_FLIGHT); return; }
  if (s == "sim nolaunch") { startSequence(SIM_NOLAUNCH); return; }
  if (s == "sim nobaro")   { startSequence(SIM_NOBARO); return; }
  if (s == "save closed" || s == "save open") {
    bool isClosed = (s == "save closed");
    (isClosed ? closedDeg : openDeg)[sel] = angles[sel];
    saveAngles();
    printServoName(sel); Serial.print(isClosed ? F(" CLOSED = ") : F(" OPEN = ")); Serial.print(angles[sel]);
    Serial.println(F(" deg, saved."));
    printAngles();
    if (anglesSet()) Serial.println(F("All 4 set: the countdown now runs automatically at every power-on."));
    return;
  }
  if (s == "clear angles") {
    for (uint8_t i = 0; i < 2; i++) closedDeg[i] = openDeg[i] = -1;
    saveAngles();
    Serial.println(F("All angles cleared."));
    return;
  }
  if (s == "status")       { printStatus(); return; }
  if (s == "log")          { printLog(); return; }

  if (isDigit(s.charAt(0))) { goTo(s.toInt()); return; }
  if (s.charAt(0) == '{') { selectServo(s.substring(1).toInt()); return; }
  switch (s.charAt(0)) {
    case '+': goTo(angles[sel] + 1); break;
    case '-': goTo(angles[sel] - 1); break;
    case ']': goTo(angles[sel] + 10); break;
    case '[': goTo(angles[sel] - 10); break;
    case 'c': goTo(90); break;
    case 's': sweep(); break;
    case '?': printHelp(); break;
    default: Serial.println(F("Unknown command, '?' for help")); break;
  }
}

String line;
uint32_t lastCharMs = 0;

void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);
  randomSeed(analogRead(A0));
  loadAngles();
  baroOk = baroBegin();
#if HAS_SD
  sdOk = SD.begin(BUILTIN_SDCARD);
#endif

  Serial.println();
  Serial.println(F("=== Parachute fairing controller ==="));
  Serial.println(F("NEWEST CODE 12/3"));
  if (!BARO_CONNECTED) Serial.println(F("Barometer OFF in code -- countdown + fallback timer test build"));
  else Serial.println(baroOk ? F("BMP581 OK") : F("BMP581 NOT FOUND -- launch/apogee detection unavailable"));
#if HAS_SD
  Serial.println(sdOk ? F("SD card OK -- each run is logged to FLTnnn.CSV") : F("SD card NOT FOUND -- no SD log"));
#endif
  Serial.print(F("Angles: ")); printAngles();
  if (codeAnglesSet()) Serial.println(F("(angles from final_code.ino -- 'save' only lasts until power-off)"));
  if (BUZZER_PIN != 255) { pinMode(BUZZER_PIN, OUTPUT); digitalWrite(BUZZER_PIN, LOW); }

  if (anglesSet()) {
    startSequence(SIM_OFF);
  } else {
    beep(150);
    Serial.println(F("Angles not all set -> BENCH MODE. Set them with 'save closed' / 'save open'."));
    printHelp();
  }
}

void loop() {
  uint32_t now = millis();
  buzzerUpdate(now);

  if (mode != MODE_BENCH) {
    if (Serial.available()) {
      delay(50);
      while (Serial.available()) Serial.read();
      digitalWrite(LED_BUILTIN, LOW);
      stopBuzzer();
      stamp(); Serial.println(F("STOPPED -> bench mode (servos hold position). '?' for help."));
      if (mode == MODE_FLIGHT) { sdEvent("STOPPED FROM SERIAL"); sdClose(); }
      mode = MODE_BENCH;
      return;
    }
    if (mode == MODE_FLIGHT) { flightUpdate(now); sdUpdate(now); }
    else testUpdate(now);
    return;
  }

#if HAS_SD
  if (descentLogging) {
    if (now - seqStartMs - openMs > SD_DESCENT_LOG_MS) {
      sdEvent("LOG END");
      sdClose();
    } else {
      if ((baroOk || simMode != SIM_OFF) && takeSample(now) && fAlt > maxAlt) maxAlt = fAlt;
      sdUpdate(now);
    }
  }
#endif

  if (logSavePending && now - seqStartMs - openMs >= LOG_SAVE_DELAY_MS) { logSavePending = false; saveLog(); }

  if (locatorOn && now - lastLocatorMs >= LOCATOR_EVERY_MS) { lastLocatorMs = now; beep(200); }

  while (Serial.available()) {
    locatorOn = false;
    char ch = Serial.read();
    lastCharMs = millis();
    if (ch == '\n' || ch == '\r') { handleLine(line); line = ""; }
    else line += ch;
  }
  if (line.length() && millis() - lastCharMs > 100) { handleLine(line); line = ""; }
}
