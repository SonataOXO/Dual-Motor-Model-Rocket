#include <Wire.h>
#include <EEPROM.h>
#include <Servo.h>
#include <SparkFun_BMP581_Arduino_Library.h>
#if defined(ARDUINO_TEENSY41)
#define HAS_SD 1
#include <SD.h>
#else
#define HAS_SD 0
#endif

const uint32_t SAMPLE_MS = 20;
const float DT_S = SAMPLE_MS / 1000.0;
const float FILTER_ALPHA = 0.25;
const float FILTER_BETA = 0.03;
const float OUTLIER_M = 10.0;
const uint8_t OUTLIER_RESEED = 10;
const uint8_t GROUND_SAMPLES = 25;

const float FLIGHT_LAUNCH_ALT_M = 15.0;
const float FLIGHT_LAUNCH_VEL_MS = 10.0;
const float FLIGHT_LAUNCH_ALT_HIGH_M = 40.0;
const float FLIGHT_APOGEE_VEL_MS = 1.0;
const uint8_t FLIGHT_APOGEE_CONFIRM = 5;

const float SPIKE_M = 0.5;

const uint8_t TIP_PIN = 5, BASE_PIN = 6;
const uint8_t SERVO_PINS[2] = {TIP_PIN, BASE_PIN};
const uint8_t TIP = 0, BASE = 1;
const int ANGLES_EEPROM_ADDR = 600;
const uint16_t ANGLES_MAGIC = 0xA261;
struct SavedAngles { uint16_t magic; int16_t closedDeg[2]; int16_t openDeg[2]; };
const uint8_t SERVO_CYCLES = 5;
const uint32_t SERVO_QUIET_MS = 2000;
const uint32_t SERVO_CYCLE_MS = 4000;

const uint32_t AUTO_WAIT_MS = 10000;
const uint32_t AUTO_START_MS[4] = {10000, 25000, 55000, 180000};
const uint32_t AUTO_FALSE_ALARM_MS = 120000;
const uint32_t AUTO_FLIGHT_MS = 90000;
const uint32_t LOG_FLUSH_MS = 1000;

const float TEST_LAUNCH_ALT_M = 0.6;
const float TEST_LAUNCH_VEL_MS = 0.3;
const float TEST_LAUNCH_ALT_HIGH_M = 2.0;
const uint8_t CONFIRM = 5;
const uint32_t TEST_APOGEE_LOCKOUT_MS = 500;
const float TEST_APOGEE_VEL_MS = 0.2;
const float TEST_APOGEE_VEL_DROP_M = 0.15;
const float TEST_APOGEE_DROP_M = 0.3;
const float NOISE_MULT_LAUNCH = 6.0;
const float NOISE_MULT_VEL_DROP = 4.0;
const float NOISE_MULT_DROP = 6.0;
const float STOPPED_VEL_MS = 0.1;
const uint32_t STOPPED_MS = 500;

enum Test : uint8_t { T_NONE, T_NOISE, T_DRIFT, T_MEASURE, T_FLIGHT, T_APOGEE, T_FALSE_ALARM, T_SERVO };

BMP581 baro;
bool baroOk = false;
uint8_t baroAddr = 0;
float groundPa = 101325.0;
float pressurePa = 0, tempC = 0;
float rawAlt = 0;
float medAlt = 0;
float fAlt = 0, fVel = 0;
float oAlt = 0, oVel = 0;
uint8_t oOutlierRun = 0;
float medBuf[3];
uint8_t medN = 0;
bool spikeNow = false;
uint16_t spikes = 0;
float maxSpike = 0;
uint8_t newTripRun = 0, oldTripRun = 0;
uint16_t newTrips = 0, oldTrips = 0;
float zeroNoiseM = 0;
float launchAltM = 0, velDropM = 0, dropM = 0;
uint8_t outlierRun = 0;
uint32_t lastSampleMs = 0, readErrors = 0;

Test test = T_NONE;
uint32_t testStartMs = 0;
bool streaming = false;
bool autoDecided = false, autoMode = false;
uint8_t autoStep = 0;
uint32_t lastPrintMs = 0;

bool launched = false;
uint8_t launchCount = 0, velCount = 0, dropCount = 0;
uint32_t launchMs = 0, peakMs = 0, stoppedSinceMs = 0;
bool stoppedNoticed = false;
float maxAlt = 0, maxVel = 0, minVel = 0;
bool falseAlarm = false;

Servo servos[2];
int closedDeg[2], openDeg[2];
uint8_t servoStep = 0;

struct Stats {
  uint32_t n; float mean, m2, lo, hi;
  void reset() { n = 0; mean = m2 = 0; lo = 1e9; hi = -1e9; }
  void add(float x) { n++; float d = x - mean; mean += d / n; m2 += d * (x - mean); lo = min(lo, x); hi = max(hi, x); }
  float sd() const { return n > 1 ? sqrt(m2 / (n - 1)) : 0; }
};
Stats sRaw, sAlt, sVel;

#if HAS_SD
bool sdOk = false;
File logFile;
char logName[16] = "";

void logOpen(const char *testName) {
  if (!sdOk) return;
  if (logFile) logFile.close();
  for (int i = 0; i < 1000; i++) {
    snprintf(logName, sizeof(logName), "AUTO%03d.CSV", i);
    if (!SD.exists(logName)) { logFile = SD.open(logName, FILE_WRITE); break; }
  }
  if (!logFile) return;
  logFile.print("# test: "); logFile.println(testName);
  logFile.println("t_s,raw_alt_m,alt_m,vel_ms,old_vel_ms,temp_c,event");
}
void logRow(const char *event) {
  if (!logFile) return;
  char buf[112];
  snprintf(buf, sizeof(buf), "%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%s", (millis() - testStartMs) / 1000.0, rawAlt, fAlt, fVel, oVel, tempC, event);
  logFile.println(buf);
  static uint32_t lastFlush = 0;
  if (millis() - lastFlush >= LOG_FLUSH_MS) { lastFlush = millis(); logFile.flush(); }
}
void logSummary();
void logClose() {
  if (!logFile) return;
  logSummary();
  logFile.close();
  Serial.print(F("SD: saved ")); Serial.println(logName);
}
#else
void logOpen(const char *) {}
void logRow(const char *) {}
void logClose() {}
#endif

void logSummary() {
#if HAS_SD
  char buf[320];
  snprintf(buf, sizeof(buf),
           "# result: readings=%lu read_errors=%lu spikes=%u biggest_spike_m=%.2f fooled_old=%u fooled_new=%u "
           "noise_sd_m=%.3f max_alt_m=%.2f max_vel=%.2f min_vel=%.2f launched=%d false_launch=%d",
           (unsigned long)sRaw.n, (unsigned long)readErrors, spikes, maxSpike, oldTrips, newTrips,
           sRaw.sd(), maxAlt, maxVel, minVel, launched, falseAlarm);
  logFile.println(buf);
#endif
}

bool baroBegin() {
  Wire.begin();
  if (baro.beginI2C(BMP581_I2C_ADDRESS_DEFAULT, Wire) == BMP5_OK) baroAddr = BMP581_I2C_ADDRESS_DEFAULT;
  else if (baro.beginI2C(BMP581_I2C_ADDRESS_SECONDARY, Wire) == BMP5_OK) baroAddr = BMP581_I2C_ADDRESS_SECONDARY;
  else return false;
  bmp5_osr_odr_press_config osr = {BMP5_OVERSAMPLING_1X, BMP5_OVERSAMPLING_4X, 0, 0};
  if (baro.setOSRMultipliers(&osr) != BMP5_OK) return false;
  return baro.setODRFrequency(BMP5_ODR_50_HZ) == BMP5_OK;
}

bool baroRead() {
  bmp5_sensor_data d = {0, 0};
  if (baro.getSensorData(&d) != BMP5_OK) return false;
  if (d.pressure < 30000.0 || d.pressure > 120000.0) return false;
  pressurePa = d.pressure;
  tempC = d.temperature;
  return true;
}

float paToAlt(float pa, float refPa) { return 44330.0 * (1.0 - pow(pa / refPa, 0.190295)); }

float median3(float x) {
  medBuf[0] = medBuf[1]; medBuf[1] = medBuf[2]; medBuf[2] = x;
  if (medN < 3) medN++;
  if (medN < 3) return x;
  float a = medBuf[0], b = medBuf[1], c = medBuf[2];
  return max(min(a, b), min(max(a, b), c));
}

void filterUpdate(float meas, float &alt, float &vel, uint8_t &run) {
  float pred = alt + vel * DT_S;
  float r = meas - pred;
  if (fabs(r) > OUTLIER_M) {
    if (++run < OUTLIER_RESEED) { alt = pred; return; }
    alt = meas; vel = 0; run = 0;
    return;
  }
  run = 0;
  alt = pred + FILTER_ALPHA * r;
  vel += FILTER_BETA * r / DT_S;
}

void tripCheck(float vel, uint8_t &run, uint16_t &trips) {
  if (vel < -FLIGHT_APOGEE_VEL_MS) { if (run < 255) run++; } else run = 0;
  if (run == FLIGHT_APOGEE_CONFIRM) trips++;
}

void resetCounters() {
  spikes = newTrips = oldTrips = 0;
  newTripRun = oldTripRun = 0;
  maxSpike = 0;
}

bool zero() {
  float pa[GROUND_SAMPLES];
  float sum = 0;
  uint8_t n = 0;
  for (uint8_t i = 0; i < GROUND_SAMPLES * 2 && n < GROUND_SAMPLES; i++) {
    if (baroRead()) { pa[n] = pressurePa; sum += pressurePa; n++; }
    delay(SAMPLE_MS);
  }
  if (n < GROUND_SAMPLES) return false;
  groundPa = sum / n;
  Stats s;
  s.reset();
  for (uint8_t i = 0; i < n; i++) s.add(paToAlt(pa[i], groundPa));
  zeroNoiseM = s.sd();
  fAlt = fVel = rawAlt = medAlt = oAlt = oVel = 0;
  outlierRun = oOutlierRun = medN = 0;
  lastSampleMs = millis();
  return true;
}

bool sample(uint32_t now) {
  if (now - lastSampleMs < SAMPLE_MS) return false;
  lastSampleMs = now;
  if (!baroRead()) { readErrors++; fAlt += fVel * DT_S; oAlt += oVel * DT_S; return false; }
  rawAlt = paToAlt(pressurePa, groundPa);
  medAlt = median3(rawAlt);
  float jump = fabs(rawAlt - medAlt);
  spikeNow = jump > SPIKE_M;
  if (spikeNow) { spikes++; if (jump > maxSpike) maxSpike = jump; }
  filterUpdate(medAlt, fAlt, fVel, outlierRun);
  filterUpdate(rawAlt, oAlt, oVel, oOutlierRun);
  tripCheck(fVel, newTripRun, newTrips);
  tripCheck(oVel, oldTripRun, oldTrips);
  return true;
}

float testSec() { return (millis() - testStartMs) / 1000.0; }

void setTestThresholds() {
  launchAltM = max(TEST_LAUNCH_ALT_M, NOISE_MULT_LAUNCH * zeroNoiseM);
  velDropM = max(TEST_APOGEE_VEL_DROP_M, NOISE_MULT_VEL_DROP * zeroNoiseM);
  dropM = max(TEST_APOGEE_DROP_M, NOISE_MULT_DROP * zeroNoiseM);
  Serial.print(F("Sensor noise right now: ")); Serial.print(zeroNoiseM * 100.0, 1); Serial.println(F(" cm"));
  Serial.print(F("Launch = up ")); Serial.print(launchAltM, 2); Serial.print(F(" m while rising, or up "));
  Serial.print(max(TEST_LAUNCH_ALT_HIGH_M, launchAltM * 2), 1); Serial.println(F(" m"));
  Serial.print(F("Apogee = going down after dropping ")); Serial.print(velDropM, 2);
  Serial.print(F(" m, or ")); Serial.print(dropM, 2); Serial.println(F(" m below the top"));
}

void stamp() { Serial.print(F("+")); Serial.print(testSec(), 2); Serial.print(F("s  ")); }

void printReadout() {
  Serial.print(F("alt ")); Serial.print(fAlt, 2);
  Serial.print(F(" m  (raw ")); Serial.print(rawAlt, 2);
  Serial.print(F(")  speed ")); Serial.print(fVel, 2);
  Serial.print(F(" m/s  temp ")); Serial.print(tempC, 1); Serial.println(F(" C"));
}

bool startTest(Test t, const char *name) {
  if (!baroOk) { Serial.println(F("No BMP581 -- check wiring, then reset.")); return false; }
  Serial.println(F("Zeroing, hold still..."));
  if (!zero()) { Serial.println(F("Zero failed: too many bad readings.")); return false; }
  sRaw.reset(); sAlt.reset(); sVel.reset();
  resetCounters();
  servoStep = 0;
  launched = stoppedNoticed = falseAlarm = false;
  launchCount = velCount = dropCount = 0;
  maxAlt = maxVel = minVel = 0;
  stoppedSinceMs = 0;
  readErrors = 0;
  test = t;
  testStartMs = millis();
  lastPrintMs = testStartMs;
  logOpen(name);
  return true;
}

bool loadAngles() {
  SavedAngles a;
  EEPROM.get(ANGLES_EEPROM_ADDR, a);
  if (a.magic != ANGLES_MAGIC) return false;
  for (uint8_t i = 0; i < 2; i++) {
    closedDeg[i] = a.closedDeg[i]; openDeg[i] = a.openDeg[i];
    if (closedDeg[i] < 0 || closedDeg[i] > 180 || openDeg[i] < 0 || openDeg[i] > 180) return false;
  }
  return true;
}

void writeServo(uint8_t i, int deg) {
  if (!servos[i].attached()) servos[i].attach(SERVO_PINS[i]);
  servos[i].write(deg);
}

const uint16_t SERVO_STEP_OFFSET_MS[4] = {0, 500, 2000, 2500};

void servoTestStep(uint32_t t) {
  if (servoStep >= SERVO_CYCLES * 4) return;
  uint32_t due = SERVO_QUIET_MS + (servoStep / 4) * SERVO_CYCLE_MS + SERVO_STEP_OFFSET_MS[servoStep % 4];
  if (t < due) return;
  const char *ev = "";
  switch (servoStep % 4) {
    case 0: writeServo(TIP, openDeg[TIP]); ev = "TIP OPEN";
            stamp(); Serial.print(F("cycle ")); Serial.print(servoStep / 4 + 1); Serial.print(F("/")); Serial.println(SERVO_CYCLES);
            break;
    case 1: writeServo(BASE, openDeg[BASE]); ev = "BASE OPEN"; break;
    case 2: writeServo(BASE, closedDeg[BASE]); ev = "BASE CLOSE"; break;
    case 3: writeServo(TIP, closedDeg[TIP]); ev = "TIP CLOSE"; break;
  }
  logRow(ev);
  servoStep++;
}

void printSpikeReport(bool showTrips = true) {
  Serial.print(F("Spikes (one reading off by > ")); Serial.print(SPIKE_M, 1); Serial.print(F(" m): "));
  Serial.print(spikes);
  if (spikes) { Serial.print(F("   biggest ")); Serial.print(maxSpike, 2); Serial.print(F(" m")); }
  Serial.println();
  if (!showTrips) return;
  Serial.print(F("Flight apogee check fooled (down > 1 m/s x5): "));
  Serial.print(oldTrips); Serial.print(F("x without the spike filter, "));
  Serial.print(newTrips); Serial.println(F("x with it"));
}

void endTest() {
  if (test == T_SERVO && servos[TIP].attached()) {
    writeServo(BASE, closedDeg[BASE]);
    delay(500);
    writeServo(TIP, closedDeg[TIP]);
  }
  test = T_NONE;
  digitalWrite(LED_BUILTIN, LOW);
  logClose();
}

void printStatsLine(const __FlashStringHelper *label, const Stats &s, uint8_t digits) {
  Serial.print(label);
  Serial.print(F(" std dev ")); Serial.print(s.sd(), digits);
  Serial.print(F("   min ")); Serial.print(s.lo, digits);
  Serial.print(F("   max ")); Serial.println(s.hi, digits);
}

void finishNoise() {
  Serial.println(F("--- NOISE RESULT (10 s, held still) ---"));
  Serial.print(F("Readings: ")); Serial.print(sRaw.n); Serial.print(F(" good, ")); Serial.print(readErrors); Serial.println(F(" failed"));
  printStatsLine(F("Raw altitude (m)     :"), sRaw, 3);
  printStatsLine(F("Filtered altitude (m):"), sAlt, 3);
  printStatsLine(F("Speed (m/s)          :"), sVel, 3);
  float raw = sRaw.sd();
  Serial.print(F("Verdict: "));
  if (readErrors > sRaw.n / 20) Serial.println(F("MANY FAILED READINGS -- check wiring / solder joints."));
  else if (raw < 0.10) Serial.println(F("EXCELLENT -- launch needs 15 m, so this is far below anything that matters."));
  else if (raw < 0.30) Serial.println(F("GOOD -- fine for flight."));
  else if (raw < 1.0) Serial.println(F("OK but noisy -- check for air drafts or a loose sensor."));
  else Serial.println(F("TOO NOISY -- something is wrong (wiring, power, or air blowing on it)."));
  Serial.print(F("Speed noise vs flight launch threshold: ")); Serial.print(max(fabs(sVel.lo), fabs(sVel.hi)), 2);
  Serial.println(F(" m/s peak vs 10 m/s needed."));
  printSpikeReport();
}

void finishDrift() {
  Serial.println(F("--- DRIFT RESULT (60 s, held still) ---"));
  Serial.print(F("Zero moved by ")); Serial.print(fAlt, 2); Serial.println(F(" m in 60 s"));
  Serial.print(F("Over the 8 s launch window that's about ")); Serial.print(fabs(fAlt) * 8.0 / 60.0, 2);
  Serial.println(F(" m -- launch needs 15 m, so anything under ~1 m is no problem."));
  printSpikeReport();
}

void finishFalseAlarm() {
  Serial.println(F("--- FALSE-ALARM RESULT (real flight thresholds) ---"));
  Serial.print(F("Highest  : ")); Serial.print(maxAlt, 2); Serial.println(F(" m   (launch needs 15 m while climbing, or 40 m)"));
  Serial.print(F("Fastest up: ")); Serial.print(maxVel, 2); Serial.println(F(" m/s (launch needs 10 m/s)"));
  Serial.print(F("Fastest down: ")); Serial.print(minVel, 2); Serial.println(F(" m/s"));
  Serial.println(falseAlarm ? F("RESULT: FAIL -- a false launch would have triggered. Check the CSV.")
                            : F("RESULT: PASS -- no false launch."));
  printSpikeReport(false);
}

void finishServo() {
  Serial.println(F("--- SERVO DISTURBANCE RESULT ---"));
  Serial.print(F("Readings: ")); Serial.print(sRaw.n); Serial.print(F(" good, ")); Serial.print(readErrors); Serial.println(F(" failed"));
  printStatsLine(F("Raw altitude (m):"), sRaw, 3);
  printStatsLine(F("Speed (m/s)     :"), sVel, 3);
  printSpikeReport();
  if (readErrors > 0) Serial.println(F("Failed reads while servos move -> likely ELECTRICAL (power dip / wiring)."));
  if (newTrips) Serial.println(F("RESULT: FAIL -- servo moves still fool the apogee check. Check the CSV."));
  else if (spikes || oldTrips) Serial.println(F("RESULT: PASS with the spike filter (spikes seen, check the CSV)."));
  else Serial.println(F("RESULT: PASS -- servo moves don't disturb the barometer."));
}

void runTest(uint32_t now) {
  if (!sample(now)) return;
  sRaw.add(rawAlt); sAlt.add(fAlt); sVel.add(fVel);
  logRow(spikeNow ? "SPIKE" : "");

  switch (test) {
    case T_NOISE:
      if (now - testStartMs >= 10000) { finishNoise(); endTest(); }
      return;

    case T_DRIFT:
      if (now - lastPrintMs >= 10000) { lastPrintMs = now; stamp(); Serial.print(F("zero has moved ")); Serial.print(fAlt, 2); Serial.println(F(" m")); }
      if (now - testStartMs >= 60000) { finishDrift(); endTest(); }
      return;

    case T_MEASURE:
      if (now - testStartMs >= 2000) {
        Serial.print(F("Height above the zero point: ")); Serial.print(sRaw.mean, 2);
        Serial.print(F(" m = ")); Serial.print(sRaw.mean * 39.37, 1);
        Serial.print(F(" in  (+/- ")); Serial.print(sRaw.sd() * 39.37, 1); Serial.println(F(" in)"));
        logRow("MEASURE END");
        endTest();
      }
      return;

    case T_SERVO: {
      uint32_t t = now - testStartMs;
      servoTestStep(t);
      if (t >= 2 * SERVO_QUIET_MS + SERVO_CYCLES * SERVO_CYCLE_MS) { finishServo(); endTest(); }
      return;
    }

    case T_FALSE_ALARM: {
      if (fAlt > maxAlt) maxAlt = fAlt;
      if (fVel > maxVel) maxVel = fVel;
      if (fVel < minVel) minVel = fVel;
      bool cond = (fAlt > FLIGHT_LAUNCH_ALT_M && fVel > FLIGHT_LAUNCH_VEL_MS) || fAlt > FLIGHT_LAUNCH_ALT_HIGH_M;
      launchCount = cond ? launchCount + 1 : 0;
      if (launchCount >= CONFIRM && !falseAlarm) {
        falseAlarm = true;
        stamp(); Serial.println(F("!!! REAL LAUNCH DETECTION TRIGGERED !!!"));
        logRow("FALSE LAUNCH");
      }
      if (now - lastPrintMs >= 1000) {
        lastPrintMs = now; stamp(); printReadout();
      }
      if (autoMode && now - testStartMs >= AUTO_FALSE_ALARM_MS) { finishFalseAlarm(); endTest(); }
      return;
    }

    case T_FLIGHT:
    case T_APOGEE:
      break;

    default:
      return;
  }

  if (autoMode && now - testStartMs >= AUTO_FLIGHT_MS) {
    stamp(); Serial.println(launched ? F("Time up: launch seen, no apogee.") : F("Time up: no launch seen."));
    logRow("TIME UP");
    endTest();
    return;
  }
  if (!launched) {
    bool cond = (fAlt > launchAltM && fVel > TEST_LAUNCH_VEL_MS) || fAlt > max(TEST_LAUNCH_ALT_HIGH_M, launchAltM * 2);
    launchCount = cond ? launchCount + 1 : 0;
    if (launchCount >= CONFIRM) {
      launched = true;
      launchMs = peakMs = now;
      maxAlt = fAlt;
      digitalWrite(LED_BUILTIN, HIGH);
      stamp(); Serial.print(F("*** LAUNCH DETECTED  up ")); Serial.print(fAlt, 2);
      Serial.print(F(" m, rising ")); Serial.print(fVel, 2); Serial.println(F(" m/s"));
      Serial.println(F("    Now stop, then lower it / walk back down for apogee."));
      logRow("LAUNCH");
    }
  } else {
    if (fAlt > maxAlt) { maxAlt = fAlt; peakMs = now; }
    if (fVel > maxVel) maxVel = fVel;

    if (fabs(fVel) < STOPPED_VEL_MS && maxAlt > dropM) {
      if (!stoppedSinceMs) stoppedSinceMs = now;
      if (!stoppedNoticed && now - stoppedSinceMs >= STOPPED_MS) {
        stoppedNoticed = true;
        stamp(); Serial.print(F("    stopped climbing at ")); Serial.print(fAlt, 2);
        Serial.println(F(" m (speed ~0). Flight code waits until it's clearly going DOWN."));
        logRow("STOPPED");
      }
    } else {
      stoppedSinceMs = 0;
    }

    if (now - launchMs >= TEST_APOGEE_LOCKOUT_MS) {
      velCount = (fVel < -TEST_APOGEE_VEL_MS && maxAlt - fAlt >= velDropM) ? velCount + 1 : 0;
      dropCount = (maxAlt - fAlt >= dropM) ? dropCount + 1 : 0;
      if (velCount >= CONFIRM || dropCount >= CONFIRM) {
        stamp(); Serial.print(F("*** APOGEE DETECTED by "));
        Serial.println(velCount >= CONFIRM ? F("speed (going down)") : F("altitude drop"));
        Serial.println(F("--- TEST FLIGHT RESULT ---"));
        Serial.print(F("Highest point      : ")); Serial.print(maxAlt, 2); Serial.println(F(" m"));
        Serial.print(F("Fastest climb      : ")); Serial.print(maxVel, 2); Serial.println(F(" m/s"));
        Serial.print(F("Launch -> peak     : ")); Serial.print((peakMs - launchMs) / 1000.0, 2); Serial.println(F(" s"));
        Serial.print(F("Peak -> detection  : ")); Serial.print((now - peakMs) / 1000.0, 2);
        Serial.println(F(" s  (includes any time you paused at the top)"));
        logRow("APOGEE");
        endTest();
        return;
      }
    }
  }

  if (now - lastPrintMs >= 200) { lastPrintMs = now; stamp(); printReadout(); }
}

void printHelp() {
  Serial.println(F("--- Barometer test ---"));
  Serial.println(F(" z  zero altitude here            s  live readout on/off"));
  Serial.println(F(" i  sensor info                   m  measure height vs zero (tape-measure check)"));
  Serial.println(F(" v  SERVO DISTURBANCE: fairing opens/closes 5x, watching for spikes (hands clear!)"));
  Serial.println(F(" n  NOISE test (hold still 10 s)  d  DRIFT test (hold still 60 s)"));
  Serial.println(F(" t  TEST FLIGHT, very sensitive: lift it up ~1 m (or climb stairs) = launch,"));
  Serial.println(F("    then lower it / walk down = apogee"));
  Serial.println(F(" a  APOGEE only (starts as if launched): lift, then lower"));
  Serial.println(F(" f  FALSE-ALARM test with REAL thresholds: carry, run, shake -- must never trigger"));
  Serial.println(F(" ?  help.   Type anything during a test to stop it."));
}

void printInfo() {
  if (!baroOk) { Serial.println(F("No BMP581 found.")); return; }
  Serial.println(F("--- Sensor info ---"));
  Serial.print(F("I2C address   : 0x")); Serial.println(baroAddr, HEX);
  Serial.print(F("Pressure      : ")); Serial.print(pressurePa / 100.0, 2); Serial.println(F(" hPa"));
  Serial.print(F("Temperature   : ")); Serial.print(tempC, 1); Serial.println(F(" C"));
  Serial.print(F("Altitude (ASL): ")); Serial.print(paToAlt(pressurePa, 101325.0), 1);
  Serial.println(F(" m  (rough: assumes standard sea-level pressure; weather shifts it)"));
  Serial.print(F("Above zero    : ")); Serial.print(fAlt, 2); Serial.println(F(" m"));
  Serial.print(F("Failed reads  : ")); Serial.println(readErrors);
}

void handleKey(char k) {
  switch (k) {
    case 'z': if (zero()) Serial.println(F("Zeroed: this height is now 0 m.")); else Serial.println(F("Zero failed.")); break;
    case 's': streaming = !streaming; Serial.println(streaming ? F("Live readout ON") : F("Live readout OFF")); break;
    case 'i': printInfo(); break;
    case 'n':
      if (startTest(T_NOISE, "noise")) Serial.println(F("=== NOISE TEST: keep it perfectly still for 10 s ==="));
      break;
    case 'd':
      if (startTest(T_DRIFT, "drift")) Serial.println(F("=== DRIFT TEST: keep it still for 60 s ==="));
      break;
    case 'm':
      if (!baroOk) { Serial.println(F("No BMP581.")); break; }
      sRaw.reset(); sAlt.reset(); sVel.reset();
      resetCounters();
      test = T_MEASURE; testStartMs = millis();
      logOpen("measure");
      Serial.println(F("Measuring for 2 s, hold still..."));
      break;
    case 'v':
      if (!loadAngles()) {
        Serial.println(F("No servo angles saved on this board. Load final_code, set the angles,"));
        Serial.println(F("type 'save closed' and 'save open', then load this test again."));
        break;
      }
      if (startTest(T_SERVO, "servo disturbance")) {
        Serial.println(F("=== SERVO DISTURBANCE TEST: don't touch it. Fairing opens/closes 5 times (~24 s). ==="));
      }
      break;
    case 't':
      if (startTest(T_FLIGHT, "test flight")) {
        Serial.println(F("=== TEST FLIGHT (sensitive) ==="));
        setTestThresholds();
        Serial.println(F("Lift it overhead or climb stairs, stop at the top, then come back down."));
      }
      break;
    case 'a':
      if (startTest(T_APOGEE, "apogee")) {
        launched = true;
        launchMs = peakMs = millis();
        digitalWrite(LED_BUILTIN, HIGH);
        Serial.println(F("=== APOGEE TEST (sensitive): treated as launched now. Lift it, then lower it. ==="));
        setTestThresholds();
      }
      break;
    case 'f':
      if (startTest(T_FALSE_ALARM, "false alarm")) {
        Serial.println(F("=== FALSE-ALARM TEST (real flight thresholds) ==="));
        Serial.println(F("Carry it, run with it, shake it. Type anything to stop and see the result."));
      }
      break;
    case '?': printHelp(); break;
    default: Serial.println(F("Unknown command, '?' for help")); break;
  }
}

bool autoUpdate(uint32_t now) {
  if (!autoDecided) {
    if (Serial.available()) { autoDecided = true; Serial.println(F("Auto mode cancelled -- manual commands.")); return false; }
    if (now < AUTO_WAIT_MS) return false;
    autoDecided = autoMode = true;
    Serial.println(F("=== AUTO MODE: running all tests by itself (schedule at the top of the code) ==="));
  }
  if (!autoMode || test != T_NONE) return false;
  if (autoStep >= 4) {
    autoMode = false;
    Serial.println(F("=== AUTO MODE DONE -- switch off and pull the SD card ==="));
    return false;
  }
  if (now < AUTO_START_MS[autoStep]) return false;
  switch (autoStep++) {
    case 0: Serial.println(F("AUTO 1/4: noise (keep still)")); startTest(T_NOISE, "auto noise"); break;
    case 1:
      if (loadAngles()) { Serial.println(F("AUTO 2/4: servo disturbance")); startTest(T_SERVO, "auto servo disturbance"); }
      else Serial.println(F("AUTO 2/4: skipped -- no servo angles saved on this board"));
      break;
    case 2: Serial.println(F("AUTO 3/4: false alarm (carry / run / shake)")); startTest(T_FALSE_ALARM, "auto false alarm"); break;
    case 3:
      Serial.println(F("AUTO 4/4: test flight (lift / stairs, then down)"));
      if (startTest(T_FLIGHT, "auto test flight")) setTestThresholds();
      break;
  }
  return true;
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);
  baroOk = baroBegin();
#if HAS_SD
  sdOk = SD.begin(BUILTIN_SDCARD);
#endif
  Serial.println();
  Serial.println(F("=== BMP581 barometer AUTO test (assembled rocket) ==="));
  if (baroOk) {
    Serial.print(F("BMP581 found at 0x")); Serial.println(baroAddr, HEX);
    zero();
  } else {
    Serial.println(F("BMP581 NOT FOUND. Teensy: SDA 18, SCL 19, 3.3V, GND. Uno: A4/A5 via level shifter."));
  }
#if HAS_SD
  Serial.println(sdOk ? F("SD card OK -- tests are logged to AUTOnnn.CSV") : F("No SD card -- tests won't be logged"));
#endif
  printHelp();
  Serial.println(F("AUTO MODE starts in 10 s -- type anything to stay in manual mode."));
}

void loop() {
  uint32_t now = millis();
  if (autoUpdate(now)) return;

  if (test != T_NONE) {
    if (Serial.available()) {
      delay(50);
      while (Serial.available()) Serial.read();
      if (autoMode) { autoMode = false; Serial.println(F("Auto mode cancelled.")); }
      Serial.println(F("Stopped."));
      if (test == T_FALSE_ALARM) finishFalseAlarm();
      endTest();
      return;
    }
    runTest(now);
    return;
  }

  if (baroOk && sample(now) && streaming && now - lastPrintMs >= 200) {
    lastPrintMs = now;
    printReadout();
  }

  while (Serial.available()) {
    char k = Serial.read();
    if (k == '\n' || k == '\r' || k == ' ') continue;
    handleKey(tolower(k));
  }
}
