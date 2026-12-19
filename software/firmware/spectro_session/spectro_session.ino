// Spectrophotometer session sketch (transmission)
// Nano 33 BLE Sense Rev2 + Pimoroni AS7343
//   AS7343 (transmission): 2-5V -> 3.3V, GND -> GND, SDA -> A1, SCL -> A0  (MbedI2C bus)
//   White LED: D3 -> 10 ohm -> LED -> GND                           (10 kHz PWM)
//   UV LED:    +5V (VUSB) -> 100 ohm -> UV LED -> BC547B collector; emitter -> GND;
//              D2 -> 1 kohm -> base                                 (10 kHz PWM)
//
// Commands over Serial (115200), sent by spectro_session.py / led_hysteresis.py:
//   '?'          -> "READY"
//   'a'          -> AUTO-EXPOSE with the blank in place (LEDs at their current brightness):
//                   lowers the gain until the brightest kept channel is below 90 % of full
//                   scale, then sets ASTEP so it reads ~60 000 counts. Replies SETTINGS line.
//   'g'          -> print the SETTINGS line
//   'p<W>,<U>\n' -> set LED brightness in % (e.g. "p100,40\n"); replies "OK,<W>,<U>"
//   'd'          -> DARK scan: LEDs off, white settings + UV settings
//   's'          -> scan: white-LED reading, then UV-LED reading
//   'w' / 'v'    -> white-only / UV-only reading (other channels are NaN)
//   'k<W>,<U>\n' -> HOLD the LEDs on continuously at W / U % between readings (0 = off),
//                   for the warm-up / cool-down test; replies "OK,K,<W>,<U>"
//   'x<P>,<G>,<S>\n' -> set exposure by hand: part P (0 = white, 1 = UV), gain index G
//                   (0 = 0.5x ... 12 = 2048x), ASTEP S; replies SETTINGS
//
// Each scan returns 12 channels in wavelength order:
//   405, 425 nm from the UV-LED reading; 450 ... 855 nm from the white-LED reading.
//   BEGIN / COLS,T_405,...,T_855 / DATA,<12 counts> (NaN = failed or not measured) / END
//
// Why the gain has to change, not just ASTEP/ATIME:
//   Integration = (ATIME+1) x (ASTEP+1) x 2.78 us, and the ADC full scale is also
//   (ATIME+1) x (ASTEP+1), capped at 65535. Below 65535 steps the counts and the ceiling
//   scale together, so a channel that fills every step stays clipped however short the
//   integration. Only gain or light level changes the fill per step; once that is
//   below 1, ASTEP sets the absolute counts (here ~60k under a 65535 ceiling).
//
// SETTINGS,<white gain>,<white ASTEP>,<white full scale>,<white ms>,<white %>,
//          <UV gain>,<UV ASTEP>,<UV full scale>,<UV ms>,<UV %>      (ms = one SMUX step)

#include <Wire.h>
#include <mbed.h>

#define SKETCH_VERSION "spectro_session 2026-12-20 (transmission only)"
#include <SparkFun_AS7343.h>

const int WHITE_PIN = 3;
const int UV_PIN    = 2;
const unsigned long SETTLE_MS = 2;     // let the LED reach full brightness before measuring
const int PWM_PERIOD_US = 100;         // 10 kHz: >1000 PWM cycles in every integration

const uint8_t  ATIME_VALUE   = 99;     // steps = 100 x (ASTEP + 1)
const uint32_t TARGET_COUNTS = 0.95*65536;  // aim for the brightest kept channel of the blank
const float    MAX_FILL      = 0.90;   // counts / steps above this -> lower the gain
const uint16_t PROBE_ASTEP   = 649;    // 100 x 650 = 65 000 steps (~0.18 s) for test shots
const uint32_t MAX_STEPS     = 2500000;// ~7 s per SMUX step, ~21 s per reading
const uint8_t  GAIN_START    = 9;      // AGAIN index: 0 = 0.5x, 1 = 1x ... 9 = 256x ... 12 = 2048x
const uint8_t  GAIN_MAX      = 11;

const uint8_t AS7343_ADDR  = 0x39;
const uint8_t REG_ATIME    = 0x81;
const uint8_t REG_CFG1     = 0xC6;   // AGAIN[4:0]: 0 = 0.5x, 1 = 1x ... 12 = 2048x
const uint8_t REG_ASTEP_L  = 0xD4;
const uint8_t REG_ASTEP_H  = 0xD5;

MbedI2C myWire(A1, A0);   // (SDA, SCL) - transmission sensor
SfeAS7343ArdI2C sensor;   // transmission
mbed::PwmOut whiteLed(digitalPinToPinName(WHITE_PIN));
mbed::PwmOut uvLed(digitalPinToPinName(UV_PIN));

// One LED + its exposure settings. Defaults reproduce the old fixed settings until 'a'.
struct Part {
  const char   *name;
  mbed::PwmOut *led;
  bool          uv;        // which of the 12 output channels belong to this LED
  uint8_t       gainIdx;
  uint16_t      astep;
  float         duty;      // 0..1
};
Part white = {"white", &whiteLed, false, GAIN_START, 19999, 1.0f};
Part uv    = {"UV",    &uvLed,    true,  GAIN_START,   499, 1.0f};
float holdWhite = 0.0f, holdUV = 0.0f;   // LED level kept between readings ('k'); 0 = off
float holdFor(const Part &p) { return p.uv ? holdUV : holdWhite; }

// Library data order (AutoSmux 18):
//  0 FZ_450   1 FY_555   2 FXL_600  3 NIR_855  4 VIS_1  5 FD_1
//  6 F2_425   7 F3_475   8 F4_515   9 F6_640  10 VIS_2 11 FD_2
// 12 F1_405  13 F7_690  14 F8_745  15 F5_550  16 VIS_3 17 FD_3
const uint8_t  N_OUT = 12;
const uint16_t OUT_WL[N_OUT]  = {405, 425, 450, 475, 515, 550, 555, 600, 640, 690, 745, 855};
const uint8_t  OUT_IDX[N_OUT] = { 12,   6,   0,   7,   8,  15,   1,   2,   9,  13,  14,   3};
const bool     OUT_UV[N_OUT]  = {true, true, false, false, false, false,
                                 false, false, false, false, false, false};

uint16_t data[18];
uint16_t outV[N_OUT];
bool     validV[N_OUT];

void halt(const char *what) {
  while (1) { Serial.print("ERROR: "); Serial.println(what); delay(1000); }
}

bool writeRegOn(TwoWire &bus, uint8_t reg, uint8_t val) {
  bus.beginTransmission(AS7343_ADDR);
  bus.write(reg);
  bus.write(val);
  return bus.endTransmission() == 0;
}
bool writeReg(uint8_t reg, uint8_t val) { return writeRegOn(myWire, reg, val); }

// Must only be called while spectral measurement is disabled
bool setAstepOn(TwoWire &bus, uint16_t astep) {
  return writeRegOn(bus, REG_ASTEP_L, astep & 0xFF) && writeRegOn(bus, REG_ASTEP_H, astep >> 8);
}
bool setAstep(uint16_t astep) { return setAstepOn(myWire, astep); }

uint32_t steps(uint16_t astep)    { return (uint32_t)(ATIME_VALUE + 1) * (astep + 1UL); }
uint32_t fullScale(uint16_t astep){ uint32_t s = steps(astep); return s < 65535UL ? s : 65535UL; }
float    gainX(uint8_t idx)       { return 0.5f * (float)(1UL << idx); }

// Integration time of ONE SMUX step, in ms (rounded up)
unsigned long integrationMs(uint16_t astep) {
  return (unsigned long)(((uint64_t)steps(astep) * 278ULL + 99999ULL) / 100000ULL);
}

// 18-channel AutoSmux = 3 integrations per reading; allow 2x margin
unsigned long timeoutMs(uint16_t astep) { return 2UL * 3UL * integrationMs(astep) + 100UL; }

// Apply this part's gain + integration, LED on (unless dark), one fresh reading, LED off.
bool measure(Part &p, bool ledOn) {
  if (!writeReg(REG_CFG1, p.gainIdx)) return false;   // gain, written directly
  if (!setAstep(p.astep)) return false;               // measurement is off here

  p.led->write(ledOn ? p.duty : 0.0f);         // dark readings are always LED-off
  delay(SETTLE_MS);

  sensor.enableSpectralMeasurement();
  unsigned long t0 = millis(), timeout = timeoutMs(p.astep);
  bool ok = true;
  while (!sensor.getSpectralValidStatus()) {
    if (millis() - t0 > timeout) { ok = false; break; }
  }
  if (ok) ok = sensor.readSpectraDataFromSensor();
  sensor.disableSpectralMeasurement();

  p.led->write(holdFor(p));                      // off, unless held on for the thermal test
  if (ok) sensor.getData(data);
  return ok;
}

void keepChannels(const Part &p, bool ok) {
  for (uint8_t i = 0; i < N_OUT; i++) {
    if (OUT_UV[i] != p.uv) continue;
    outV[i] = data[OUT_IDX[i]];
    validV[i] = ok;
  }
}

uint16_t peakKept(const Part &p) {
  uint16_t pk = 0;
  for (uint8_t i = 0; i < N_OUT; i++)
    if (OUT_UV[i] == p.uv && data[OUT_IDX[i]] > pk) pk = data[OUT_IDX[i]];
  return pk;
}

// Find gain + ASTEP so the brightest kept channel of the blank reads ~TARGET_COUNTS.
// Test shots use 65 000 steps, so "fill" = counts / steps is read directly.
bool autoExpose(Part &p) {
  p.gainIdx = GAIN_START;
  for (uint8_t tries = 0; tries < 16; tries++) {
    p.astep = PROBE_ASTEP;
    if (!measure(p, true)) return false;
    uint16_t pk = peakKept(p);
    float fill = pk / (float)steps(PROBE_ASTEP);
    Serial.print("INFO: "); Serial.print(p.name); Serial.print(" test shot, gain ");
    Serial.print(gainX(p.gainIdx), 1); Serial.print("x: peak "); Serial.print(pk);
    Serial.print(" counts ("); Serial.print(fill * 100, 1); Serial.println(" % fill)");

    if (fill > MAX_FILL) {                       // clipped or nearly: lower the gain
      if (p.gainIdx == 0) {
        Serial.print("WARN: "); Serial.print(p.name);
        Serial.println(" still saturated at the lowest gain - dim this LED ('p' command)");
        return true;
      }
      p.gainIdx--;
      continue;
    }
    uint32_t want = pk ? (uint32_t)(TARGET_COUNTS / fill) : MAX_STEPS;
    if (want > MAX_STEPS) {                      // too dim: more gain if that stays unclipped
      if (p.gainIdx < GAIN_MAX && fill * 2 <= MAX_FILL) { p.gainIdx++; continue; }
      want = MAX_STEPS;
      Serial.print("WARN: "); Serial.print(p.name);
      Serial.println(" too dim to reach the target counts within the time limit");
    }
    uint32_t a = (want + (ATIME_VALUE + 1) / 2) / (ATIME_VALUE + 1);
    if (a < 1) a = 1;
    if (a > 65535) a = 65535;
    p.astep = (uint16_t)(a - 1);

    Serial.print("INFO: "); Serial.print(p.name); Serial.print(" -> gain ");
    Serial.print(gainX(p.gainIdx), 1); Serial.print("x, ASTEP "); Serial.print(p.astep);
    Serial.print(", "); Serial.print(integrationMs(p.astep)); Serial.print(" ms/step, expect ~");
    Serial.print((uint32_t)(fill * steps(p.astep) < 65535 ? fill * steps(p.astep) : 65535));
    Serial.println(" counts; confirming...");
    if (!measure(p, true)) return false;
    Serial.print("INFO: "); Serial.print(p.name); Serial.print(" confirmed peak ");
    Serial.print(peakKept(p)); Serial.print(" / full scale "); Serial.println(fullScale(p.astep));
    return true;
  }
  return false;
}

void printPart(const Part &p) {
  Serial.print(","); Serial.print(gainX(p.gainIdx), 1);
  Serial.print(","); Serial.print(p.astep);
  Serial.print(","); Serial.print(fullScale(p.astep));
  Serial.print(","); Serial.print(integrationMs(p.astep));
  Serial.print(","); Serial.print(p.duty * 100, 1);
}

void printSettings() {
  Serial.print("SETTINGS");
  printPart(white);
  printPart(uv);
  Serial.println();
}

void readPart(Part &p, bool dark) {
  Serial.print("INFO: "); Serial.print(dark ? "dark - " : "scan - ");
  Serial.print(p.name); Serial.print(dark ? " settings, LEDs off" : " LED");
  Serial.print(", ~"); Serial.print(3 * integrationMs(p.astep) / 1000.0, 1); Serial.println(" s");

  bool ok = measure(p, !dark);
  keepChannels(p, ok);
}

void printLine(const char *tag, const uint16_t *v, const bool *valid) {
  Serial.print(tag);
  for (uint8_t i = 0; i < N_OUT; i++) {
    Serial.print(",");
    if (valid[i]) Serial.print(v[i]); else Serial.print("NaN");
  }
  Serial.println();
}

// mode: 'd' dark both, 's' both, 'w' white only, 'v' UV only
void runScan(char mode) {
  for (uint8_t i = 0; i < N_OUT; i++) validV[i] = false;
  bool dark = (mode == 'd');
  if (mode != 'v') readPart(white, dark);
  if (mode != 'w') readPart(uv, dark);

  Serial.println("BEGIN");
  Serial.print("COLS");
  for (uint8_t i = 0; i < N_OUT; i++) { Serial.print(",T_"); Serial.print(OUT_WL[i]); }
  Serial.println();
  printLine("DATA", outV, validV);
  Serial.println("END");
}

float clampPct(long v) { return (v < 0 ? 0 : v > 100 ? 100 : v) / 100.0f; }

void setup() {
  whiteLed.period_us(PWM_PERIOD_US);
  uvLed.period_us(PWM_PERIOD_US);
  whiteLed.write(0.0f);
  uvLed.write(0.0f);

  Serial.begin(115200);
  while (!Serial) {}
  myWire.begin();

  if (!sensor.begin(kAS7343Addr, myWire))        halt("sensor not found - check wiring");
  if (!sensor.powerOn())                         halt("power on failed");
  if (!sensor.setAutoSmux(AUTOSMUX_18_CHANNELS)) halt("AutoSmux failed");
  sensor.disableSpectralMeasurement();

  // ATIME has no library function; set it directly while measurement is off
  if (!writeReg(REG_ATIME, ATIME_VALUE)) halt("could not set ATIME");

  Serial.println("INFO: " SKETCH_VERSION);
  Serial.println("INFO: default settings until auto-expose ('a'):");
  printSettings();
  Serial.println("READY");
}

void loop() {
  if (!Serial.available()) return;
  char c = Serial.read();
  switch (c) {
    case '?': Serial.println("READY"); break;
    case 'g': printSettings(); break;
    case 'a': {
      bool ok = autoExpose(white) && autoExpose(uv);
      if (!ok) Serial.println("WARN: auto-expose read failed");
      printSettings();
      break;
    }
    case 'p': {
      white.duty = clampPct(Serial.parseInt());
      uv.duty    = clampPct(Serial.parseInt());
      Serial.print("OK,"); Serial.print(white.duty * 100, 1);
      Serial.print(","); Serial.println(uv.duty * 100, 1);
      break;
    }
    case 'k': {
      holdWhite = clampPct(Serial.parseInt());
      holdUV    = clampPct(Serial.parseInt());
      whiteLed.write(holdWhite);
      uvLed.write(holdUV);
      Serial.print("OK,K,"); Serial.print(holdWhite * 100, 1);
      Serial.print(","); Serial.println(holdUV * 100, 1);
      break;
    }
    case 'x': {
      long part = Serial.parseInt(), g = Serial.parseInt(), a = Serial.parseInt();
      Part &p = (part == 1) ? uv : white;
      p.gainIdx = (uint8_t)(g < 0 ? 0 : g > GAIN_MAX ? GAIN_MAX : g);
      p.astep   = (uint16_t)(a < 0 ? 0 : a > 65534 ? 65534 : a);
      printSettings();
      break;
    }
    case 'd': case 's': case 'w': case 'v': runScan(c); break;
    default: break;   // ignore newlines etc.
  }
}
