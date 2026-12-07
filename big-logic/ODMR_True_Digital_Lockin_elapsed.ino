/*
  ODMR timed digital lock-in (Teensy 4.0 + ADF4351 + OPT101)

  RF modulated by ADF4351 R4 RF-output-enable bit; CE stays HIGH during
  acquisition so PLL need not relock at each modulation edge.

  8 samples per modulation cycle at equally spaced phases; multiply
  measured voltage by synchronous SIN and COS references, average across
  cycles. The signed X channel is calibrated to ON-minus-OFF voltage for
  an ideal, instantaneous square-wave response. A sign reversal corresponds
  to OFF-minus-ON ODMR dip contrast.

  NOTE: Square-wave gate contains harmonics, and this sampled demodulator
  is not a narrowband analog sinusoidal lock-in. It computes a digital
  fundamental in-phase and quadrature estimate, with coherent integration.
  Timing, RF switching, detector response must be verified experimentally.

  RF_ENABLED_FOR_TEST=false: no SPI traffic/PLL programming. Acquisition
  proceeds with a virtual reference; measured X/Y are NULL-TEST responses.
  Never interpret virtual frequencies or null-test contrast as ODMR.
  IMPORTANT: Firmware NULL does not prove externally powered ADF4351 modules
  have zero residual emission; physically remove power for true power-off tests.
  Elapsed timestamps mark point acquisition intervals (not individual ADC samples).
*/
#include <Arduino.h>
#include <SPI.h>
#include <math.h>
#include <stdio.h>
#include "structs.h"

// Extend micros() to a monotonic uint64 counter; call at least once each 71 minutes.
uint64_t monotonicUs() {
  static uint32_t last = 0;
  static uint64_t high = 0;
  const uint32_t current = micros();
  if (current < last) high += (1ULL << 32);
  last = current;
  return high | current;
}
uint64_t sweepOriginUs = 0;


// --------------------------- USER SETTINGS -------------------------------
constexpr bool RF_ENABLED_FOR_TEST = true; // FIRST RUN: false control
constexpr uint64_t SWEEP_START_HZ = 2850000000ULL;
constexpr uint64_t SWEEP_STOP_HZ  = 2900000000ULL;
constexpr uint64_t SWEEP_STEP_HZ  = 1000000ULL;
constexpr uint32_t ADF4351_REFERENCE_HZ = 25000000UL;
constexpr uint8_t ADF4351_OUTPUT_POWER = 3;

// 10 Hz modulation, 8 phases: one phase sample every 12.5 ms.
// Settle < half sample slot; independently characterize actual RF gating.
constexpr uint16_t MODULATION_HZ = 10;
constexpr uint8_t PHASES_PER_CYCLE = 8; // do not change
constexpr uint16_t CYCLES_PER_POINT = 4; // 2 seconds / frequency
constexpr uint16_t SAMPLES_PER_PHASE = 4;
constexpr uint32_t ADC_SAMPLE_SPACING_US = 250;
constexpr uint32_t RF_SWITCH_SETTLE_US = 2000;
constexpr uint32_t FREQUENCY_SETTLING_MS = 30;
constexpr bool REPEAT_SWEEP = true;
constexpr uint32_t REPEAT_SWEEP_DELAY_MS = 250;

constexpr uint8_t OPT101_PIN = A0;
constexpr uint8_t ADF4351_LE_PIN = 10;
constexpr uint8_t ADF4351_CE_PIN = 9;
constexpr uint8_t ADF4351_LD_PIN = 8;
// MOSI = 11, SCK = 13
constexpr uint8_t ADC_RESOLUTION_BITS = 12;
constexpr uint16_t ADC_MAX_COUNT = (1U << ADC_RESOLUTION_BITS) - 1U;
constexpr double ADC_REFERENCE_VOLTAGE = 3.3;

static_assert(PHASES_PER_CYCLE == 8, "Eight-phase demodulation expected");
static_assert(MODULATION_HZ > 0 && CYCLES_PER_POINT >= 2, "Invalid acquisition parameters");
static_assert(SAMPLES_PER_PHASE > 0, "Need ADC samples");
static_assert(SWEEP_STEP_HZ > 0, "Sweep step must be nonzero");
static_assert((1000000UL % (MODULATION_HZ * PHASES_PER_CYCLE)) == 0,
              "Choose Hz divisible into 8 phase intervals");
constexpr uint32_t SLOT_US = 1000000UL / (MODULATION_HZ * PHASES_PER_CYCLE);
static_assert(RF_SWITCH_SETTLE_US +
              (SAMPLES_PER_PHASE - 1) * ADC_SAMPLE_SPACING_US < SLOT_US / 2,
              "Sampling too close to modulation edge");

// -------------------------- ADF4351 DRIVER -------------------------------
class ADF4351 {
 public:
  ADF4351(uint8_t lePin, uint8_t cePin, uint8_t ldPin)
      : lePin_(lePin), cePin_(cePin), ldPin_(ldPin),
        spiSettings_(10000000, MSBFIRST, SPI_MODE0) {}

  void begin() {
    pinMode(lePin_, OUTPUT);
    pinMode(cePin_, OUTPUT);
    pinMode(ldPin_, INPUT);
    digitalWrite(lePin_, HIGH);
    digitalWrite(cePin_, LOW);
    SPI.begin();
  }
  // Disable only the RF output; PLL remains powered and locked.
  void setRFOutput(bool enabled) {
    if (enabled) registers_[4] |= (1UL << 5);
    else         registers_[4] &= ~(1UL << 5);
    writeRegister(registers_[4]);
  }
  void shutdown() { digitalWrite(cePin_, LOW); }
  bool isLocked() const { return digitalRead(ldPin_) == HIGH; }

  bool setFrequency(uint64_t requestedFrequencyHz,
                    uint8_t outputPower = ADF4351_OUTPUT_POWER) {
    if (outputPower > 3) outputPower = 3;
    uint8_t rfDividerSelect = 0;
    uint64_t vcoFrequencyHz = requestedFrequencyHz;
    while (vcoFrequencyHz < 2200000000ULL && rfDividerSelect < 6) {
      vcoFrequencyHz *= 2ULL;
      rfDividerSelect++;
    }
    if (vcoFrequencyHz < 2200000000ULL || vcoFrequencyHz > 4400000000ULL)
      return false;

    constexpr uint16_t referenceDivider = 1;
    const uint32_t pfdFrequencyHz = ADF4351_REFERENCE_HZ / referenceDivider;
    constexpr uint16_t defaultModulus = 4095;
    uint64_t integerPart = vcoFrequencyHz / pfdFrequencyHz;
    const uint64_t remainderHz = vcoFrequencyHz % pfdFrequencyHz;
    uint64_t fractionalPart =
        ((remainderHz * defaultModulus) + (pfdFrequencyHz / 2ULL)) / pfdFrequencyHz;
    if (fractionalPart >= defaultModulus) {
      integerPart++;
      fractionalPart = 0;
    }
    if (integerPart < 23 || integerPart > 65535) return false;

    const uint16_t modulus = (fractionalPart == 0) ? 2 : defaultModulus;
    const uint16_t fraction = static_cast<uint16_t>(fractionalPart);
    const bool useEightNinePrescaler = integerPart >= 75;

    registers_[0] = (static_cast<uint32_t>(integerPart) << 15) |
                    (static_cast<uint32_t>(fraction) << 3) | 0x00000000UL;
    constexpr uint16_t phaseValue = 1;
    registers_[1] = (static_cast<uint32_t>(useEightNinePrescaler) << 27) |
                    (static_cast<uint32_t>(phaseValue) << 15) |
                    (static_cast<uint32_t>(modulus) << 3) | 0x00000001UL;
    registers_[2] = (6UL << 26) |
                    (static_cast<uint32_t>(referenceDivider) << 14) |
                    (1UL << 13) | (7UL << 9) | (1UL << 6) | 0x00000002UL;
    registers_[3] = (150UL << 3) | 0x00000003UL;
    constexpr uint8_t bandSelectClockDivider = 200;
    registers_[4] = (1UL << 23) |
                    (static_cast<uint32_t>(rfDividerSelect) << 20) |
                    (static_cast<uint32_t>(bandSelectClockDivider) << 12) |
                    (static_cast<uint32_t>(outputPower) << 3) |
                    0x00000004UL;
    registers_[5] = 0x00580005UL;

    digitalWrite(cePin_, HIGH);
    for (int8_t registerIndex = 5; registerIndex >= 0; registerIndex--)
      writeRegister(registers_[registerIndex]);
    return true;
  }

 private:
  uint8_t lePin_, cePin_, ldPin_;
  SPISettings spiSettings_;
  uint32_t registers_[6] = {0};

  void writeRegister(uint32_t value) {
    SPI.beginTransaction(spiSettings_);
    digitalWrite(lePin_, LOW);
    SPI.transfer(static_cast<uint8_t>((value >> 24) & 0xFF));
    SPI.transfer(static_cast<uint8_t>((value >> 16) & 0xFF));
    SPI.transfer(static_cast<uint8_t>((value >> 8) & 0xFF));
    SPI.transfer(static_cast<uint8_t>(value & 0xFF));
    digitalWrite(lePin_, HIGH);
    SPI.endTransaction();
    delayMicroseconds(10);
  }
};


// ------------------------- ACQUISITION -----------------------------------
ADF4351 microwaveSource(ADF4351_LE_PIN, ADF4351_CE_PIN, ADF4351_LD_PIN);

// Sample at phase-slot centers. Schedule relative to actual cycle start.
// Late samples are detected and the entire frequency point invalidated.
void waitUntil(uint32_t when) {
  while (static_cast<int32_t>(micros() - when) < 0) { /* busy-wait */ }
}


Result latestResult;

void lockInPoint() {
  Result r;
  // Discrete reference: +1 (phase 0..3 MW ON), -1 (4..7 OFF).
  // Denominator converts the fundamental sine projection into ON-OFF volts.
  double gain = 0.0;
  for (uint8_t p = 0; p < PHASES_PER_CYCLE; ++p) {
    double phase = 2.0 * PI * (p + 0.5) / PHASES_PER_CYCLE;
    gain += (p < 4 ? 1.0 : -1.0) * sin(phase);
  }
  // For v = DC + (ON-OFF)/2 * ref, X=(ON-OFF).
  gain /= static_cast<double>(PHASES_PER_CYCLE);

  for (uint16_t cycle = 0; cycle < CYCLES_PER_POINT; ++cycle) {
    const uint32_t start = micros();
    if (RF_ENABLED_FOR_TEST) microwaveSource.setRFOutput(true);
    double sumS = 0, sumC = 0, on = 0, off = 0;

    for (uint8_t p = 0; p < PHASES_PER_CYCLE; ++p) {
      if (p == 4 && RF_ENABLED_FOR_TEST) {
        waitUntil(start + 4UL * SLOT_US);  // exact nominal OFF edge
        microwaveSource.setRFOutput(false);
      }
      const uint32_t target = start + static_cast<uint32_t>(p) * SLOT_US + SLOT_US / 2;
      waitUntil(target);
      // A late start / SPI edge means incorrect actual reference phase.
      uint32_t late = micros() - target;
      if (late > 500UL) r.timingOK = false;
      uint32_t sumADC = 0;
      for (uint16_t k = 0; k < SAMPLES_PER_PHASE; ++k) {
        if (k) delayMicroseconds(ADC_SAMPLE_SPACING_US);
        sumADC += static_cast<uint16_t>(analogRead(OPT101_PIN));
      }
      double v = (static_cast<double>(sumADC) / SAMPLES_PER_PHASE)
               * ADC_REFERENCE_VOLTAGE / ADC_MAX_COUNT;
      const double phase = 2.0 * PI * (p + 0.5) / PHASES_PER_CYCLE;
      sumS += v * sin(phase);
      sumC += v * cos(phase);
      if (p < 4) on += v;
      else off += v;
    }
    // Finish full cycle before starting the next cycle.
    waitUntil(start + 8UL * SLOT_US);
    if (RF_ENABLED_FOR_TEST && !microwaveSource.isLocked()) r.locked = false;
    const double x = 2.0 * (sumS / PHASES_PER_CYCLE) / gain;
    const double y = 2.0 * (sumC / PHASES_PER_CYCLE) / gain;
    r.x.add(x);
    r.y.add(y);
    r.on.add(on / 4.0);
    r.off.add(off / 4.0);
  }
  if (RF_ENABLED_FOR_TEST) microwaveSource.setRFOutput(false);
  latestResult = r;
}

void printUint64(uint64_t v) {
  char buf[21];
  snprintf(buf, sizeof(buf), "%llu", static_cast<unsigned long long>(v));
  Serial.print(buf);
}

void runSweep() {
  sweepOriginUs = monotonicUs();
  Serial.println("SWEEP_START");
  Serial.println("frequency_hz,mode,modulation_hz,cycles,pll_locked,timing_ok,"
                 "elapsed_start_s,elapsed_mid_s,elapsed_end_s,acquisition_duration_s,"
                 "mw_on_voltage_v,mw_off_voltage_v,dc_voltage_v,"
                 "lockin_x_v,lockin_y_v,lockin_magnitude_v,"
                 "lockin_x_sem_v,lockin_y_sem_v,contrast_x_percent,"
                 "difference_on_minus_off_v");
  for (uint64_t hz = SWEEP_START_HZ; hz <= SWEEP_STOP_HZ;) {
    if (RF_ENABLED_FOR_TEST) {
      if (!microwaveSource.setFrequency(hz, ADF4351_OUTPUT_POWER)) {
        Serial.println("ERROR,invalid_frequency");
        break;
      }
      delay(FREQUENCY_SETTLING_MS);
      if (!microwaveSource.isLocked()) {
        Serial.print("WARNING,pll_not_locked,"); printUint64(hz); Serial.println();
      }
    } else {
      delay(FREQUENCY_SETTLING_MS);
    }
    const uint64_t pointStartUs = monotonicUs();
    lockInPoint();
    const Result &a = latestResult;
    const uint64_t pointEndUs = monotonicUs();
    const double elapsedStart = (pointStartUs - sweepOriginUs) * 1e-6;
    const double elapsedEnd = (pointEndUs - sweepOriginUs) * 1e-6;
    const double on = a.on.mean, off = a.off.mean;
    const double dc = 0.5 * (on + off);
    // The X sign is ON-OFF. Positive ODMR fluorescence dip => negative X.
    // contrast_x is positive for a dip: 100*(OFF-ON)/OFF, using synchronous X.
    const double contrast = off > 1e-9 ? -100.0 * a.x.mean / off : NAN;
    printUint64(hz);
    Serial.print(','); Serial.print(RF_ENABLED_FOR_TEST ? "RF" : "NULL");
    Serial.print(','); Serial.print(MODULATION_HZ);
    Serial.print(','); Serial.print(CYCLES_PER_POINT);
    Serial.print(','); Serial.print(RF_ENABLED_FOR_TEST && a.locked ? 1 : 0);
    Serial.print(','); Serial.print(a.timingOK ? 1 : 0);
    Serial.print(','); Serial.print(elapsedStart, 6);
    Serial.print(','); Serial.print((elapsedStart + elapsedEnd) / 2.0, 6);
    Serial.print(','); Serial.print(elapsedEnd, 6);
    Serial.print(','); Serial.print(elapsedEnd - elapsedStart, 6);
    Serial.print(','); Serial.print(on, 9);
    Serial.print(','); Serial.print(off, 9);
    Serial.print(','); Serial.print(dc, 9);
    Serial.print(','); Serial.print(a.x.mean, 9);
    Serial.print(','); Serial.print(a.y.mean, 9);
    Serial.print(','); Serial.print(hypot(a.x.mean, a.y.mean), 9);
    Serial.print(','); Serial.print(a.x.sem(), 9);
    Serial.print(','); Serial.print(a.y.sem(), 9);
    Serial.print(','); Serial.print(contrast, 6);
    Serial.print(','); Serial.println(on - off, 9);
    if (hz > UINT64_MAX - SWEEP_STEP_HZ || SWEEP_STOP_HZ - hz < SWEEP_STEP_HZ) break;
    hz += SWEEP_STEP_HZ;
  }
  if (RF_ENABLED_FOR_TEST) microwaveSource.setRFOutput(false);
  Serial.println("SWEEP_COMPLETE");
}

void setup() {
  Serial.begin(115200);
  const uint32_t beginWait = millis();
  while (!Serial && (millis() - beginWait < 3000)) {}
  pinMode(OPT101_PIN, INPUT);
  analogReadResolution(ADC_RESOLUTION_BITS);
  analogReadAveraging(1);
  if (RF_ENABLED_FOR_TEST) {
    microwaveSource.begin();
  } else {
    pinMode(ADF4351_CE_PIN, OUTPUT);
    digitalWrite(ADF4351_CE_PIN, LOW);
    // Do not drive SPI/LE when synthesizer is unpowered.
    pinMode(ADF4351_LE_PIN, INPUT);
  }
  Serial.println("READY,ODMR_DIGITAL_LOCKIN_V1");
}

void loop() {
  runSweep();
  if (!REPEAT_SWEEP) {
    if (RF_ENABLED_FOR_TEST) microwaveSource.shutdown();
    while (true) delay(1000);
  }
  delay(REPEAT_SWEEP_DELAY_MS);
}
