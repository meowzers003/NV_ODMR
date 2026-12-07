/*
  Simpler acquisition logic, frequency v.s fluorescence 
  -> in hopes of running before drift effects catch on
*/
#include <Arduino.h>
#include <SPI.h>
#include <math.h>
#include <stdio.h>

constexpr uint64_t SWEEP_START_HZ = 2850000000ULL;
constexpr uint64_t SWEEP_STOP_HZ  = 2900000000ULL;
constexpr uint64_t SWEEP_STEP_HZ  = 250000ULL;
constexpr uint32_t ADF4351_REFERENCE_HZ = 25000000UL;
constexpr uint8_t ADF4351_OUTPUT_POWER = 3;  // max ADF register setting; not calibrated dBm
constexpr uint8_t OPT101_PIN = A0;
constexpr uint8_t ADF4351_LE_PIN = 10;
constexpr uint8_t ADF4351_CE_PIN = 9;
constexpr uint8_t ADF4351_LD_PIN = 8;
// Hardware SPI: Teensy MOSI=11, SCK=13. Common ground required.
constexpr uint8_t ADC_RESOLUTION_BITS = 12;
constexpr uint16_t ADC_MAX_COUNT = (1U << ADC_RESOLUTION_BITS) - 1U;
constexpr float ADC_REFERENCE_VOLTAGE = 3.3f;
constexpr uint16_t ADC_SAMPLES_PER_POINT = 100;
constexpr uint32_t ADC_SPACING_US = 50;
constexpr uint16_t FREQUENCY_SETTLING_MS = 10;
constexpr uint16_t LOCK_EXTRA_WAIT_MS = 20;
static_assert(SWEEP_STEP_HZ > 0 && SWEEP_START_HZ <= SWEEP_STOP_HZ, "Bad sweep");

class ADF4351 {
 public:
  ADF4351(uint8_t le, uint8_t ce, uint8_t ld)
    : le_(le), ce_(ce), ld_(ld), spi_(10000000, MSBFIRST, SPI_MODE0) {}
  void begin() {
    pinMode(le_, OUTPUT); pinMode(ce_, OUTPUT); pinMode(ld_, INPUT);
    digitalWrite(le_, HIGH); digitalWrite(ce_, LOW); SPI.begin();
  }
  bool isLocked() const { return digitalRead(ld_) == HIGH; }
  void shutdown() { digitalWrite(ce_, LOW); }
  void setRFOutput(bool enabled) {
    if (enabled) regs_[4] |= (1UL << 5);
    else regs_[4] &= ~(1UL << 5);
    writeRegister(regs_[4]);
  }
  bool setFrequency(uint64_t requestedHz, uint8_t outputPower = ADF4351_OUTPUT_POWER) {
    if (outputPower > 3) outputPower = 3;
    uint8_t rfDividerSelect = 0;
    uint64_t vcoHz = requestedHz;
    while (vcoHz < 2200000000ULL && rfDividerSelect < 6) {
      vcoHz *= 2ULL;
      rfDividerSelect++;
    }
    if (vcoHz < 2200000000ULL || vcoHz > 4400000000ULL) return false;
    constexpr uint16_t referenceDivider = 1;
    const uint32_t pfdHz = ADF4351_REFERENCE_HZ / referenceDivider;
    constexpr uint16_t defaultMod = 4095;
    uint64_t integer = vcoHz / pfdHz;
    const uint64_t remainder = vcoHz % pfdHz;
    uint64_t frac = (remainder * defaultMod + pfdHz / 2ULL) / pfdHz;
    if (frac >= defaultMod) { integer++; frac = 0; }
    if (integer < 23 || integer > 65535) return false;
    const uint16_t modulus = (frac == 0) ? 2 : defaultMod;
    const bool prescaler89 = integer >= 75;
    regs_[0] = (static_cast<uint32_t>(integer) << 15) |
               (static_cast<uint32_t>(frac) << 3) | 0x00000000UL;
    regs_[1] = (static_cast<uint32_t>(prescaler89) << 27) |
               (1UL << 15) | (static_cast<uint32_t>(modulus) << 3) | 0x00000001UL;
    regs_[2] = (6UL << 26) | (static_cast<uint32_t>(referenceDivider) << 14) |
               (1UL << 13) | (7UL << 9) | (1UL << 6) | 0x00000002UL;
    regs_[3] = (150UL << 3) | 0x00000003UL;
    constexpr uint8_t bandSelectClockDivider = 200;
    regs_[4] = (1UL << 23) | (static_cast<uint32_t>(rfDividerSelect) << 20) |
               (static_cast<uint32_t>(bandSelectClockDivider) << 12) |
               (static_cast<uint32_t>(outputPower) << 3) | 0x00000004UL;
    // Original firmware builds R4 with RF output disabled: enable it explicitly below.
    regs_[5] = 0x00580005UL;
    digitalWrite(ce_, HIGH);
    for (int8_t idx = 5; idx >= 0; --idx) writeRegister(regs_[idx]);
    setRFOutput(true);  // Critical: keeps ADF output ON through acquisitions.
    return true;
  }
 private:
  uint8_t le_, ce_, ld_;
  SPISettings spi_;
  uint32_t regs_[6] = {};
  void writeRegister(uint32_t v) {
    SPI.beginTransaction(spi_);
    digitalWrite(le_, LOW);
    SPI.transfer(static_cast<uint8_t>((v >> 24) & 0xff));
    SPI.transfer(static_cast<uint8_t>((v >> 16) & 0xff));
    SPI.transfer(static_cast<uint8_t>((v >> 8) & 0xff));
    SPI.transfer(static_cast<uint8_t>(v & 0xff));
    digitalWrite(le_, HIGH);
    SPI.endTransaction();
    delayMicroseconds(10);
  }
};

ADF4351 rf(ADF4351_LE_PIN, ADF4351_CE_PIN, ADF4351_LD_PIN);

void printFrequency(uint64_t value) {
  char buffer[24];
  snprintf(buffer, sizeof(buffer), "%llu", static_cast<unsigned long long>(value));
  Serial.print(buffer);
}

void runSweep() {
  Serial.println("SWEEP_START");
  Serial.println("frequency_hz,pll_locked,valid,adc_mean_counts,voltage_v,adc_sd_counts,elapsed_s,samples");
  const uint32_t t0 = millis();
  bool anyConfigured = false;
  for (uint64_t hz = SWEEP_START_HZ; hz <= SWEEP_STOP_HZ; hz += SWEEP_STEP_HZ) {
    if (!rf.setFrequency(hz)) {
      Serial.print("ERROR,invalid_frequency,"); printFrequency(hz); Serial.println();
      break;
    }
    anyConfigured = true;
    delay(FREQUENCY_SETTLING_MS);
    bool locked = rf.isLocked();
    if (!locked) {
      delay(LOCK_EXTRA_WAIT_MS);
      locked = rf.isLocked();
    }
    double mean = NAN;
    double stddev = NAN;
    double volts = NAN;
    bool valid = false;
    if (locked) {
      // Welford accumulation; stays within bounds even with large sample counts.
      double m = 0.0, m2 = 0.0;
      for (uint16_t j = 0; j < ADC_SAMPLES_PER_POINT; ++j) {
        uint32_t nextAt = micros() + ADC_SPACING_US;
        const uint16_t sample = analogRead(OPT101_PIN);
        const double delta = sample - m;
        m += delta / (j + 1);
        m2 += delta * (sample - m);
        if (j + 1 < ADC_SAMPLES_PER_POINT) {
          while (static_cast<int32_t>(micros() - nextAt) < 0) {}
        }
      }
      mean = m;
      stddev = sqrt(m2 / (ADC_SAMPLES_PER_POINT - 1));
      volts = mean * ADC_REFERENCE_VOLTAGE / ADC_MAX_COUNT;
      // Reject measurements if synthesizer loses lock during acquisition.
      valid = rf.isLocked();
      if (!valid) { mean = NAN; stddev = NAN; volts = NAN; }
    }
    printFrequency(hz); Serial.print(',');
    Serial.print(locked && valid ? 1 : 0); Serial.print(',');
    Serial.print(valid ? 1 : 0); Serial.print(',');
    Serial.print(mean, 5); Serial.print(',');
    Serial.print(volts, 8); Serial.print(',');
    Serial.print(stddev, 5); Serial.print(',');
    Serial.print((millis() - t0) * 0.001, 3); Serial.print(',');
    Serial.println(valid ? ADC_SAMPLES_PER_POINT : 0);
    if (SWEEP_STOP_HZ - hz < SWEEP_STEP_HZ) break;
  }
  if (anyConfigured) rf.setRFOutput(false);
  rf.shutdown();
  Serial.println("SWEEP_COMPLETE");
  Serial.println("READY,ODMR_PAPER_CW_V1");
}

void setup() {
  Serial.begin(115200);
  pinMode(OPT101_PIN, INPUT);
  analogReadResolution(ADC_RESOLUTION_BITS);
  analogReadAveraging(1);
  rf.begin();
  // USB serial can connect after board startup; READY is repeated periodically below.
  Serial.println("READY,ODMR_PAPER_CW_V1");
}

void loop() {
  static uint32_t lastReadyMs = 0;
  if (Serial.available()) {
    String command = Serial.readStringUntil('\n');
    command.trim();
    if (command.equalsIgnoreCase("START")) runSweep();
    else if (command.equalsIgnoreCase("PING")) Serial.println("READY,ODMR_PAPER_CW_V1");
    else if (command.length()) Serial.println("ERROR,unknown_command");
  }
  if (millis() - lastReadyMs >= 1000) {
    Serial.println("READY,ODMR_PAPER_CW_V1");
    lastReadyMs = millis();
  }
}
