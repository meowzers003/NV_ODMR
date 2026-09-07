/*
  Teensy 4.0 + ADF4351 + OPT101 ODMR sweep

  Serial output:
      SWEEP_START
      frequency_hz,fluorescence_percent,opt101_voltage_v,opt101_adc,pll_locked
      2800000000,99.983421,1.625381,2017.2500,1
      ...
      SWEEP_COMPLETE

  The Python program:
    1. Reads this serial stream.
    2. Displays a live frequency-versus-fluorescence plot.
    3. Saves the complete data to a local CSV file.
*/

#include <Arduino.h>
#include <SPI.h>

// ============================================================================
// USER-ADJUSTABLE SETTINGS
// ============================================================================

// Microwave sweep.
constexpr uint64_t SWEEP_START_HZ = 2800000000ULL;
constexpr uint64_t SWEEP_STOP_HZ  = 2950000000ULL;
constexpr uint64_t SWEEP_STEP_HZ  = 1000000ULL;  // 1 MHz

// OPT101 acquisition.
constexpr uint16_t REFERENCE_SAMPLE_COUNT = 100;
constexpr uint16_t OPT101_SAMPLES_PER_POINT = 200;

constexpr uint32_t OPT101_SAMPLE_DELAY_US = 200;
constexpr uint32_t FREQUENCY_SETTLING_DELAY_MS = 20;
constexpr uint32_t RF_STARTUP_DELAY_MS = 100;

// Run once or continuously repeat.
constexpr bool REPEAT_SWEEP = false;
constexpr uint32_t REPEAT_SWEEP_DELAY_MS = 1000;

// Most ADF4351 development boards use a 25 MHz reference oscillator.
constexpr uint32_t ADF4351_REFERENCE_HZ = 25000000UL;

// ADF4351 output power:
//   0 = -4 dBm
//   1 = -1 dBm
//   2 = +2 dBm
//   3 = +5 dBm
constexpr uint8_t ADF4351_OUTPUT_POWER = 3;

// ============================================================================
// PIN ASSIGNMENTS
// ============================================================================

// OPT101 output.
constexpr uint8_t OPT101_PIN = A0;

// ADF4351 connections.
constexpr uint8_t ADF4351_LE_PIN = 10;
constexpr uint8_t ADF4351_CE_PIN = 9;
constexpr uint8_t ADF4351_LD_PIN = 8;

// Teensy 4.0 SPI:
//   MOSI = pin 11
//   SCK  = pin 13

// ============================================================================
// ADC SETTINGS
// ============================================================================

constexpr uint8_t ADC_RESOLUTION_BITS = 12;
constexpr uint16_t ADC_MAX_COUNT =
    (1U << ADC_RESOLUTION_BITS) - 1U;

constexpr float ADC_REFERENCE_VOLTAGE = 3.3f;

// ============================================================================
// ADF4351 DRIVER
// ============================================================================

class ADF4351 {
 public:
  ADF4351(uint8_t lePin, uint8_t cePin, uint8_t ldPin)
      : lePin_(lePin),
        cePin_(cePin),
        ldPin_(ldPin),
        spiSettings_(10000000, MSBFIRST, SPI_MODE0) {}

  void begin() {
    pinMode(lePin_, OUTPUT);
    pinMode(cePin_, OUTPUT);
    pinMode(ldPin_, INPUT);

    digitalWrite(lePin_, HIGH);
    digitalWrite(cePin_, LOW);

    SPI.begin();
  }

  void disableRF() {
    digitalWrite(cePin_, LOW);
  }

  void enableRF() {
    digitalWrite(cePin_, HIGH);
  }

  bool isLocked() const {
    return digitalRead(ldPin_) == HIGH;
  }

  bool setFrequency(
      uint64_t requestedFrequencyHz,
      uint8_t outputPower = ADF4351_OUTPUT_POWER
  ) {
    if (outputPower > 3) {
      outputPower = 3;
    }

    // Move the requested output frequency into the 2.2–4.4 GHz VCO range.
    uint8_t rfDividerSelect = 0;
    uint64_t vcoFrequencyHz = requestedFrequencyHz;

    while (vcoFrequencyHz < 2200000000ULL &&
           rfDividerSelect < 6) {
      vcoFrequencyHz *= 2ULL;
      rfDividerSelect++;
    }

    if (vcoFrequencyHz < 2200000000ULL ||
        vcoFrequencyHz > 4400000000ULL) {
      return false;
    }

    constexpr uint16_t referenceDivider = 1;

    const uint32_t pfdFrequencyHz =
        ADF4351_REFERENCE_HZ / referenceDivider;

    constexpr uint16_t defaultModulus = 4095;

    uint64_t integerPart =
        vcoFrequencyHz / pfdFrequencyHz;

    const uint64_t remainderHz =
        vcoFrequencyHz % pfdFrequencyHz;

    uint64_t fractionalPart =
        ((remainderHz * defaultModulus) +
         (pfdFrequencyHz / 2ULL)) /
        pfdFrequencyHz;

    if (fractionalPart >= defaultModulus) {
      integerPart++;
      fractionalPart = 0;
    }

    if (integerPart < 23 || integerPart > 65535) {
      return false;
    }

    uint16_t modulus = defaultModulus;
    uint16_t fraction =
        static_cast<uint16_t>(fractionalPart);

    if (fraction == 0) {
      modulus = 2;
    }

    const bool useEightNinePrescaler =
        integerPart >= 75;

    // Register 0: INT and FRAC.
    registers_[0] =
        (static_cast<uint32_t>(integerPart) << 15) |
        (static_cast<uint32_t>(fraction) << 3) |
        0x00000000UL;

    // Register 1: prescaler, phase and modulus.
    constexpr uint16_t phaseValue = 1;

    registers_[1] =
        (static_cast<uint32_t>(useEightNinePrescaler) << 27) |
        (static_cast<uint32_t>(phaseValue) << 15) |
        (static_cast<uint32_t>(modulus) << 3) |
        0x00000001UL;

    // Register 2:
    // digital lock detect, R counter = 1, positive polarity.
    registers_[2] =
        (0UL << 29) |
        (6UL << 26) |
        (0UL << 25) |
        (0UL << 24) |
        (static_cast<uint32_t>(referenceDivider) << 14) |
        (1UL << 13) |
        (7UL << 9) |
        (0UL << 8) |
        (0UL << 7) |
        (1UL << 6) |
        (0UL << 5) |
        (0UL << 4) |
        (0UL << 3) |
        0x00000002UL;

    // Register 3.
    registers_[3] =
        (0UL << 23) |
        (0UL << 22) |
        (0UL << 21) |
        (0UL << 18) |
        (0UL << 15) |
        (150UL << 3) |
        0x00000003UL;

    // Register 4:
    // VCO feedback, output divider and main RF output enabled.
    constexpr uint8_t bandSelectClockDivider = 200;

    registers_[4] =
        (1UL << 23) |
        (static_cast<uint32_t>(rfDividerSelect) << 20) |
        (static_cast<uint32_t>(bandSelectClockDivider) << 12) |
        (0UL << 11) |
        (0UL << 10) |
        (0UL << 9) |
        (0UL << 8) |
        (0UL << 6) |
        (1UL << 5) |
        (static_cast<uint32_t>(outputPower) << 3) |
        0x00000004UL;

    // Register 5: digital lock-detect output.
    registers_[5] = 0x00580005UL;

    digitalWrite(cePin_, HIGH);

    // ADF4351 registers must be written from R5 down to R0.
    for (int8_t registerIndex = 5;
         registerIndex >= 0;
         registerIndex--) {
      writeRegister(registers_[registerIndex]);
    }

    return true;
  }

 private:
  uint8_t lePin_;
  uint8_t cePin_;
  uint8_t ldPin_;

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

ADF4351 microwaveSource(
    ADF4351_LE_PIN,
    ADF4351_CE_PIN,
    ADF4351_LD_PIN
);

// ============================================================================
// OPT101 MEASUREMENT
// ============================================================================

struct OpticalMeasurement {
  float averageADC;
  float averageVoltage;
};

OpticalMeasurement measureOPT101(uint16_t numberOfSamples) {
  OpticalMeasurement result = {0.0f, 0.0f};

  if (numberOfSamples == 0) {
    return result;
  }

  uint64_t accumulatedADC = 0;

  for (uint16_t sample = 0;
       sample < numberOfSamples;
       sample++) {
    accumulatedADC += analogRead(OPT101_PIN);

    if (OPT101_SAMPLE_DELAY_US > 0) {
      delayMicroseconds(OPT101_SAMPLE_DELAY_US);
    }
  }

  result.averageADC =
      static_cast<float>(accumulatedADC) /
      static_cast<float>(numberOfSamples);

  result.averageVoltage =
      result.averageADC *
      ADC_REFERENCE_VOLTAGE /
      static_cast<float>(ADC_MAX_COUNT);

  return result;
}

// ============================================================================
// SERIAL HELPERS
// ============================================================================

void printUint64(uint64_t value) {
  char buffer[21];
  buffer[20] = '\0';

  int8_t position = 19;

  do {
    buffer[position] =
        static_cast<char>('0' + (value % 10ULL));

    value /= 10ULL;
    position--;
  } while (value > 0 && position >= 0);

  Serial.print(&buffer[position + 1]);
}

// ============================================================================
// REFERENCE AND SWEEP
// ============================================================================

float referenceADC = 0.0f;
float referenceVoltage = 0.0f;

bool measureFluorescenceReference() {
  // Microwave output must be off while defining 100% fluorescence.
  microwaveSource.disableRF();
  delay(250);

  const OpticalMeasurement reference =
      measureOPT101(REFERENCE_SAMPLE_COUNT);

  referenceADC = reference.averageADC;
  referenceVoltage = reference.averageVoltage;

  return referenceADC > 0.0f;
}

void printMeasurementRow(
    uint64_t frequencyHz,
    float fluorescencePercent,
    const OpticalMeasurement &measurement,
    bool pllLocked
) {
  printUint64(frequencyHz);
  Serial.print(",");

  Serial.print(fluorescencePercent, 6);
  Serial.print(",");

  Serial.print(measurement.averageVoltage, 6);
  Serial.print(",");

  Serial.print(measurement.averageADC, 4);
  Serial.print(",");

  Serial.println(pllLocked ? 1 : 0);
}

void runMicrowaveSweep() {
  Serial.println("SWEEP_START");

  Serial.println(
      "frequency_hz,fluorescence_percent,"
      "opt101_voltage_v,opt101_adc,pll_locked"
  );

  microwaveSource.enableRF();
  delay(RF_STARTUP_DELAY_MS);

  uint64_t frequencyHz = SWEEP_START_HZ;

  while (frequencyHz <= SWEEP_STOP_HZ) {
    const bool frequencyProgrammed =
        microwaveSource.setFrequency(
            frequencyHz,
            ADF4351_OUTPUT_POWER
        );

    if (!frequencyProgrammed) {
      Serial.print("ERROR,invalid_frequency_hz,");
      printUint64(frequencyHz);
      Serial.println();

      break;
    }

    delay(FREQUENCY_SETTLING_DELAY_MS);

    const OpticalMeasurement measurement =
        measureOPT101(OPT101_SAMPLES_PER_POINT);

    const float fluorescencePercent =
        100.0f *
        measurement.averageADC /
        referenceADC;

    printMeasurementRow(
        frequencyHz,
        fluorescencePercent,
        measurement,
        microwaveSource.isLocked()
    );

    if (SWEEP_STEP_HZ == 0) {
      Serial.println("ERROR,step_size_is_zero");
      break;
    }

    if (frequencyHz >
        UINT64_MAX - SWEEP_STEP_HZ) {
      break;
    }

    frequencyHz += SWEEP_STEP_HZ;
  }

  microwaveSource.disableRF();
  Serial.println("SWEEP_COMPLETE");
}

// ============================================================================
// ARDUINO ENTRY POINTS
// ============================================================================

void setup() {
  Serial.begin(115200);

  const uint32_t serialWaitStart = millis();

  while (!Serial &&
         millis() - serialWaitStart < 3000) {
    // Wait up to three seconds for USB serial.
  }

  analogReadResolution(ADC_RESOLUTION_BITS);
  analogReadAveraging(16);
  pinMode(OPT101_PIN, INPUT);

  microwaveSource.begin();
  microwaveSource.disableRF();

  if (!measureFluorescenceReference()) {
    Serial.println("ERROR,invalid_reference_measurement");

    while (true) {
      microwaveSource.disableRF();
      delay(1000);
    }
  }

  Serial.print("REFERENCE,");
  Serial.print(referenceADC, 4);
  Serial.print(",");
  Serial.println(referenceVoltage, 6);

  runMicrowaveSweep();
}

void loop() {
  if (REPEAT_SWEEP) {
    delay(REPEAT_SWEEP_DELAY_MS);
    runMicrowaveSweep();
  } else {
    microwaveSource.disableRF();
    delay(1000);
  }
}
