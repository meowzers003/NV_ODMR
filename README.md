
# Room-Temperature NV-Center ODMR Platform

An independently developed, low-cost experimental platform for optically detected magnetic resonance (ODMR) using nitrogen-vacancy (NV) centers in diamond. This project investigates the practical implementation of room-temperature quantum sensing through microwave excitation, optical interrogation, embedded signal processing, and hardware–software co-design.

The primary objective is to develop a stable and sensitive measurement platform capable of resolving spin-dependent fluorescence responses and, subsequently, magnetic-field-induced Zeeman splitting.

## Experimental Results

<p align="center">
  <img src="odmr_smoother_zero-field/clean_wider_overlay.png" width="95%" alt="Experimental CW ODMR response">
</p>

*Figure 1. Continuous-wave ODMR measurements under powered and unpowered RF amplifier conditions, averaged across eight and three frequency sweeps, respectively. Note that a similar resonance pattern exists even in the control "off" sample.
Only the RF amplifier was turned off rather than the entire microwave source thus some small degree of microwave power was reaching the diamond. This was the best alignment perserving method to gain off-control measurement scheme. **Will update with truer off-control measurements as well as magnetic field splitting; stabilizing mechanical fixatures are underway.***

A candidate zero-field ODMR resonance was observed near **2.875 GHz**, consistent with the nominal NV-center ground-state zero-field splitting of approximately 2.87 GHz.

The powered RF amplifier measurements exhibit a pronounced fluorescence reduction of approximately 0.63% relative to the processed baseline, with a substantially weaker response under unpowered amplifier conditions.

The observed frequency-localized, microwave-power-dependent fluorescence response provides preliminary evidence of ODMR detection using the developed apparatus. Further characterization is underway to improve measurement repeatability, suppress experimental artifacts, and quantify magnetic sensitivity.

## System Architecture

The experimental apparatus consists of four primary subsystems:

- **Optical excitation:** 520 nm laser for optical initialization and excitation of NV centers.
- **Microwave excitation:** ADF4351 frequency synthesizer, RF amplification stage, and loop antenna for driving spin transitions.
- **Optical detection:** OPT101 photodiode and red optical filtering for spin-dependent fluorescence acquisition.
- **Embedded control and acquisition:** Teensy 4.0 microcontroller for microwave frequency control, acquisition timing, fluorescence sampling, and digital signal processing.

## Firmware Implementation

Two complementary firmware architectures are maintained to investigate the trade-offs between acquisition speed, signal quality, computational overhead, and experimental stability.

### Small Logic — Direct Fluorescence Acquisition

Located in [`small-logic/`](small-logic/).

A lightweight continuous-wave ODMR implementation that prioritizes rapid fluorescence acquisition with minimal onboard signal processing.

- Microwave frequency sweep and control.
- Direct fluorescence acquisition.
- Reduced computational overhead and acquisition duration.
- Mitigation of time-dependent thermal drift and excessive microcontroller heating associated with prolonged measurements.

This implementation prioritizes experimental stability through shorter acquisition windows and provides a comparatively simple platform for characterizing the underlying hardware response.
Each small-logic sweep takes ~3 seconds to run.

### Big Logic — Digital Signal Processing

Located in [`big-logic/`](big-logic/).

A more comprehensive firmware architecture implementing microwave modulation and digital lock-in detection to extract weak spin-dependent fluorescence responses.

- Microwave ON/OFF modulation.
- Synchronized fluorescence sampling.
- Differential signal extraction.
- Repeated acquisition and averaging.
- Embedded digital signal processing.
- Acquisition timing characterization.

Although this architecture provides greater flexibility in signal extraction and noise rejection, its increased processing and acquisition requirements introduce challenges associated with thermal stability and time-dependent drift.
Each big-logic sweep takes ~22 seconds to run. 

Development is currently focused on optimizing acquisition timing and computational efficiency while retaining the noise-rejection advantages of digital lock-in detection.

## Ongoing Hardware and Firmware Optimization

The next stage of development focuses on improving signal-to-noise ratio, measurement repeatability, and acquisition throughput through coordinated hardware and firmware optimization.

| Development Area | Objective |
|---|---|
| Firmware optimization | Reduce acquisition latency and computational overhead associated with digital lock-in detection. |
| Optical filtering | Investigate higher-throughput red fluorescence filters to improve photon collection while maintaining excitation-light rejection. |
| Microwave delivery | Develop a tuned antenna to improve microwave coupling and magnetic-field delivery at the NV-center resonance frequency. |
| Thermal stability | Mitigate laser intensity drift, microcontroller heating, and temperature-dependent measurement instability. |
| Electronic noise suppression | Characterize and reduce noise contributions from the photodetection, power delivery, and acquisition electronics. |
| FPGA-based acquisition | Investigate hardware-accelerated sampling, deterministic timing, parallel signal processing, and higher-resolution ADC integration. |

The proposed FPGA-based architecture aims to decouple time-critical acquisition and signal processing from sequential microcontroller execution, potentially enabling faster measurements without sacrificing signal averaging or noise rejection.

## Repository Organization

    .
    ├── big-logic/
    │   └── Digital lock-in firmware and supporting structures
    ├── small-logic/
    │   └── Lightweight CW ODMR acquisition firmware
    ├── odmr_smoother_zero-field/
    │   ├── Experimental measurement comparisons
    │   ├── Processed measurement data
    │   └── Analysis parameters
    └── old code/
        └── iterations/
            └── Earlier firmware and acquisition implementations

## Long-Term Research Objectives

- Improve ODMR contrast and measurement repeatability.
- Resolve magnetic-field-induced Zeeman splitting.
- Characterize resonance linewidth and magnetic-field sensitivity.
- Implement FPGA-accelerated digital lock-in acquisition.
- Extend the platform toward pulsed ODMR and spin coherence characterization.
- Investigate the applicability of solid-state quantum sensors to spatially localized, ultra-weak magnetic signal detection.

## Project Status

**Active research and development.**

This project explores the engineering challenges underlying practical room-temperature quantum sensing, particularly the interplay between microwave delivery, optical readout, electronic noise, thermal stability, and embedded signal processing.
