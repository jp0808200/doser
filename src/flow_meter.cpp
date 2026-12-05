#include "flow_meter.h"

#include <math.h>

#include "config_store.h"
#include "constants.h"
#include "pins.h"

// Volatile shared state (specification section 4.4).
// Counters are 32-bit: on the ESP32-C3 (RV32) aligned 32-bit loads and
// stores are atomic, so the ISR increments and main-loop reads need no
// critical section.
//
// Overflow invariant: gFlowPulseCount is a wrapping (non-monotonic) counter.
// At ~1300 pulses/L and 2 L/min it wraps once per ~3 years of continuous
// flow (and restarts at 0 on every boot since it is RAM-only). All
// consumers therefore MUST compute wrapped deltas (uint32 subtraction,
// count - base), never `count > base` comparisons. A delta spans the full
// 2^32 range only if > ~3.3 million litres pass without a dose-base reset
// or reboot, which daily dosing rules out.
static volatile uint32_t gFlowPulseCount = 0;
static volatile uint32_t gFlowDoseBase = 0;
static volatile uint32_t gFlowCalStartPulse = 0;
static volatile uint32_t gFlowLastAcceptedUs = 0;

// Flow-meter pulse ISR (GPIO4, falling edge).
// Budget: one micros() read, one interval comparison, one counter increment.
// No logging, no math beyond the debounce compare, no heap, no NVS,
// no Web, no MQTT. Must stay IRAM_ATTR.
static void IRAM_ATTR flowPulseIsr() {
    const uint32_t nowUs = micros();
    if (nowUs - gFlowLastAcceptedUs < constants::FLOW_MIN_PULSE_INTERVAL_US) {
        return; // bounce / noise
    }
    gFlowLastAcceptedUs = nowUs;
    gFlowPulseCount++;
}

void FlowMeter::begin() {
    pinMode(PIN_FLOW_PULSE, INPUT);
    attachInterrupt(digitalPinToInterrupt(PIN_FLOW_PULSE), flowPulseIsr, FALLING);
}

void FlowMeter::stop() {
    detachInterrupt(digitalPinToInterrupt(PIN_FLOW_PULSE));
}

void FlowMeter::setCalibration(float pulsesPerLiter) {
    if (isfinite(pulsesPerLiter) && pulsesPerLiter > 0.0f) {
        if (calibrationPpl_ > 0.0f && calibrationPpl_ != pulsesPerLiter) {
            // Calibration changed under a running window: re-anchor so the
            // in-flight 100 L window is not completed with a mix of old and
            // new pulses/liter factors (a partial window is simply lost).
            windowBasePulse_ = getPulseCount();
            windowElapsedMs_ = 0;
            avgFlowLpm_ = 0.0f;
            windowDoneFlag_ = false;
        }
        calibrationPpl_ = pulsesPerLiter;
    }
}

// 32-bit aligned reads on RV32 are atomic: no critical section needed.
uint32_t FlowMeter::getPulseCount() {
    return gFlowPulseCount;
}

uint32_t FlowMeter::getDoseBasePulseCount() {
    return gFlowDoseBase;
}

float FlowMeter::getWaterVolumeLitersSinceDose() {
    // Snapshot count, then base: worst case a pulse lands between the two
    // reads, so the volume is off by one pulse at most.
    const uint32_t count = gFlowPulseCount;
    const uint32_t base = gFlowDoseBase;
    if (calibrationPpl_ <= 0.0f) {
        return 0.0f;
    }
    return (float)(count - base) / calibrationPpl_;
}

float FlowMeter::getBootWaterVolumeLiters() {
    if (calibrationPpl_ <= 0.0f) {
        return 0.0f;
    }
    return (float)getPulseCount() / calibrationPpl_;
}

float FlowMeter::getEstimatedWaterMillilitersSinceDose() {
    return getWaterVolumeLitersSinceDose() * 1000.0f;
}

void FlowMeter::resetDoseBase() {
    gFlowDoseBase = gFlowPulseCount;
}

void FlowMeter::beginFlowCalibration() {
    gFlowCalStartPulse = gFlowPulseCount;
    calibrationActive_ = true;
}

uint32_t FlowMeter::getCalibrationPulsesSinceStart() {
    return gFlowPulseCount - gFlowCalStartPulse;
}

bool FlowMeter::completeFlowCalibration(ConfigStore &store, float measuredVolumeLiters) {
    if (!calibrationActive_) {
        return false;
    }

    // Input validation (Step 2 prompt requirement 10).
    if (!isfinite(measuredVolumeLiters) ||
        measuredVolumeLiters <= 0.0f ||
        measuredVolumeLiters > constants::MAX_FLOW_CAL_VOLUME_LITER) {
        cancelFlowCalibration();
        return false;
    }

    const uint32_t deltaPulses = getCalibrationPulsesSinceStart();
    if (deltaPulses == 0) {
        cancelFlowCalibration();
        return false;
    }

    const float pulsesPerLiter = (float)deltaPulses / measuredVolumeLiters;
    const bool valid = isfinite(pulsesPerLiter) &&
        pulsesPerLiter > constants::MIN_FLOW_PULSES_PER_LITER &&
        pulsesPerLiter <= constants::MAX_FLOW_PULSES_PER_LITER;

    bool ok = false;
    if (valid && store.setFlowCalibration(pulsesPerLiter)) {
        setCalibration(pulsesPerLiter);
        lastResultPpl_ = pulsesPerLiter;
        ok = true;
    }

    // Always end the session; on failure the previous value is retained.
    cancelFlowCalibration();
    return ok;
}

void FlowMeter::cancelFlowCalibration() {
    calibrationActive_ = false;
}

void FlowMeter::update(uint32_t nowMs) {
    const uint32_t count = getPulseCount();
    const bool flowThisTick = (count != lastSeenCount_);
    if (flowThisTick) {
        lastSeenCount_ = count;
        lastFlowActiveMs_ = nowMs;
    }

    // 100-liter average flow-rate window (feature request), per design:
    // the reported average is 100 L divided by the time the flow ACTUALLY
    // took. The flow is considered STOPPED once FLOW_STOPPED_AFTER_MS
    // (1 s) passes without an accepted pulse; while stopped, the window's
    // time accumulator is frozen, so a stopped flow does not extend the
    // window and does not lower the average (short gaps between pulses,
    // < 1 s, still count as flow time). The rate is reported exactly when
    // the 100th liter of the block is counted. Independent of the dose
    // base; only main-loop math, wrapped-delta arithmetic (same overflow
    // invariant as the rest of the volume code), no ISR work.
    const bool flowRunning = (lastFlowActiveMs_ != 0) &&
        ((uint32_t)(nowMs - lastFlowActiveMs_) < constants::FLOW_STOPPED_AFTER_MS);
    if (flowRunning) {
        // Only intervals while the flow is running count toward the
        // window duration; the stopped flow froze the accumulator.
        windowElapsedMs_ += nowMs - windowTickMs_;
    }
    windowTickMs_ = nowMs;
    if (calibrationPpl_ > 0.0f) {
        const float liters =
            (float)(count - windowBasePulse_) / calibrationPpl_;
        if (liters >= constants::FLOW_AVG_WINDOW_LITERS) {
            // The completing tick had flow (the last liter just arrived),
            // so its interval already landed in windowElapsedMs_;
            // the clamp guards the degenerate zero-active-time case.
            uint32_t elapsedMs = windowElapsedMs_;
            if (elapsedMs < 1) {
                elapsedMs = 1;
            }
            avgFlowLpm_ = constants::FLOW_AVG_WINDOW_LITERS * 60000.0f /
                          (float)elapsedMs;
            windowElapsedMs_ = 0;
            windowDoneFlag_ = true;
            // Advance the anchor by one full window. Rounding to whole
            // pulses is < 0.5 pulse of residual (fraction of a ml at the
            // default 1380 ppl) and is absorbed into the next window.
            windowBasePulse_ += (uint32_t)(
                constants::FLOW_AVG_WINDOW_LITERS * calibrationPpl_ + 0.5f);
        }
    }
}

bool FlowMeter::takeFlowWindowDone() {
    const bool done = windowDoneFlag_;
    windowDoneFlag_ = false;
    return done;
}

bool FlowMeter::isFresh(uint32_t maxAgeMs) const {
    const uint32_t nowMs = millis();
    if (lastFlowActiveMs_ == 0) {
        return false;
    }
    return (nowMs - lastFlowActiveMs_) < maxAgeMs;
}

#ifdef ENABLE_TEST_INJECTION
void FlowMeter::testInject(uint32_t pulses) {
    gFlowPulseCount += pulses;
}
#endif
