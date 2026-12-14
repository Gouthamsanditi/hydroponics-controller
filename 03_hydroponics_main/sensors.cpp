// =============================================================================
//  sensors.cpp - one measurement cycle every CYCLE_PERIOD_MS, never blocking:
//
//    Idle        wait for the 2 s cycle timer; collect the temperature that
//                the DS18B20 converted during the previous cycle, and start
//                the next conversion straight away (it needs 750 ms and now
//                gets the full 2 s cycle)
//    PhSettle    TDS board OFF (D9 LOW); wait until it has been off PH_SETTLE_MS
//    PhSampling  median of 30 samples on A0
//    TdsSettle   TDS board ON (D9 HIGH); wait TDS_SETTLE_MS
//    TdsSampling median of 30 samples on A1; TDS board OFF; publish the Reading
//
//  The TDS board stays OFF between cycles, so the pH probe only ever sees
//  the EC probe's AC signal during the ~1.2 s EC window.
// =============================================================================
#include "sensors.h"

#include <Arduino.h>
#include <OneWire.h>
#include <DallasTemperature.h>

#include "config.h"
#include "calibration.h"
#include "sensor_math.h"
#include "median_sampler.h"

namespace {

enum class Phase : uint8_t { Idle, PhSettle, PhSampling, TdsSettle, TdsSampling };

OneWire           oneWire(cfg::PIN_ONE_WIRE);
DallasTemperature tempBus(&oneWire);
DeviceAddress     tempAddr;
bool              tempFound       = false;
bool              tempPending     = false;
uint32_t          tempRequestedMs = 0;
bool              haveGoodTemp    = false;
float             lastGoodTempC   = cfg::TEMP_FALLBACK_C;

MedianSampler<cfg::MEDIAN_SAMPLES> sampler;
Phase    phase         = Phase::Idle;
uint32_t phaseSinceMs  = 0;
uint32_t cycleStartMs  = 0;
uint32_t tdsOffSinceMs = 0;
bool     tdsPowered    = false;

Reading working   = {};  // being filled during the cycle
Reading published = {};  // last complete reading handed to the rest of the code

uint32_t tempConversionMs() { return 750UL >> (12 - cfg::TEMP_RESOLUTION_BITS); }

void enterPhase(Phase p, uint32_t now) {
  phase        = p;
  phaseSinceMs = now;
}

void setTdsPower(bool on, uint32_t now) {
  if (!cfg::TDS_POWER_GATING) return;  // board lives on the 5 V rail; D9 stays HIGH
  digitalWrite(cfg::PIN_TDS_POWER, on ? HIGH : LOW);
  if (tdsPowered && !on) tdsOffSinceMs = now;
  tdsPowered = on;
}

// ---- DS18B20 -----------------------------------------------------------------
// Finds the first DS18B20 with a direct 1-Wire search (~13 ms with a probe,
// ~1 ms without). DallasTemperature::begin() is NOT used here because it
// contains delay(50) x 3 retries; it runs once in sensorsBegin() only.
void findTempProbe() {
  DeviceAddress addr;
  tempFound = false;
  oneWire.reset_search();
  while (oneWire.search(addr)) {
    const bool crcOk   = OneWire::crc8(addr, 7) == addr[7];
    const bool ds18b20 = addr[0] == 0x28;  // DS18B20 family code
    if (crcOk && ds18b20) {
      memcpy(tempAddr, addr, sizeof(DeviceAddress));
      tempFound = true;
      break;
    }
  }
  if (tempFound) {
    // Resolution goes to the probe's RAM only: autosave is off, so this never
    // waits 20 ms or wears the probe's EEPROM.
    tempBus.setResolution(tempAddr, cfg::TEMP_RESOLUTION_BITS);
  }
}

void requestTemperature(uint32_t now) {
  if (!tempFound) return;
  tempPending     = tempBus.requestTemperaturesByAddress(tempAddr).result;
  tempRequestedMs = now;
}

// Reads the conversion started during the previous cycle.
// -127 C (no reply) and 85 C (power-on value) are errors: the last good
// temperature is used instead, or 25.0 C if there has never been one.
void collectTemperature(uint32_t now) {
  bool ok = false;
  if (!tempFound) {
    findTempProbe();  // the probe may have been plugged in after boot
  } else if (tempPending && (now - tempRequestedMs) >= tempConversionMs()) {
    const float c = tempBus.getTempC(tempAddr);
    const hydro::TempStatus status =
        hydro::classifyTemp(c, cfg::TEMP_MIN_VALID_C, cfg::TEMP_MAX_VALID_C);
    if (status == hydro::TempStatus::Ok) {
      ok            = true;
      lastGoodTempC = c;
      haveGoodTemp  = true;
    } else if (status == hydro::TempStatus::Disconnected) {
      findTempProbe();  // search the bus again before the next request
    }
  }
  tempPending       = false;
  working.tempValid = ok;
  working.tempC     = haveGoodTemp ? lastGoodTempC : cfg::TEMP_FALLBACK_C;
}

// ---- Turn raw medians into engineering units ------------------------------------
void finishReading(uint32_t now) {
  Reading& r = working;
  r.timestampMs = now;

  r.phVolts = hydro::adcToVolts(r.phRaw, cal::ADC_VREF_V, cal::ADC_MAX_COUNT);
  r.ph      = hydro::phFromVolts(r.phVolts, cal::PH_SLOPE, cal::PH_OFFSET);
  r.phValid = !hydro::adcAtLowRail(r.phRaw, cfg::ADC_RAIL_MARGIN) &&
              !hydro::adcAtHighRail(r.phRaw, cal::ADC_MAX_COUNT, cfg::ADC_RAIL_MARGIN) &&
              r.ph >= cfg::PH_MIN_VALID && r.ph <= cfg::PH_MAX_VALID;

  // 0 V is a legal TDS reading (probe in air or pure water); only the top is a fault.
  r.tdsVolts = hydro::adcToVolts(r.tdsRaw, cal::ADC_VREF_V, cal::ADC_MAX_COUNT);
  r.ecRawMs  = hydro::ecFromVolts_mS(r.tdsVolts, cal::EC_CAL_K);
  r.ecCompMs = hydro::ecCompensateTo25C(r.ecRawMs, r.tempC, cal::EC_TEMP_COEFF_PER_C);
  r.ecValid  = !hydro::adcAtHighRail(r.tdsRaw, cal::ADC_MAX_COUNT, cfg::ADC_RAIL_MARGIN) &&
               r.tdsVolts <= cfg::TDS_MAX_VALID_V;

  published = r;
}

}  // namespace

// =============================================================================
void sensorsBegin(uint32_t nowMs) {
  pinMode(cfg::PIN_TDS_POWER, OUTPUT);
  // Gated: start with the TDS board OFF. Not gated: hold D9 HIGH forever.
  digitalWrite(cfg::PIN_TDS_POWER, cfg::TDS_POWER_GATING ? LOW : HIGH);
  tdsPowered    = !cfg::TDS_POWER_GATING;
  tdsOffSinceMs = nowMs;

  tempBus.begin();                       // may block up to 150 ms: setup() only
  tempBus.setAutoSaveScratchPad(false);  // no 20 ms EEPROM writes on the probe
  tempBus.setWaitForConversion(false);   // request now, read next cycle: no 750 ms wait
  findTempProbe();
  requestTemperature(nowMs);  // ready long before the first cycle (2 s from now)

  cycleStartMs = nowMs;
  enterPhase(Phase::Idle, nowMs);
}

const Reading* sensorsUpdate(uint32_t nowMs) {
  switch (phase) {
    case Phase::Idle:
      if (nowMs - cycleStartMs >= cfg::CYCLE_PERIOD_MS) {
        cycleStartMs         = nowMs;
        working              = Reading();
        working.cycleStartMs = nowMs;
        collectTemperature(nowMs);    // temperature first: EC compensation needs it
        requestTemperature(nowMs);    // next conversion gets a full cycle (needs 750 ms)
        setTdsPower(false, nowMs);    // TDS OFF before reading pH
        enterPhase(Phase::PhSettle, nowMs);
      }
      break;

    case Phase::PhSettle:
      if (!cfg::TDS_POWER_GATING || (nowMs - tdsOffSinceMs) >= cfg::PH_SETTLE_MS) {
        sampler.start(cfg::PIN_PH_ANALOG, cfg::SAMPLE_SPACING_MS, nowMs);
        enterPhase(Phase::PhSampling, nowMs);
      }
      break;

    case Phase::PhSampling:
      if (sampler.update(nowMs)) {
        working.phRaw    = sampler.median();
        working.phSpread = sampler.spread();
        setTdsPower(true, nowMs);     // TDS ON, then let it settle
        enterPhase(Phase::TdsSettle, nowMs);
      }
      break;

    case Phase::TdsSettle:
      if (!cfg::TDS_POWER_GATING || (nowMs - phaseSinceMs) >= cfg::TDS_SETTLE_MS) {
        sampler.start(cfg::PIN_TDS_ANALOG, cfg::SAMPLE_SPACING_MS, nowMs);
        enterPhase(Phase::TdsSampling, nowMs);
      }
      break;

    case Phase::TdsSampling:
      if (sampler.update(nowMs)) {
        working.tdsRaw    = sampler.median();
        working.tdsSpread = sampler.spread();
        setTdsPower(false, nowMs);    // TDS OFF until the next EC window
        finishReading(nowMs);
        enterPhase(Phase::Idle, nowMs);
        return &published;
      }
      break;
  }
  return nullptr;
}

bool sensorsTempProbeFound() { return tempFound; }

void sensorsPrintTempProbe() {
  if (!tempFound) {
    Serial.print(F("NOT FOUND"));
    return;
  }
  for (uint8_t i = 0; i < 8; ++i) {
    if (tempAddr[i] < 0x10) Serial.print('0');
    Serial.print(tempAddr[i], HEX);
  }
}
