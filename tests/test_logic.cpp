// =============================================================================
//  test_logic.cpp - runs on your computer (not the Arduino).
//
//  Checks the maths, the alarm debouncing and every Phase 2 dosing safety
//  rule with a simulated clock, so a logic mistake is caught before a pump
//  is ever wired. Run it with:   tools/build_all.sh
// =============================================================================
#include <cmath>
#include <cstdio>
#include <vector>

#include "sensor_math.h"
#include "alarm_logic.h"
#include "dosing_logic.h"

using namespace hydro;

static int g_checks   = 0;
static int g_failures = 0;

#define CHECK(cond)                                                     \
  do {                                                                  \
    ++g_checks;                                                         \
    if (!(cond)) {                                                      \
      ++g_failures;                                                     \
      std::printf("  FAIL line %d: %s\n", __LINE__, #cond);             \
    }                                                                   \
  } while (0)

#define CHECK_NEAR(a, b, tol) CHECK(std::fabs((a) - (b)) <= (tol))

// -----------------------------------------------------------------------------
static void testSensorMath() {
  std::printf("sensor maths\n");

  uint16_t odd[] = {5, 1, 3};
  CHECK_NEAR(medianInPlace(odd, 3), 3.0f, 1e-6f);
  uint16_t even[] = {4, 1, 3, 2};
  CHECK_NEAR(medianInPlace(even, 4), 2.5f, 1e-6f);

  // 30 samples with 4 big spikes: the median ignores them.
  uint16_t noisy[30];
  for (int i = 0; i < 30; ++i) noisy[i] = 500;
  noisy[3] = 1023; noisy[11] = 0; noisy[20] = 900; noisy[29] = 12;
  CHECK_NEAR(medianInPlace(noisy, 30), 500.0f, 1e-6f);

  CHECK_NEAR(adcToVolts(1023.0f, 5.0f, 1023.0f), 5.0f, 1e-5f);
  CHECK_NEAR(adcToVolts(512.0f, 5.0f, 1023.0f), 2.5024f, 1e-4f);
  CHECK(adcAtLowRail(1.0f, 2));
  CHECK(!adcAtLowRail(3.0f, 2));
  CHECK(adcAtHighRail(1022.0f, 1023.0f, 2));
  CHECK(!adcAtHighRail(1020.0f, 1023.0f, 2));

  // pH two-point calibration: V_686 = 2.53 V, V_401 = 3.04 V
  const float m = phSlope(6.86f, 2.53f, 4.01f, 3.04f);
  const float b = phOffset(6.86f, 2.53f, m);
  CHECK_NEAR(m, -5.5882f, 1e-3f);
  CHECK_NEAR(phFromVolts(2.53f, m, b), 6.86f, 1e-4f);
  CHECK_NEAR(phFromVolts(3.04f, m, b), 4.01f, 1e-4f);
  CHECK_NEAR(phFromVolts(2.785f, m, b), 5.435f, 1e-3f);  // halfway

  // TDS polynomial and temperature compensation
  CHECK_NEAR(ecFromVolts_mS(1.0f, 1.0f), 0.73495f, 1e-4f);
  CHECK_NEAR(ecFromVolts_mS(1.0f, 1.1f), 0.808445f, 1e-4f);
  CHECK_NEAR(ecFromVolts_mS(0.0f, 1.0f), 0.0f, 1e-6f);
  CHECK_NEAR(ecFromVolts_mS(-0.1f, 1.0f), 0.0f, 1e-6f);
  CHECK_NEAR(ecCompensateTo25C(1.5f, 25.0f, 0.02f), 1.5f, 1e-5f);
  CHECK_NEAR(ecCompensateTo25C(1.5f, 30.0f, 0.02f), 1.36364f, 1e-4f);
  CHECK_NEAR(ecCompensateTo25C(1.5f, 20.0f, 0.02f), 1.66667f, 1e-4f);
  CHECK_NEAR(ecCompensateTo25C(1.5f, -127.0f, 0.02f), 1.5f, 1e-5f);  // guarded

  // DS18B20 error values
  CHECK(classifyTemp(-127.0f, 0.0f, 50.0f) == TempStatus::Disconnected);
  CHECK(classifyTemp(85.0f, 0.0f, 50.0f) == TempStatus::PowerOnValue);
  CHECK(classifyTemp(23.5f, 0.0f, 50.0f) == TempStatus::Ok);
  CHECK(classifyTemp(60.0f, 0.0f, 50.0f) == TempStatus::OutOfRange);
  CHECK(classifyTemp(-5.0f, 0.0f, 50.0f) == TempStatus::OutOfRange);
}

// -----------------------------------------------------------------------------
static void testAlarms() {
  std::printf("alarm debouncing\n");
  typedef BandAlarm::Level L;

  BandAlarm ph(5.5f, 6.5f, 0.05f, 3);
  CHECK(ph.update(6.7f) == L::InBand);
  CHECK(ph.update(6.7f) == L::InBand);
  CHECK(ph.update(6.7f) == L::High);   // 3rd high read in a row
  CHECK(ph.update(6.48f) == L::High);  // inside, but not by 0.05
  CHECK(ph.update(6.48f) == L::High);
  CHECK(ph.update(6.48f) == L::High);
  CHECK(ph.update(6.40f) == L::High);
  CHECK(ph.update(6.40f) == L::High);
  CHECK(ph.update(6.40f) == L::InBand);  // 3 clearly-inside reads

  BandAlarm spike(5.5f, 6.5f, 0.05f, 3);
  spike.update(5.0f);
  spike.update(5.0f);
  spike.update(6.0f);                    // one good read breaks the streak
  CHECK(spike.update(5.0f) == L::InBand);
  CHECK(spike.update(5.0f) == L::InBand);
  CHECK(spike.update(5.0f) == L::Low);

  BandAlarm flip(1.0f, 2.0f, 0.05f, 3);
  flip.update(0.5f);
  flip.update(0.5f);
  flip.update(2.5f);                     // switching side restarts the count
  flip.update(2.5f);
  CHECK(flip.level() == L::InBand);
  CHECK(flip.update(2.5f) == L::High);

  Debouncer d(3);
  CHECK(!d.update(true));
  CHECK(!d.update(true));
  CHECK(d.update(true));
  CHECK(d.update(false));
  CHECK(d.update(false));
  CHECK(!d.update(false));
  d.update(true);
  d.update(false);  // interrupted
  d.update(true);
  CHECK(!d.update(true));
}

// -----------------------------------------------------------------------------
//  Dosing simulator: 10 ms loop ticks, a new reading every 2 s.
// -----------------------------------------------------------------------------
static DosingConfig baseConfig() {
  DosingConfig c = {
      1.0f, 2.0f,                     // EC dose-below, EC block-above
      6.5f, 5.5f, true,               // pH dose-above, dose-below, pH Up installed
      2.0f, 1.0f,                     // nutrient mL per part, pH mL
      {1.0f, 1.0f, 0.5f, 0.5f},       // mL/s per pump
      {40.0f, 40.0f, 15.0f, 15.0f},   // daily caps, mL
      60000UL,                        // A/B separation
      300000UL,                       // mixing lockout
      1800000UL,                      // pH reversal block
      10000UL,                        // pump max ON
      86400000UL,                     // daily window
      3, 3,                           // confirm reads, fault reads
      true};                          // calibrated
  return c;
}

struct Run {
  uint8_t  pump;
  uint32_t startMs;
  uint32_t durationMs;
};

struct Sim {
  explicit Sim(DosingController& c) : dc(c) {}
  DosingController& dc;
  uint32_t t             = 0;
  uint32_t lastReadingMs = 0;
  uint8_t  prevPump      = PUMP_NONE;
  uint32_t pumpStartMs   = 0;
  std::vector<Run> runs;

  void run(uint32_t durationMs, float ph, float ec, bool valid = true) {
    const uint32_t end = t + durationMs;
    while (t < end) {
      t += 10;
      DosingReading r = {0, valid, ph, ec};
      const DosingReading* fresh = nullptr;
      if (t - lastReadingMs >= 2000) {
        lastReadingMs  = t;
        r.cycleStartMs = t - 1800;  // a cycle takes ~1.8 s
        fresh = &r;
      }
      dc.step(t, fresh);
      const uint8_t now = dc.activePump();
      if (now != prevPump) {
        if (prevPump != PUMP_NONE) runs.push_back({prevPump, pumpStartMs, t - pumpStartMs});
        if (now != PUMP_NONE) pumpStartMs = t;
        prevPump = now;
      }
    }
  }
  int count(uint8_t pump) const {
    int n = 0;
    for (const Run& r : runs) n += (r.pump == pump) ? 1 : 0;
    return n;
  }
};

static void testNutrientSequence() {
  std::printf("dosing: boot lockout, A -> 60 s -> B, lockout\n");
  DosingConfig cfg = baseConfig();
  DosingController dc(cfg);
  dc.begin(0, nullptr);
  Sim sim(dc);

  sim.run(299000, 6.0f, 0.5f);  // EC low the whole time, but boot lockout holds
  CHECK(sim.runs.empty());
  CHECK(dc.state() == DoseState::MixingLockout);

  sim.run(400000, 6.0f, 0.5f);
  CHECK(sim.runs.size() >= 2);
  if (sim.runs.size() >= 2) {
    // lockout ends at 300 s; readings that STARTED after it: 302, 304, 306 s
    CHECK(sim.runs[0].pump == PUMP_NUTRIENT_A);
    CHECK(sim.runs[0].startMs == 306000);
    CHECK(sim.runs[0].durationMs == 2000);          // 2 mL at 1 mL/s
    CHECK(sim.runs[1].pump == PUMP_NUTRIENT_B);
    const uint32_t gap = sim.runs[1].startMs - (sim.runs[0].startMs + sim.runs[0].durationMs);
    CHECK(gap == 60000);                            // A/B separation
    CHECK(sim.runs[1].durationMs == 2000);
  }
  if (sim.runs.size() >= 3) {
    // next dose only after the 5-minute mixing lockout + 3 confirmations
    const uint32_t bEnd = sim.runs[1].startMs + sim.runs[1].durationMs;
    CHECK(sim.runs[2].startMs - bEnd >= 300000);
  }
  CHECK_NEAR(dc.dosedTodayMl(PUMP_NUTRIENT_A), 2.0f * sim.count(PUMP_NUTRIENT_A), 1e-3f);
  CHECK(dc.ledgerDirty());
}

static void testConfirmationAndBlocks() {
  std::printf("dosing: confirmation, EC-high block, calibration gate\n");
  {
    DosingConfig cfg = baseConfig();
    DosingController dc(cfg);
    dc.begin(0, nullptr);
    Sim sim(dc);
    sim.run(300000, 6.0f, 1.5f);
    for (int i = 0; i < 30; ++i) sim.run(2000, 6.0f, (i % 2) ? 0.5f : 1.5f);  // flapping
    CHECK(sim.runs.empty());
  }
  {
    DosingConfig cfg = baseConfig();
    DosingController dc(cfg);
    dc.begin(0, nullptr);
    Sim sim(dc);
    sim.run(900000, 7.0f, 2.5f);  // EC too high AND pH high: still no pumps
    CHECK(sim.runs.empty());
    CHECK((dc.flags() & DosingController::FLAG_EC_HIGH) != 0);
  }
  {
    DosingConfig cfg = baseConfig();
    cfg.calibrated = false;
    DosingController dc(cfg);
    dc.begin(0, nullptr);
    Sim sim(dc);
    sim.run(3600000, 7.5f, 0.2f);
    CHECK(sim.runs.empty());
    CHECK((dc.flags() & DosingController::FLAG_NOT_CALIBRATED) != 0);
  }
  {
    DosingConfig cfg = baseConfig();
    cfg.phUpInstalled = false;
    DosingController dc(cfg);
    dc.begin(0, nullptr);
    Sim sim(dc);
    sim.run(900000, 5.0f, 1.5f);  // pH low but no Pump 4 fitted
    CHECK(sim.runs.empty());
  }
}

static void testPhAndReversal() {
  std::printf("dosing: pH Down, then pH Up blocked for 30 min\n");
  DosingConfig cfg = baseConfig();
  DosingController dc(cfg);
  dc.begin(0, nullptr);
  Sim sim(dc);

  sim.run(310000, 7.0f, 1.5f);
  CHECK(sim.count(PUMP_PH_DOWN) == 1);
  if (!sim.runs.empty()) CHECK(sim.runs[0].durationMs == 2000);  // 1 mL at 0.5 mL/s
  const uint32_t downEnd = sim.runs.empty() ? 0 : sim.runs[0].startMs + sim.runs[0].durationMs;

  sim.run(20UL * 60000UL, 5.0f, 1.5f);  // overshoot: pH now low
  CHECK(sim.count(PUMP_PH_UP) == 0);    // reversal block

  sim.run(15UL * 60000UL, 5.0f, 1.5f);
  CHECK(sim.count(PUMP_PH_UP) >= 1);
  for (const Run& r : sim.runs) {
    if (r.pump == PUMP_PH_UP) CHECK(r.startMs - downEnd >= 1800000UL);
  }
}

static void testCapsAndTimeLimit() {
  std::printf("dosing: daily cap, window rollover, 10 s run cap\n");
  {
    DosingConfig cfg = baseConfig();
    cfg.dailyMaxMl[PUMP_NUTRIENT_A] = 5.0f;  // room for 2 doses of 2 mL
    cfg.dailyMaxMl[PUMP_NUTRIENT_B] = 5.0f;
    cfg.dailyWindowMs = 3600000UL;           // 1 h window for the test
    DosingController dc(cfg);
    dc.begin(0, nullptr);
    Sim sim(dc);

    sim.run(3500000, 6.0f, 0.5f);
    CHECK(sim.count(PUMP_NUTRIENT_A) == 2);
    CHECK(sim.count(PUMP_NUTRIENT_B) == 2);
    CHECK(dc.dosedTodayMl(PUMP_NUTRIENT_A) <= 5.0f);
    CHECK((dc.flags() & DosingController::FLAG_CAP_HIT) != 0);

    sim.run(200000, 6.0f, 0.5f);             // window rolls over at 1 h (3600 s)
    CHECK(sim.count(PUMP_NUTRIENT_A) == 3);  // exactly one new dose since then
    if (sim.runs.size() >= 5) CHECK(sim.runs[4].startMs >= 3600000UL);
  }
  {
    DosingConfig cfg = baseConfig();
    cfg.nutrientDoseMl = 50.0f;              // 50 s at 1 mL/s -> capped
    DosingController dc(cfg);
    dc.begin(0, nullptr);
    Sim sim(dc);
    sim.run(320000, 6.0f, 0.5f);
    CHECK(!sim.runs.empty());
    if (!sim.runs.empty()) CHECK(sim.runs[0].durationMs == 10000);
    CHECK_NEAR(dc.dosedTodayMl(PUMP_NUTRIENT_A), 10.0f, 1e-3f);  // books what really ran
  }
  {
    float loaded[PUMP_COUNT] = {39.0f, 39.0f, 0.0f, 0.0f};  // EEPROM says nearly capped
    DosingConfig cfg = baseConfig();
    DosingController dc(cfg);
    dc.begin(0, loaded);
    Sim sim(dc);
    sim.run(900000, 6.0f, 0.5f);
    CHECK(sim.count(PUMP_NUTRIENT_A) == 0);  // a reset cannot bypass the cap
  }
}

static void testFault() {
  std::printf("dosing: invalid readings latch FAULT, pump stops at once\n");
  DosingConfig cfg = baseConfig();
  cfg.nutrientDoseMl = 9.0f;  // 9 s pump run
  DosingController dc(cfg);
  dc.begin(0, nullptr);
  Sim sim(dc);

  sim.run(306000, 6.0f, 0.5f);           // pump A starts at 306 s
  CHECK(dc.activePump() == PUMP_NUTRIENT_A);
  sim.run(8000, 6.0f, 0.5f, false);      // 3 invalid readings at 308, 310, 312 s
  CHECK(dc.state() == DoseState::Fault);
  CHECK(dc.activePump() == PUMP_NONE);
  CHECK(!sim.runs.empty());
  if (!sim.runs.empty()) CHECK(sim.runs[0].durationMs < 9000);

  sim.run(3600000, 6.0f, 0.5f);          // good readings do NOT clear a latched fault
  CHECK(dc.state() == DoseState::Fault);
  CHECK(sim.count(PUMP_NUTRIENT_B) == 0);

  CHECK(dc.resetFault(sim.t));
  CHECK(dc.state() == DoseState::Idle);
  sim.run(10000, 6.0f, 0.5f);
  CHECK(dc.activePump() == PUMP_NUTRIENT_A || sim.count(PUMP_NUTRIENT_A) == 2);
}

int main() {
  testSensorMath();
  testAlarms();
  testNutrientSequence();
  testConfirmationAndBlocks();
  testPhAndReversal();
  testCapsAndTimeLimit();
  testFault();
  std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
