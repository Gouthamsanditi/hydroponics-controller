/*
 * 01_hardware_smoke_test.ino
 * ---------------------------------------------------------------------------
 * Purpose : Prove that the toolchain, the USB serial link, the onboard LED
 *           and the D8 buzzer all work BEFORE any sensor is wired.
 *
 * Needs   : Arduino UNO R3 on USB.
 *           Optional: 5 V active buzzer. "+" leg to D8 (or to its transistor
 *           stage), "-" leg to GND.
 *
 * What you should see after uploading:
 *   1. Two short chirps from the buzzer right after reset.
 *   2. The onboard "L" LED (D13) blinking once per second.
 *   3. One heartbeat line per second in the Serial Monitor (115200 baud):
 *        HB,uptime_ms=3292,loops_per_s=140588,free_ram_b=1829,led_blinks=3,buzzer=0
 *      (led_blinks goes up by 1 every second: proof the LED is toggling)
 *   4. Keys (type the letter, then Enter) to test the buzzer:
 *        b  one 200 ms beep            (normal test)
 *        l  one 3-second beep          (long: easier to hear, time to check wires)
 *        t  1-second 2 kHz tone        (also sounds on a PASSIVE buzzer)
 *      If 't' makes a sound but 'b' and 'l' are silent, the buzzer is a
 *      passive type; if all three are silent, check the wiring.
 *
 * Safety  : D4-D7 (future pump relays, active-LOW) are driven HIGH = OFF, so
 *           this sketch can never switch a pump even if the relay board is
 *           already plugged in.
 * ---------------------------------------------------------------------------
 */

#include <Arduino.h>

// ---- Pins -----------------------------------------------------------------
const uint8_t PIN_LED       = LED_BUILTIN;      // D13 on the UNO
const uint8_t PIN_BUZZER    = 8;                // HIGH = buzzer ON
const uint8_t RELAY_PINS[]  = {4, 5, 6, 7};     // Phase 2 relay inputs (active-LOW)

// ---- Timing ---------------------------------------------------------------
const uint32_t SERIAL_BAUD    = 115200UL;
const uint32_t LED_TOGGLE_MS  = 500UL;          // 500 ms on + 500 ms off = 1 Hz
const uint32_t HEARTBEAT_MS   = 1000UL;
const uint16_t BOOT_CHIRP_MS  = 80;
const uint16_t BOOT_GAP_MS    = 120;
const uint32_t TEST_BEEP_MS   = 200UL;
const uint32_t LONG_BEEP_MS   = 3000UL;
const uint32_t TONE_MS        = 1000UL;
const unsigned int TONE_HZ    = 2000;           // square wave for passive buzzers

// ---- State ----------------------------------------------------------------
uint32_t lastLedToggleMs  = 0;
uint32_t lastHeartbeatMs  = 0;
uint32_t loopsSinceBeat   = 0;
bool     ledOn            = false;
uint32_t ledBlinks        = 0;      // number of times the LED has turned ON
bool     testBeepActive   = false;
uint32_t testBeepStartMs  = 0;
uint32_t testBeepLengthMs = 0;
bool     testBeepIsTone   = false;  // true = tone() square wave, false = steady HIGH

// avr-libc symbols that mark the end of the heap; used to measure free RAM.
extern char  __heap_start;
extern char* __brkval;

// Bytes of RAM left between the heap and the stack (the UNO has 2048 in total).
int16_t freeRamBytes() {
  char stackTop;
  const char* heapEnd = (__brkval == nullptr) ? &__heap_start : __brkval;
  return static_cast<int16_t>(&stackTop - heapEnd);
}

// Drive each relay input HIGH (= relay OFF) *before* making it an output.
// Writing HIGH to an INPUT pin first only turns on its weak pull-up; the
// following pinMode(OUTPUT) then drives it HIGH. The pin is never LOW.
void makeRelaysSafe() {
  for (uint8_t pin : RELAY_PINS) {
    digitalWrite(pin, HIGH);
    pinMode(pin, OUTPUT);
  }
}

// Boot-time chirp. delay() is acceptable here because it runs only in setup().
void bootChirp() {
  digitalWrite(PIN_BUZZER, HIGH);
  delay(BOOT_CHIRP_MS);
  digitalWrite(PIN_BUZZER, LOW);
}

void stopTestSound() {
  if (testBeepIsTone) noTone(PIN_BUZZER);
  digitalWrite(PIN_BUZZER, LOW);
  testBeepActive = false;
  testBeepIsTone = false;
}

// Starts a sound that loop() ends after `lengthMs` (no delay()).
// asTone = false: D8 held HIGH (what an ACTIVE buzzer needs).
// asTone = true : D8 toggled at TONE_HZ (what a PASSIVE buzzer needs).
void startTestSound(uint32_t now, uint32_t lengthMs, bool asTone) {
  stopTestSound();
  testBeepActive   = true;
  testBeepIsTone   = asTone;
  testBeepStartMs  = now;
  testBeepLengthMs = lengthMs;
  if (asTone) tone(PIN_BUZZER, TONE_HZ);
  else digitalWrite(PIN_BUZZER, HIGH);
}

void handleSerialInput(uint32_t now) {
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == 'b' || c == 'B') {
      startTestSound(now, TEST_BEEP_MS, false);
      Serial.println(F("# test beep (200 ms)"));
    } else if (c == 'l' || c == 'L') {
      startTestSound(now, LONG_BEEP_MS, false);
      Serial.println(F("# long beep (3 s, D8 held HIGH)"));
    } else if (c == 't' || c == 'T') {
      startTestSound(now, TONE_MS, true);
      Serial.println(F("# tone (1 s at 2 kHz, for passive buzzers)"));
    } else if (c != '\r' && c != '\n') {
      Serial.print(F("# unknown key '"));
      Serial.print(c);
      Serial.println(F("' - keys: b = 200 ms beep, l = 3 s beep, t = 1 s tone"));
    }
  }
}

void setup() {
  makeRelaysSafe();                     // first: pumps can never twitch

  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);

  Serial.begin(SERIAL_BAUD);

  bootChirp();
  delay(BOOT_GAP_MS);
  bootChirp();

  Serial.println();
  Serial.println(F("# ============================================="));
  Serial.println(F("# 01_hardware_smoke_test"));
  Serial.println(F("# LED D13 blinks at 1 Hz, heartbeat every 1 s."));
  Serial.println(F("# Buzzer keys: b = 200 ms beep, l = 3 s beep, t = 1 s tone."));
  Serial.println(F("# ============================================="));

  const uint32_t now = millis();
  lastLedToggleMs = now;
  lastHeartbeatMs = now;
}

void loop() {
  const uint32_t now = millis();
  ++loopsSinceBeat;

  // Blink the onboard LED without delay(): toggle every LED_TOGGLE_MS.
  if (now - lastLedToggleMs >= LED_TOGGLE_MS) {
    lastLedToggleMs = now;
    ledOn = !ledOn;
    if (ledOn) ++ledBlinks;
    digitalWrite(PIN_LED, ledOn ? HIGH : LOW);
  }

  handleSerialInput(now);

  // End the test sound when its time is up.
  if (testBeepActive && (now - testBeepStartMs >= testBeepLengthMs)) {
    stopTestSound();
  }

  // Heartbeat telemetry, once per second.
  const uint32_t sinceBeat = now - lastHeartbeatMs;
  if (sinceBeat >= HEARTBEAT_MS) {
    const uint32_t loopsPerSecond = (loopsSinceBeat * 1000UL) / sinceBeat;
    lastHeartbeatMs = now;
    loopsSinceBeat  = 0;

    Serial.print(F("HB,uptime_ms="));
    Serial.print(now);
    Serial.print(F(",loops_per_s="));
    Serial.print(loopsPerSecond);
    Serial.print(F(",free_ram_b="));
    Serial.print(freeRamBytes());
    Serial.print(F(",led_blinks="));
    Serial.print(ledBlinks);
    Serial.print(F(",buzzer="));
    Serial.println(testBeepActive ? 1 : 0);
  }
}
