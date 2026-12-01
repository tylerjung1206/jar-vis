/*
 Standalone activity / power test, used to test board autonomy
 Uses the BUILT-IN red LED on GPIO13.
 
 Pattern:
   1 second ON, 1 second OFF for 10 seconds
   Then stay OFF for 5 seconds
   Repeat indefinitely
 
 */

#include <Arduino.h>

const uint8_t TEST_LED_PIN = 13;

const uint32_t LED_STEP_MS = 1000;
const uint32_t BLINK_WINDOW_MS = 10000;
const uint32_t PAUSE_MS = 5000;

enum TestState {
  TEST_BLINKING,
  TEST_PAUSE
};

TestState testState = TEST_BLINKING;
uint32_t stateStartedMs = 0;

void setup() {
  pinMode(TEST_LED_PIN, OUTPUT);
  digitalWrite(TEST_LED_PIN, HIGH);

  stateStartedMs = millis();
}

void loop() {
  const uint32_t now = millis();
  const uint32_t elapsed = now - stateStartedMs;

  switch (testState) {

    case TEST_BLINKING:
      if (elapsed >= BLINK_WINDOW_MS) {
        digitalWrite(TEST_LED_PIN, LOW);

        stateStartedMs = now;
        testState = TEST_PAUSE;

      } else {
        const bool ledOn =
            ((elapsed / LED_STEP_MS) % 2) == 0;

        digitalWrite(TEST_LED_PIN, ledOn ? HIGH : LOW);
      }
      break;

    case TEST_PAUSE:
      if (elapsed >= PAUSE_MS) {
        stateStartedMs = now;
        testState = TEST_BLINKING;

        digitalWrite(TEST_LED_PIN, HIGH);
      }
      break;

    default:
      digitalWrite(TEST_LED_PIN, LOW);

      stateStartedMs = now;
      testState = TEST_PAUSE;
      break;
  }
}