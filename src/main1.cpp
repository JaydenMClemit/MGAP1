
#include <Arduino.h>
#include "preflight.h"


void setup() {

  beginCheckout();                             // power up + I2C roll call
  addResult("WIFI",    testWiFi());            // AUTO      Lab 10
  addResult("BUZZER",  testBuzzer());          // OPERATOR  Lab 1
  addResult("RING",    testNeoPixels());       // OPERATOR  Lab 5
  addResult("7SEG",    test7Seg());            // OPERATOR  Lab 2
  addResult("BUTTONS", testButtons());         // OPERATOR  Lab 3
  addResult("POT",     testPot());             // OPERATOR  Lab 5
  addResult("TEMP",    testTemp());            // OPERATOR  Lab 5
  addResult("LIGHT",   testLight());           // OPERATOR  Lab 5
  addResult("IMU",     testIMU());             // OPERATOR  Lab 6
  addResult("RANGE",   testRange());           // OPERATOR  Lab 8
  addResult("SERVO",   testServo());           // OPERATOR  Lab 8
  addResult("MOTORS",  testMotors());          // OPERATOR  Lab 8  PIT MODE
  addResult("COMPASS", testCompass());         // OPERATOR  Lab 6

  // sweepBus();                               // +3 option, see Part 4

  // addResult("MIC", testMicrophone());       // Part 2 experiment 2

  endCheckout();                               // health report + verdict
}

// The checkout runs once, at power-up, exactly like the real thing.
// To run it again: press the white RESET button on the board.
void loop() { }