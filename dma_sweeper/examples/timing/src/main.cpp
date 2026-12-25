#include <Arduino.h>

#include <cstdint>

#include "core_pins.h"
#include "imxrt.h"
#include "pins_arduino.h"
#include "wiring.h"

//

#define SWEEPER_PINS {A1, A2, A3, A4, A5, A6, A7, A8}
#define SWEEPER_SAMPLES_PER_PIN_N 8

#include "dmasweeper.hpp"

//

void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, 1);

  Sweeper::init();
  Sweeper::start();
}

uint32_t last_available = ARM_DWT_CYCCNT;

void loop() {
  if (Sweeper::available()) {
    auto now = ARM_DWT_CYCCNT;
    auto delta_cycles = now - last_available;
    auto delta_ns = delta_cycles * (1.0e9f / F_CPU);

    last_available = now;

    auto working_buffer = Sweeper::get();

    Serial.printf("%u,%u\n", (unsigned long)Sweeper::working_buffer_n, (unsigned long)delta_ns);
  }
}
