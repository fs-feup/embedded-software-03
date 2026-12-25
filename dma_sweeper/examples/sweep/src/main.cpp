#include "core_pins.h"
#include "pins_arduino.h"
#include "wiring.h"
#include <Arduino.h>
#include <cstdint>
#include <cstdio>
#include <cstring>

//

#define SWEEPER_PINS {A1, A2, A1, A3, A1, A4, A1, A1}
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

void print_samples(
	volatile uint32_t *samples, uint32_t pin_i, size_t pins_n, size_t samples_n
) {
	for (size_t i = pin_i; i < samples_n; i += pins_n) {
		Serial.printf("%4u ", samples[i]);
	}
}

void loop() {

	// Keep `working_buffer` object limited the if statement's scope, so it gets
	// destroyed once it is no longer needed. The working buffer is not updated
	// for as long as the `WorkingBufferHandle` object lives.
	if (Sweeper::available()) {
		auto working_buffer = Sweeper::get();
		for (size_t pin_i = 0; pin_i < Sweeper::__PINS_N; pin_i++) {
			Serial.printf(
				"[Pin %2llu] > ", (unsigned long long)(Sweeper::__pins[pin_i])
			);
			print_samples(
				working_buffer.data, (pin_i + 1) % Sweeper::__PINS_N,
				Sweeper::__PINS_N,
				Sweeper::__SAMPLES_PER_PIN_N * Sweeper::__PINS_N
			);
			Serial.println();
		}
		Serial.println();
	}

	delay(1);
}
