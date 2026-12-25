#include <cstddef>
#include <cstdint>
#include <cstring>

#include "ADC.h"
#include "ADC_Module.h"
#include "DMAChannel.h"
#include "avr/pgmspace.h"
#include "imxrt.h"
#include "settings_defines.h"

#ifndef SWEEPER_PINS
#define SWEEPER_PINS {A1, A2, A3, A4}
#endif

#ifndef SWEEPER_SAMPLES_PER_PIN_N
#define SWEEPER_SAMPLES_PER_PIN_N 8
#endif

using sample_t = uint32_t;
using pin_t = uint8_t;

namespace Sweeper {

ADC_Module *__adc = (new ADC())->adc0;

// Reads samples from ADC into memory
DMAChannel __dma_reader{};

// Switches pin read by ADC
DMAChannel __dma_switcher{};

static constexpr size_t __DMA_BUFFERS_N = 2;

constexpr std::size_t __SAMPLES_PER_PIN_N = SWEEPER_SAMPLES_PER_PIN_N;

static constexpr pin_t __pins[] = SWEEPER_PINS;
constexpr std::size_t __PINS_N = sizeof(__pins) / sizeof(__pins[0]);

class WorkingBufferHandle {
  bool *flag;

public:
  sample_t *data;

  WorkingBufferHandle(sample_t *data, bool *flag) : flag(flag), data(data) { *flag = true; }
  ~WorkingBufferHandle() { *flag = false; }
};

static_assert(__PINS_N > 0 && (__PINS_N & (__PINS_N - 1)) == 0,
              "SWEEPER_PINS must contain a power-of-two number of pins");

static DMAMEM volatile uint8_t __switcher_source_buffer[__PINS_N]{};

static DMAMEM volatile sample_t __dma_buffer[__DMA_BUFFERS_N][__SAMPLES_PER_PIN_N][__PINS_N]{};

bool __using_working_buffer{};
bool __working_buffer_new_available{false};
sample_t __working_buffer[__SAMPLES_PER_PIN_N][__PINS_N]{};

const size_t working_buffer_n = sizeof(__working_buffer) / sizeof(sample_t);

uint64_t __sample_i = 0;
void __dma_reader_major_loop() {
  DMA_CINT = __dma_reader.channel;
  __sample_i = (__sample_i + 1) % (__SAMPLES_PER_PIN_N * __DMA_BUFFERS_N);
  if (!__using_working_buffer && (__sample_i % __SAMPLES_PER_PIN_N) == 0) {
    size_t filled_buffer_i =
        (((__sample_i / __SAMPLES_PER_PIN_N) + __DMA_BUFFERS_N - 1) % __DMA_BUFFERS_N);

    arm_dcache_delete((void *)Sweeper::__dma_buffer, sizeof(Sweeper::__dma_buffer));

    memcpy((void *)__working_buffer, (void *)__dma_buffer[filled_buffer_i],
           sizeof(__dma_buffer[filled_buffer_i]));

    __working_buffer_new_available = true;
  }
}

void __init_dma_reader() {
  // The reader DMA copies ADC samples from the ADC's reading register to the
  // `samples` array. The `samples` array is grouped by sample index, i.e.:
  // {[(pin 0, sample 0), (pin 1, sample 0)], [(pin 0, sample 1), (pin 1,
  // sample 1)], ...}
  //
  // One major loop transfers one group of samples. Each minor loop transfers
  // the last-read sample. The last-read sample is always the sample read from
  // the pin selected by the switcher DMA channel.
  //
  // The ADC automatically requests service for this channel through the
  // DMAMUX, as soon as a new sample is available. Note that the ADC samples
  // continously and is also independent of the CPU, just like the rest of
  // DMA.

  // ---------- C/BITER ------------
  __dma_reader.TCD->BITER = __PINS_N;  // Number of minor loop iterations per major loop
  __dma_reader.TCD->BITER =            // Link Minor Loop completion to request service
                                       // on Switcher DMA
      (__dma_reader.TCD->BITER & ~DMA_TCD_BITER_ELINKYES_LINKCH_MASK) |
      DMA_TCD_BITER_ELINKYES_LINKCH(__dma_switcher.channel) | DMA_TCD_BITER_ELINKYES_ELINK;
  __dma_reader.TCD->CITER =
      __dma_reader.TCD->BITER;  // Set CITER to match BITER, as required by the ref. manual

  // ----------- NBYTES ------------
  __dma_reader.TCD->NBYTES =
      sizeof(sample_t);  // Number of bytes transferred per minor loop iteration

  // ----------- Source ------------
  __dma_reader.TCD->SADDR = &ADC1_R0;                     // ADC reading register
  __dma_reader.TCD->ATTR_SRC |= DMA_TCD_ATTR_SIZE_32BIT;  // Size of the register

  // --------- Destination ---------
  __dma_reader.TCD->DADDR = __dma_buffer;                 // Beginning of samples array
  __dma_reader.TCD->ATTR_DST |= DMA_TCD_ATTR_SIZE_32BIT;  // Size of the ADC register
  const size_t doff = sizeof(sample_t);                   // Next sample of the array
  __dma_reader.TCD->DOFF = doff;                          //
  __dma_reader.TCD->ATTR_DST |=                           // Wrap back to start of __dma_buffer
      ((31 - __builtin_clz(sizeof(__dma_buffer))) << 3);

  // ----------- DMAMUX ------------
  volatile uint32_t *mux = &DMAMUX_CHCFG0 + __dma_reader.channel;  // Get register for this channel
  *mux = 0;                                                        // Reset to zeros
  *mux = (DMAMUX_SOURCE_ADC1 & 0x7F) | DMAMUX_CHCFG_ENBL;  // Set request source to ADC1's slot

  // ------------- CSR -------------
  // Link Major loop to Switcher DMA, because minor loop linking does not
  // trigger on the last minor loop of major loop
  __dma_reader.TCD->CSR &= ~(DMA_TCD_CSR_MAJORLINKCH_MASK | DMA_TCD_CSR_DONE);
  __dma_reader.TCD->CSR |= DMA_TCD_CSR_MAJORLINKCH(__dma_switcher.channel);
  __dma_reader.TCD->CSR |= DMA_TCD_CSR_MAJORELINK;

  __dma_reader.interruptAtCompletion();
  __dma_reader.attachInterrupt(__dma_reader_major_loop);

  // ------------- ERQ -------------
  DMA_SERQ = __dma_reader.channel;  // Enable the channel
}

void __init_dma_switcher() {
  // The switcher DMA copies pin numbers (see below) from an array to the
  // ADC's pin selection register. Every minor loop (i.e. every service
  // request), the eDMA writes the next pin's number to the selection
  // register, wrapping back to the first pin at major loop completion.

  // ------------- Pins -------------
  // Magic code that translates the actual pin numbers to their respective
  // values, to be written to the ADC's pin selection register
  for (size_t pin_i = 0; pin_i < __PINS_N; pin_i++) {
    auto pin = __pins[pin_i];
    Serial.println(pin);
    const uint8_t sc1a_pin = ADC::channel2sc1aADC0[pin];
    __switcher_source_buffer[pin_i] = (sc1a_pin & ADC_SC1A_CHANNELS) + false * ADC_HC_AIEN;
  }

  arm_dcache_flush((void *)__switcher_source_buffer, sizeof(__switcher_source_buffer));

  // ---------- C/BITER ------------
  __dma_switcher.TCD->BITER = __PINS_N;  // Run the minor loop `PINS_N` times.
  __dma_switcher.TCD->CITER = __dma_switcher.TCD->BITER;

  // Bytes per minor loop (NBYTES)
  __dma_switcher.TCD->NBYTES = sizeof(pin_t);

  // ----------- Source ------------
  __dma_switcher.TCD->SADDR = __switcher_source_buffer;
  __dma_switcher.TCD->ATTR_SRC = DMA_TCD_ATTR_SIZE_8BIT;
  __dma_switcher.TCD->SOFF = sizeof(pin_t);
  __dma_switcher.TCD->SLAST = -__PINS_N * sizeof(pin_t);

  // --------- Destination ---------
  __dma_switcher.TCD->DADDR = &ADC1_HC0;
  __dma_switcher.TCD->ATTR_DST = DMA_TCD_ATTR_SIZE_8BIT;
  __dma_switcher.TCD->DOFF = 0;
  __dma_switcher.TCD->DLASTSGA = 0;

  // ------------- ERQ -------------
  DMA_SERQ = __dma_switcher.channel;
}

void __init_pins() {
  for (size_t pin_i = 0; pin_i < __PINS_N; pin_i++) {
    auto pin = __pins[pin_i];
    pinMode(pin, INPUT);
  }
}

void __init_adc() {
  __adc->setResolution(12);
  __adc->setConversionSpeed(ADC_CONVERSION_SPEED::VERY_HIGH_SPEED);
  __adc->setSamplingSpeed(ADC_SAMPLING_SPEED::VERY_HIGH_SPEED);
  __adc->enableDMA();
}

void __start_adc() { __adc->startContinuous(__pins[0]); }

void init() {
  // Zero-out samples array
  memset((void *)__dma_buffer, 0, sizeof(__dma_buffer));
  arm_dcache_flush((void *)__dma_buffer, sizeof(__dma_buffer));

  __init_dma_reader();
  __init_dma_switcher();

  __init_pins();
  __init_adc();
}

void start() { __start_adc(); }

WorkingBufferHandle get() {
  __working_buffer_new_available = false;
  return WorkingBufferHandle((sample_t *)__working_buffer, &__using_working_buffer);
}

bool available() { return __working_buffer_new_available; }

};  // namespace Sweeper
