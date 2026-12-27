# 📚 DMA Sweeper Library

Samples ADC at very high rates on multiple pins using DMA on Teensy 4.0/4.1.

See [this example](examples/timing) for an idea of real-world sampling rates when using this library.

### ⚡ Usage

#### Configuration

Two macros are used to configure this library:

- `SWEEPER_PINS` expands to a brace-enclosed initializer list of analog pin identifiers to read from (e.g. `{A1, A2, A3, A4}`). Readings inside each sample group are ordered according to the order of this list.

> [!WARNING]
> `SWEEPER_PINS` must contain a power-of-two number of pins.

- `SWEEPER_SAMPLES_PER_PIN_N` defines the number of samples taken for each pin (i.e. number of sample groups per working buffer).

#### Initialization

`Sweeper::init()` configures the DMA channels and initializes the pins and the ADC.

`Sweeper::start()` starts the ADC on continuous conversion mode. The ADC triggers the **Reader** channel on every conversion, so this kicks off the whole process.

#### Accessing Sample Data

The library exposes the working buffer through a `WorkingBufferHandle` object. On construction, this object sets a flag inside the library that stops the working buffer from being updated, acting as a sort of mutex lock. This usage flag is unset once the object is destroyed, such as when it goes out of scope.

Before getting a `WorkingBufferHandle`, check if new data is available using `Sweeper::available()`. If it returns true, call `Sweeper::get()` to get a `WorkingBufferHandle` instance.

### 🎓 How it Works

This library uses ADC0 and two DMA channels.

#### **Switcher** channel

On every minor loop iteration, copies a pin code from the static pin code buffer to the `HC0` register of the ADC, switching which pin the ADC reads from.

The **Switcher** channel is triggered after each iteration of the **Reader** channel's minor loop.

#### **Reader** channel

Takes the value in the `R0` (latest conversion) register of the ADC and copies it to the main buffer in RAM2 (`__dma_buffer`) on every minor loop iteration.

The main buffer is made up of two equal halves. The DMA writes to the buffer sequentially from start to finish, and triggers a conditional copy to a working buffer (`__working_buffer`) every time it completes one of the halves.

The copy from the just-filled half of `__dma_buffer` to `__working_buffer` only happens if the `__using_working_buffer` flag is `false`. Using a working buffer ensures processing is always performed on one full and continuous array of samples.

Combined with the **Switcher** channel, the resulting samples are written to memory in **sample groups**, with each group containing one sample from each pin, in the same order as configured in `SWEEPER_PINS`.

The **Reader** channel is triggered by the ADC itself after each conversion, through the DMAMUX.
