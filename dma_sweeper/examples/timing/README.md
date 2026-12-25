# ⌛ Timing Measurement Example

Measures time between new sample buffers. This example writes lines in the `<number of samples per buffer>,<sampling time (ns)>` format to serial.

### ⚡ Results on Teensy 4.1

The following results were observed on a Teensy 4.1 board, by compiling this example with different `SWEEPER_SAMPLES_PER_PIN_N` values, with the same 8 pins. Each row represents a run with a unique value in `SWEEPER_SAMPLES_PER_PIN_N`.

| Samples per Buffer | Buffer Time [^1] (ns) | Sample Time [^2] (ns) | Buffer Frequency [^3] (Hz) |
| -----------------: | --------------------: | --------------------: | -------------------------: |
|              32768 |              54470826 |                  1662 |                601569.7283 |
|               4096 |               6785706 |                  1657 |                603621.7897 |
|               2048 |               3392853 |                  1657 |                603621.7897 |
|               1024 |               1696426 |                  1657 |                603621.9676 |
|                512 |                848213 |                  1657 |                603621.9676 |
|                256 |                424106 |                  1657 |                603622.6792 |
|                128 |                212053 |                  1657 |                603622.6792 |
|                 64 |                106026 |                  1657 |                603625.5258 |
|                 32 |                 53013 |                  1657 |                603625.5258 |
|                 16 |                 26506 |                  1657 |                603636.9124 |

[^1] — elapsed time between one buffer becoming available and the next.\
[^2] — average sampling time, obtained by dividing `Buffer Time` by `Samples per Buffer`.\
[^3] — how frequently new samples are taken, obtained with (1/`Sample Time`)*10^9.

As expected, frequency remains the same throughout buffer sizes. These results should be representative of real-world usage, so long as the working buffer is never locked for longer than `Buffer Time`.
