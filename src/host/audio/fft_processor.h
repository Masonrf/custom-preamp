#pragma once

#include <stddef.h>
#include <stdint.h>

#include "config.h"
#include "telemetry.h"

struct FftSnapshot {
    int8_t    binsDb[FFT_LOG_BINS]; // 32 precomputed log-spaced bins in dBFS (-100..0)
    FftSource source;               // Source tap this frame was computed from
    uint32_t  frameSeq;             // Monotonically increasing frame counter
};

// Shared Core 0 FFT & 32-bin log-dB monitoring processor:
//   - Lock-free single-frame contiguous capture buffer fed from Core 1 real-time audio loop
//   - Core 0 low-priority task runs:
//       ChannelFormatConverterStream (96 kHz stereo -> mono)
//       -> ResampleStream (96 kHz -> 48 kHz mono, step_size = 2.0)
//       -> AudioRealFFT (4096-pt @ 48 kHz, Buffered Kaiser(13.5) window, ~10 fps)
//       -> 32 log-spaced dBFS bins (20 Hz - 20 kHz, -100..0 dBFS)
//   - Publishes precomputed 32-bin array into a lock-free double-buffered snapshot
//     consumed directly by both the LCD UI and Webserver.
class FftProcessor {
public:
    bool begin();
    bool startTask();

    // Select active FFT tap (BT, Analog, USB, SPDIF, Output). Thread-safe from any core.
    void      setSource(FftSource src);
    FftSource source() const;

    // Called from Core 1 real-time audio loop with the selected source's 96 kHz / 32-bit stereo block.
    // Strictly lock-free, non-blocking, and zero-allocation.
    void pushStereoBlock(const int32_t* interleavedStereo, size_t frameCount);

    // Lock-free tear-free copy of the latest precomputed 64-bin dBFS snapshot (safe from any core).
    void readSnapshot(FftSnapshot& out) const;

    // Monotonic frame counter & last compute time (us) for observability.
    uint32_t frameCount() const;
    uint32_t lastComputeUs() const;
};
