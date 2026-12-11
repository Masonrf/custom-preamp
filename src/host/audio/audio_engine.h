#pragma once

#include <stdint.h>

struct AudioPassthroughStats {
    uint32_t blocksTransferred;
    uint32_t peakLeftAbs;
    uint32_t peakRightAbs;
};

class AudioEngine {
public:
    // Initializes Codec I2S_NUM_0 (RXTX_MODE leader) and BT I2S_NUM_1 (RX_MODE leader),
    // primes the DAC with silence so clocks are active before amplifier release.
    bool begin();

    // Launches the real-time Core 1 audio passthrough task (BT I2S -> Codec I2S TX).
    bool startTask();

    // Lock-free snapshot of passthrough activity (clears peak hold on read).
    AudioPassthroughStats readAndResetStats();

    // Non-destructive read of total transferred audio blocks.
    uint32_t blocksTransferred() const;
};
