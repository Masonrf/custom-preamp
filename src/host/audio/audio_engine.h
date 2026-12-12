#pragma once

#include <stdint.h>

#include "config.h"
#include "telemetry.h"

struct AudioPassthroughStats {
    uint32_t blocksTransferred;
    uint32_t inputPeakLeftAbs[AUDIO_INPUT_COUNT];
    uint32_t inputPeakRightAbs[AUDIO_INPUT_COUNT];
    uint32_t outPeakLeftAbs;
    uint32_t outPeakRightAbs;
    uint8_t  sourceSignalMask;  // Bitmask (AUDIO_SRC_*_BIT) of sources >= detect threshold since last read
};

class AudioEngine {
public:
    // Initializes Codec I2S_NUM_0 (RXTX_MODE leader) and BT I2S_NUM_1 (RX_MODE leader),
    // primes the DAC with silence so clocks are active before amplifier startup.
    bool begin();

    // Launches the real-time Core 1 audio task (BT I2S1 + Codec ADC RX -> Codec DAC TX).
    bool startTask();

    // Lock-free setters called from Core 0 to gate per-source detection & apply master volume on Core 1.
    void setAnalogJackConnected(bool connected);
    void setInputMuted(uint8_t inputIdx, bool muted);
    void setMasterVolume(float volumeDb, bool muted);

    // Lock-free snapshot of per-source peaks & audio detection (clears latched peaks/mask on read).
    AudioPassthroughStats readAndResetStats();

    // Non-destructive read of total transferred audio blocks.
    uint32_t blocksTransferred() const;
};
