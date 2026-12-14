#pragma once

#include <stdint.h>

#include "config.h"
#include "fft_processor.h"
#include "telemetry.h"

struct AudioPassthroughStats {
    uint32_t blocksTransferred;
    uint32_t inputPeakLeftAbs[AUDIO_INPUT_COUNT];
    uint32_t inputPeakRightAbs[AUDIO_INPUT_COUNT];
    uint32_t outPeakLeftAbs;
    uint32_t outPeakRightAbs;
    uint8_t  sourceSignalMask;  // Bitmask (AUDIO_SRC_*_BIT) of sources >= detect threshold since last read
};

struct UsbDiagStats {
    float    asrcLevelPct;
    uint32_t asrcWriteDrops;
    uint32_t asrcUnderflows;
    uint32_t usbRxDroppedBytes;
    uint32_t usbResets;
};

class AudioEngine {
public:
    // Initializes all 4 audio inputs and output on ESP32-Host using arduino-audio-tools v1.3.0:
    //   - Codec I2S_NUM_0 (I2SStream RXTX_MODE leader: Analog ADC RX + Analog DAC TX)
    //   - Bluetooth I2S_NUM_1 (I2SStream RX_MODE leader)
    //   - USB Audio (USBAudioStream RX_MODE -> AdaptiveResamplingStream)
    //   - S/PDIF (SPDIFInputESP32 on GPIO 3 -> ResampleStream -> AdaptiveResamplingStream)
    //   - Per-input VolumeStream -> InputMixer<int32_t> -> Master VolumeStream -> Codec DAC
    // Primes the DAC with silence so clocks are active before amplifier startup.
    bool begin();

    // Launches the real-time Core 1 4-input mixer & audio detection task.
    bool startTask();

    // Lock-free setters called from Core 0 to configure per-source gating, mixer, master volume & FFT tap.
    void setAnalogJackConnected(bool connected);
    void setInputMuted(uint8_t inputIdx, bool muted);
    void setInputMix(uint8_t inputIdx, float volumeDb, int8_t panPct, bool muted);
    void setMasterVolume(float volumeDb, bool muted);
    void setFftSource(FftSource src);

    // Lock-free snapshot of per-source peaks & audio detection (clears latched peaks/mask on read).
    AudioPassthroughStats readAndResetStats();

    // Lock-free snapshot of precomputed 64-bin log-spaced FFT magnitudes in dBFS (shared by LCD & Webserver).
    void      readFftSnapshot(FftSnapshot& out) const;
    FftSource fftSource() const;
    uint32_t  fftFrameCount() const;
    uint32_t  fftLastComputeUs() const;

    // Non-destructive status queries (safe from any core).
    uint32_t blocksTransferred() const;
    bool     isUsbMounted() const;
    bool     isUsbStreaming() const;
    uint32_t usbSampleRateHz() const;
    bool         isSpdifLocked() const;
    uint32_t     spdifSampleRateHz() const;
    UsbDiagStats usbDiagStats() const;
};
