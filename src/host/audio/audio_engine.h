#pragma once

#include <stdint.h>

#include "audio_debug.h"
#include "config.h"
#include "eq_types.h"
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

struct AudioMetersSnapshot {
    float inputPeakDbL[AUDIO_INPUT_COUNT];
    float inputPeakDbR[AUDIO_INPUT_COUNT];
    float outPeakDbL;
    float outPeakDbR;
};

struct UsbDiagStats {
    float    asrcLevelPct;
    uint32_t asrcWriteDrops;
    uint32_t asrcUnderflows;
    uint32_t usbRxDroppedBytes;
    uint32_t usbResets;
    float    txAsrcLevelPct;
    uint32_t txOverruns;
    uint32_t txUnderflows;
    uint32_t txBytesSent;
    uint32_t txXferCount;
    bool     txArmed;
};

class AudioEngine {
public:
    // Initializes all 4 audio inputs and outputs on ESP32-Host using arduino-audio-tools v1.3.0:
    //   - Codec I2S_NUM_0 (I2SStream RXTX_MODE leader: Analog ADC RX + Analog DAC TX, 96 kHz / 32-bit)
    //   - Bluetooth I2S_NUM_1 (I2SStream RX_MODE leader, 96 kHz / 32-bit)
    //   - USB Audio full-duplex (USBAudioStream RXTX_MODE at 48 kHz / 24-bit stereo:
    //       RX: 24b->32b -> ResampleStream 48k->96k -> AdaptiveResamplingStream
    //       TX: post-MasterVol output stream -> ResampleStream 96k->48k -> AdaptiveResamplingStream -> 32b->24b)
    //   - S/PDIF (SPDIFInputESP32 on GPIO 3 -> ResampleStream -> AdaptiveResamplingStream)
    //   - Per-input VolumeStream -> InputMixer<int32_t> -> EQ Auto Pre-Gain VolumeStream
    //     -> 10-Band Cytomic TPT SVF EQ (ModifyingStream) -> Master Vol/Pan VolumeStream -> Codec DAC + USB TX
    // Primes the DAC with silence so clocks are active before amplifier startup.
    // usbProductName sets the USB Audio device name (and derives a deterministic USB serial
    // so host OSes refresh the displayed name when the Amplifier Name changes).
    bool begin(const char* usbProductName = DEFAULT_DEVICE_NAME);

    // Launches the real-time Core 1 4-input mixer, EQ & audio detection task plus Core 0 I/O tasks.
    bool startTask();

    // Attaches optional Core 1 debug hooks (audio-tools SoundGenerators & QualityAnalysisStream tap).
    void setDebug(AudioDebug* debug);

    // Core 0 OTA bus handoff & safety pause helpers (synchronized with Core 1 audio_rt):
    //   - suspendBtI2s / resumeBtI2s: releases I2S_NUM_1 (GPIO 16/17/18) for BT UART OTA & restores it after.
    //   - suspendAudioForHostOta: pauses Core 1 I2S/DSP loop during Host SPI-flash writes.
    bool suspendBtI2s();
    bool resumeBtI2s();
    void suspendAudioForHostOta(bool suspend);

    // Thread-safe Core 0 setters (lock-free Core 1 handoff) for mixer, EQ, master vol/pan & FFT tap.
    void setAnalogJackConnected(bool connected);
    void setInputMuted(uint8_t inputIdx, bool muted);
    void setInputMix(uint8_t inputIdx, float volumeDb, int8_t panPct, bool muted);
    void setMasterVolume(float volumeDb, int8_t panPct, bool muted);
    void setMasterVolume(float volumeDb, bool muted);
    void setMasterPan(int8_t panPct);
    void setEqConfig(const EqConfig& cfg);
    void setFftSource(FftSource src);

    // Exact Cytomic TPT SVF EQ & control shadow queries (Core 0 safe).
    float eqPeakBoostDb() const;
    float evalEqResponseDb(float freqHz) const;
    void  copyEqStages(EqStageCoeffs out[EQ_BAND_COUNT],
                       bool& outBypassed,
                       float& outPeakBoostDb) const;
    void  getEqConfig(EqConfig& out) const;
    float masterVolumeDb() const;
    int8_t masterPan() const;
    bool  masterMuted() const;

    // Lock-free snapshot of per-source peaks & audio detection (clears latched peaks/mask on read).
    AudioPassthroughStats readAndResetStats();

    // Non-destructive latest meter levels in dBFS (safe for UART CLI without stealing UI latches).
    AudioMetersSnapshot readLatestMetersDb() const;

    // Lock-free snapshot of precomputed 32-bin log-spaced FFT magnitudes in dBFS (shared by LCD & Webserver).
    void      readFftSnapshot(FftSnapshot& out) const;
    FftSource fftSource() const;
    uint32_t  fftFrameCount() const;
    uint32_t  fftLastComputeUs() const;

    // Non-destructive status queries (safe from any core).
    uint32_t     blocksTransferred() const;
    bool         isUsbMounted() const;
    bool         isUsbStreaming() const;
    bool         isUsbTxStreaming() const;
    uint32_t     usbSampleRateHz() const;
    bool         isSpdifLocked() const;
    uint32_t     spdifSampleRateHz() const;
    UsbDiagStats usbDiagStats() const;
};
