#pragma once

#include <stddef.h>
#include <stdint.h>

class AudioEngine;
class BoardHw;
class SettingsStore;
class UiManager;
class WebManager;

enum class DebugGenType : uint8_t {
    Off     = 0,
    Sine    = 1,
    Square  = 2,
    Saw     = 3,
    White   = 4,
    Pink    = 5,
    Ramp    = 6,
    Dual    = 7,
    Sweep   = 8,
    Silence = 9,
};

enum class DebugGenInject : uint8_t {
    PreEq      = 0,  // Replaces post-InputMixer mix buffer before EQ Pre-Gain & 10-Band EQ
    PostEq     = 1,  // Replaces post-MasterVol output buffer right before DAC + USB TX
    InputBt    = 2,  // Replaces Bluetooth input slot before per-input VolumeStream & InputMixer
    InputAna   = 3,  // Replaces Analog input slot before per-input VolumeStream & InputMixer
    InputUsb   = 4,  // Replaces USB input slot before per-input VolumeStream & InputMixer
    InputSpdif = 5,  // Replaces S/PDIF input slot before per-input VolumeStream & InputMixer
};

enum class DebugGenChannel : uint8_t {
    Both  = 0,
    Left  = 1,
    Right = 2,
};

enum class DebugQaTap : uint8_t {
    Output    = 0,
    PreEq     = 1,
    Bluetooth = 2,
    Analog    = 3,
    Usb       = 4,
    Spdif     = 5,
};

class AudioDebug {
public:
    // Initializes all arduino-audio-tools SoundGenerators and QualityAnalysisStream
    // once during setup() so Core 1 never performs dynamic allocations.
    bool begin();

    // Starts the Core 0 QualityAnalysisStream worker task and Core 0 UART0 CLI task.
    bool startTasks(AudioEngine& audio,
                    BoardHw& hw,
                    SettingsStore& settings,
                    UiManager& ui,
                    WebManager& web);

    // -----------------------------------------------------------------------
    // Core 1 real-time hooks (strictly lock-free, zero heap allocation)
    // -----------------------------------------------------------------------
    bool           isGeneratorActive() const;
    DebugGenInject generatorInjectPoint() const;
    void           generateBlock(int32_t* dstStereo, size_t frameCount);

    bool       isQaEnabled() const;
    DebugQaTap qaTap() const;
    void       pushQaBlock(const int32_t* stereoSamples, size_t frameCount);
};
