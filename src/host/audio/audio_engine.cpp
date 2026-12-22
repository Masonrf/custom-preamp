#pragma GCC optimize("O3")
#include "audio_engine.h"

#include <Arduino.h>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <driver/rtc_io.h>
#include <esp_heap_caps.h>
#include <freertos/idf_additions.h>

// Compile out LOGD/TRACED in this hot audio translation unit (keeping LOGI/LOGW/LOGE active).
#define NO_TRACED
#include "AudioTools/CoreAudio/AudioLogger.h"
#undef LOGD
#define LOGD(...)

#include "AudioTools.h"
#include "AudioTools/Communication/USB/USBAudioStream.h"

#include "a_weighting.h"
#include "bt_ota_protocol.h"
#include "config.h"
#include "parametric_eq.h"
#include "pins_host.h"
#include "spsc_ring.h"
#include "spdif_input_esp32.h"
#include "stereo_asrc.h"
#include "telemetry.h"

namespace {

using namespace audio_tools;

constexpr size_t   kBlockFrames        = 256u;  // 256 stereo 32-bit frames = 2048 B (~2.67 ms at 96 kHz)
constexpr size_t   kBlockSamples       = kBlockFrames * AUDIO_CHANNELS;
constexpr size_t   kBlockBytes         = kBlockSamples * sizeof(int32_t);
constexpr uint32_t kUsbSampleRate      = 48000u;  // 48 kHz / 24-bit full-duplex fits ESP32-S3 1024 B DWC2 FIFO & FS USB
constexpr uint8_t  kUsbBitsPerSample   = 24u;
constexpr size_t   kUsbFrameBytes      = AUDIO_CHANNELS * 3u;  // 6 B/frame (packed 24-bit stereo LE)
constexpr uint8_t  kUsbFifoPackets     = 12u;     // 12 * 294 B = 3528 B <= 4096 B -> keeps TinyUSB BufferRTOS in internal SRAM!
constexpr size_t   kUsbTxFifoBytes     = static_cast<size_t>(kUsbFifoPackets) * 294u;
constexpr size_t   kUsbAsrcFrames      = 1024u;   // 8192 B internal SRAM (~21.3 ms at 48 kHz; +/-10.7 ms jitter margin)
constexpr size_t   kUsbTxRawRingBytes  = 16384u;  // 8 blocks (~21.3 ms at 96 kHz/32-bit) Core 1 -> Core 0 PSRAM SPSC
constexpr size_t   kSpdifAsrcFrames    = 2048u;   // 16384 B PSRAM (~21.3 ms at 96 kHz, ~42.7 ms at 48 kHz)
constexpr size_t   kFeedChunkBytes     = 2048u;   // 256 stereo 32-bit frames (~2.67 ms at 96 kHz)
constexpr uint32_t kUsbIdleTimeoutMs   = 80u;

// Digital sources (BT, USB, SPDIF): any non-zero sample triggers detection.
// Analog ADC (Source 1): -80 dBFS in signed 32-bit magnitude: 10^(-80/20) * 2^31 = 214,748.
constexpr uint32_t kDigitalDetectThresholdAbs = AUDIO_DETECT_DIGITAL_MIN_ABS;
constexpr uint32_t kAnalogDetectThresholdAbs  = 214748u;
constexpr float    kHalfPi                    = 1.5707963267948966f;

const AudioInfo kHostAudioInfo(AUDIO_SAMPLE_RATE, AUDIO_CHANNELS, AUDIO_BITS_PER_SAMPLE);

// Bit-exact 24-bit packed LE <-> signed 32-bit left-justified PCM helpers (zero float overflow)
inline void unpack24LEToInt32(const uint8_t* src, int32_t* dst, size_t sampleCount) {
    for (size_t i = 0; i < sampleCount; ++i) {
        const uint32_t b0 = src[i * 3u + 0u];
        const uint32_t b1 = src[i * 3u + 1u];
        const uint32_t b2 = src[i * 3u + 2u];
        dst[i] = static_cast<int32_t>((b0 << 8) | (b1 << 16) | (b2 << 24));
    }
}

inline void packInt32To24LE(const int32_t* src, uint8_t* dst, size_t sampleCount) {
    for (size_t i = 0; i < sampleCount; ++i) {
        int32_t s = src[i];
        if (s <= (INT32_MAX - 128)) {
            s += 128;  // Round to nearest 24-bit code without positive overflow
        }
        const uint32_t u = static_cast<uint32_t>(s);
        dst[i * 3u + 0u] = static_cast<uint8_t>((u >> 8) & 0xFFu);
        dst[i * 3u + 1u] = static_cast<uint8_t>((u >> 16) & 0xFFu);
        dst[i * 3u + 2u] = static_cast<uint8_t>((u >> 24) & 0xFFu);
    }
}

// Fast overflow-safe 2:1 stereo averaging decimator (96 kHz -> 48 kHz, Core 0)
inline size_t decimate2xStereoInt32(const int32_t* src, size_t srcFrames, int32_t* dst) {
    const size_t outFrames = srcFrames / 2u;
    for (size_t i = 0; i < outFrames; ++i) {
        const int32_t l0 = src[i * 4u + 0u];
        const int32_t r0 = src[i * 4u + 1u];
        const int32_t l1 = src[i * 4u + 2u];
        const int32_t r1 = src[i * 4u + 3u];
        dst[i * 2u + 0u] = (l0 >> 1) + (l1 >> 1) + ((l0 & l1) & 1);
        dst[i * 2u + 1u] = (r0 >> 1) + (r1 >> 1) + ((r0 & r1) & 1);
    }
    return outFrames;
}

inline float abs32ToDb(uint32_t peakAbs) {
    if (peakAbs == 0u) return -100.0f;
    const float norm = static_cast<float>(peakAbs) / 2147483648.0f;
    const float db   = 20.0f * log10f(norm);
    return (db < -100.0f) ? -100.0f : db;
}

// ---------------------------------------------------------------------------
// Logarithmic -80 dB .. 0 dB VolumeControl for audio_tools::VolumeStream
// Maps normalized vol [0.00 .. 1.00] -> -80 dB .. 0 dB, muting to 0.0 at <= 0.0
// ---------------------------------------------------------------------------
class DbLogVolumeControl : public VolumeControl {
public:
    float getVolumeFactor(float volume) override {
        if (volume <= 0.0f) return 0.0f;
        if (volume >= 1.0f) return 1.0f;
        const float db = VOLUME_MIN_DB + volume * (VOLUME_MAX_DB - VOLUME_MIN_DB);
        return powf(10.0f, db / 20.0f);
    }
};

// EQ Auto Pre-Gain VolumeControl for audio_tools::VolumeStream
// Maps normalized vol [0.00 .. 1.00] -> -50 dB .. 0 dB (0.5 dB/step matching VolumeStream's 0.01 quantization).
// At 1.00 (0 dB boost), VolumeStream detects unity gain and skips per-sample scaling entirely.
class PreGainDbVolumeControl : public VolumeControl {
public:
    static constexpr float kMinDb = -50.0f;

    float getVolumeFactor(float volume) override {
        if (volume >= 1.0f) return 1.0f;
        if (volume <= 0.0f) return powf(10.0f, kMinDb / 20.0f);
        const float db = kMinDb + volume * (0.0f - kMinDb);
        return powf(10.0f, db / 20.0f);
    }
};

// Lightweight zero-copy AudioStream adapter over a static per-block buffer for InputMixer / VolumeStream
class BlockReadStream : public AudioStream {
public:
    void setBlock(const int32_t* data, size_t byteLen) {
        buf_ = reinterpret_cast<const uint8_t*>(data);
        len_ = byteLen;
        pos_ = 0u;
    }

    size_t readBytes(uint8_t* dst, size_t len) override {
        if (buf_ == nullptr || pos_ >= len_ || len == 0u) return 0u;
        const size_t avail = len_ - pos_;
        const size_t n = (len < avail) ? len : avail;
        std::memcpy(dst, buf_ + pos_, n);
        pos_ += n;
        return n;
    }

    int available() override {
        return (buf_ == nullptr || pos_ >= len_) ? 0 : static_cast<int>(len_ - pos_);
    }

private:
    const uint8_t* buf_ = nullptr;
    size_t         len_ = 0u;
    size_t         pos_ = 0u;
};

// Helper to place non-flash-writing Core 0 FreeRTOS task stacks in Octal PSRAM (saves internal SRAM)
BaseType_t createCore0PsramTask(TaskFunction_t fn,
                                const char* name,
                                uint32_t stackBytes,
                                void* param,
                                UBaseType_t prio,
                                TaskHandle_t* outHandle) {
    BaseType_t ok = xTaskCreatePinnedToCoreWithCaps(
        fn, name, stackBytes, param, prio, outHandle, 0, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (ok != pdPASS) {
        ok = xTaskCreatePinnedToCore(fn, name, stackBytes, param, prio, outHandle, 0);
    }
    return ok;
}

// ---------------------------------------------------------------------------
// Hardware Audio Streams & Custom Lock-Free Cubic Hermite ASRCs
// ---------------------------------------------------------------------------
I2SStream      g_codecI2s;   // I2S_NUM_0: TI TAC5242 full-duplex (RXTX_MODE) leader
I2SStream      g_btI2s;      // I2S_NUM_1: ESP32-BT RX_MODE leader
USBAudioStream g_usbStream;  // audio-tools v1.3.0 USBAudioStream (USBAudioDeviceESP32)
SPDIFInput     g_spdifIn;    // RMT RX on GPIO 3 (SPDIFInputESP32)

// Static USB identity strings (must remain valid for the lifetime of TinyUSB)
char g_usbProductName[33] = "mason-preamp";
char g_usbSerialStr[16]   = "PA-00000001";

// Lock-free SPSC Cubic Hermite ASRC for USB RX (48 kHz -> 96 kHz + ppm drift in one pass, internal SRAM ring)
StereoAsrc g_usbAsrc;

// Direct USB TX Debug Capture Path (NO ASRC — device-paced async ISO IN endpoint):
// Core 1 audio_rt -> PSRAM SpscByteRing -> Core 0 inline 2:1 decimator -> pack 24b -> USBAudioStream
SpscByteRing<kUsbTxRawRingBytes> g_usbTxRawRing;

// Optional Core 1 debug hook (generators & QualityAnalysisStream tap)
AudioDebug* g_debug = nullptr;

// Lock-free SPSC Cubic Hermite ASRC for S/PDIF RX (32/44.1/48/88.2/96 kHz -> 96 kHz + ppm drift in one pass, PSRAM ring)
StereoAsrc g_spdifAsrc;

// Per-input VolumeStream + InputMixer<int32_t> + Output Pipeline (EQ Pre-Gain -> TPT SVF EQ -> Master Vol/Pan)
DbLogVolumeControl     g_dbVolumeCtrl;
PreGainDbVolumeControl g_preGainVolCtrl;
BlockReadStream        g_inputBlockStreams[AUDIO_INPUT_COUNT];
VolumeStream           g_inputVolStreams[AUDIO_INPUT_COUNT];
InputMixer<int32_t>    g_inputMixer;
BlockReadStream        g_mixBlockStream;
VolumeStream           g_eqPreGainStream;
ParametricEqStream     g_eqStream;
VolumeStream           g_masterVolStream;
Pipeline               g_outPipeline;
VolumeMeter            g_inputMeters[AUDIO_INPUT_COUNT];
VolumeMeter            g_outMeter;
StereoAWeightingFilter g_inAWeight[AUDIO_INPUT_COUNT];
StereoAWeightingFilter g_outAWeight;
FftProcessor           g_fft;

// Static internal-SRAM audio block buffers for Core 1 (never PSRAM, never heap-allocated)
int32_t g_inputBufs[AUDIO_INPUT_COUNT][kBlockSamples];
int32_t g_mixBuf[kBlockSamples];
int32_t g_outBuf[kBlockSamples];

// Lock-free SPSC ring of continuous 2:1 decimated (48 kHz) BT/Analog/Output blocks for Core 0
// A-weighted VolumeMeter task (~24.6 KB in PSRAM; ~21.3 ms buffering).
constexpr uint32_t kMeterDecimRate    = AUDIO_SAMPLE_RATE / 2u;  // 48 kHz
constexpr size_t   kMeterDecimFrames  = kBlockFrames / 2u;       // 128 stereo frames per Core 1 block
constexpr size_t   kMeterDecimSamples = kMeterDecimFrames * AUDIO_CHANNELS;
constexpr size_t   kMeterRingSlots    = 8u;                      // Power of 2
static_assert((kMeterRingSlots & (kMeterRingSlots - 1u)) == 0u, "kMeterRingSlots must be power of 2");

struct MeterRingSlot {
    int32_t  bt[kMeterDecimSamples];
    int32_t  ana[kMeterDecimSamples];
    int32_t  out[kMeterDecimSamples];
    uint16_t frameCount;
    bool     jackIn;
};
MeterRingSlot*         g_meterRing       = nullptr;
std::atomic<uint32_t>  g_meterRingHead{0};
std::atomic<uint32_t>  g_meterRingTail{0};
TaskHandle_t           g_meterTaskHandle = nullptr;

// Cross-core USB, S/PDIF & OTA pause coordination
std::atomic<bool>     g_btI2sPauseReq{false};
std::atomic<bool>     g_btI2sPaused{false};
std::atomic<bool>     g_hostOtaPauseReq{false};
std::atomic<bool>     g_hostOtaPaused{false};
std::atomic<bool>     g_usbReady{false};
std::atomic<bool>     g_usbFeedActive{false};
std::atomic<uint32_t> g_usbPendingRate{kUsbSampleRate};
std::atomic<bool>     g_usbReconfigRequested{false};
std::atomic<bool>     g_usbResetRequested{false};
std::atomic<bool>     g_usbFeedPaused{false};
std::atomic<uint32_t> g_usbResets{0};

std::atomic<bool>     g_usbTxStreaming{false};
std::atomic<float>    g_usbTxFifoLevelPct{0.0f};
std::atomic<uint32_t> g_usbTxOverruns{0};
std::atomic<uint32_t> g_usbTxUnderflows{0};
std::atomic<uint32_t> g_usbTxBytesSent{0};

class UsbRateObserver : public AudioInfoSupport {
public:
    void setAudioInfo(AudioInfo info) override {
        if (info.sample_rate > 0) {
            g_usbPendingRate.store(static_cast<uint32_t>(info.sample_rate), std::memory_order_release);
            g_usbReconfigRequested.store(true, std::memory_order_release);
        }
    }
    AudioInfo audioInfo() override {
        return AudioInfo(g_usbPendingRate.load(std::memory_order_acquire),
                         AUDIO_CHANNELS, AUDIO_BITS_PER_SAMPLE);
    }
};

UsbRateObserver g_usbRateObserver;

std::atomic<bool>     g_spdifReady{false};
std::atomic<bool>     g_spdifFeedActive{false};
std::atomic<uint32_t> g_spdifPendingRate{AUDIO_SAMPLE_RATE};
std::atomic<bool>     g_spdifReconfigRequested{false};
std::atomic<bool>     g_spdifResetRequested{false};
std::atomic<bool>     g_spdifFeedPaused{false};

class SpdifRateObserver : public AudioInfoSupport {
public:
    void setAudioInfo(AudioInfo info) override {
        if (info.sample_rate > 0) {
            g_spdifPendingRate.store(static_cast<uint32_t>(info.sample_rate), std::memory_order_release);
            g_spdifReconfigRequested.store(true, std::memory_order_release);
        }
    }
    AudioInfo audioInfo() override {
        return AudioInfo(g_spdifPendingRate.load(std::memory_order_acquire),
                         AUDIO_CHANNELS, AUDIO_BITS_PER_SAMPLE);
    }
};

SpdifRateObserver g_spdifRateObserver;

// Telemetry & lock-free Core 0 -> Core 1 mixer/volume parameters
std::atomic<uint32_t> g_blocksTransferred{0};
std::atomic<uint32_t> g_inputPeakLeftAbs[AUDIO_INPUT_COUNT];
std::atomic<uint32_t> g_inputPeakRightAbs[AUDIO_INPUT_COUNT];
std::atomic<uint32_t> g_outPeakLeftAbs{0};
std::atomic<uint32_t> g_outPeakRightAbs{0};
std::atomic<uint32_t> g_latestInPeakL[AUDIO_INPUT_COUNT];
std::atomic<uint32_t> g_latestInPeakR[AUDIO_INPUT_COUNT];
std::atomic<uint32_t> g_latestOutPeakL{0};
std::atomic<uint32_t> g_latestOutPeakR{0};
std::atomic<uint8_t>  g_sourceSignalMask{0};
std::atomic<uint8_t>  g_inputMuteMask{0};
std::atomic<bool>     g_analogJackConnected{false};

// Core 0 writes normalized [0.0..1.0] channel volumes for VolumeStream; Core 1 applies on dirty
std::atomic<float>    g_targetInVolL[AUDIO_INPUT_COUNT];
std::atomic<float>    g_targetInVolR[AUDIO_INPUT_COUNT];
std::atomic<float>    g_targetEqPreGainNorm{1.0f};   // 0 dB (flat EQ default)
std::atomic<float>    g_targetMasterVolL{0.75f};     // -20 dB default
std::atomic<float>    g_targetMasterVolR{0.75f};
std::atomic<bool>     g_mixParamsDirty{true};

// Core 0 control mutex (never acquired by Core 1!) protecting Core 0 shadow state & EQ coeff updates
StaticSemaphore_t     g_ctrlMutexBuf;
SemaphoreHandle_t     g_ctrlMutex = nullptr;

struct Core0CtrlLock {
    Core0CtrlLock() {
        if (g_ctrlMutex == nullptr) {
            g_ctrlMutex = xSemaphoreCreateMutexStatic(&g_ctrlMutexBuf);
        }
        if (g_ctrlMutex != nullptr) {
            xSemaphoreTake(g_ctrlMutex, portMAX_DELAY);
        }
    }
    ~Core0CtrlLock() {
        if (g_ctrlMutex != nullptr) {
            xSemaphoreGive(g_ctrlMutex);
        }
    }
};

// Core 0 control shadow so partial updates preserve sibling parameters
float    g_shadowInVolDb[AUDIO_INPUT_COUNT] = {0.0f, 0.0f, 0.0f, 0.0f};
int8_t   g_shadowInPan[AUDIO_INPUT_COUNT]   = {0, 0, 0, 0};
bool     g_shadowInMuted[AUDIO_INPUT_COUNT] = {false, false, false, false};
float    g_shadowMasterVolDb                = -20.0f;
int8_t   g_shadowMasterPan                  = 0;
bool     g_shadowMasterMuted                = false;
EqConfig g_shadowEqCfg{};

inline uint32_t meterFloatToAbs32(float v) {
    if (v <= 0.0f) return 0u;
    if (v >= 2147483648.0f) return 0x80000000u;
    return static_cast<uint32_t>(v);
}

inline void updateAtomicMax(std::atomic<uint32_t>& target, uint32_t value) {
    uint32_t prev = target.load(std::memory_order_relaxed);
    while (value > prev &&
           !target.compare_exchange_weak(prev, value, std::memory_order_relaxed)) {
    }
}

float dbToNormVol(float db, bool muted) {
    if (muted || db <= VOLUME_MIN_DB) return 0.0f;
    if (db >= VOLUME_MAX_DB) return 1.0f;
    return (db - VOLUME_MIN_DB) / (VOLUME_MAX_DB - VOLUME_MIN_DB);
}

// Works around audio-tools CachedVolumeControl's fabs(vol - in) < 0.01f deadband
// (e.g., 1.00f - 0.99f = 0.00999999f < 0.01f in IEEE-754 float), ensuring every 0.01 step
// and stereo L/R pan offset evaluates our VolumeControl accurately.
void setVolumeExact(VolumeStream& vs, float norm, int channel) {
    if (norm < 0.0f) norm = 0.0f;
    if (norm > 1.0f) norm = 1.0f;
    const float q = floorf(norm * 100.0f + 0.5f) * 0.01f;
    if (vs.volume(channel) == q) return;
    vs.setVolume(q > 0.5f ? 0.0f : 1.0f, channel);
    vs.setVolume(q, channel);
}

float peakBoostToPreGainNorm(float boostDb) {
    if (boostDb <= 0.01f) return 1.0f;
    float norm = 1.0f - (boostDb / (-PreGainDbVolumeControl::kMinDb));
    if (norm <= 0.0f) return 0.0f;
    // Floor to 0.01 so VolumeStream's 2-digit rounding always attenuates >= boostDb
    norm = floorf(norm * 100.0f + 1e-4f) * 0.01f;
    if (norm < 0.0f) norm = 0.0f;
    if (norm > 1.0f) norm = 1.0f;
    return norm;
}

void computeConstantPowerBalanceDb(float volDb, int8_t panPct, float& outDbL, float& outDbR) {
    float p = static_cast<float>(panPct) / 100.0f;
    if (p < -1.0f) p = -1.0f;
    if (p > 1.0f)  p = 1.0f;

    // Constant-power stereo balance with unity (0 dB) gain at center
    outDbL = volDb;
    outDbR = volDb;
    if (p > 0.0f) {
        const float c = cosf(p * kHalfPi);
        outDbL = (c <= 1e-4f) ? VOLUME_MIN_DB : (volDb + 20.0f * log10f(c));
    } else if (p < 0.0f) {
        const float c = cosf(-p * kHalfPi);
        outDbR = (c <= 1e-4f) ? VOLUME_MIN_DB : (volDb + 20.0f * log10f(c));
    }
}

void applyInputMixAtomics(uint8_t idx) {
    const float  volDb  = g_shadowInVolDb[idx];
    const int8_t panPct = g_shadowInPan[idx];
    const bool   muted  = g_shadowInMuted[idx] || (volDb <= VOLUME_MIN_DB);

    float dbL = volDb;
    float dbR = volDb;
    computeConstantPowerBalanceDb(volDb, panPct, dbL, dbR);

    g_targetInVolL[idx].store(dbToNormVol(dbL, muted), std::memory_order_relaxed);
    g_targetInVolR[idx].store(dbToNormVol(dbR, muted), std::memory_order_relaxed);

    const uint8_t bit = static_cast<uint8_t>(1u << idx);
    if (muted) {
        g_inputMuteMask.fetch_or(bit, std::memory_order_relaxed);
    } else {
        g_inputMuteMask.fetch_and(static_cast<uint8_t>(~bit), std::memory_order_relaxed);
    }
    g_mixParamsDirty.store(true, std::memory_order_release);
}

void applyMasterMixAtomics() {
    const float  volDb  = g_shadowMasterVolDb;
    const int8_t panPct = g_shadowMasterPan;
    const bool   muted  = g_shadowMasterMuted || (volDb <= VOLUME_MIN_DB);

    float dbL = volDb;
    float dbR = volDb;
    computeConstantPowerBalanceDb(volDb, panPct, dbL, dbR);

    g_targetMasterVolL.store(dbToNormVol(dbL, muted), std::memory_order_relaxed);
    g_targetMasterVolR.store(dbToNormVol(dbR, muted), std::memory_order_relaxed);
    g_mixParamsDirty.store(true, std::memory_order_release);
}

inline void analyzeSourceBlock(AudioInputSource src,
                               const int32_t* samples,
                               int32_t* weightedScratch,
                               size_t frameCount,
                               bool enabled) {
    const uint8_t idx = static_cast<uint8_t>(src);
    const uint8_t bit = static_cast<uint8_t>(1u << idx);
    const bool muted  = (g_inputMuteMask.load(std::memory_order_relaxed) & bit) != 0u;

    if (!enabled || muted || samples == nullptr || weightedScratch == nullptr || frameCount == 0u) {
        g_inAWeight[idx].reset();
        g_latestInPeakL[idx].store(0u, std::memory_order_relaxed);
        g_latestInPeakR[idx].store(0u, std::memory_order_relaxed);
        return;
    }

    // Unweighted audio-presence detection + silent-block check (single pass)
    const uint32_t thresholdAbs = (src == AudioInputSource::Analog)
                                      ? kAnalogDetectThresholdAbs
                                      : kDigitalDetectThresholdAbs;
    const size_t sampleCount = frameCount * AUDIO_CHANNELS;
    uint32_t rawMaxAbs = 0u;
    for (size_t i = 0; i < sampleCount; ++i) {
        const int32_t s = samples[i];
        const uint32_t a = (s == INT32_MIN) ? 0x80000000u : static_cast<uint32_t>(s < 0 ? -s : s);
        if (a > rawMaxAbs) rawMaxAbs = a;
    }
    if (rawMaxAbs >= thresholdAbs) {
        g_sourceSignalMask.fetch_or(bit, std::memory_order_relaxed);
    }

    // Fast-path: all-zero input with already-settled filter produces exact 0
    if (rawMaxAbs == 0u && g_inAWeight[idx].isSettled()) {
        g_latestInPeakL[idx].store(0u, std::memory_order_relaxed);
        g_latestInPeakR[idx].store(0u, std::memory_order_relaxed);
        return;
    }

    // IEC 61672-1 A-weighted metering via audio_tools::VolumeMeter
    g_inAWeight[idx].processBlock(samples, weightedScratch, frameCount);
    const size_t byteLen = sampleCount * sizeof(int32_t);
    g_inputMeters[idx].write(reinterpret_cast<const uint8_t*>(weightedScratch), byteLen);
    const uint32_t peakL = meterFloatToAbs32(g_inputMeters[idx].volume(0));
    const uint32_t peakR = meterFloatToAbs32(g_inputMeters[idx].volume(1));
    g_latestInPeakL[idx].store(peakL, std::memory_order_relaxed);
    g_latestInPeakR[idx].store(peakR, std::memory_order_relaxed);
    updateAtomicMax(g_inputPeakLeftAbs[idx], peakL);
    updateAtomicMax(g_inputPeakRightAbs[idx], peakR);
}

// ---------------------------------------------------------------------------
// Core 0: Runs IEC 61672-1 A-weighted audio_tools::VolumeMeter for BT, Analog,
//         and Output streams continuously at 48 kHz (2:1 decimated from 96 kHz).
// ---------------------------------------------------------------------------
void meterCore0Task(void* /*param*/) {
    // 1 KB internal-SRAM scratch so A-weighting writes and VolumeMeter reads stay off PSRAM
    static int32_t weightedBuf[kMeterDecimSamples];

    for (;;) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50));
        if (g_meterRing == nullptr) continue;

        uint32_t tail = g_meterRingTail.load(std::memory_order_relaxed);
        const uint32_t head = g_meterRingHead.load(std::memory_order_acquire);
        while (tail != head) {
            const MeterRingSlot& slot = g_meterRing[tail & (kMeterRingSlots - 1u)];
            const size_t frames = slot.frameCount;
            if (frames > 0u && frames <= kMeterDecimFrames) {
                analyzeSourceBlock(AudioInputSource::Bluetooth, slot.bt,  weightedBuf, frames, true);
                analyzeSourceBlock(AudioInputSource::Analog,    slot.ana, weightedBuf, frames, slot.jackIn);

                // Output fast-path when silent and filter already settled
                bool outAllZero = true;
                const size_t outSamples = frames * AUDIO_CHANNELS;
                for (size_t i = 0; i < outSamples; ++i) {
                    if (slot.out[i] != 0) {
                        outAllZero = false;
                        break;
                    }
                }
                if (outAllZero && g_outAWeight.isSettled()) {
                    g_latestOutPeakL.store(0u, std::memory_order_relaxed);
                    g_latestOutPeakR.store(0u, std::memory_order_relaxed);
                } else {
                    g_outAWeight.processBlock(slot.out, weightedBuf, frames);
                    const size_t byteLen = outSamples * sizeof(int32_t);
                    g_outMeter.write(reinterpret_cast<const uint8_t*>(weightedBuf), byteLen);
                    const uint32_t outL = meterFloatToAbs32(g_outMeter.volume(0));
                    const uint32_t outR = meterFloatToAbs32(g_outMeter.volume(1));
                    g_latestOutPeakL.store(outL, std::memory_order_relaxed);
                    g_latestOutPeakR.store(outR, std::memory_order_relaxed);
                    updateAtomicMax(g_outPeakLeftAbs,  outL);
                    updateAtomicMax(g_outPeakRightAbs, outR);
                }
            }
            ++tail;
            g_meterRingTail.store(tail, std::memory_order_release);
        }
    }
}

// ---------------------------------------------------------------------------
// Core 0: Drains USBAudioStream RX (48 kHz / 24-bit packed LE) -> unpack 32-bit
//         -> AdaptiveResamplingStream (48 kHz in internal SRAM; upsampled to 96 kHz on Core 1)
// ---------------------------------------------------------------------------
void usbFeedTask(void* /*param*/) {
    // Compact internal-SRAM staging (~3.5 KB) — zero resampling on Core 0 for USB RX.
    // Carry buffer guarantees 6-byte (24-bit stereo) frame alignment even if FreeRTOS
    // StreamBuffer returns a partial wraparound chunk not divisible by 6.
    constexpr size_t kRxMaxFrames = 256u;
    static uint8_t rxRawBuf[kRxMaxFrames * kUsbFrameBytes];
    static int32_t rxInt32Buf[kRxMaxFrames * AUDIO_CHANNELS];
    auto* rxWeightedBuf = static_cast<int32_t*>(
        heap_caps_malloc(kRxMaxFrames * AUDIO_CHANNELS * sizeof(int32_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (rxWeightedBuf == nullptr) {
        rxWeightedBuf = static_cast<int32_t*>(std::malloc(kRxMaxFrames * AUDIO_CHANNELS * sizeof(int32_t)));
    }
    uint8_t  rxCarry[kUsbFrameBytes]{};
    size_t   rxCarryLen   = 0u;
    bool     wasStreaming = false;
    uint32_t activeRate   = kUsbSampleRate;
    uint32_t lastRxMs     = 0u;

    for (;;) {
        const bool streaming = g_usbStream.isStreamingActiveRx();
        if (streaming != wasStreaming) {
            wasStreaming = streaming;
            Serial.printf("[USB] RX audio stream %s (%lu Hz / %u-bit stereo)\n",
                          streaming ? "STARTED" : "STOPPED",
                          static_cast<unsigned long>(activeRate),
                          static_cast<unsigned>(kUsbBitsPerSample));
            if (!streaming) {
                rxCarryLen = 0u;
                g_inAWeight[2].reset();
                g_usbFeedActive.store(false, std::memory_order_release);
                g_usbResetRequested.store(true, std::memory_order_release);
                g_latestInPeakL[2].store(0u, std::memory_order_relaxed);
                g_latestInPeakR[2].store(0u, std::memory_order_relaxed);
            }
        }

        if (g_usbReconfigRequested.exchange(false, std::memory_order_acq_rel)) {
            const uint32_t newRate = g_usbPendingRate.load(std::memory_order_acquire);
            if (newRate > 0u && newRate != activeRate) {
                activeRate = newRate;
                g_inAWeight[2].configure(activeRate);
                Serial.printf("[USB] RX sample rate updated: %lu Hz -> %lu Hz (ASRC at native rate)\n",
                              static_cast<unsigned long>(activeRate),
                              static_cast<unsigned long>(AUDIO_SAMPLE_RATE));
            }
            rxCarryLen = 0u;
            g_usbResetRequested.store(true, std::memory_order_release);
        }

        if (g_usbResetRequested.load(std::memory_order_acquire)) {
            rxCarryLen = 0u;
            g_usbFeedPaused.store(true, std::memory_order_release);
            for (int iter = 0; iter < 4 && !streaming && g_usbStream.available() > 0; ++iter) {
                size_t toDrop = static_cast<size_t>(g_usbStream.available());
                if (toDrop > sizeof(rxRawBuf)) toDrop = sizeof(rxRawBuf);
                g_usbStream.readBytes(rxRawBuf, toDrop);
            }
            vTaskDelay(pdMS_TO_TICKS(2));
            continue;
        }
        g_usbFeedPaused.store(false, std::memory_order_release);

        bool gotAny = false;
        for (int iter = 0; iter < 4 && g_usbStream.available() > 0; ++iter) {
            if (rxCarryLen > 0u) {
                std::memcpy(rxRawBuf, rxCarry, rxCarryLen);
            }
            const size_t maxRead = sizeof(rxRawBuf) - rxCarryLen;
            size_t toRead = static_cast<size_t>(g_usbStream.available());
            if (toRead > maxRead) toRead = maxRead;
            const size_t got = g_usbStream.readBytes(rxRawBuf + rxCarryLen, toRead);
            if (got == 0u) break;

            const size_t totalBytes = rxCarryLen + got;
            const size_t frames     = totalBytes / kUsbFrameBytes;
            const size_t wholeBytes = frames * kUsbFrameBytes;
            rxCarryLen = totalBytes - wholeBytes;
            if (rxCarryLen > 0u) {
                std::memcpy(rxCarry, rxRawBuf + wholeBytes, rxCarryLen);
            }
            if (frames == 0u) continue;

            const size_t sampleCount = frames * AUDIO_CHANNELS;
            const size_t int32Bytes  = sampleCount * sizeof(int32_t);
            unpack24LEToInt32(rxRawBuf, rxInt32Buf, sampleCount);

            // Apply UAC2 host speaker volume/mute on RX only (so USB TX debug capture remains unity)
            if (g_usbStream.isMute(0)) {
                std::memset(rxInt32Buf, 0, int32Bytes);
            } else {
                const float hostVol = g_usbStream.volume(0);
                if (hostVol < 0.999f) {
                    const float volL = g_usbStream.isMute(1) ? 0.0f : hostVol * g_usbStream.volume(1);
                    const float volR = g_usbStream.isMute(2) ? 0.0f : hostVol * g_usbStream.volume(2);
                    for (size_t f = 0; f < frames; ++f) {
                        rxInt32Buf[f * 2u + 0u] = static_cast<int32_t>(static_cast<float>(rxInt32Buf[f * 2u + 0u]) * volL);
                        rxInt32Buf[f * 2u + 1u] = static_cast<int32_t>(static_cast<float>(rxInt32Buf[f * 2u + 1u]) * volR);
                    }
                }
            }

            analyzeSourceBlock(AudioInputSource::Usb, rxInt32Buf, rxWeightedBuf, frames, true);
            g_usbAsrc.writeStereo(rxInt32Buf, frames);
            g_usbFeedActive.store(true, std::memory_order_release);
            lastRxMs = millis();
            gotAny = true;
        }

        if (!gotAny && g_usbFeedActive.load(std::memory_order_relaxed) &&
            static_cast<uint32_t>(millis() - lastRxMs) >= kUsbIdleTimeoutMs) {
            g_usbFeedActive.store(false, std::memory_order_release);
            g_usbResetRequested.store(true, std::memory_order_release);
        }
        vTaskDelay(pdMS_TO_TICKS(streaming ? 4 : 10));
    }
}

// ---------------------------------------------------------------------------
// Core 0: Direct USB TX Debug Capture (NO ASRC — device-paced async ISO IN):
//         Core 1 SPSC ring (96 kHz) -> inline 2:1 decimator (48 kHz) -> pack 24-bit LE
//         -> USBAudioStream TX (with gentle 1-frame slip guard only outside 15%..85% FIFO fill)
// ---------------------------------------------------------------------------
void usbTxTask(void* /*param*/) {
    constexpr size_t kTxInFrames       = 256u;
    constexpr size_t kTxDecimMaxFrames = (kTxInFrames / 2u) + 1u;  // +1 room for rare 1-frame pad
    constexpr size_t kPairAlignBytes   = 2u * AUDIO_CHANNELS * sizeof(int32_t);  // 16 B = 2 stereo 96 kHz frames
    constexpr size_t kTxPrimeBytes     = 4096u;  // ~5.33 ms @ 96 kHz -> primes TinyUSB FIFO to ~44% cleanly
    static int32_t txIn96kBuf[kTxInFrames * AUDIO_CHANNELS];
    static int32_t txDecim48kBuf[kTxDecimMaxFrames * AUDIO_CHANNELS];
    static uint8_t txPackBuf[kTxDecimMaxFrames * kUsbFrameBytes];
    bool wasStreaming = false;
    bool txPrimed     = false;

    for (;;) {
        const bool streaming = g_usbStream.isStreamingActiveTx();
        if (streaming != wasStreaming) {
            wasStreaming = streaming;
            if (streaming) {
                g_usbTxRawRing.consumerClear();
                txPrimed = false;
                g_usbTxStreaming.store(true, std::memory_order_release);
                Serial.printf("[USB] TX capture stream STARTED (%lu Hz / %u-bit stereo, direct no-ASRC)\n",
                              static_cast<unsigned long>(kUsbSampleRate),
                              static_cast<unsigned>(kUsbBitsPerSample));
            } else {
                g_usbTxStreaming.store(false, std::memory_order_release);
                g_usbTxRawRing.consumerClear();
                txPrimed = false;
                g_usbTxFifoLevelPct.store(0.0f, std::memory_order_relaxed);
                Serial.println("[USB] TX capture stream STOPPED");
            }
        }

        if (!streaming) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        // Wait once on stream start for ~4 ms of 96 kHz audio so TinyUSB TX FIFO starts centered
        if (!txPrimed) {
            if (g_usbTxRawRing.available() < kTxPrimeBytes) {
                vTaskDelay(pdMS_TO_TICKS(2));
                continue;
            }
            txPrimed = true;
        }

        bool slippedThisWake = false;
        for (int iter = 0; iter < 6 && g_usbTxRawRing.available() >= kPairAlignBytes; ++iter) {
            const int freeBytes = g_usbStream.availableForWrite();
            const int usedBytes = (freeBytes >= static_cast<int>(kUsbTxFifoBytes))
                                      ? 0
                                      : (static_cast<int>(kUsbTxFifoBytes) - freeBytes);
            const float fillPct = (100.0f * static_cast<float>(usedBytes)) / static_cast<float>(kUsbTxFifoBytes);
            g_usbTxFifoLevelPct.store(fillPct, std::memory_order_relaxed);

            // Never pop and discard from g_usbTxRawRing unless TinyUSB TX FIFO has room for at least 1 ms (288 B)
            if (freeBytes < static_cast<int>(48u * kUsbFrameBytes)) {
                break;
            }

            // Cap pop size to what fits cleanly in TinyUSB TX FIFO (leaving 1 frame room if pad triggers)
            size_t maxOutFrames = static_cast<size_t>(freeBytes) / kUsbFrameBytes;
            if (maxOutFrames > 1u) --maxOutFrames;
            if (maxOutFrames > (kTxInFrames / 2u)) maxOutFrames = kTxInFrames / 2u;
            const size_t maxPopBytes = maxOutFrames * kPairAlignBytes;

            const size_t got = g_usbTxRawRing.popAligned(
                reinterpret_cast<uint8_t*>(txIn96kBuf),
                maxPopBytes,
                kPairAlignBytes);
            if (got < kPairAlignBytes) break;

            const size_t inFrames = got / (AUDIO_CHANNELS * sizeof(int32_t));
            size_t outFrames      = decimate2xStereoInt32(txIn96kBuf, inFrames, txDecim48kBuf);
            if (outFrames == 0u) continue;

            // Long-run crystal-drift guard: zero cost / bit-exact inside 20%..80% FIFO fill;
            // slips or pads at most 1 single frame per wake if host SOF and I2S0 crystals diverge over minutes.
            if (!slippedThisWake) {
                if (fillPct > 80.0f && outFrames > 1u) {
                    --outFrames;
                    slippedThisWake = true;
                } else if (fillPct < 20.0f && outFrames < kTxDecimMaxFrames) {
                    txDecim48kBuf[outFrames * 2u + 0u] = txDecim48kBuf[(outFrames - 1u) * 2u + 0u];
                    txDecim48kBuf[outFrames * 2u + 1u] = txDecim48kBuf[(outFrames - 1u) * 2u + 1u];
                    ++outFrames;
                    slippedThisWake = true;
                }
            }

            const size_t packedBytes = outFrames * kUsbFrameBytes;
            packInt32To24LE(txDecim48kBuf, txPackBuf, outFrames * AUDIO_CHANNELS);
            const size_t written = g_usbStream.write(txPackBuf, packedBytes);
            g_usbTxBytesSent.fetch_add(static_cast<uint32_t>(written), std::memory_order_relaxed);
        }

        vTaskDelay(pdMS_TO_TICKS(4));
    }
}

// ---------------------------------------------------------------------------
// Core 0: Drains SPDIFInputESP32 -> Lock-Free StereoAsrc (native rate -> 96 kHz on Core 1)
// ---------------------------------------------------------------------------
void spdifFeedTask(void* /*param*/) {
    auto* feedBuf = static_cast<uint8_t*>(heap_caps_malloc(kFeedChunkBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    auto* spdifWeightedBuf = static_cast<int32_t*>(heap_caps_malloc(kFeedChunkBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (feedBuf == nullptr || spdifWeightedBuf == nullptr) {
        Serial.println("[SPDIF] Feed buffer allocation failed; disabling spdif_feed task");
        vTaskDelete(nullptr);
        return;
    }
    bool     wasLocked       = false;
    uint32_t activeRate      = AUDIO_SAMPLE_RATE;

    for (;;) {
        const bool locked = g_spdifIn.isLocked();
        if (locked != wasLocked) {
            wasLocked = locked;
            if (!locked) {
                g_inAWeight[3].reset();
                g_spdifFeedActive.store(false, std::memory_order_release);
                g_spdifResetRequested.store(true, std::memory_order_release);
            }
        }

        if (g_spdifReconfigRequested.exchange(false, std::memory_order_acq_rel)) {
            const uint32_t newRate = g_spdifPendingRate.load(std::memory_order_acquire);
            if (newRate > 0u && newRate != activeRate) {
                activeRate = newRate;
                g_inAWeight[3].configure(activeRate);
                Serial.printf("[SPDIF] StereoAsrc rate updated: %lu Hz -> %lu Hz (Cubic Hermite)\n",
                              static_cast<unsigned long>(activeRate),
                              static_cast<unsigned long>(AUDIO_SAMPLE_RATE));
            }
            g_spdifResetRequested.store(true, std::memory_order_release);
        }

        if (g_spdifResetRequested.load(std::memory_order_acquire)) {
            g_spdifFeedPaused.store(true, std::memory_order_release);
            vTaskDelay(pdMS_TO_TICKS(2));
            continue;
        }
        g_spdifFeedPaused.store(false, std::memory_order_release);

        for (int iter = 0; iter < 4 && locked && g_spdifIn.available() >= 8; ++iter) {
            size_t toRead = static_cast<size_t>(g_spdifIn.available());
            if (toRead > kFeedChunkBytes) toRead = kFeedChunkBytes;
            toRead &= ~static_cast<size_t>(7u);  // Whole 8-byte stereo int32 frames
            const size_t got = g_spdifIn.readBytes(feedBuf, toRead);
            if (got == 0u) break;

            const size_t frames = got / (AUDIO_CHANNELS * sizeof(int32_t));
            analyzeSourceBlock(AudioInputSource::Spdif,
                               reinterpret_cast<const int32_t*>(feedBuf),
                               spdifWeightedBuf,
                               frames,
                               true);
            g_spdifAsrc.writeStereo(reinterpret_cast<const int32_t*>(feedBuf), frames);
            g_spdifFeedActive.store(true, std::memory_order_release);
        }
        vTaskDelay(pdMS_TO_TICKS(locked ? 4 : 20));
    }
}

// ---------------------------------------------------------------------------
// Core 1: Real-time 96 kHz / 32-bit 4-input InputMixer + VolumeStream + Codec DAC TX
// ---------------------------------------------------------------------------
void audioRealtimeTask(void* /*param*/) {
    // Re-prime Codec DAC TX DMA right as the real-time loop starts (after setup()
    // delays such as hardware startup unmute have elapsed) so TX starts with a
    // 2-block (~5.33 ms) cushion and never underruns on GPIO 7.
    std::memset(g_outBuf, 0, sizeof(g_outBuf));
    for (int i = 0; i < 2; ++i) {
        g_codecI2s.write(reinterpret_cast<const uint8_t*>(g_outBuf), kBlockBytes);
    }

    for (;;) {
        // -1. Pause Core 1 real-time loop safely during Host OTA SPI-flash writes
        if (g_hostOtaPauseReq.load(std::memory_order_acquire)) {
            g_hostOtaPaused.store(true, std::memory_order_release);
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        if (g_hostOtaPaused.exchange(false, std::memory_order_acq_rel)) {
            std::memset(g_outBuf, 0, kBlockBytes);
            for (int i = 0; i < 2; ++i) {
                g_codecI2s.write(reinterpret_cast<const uint8_t*>(g_outBuf), kBlockBytes);
            }
        }

        // 0. Service pending async ASRC resets once Core 0 feed tasks are paused
        if (g_usbResetRequested.load(std::memory_order_acquire) &&
            g_usbFeedPaused.load(std::memory_order_acquire)) {
            g_usbResetRequested.store(false, std::memory_order_release);
            g_usbResets.fetch_add(1u, std::memory_order_relaxed);
            const uint32_t usbRate = g_usbPendingRate.load(std::memory_order_acquire);
            g_usbAsrc.reset(usbRate > 0u ? usbRate : kUsbSampleRate, AUDIO_SAMPLE_RATE);
        }
        if (g_spdifResetRequested.load(std::memory_order_acquire) &&
            g_spdifFeedPaused.load(std::memory_order_acquire)) {
            g_spdifResetRequested.store(false, std::memory_order_release);
            const uint32_t spdifRate = g_spdifPendingRate.load(std::memory_order_acquire);
            g_spdifAsrc.reset(spdifRate > 0u ? spdifRate : AUDIO_SAMPLE_RATE, AUDIO_SAMPLE_RATE);
        }

        // 1. Read Analog Codec ADC RX (I2S_NUM_0, full-duplex leader) — paces the 96 kHz
        //    loop in lockstep with Codec DAC TX (I2S_NUM_0) so TX never drifts or underruns.
        const size_t anaBytes = g_codecI2s.readBytes(
            reinterpret_cast<uint8_t*>(g_inputBufs[1]),
            kBlockBytes);
        if (anaBytes == 0u) {
            continue;
        }
        const size_t frameCount = anaBytes / (sizeof(int32_t) * AUDIO_CHANNELS);
        const size_t blockBytes = frameCount * sizeof(int32_t) * AUDIO_CHANNELS;

        // 2. Read Bluetooth I2S (I2S_NUM_1, leader RX; bounded 5 ms wait), or silence while BT OTA owns GPIO 16/17/18
        if (g_btI2sPauseReq.load(std::memory_order_acquire)) {
            g_btI2sPaused.store(true, std::memory_order_release);
            std::memset(g_inputBufs[0], 0, blockBytes);
        } else {
            g_btI2sPaused.store(false, std::memory_order_release);
            size_t btBytes = g_btI2s.readBytes(
                reinterpret_cast<uint8_t*>(g_inputBufs[0]),
                blockBytes);
            btBytes &= ~static_cast<size_t>(7u);  // Keep 8-byte stereo int32 frame alignment
            if (btBytes < blockBytes) {
                std::memset(reinterpret_cast<uint8_t*>(g_inputBufs[0]) + btBytes, 0, blockBytes - btBytes);
            }
        }

        // Gated by hardware analog jack detect: muted when jack is unplugged.
        const bool jackIn = g_analogJackConnected.load(std::memory_order_relaxed);
        if (!jackIn) {
            std::memset(g_inputBufs[1], 0, blockBytes);
        }

        // 3. Read USB Audio from lock-free Cubic Hermite StereoAsrc (48 kHz -> 96 kHz + ppm drift in one pass)
        bool usbActive = false;
        if (g_usbReady.load(std::memory_order_relaxed) &&
            g_usbFeedActive.load(std::memory_order_acquire) &&
            !g_usbResetRequested.load(std::memory_order_acquire)) {
            usbActive = g_usbAsrc.readStereo(g_inputBufs[2], frameCount);
        } else {
            std::memset(g_inputBufs[2], 0, blockBytes);
        }

        // 4. Read S/PDIF Audio from lock-free Cubic Hermite StereoAsrc (native rate -> 96 kHz + ppm drift)
        bool spdifActive = false;
        if (g_spdifReady.load(std::memory_order_relaxed) &&
            g_spdifFeedActive.load(std::memory_order_acquire) &&
            !g_spdifResetRequested.load(std::memory_order_acquire)) {
            spdifActive = g_spdifAsrc.readStereo(g_inputBufs[3], frameCount);
        } else {
            std::memset(g_inputBufs[3], 0, blockBytes);
        }

        // 4b. Optional UART-enabled audio-tools generator injection at input slots
        const bool           genActive = (g_debug != nullptr) && g_debug->isGeneratorActive();
        const DebugGenInject genInject = genActive ? g_debug->generatorInjectPoint() : DebugGenInject::PreEq;
        bool                 jackInEff = jackIn;
        if (genActive) {
            switch (genInject) {
                case DebugGenInject::InputBt:
                    g_debug->generateBlock(g_inputBufs[0], frameCount);
                    break;
                case DebugGenInject::InputAna:
                    g_debug->generateBlock(g_inputBufs[1], frameCount);
                    jackInEff = true;
                    break;
                case DebugGenInject::InputUsb:
                    g_debug->generateBlock(g_inputBufs[2], frameCount);
                    usbActive = true;
                    break;
                case DebugGenInject::InputSpdif:
                    g_debug->generateBlock(g_inputBufs[3], frameCount);
                    spdifActive = true;
                    break;
                default:
                    break;
            }
        }

        // 5. Apply updated per-input, EQ auto pre-gain, and master Vol/Pan VolumeStream levels on Core 1
        if (g_mixParamsDirty.exchange(false, std::memory_order_acq_rel)) {
            for (uint8_t i = 0; i < AUDIO_INPUT_COUNT; ++i) {
                setVolumeExact(g_inputVolStreams[i], g_targetInVolL[i].load(std::memory_order_relaxed), 0);
                setVolumeExact(g_inputVolStreams[i], g_targetInVolR[i].load(std::memory_order_relaxed), 1);
            }
            const float preNorm = g_targetEqPreGainNorm.load(std::memory_order_relaxed);
            setVolumeExact(g_eqPreGainStream, preNorm, 0);
            setVolumeExact(g_eqPreGainStream, preNorm, 1);
            setVolumeExact(g_masterVolStream, g_targetMasterVolL.load(std::memory_order_relaxed), 0);
            setVolumeExact(g_masterVolStream, g_targetMasterVolR.load(std::memory_order_relaxed), 1);
        }

        // Keep all 4 InputMixer weights permanently locked at 100 (fixed 1/4 = -12.04 dB
        // denominator) to match the external +12 dB analog preamp stage on the codec output.
        // Disconnected/unprimed sources are zero-filled above and muted sources have 0.0 volume.
        const uint8_t muteMask = g_inputMuteMask.load(std::memory_order_relaxed);
        const bool srcPresent[AUDIO_INPUT_COUNT] = {true, jackInEff, usbActive, spdifActive};
        bool anyActive = false;
        for (uint8_t i = 0; i < AUDIO_INPUT_COUNT; ++i) {
            g_inputBlockStreams[i].setBlock(g_inputBufs[i], blockBytes);
            if (srcPresent[i] && ((muteMask & (1u << i)) == 0u)) {
                anyActive = true;
            }
        }

        // 6. Mix all 4 inputs via audio_tools::InputMixer<int32_t> (fixed 1/4 gain), or inject Pre-EQ generator
        if (genActive && genInject == DebugGenInject::PreEq) {
            g_debug->generateBlock(g_mixBuf, frameCount);
        } else if (anyActive) {
            const size_t mixed = g_inputMixer.readBytes(reinterpret_cast<uint8_t*>(g_mixBuf), blockBytes);
            if (mixed < blockBytes) {
                std::memset(reinterpret_cast<uint8_t*>(g_mixBuf) + mixed, 0, blockBytes - mixed);
            }
        } else {
            std::memset(g_mixBuf, 0, blockBytes);
        }

        // 7 & 8. Run Output Pipeline: EQ Auto Pre-Gain -> 10-Band Cytomic TPT SVF EQ -> Master Vol & Pan
        //        (or replace g_outBuf directly when Post-EQ generator injection is enabled)
        if (genActive && genInject == DebugGenInject::PostEq) {
            g_debug->generateBlock(g_outBuf, frameCount);
        } else {
            g_mixBlockStream.setBlock(g_mixBuf, blockBytes);
            const size_t outBytes = g_outPipeline.readBytes(reinterpret_cast<uint8_t*>(g_outBuf), blockBytes);
            if (outBytes < blockBytes) {
                std::memset(reinterpret_cast<uint8_t*>(g_outBuf) + outBytes, 0, blockBytes - outBytes);
            }
        }

        // 9. Write post-volume audio to Codec DAC TX (I2S_NUM_0)
        g_codecI2s.write(reinterpret_cast<const uint8_t*>(g_outBuf), blockBytes);

        // 9b. Mirror the exact same post-volume output stream to USB TX capture (lock-free, non-blocking)
        if (g_usbTxStreaming.load(std::memory_order_relaxed)) {
            if (!g_usbTxRawRing.push(reinterpret_cast<const uint8_t*>(g_outBuf), blockBytes)) {
                g_usbTxOverruns.fetch_add(1u, std::memory_order_relaxed);
            }
        }

        // 10. Push continuous 2:1 decimated (48 kHz) BT/Analog/Output blocks to Core 0
        //     A-weighted VolumeMeter ring; wake meter_core0 every 4th block (~10.7 ms).
        const uint32_t blkIdx = g_blocksTransferred.load(std::memory_order_relaxed);
        if (g_meterTaskHandle != nullptr && g_meterRing != nullptr) {
            const uint32_t head = g_meterRingHead.load(std::memory_order_relaxed);
            const uint32_t tail = g_meterRingTail.load(std::memory_order_acquire);
            if ((head - tail) < kMeterRingSlots) {
                MeterRingSlot& slot = g_meterRing[head & (kMeterRingSlots - 1u)];
                const size_t decimFrames = decimate2xStereoInt32(g_inputBufs[0], frameCount, slot.bt);
                if (jackInEff) {
                    decimate2xStereoInt32(g_inputBufs[1], frameCount, slot.ana);
                }
                decimate2xStereoInt32(g_outBuf, frameCount, slot.out);
                slot.frameCount = static_cast<uint16_t>(decimFrames);
                slot.jackIn     = jackInEff;
                g_meterRingHead.store(head + 1u, std::memory_order_release);
                if ((blkIdx & 3u) == 0u) {
                    xTaskNotifyGive(g_meterTaskHandle);
                }
            }
        }

        // 11. Feed selected 96 kHz stereo tap to Core 0 FFT processor (lock-free, non-blocking)
        const int32_t* fftTap = g_outBuf;
        switch (g_fft.source()) {
            case FftSource::Bluetooth: fftTap = g_inputBufs[0]; break;
            case FftSource::Analog:    fftTap = g_inputBufs[1]; break;
            case FftSource::Usb:       fftTap = g_inputBufs[2]; break;
            case FftSource::Spdif:     fftTap = g_inputBufs[3]; break;
            case FftSource::Output:
            default:                   fftTap = g_outBuf;       break;
        }
        g_fft.pushStereoBlock(fftTap, frameCount);

        // 12. Feed optional UART-enabled Core 0 QualityAnalysisStream tap (lock-free, non-blocking)
        if (g_debug != nullptr && g_debug->isQaEnabled()) {
            const int32_t* qaTapBuf = g_outBuf;
            switch (g_debug->qaTap()) {
                case DebugQaTap::PreEq:     qaTapBuf = g_mixBuf;       break;
                case DebugQaTap::Bluetooth: qaTapBuf = g_inputBufs[0]; break;
                case DebugQaTap::Analog:    qaTapBuf = g_inputBufs[1]; break;
                case DebugQaTap::Usb:       qaTapBuf = g_inputBufs[2]; break;
                case DebugQaTap::Spdif:     qaTapBuf = g_inputBufs[3]; break;
                case DebugQaTap::Output:
                default:                    qaTapBuf = g_outBuf;       break;
            }
            g_debug->pushQaBlock(qaTapBuf, frameCount);
        }

        g_blocksTransferred.fetch_add(1u, std::memory_order_relaxed);
    }
}

bool initBtI2sPort() {
    auto btCfg = g_btI2s.defaultConfig(RX_MODE);
    btCfg.port_no         = 1;
    btCfg.is_master       = true;
    btCfg.i2s_format      = I2S_STD_FORMAT;
    btCfg.sample_rate     = AUDIO_SAMPLE_RATE;
    btCfg.bits_per_sample = AUDIO_BITS_PER_SAMPLE;
    btCfg.channels        = AUDIO_CHANNELS;
    btCfg.pin_bck         = PIN_BT_I2S_BCLK;
    btCfg.pin_ws          = PIN_BT_I2S_WCLK;
    btCfg.pin_data        = -1;  // GPIO 8 is used as BT OTA mode trigger output, not I2S TX
    btCfg.pin_data_rx     = PIN_BT_I2S_DIN;
    btCfg.pin_mck         = -1;
    btCfg.buffer_count    = 4;
    btCfg.buffer_size     = kBlockFrames;  // 256 frames per DMA descriptor (<= 511 max)
    btCfg.auto_clear      = true;
    btCfg.use_apll        = false;

    const bool btOk = g_btI2s.begin(btCfg);
    if (btOk) {
        static_cast<I2SDriverESP32V1*>(g_btI2s.driver())->setWaitTimeReadMs(5);
    }
    return btOk;
}

}  // namespace

bool AudioEngine::begin(const char* usbProductName) {
    AudioToolsLogger.begin(Serial, AudioToolsLogLevel::Warning);

    if (usbProductName != nullptr && usbProductName[0] != '\0') {
        std::strncpy(g_usbProductName, usbProductName, sizeof(g_usbProductName) - 1u);
        g_usbProductName[sizeof(g_usbProductName) - 1u] = '\0';
    } else {
        std::strncpy(g_usbProductName, DEFAULT_DEVICE_NAME, sizeof(g_usbProductName) - 1u);
        g_usbProductName[sizeof(g_usbProductName) - 1u] = '\0';
    }
    const uint32_t nameHash = bt_ota::crc32Update(
        0u, reinterpret_cast<const uint8_t*>(g_usbProductName), std::strlen(g_usbProductName));
    snprintf(g_usbSerialStr, sizeof(g_usbSerialStr), "PA-%08lX", static_cast<unsigned long>(nameHash));

    {
        Core0CtrlLock lock;
        for (uint8_t i = 0; i < AUDIO_INPUT_COUNT; ++i) {
            g_inputPeakLeftAbs[i].store(0u, std::memory_order_relaxed);
            g_inputPeakRightAbs[i].store(0u, std::memory_order_relaxed);
            applyInputMixAtomics(i);
        }
        applyMasterMixAtomics();
    }
    g_outPeakLeftAbs.store(0u, std::memory_order_relaxed);
    g_outPeakRightAbs.store(0u, std::memory_order_relaxed);
    g_sourceSignalMask.store(0u, std::memory_order_relaxed);

    if (g_meterRing == nullptr) {
        g_meterRing = static_cast<MeterRingSlot*>(
            heap_caps_calloc(kMeterRingSlots, sizeof(MeterRingSlot), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (g_meterRing == nullptr) {
            g_meterRing = static_cast<MeterRingSlot*>(std::calloc(kMeterRingSlots, sizeof(MeterRingSlot)));
        }
    }
    g_meterRingHead.store(0u, std::memory_order_relaxed);
    g_meterRingTail.store(0u, std::memory_order_relaxed);

    // 1. I2S_NUM_0: TI TAC5242 Codec in full-duplex (RXTX_MODE) leader configuration
    //    Ensure GPIO 15 (XTAL_32K_P / RTC_GPIO15) is detached from RTC IO mux before I2S RX init.
    rtc_gpio_deinit(static_cast<gpio_num_t>(PIN_CODEC_I2S_DIN));
    auto codecCfg = g_codecI2s.defaultConfig(RXTX_MODE);
    codecCfg.port_no         = 0;
    codecCfg.is_master       = true;
    codecCfg.i2s_format      = I2S_STD_FORMAT;
    codecCfg.sample_rate     = AUDIO_SAMPLE_RATE;
    codecCfg.bits_per_sample = AUDIO_BITS_PER_SAMPLE;
    codecCfg.channels        = AUDIO_CHANNELS;
    codecCfg.pin_bck         = PIN_CODEC_I2S_BCLK;
    codecCfg.pin_ws          = PIN_CODEC_I2S_WCLK;
    codecCfg.pin_data        = PIN_CODEC_I2S_DOUT;
    codecCfg.pin_data_rx     = PIN_CODEC_I2S_DIN;
    codecCfg.pin_mck         = -1;  // Codec derives clocks from BCLK in Target I2S mode
    codecCfg.buffer_count    = 4;
    codecCfg.buffer_size     = kBlockFrames;  // 256 frames per DMA descriptor (<= 511 max)
    codecCfg.auto_clear      = true;
    codecCfg.use_apll        = false;

    const bool codecOk = g_codecI2s.begin(codecCfg);
    Serial.printf("[AUDIO] Codec I2S0 (RXTX leader) init: %s (%lu Hz, %u-bit, BCLK=%d WCLK=%d DOUT=%d DIN=%d)\n",
                  codecOk ? "OK" : "FAILED",
                  static_cast<unsigned long>(AUDIO_SAMPLE_RATE),
                  AUDIO_BITS_PER_SAMPLE,
                  PIN_CODEC_I2S_BCLK,
                  PIN_CODEC_I2S_WCLK,
                  PIN_CODEC_I2S_DOUT,
                  PIN_CODEC_I2S_DIN);
    if (!codecOk) {
        return false;
    }

    // Prime Codec DAC TX DMA with silence so clocks are active and output is quiet
    std::memset(g_outBuf, 0, sizeof(g_outBuf));
    for (int i = 0; i < 4; ++i) {
        g_codecI2s.write(reinterpret_cast<const uint8_t*>(g_outBuf), sizeof(g_outBuf));
    }

    // 2. I2S_NUM_1: Bluetooth I2S in RX_MODE leader configuration
    // NOTE: GPIO 8 (PIN_BT_I2S_DOUT) is driven LOW during normal audio and raised HIGH to trigger BT OTA mode.
    const bool btOk = initBtI2sPort();
    Serial.printf("[AUDIO] BT I2S1 (RX leader) init: %s (%lu Hz, %u-bit, BCLK=%d WCLK=%d DIN=%d)\n",
                  btOk ? "OK" : "FAILED",
                  static_cast<unsigned long>(AUDIO_SAMPLE_RATE),
                  AUDIO_BITS_PER_SAMPLE,
                  PIN_BT_I2S_BCLK,
                  PIN_BT_I2S_WCLK,
                  PIN_BT_I2S_DIN);
    if (!btOk) {
        return false;
    }

    // 3. Full-duplex USB Audio (48 kHz / 24-bit stereo RXTX_MODE):
    //      RX: USBAudioStream (48k/24b, internal SRAM FIFO) -> unpack 32b -> Lock-free Cubic Hermite StereoAsrc (48k->96k + ppm drift)
    //      TX: g_outBuf (96k/32b) -> PSRAM SPSC ring -> Core 0 inline 2:1 decimator (48k) -> pack 24b -> USBAudioStream (no ASRC)
    //    Initialize USBAudioStream from Core 0 so the ESP32-S3 USB-OTG DWC2 ISR is pinned
    //    to Core 0 instead of Core 1 (keeping 1000 USB ISRs/s off the real-time audio core).
    const bool usbAsrcOk = g_usbAsrc.begin(kUsbAsrcFrames, kUsbSampleRate, AUDIO_SAMPLE_RATE, false);
    g_usbTxRawRing.beginPsram();

    g_usbStream.addNotifyAudioChange(g_usbRateObserver);
    struct UsbCore0InitCtx {
        SemaphoreHandle_t done;
        bool              ok;
    } usbInitCtx{xSemaphoreCreateBinary(), false};

    xTaskCreatePinnedToCore(
        [](void* arg) {
            auto* ctx = static_cast<UsbCore0InitCtx*>(arg);
            auto usbCfg = g_usbStream.defaultConfig(RXTX_MODE);
            usbCfg.sample_rate               = kUsbSampleRate;
            usbCfg.channels                  = AUDIO_CHANNELS;
            usbCfg.bits_per_sample           = kUsbBitsPerSample;
            usbCfg.enable_ep_out             = true;
            usbCfg.enable_ep_in              = true;
            usbCfg.enable_feedback_ep        = false;
            usbCfg.enable_ep_in_flow_control = true;
            usbCfg.enable_multi_sample_rate  = false;
            usbCfg.fifo_packets              = kUsbFifoPackets;
            // Keep USBAudioStreamBase::processVolume() disabled: it uses a slow per-sample int24_3bytes_t
            // loop and shares volume state across RX & TX. Host speaker volume/mute is applied to RX only
            // in usbFeedTask so USB TX debug capture stays bit-exact unity regardless of OS speaker level.
            usbCfg.volume_active             = false;
            usbCfg.vid                       = 0x303Au;
            usbCfg.pid                       = 0x40A2u;  // Bumped for full-duplex RX+TX descriptor re-enumeration
            usbCfg.product                   = g_usbProductName;
            usbCfg.serial                    = g_usbSerialStr;
            usbCfg.manufacturer              = "Preamp ESP32";
            usbCfg.self_powered              = true;
            usbCfg.begin_usb                 = true;
            ctx->ok = g_usbStream.begin(usbCfg);
            xSemaphoreGive(ctx->done);
            vTaskDelete(nullptr);
        },
        "usb_init", 4096, &usbInitCtx, 4, nullptr, 0);

    if (usbInitCtx.done != nullptr) {
        xSemaphoreTake(usbInitCtx.done, pdMS_TO_TICKS(3000));
        vSemaphoreDelete(usbInitCtx.done);
    }
    const bool usbStreamOk = usbInitCtx.ok;
    const bool usbOk       = usbAsrcOk && usbStreamOk;
    g_usbReady.store(usbOk, std::memory_order_release);
    Serial.printf("[USB] USBAudioStream RXTX + Cubic-Hermite RX ASRC init: %s (product='%s', serial='%s', %lu Hz/%u-bit full-duplex, usbFifo=%zu B SRAM, rxAsrc=%zu frm, tx=direct)\n",
                  usbOk ? "OK" : "FAILED",
                  g_usbProductName,
                  g_usbSerialStr,
                  static_cast<unsigned long>(kUsbSampleRate),
                  static_cast<unsigned>(kUsbBitsPerSample),
                  kUsbTxFifoBytes,
                  kUsbAsrcFrames);

    // 4. S/PDIF Input (SPDIFInputESP32 -> Lock-free Cubic Hermite StereoAsrc in PSRAM)
    const bool spdifAsrcOk = g_spdifAsrc.begin(kSpdifAsrcFrames, AUDIO_SAMPLE_RATE, AUDIO_SAMPLE_RATE, true);

    g_spdifIn.addNotifyAudioChange(g_spdifRateObserver);
    auto spdifCfg = g_spdifIn.defaultConfig();
    spdifCfg.input_pin       = PIN_SPDIF_IN;
    spdifCfg.bits_per_sample = AUDIO_BITS_PER_SAMPLE;
    spdifCfg.core            = 0;
    const bool spdifHwOk     = g_spdifIn.begin(spdifCfg);
    const bool spdifOk       = spdifAsrcOk && spdifHwOk;
    g_spdifReady.store(spdifOk, std::memory_order_release);
    Serial.printf("[SPDIF] SPDIFInputESP32 + Cubic-Hermite StereoAsrc init: %s (GPIO %d, ring=%zu frm PSRAM)\n",
                  spdifOk ? "OK" : "FAILED",
                  PIN_SPDIF_IN,
                  kSpdifAsrcFrames);

    // 5. Configure IEC 61672-1 A-weighting filters, audio-tools VolumeMeters, per-input VolumeStreams, InputMixer<int32_t>, and Master VolumeStream
    g_inAWeight[0].configure(kMeterDecimRate);   // BT (48 kHz decimated)
    g_inAWeight[1].configure(kMeterDecimRate);   // Analog (48 kHz decimated)
    g_inAWeight[2].configure(kUsbSampleRate);    // USB (48 kHz native, updated on rate change)
    g_inAWeight[3].configure(AUDIO_SAMPLE_RATE); // S/PDIF (96 kHz default, updated on rate change)
    g_outAWeight.configure(kMeterDecimRate);     // Output (48 kHz decimated)
    for (uint8_t i = 0; i < AUDIO_INPUT_COUNT; ++i) {
        g_inputMeters[i].begin(kHostAudioInfo);
    }
    g_outMeter.begin(kHostAudioInfo);

    g_inputMixer.setRetryCount(0);
    for (uint8_t i = 0; i < AUDIO_INPUT_COUNT; ++i) {
        g_inputVolStreams[i].setStream(g_inputBlockStreams[i]);
        auto vcfg = g_inputVolStreams[i].defaultConfig();
        vcfg.copyFrom(kHostAudioInfo);
        vcfg.volume = 1.0f;
        g_inputVolStreams[i].begin(vcfg);
        g_inputVolStreams[i].setVolumeControl(g_dbVolumeCtrl);
        setVolumeExact(g_inputVolStreams[i], g_targetInVolL[i].load(std::memory_order_relaxed), 0);
        setVolumeExact(g_inputVolStreams[i], g_targetInVolR[i].load(std::memory_order_relaxed), 1);
        g_inputMixer.add(g_inputVolStreams[i], 100);
    }
    g_inputMixer.begin(kHostAudioInfo);

    // Pre-size InputMixer internal vectors once on setup so Core 1 never allocates
    std::memset(g_inputBufs, 0, sizeof(g_inputBufs));
    for (uint8_t i = 0; i < AUDIO_INPUT_COUNT; ++i) {
        g_inputBlockStreams[i].setBlock(g_inputBufs[i], kBlockBytes);
    }
    g_inputMixer.readBytes(reinterpret_cast<uint8_t*>(g_mixBuf), kBlockBytes);

    // Output DSP Pipeline: BlockReadStream -> EQ Pre-Gain (VolumeStream) -> ParametricEqStream -> Master VolumeStream
    // Build pipeline first, then install custom VolumeControls (Pipeline::begin() calls begin() on each VolumeStream).
    g_outPipeline.setInput(g_mixBlockStream);
    g_outPipeline.add(g_eqPreGainStream);
    g_outPipeline.add(g_eqStream);
    g_outPipeline.add(g_masterVolStream);
    g_outPipeline.begin(kHostAudioInfo);

    g_eqPreGainStream.setVolumeControl(g_preGainVolCtrl);
    const float initPreNorm = g_targetEqPreGainNorm.load(std::memory_order_relaxed);
    setVolumeExact(g_eqPreGainStream, initPreNorm, 0);
    setVolumeExact(g_eqPreGainStream, initPreNorm, 1);

    g_masterVolStream.setVolumeControl(g_dbVolumeCtrl);
    setVolumeExact(g_masterVolStream, g_targetMasterVolL.load(std::memory_order_relaxed), 0);
    setVolumeExact(g_masterVolStream, g_targetMasterVolR.load(std::memory_order_relaxed), 1);

    // 6. Initialize Core 0 FFT processor (ChannelFormatConverterStream -> ResampleStream 48k -> AudioRealFFT 4096-pt)
    g_fft.begin();

    Serial.printf("[AUDIO] All inputs ready (BT=OK, ANA=OK, USB=%s, SPDIF=%s; VolumeMeter + InputMixer + TPT-SVF EQ + VolumeStream + ASRC + FFT)\n",
                  usbOk ? "OK" : "FAILED",
                  spdifOk ? "OK" : "FAILED");
    return true;
}

bool AudioEngine::startTask() {
    createCore0PsramTask(meterCore0Task, "meter_core0", 3072, nullptr, 2, &g_meterTaskHandle);
    g_fft.startTask();
    if (g_usbReady.load(std::memory_order_acquire)) {
        createCore0PsramTask(usbFeedTask, "usb_feed", 3584, nullptr, 4, nullptr);
        createCore0PsramTask(usbTxTask,   "usb_tx",   3072, nullptr, 4, nullptr);
    }
    if (g_spdifReady.load(std::memory_order_acquire)) {
        createCore0PsramTask(spdifFeedTask, "spdif_feed", 4096, nullptr, 4, nullptr);
    }

    BaseType_t ok = xTaskCreatePinnedToCore(
        audioRealtimeTask,
        "audio_rt",
        3072,
        nullptr,
        5,
        nullptr,
        1);
    Serial.printf("[AUDIO] Core 1 audio-tools pipeline task (BT+ANA+USB+SPDIF -> InputMixer -> PreGain -> 10B-EQ -> MasterVol -> DAC+USB): %s\n",
                  ok == pdPASS ? "OK" : "FAILED");
    return ok == pdPASS;
}

void AudioEngine::setDebug(AudioDebug* debug) {
    g_debug = debug;
}

void AudioEngine::setAnalogJackConnected(bool connected) {
    g_analogJackConnected.store(connected, std::memory_order_relaxed);
}

void AudioEngine::setInputMuted(uint8_t inputIdx, bool muted) {
    if (inputIdx >= AUDIO_INPUT_COUNT) return;
    Core0CtrlLock lock;
    g_shadowInMuted[inputIdx] = muted;
    applyInputMixAtomics(inputIdx);
}

void AudioEngine::setInputMix(uint8_t inputIdx, float volumeDb, int8_t panPct, bool muted) {
    if (inputIdx >= AUDIO_INPUT_COUNT) return;
    if (volumeDb < VOLUME_MIN_DB) volumeDb = VOLUME_MIN_DB;
    if (volumeDb > VOLUME_MAX_DB) volumeDb = VOLUME_MAX_DB;
    if (panPct < -100) panPct = -100;
    if (panPct > 100)  panPct = 100;

    Core0CtrlLock lock;
    g_shadowInVolDb[inputIdx] = volumeDb;
    g_shadowInPan[inputIdx]   = panPct;
    g_shadowInMuted[inputIdx] = muted;
    applyInputMixAtomics(inputIdx);
}

void AudioEngine::setMasterVolume(float volumeDb, int8_t panPct, bool muted) {
    if (volumeDb < VOLUME_MIN_DB) volumeDb = VOLUME_MIN_DB;
    if (volumeDb > VOLUME_MAX_DB) volumeDb = VOLUME_MAX_DB;
    if (panPct < -100) panPct = -100;
    if (panPct > 100)  panPct = 100;

    Core0CtrlLock lock;
    g_shadowMasterVolDb = volumeDb;
    g_shadowMasterPan   = panPct;
    g_shadowMasterMuted = muted;
    applyMasterMixAtomics();
}

void AudioEngine::setMasterVolume(float volumeDb, bool muted) {
    if (volumeDb < VOLUME_MIN_DB) volumeDb = VOLUME_MIN_DB;
    if (volumeDb > VOLUME_MAX_DB) volumeDb = VOLUME_MAX_DB;

    Core0CtrlLock lock;
    g_shadowMasterVolDb = volumeDb;
    g_shadowMasterMuted = muted;
    applyMasterMixAtomics();
}

void AudioEngine::setMasterPan(int8_t panPct) {
    if (panPct < -100) panPct = -100;
    if (panPct > 100)  panPct = 100;

    Core0CtrlLock lock;
    g_shadowMasterPan = panPct;
    applyMasterMixAtomics();
}

void AudioEngine::setEqConfig(const EqConfig& cfg) {
    Core0CtrlLock lock;
    g_shadowEqCfg = cfg;
    const float boostDb = g_eqStream.updateConfig(cfg);
    g_targetEqPreGainNorm.store(peakBoostToPreGainNorm(boostDb), std::memory_order_relaxed);
    g_mixParamsDirty.store(true, std::memory_order_release);
}

float AudioEngine::eqPeakBoostDb() const {
    return g_eqStream.peakBoostDb();
}

float AudioEngine::evalEqResponseDb(float freqHz) const {
    return g_eqStream.evaluateResponseDb(freqHz);
}

void AudioEngine::copyEqStages(EqStageCoeffs out[EQ_BAND_COUNT],
                               bool& outBypassed,
                               float& outPeakBoostDb) const {
    g_eqStream.copyPublishedStages(out, outBypassed, outPeakBoostDb);
}

void AudioEngine::getEqConfig(EqConfig& out) const {
    Core0CtrlLock lock;
    out = g_shadowEqCfg;
}

float AudioEngine::masterVolumeDb() const {
    Core0CtrlLock lock;
    return g_shadowMasterVolDb;
}

int8_t AudioEngine::masterPan() const {
    Core0CtrlLock lock;
    return g_shadowMasterPan;
}

bool AudioEngine::masterMuted() const {
    Core0CtrlLock lock;
    return g_shadowMasterMuted;
}

void AudioEngine::setFftSource(FftSource src) {
    g_fft.setSource(src);
}

void AudioEngine::readFftSnapshot(FftSnapshot& out) const {
    g_fft.readSnapshot(out);
}

FftSource AudioEngine::fftSource() const {
    return g_fft.source();
}

uint32_t AudioEngine::fftFrameCount() const {
    return g_fft.frameCount();
}

uint32_t AudioEngine::fftLastComputeUs() const {
    return g_fft.lastComputeUs();
}

AudioPassthroughStats AudioEngine::readAndResetStats() {
    AudioPassthroughStats stats{};
    stats.blocksTransferred = g_blocksTransferred.load(std::memory_order_relaxed);
    for (uint8_t i = 0; i < AUDIO_INPUT_COUNT; ++i) {
        stats.inputPeakLeftAbs[i]  = g_inputPeakLeftAbs[i].exchange(0u, std::memory_order_relaxed);
        stats.inputPeakRightAbs[i] = g_inputPeakRightAbs[i].exchange(0u, std::memory_order_relaxed);
    }
    stats.outPeakLeftAbs   = g_outPeakLeftAbs.exchange(0u, std::memory_order_relaxed);
    stats.outPeakRightAbs  = g_outPeakRightAbs.exchange(0u, std::memory_order_relaxed);
    stats.sourceSignalMask = g_sourceSignalMask.exchange(0u, std::memory_order_relaxed);
    return stats;
}

AudioMetersSnapshot AudioEngine::readLatestMetersDb() const {
    AudioMetersSnapshot snap{};
    for (uint8_t i = 0; i < AUDIO_INPUT_COUNT; ++i) {
        snap.inputPeakDbL[i] = abs32ToDb(g_latestInPeakL[i].load(std::memory_order_relaxed));
        snap.inputPeakDbR[i] = abs32ToDb(g_latestInPeakR[i].load(std::memory_order_relaxed));
    }
    snap.outPeakDbL = abs32ToDb(g_latestOutPeakL.load(std::memory_order_relaxed));
    snap.outPeakDbR = abs32ToDb(g_latestOutPeakR.load(std::memory_order_relaxed));
    return snap;
}

uint32_t AudioEngine::blocksTransferred() const {
    return g_blocksTransferred.load(std::memory_order_relaxed);
}

bool AudioEngine::isUsbMounted() const {
    return g_usbReady.load(std::memory_order_relaxed) && g_usbStream.mounted();
}

bool AudioEngine::isUsbStreaming() const {
    return g_usbReady.load(std::memory_order_relaxed) && g_usbStream.isStreamingActiveRx();
}

bool AudioEngine::isUsbTxStreaming() const {
    return g_usbReady.load(std::memory_order_relaxed) && g_usbStream.isStreamingActiveTx();
}

uint32_t AudioEngine::usbSampleRateHz() const {
    return g_usbReady.load(std::memory_order_relaxed)
               ? g_usbPendingRate.load(std::memory_order_relaxed)
               : 0u;
}

bool AudioEngine::isSpdifLocked() const {
    return g_spdifReady.load(std::memory_order_relaxed) && g_spdifIn.isLocked();
}

uint32_t AudioEngine::spdifSampleRateHz() const {
    return g_spdifReady.load(std::memory_order_relaxed) ? g_spdifIn.detectedSampleRate() : 0u;
}

UsbDiagStats AudioEngine::usbDiagStats() const {
    UsbDiagStats d{};
    d.asrcLevelPct      = g_usbAsrc.levelPercent();
    d.asrcWriteDrops    = g_usbAsrc.writeDrops();
    d.asrcUnderflows    = g_usbAsrc.underflows();
    d.usbRxDroppedBytes = g_usbReady.load(std::memory_order_relaxed)
                              ? USBAudioDeviceESP32::getActualInstance().getRxDroppedBytes()
                              : 0u;
    d.usbResets         = g_usbResets.load(std::memory_order_relaxed);
    d.txAsrcLevelPct    = g_usbTxFifoLevelPct.load(std::memory_order_relaxed);
    d.txOverruns        = g_usbTxOverruns.load(std::memory_order_relaxed);
    d.txUnderflows      = g_usbTxUnderflows.load(std::memory_order_relaxed);
    d.txBytesSent       = g_usbTxBytesSent.load(std::memory_order_relaxed);
    if (g_usbReady.load(std::memory_order_relaxed)) {
        const auto& dev = USBAudioDeviceESP32::getActualInstance();
        d.txXferCount = dev.getTxXferCount();
        d.txArmed     = dev.isTxXferArmed();
    }
    return d;
}

bool AudioEngine::suspendBtI2s() {
    g_btI2sPauseReq.store(true, std::memory_order_release);
    const uint32_t startMs = millis();
    while (!g_btI2sPaused.load(std::memory_order_acquire) &&
           !g_hostOtaPaused.load(std::memory_order_acquire) &&
           (millis() - startMs) < 250u) {
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    g_btI2s.end();
    Serial.println("[AUDIO] BT I2S1 suspended for inter-chip OTA/maintenance bus");
    return true;
}

bool AudioEngine::resumeBtI2s() {
    const bool ok = initBtI2sPort();
    if (ok) {
        g_btI2sPauseReq.store(false, std::memory_order_release);
    }
    Serial.printf("[AUDIO] BT I2S1 resumed: %s\n", ok ? "OK" : "FAILED");
    return ok;
}

void AudioEngine::suspendAudioForHostOta(bool suspend) {
    if (suspend) {
        g_hostOtaPauseReq.store(true, std::memory_order_release);
        const uint32_t startMs = millis();
        while (!g_hostOtaPaused.load(std::memory_order_acquire) && (millis() - startMs) < 250u) {
            vTaskDelay(pdMS_TO_TICKS(2));
        }
        Serial.println("[AUDIO] Core 1 audio loop paused for Host OTA flash write");
    } else {
        g_hostOtaPauseReq.store(false, std::memory_order_release);
        Serial.println("[AUDIO] Core 1 audio loop resumed");
    }
}
