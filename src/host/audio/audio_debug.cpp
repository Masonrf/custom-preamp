#pragma GCC optimize("O3")
#include "audio_debug.h"

#include <Arduino.h>
#include <atomic>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <esp_heap_caps.h>
#include <freertos/FreeRTOS.h>
#include <freertos/idf_additions.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#define NO_TRACED
#include "AudioTools/CoreAudio/AudioLogger.h"
#undef LOGD
#define LOGD(...)
#include "AudioTools.h"
#include "AudioTools/CoreAudio/Analysis/QualityAnalysisStream.h"

#include "audio_engine.h"
#include "config.h"
#include "eq_types.h"
#include "../hw/board_hw.h"
#include "../hw/settings_store.h"
#include "spsc_ring.h"
#include "telemetry.h"
#include "../ui/ui_manager.h"
#include "../web/web_manager.h"

namespace {

using namespace audio_tools;

constexpr size_t   kQaRingBytes    = 65536u;  // 32 blocks (~85.3 ms at 96 kHz / 32-bit stereo; PSRAM-backed)
constexpr size_t   kQaPopFrames    = 256u;    // 2048 B internal SRAM scratch (matches 1 Core 1 block -> 128 frames @ 48 kHz QA)
constexpr uint32_t kQaSampleRate   = 48000u;  // 2:1 decimated on Core 0 (halves QA double-RMS CPU cost, full 24 kHz audio band)
constexpr float    kFullScaleInt32 = 2147483647.0f;
constexpr int32_t  kPinkMeanOffset = 16380;   // Mean of PinkNoiseGenerator<int16_t>(32766)
constexpr float    kRampMaxVal     = 1000.0f; // Peak of TestGenerator<int16_t>(1000)

const AudioInfo kHostAudioInfo(AUDIO_SAMPLE_RATE, AUDIO_CHANNELS, AUDIO_BITS_PER_SAMPLE);
const AudioInfo kQaAudioInfo(kQaSampleRate, AUDIO_CHANNELS, AUDIO_BITS_PER_SAMPLE);
const AudioInfo kMono32Info(AUDIO_SAMPLE_RATE, 1, 32);
const AudioInfo kMono16Info(AUDIO_SAMPLE_RATE, 1, 16);

// ---------------------------------------------------------------------------
// arduino-audio-tools SoundGenerator instances (Core 1 only once tasks start)
// ---------------------------------------------------------------------------
FloatSineGenerator<int32_t>   g_genSine;
SquareWaveGenerator<int32_t>  g_genSquare;
SawToothGenerator<int32_t>    g_genSaw;
WhiteNoiseGenerator<int16_t>  g_genWhite{32767};
PinkNoiseGenerator<int16_t>   g_genPink{32766};
TestGenerator<int16_t>        g_genRamp{1000, 1};
FloatSineGenerator<int32_t>   g_genDualA;
FloatSineGenerator<int32_t>   g_genDualB;
GeneratorMixer<int32_t>       g_genDualMix;
FastIntSineGenerator<int32_t> g_genSweep;
SilenceGenerator<int32_t>     g_genSilence{0};

// Atomic generator configuration (Core 0 writes, Core 1 snapshots on genSeq change)
struct GenTargetCfg {
    DebugGenType    type    = DebugGenType::Off;
    DebugGenInject  inject  = DebugGenInject::PreEq;
    DebugGenChannel channel = DebugGenChannel::Both;
    float           freqHz  = 1000.0f;
    float           freq2Hz = 7000.0f;
    float           levelDb = -12.0f;
    uint32_t        sweepMs = 5000u;
};

// Seqlock-style atomic handoff (Core 0 single writer via CLI, Core 1 lock-free reader)
std::atomic<uint32_t> g_genSeq{0};
GenTargetCfg          g_genSharedCfg{};
std::atomic<uint8_t>  g_genActiveType{0};
std::atomic<uint8_t>  g_genInjectAtomic{static_cast<uint8_t>(DebugGenInject::PreEq)};

// Core 1 active generator state
uint32_t     g_rtGenAppliedSeq = 0u;
GenTargetCfg g_rtGenCfg{};
float        g_rtGenAmpLinear  = 0.25118864f * kFullScaleInt32;
uint32_t     g_rtSweepSample   = 0u;
uint32_t     g_rtSweepTotal    = AUDIO_SAMPLE_RATE * 5u;

// ---------------------------------------------------------------------------
// Core 0 QualityAnalysisStream state (fed by lock-free SPSC ring from Core 1)
// ---------------------------------------------------------------------------
SpscByteRing<kQaRingBytes> g_qaRing;
QualityAnalysisStream      g_qaStream;
StaticSemaphore_t          g_qaMutexBuf;
SemaphoreHandle_t          g_qaMutex = nullptr;
TaskHandle_t               g_qaTaskHandle = nullptr;

std::atomic<bool>     g_qaEnabled{false};
std::atomic<uint8_t>  g_qaTap{static_cast<uint8_t>(DebugQaTap::Output)};
std::atomic<uint32_t> g_qaPeriodMs{1000u};
std::atomic<uint32_t> g_qaRingDrops{0u};
std::atomic<bool>     g_qaTonalityOn{false};
std::atomic<int>      g_qaTonalityBuf{512};

// References for UART0 CLI (Core 0)
struct CliContext {
    AudioEngine*   audio    = nullptr;
    BoardHw*       hw       = nullptr;
    SettingsStore* settings = nullptr;
    UiManager*     ui       = nullptr;
    WebManager*    web      = nullptr;
};
CliContext g_cliCtx{};

// ---------------------------------------------------------------------------
// Helpers & string conversions
// ---------------------------------------------------------------------------
inline float dbToPeakInt32(float db) {
    if (db <= -80.0f) return 0.0f;
    if (db > 0.0f)    db = 0.0f;
    return powf(10.0f, db / 20.0f) * kFullScaleInt32;
}

inline int32_t clampInt32(float v) {
    if (v >= kFullScaleInt32)  return INT32_MAX;
    if (v <= -kFullScaleInt32) return -INT32_MAX;
    return static_cast<int32_t>(v);
}

inline float linearToDbfs(float lin) {
    if (lin <= 1.0f) return -100.0f;
    const float db = 20.0f * log10f(lin / kFullScaleInt32);
    return (db < -100.0f) ? -100.0f : db;
}

const char* genTypeName(DebugGenType t) {
    switch (t) {
        case DebugGenType::Off:     return "off";
        case DebugGenType::Sine:    return "sine";
        case DebugGenType::Square:  return "square";
        case DebugGenType::Saw:     return "saw";
        case DebugGenType::White:   return "white";
        case DebugGenType::Pink:    return "pink";
        case DebugGenType::Ramp:    return "ramp";
        case DebugGenType::Dual:    return "dual";
        case DebugGenType::Sweep:   return "sweep";
        case DebugGenType::Silence: return "silence";
        default:                    return "off";
    }
}

const char* genInjectName(DebugGenInject inj) {
    switch (inj) {
        case DebugGenInject::PreEq:      return "pre";
        case DebugGenInject::PostEq:     return "post";
        case DebugGenInject::InputBt:    return "bt";
        case DebugGenInject::InputAna:   return "ana";
        case DebugGenInject::InputUsb:   return "usb";
        case DebugGenInject::InputSpdif: return "spdif";
        default:                         return "pre";
    }
}

const char* genChannelName(DebugGenChannel ch) {
    switch (ch) {
        case DebugGenChannel::Left:  return "l";
        case DebugGenChannel::Right: return "r";
        case DebugGenChannel::Both:
        default:                     return "both";
    }
}

const char* qaTapName(DebugQaTap tap) {
    switch (tap) {
        case DebugQaTap::Output:    return "out";
        case DebugQaTap::PreEq:     return "pre";
        case DebugQaTap::Bluetooth: return "bt";
        case DebugQaTap::Analog:    return "ana";
        case DebugQaTap::Usb:       return "usb";
        case DebugQaTap::Spdif:     return "spdif";
        default:                    return "out";
    }
}

const char* fftSourceName(FftSource src) {
    switch (src) {
        case FftSource::Bluetooth: return "bt";
        case FftSource::Analog:    return "ana";
        case FftSource::Usb:       return "usb";
        case FftSource::Spdif:     return "spdif";
        case FftSource::Output:
        default:                   return "out";
    }
}

const char* eqFilterName(EqFilterType t) {
    switch (t) {
        case EqFilterType::Peak:      return "peak";
        case EqFilterType::LowShelf:  return "lowshelf";
        case EqFilterType::HighShelf: return "highshelf";
        case EqFilterType::LowPass:   return "lowpass";
        case EqFilterType::HighPass:  return "highpass";
        case EqFilterType::Notch:     return "notch";
        case EqFilterType::AllPass:   return "allpass";
        default:                      return "peak";
    }
}

bool eqIgnoreCase(const char* a, const char* b) {
    if (a == nullptr || b == nullptr) return false;
    while (*a != '\0' && *b != '\0') {
        if (std::tolower(static_cast<unsigned char>(*a)) !=
            std::tolower(static_cast<unsigned char>(*b))) {
            return false;
        }
        ++a;
        ++b;
    }
    return (*a == '\0' && *b == '\0');
}

bool parseGenType(const char* s, DebugGenType& out) {
    if (eqIgnoreCase(s, "off"))     { out = DebugGenType::Off;     return true; }
    if (eqIgnoreCase(s, "sine"))    { out = DebugGenType::Sine;    return true; }
    if (eqIgnoreCase(s, "square"))  { out = DebugGenType::Square;  return true; }
    if (eqIgnoreCase(s, "saw"))     { out = DebugGenType::Saw;     return true; }
    if (eqIgnoreCase(s, "white"))   { out = DebugGenType::White;   return true; }
    if (eqIgnoreCase(s, "pink"))    { out = DebugGenType::Pink;    return true; }
    if (eqIgnoreCase(s, "ramp"))    { out = DebugGenType::Ramp;    return true; }
    if (eqIgnoreCase(s, "dual"))    { out = DebugGenType::Dual;    return true; }
    if (eqIgnoreCase(s, "sweep"))   { out = DebugGenType::Sweep;   return true; }
    if (eqIgnoreCase(s, "silence")) { out = DebugGenType::Silence; return true; }
    return false;
}

bool parseGenInject(const char* s, DebugGenInject& out) {
    if (eqIgnoreCase(s, "pre"))   { out = DebugGenInject::PreEq;      return true; }
    if (eqIgnoreCase(s, "post"))  { out = DebugGenInject::PostEq;     return true; }
    if (eqIgnoreCase(s, "bt"))    { out = DebugGenInject::InputBt;    return true; }
    if (eqIgnoreCase(s, "ana"))   { out = DebugGenInject::InputAna;   return true; }
    if (eqIgnoreCase(s, "usb"))   { out = DebugGenInject::InputUsb;   return true; }
    if (eqIgnoreCase(s, "spdif")) { out = DebugGenInject::InputSpdif; return true; }
    return false;
}

bool parseGenChannel(const char* s, DebugGenChannel& out) {
    if (eqIgnoreCase(s, "both") || eqIgnoreCase(s, "lr")) { out = DebugGenChannel::Both;  return true; }
    if (eqIgnoreCase(s, "l")    || eqIgnoreCase(s, "left"))  { out = DebugGenChannel::Left;  return true; }
    if (eqIgnoreCase(s, "r")    || eqIgnoreCase(s, "right")) { out = DebugGenChannel::Right; return true; }
    return false;
}

bool parseQaTap(const char* s, DebugQaTap& out) {
    if (eqIgnoreCase(s, "out"))   { out = DebugQaTap::Output;    return true; }
    if (eqIgnoreCase(s, "pre"))   { out = DebugQaTap::PreEq;     return true; }
    if (eqIgnoreCase(s, "bt"))    { out = DebugQaTap::Bluetooth; return true; }
    if (eqIgnoreCase(s, "ana"))   { out = DebugQaTap::Analog;    return true; }
    if (eqIgnoreCase(s, "usb"))   { out = DebugQaTap::Usb;       return true; }
    if (eqIgnoreCase(s, "spdif")) { out = DebugQaTap::Spdif;     return true; }
    return false;
}

bool parseFftSource(const char* s, FftSource& out) {
    if (eqIgnoreCase(s, "out"))   { out = FftSource::Output;    return true; }
    if (eqIgnoreCase(s, "bt"))    { out = FftSource::Bluetooth; return true; }
    if (eqIgnoreCase(s, "ana"))   { out = FftSource::Analog;    return true; }
    if (eqIgnoreCase(s, "usb"))   { out = FftSource::Usb;       return true; }
    if (eqIgnoreCase(s, "spdif")) { out = FftSource::Spdif;     return true; }
    return false;
}

bool parseEqFilter(const char* s, EqFilterType& out) {
    if (eqIgnoreCase(s, "peak"))      { out = EqFilterType::Peak;      return true; }
    if (eqIgnoreCase(s, "lowshelf"))  { out = EqFilterType::LowShelf;  return true; }
    if (eqIgnoreCase(s, "highshelf")) { out = EqFilterType::HighShelf; return true; }
    if (eqIgnoreCase(s, "lowpass"))   { out = EqFilterType::LowPass;   return true; }
    if (eqIgnoreCase(s, "highpass"))  { out = EqFilterType::HighPass;  return true; }
    if (eqIgnoreCase(s, "notch"))     { out = EqFilterType::Notch;     return true; }
    if (eqIgnoreCase(s, "allpass"))   { out = EqFilterType::AllPass;   return true; }
    return false;
}

bool parseFloatStrict(const char* s, float& out) {
    if (s == nullptr || *s == '\0') return false;
    char* end = nullptr;
    const float v = std::strtof(s, &end);
    if (end == s || *end != '\0' || !std::isfinite(v)) return false;
    out = v;
    return true;
}

void publishGenConfig(const GenTargetCfg& cfg) {
    // Seqlock write (single producer: Core 0 CLI)
    const uint32_t seq = g_genSeq.load(std::memory_order_relaxed);
    g_genSeq.store(seq + 1u, std::memory_order_release);  // odd = writing
    g_genSharedCfg = cfg;
    g_genSeq.store(seq + 2u, std::memory_order_release);  // even = stable
    g_genInjectAtomic.store(static_cast<uint8_t>(cfg.inject), std::memory_order_release);
    g_genActiveType.store(static_cast<uint8_t>(cfg.type), std::memory_order_release);
}

void applyRtGenConfigIfDirty() {
    const uint32_t seq1 = g_genSeq.load(std::memory_order_acquire);
    if ((seq1 & 1u) != 0u || seq1 == g_rtGenAppliedSeq) {
        return;
    }
    const GenTargetCfg snap = g_genSharedCfg;
    const uint32_t seq2 = g_genSeq.load(std::memory_order_acquire);
    if (seq1 != seq2) {
        return;  // Retry next block if writer overlapped
    }
    g_rtGenAppliedSeq = seq2;
    g_rtGenCfg        = snap;
    g_rtGenAmpLinear  = dbToPeakInt32(snap.levelDb);

    switch (snap.type) {
        case DebugGenType::Sine:
            g_genSine.setAmplitude(g_rtGenAmpLinear);
            g_genSine.setFrequency(snap.freqHz);
            break;
        case DebugGenType::Square:
            g_genSquare.setAmplitude(g_rtGenAmpLinear);
            g_genSquare.setFrequency(snap.freqHz);
            break;
        case DebugGenType::Saw:
            g_genSaw.setAmplitude(g_rtGenAmpLinear);
            g_genSaw.setFrequency(snap.freqHz);
            break;
        case DebugGenType::Dual:
            g_genDualA.setAmplitude(g_rtGenAmpLinear);
            g_genDualA.setFrequency(snap.freqHz);
            g_genDualB.setAmplitude(g_rtGenAmpLinear);
            g_genDualB.setFrequency(snap.freq2Hz);
            break;
        case DebugGenType::Sweep: {
            g_genSweep.setAmplitude(g_rtGenAmpLinear);
            g_genSweep.setFrequency(snap.freqHz);
            g_rtSweepSample = 0u;
            const uint32_t ms = (snap.sweepMs < 100u) ? 100u : snap.sweepMs;
            g_rtSweepTotal = static_cast<uint32_t>(
                (static_cast<uint64_t>(AUDIO_SAMPLE_RATE) * ms) / 1000u);
            if (g_rtSweepTotal < 256u) g_rtSweepTotal = 256u;
            break;
        }
        default:
            break;
    }
}

void printQaLineLocked() {
    const QualityStats& st = g_qaStream.stats();
    const DebugQaTap tap   = static_cast<DebugQaTap>(g_qaTap.load(std::memory_order_relaxed));
    const bool tonOn       = g_qaTonalityOn.load(std::memory_order_relaxed);
    const uint32_t rdrops  = g_qaRingDrops.load(std::memory_order_relaxed);

    Serial.printf("[QA] tap=%s samples=%lu rms=%.1fdBFS floor=%.1fdBFS snr=%.1fdB clicks=%lu dropouts=%lu clips=%lu sig=%s(det=%lu lost=%lu) ton=%.2f(%s) rdrops=%lu\n",
                  qaTapName(tap),
                  static_cast<unsigned long>(st.total_samples),
                  linearToDbfs(st.rms_level),
                  linearToDbfs(st.noise_floor),
                  st.snr_db,
                  static_cast<unsigned long>(st.click_count),
                  static_cast<unsigned long>(st.dropout_count),
                  static_cast<unsigned long>(st.clipping_count),
                  st.signal_present ? "YES" : "NO",
                  static_cast<unsigned long>(st.signal_detected_count),
                  static_cast<unsigned long>(st.signal_lost_count),
                  st.tonality_confidence,
                  tonOn ? "on" : "off",
                  static_cast<unsigned long>(rdrops));
}

// ---------------------------------------------------------------------------
// Core 0: QualityAnalysisStream worker task (never blocks Core 1)
// ---------------------------------------------------------------------------
void qaCore0Task(void* /*param*/) {
    static int32_t qaBuf[kQaPopFrames * AUDIO_CHANNELS];
    static int32_t qa48kBuf[(kQaPopFrames / 2u) * AUDIO_CHANNELS];
    constexpr size_t kPairAlignBytes = 2u * AUDIO_CHANNELS * sizeof(int32_t);  // 16 B = 2 stereo 96 kHz frames
    uint32_t lastReportMs = millis();

    for (;;) {
        if (!g_qaEnabled.load(std::memory_order_acquire)) {
            g_qaRing.consumerClear();
            vTaskDelay(pdMS_TO_TICKS(25));
            lastReportMs = millis();
            continue;
        }

        for (int iter = 0; iter < 8 && g_qaRing.available() >= kPairAlignBytes; ++iter) {
            const size_t got = g_qaRing.popAligned(
                reinterpret_cast<uint8_t*>(qaBuf),
                sizeof(qaBuf),
                kPairAlignBytes);
            if (got < kPairAlignBytes) break;

            // Decimate 96 kHz -> 48 kHz stereo (overflow-safe 2:1 average) before QualityAnalysisStream
            const size_t outFrames = (got / (AUDIO_CHANNELS * sizeof(int32_t))) / 2u;
            for (size_t i = 0; i < outFrames; ++i) {
                const int32_t l0 = qaBuf[i * 4u + 0u];
                const int32_t r0 = qaBuf[i * 4u + 1u];
                const int32_t l1 = qaBuf[i * 4u + 2u];
                const int32_t r1 = qaBuf[i * 4u + 3u];
                qa48kBuf[i * 2u + 0u] = (l0 >> 1) + (l1 >> 1) + ((l0 & l1) & 1);
                qa48kBuf[i * 2u + 1u] = (r0 >> 1) + (r1 >> 1) + ((r0 & r1) & 1);
            }
            const size_t outBytes = outFrames * AUDIO_CHANNELS * sizeof(int32_t);

            if (g_qaMutex != nullptr) xSemaphoreTake(g_qaMutex, portMAX_DELAY);
            g_qaStream.write(reinterpret_cast<const uint8_t*>(qa48kBuf), outBytes);
            if (g_qaMutex != nullptr) xSemaphoreGive(g_qaMutex);
        }

        const uint32_t periodMs = g_qaPeriodMs.load(std::memory_order_relaxed);
        const uint32_t nowMs    = millis();
        if (periodMs > 0u && static_cast<uint32_t>(nowMs - lastReportMs) >= periodMs) {
            lastReportMs = nowMs;
            if (g_qaMutex != nullptr) xSemaphoreTake(g_qaMutex, portMAX_DELAY);
            printQaLineLocked();
            if (g_qaMutex != nullptr) xSemaphoreGive(g_qaMutex);
        }

        // Always yield >= 2 ms so IDLE0, Wi-Fi, UI, and UART CLI stay responsive
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

// ---------------------------------------------------------------------------
// UART0 Debug CLI command handlers (Core 0)
// ---------------------------------------------------------------------------
void printHelp() {
    Serial.println("[CLI] === Preamp ESP32 Audio Debug Commands ===");
    Serial.println("[CLI] help                                   - Show this command reference");
    Serial.println("[CLI] status                                 - Full audio/USB/SPDIF/EQ/amp/CPU/RAM/debug status");
    Serial.println("[CLI] gen                                    - Show current generator state");
    Serial.println("[CLI] gen off                                - Disable signal generator");
    Serial.println("[CLI] gen <type> [freq] [db] [inject] [ch] [freq2] [sweep_ms]");
    Serial.println("[CLI]   type:   sine|square|saw|white|pink|ramp|dual|sweep|silence");
    Serial.println("[CLI]   freq:   Hz (20..40000, default 1000; ignored for noise/ramp/silence)");
    Serial.println("[CLI]   db:     dBFS (-80..0, default -12)");
    Serial.println("[CLI]   inject: pre|post|bt|ana|usb|spdif (default pre)");
    Serial.println("[CLI]   ch:     both|l|r (default both)");
    Serial.println("[CLI]   freq2:  2nd tone Hz for dual (def 7000) or end Hz for sweep (def 20000)");
    Serial.println("[CLI]   sweep_ms: log sweep duration in ms (default 5000)");
    Serial.println("[CLI] qa                                     - Show QualityAnalysisStream state & stats");
    Serial.println("[CLI] qa on [out|pre|bt|ana|usb|spdif] [period_ms] - Enable QA (def out, 1000ms; 0=quiet)");
    Serial.println("[CLI] qa off                                 - Disable QualityAnalysisStream");
    Serial.println("[CLI] qa stats | qa reset                    - Print or reset QA counters");
    Serial.println("[CLI] qa tonality <on|off> [buf_samples]     - Toggle autocorrelation tonality (def off, 512)");
    Serial.println("[CLI] qa thresh <click|silence|clip_margin|dropout|clip> <val>");
    Serial.println("[CLI] meters                                 - Print live L/R peak meters in dBFS");
    Serial.println("[CLI] fft [out|bt|ana|usb|spdif]             - Print 32-bin log FFT (optional tap switch)");
    Serial.println("[CLI] vol [db] [pan] [mute|unmute]           - Live master volume/pan/mute (non-persistent)");
    Serial.println("[CLI] eq [status|bypass|enable|flat]         - Inspect/toggle/flatten EQ (non-persistent)");
    Serial.println("[CLI] eq band <1-10> <type> <freq> <gain> <q> [on|off]");
    Serial.println("[CLI] amp [status|reset]                     - Amp status or trigger 250ms manual reset");
    Serial.println("[CLI] tasks [ms]                             - Per-task CPU% & stack HWM profiler (def 1000ms)");
}

void cmdStatus() {
    if (g_cliCtx.audio == nullptr || g_cliCtx.hw == nullptr) return;
    const BoardStatus  st = g_cliCtx.hw->status();
    const UsbDiagStats ud = g_cliCtx.audio->usbDiagStats();
    char netStr[48]{};
    if (g_cliCtx.web != nullptr) {
        g_cliCtx.web->copyStatusLine(netStr, sizeof(netStr));
    }
    const uint8_t cpu0 = g_cliCtx.ui != nullptr ? g_cliCtx.ui->cpu0Percent() : 0u;
    const uint8_t cpu1 = g_cliCtx.ui != nullptr ? g_cliCtx.ui->cpu1Percent() : 0u;

    Serial.printf("[STATUS] blocks=%lu cpu0=%u%% cpu1=%u%% sram=%zuB psram=%luB net='%s'\n",
                  static_cast<unsigned long>(g_cliCtx.audio->blocksTransferred()),
                  static_cast<unsigned>(cpu0),
                  static_cast<unsigned>(cpu1),
                  heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                  static_cast<unsigned long>(ESP.getFreePsram()),
                  netStr);
    Serial.printf("[STATUS] amp=%s(fault=%u clip=%u reset=%u standby=%u) jack=%u codecErr=%u srcMask=0x%02X\n",
                  st.ampFault ? "FAULT" : (st.ampInReset ? "OFF" : "ON"),
                  st.ampFault ? 1u : 0u,
                  st.ampClipOtw ? 1u : 0u,
                  st.ampInReset ? 1u : 0u,
                  st.ampStandby ? 1u : 0u,
                  st.analogJack ? 1u : 0u,
                  st.codecError ? 1u : 0u,
                  static_cast<unsigned>(st.audioSourceMask));
    Serial.printf("[STATUS] master=%.1fdB pan=%d mute=%u eqPre=-%.1fdB fft=%s(%lu frm/%lu us)\n",
                  g_cliCtx.audio->masterVolumeDb(),
                  static_cast<int>(g_cliCtx.audio->masterPan()),
                  g_cliCtx.audio->masterMuted() ? 1u : 0u,
                  g_cliCtx.audio->eqPeakBoostDb(),
                  fftSourceName(g_cliCtx.audio->fftSource()),
                  static_cast<unsigned long>(g_cliCtx.audio->fftFrameCount()),
                  static_cast<unsigned long>(g_cliCtx.audio->fftLastComputeUs()));
    Serial.printf("[STATUS] usb=%s/%luHz rx=%s(fill=%.1f%% drop=%lu uflow=%lu rxDropB=%lu rst=%lu) tx=%s(armed=%u fill=%.1f%% ovr=%lu uflow=%lu sent=%luB xfer=%lu)\n",
                  g_cliCtx.audio->isUsbMounted() ? "MOUNT" : "UNMOUNT",
                  static_cast<unsigned long>(g_cliCtx.audio->usbSampleRateHz()),
                  g_cliCtx.audio->isUsbStreaming() ? "STREAM" : "IDLE",
                  ud.asrcLevelPct,
                  static_cast<unsigned long>(ud.asrcWriteDrops),
                  static_cast<unsigned long>(ud.asrcUnderflows),
                  static_cast<unsigned long>(ud.usbRxDroppedBytes),
                  static_cast<unsigned long>(ud.usbResets),
                  g_cliCtx.audio->isUsbTxStreaming() ? "STREAM" : "IDLE",
                  ud.txArmed ? 1u : 0u,
                  ud.txAsrcLevelPct,
                  static_cast<unsigned long>(ud.txOverruns),
                  static_cast<unsigned long>(ud.txUnderflows),
                  static_cast<unsigned long>(ud.txBytesSent),
                  static_cast<unsigned long>(ud.txXferCount));
    Serial.printf("[STATUS] spdif=%s/%luHz gen=%s(inj=%s %.1fHz %.1fdBFS ch=%s) qa=%s(tap=%s period=%lums ton=%s)\n",
                  g_cliCtx.audio->isSpdifLocked() ? "LOCK" : "UNLOCK",
                  static_cast<unsigned long>(g_cliCtx.audio->spdifSampleRateHz()),
                  genTypeName(g_genSharedCfg.type),
                  genInjectName(g_genSharedCfg.inject),
                  g_genSharedCfg.freqHz,
                  g_genSharedCfg.levelDb,
                  genChannelName(g_genSharedCfg.channel),
                  g_qaEnabled.load(std::memory_order_relaxed) ? "ON" : "OFF",
                  qaTapName(static_cast<DebugQaTap>(g_qaTap.load(std::memory_order_relaxed))),
                  static_cast<unsigned long>(g_qaPeriodMs.load(std::memory_order_relaxed)),
                  g_qaTonalityOn.load(std::memory_order_relaxed) ? "on" : "off");
}

void cmdGen(int argc, char** argv) {
    if (argc == 1) {
        Serial.printf("[GEN] type=%s freq=%.1fHz freq2=%.1fHz level=%.1fdBFS inject=%s ch=%s sweep=%lums\n",
                      genTypeName(g_genSharedCfg.type),
                      g_genSharedCfg.freqHz,
                      g_genSharedCfg.freq2Hz,
                      g_genSharedCfg.levelDb,
                      genInjectName(g_genSharedCfg.inject),
                      genChannelName(g_genSharedCfg.channel),
                      static_cast<unsigned long>(g_genSharedCfg.sweepMs));
        return;
    }

    DebugGenType type = DebugGenType::Off;
    if (!parseGenType(argv[1], type)) {
        Serial.printf("[GEN] Unknown type '%s'. Use: off|sine|square|saw|white|pink|ramp|dual|sweep|silence\n", argv[1]);
        return;
    }

    GenTargetCfg cfg = g_genSharedCfg;
    cfg.type = type;
    if (type == DebugGenType::Off) {
        publishGenConfig(cfg);
        Serial.println("[GEN] OFF");
        return;
    }

    // Apply sensible defaults when switching types unless explicitly overridden on this command line
    cfg.freqHz  = (type == DebugGenType::Sweep) ? 20.0f : 1000.0f;
    cfg.freq2Hz = (type == DebugGenType::Sweep) ? 20000.0f : 7000.0f;
    cfg.levelDb = -12.0f;
    cfg.inject  = DebugGenInject::PreEq;
    cfg.channel = DebugGenChannel::Both;
    cfg.sweepMs = 5000u;

    // Allow flexible positional + keyword parsing for convenience:
    //   gen white -18 pre l          (level directly after noise type)
    //   gen sine 1000 -12 pre both   (full positional)
    //   gen dual 1000 -12 pre both 7000
    //   gen sweep 20 -12 pre both 20000 4000
    const bool freqLess = (type == DebugGenType::White || type == DebugGenType::Pink ||
                           type == DebugGenType::Ramp  || type == DebugGenType::Silence);
    int numIdx = 0;
    for (int i = 2; i < argc; ++i) {
        DebugGenInject  inj{};
        DebugGenChannel ch{};
        float           val = 0.0f;
        if (parseGenInject(argv[i], inj)) {
            cfg.inject = inj;
        } else if (parseGenChannel(argv[i], ch)) {
            cfg.channel = ch;
        } else if (parseFloatStrict(argv[i], val)) {
            if (freqLess) {
                if (numIdx == 0) cfg.levelDb = val;
            } else {
                if (numIdx == 0)      cfg.freqHz  = val;
                else if (numIdx == 1) cfg.levelDb = val;
                else if (numIdx == 2) cfg.freq2Hz = val;
                else if (numIdx == 3) cfg.sweepMs = (val >= 100.0f) ? static_cast<uint32_t>(val) : 100u;
            }
            ++numIdx;
        } else {
            Serial.printf("[GEN] Ignoring unrecognized token '%s'\n", argv[i]);
        }
    }

    if (cfg.freqHz < 20.0f)     cfg.freqHz  = 20.0f;
    if (cfg.freqHz > 40000.0f)  cfg.freqHz  = 40000.0f;
    if (cfg.freq2Hz < 20.0f)    cfg.freq2Hz = 20.0f;
    if (cfg.freq2Hz > 40000.0f) cfg.freq2Hz = 40000.0f;
    if (cfg.levelDb < -80.0f)   cfg.levelDb = -80.0f;
    if (cfg.levelDb > 0.0f)     cfg.levelDb = 0.0f;
    if (cfg.sweepMs < 100u)     cfg.sweepMs = 100u;
    if (cfg.sweepMs > 60000u)   cfg.sweepMs = 60000u;

    publishGenConfig(cfg);
    Serial.printf("[GEN] ON type=%s freq=%.1fHz freq2=%.1fHz level=%.1fdBFS inject=%s ch=%s sweep=%lums\n",
                  genTypeName(cfg.type),
                  cfg.freqHz,
                  cfg.freq2Hz,
                  cfg.levelDb,
                  genInjectName(cfg.inject),
                  genChannelName(cfg.channel),
                  static_cast<unsigned long>(cfg.sweepMs));
}

void cmdQa(int argc, char** argv) {
    if (argc == 1) {
        if (g_qaMutex != nullptr) xSemaphoreTake(g_qaMutex, portMAX_DELAY);
        Serial.printf("[QA] enabled=%s period=%lums tonality=%s(buf=%d)\n",
                      g_qaEnabled.load(std::memory_order_relaxed) ? "ON" : "OFF",
                      static_cast<unsigned long>(g_qaPeriodMs.load(std::memory_order_relaxed)),
                      g_qaTonalityOn.load(std::memory_order_relaxed) ? "on" : "off",
                      g_qaTonalityBuf.load(std::memory_order_relaxed));
        printQaLineLocked();
        if (g_qaMutex != nullptr) xSemaphoreGive(g_qaMutex);
        return;
    }

    if (eqIgnoreCase(argv[1], "off")) {
        g_qaEnabled.store(false, std::memory_order_release);
        Serial.println("[QA] OFF");
        return;
    }

    if (eqIgnoreCase(argv[1], "on")) {
        DebugQaTap tap      = static_cast<DebugQaTap>(g_qaTap.load(std::memory_order_relaxed));
        uint32_t   periodMs = g_qaPeriodMs.load(std::memory_order_relaxed);
        for (int i = 2; i < argc; ++i) {
            DebugQaTap parsedTap{};
            float      val = 0.0f;
            if (parseQaTap(argv[i], parsedTap)) {
                tap = parsedTap;
            } else if (parseFloatStrict(argv[i], val) && val >= 0.0f) {
                periodMs = static_cast<uint32_t>(val);
            }
        }
        g_qaEnabled.store(false, std::memory_order_release);
        vTaskDelay(pdMS_TO_TICKS(5));
        if (g_qaMutex != nullptr) xSemaphoreTake(g_qaMutex, portMAX_DELAY);
        g_qaRing.consumerClear();
        g_qaRingDrops.store(0u, std::memory_order_relaxed);
        g_qaStream.clearStats();
        g_qaTap.store(static_cast<uint8_t>(tap), std::memory_order_release);
        g_qaPeriodMs.store(periodMs, std::memory_order_release);
        g_qaEnabled.store(true, std::memory_order_release);
        if (g_qaMutex != nullptr) xSemaphoreGive(g_qaMutex);
        Serial.printf("[QA] ON tap=%s period=%lums tonality=%s\n",
                      qaTapName(tap),
                      static_cast<unsigned long>(periodMs),
                      g_qaTonalityOn.load(std::memory_order_relaxed) ? "on" : "off");
        return;
    }

    if (eqIgnoreCase(argv[1], "stats")) {
        if (g_qaMutex != nullptr) xSemaphoreTake(g_qaMutex, portMAX_DELAY);
        printQaLineLocked();
        if (g_qaMutex != nullptr) xSemaphoreGive(g_qaMutex);
        return;
    }

    if (eqIgnoreCase(argv[1], "reset")) {
        if (g_qaMutex != nullptr) xSemaphoreTake(g_qaMutex, portMAX_DELAY);
        g_qaStream.clearStats();
        g_qaRingDrops.store(0u, std::memory_order_relaxed);
        if (g_qaMutex != nullptr) xSemaphoreGive(g_qaMutex);
        Serial.println("[QA] Stats reset");
        return;
    }

    if (eqIgnoreCase(argv[1], "tonality") && argc >= 3) {
        const bool enable = eqIgnoreCase(argv[2], "on") || eqIgnoreCase(argv[2], "1");
        int bufSamples    = g_qaTonalityBuf.load(std::memory_order_relaxed);
        if (argc >= 4) {
            float v = 0.0f;
            if (parseFloatStrict(argv[3], v) && v >= 64.0f && v <= 4096.0f) {
                bufSamples = static_cast<int>(v);
            }
        }
        if (g_qaMutex != nullptr) xSemaphoreTake(g_qaMutex, portMAX_DELAY);
        if (enable) {
            // Enable first (which resets buffer size to auto), then clamp buffer size for 96 kHz CPU safety
            g_qaStream.setTonalityEnabled(true);
            g_qaStream.setTonalityBufferSize(bufSamples);
            g_qaTonalityBuf.store(bufSamples, std::memory_order_relaxed);
            g_qaTonalityOn.store(true, std::memory_order_relaxed);
        } else {
            g_qaStream.setTonalityEnabled(false);
            g_qaTonalityOn.store(false, std::memory_order_relaxed);
        }
        if (g_qaMutex != nullptr) xSemaphoreGive(g_qaMutex);
        Serial.printf("[QA] Tonality %s (buf=%d)\n", enable ? "ON" : "OFF", bufSamples);
        return;
    }

    if (eqIgnoreCase(argv[1], "thresh") && argc >= 4) {
        float val = 0.0f;
        if (!parseFloatStrict(argv[3], val)) {
            Serial.println("[QA] Invalid threshold value");
            return;
        }
        if (g_qaMutex != nullptr) xSemaphoreTake(g_qaMutex, portMAX_DELAY);
        if (eqIgnoreCase(argv[2], "click")) {
            g_qaStream.setClickThreshold(val);
            Serial.printf("[QA] click_threshold=%.4f\n", val);
        } else if (eqIgnoreCase(argv[2], "silence")) {
            g_qaStream.setSilenceThreshold(val);
            Serial.printf("[QA] silence_threshold=%.5f\n", val);
        } else if (eqIgnoreCase(argv[2], "clip_margin")) {
            g_qaStream.setClippingMargin(val);
            Serial.printf("[QA] clipping_margin=%.4f\n", val);
        } else if (eqIgnoreCase(argv[2], "dropout")) {
            g_qaStream.setDropoutMinSamples(static_cast<int>(val));
            Serial.printf("[QA] dropout_min_samples=%d\n", static_cast<int>(val));
        } else if (eqIgnoreCase(argv[2], "clip")) {
            g_qaStream.setClippingMinSamples(static_cast<int>(val));
            Serial.printf("[QA] clipping_min_samples=%d\n", static_cast<int>(val));
        } else {
            Serial.println("[QA] Unknown thresh key (use click|silence|clip_margin|dropout|clip)");
        }
        if (g_qaMutex != nullptr) xSemaphoreGive(g_qaMutex);
        return;
    }

    Serial.println("[QA] Usage: qa [on [tap] [period_ms] | off | stats | reset | tonality <on|off> [buf] | thresh <key> <val>]");
}

void cmdMeters() {
    if (g_cliCtx.audio == nullptr) return;
    const AudioMetersSnapshot m = g_cliCtx.audio->readLatestMetersDb();
    Serial.printf("[METERS] BT=(%.1f,%.1f) ANA=(%.1f,%.1f) USB=(%.1f,%.1f) SPDIF=(%.1f,%.1f) OUT=(%.1f,%.1f) dBFS\n",
                  m.inputPeakDbL[0], m.inputPeakDbR[0],
                  m.inputPeakDbL[1], m.inputPeakDbR[1],
                  m.inputPeakDbL[2], m.inputPeakDbR[2],
                  m.inputPeakDbL[3], m.inputPeakDbR[3],
                  m.outPeakDbL, m.outPeakDbR);
}

void cmdFft(int argc, char** argv) {
    if (g_cliCtx.audio == nullptr) return;
    if (argc >= 2) {
        FftSource src{};
        if (!parseFftSource(argv[1], src)) {
            Serial.println("[FFT] Unknown source (use out|bt|ana|usb|spdif)");
            return;
        }
        g_cliCtx.audio->setFftSource(src);
        Serial.printf("[FFT] Source switched to %s (wait ~150ms for fresh frame)\n", fftSourceName(src));
        vTaskDelay(pdMS_TO_TICKS(150));
    }

    FftSnapshot snap{};
    g_cliCtx.audio->readFftSnapshot(snap);
    int    peakBin = 0;
    int8_t peakDb  = -127;
    for (int i = 0; i < FFT_LOG_BINS; ++i) {
        if (snap.binsDb[i] > peakDb) {
            peakDb  = snap.binsDb[i];
            peakBin = i;
        }
    }
    // Log-spaced bin center frequencies (20 Hz .. 20 kHz across FFT_LOG_BINS bins)
    const float peakHz = 20.0f * powf(1000.0f, (static_cast<float>(peakBin) + 0.5f) / static_cast<float>(FFT_LOG_BINS));
    Serial.printf("[FFT] src=%s frame=%lu peakBin=%d(~%.0fHz)=%ddBFS bins:",
                  fftSourceName(snap.source),
                  static_cast<unsigned long>(snap.frameSeq),
                  peakBin, peakHz, static_cast<int>(peakDb));
    for (int i = 0; i < FFT_LOG_BINS; ++i) {
        Serial.printf(" %d", static_cast<int>(snap.binsDb[i]));
    }
    Serial.println();
}

void cmdVol(int argc, char** argv) {
    if (g_cliCtx.audio == nullptr) return;
    if (argc == 1) {
        Serial.printf("[VOL] master=%.1fdB pan=%d mute=%u\n",
                      g_cliCtx.audio->masterVolumeDb(),
                      static_cast<int>(g_cliCtx.audio->masterPan()),
                      g_cliCtx.audio->masterMuted() ? 1u : 0u);
        return;
    }

    float  volDb = g_cliCtx.audio->masterVolumeDb();
    int8_t pan   = g_cliCtx.audio->masterPan();
    bool   muted = g_cliCtx.audio->masterMuted();
    int    numIdx = 0;
    for (int i = 1; i < argc; ++i) {
        float val = 0.0f;
        if (eqIgnoreCase(argv[i], "mute")) {
            muted = true;
        } else if (eqIgnoreCase(argv[i], "unmute")) {
            muted = false;
        } else if (parseFloatStrict(argv[i], val)) {
            if (numIdx == 0) {
                volDb = val;
            } else if (numIdx == 1) {
                if (val < -100.0f) val = -100.0f;
                if (val > 100.0f)  val = 100.0f;
                pan = static_cast<int8_t>(val);
            }
            ++numIdx;
        }
    }
    g_cliCtx.audio->setMasterVolume(volDb, pan, muted);
    Serial.printf("[VOL] Set master=%.1fdB pan=%d mute=%u (volatile, NVS unchanged)\n",
                  g_cliCtx.audio->masterVolumeDb(),
                  static_cast<int>(g_cliCtx.audio->masterPan()),
                  g_cliCtx.audio->masterMuted() ? 1u : 0u);
}

void cmdEq(int argc, char** argv) {
    if (g_cliCtx.audio == nullptr) return;
    EqConfig cfg{};
    g_cliCtx.audio->getEqConfig(cfg);

    if (argc == 1 || eqIgnoreCase(argv[1], "status")) {
        Serial.printf("[EQ] bypassed=%u preGain=-%.2fdB\n",
                      cfg.bypassed ? 1u : 0u,
                      g_cliCtx.audio->eqPeakBoostDb());
        for (uint8_t i = 0; i < EQ_BAND_COUNT; ++i) {
            const EqBandConfig& b = cfg.bands[i];
            Serial.printf("[EQ]   B%u: %s %-9s %7.1fHz %+5.1fdB Q=%.2f\n",
                          static_cast<unsigned>(i + 1u),
                          b.enabled ? "ON " : "OFF",
                          eqFilterName(b.type),
                          b.freqHz, b.gainDb, b.q);
        }
        return;
    }

    if (eqIgnoreCase(argv[1], "bypass")) {
        cfg.bypassed = true;
        g_cliCtx.audio->setEqConfig(cfg);
        Serial.println("[EQ] Bypassed (volatile, NVS unchanged)");
        return;
    }
    if (eqIgnoreCase(argv[1], "enable")) {
        cfg.bypassed = false;
        g_cliCtx.audio->setEqConfig(cfg);
        Serial.printf("[EQ] Enabled (preGain=-%.2fdB, volatile)\n", g_cliCtx.audio->eqPeakBoostDb());
        return;
    }
    if (eqIgnoreCase(argv[1], "flat")) {
        cfg = EqConfig::defaultFlat();
        g_cliCtx.audio->setEqConfig(cfg);
        Serial.println("[EQ] Flattened all 10 bands (volatile, NVS unchanged)");
        return;
    }
    if (eqIgnoreCase(argv[1], "band") && argc >= 7) {
        float idxF = 0.0f, freq = 1000.0f, gain = 0.0f, q = 1.0f;
        EqFilterType ftype{};
        if (!parseFloatStrict(argv[2], idxF) || idxF < 1.0f || idxF > static_cast<float>(EQ_BAND_COUNT) ||
            !parseEqFilter(argv[3], ftype) ||
            !parseFloatStrict(argv[4], freq) ||
            !parseFloatStrict(argv[5], gain) ||
            !parseFloatStrict(argv[6], q)) {
            Serial.println("[EQ] Usage: eq band <1-10> <peak|lowshelf|highshelf|lowpass|highpass|notch|allpass> <freq> <gain_db> <q> [on|off]");
            return;
        }
        const uint8_t idx = static_cast<uint8_t>(idxF) - 1u;
        cfg.bands[idx].type   = ftype;
        cfg.bands[idx].freqHz = freq;
        cfg.bands[idx].gainDb = gain;
        cfg.bands[idx].q      = q;
        if (argc >= 8) {
            cfg.bands[idx].enabled = !(eqIgnoreCase(argv[7], "off") || eqIgnoreCase(argv[7], "0"));
        } else {
            cfg.bands[idx].enabled = true;
        }
        cfg = eq_math::sanitizeConfig(cfg);
        g_cliCtx.audio->setEqConfig(cfg);
        Serial.printf("[EQ] Band %u -> %s %s %.1fHz %+.1fdB Q=%.2f (preGain=-%.2fdB, volatile)\n",
                      static_cast<unsigned>(idx + 1u),
                      cfg.bands[idx].enabled ? "ON" : "OFF",
                      eqFilterName(cfg.bands[idx].type),
                      cfg.bands[idx].freqHz,
                      cfg.bands[idx].gainDb,
                      cfg.bands[idx].q,
                      g_cliCtx.audio->eqPeakBoostDb());
        return;
    }

    Serial.println("[EQ] Usage: eq [status|bypass|enable|flat | band <1-10> <type> <freq> <gain> <q> [on|off]]");
}

void cmdAmp(int argc, char** argv) {
    if (g_cliCtx.hw == nullptr) return;
    if (argc >= 2 && eqIgnoreCase(argv[1], "reset")) {
        g_cliCtx.hw->triggerManualAmpReset();
        Serial.println("[AMP] Manual 250 ms RESETn pulse triggered");
        return;
    }
    const BoardStatus st = g_cliCtx.hw->status();
    Serial.printf("[AMP] state=%s fault=%u clipOtw=%u inReset=%u standby=%u audioDet=%u srcMask=0x%02X onDelay=%ums offDelay=%us\n",
                  st.ampFault ? "FAULT" : (st.ampInReset ? "OFF" : "ON"),
                  st.ampFault ? 1u : 0u,
                  st.ampClipOtw ? 1u : 0u,
                  st.ampInReset ? 1u : 0u,
                  st.ampStandby ? 1u : 0u,
                  st.audioDetected ? 1u : 0u,
                  static_cast<unsigned>(st.audioSourceMask),
                  static_cast<unsigned>(g_cliCtx.hw->ampOnDelayMs()),
                  static_cast<unsigned>(g_cliCtx.hw->ampOffDelaySec()));
}

void cmdTasks(int argc, char** argv) {
    uint32_t sampleMs = 1000u;
    if (argc >= 2) {
        float v = 1000.0f;
        if (parseFloatStrict(argv[1], v) && v >= 100.0f && v <= 5000.0f) {
            sampleMs = static_cast<uint32_t>(v);
        }
    }

    constexpr UBaseType_t kMaxTasks = 32u;
    auto* snapA = static_cast<TaskStatus_t*>(
        heap_caps_calloc(kMaxTasks, sizeof(TaskStatus_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    auto* snapB = static_cast<TaskStatus_t*>(
        heap_caps_calloc(kMaxTasks, sizeof(TaskStatus_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (snapA == nullptr || snapB == nullptr) {
        if (snapA != nullptr) heap_caps_free(snapA);
        if (snapB != nullptr) heap_caps_free(snapB);
        Serial.println("[TASKS] PSRAM alloc failed");
        return;
    }

    uint32_t totalA = 0u, totalB = 0u;
    const UBaseType_t nA = uxTaskGetSystemState(snapA, kMaxTasks, &totalA);
    vTaskDelay(pdMS_TO_TICKS(sampleMs));
    const UBaseType_t nB = uxTaskGetSystemState(snapB, kMaxTasks, &totalB);
    const uint32_t dt = (totalB > totalA) ? (totalB - totalA) : 1u;

    Serial.printf("[TASKS] Per-task CPU%% over %lu ms (dt=%lu us, %u tasks):\n",
                  static_cast<unsigned long>(sampleMs),
                  static_cast<unsigned long>(dt),
                  static_cast<unsigned>(nB));
    for (UBaseType_t i = 0; i < nB; ++i) {
        uint32_t runDelta = 0u;
        for (UBaseType_t j = 0; j < nA; ++j) {
            if (snapA[j].xHandle == snapB[i].xHandle) {
                runDelta = snapB[i].ulRunTimeCounter - snapA[j].ulRunTimeCounter;
                break;
            }
        }
        const float pct = (100.0f * static_cast<float>(runDelta)) / static_cast<float>(dt);
        const BaseType_t coreId = xTaskGetCoreID(snapB[i].xHandle);
        const int coreNum = (coreId == tskNO_AFFINITY) ? -1 : static_cast<int>(coreId);
        Serial.printf("[TASKS]   %-16s core=%2d prio=%2u cpu=%5.1f%% hwm=%5uB\n",
                      snapB[i].pcTaskName,
                      coreNum,
                      static_cast<unsigned>(snapB[i].uxCurrentPriority),
                      pct,
                      static_cast<unsigned>(snapB[i].usStackHighWaterMark));
    }

    heap_caps_free(snapA);
    heap_caps_free(snapB);
}

void dispatchCliLine(char* line) {
    char* argv[12]{};
    int   argc = 0;
    char* p    = line;
    while (*p != '\0' && argc < 12) {
        while (*p != '\0' && std::isspace(static_cast<unsigned char>(*p))) ++p;
        if (*p == '\0') break;
        argv[argc++] = p;
        while (*p != '\0' && !std::isspace(static_cast<unsigned char>(*p))) ++p;
        if (*p != '\0') *p++ = '\0';
    }
    if (argc == 0) return;

    if (eqIgnoreCase(argv[0], "help") || eqIgnoreCase(argv[0], "?")) {
        printHelp();
    } else if (eqIgnoreCase(argv[0], "status")) {
        cmdStatus();
    } else if (eqIgnoreCase(argv[0], "gen")) {
        cmdGen(argc, argv);
    } else if (eqIgnoreCase(argv[0], "qa")) {
        cmdQa(argc, argv);
    } else if (eqIgnoreCase(argv[0], "meters")) {
        cmdMeters();
    } else if (eqIgnoreCase(argv[0], "fft")) {
        cmdFft(argc, argv);
    } else if (eqIgnoreCase(argv[0], "vol")) {
        cmdVol(argc, argv);
    } else if (eqIgnoreCase(argv[0], "eq")) {
        cmdEq(argc, argv);
    } else if (eqIgnoreCase(argv[0], "amp")) {
        cmdAmp(argc, argv);
    } else if (eqIgnoreCase(argv[0], "tasks")) {
        cmdTasks(argc, argv);
    } else {
        Serial.printf("[CLI] Unknown command '%s' (type 'help')\n", argv[0]);
    }
}

void uartCliCore0Task(void* /*param*/) {
    static char lineBuf[160];
    size_t      pos = 0u;

    for (;;) {
        while (Serial.available() > 0) {
            const int c = Serial.read();
            if (c < 0) break;
            if (c == '\r' || c == '\n') {
                if (pos > 0u) {
                    lineBuf[pos] = '\0';
                    dispatchCliLine(lineBuf);
                    pos = 0u;
                }
            } else if (c == '\b' || c == 0x7F) {
                if (pos > 0u) --pos;
            } else if (pos + 1u < sizeof(lineBuf) && c >= 0x20 && c < 0x7F) {
                lineBuf[pos++] = static_cast<char>(c);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

}  // namespace

bool AudioDebug::begin() {
    if (g_qaMutex == nullptr) {
        g_qaMutex = xSemaphoreCreateMutexStatic(&g_qaMutexBuf);
    }
    g_qaRing.beginPsram();

    // Initialize all arduino-audio-tools SoundGenerators once during setup() (zero Core 1 allocations)
    g_genSine.begin(kMono32Info, 1000.0f);
    g_genSquare.begin(kMono32Info, 1000.0f);
    g_genSaw.begin(kMono32Info, 1000.0f);
    g_genWhite.begin(kMono16Info);
    g_genPink.begin(kMono16Info);
    g_genRamp.begin(kMono16Info);
    g_genDualA.begin(kMono32Info, 1000.0f);
    g_genDualB.begin(kMono32Info, 7000.0f);
    g_genDualMix.clear();
    g_genDualMix.add(g_genDualA);
    g_genDualMix.add(g_genDualB);
    g_genDualMix.begin(kMono32Info);
    g_genSweep.begin(kMono32Info, 20.0f);
    g_genSilence.begin(kMono32Info);

    // Initialize QualityAnalysisStream at 48 kHz (2:1 decimated on Core 0) with tonality disabled by default
    g_qaStream.setTonalityEnabled(false);
    g_qaStream.setNoiseFloorBlockSize(1024);
    g_qaStream.begin(kQaAudioInfo);
    g_qaStream.setClickThreshold(0.5f);
    g_qaStream.setDropoutMinSamples(10);
    g_qaStream.setSilenceThreshold(0.001f);
    g_qaStream.setClippingMinSamples(3);
    g_qaStream.setClippingMargin(0.005f);

    Serial.println("[DBG] AudioDebug ready (9 audio-tools generators + QualityAnalysisStream + UART0 CLI; type 'help')");
    return true;
}

bool AudioDebug::startTasks(AudioEngine& audio,
                            BoardHw& hw,
                            SettingsStore& settings,
                            UiManager& ui,
                            WebManager& web) {
    g_cliCtx.audio    = &audio;
    g_cliCtx.hw       = &hw;
    g_cliCtx.settings = &settings;
    g_cliCtx.ui       = &ui;
    g_cliCtx.web      = &web;

    BaseType_t qaOk = xTaskCreatePinnedToCoreWithCaps(
        qaCore0Task, "qa_core0", 3072, nullptr, 2, &g_qaTaskHandle, 0,
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (qaOk != pdPASS) {
        qaOk = xTaskCreatePinnedToCore(qaCore0Task, "qa_core0", 3072, nullptr, 2, &g_qaTaskHandle, 0);
    }
    BaseType_t cliOk = xTaskCreatePinnedToCoreWithCaps(
        uartCliCore0Task, "uart_cli", 3584, nullptr, 2, nullptr, 0,
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (cliOk != pdPASS) {
        cliOk = xTaskCreatePinnedToCore(uartCliCore0Task, "uart_cli", 3584, nullptr, 2, nullptr, 0);
    }
    return (qaOk == pdPASS) && (cliOk == pdPASS);
}

bool AudioDebug::isGeneratorActive() const {
    return g_genActiveType.load(std::memory_order_relaxed) !=
           static_cast<uint8_t>(DebugGenType::Off);
}

DebugGenInject AudioDebug::generatorInjectPoint() const {
    return static_cast<DebugGenInject>(g_genInjectAtomic.load(std::memory_order_relaxed));
}

void AudioDebug::generateBlock(int32_t* dstStereo, size_t frameCount) {
    if (dstStereo == nullptr || frameCount == 0u) return;

    applyRtGenConfigIfDirty();

    const DebugGenType    type = g_rtGenCfg.type;
    const DebugGenChannel ch   = g_rtGenCfg.channel;
    const bool            enL  = (ch != DebugGenChannel::Right);
    const bool            enR  = (ch != DebugGenChannel::Left);

    if (type == DebugGenType::Off || type == DebugGenType::Silence) {
        for (size_t i = 0; i < frameCount; ++i) {
            const int32_t s = g_genSilence.readSample();
            dstStereo[i * 2u + 0u] = enL ? s : 0;
            dstStereo[i * 2u + 1u] = enR ? s : 0;
        }
        return;
    }

    if (type == DebugGenType::Sweep) {
        // Update log sweep frequency once per block (375 Hz smooth rate, phase-continuous FastIntSineGenerator)
        const float frac = static_cast<float>(g_rtSweepSample) / static_cast<float>(g_rtSweepTotal);
        const float fStart = g_rtGenCfg.freqHz;
        const float fEnd   = g_rtGenCfg.freq2Hz;
        const float fCur   = fStart * powf(fEnd / fStart, frac);
        g_genSweep.setFrequency(fCur);
        g_rtSweepSample += static_cast<uint32_t>(frameCount);
        if (g_rtSweepSample >= g_rtSweepTotal) {
            g_rtSweepSample -= g_rtSweepTotal;
        }
        for (size_t i = 0; i < frameCount; ++i) {
            const int32_t s = g_genSweep.readSample();
            dstStereo[i * 2u + 0u] = enL ? s : 0;
            dstStereo[i * 2u + 1u] = enR ? s : 0;
        }
        return;
    }

    if (type == DebugGenType::White) {
        const float scale = g_rtGenAmpLinear / 32767.0f;
        for (size_t i = 0; i < frameCount; ++i) {
            const int32_t sL = enL ? clampInt32(static_cast<float>(g_genWhite.readSample()) * scale) : 0;
            const int32_t sR = enR ? clampInt32(static_cast<float>(g_genWhite.readSample()) * scale) : 0;
            dstStereo[i * 2u + 0u] = sL;
            dstStereo[i * 2u + 1u] = sR;
        }
        return;
    }

    if (type == DebugGenType::Pink) {
        const float scale = g_rtGenAmpLinear / static_cast<float>(kPinkMeanOffset);
        for (size_t i = 0; i < frameCount; ++i) {
            const int32_t sL = enL ? clampInt32(static_cast<float>(static_cast<int32_t>(g_genPink.readSample()) - kPinkMeanOffset) * scale) : 0;
            const int32_t sR = enR ? clampInt32(static_cast<float>(static_cast<int32_t>(g_genPink.readSample()) - kPinkMeanOffset) * scale) : 0;
            dstStereo[i * 2u + 0u] = sL;
            dstStereo[i * 2u + 1u] = sR;
        }
        return;
    }

    if (type == DebugGenType::Ramp) {
        const float scale = g_rtGenAmpLinear / kRampMaxVal;
        for (size_t i = 0; i < frameCount; ++i) {
            const int32_t s = clampInt32(static_cast<float>(g_genRamp.readSample()) * scale);
            dstStereo[i * 2u + 0u] = enL ? s : 0;
            dstStereo[i * 2u + 1u] = enR ? s : 0;
        }
        return;
    }

    SoundGenerator<int32_t>* gen = &g_genSine;
    switch (type) {
        case DebugGenType::Sine:   gen = &g_genSine;    break;
        case DebugGenType::Square: gen = &g_genSquare;  break;
        case DebugGenType::Saw:    gen = &g_genSaw;     break;
        case DebugGenType::Dual:   gen = &g_genDualMix; break;
        default:                   gen = &g_genSine;    break;
    }
    for (size_t i = 0; i < frameCount; ++i) {
        const int32_t s = gen->readSample();
        dstStereo[i * 2u + 0u] = enL ? s : 0;
        dstStereo[i * 2u + 1u] = enR ? s : 0;
    }
}

bool AudioDebug::isQaEnabled() const {
    return g_qaEnabled.load(std::memory_order_relaxed);
}

DebugQaTap AudioDebug::qaTap() const {
    return static_cast<DebugQaTap>(g_qaTap.load(std::memory_order_relaxed));
}

void AudioDebug::pushQaBlock(const int32_t* stereoSamples, size_t frameCount) {
    if (stereoSamples == nullptr || frameCount == 0u) return;
    const size_t byteLen = frameCount * AUDIO_CHANNELS * sizeof(int32_t);
    if (!g_qaRing.push(reinterpret_cast<const uint8_t*>(stereoSamples), byteLen)) {
        g_qaRingDrops.fetch_add(1u, std::memory_order_relaxed);
    }
}
