// SPDX-License-Identifier: MIT
// ZTM KontrolEQ8 - 8-band Mid/Side dynamic EQ, CLAP plug-in with its own screen for Melodee (MPC Sample).
//
// Controls on the screen (sample_screen.h):
//   + / -             : pick the EQ point (1..8)
//   encoder (notched) : page: 1 EQ (Freq, Gain, Q) / 2 FILTER (Active, Type, M/S) / 3 DYNAMIC 1 (Dynamic on/off, Source, Key band) /
//                       4 DYNAMIC 2 (Dynamic gain, Threshold, Release) / 5 SIDECHAIN (Key, Key gain, Listen) /
//                       6 OUT (Output, Spectrum, Speed)
//   encoder push      : next page
//   SHIFT (held)      : the FILTER page, whatever page is selected
//   K1 K2 K3          : the three parameters of the page
//
// Threads: the audio thread runs the EQ only. A small analyser thread turns the post-EQ Mid/Side tap into a
// spectrum and asks the host for a redraw. The screen thread (draw/input/controls) only reads.

#include <clap/clap.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cctype>
#include <cstring>
#include <mutex>
#include <thread>
#include <vector>

#include "kontroleq_engine.h"
#include "kq_gfx.h"
#include "sample_screen.h"
#include "sample_sidechain.h"

namespace {

using gfx::rgb;

// ---------------------------------------------------------------------------------------------------------------
// Parameters. IDs are frozen (saved projects and presets use them): only ever append.
//   band b: b*6 + {On, Type, Mode, Freq, Gain, Q}      48 Output   49 Spectrum on/off   50 Spectrum speed
//   band b dynamics: 51 + b*6 + {Dynamic on, Sidechain track, Sidechain pad, Dynamic gain, Threshold, Release}
// Values are kept in the host's own units: Freq, Q and Release as 0..1 knob positions, Gain/Output/Threshold in dB,
// the rest steps.
// ---------------------------------------------------------------------------------------------------------------
enum BandParamOffset { kPOn = 0, kPType = 1, kPMode = 2, kPFreq = 3, kPGain = 4, kPQ = 5, kPCount = 6 };
constexpr clap_id kParamOut = kq::kBands * kPCount;   // 48
constexpr clap_id kParamSpectrum = kParamOut + 1;     // 49
constexpr clap_id kParamSpeed = kParamOut + 2;        // 50
enum DynParamOffset { kDOn = 0, kDKey = 1, kDBand = 2, kDGain = 3, kDThr = 4, kDRel = 5, kDCount = 6 };
constexpr clap_id kDynBase = kParamSpeed + 1;         // 51
constexpr clap_id kParamKey = kDynBase + kq::kBands * kDCount;   // 99: the sidechain's KEY (Off, a track, a bus)
constexpr clap_id kParamKeyGain = kParamKey + 1;                // 100
constexpr clap_id kParamKeyListen = kParamKey + 2;              // 101
constexpr uint32_t kTotalParams = kParamKeyListen + 1;          // 102
constexpr uint32_t kParamsV5 = kParamKey;                       // the parameters the state of 1.5 held

constexpr float kOutRange = 15.0f;
constexpr float kDynGainMin = -60.0f, kDynGainMax = 30.0f;   // dB, the gain the dynamics add at full key level
enum Page { kPageEq = 0, kPageFilter, kPageDyn1, kPageDyn2, kPageKey, kPageOut, kPages };
// A point's key: Self (the plug-in's own input) or the sidechain (the plug-in's second audio input, which Melodee
// feeds with the track or the bus picked on the effect's SIDECHAIN page). The second parameter says whether the key goes
// through a band-pass at the point's frequency and width (Band) or whole (Wide).
constexpr float kThrMin = -60.0f;
inline float relMsFromNorm(float u) { return 10.0f * std::pow(100.0f, std::min(std::max(u, 0.0f), 1.0f)); }   // 10 ms .. 1 s
inline float normFromRelMs(float ms) { return std::log(std::min(std::max(ms, 10.0f), 1000.0f) / 10.0f) / std::log(100.0f); }

// Defaults: flat. Points 1, 4, 6 and 8 are on; the others wait, already placed along the spectrum.
constexpr float kDefFreq[kq::kBands] = { 60.0f, 150.0f, 350.0f, 800.0f, 1800.0f, 3500.0f, 7000.0f, 12000.0f };
constexpr int kDefType[kq::kBands] = { kq::kLoShelf, kq::kBell, kq::kBell, kq::kBell, kq::kBell, kq::kBell, kq::kBell, kq::kHiShelf };
constexpr bool kDefOn[kq::kBands] = { true, false, false, true, false, true, false, true };

inline clap_id bandParamId(int band, int offset) { return (clap_id)(band * kPCount + offset); }
inline clap_id dynParamId(int band, int offset) { return (clap_id)(kDynBase + band * kDCount + offset); }

struct ParamSpec { double lo, hi, def; bool stepped; };
ParamSpec paramSpec(clap_id id)
{
    if (id == kParamOut) return { -kOutRange, kOutRange, 0.0, false };
    if (id == kParamSpectrum) return { 0.0, 1.0, 1.0, true };
    if (id == kParamSpeed) return { 0.0, 2.0, 1.0, true };
    if (id == kParamKey) return { 0.0, (double)(SAMPLE_SIDECHAIN_KEYS - 1), 0.0, true };   // Off, Track 1-16, Bus A-D
    if (id == kParamKeyGain) return { -24.0, 24.0, 0.0, false };
    if (id == kParamKeyListen) return { 0.0, 1.0, 0.0, true };
    if (id >= kDynBase && id < kParamKey)
        switch ((id - kDynBase) % kDCount)
        {
            case kDOn: return { 0.0, 1.0, 0.0, true };                       // off by default: no cost
            case kDKey: return { 0.0, 1.0, 1.0, true };                      // Sidechain
            case kDBand: return { 0.0, 2.0, 0.0, true };                     // Auto (Band for Self, Wide for the sidechain), Band, Wide
            case kDGain: return { (double)kDynGainMin, (double)kDynGainMax, 0.0, false };
            case kDThr: return { (double)kThrMin, 0.0, -30.0, false };
            default: return { 0.0, 1.0, (double)normFromRelMs(120.0f), false };
        }
    const int b = (int)(id / kPCount);
    switch (id % kPCount)
    {
        case kPOn: return { 0.0, 1.0, kDefOn[b] ? 1.0 : 0.0, true };
        case kPType: return { 0.0, (double)(kq::kNumTypes - 1), (double)kDefType[b], true };
        case kPMode: return { 0.0, (double)(kq::kNumModes - 1), 0.0, true };
        case kPFreq: return { 0.0, 1.0, (double)kq::normFromFreq(kDefFreq[b]), false };
        case kPGain: return { (double)kq::kGainMin, (double)kq::kGainMax, 0.0, false };
        default: return { 0.0, 1.0, (double)kq::normFromQ(kq::kQMid), false };
    }
}
float clampParam(clap_id id, double v)
{
    const ParamSpec s = paramSpec(id);
    if (!(v == v)) v = s.def;
    v = std::min(std::max(v, s.lo), s.hi);
    if (s.stepped) v = std::floor(v + 0.5);
    return (float)v;
}

const char* const kTypeScreen[kq::kNumTypes] = { "HP 48", "HP 24", "HP 12", "Low Shelf", "Bell", "High Shelf", "Notch", "Band Pass", "LP 12", "LP 24", "LP 48" };
// Presets saved before the 24 dB filters hold the old type numbers (HP48 HP12 LoShelf Bell HiShelf Notch BandPass LP12 LP48).
const int kOldTypeToNew[9] = { kq::kHP48, kq::kHP12, kq::kLoShelf, kq::kBell, kq::kHiShelf, kq::kNotch, kq::kBandPass, kq::kLP12, kq::kLP48 };
const char* const kModeScreen[kq::kNumModes] = { "Full", "Mid", "Side" };
const char* const kSpeedName[3] = { "Slow", "Normal", "Fast" };
const float kSpeedFall[3] = { 9.0f, 20.0f, 48.0f };   // spectrum release, dB per second

// The eight points' colours (the same on the graph, the chips and the cells).
const uint32_t kBandColour[kq::kBands] = {
    rgb(255, 99, 99), rgb(255, 162, 70), rgb(255, 214, 64), rgb(112, 222, 112),
    rgb(72, 212, 255), rgb(104, 148, 255), rgb(176, 120, 255), rgb(255, 112, 214)
};

// ---------------------------------------------------------------------------------------------------------------
// The plug-in's state of mind
// ---------------------------------------------------------------------------------------------------------------
constexpr uint32_t kStateMagic = 0x4B513831u;   // 'KQ81'
constexpr uint32_t kStateVersion = 6u;

struct StateV1 {
    uint32_t magic, version;
    int32_t selectedBand;
    float outDb;
    struct SavedBand { uint8_t on, type, mode, pad; float freq, gain, q; } bands[kq::kBands];
};
struct StateV2 {
    uint32_t magic, version;
    int32_t selectedBand;
    int32_t page;
    float values[kDynBase];   // the 51 parameters of the first builds
};
struct StateV5 {   // versions 3 to 5
    uint32_t magic, version;
    int32_t selectedBand;
    int32_t page;
    float values[kParamsV5];
};
struct StateV6 {
    uint32_t magic, version;
    int32_t selectedBand;
    int32_t page;
    float values[kTotalParams];
};

struct Layout {
    int w = 0, h = 0;
    bool strip = false, chips = false;
    int hdrH = 0, plotX = 0, plotY = 0, plotW = 0, plotH = 0, axisY = 0, chipsY = 0, cellsY = 0, cellH = 0, cellW = 0, margin = 6, gap = 5;
    bool axis = true;
    float dbLo = -18.0f, dbHi = 18.0f;   // the dB window the plot shows (chooseWindow)
    int plotBottom() const { return plotY + plotH; }
    int graphH() const { return plotH - (strip ? 7 : 9); }   // the plot's height above the little keyboard: where the dB window lives
};

struct Ui {   // the screen thread's own
    Layout lay;
    uint32_t area = 99;
    std::vector<uint32_t> bg;
    float vals[kTotalParams];
    bool haveVals = false;
    int sel = -1, page = -1;
    int16_t pots[3] = { -2, -2, -2 };
    uint8_t live[3] = { 2, 2, 2 };
    uint32_t specSeq = 0xFFFFFFFFu;
    float spec[kq::kSpecCols];
    kq::CurveModel curve;
    float curveFs = 0.0f;
    int curveCols = 0;
    float curveKey[kq::kBands * kPCount];
    bool haveCurve = false;
    float curveMid[kq::kMaxCols], curveSide[kq::kMaxCols];      // the EQ as set
    float liveMid[kq::kMaxCols], liveSide[kq::kMaxCols];        // with what the dynamics add right now
    uint32_t liveSig = 0;
    float winLo = -18.0f, winHi = 18.0f;   // the dB window, kept across layouts
    float winKey[kTotalParams];
    bool haveWin = false;
    int colBand[kq::kMaxCols];
    uint32_t colX[kq::kMaxCols];
    int colXWidth = 0;
    float top[kq::kMaxCols];
};

struct Kontroleq {
    clap_plugin_t plugin {};
    const clap_host_t* host = nullptr;
    const clap_host_params_t* hostParams = nullptr;
    const sample_screen_host_t* screenHost = nullptr;

    std::atomic<float> val[kTotalParams];
    std::atomic<int> sel { 0 }, page { 0 };
    std::atomic<bool> shiftHeld { false };
    const sample_sidechain_host* scHost = nullptr;   // Melodee's (a patched one): the plug-in sets the KEY of its slot
    std::atomic<int32_t> sentKey { -1 };             // the KEY last told to the host
    std::atomic<bool> keyTouched { false };          // the KEY was set here (not left at its default): worth telling
    std::atomic<uint32_t> scConstSamples { 0 };   // how long the sidechain input has been flagged silent and constant (the host has no key on it)

    kq::Engine engine;

    // analyser
    kq::Analyzer analyzer;
    std::mutex specMx;
    float specAll[kq::kSpecCols];
    std::atomic<uint32_t> specSeq { 0 };
    std::atomic<float> rate { 44100.0f };
    std::atomic<bool> stopThread { false };
    std::thread thread;

    Ui ui;

    explicit Kontroleq(const clap_host_t* h) : host(h)
    {
        for (uint32_t i = 0; i < kTotalParams; ++i) val[i].store((float)paramSpec(i).def, std::memory_order_relaxed);
        for (float& v : specAll) v = kq::kSpecFloorDb;
        engine.prepare(44100.0f);
        analyzer.prepare(44100.0f);
        pushToEngine();
    }
    ~Kontroleq()
    {
        stopThread.store(true);
        if (thread.joinable()) thread.join();
    }

    float get(clap_id id) const { return val[id].load(std::memory_order_relaxed); }
    // Returns true if the value changed.
    bool set(clap_id id, double v)
    {
        if (id >= kTotalParams) return false;
        const float c = clampParam(id, v);
        if (c == get(id)) return false;
        val[id].store(c, std::memory_order_relaxed);
        if (id == kParamKey) keyTouched.store(true, std::memory_order_relaxed);
        return true;
    }

    kq::BandParams readBand(int b) const
    {
        kq::BandParams p;
        p.on = get(bandParamId(b, kPOn)) >= 0.5f;
        p.type = (int)std::lround(get(bandParamId(b, kPType)));
        p.mode = (int)std::lround(get(bandParamId(b, kPMode)));
        p.freq = kq::freqFromNorm(get(bandParamId(b, kPFreq)));
        p.gain = get(bandParamId(b, kPGain));
        p.q = kq::qFromNorm(get(bandParamId(b, kPQ)));
        p.dynOn = get(dynParamId(b, kDOn)) >= 0.5f;
        p.dynKey = (int)std::lround(get(dynParamId(b, kDKey)));
        const int bandMode = (int)std::lround(get(dynParamId(b, kDBand)));   // 0 Auto, 1 Band, 2 Wide
        p.dynBand = bandMode == 1 || (bandMode == 0 && p.dynKey == 0);
        p.dynGain = get(dynParamId(b, kDGain));
        p.dynThr = get(dynParamId(b, kDThr));
        p.dynRel = relMsFromNorm(get(dynParamId(b, kDRel)));
        return p;
    }
    // A band whose dynamics are really running (on, a type that has a gain, point on).
    bool dynActive(int b) const
    {
        return get(dynParamId(b, kDOn)) >= 0.5f && get(bandParamId(b, kPOn)) >= 0.5f &&
               kq::typeUsesGain((int)std::lround(get(bandParamId(b, kPType))));
    }
    // A number that changes whenever something the screen shows of the dynamics changes visibly.
    uint32_t liveSignature() const
    {
        uint32_t h = 2166136261u;
        auto mix = [&h](long v) { h = (h ^ (uint32_t)v) * 16777619u; };
        for (int b = 0; b < kq::kBands; ++b)
        {
            const bool a = dynActive(b);
            mix(a ? 1 : 0);
            if (!a) continue;
            mix(std::lround(engine.dynOffsetDb(b) * 5.0f));
            mix(std::lround(engine.dynAmount(b) * 30.0f));
            mix(std::lround(engine.dynLevelDb(b)));
        }
        mix(sidechainIdle() ? 1 : 0);
        mix(std::lround(engine.sidechainLevelDb() / 3.0f));
        return h;
    }
    // Only a patched Melodee lets the plug-in set the KEY. On any other the user picks it on Melodee's own SIDECHAIN
    // row (see remoteCount() below).
    bool hostTakesKey() const { return scHost && scHost->set_key; }
    bool spectrumOn() const { return get(kParamSpectrum) >= 0.5f; }
    // The host's sidechain input has been silent for a while and flagged constant: no key is set for this effect
    // (Melodee's SIDECHAIN page, KEY Off), or this host feeds none.
    bool sidechainIdle() const { return scConstSamples.load(std::memory_order_relaxed) > (uint32_t)(1.5f * rate.load(std::memory_order_relaxed)); }
    // Tells the host (any thread) what the KEY is, when it was set here: its SIDECHAIN page then shows the same.
    void publishKey()
    {
        if (!hostTakesKey() || !keyTouched.load(std::memory_order_relaxed)) return;
        const int32_t key = (int32_t)std::lround(get(kParamKey));
        if (key == sentKey.load(std::memory_order_relaxed)) return;
        sentKey.store(key, std::memory_order_relaxed);
        scHost->set_key(host, (uint32_t)key);
    }
    void pushToEngine()
    {
        for (int b = 0; b < kq::kBands; ++b) engine.setBand(b, readBand(b));
        engine.setGlobal(get(kParamOut), spectrumOn());
        engine.setKey(get(kParamKeyGain), get(kParamKeyListen) >= 0.5f);
        publishKey();
    }

    void requestRedraw(uint32_t flags)
    {
        if (screenHost && screenHost->redraw) screenHost->redraw(host, flags);
    }
    void paramsChangedByScreen()
    {
        if (hostParams && hostParams->rescan) hostParams->rescan(host, CLAP_PARAM_RESCAN_VALUES);
        requestRedraw(SAMPLE_SCREEN_RUN);
    }

    // Applies host parameter events. Returns true if any value moved.
    bool handleEvents(const clap_input_events_t* in)
    {
        bool moved = false;
        if (!in) return false;
        for (uint32_t i = 0, n = in->size(in); i < n; ++i)
        {
            const clap_event_header_t* h = in->get(in, i);
            if (h->space_id == CLAP_CORE_EVENT_SPACE_ID && h->type == CLAP_EVENT_PARAM_VALUE)
            {
                const auto* ev = reinterpret_cast<const clap_event_param_value_t*>(h);
                moved |= set(ev->param_id, ev->value);
            }
        }
        return moved;
    }

    // ---- analyser thread ---------------------------------------------------------------------------------------
    void analyserLoop()
    {
        using clock = std::chrono::steady_clock;
        float fs = 0.0f;
        uint32_t last = engine.tap().written();
        auto lastFrame = clock::now(), lastRedraw = lastFrame;
        uint32_t lastLive = 0;
        std::vector<float> mid(kq::kFftSize), side(kq::kFftSize);
        while (!stopThread.load(std::memory_order_relaxed))
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(9));
            const float newFs = rate.load(std::memory_order_relaxed);
            if (newFs != fs)
            {
                fs = newFs;
                analyzer.prepare(fs);
                last = engine.tap().written();
            }
            const int speed = (int)std::lround(get(kParamSpeed));
            const float fall = kSpeedFall[std::min(std::max(speed, 0), 2)];
            const auto now = clock::now();
            const uint32_t written = engine.tap().written();
            const uint32_t fresh = written - last;
            bool publish = false;
            if (spectrumOn() && fresh >= (uint32_t)(fs * 0.016f))
            {
                // A new frame about every 16-20 ms of audio: smooth motion, and the fall is paced by the audio.
                engine.tap().copyLatest(written, mid.data(), side.data());
                analyzer.analyse(mid.data(), side.data(), (float)fresh / fs, fall);
                last = written;
                lastFrame = now;
                publish = true;
            }
            else
            {
                const float since = std::chrono::duration<float>(now - lastFrame).count();
                if (since >= 0.03f && !analyzer.atFloor())
                {
                    // No new audio (silence, stopped, spectrum off): the picture falls on the wall clock.
                    analyzer.decay(since, spectrumOn() ? fall : 90.0f);
                    lastFrame = now;
                    publish = true;
                }
            }
            if (publish)
            {
                {
                    std::lock_guard<std::mutex> lk(specMx);
                    std::memcpy(specAll, analyzer.dbAll(), sizeof(specAll));
                }
                specSeq.fetch_add(1, std::memory_order_release);
                if (std::chrono::duration<float>(now - lastRedraw).count() >= 0.028f)
                {
                    lastRedraw = now;
                    lastLive = liveSignature();
                    requestRedraw(0);
                }
            }
            else
            {
                // The dynamics moved (with the spectrum off, or in silence): the screen must show it
                const uint32_t live = liveSignature();
                if (live != lastLive && std::chrono::duration<float>(now - lastRedraw).count() >= 0.028f)
                {
                    lastLive = live;
                    lastRedraw = now;
                    requestRedraw(0);
                }
            }
        }
    }
};

Kontroleq& self_of(const clap_plugin_t* p) { return *static_cast<Kontroleq*>(p->plugin_data); }
Kontroleq& self_of(const void* p) { return self_of(static_cast<const clap_plugin_t*>(p)); }

// ---------------------------------------------------------------------------------------------------------------
// Text of the values
// ---------------------------------------------------------------------------------------------------------------
void freqText(float hz, char* out, size_t n)
{
    if (hz < 100.0f) std::snprintf(out, n, "%.1f Hz", (double)hz);
    else if (hz < 1000.0f) std::snprintf(out, n, "%.0f Hz", (double)hz);
    else if (hz < 10000.0f) std::snprintf(out, n, "%.2f kHz", (double)hz * 0.001);
    else std::snprintf(out, n, "%.1f kHz", (double)hz * 0.001);
}
void dbText(float db, char* out, size_t n)
{
    if (std::fabs(db) < 0.05f) std::snprintf(out, n, "0.0 dB");
    else std::snprintf(out, n, "%+.1f dB", (double)db);
}
void valueText(clap_id id, double v, char* out, size_t n)
{
    if (id == kParamOut) { dbText((float)v, out, n); return; }
    if (id == kParamSpectrum) { std::snprintf(out, n, "%s", v >= 0.5 ? "ON" : "OFF"); return; }
    if (id == kParamKey)
    {
        const long k = std::lround(v);
        if (k <= 0) std::snprintf(out, n, "Off");
        else if (k <= 16) std::snprintf(out, n, "Track %ld", k);
        else std::snprintf(out, n, "Bus %c", 'A' + (int)(k - 17));
        return;
    }
    if (id == kParamKeyGain) { dbText((float)v, out, n); return; }
    if (id == kParamKeyListen) { std::snprintf(out, n, "%s", v >= 0.5 ? "ON" : "OFF"); return; }
    if (id == kParamSpeed) { std::snprintf(out, n, "%s", kSpeedName[std::min(std::max((int)std::lround(v), 0), 2)]); return; }
    if (id >= kDynBase && id < kParamKey)
    {
        switch ((id - kDynBase) % kDCount)
        {
            case kDOn: std::snprintf(out, n, "%s", v >= 0.5 ? "ON" : "OFF"); break;
            case kDKey: std::snprintf(out, n, "%s", v >= 0.5 ? "Sidechain" : "Self"); break;
            case kDBand: std::snprintf(out, n, "%s", std::lround(v) == 1 ? "Band" : (std::lround(v) >= 2 ? "Wide" : "Auto")); break;
            case kDGain: dbText((float)v, out, n); break;
            case kDThr: std::snprintf(out, n, "%.0f dB", v); break;
            default:
            {
                const float ms = relMsFromNorm((float)v);
                if (ms < 1000.0f) std::snprintf(out, n, "%.0f ms", (double)ms);
                else std::snprintf(out, n, "1.0 s");
                break;
            }
        }
        return;
    }
    switch (id % kPCount)
    {
        case kPOn: std::snprintf(out, n, "%s", v >= 0.5 ? "ON" : "OFF"); break;
        case kPType: std::snprintf(out, n, "%s", kTypeScreen[std::min(std::max((int)std::lround(v), 0), kq::kNumTypes - 1)]); break;
        case kPMode: std::snprintf(out, n, "%s", kModeScreen[std::min(std::max((int)std::lround(v), 0), kq::kNumModes - 1)]); break;
        case kPFreq: freqText(kq::freqFromNorm((float)v), out, n); break;
        case kPGain: dbText((float)v, out, n); break;
        default: std::snprintf(out, n, "%.2f", (double)kq::qFromNorm((float)v)); break;
    }
}
float normOf(clap_id id, float v)
{
    const ParamSpec s = paramSpec(id);
    return (float)((v - s.lo) / (s.hi - s.lo));
}

// What K1-K3 turn on a page, for a band.
bool bandHasGain(const Kontroleq& s, int band) { return kq::typeUsesGain((int)std::lround(s.get(bandParamId(band, kPType)))); }
clap_id controlId(int page, int k, int band, const Kontroleq& s)
{
    switch (page)
    {
        case kPageEq:
            if (k == 1 && !bandHasGain(s, band)) return SAMPLE_SCREEN_NO_CONTROL;
            return bandParamId(band, k == 0 ? kPFreq : (k == 1 ? kPGain : kPQ));
        case kPageFilter: return bandParamId(band, k == 0 ? kPOn : (k == 1 ? kPType : kPMode));
        case kPageDyn1:
            if (!bandHasGain(s, band)) return SAMPLE_SCREEN_NO_CONTROL;   // only a bell or a shelf can be dynamic
            return dynParamId(band, k == 0 ? kDOn : (k == 1 ? kDKey : kDBand));
        case kPageDyn2:
            if (!bandHasGain(s, band)) return SAMPLE_SCREEN_NO_CONTROL;
            return dynParamId(band, k == 0 ? kDGain : (k == 1 ? kDThr : kDRel));
        case kPageKey:
            if (k == 0) return s.hostTakesKey() ? kParamKey : SAMPLE_SCREEN_NO_CONTROL;   // a knob that would do nothing
            return k == 1 ? kParamKeyGain : kParamKeyListen;
        default: return k == 0 ? kParamOut : (k == 1 ? kParamSpectrum : kParamSpeed);
    }
}
int effectivePage(const Kontroleq& s) { return s.shiftHeld.load(std::memory_order_relaxed) ? 1 : s.page.load(std::memory_order_relaxed); }

// ---------------------------------------------------------------------------------------------------------------
// Drawing
// ---------------------------------------------------------------------------------------------------------------
constexpr float kShowLoDb = -90.0f, kShowHiDb = 0.0f;   // the analyser's window on screen

const uint32_t kAppTop = rgb(10, 14, 24), kAppBot = rgb(13, 20, 33);
const uint32_t kWellTop = rgb(7, 17, 36), kWellBot = rgb(9, 40, 58);
const uint32_t kTextBright = rgb(240, 245, 252), kTextDim = rgb(122, 144, 172), kInk = rgb(8, 12, 22);
const uint32_t kMidColour = rgb(255, 255, 255), kSideColour = rgb(140, 242, 176);
const uint32_t kAccent = rgb(255, 205, 64), kOutColour = rgb(96, 208, 232), kKeyColour = rgb(176, 120, 255);

// Spectrum colours along the frequency axis, one per zone, blending over about a third of an octave at each border:
//   Sub 20-60 Hz red | Bass 60-250 dark orange | Low mid 250-2k dark yellow | High mid 2k-6k pink |
//   High 6k-12k light sky blue | Air 12k+ white
uint32_t spectrumColour(float hz)
{
    struct Stop { float hz; uint32_t c; };
    static const Stop stops[] = {
        { 20.0f, rgb(255, 44, 44) },      { 48.0f, rgb(255, 44, 44) },       // Sub: red
        { 75.0f, rgb(255, 112, 10) },     { 200.0f, rgb(255, 112, 10) },     // Bass: dark orange
        { 320.0f, rgb(226, 178, 12) },    { 1600.0f, rgb(226, 178, 12) },    // Low mid: dark yellow
        { 2500.0f, rgb(255, 108, 182) },  { 5000.0f, rgb(255, 108, 182) },   // High mid: pink
        { 7500.0f, rgb(138, 212, 255) },  { 10000.0f, rgb(138, 212, 255) },  // High: light sky blue
        { 14500.0f, rgb(255, 255, 255) }, { 20000.0f, rgb(255, 255, 255) }   // Air: white
    };
    constexpr int n = (int)(sizeof(stops) / sizeof(stops[0]));
    if (hz <= stops[0].hz) return stops[0].c;
    for (int i = 1; i < n; ++i)
        if (hz <= stops[i].hz)
        {
            const float t = std::log(hz / stops[i - 1].hz) / std::log(stops[i].hz / stops[i - 1].hz);
            return gfx::mixf(stops[i - 1].c, stops[i].c, t);
        }
    return stops[n - 1].c;
}

Layout makeLayout(int w, int h, bool strip)
{
    Layout l;
    l.w = w; l.h = h; l.strip = strip;
    l.plotX = 24;
    l.plotW = w - l.plotX - 6;
    if (!strip)
    {
        l.hdrH = 26;
        l.cellH = 54;
        l.cellsY = h - l.cellH - 3;
        l.chips = h >= 196;
        const int chipsH = l.chips ? 18 : 0;
        l.chipsY = l.cellsY - 3 - chipsH;
        l.axis = true;
        l.plotY = l.hdrH;
        const int bottom = (l.chips ? l.chipsY : l.cellsY) - 3 - 12;
        l.plotH = bottom - l.plotY;
    }
    else
    {
        l.cellH = 46;
        l.cellsY = h - l.cellH - 2;
        l.axis = h >= 112;
        l.plotY = 3;
        l.plotH = l.cellsY - 3 - (l.axis ? 12 : 0) - l.plotY;
    }
    l.axisY = l.plotBottom() + 10;
    l.cellW = (w - 2 * l.margin - 2 * l.gap) / 3;
    return l;
}

int dbToY(const Layout& l, float db)
{
    const float n = (l.dbHi - db) / (l.dbHi - l.dbLo);
    return l.plotY + (int)std::lround(std::min(std::max(n, 0.0f), 1.0f) * (float)(l.graphH() - 1));
}
float dbToYf(const Layout& l, float db)
{
    const float n = (l.dbHi - db) / (l.dbHi - l.dbLo);
    return (float)l.plotY + std::min(std::max(n, 0.0f), 1.0f) * (float)(l.graphH() - 1);
}
// A gain the dynamics have moved: kept where the engine keeps it.
float liveGain(float gain, float offset) { return std::min(std::max(gain + offset, kq::kGainMin), kq::kGainEffMax); }
int freqToX(const Layout& l, float hz) { return l.plotX + (int)std::lround(kq::normFromFreq(hz) * (float)(l.plotW - 1)); }
float freqToXf(const Layout& l, float hz) { return (float)l.plotX + kq::normFromFreq(hz) * (float)(l.plotW - 1) + 0.5f; }

void drawTitle(gfx::Canvas& g, int width)
{
    g.text(kqfont::F_TITLE, 9, 19, "ZTM", kAccent);   // yellow
    if (width >= 270) g.text(kqfont::F_TITLE, 9 + gfx::Canvas::textWidth(kqfont::F_TITLE, "ZTM "), 19, "KontrolEQ8", rgb(255, 255, 255));
}

// The part of the screen that never changes between two draws of the same size.
void buildBackground(Ui& u)
{
    const Layout& l = u.lay;
    u.bg.assign((size_t)l.w * (size_t)l.h, 0);
    gfx::Canvas g(u.bg.data(), l.w, l.h, l.w);
    g.vgradient(0, 0, l.w, l.h, kAppTop, kAppBot);

    // The well
    g.vgradient(l.plotX, l.plotY, l.plotW, l.plotH, kWellTop, kWellBot);
    g.clip(l.plotX, l.plotY, l.plotW, l.plotH);
    const int gridStep = l.dbHi - l.dbLo > 60.0f ? 12 : 6;
    for (int dB = (int)std::ceil(l.dbLo / (float)gridStep) * gridStep; (float)dB <= l.dbHi; dB += gridStep)
        g.fillBlend(l.plotX, dbToY(l, (float)dB), l.plotW, 1, rgb(150, 190, 230), dB == 0 ? 78 : 24);
    for (int decade = 0; decade < 3; ++decade)
        for (int m = 1; m <= 9; ++m)
        {
            const float hz = (float)m * 10.0f * std::pow(10.0f, (float)decade);
            if (hz < kq::kFMin || hz > kq::kFMax) continue;
            g.fillBlend(freqToX(l, hz), l.plotY, 1, l.plotH, rgb(150, 190, 230), m == 1 ? 46 : 16);
        }
    g.clipReset();
    g.roundRect((float)l.plotX - 0.5f, (float)l.plotY - 0.5f, (float)l.plotW + 1.0f, (float)l.plotH + 1.0f, 2.0f, rgb(70, 104, 140), 150, 1.0f);

    // Axis labels
    if (l.axis)
    {
        for (int dB = (int)std::ceil(l.dbLo / 12.0f) * 12; (float)dB <= l.dbHi; dB += 12)
        {
            char t[8];
            std::snprintf(t, sizeof t, dB > 0 ? "+%d" : "%d", dB);
            const int y = std::min(std::max(dbToY(l, (float)dB) + 4, l.plotY + 7), l.plotBottom() - 2);
            g.text(kqfont::F_AXIS, l.plotX - 4 - gfx::Canvas::textWidth(kqfont::F_AXIS, t), y, t, kTextDim);
        }
        const struct { float hz; const char* t; } fl[] = { { 50, "50" }, { 100, "100" }, { 200, "200" }, { 500, "500" }, { 1000, "1k" },
                                                           { 2000, "2k" }, { 5000, "5k" }, { 10000, "10k" } };
        for (const auto& f : fl) g.textCentered(kqfont::F_AXIS, freqToX(l, f.hz), l.axisY, f.t, kTextDim);
    }
    if (!l.strip) drawTitle(g, l.w);
}

void layoutFor(Ui& u, int w, int h, uint32_t area)
{
    u.lay = makeLayout(w, h, area == SAMPLE_SCREEN_STRIP);
    u.lay.dbLo = u.winLo;
    u.lay.dbHi = u.winHi;
    u.area = area;
    buildBackground(u);
    u.haveVals = false;
    u.haveCurve = false;
    u.colXWidth = 0;
}

struct LiveView   // what the dynamics are doing right now (read from the engine once per draw)
{
    float offset[kq::kBands], amount[kq::kBands], level[kq::kBands];
    bool active[kq::kBands];
    bool keyIdle = false;   // the host's sidechain input has nothing on it: no key set in Melodee
    float scLevel = -120.0f; // the level on that input, after the key gain (dBFS)
    bool usesKey = false;   // some running point has the sidechain for its key
};
struct CellInfo { const char* label; const char* tag; char value[24]; float norm; float live; bool enabled; uint32_t colour; };

CellInfo cellInfo(const Kontroleq& s, const float* vals, const LiveView& lv, int page, int k, int band)
{
    CellInfo c {};
    c.live = -1.0f;
    static const char* const labels[kPages][3] = { { "FREQ", "GAIN", "Q WIDTH" }, { "ACTIVE", "TYPE", "M/S" },
                                                    { "DYNAMIC", "SC SOURCE", "KEY BAND" }, { "DYN GAIN", "THRESHOLD", "RELEASE" },
                                                    { "KEY", "KEY GAIN", "LISTEN" }, { "OUTPUT", "SPECTRUM", "SPEED" } };
    static const char* const tags[3] = { "K1", "K2", "K3" };
    c.label = labels[page][k];
    c.tag = tags[k];
    const clap_id id = controlId(page, k, band, s);
    c.colour = page == kPageOut ? kOutColour : (page == kPageKey ? kKeyColour : kBandColour[band]);
    if (id == SAMPLE_SCREEN_NO_CONTROL)
    {
        // The KEY the plug-in cannot set: the cell says which key leads to Melodee's own choice of it
        std::snprintf(c.value, sizeof c.value, page == kPageKey && k == 0 ? "WHEEL >" : "--");
        c.norm = 0.0f;
        c.enabled = false;
        return c;
    }
    c.enabled = true;
    valueText(id, vals[id], c.value, sizeof c.value);
    c.norm = std::min(std::max(normOf(id, vals[id]), 0.0f), 1.0f);
    if (page == kPageDyn2 && lv.active[band])
    {
        // A white tick on the bar: where the dynamics are right now
        if (k == 0) c.live = std::min(std::max(normOf(id, lv.offset[band]), 0.0f), 1.0f);
        if (k == 1) c.live = std::min(std::max((lv.level[band] - kThrMin) / (0.0f - kThrMin), 0.0f), 1.0f);
    }
    return c;
}

void drawCell(gfx::Canvas& g, const Layout& l, int x, const CellInfo& c, int face, int16_t pot, bool live)
{
    const int y = l.cellsY, w = l.cellW, h = l.cellH;
    const uint32_t base = gfx::mixf(rgb(14, 22, 36), c.colour, c.enabled ? 0.2f : 0.06f);
    g.roundRect((float)x, (float)y, (float)w, (float)h, 8.0f, base);
    g.roundRect((float)x + 0.5f, (float)y + 0.5f, (float)w - 1.0f, (float)h - 1.0f, 8.0f, c.colour, c.enabled ? 190 : 60, 1.3f);

    // Label pill, with the knob's name at the far end
    const int labelFace = kqfont::F_SMALL;
    const int pillH = l.strip ? 14 : 16;
    const int pillW = gfx::Canvas::textWidth(labelFace, c.label) + 14;
    g.roundRect((float)x + 6, (float)y + 5, (float)pillW, (float)pillH, pillH * 0.5f, c.colour, c.enabled ? 255 : 90);
    g.text(labelFace, x + 13, y + 5 + pillH / 2 + 4, c.label, kInk);
    const int tagW = gfx::Canvas::textWidth(kqfont::F_AXIS, c.tag);
    if (pillW + tagW + 18 <= w)
        g.text(kqfont::F_AXIS, x + w - 6 - tagW, y + 5 + pillH / 2 + 4, c.tag, c.enabled ? gfx::mixf(c.colour, kTextBright, 0.2f) : kTextDim, 170);

    // The value, as large as the cell allows
    const int barH = 4, barY = y + h - (l.strip ? 7 : 9);
    const int top = y + 5 + pillH + 1, bottom = barY - 2;
    const int baseline = (top + bottom) / 2 + gfx::Canvas::capHeight(face) / 2;
    g.textCentered(face, x + w / 2, baseline, c.value, c.enabled ? kTextBright : kTextDim, c.enabled ? 255 : 150);

    // Value bar, with the pot's own position while it has not reached the value (pickup)
    const int bx = x + 8, bw = w - 16;
    g.roundRect((float)bx, (float)barY, (float)bw, (float)barH, 2.0f, rgb(4, 8, 16), 200);
    if (c.enabled && c.norm > 0.0f) g.roundRect((float)bx, (float)barY, std::max((float)barH, (float)bw * c.norm), (float)barH, 2.0f, c.colour);
    if (c.enabled && c.live >= 0.0f)
        g.roundRect((float)bx + (float)bw * c.live - 1.5f, (float)barY - 3.0f, 3.0f, (float)barH + 6.0f, 1.5f, rgb(255, 255, 255));
    if (c.enabled && !live && pot >= 0)
    {
        const float px = (float)bx + (float)bw * (float)pot / 127.0f;
        g.triangleDown(px, (float)barY - 5.0f, 7.0f, 5.0f, kTextBright);
    }
}

// The dB window of the plot: +-18 dB, opened downward to -36 or -60 and upward to +36 when a point can reach there, the
// most the dynamics may take it to included (and the curves of those extremes, where points overlap). It follows the
// settings, never the sound, so the picture does not breathe.
void chooseWindow(const Kontroleq& s, Ui& u, const float* vals)
{
    kq::BandParams low[kq::kBands], high[kq::kBands];
    float minDb = 0.0f, maxDb = 0.0f;
    for (int b = 0; b < kq::kBands; ++b)
    {
        kq::BandParams p = s.readBand(b);
        low[b] = high[b] = p;
        if (!p.on || !kq::typeUsesGain(p.type)) continue;
        float g0 = p.gain, g1 = p.gain;
        if (s.dynActive(b)) g1 = liveGain(p.gain, p.dynGain);
        low[b].gain = std::min(g0, g1);
        high[b].gain = std::max(g0, g1);
        minDb = std::min(minDb, low[b].gain);
        maxDb = std::max(maxDb, high[b].gain);
    }
    float a[kq::kMaxCols], c[kq::kMaxCols];
    u.curve.compute(low, a, c);
    for (int x = 0; x < u.curve.cols(); ++x) minDb = std::min(minDb, std::min(a[x], c[x]));
    u.curve.compute(high, a, c);
    for (int x = 0; x < u.curve.cols(); ++x) maxDb = std::max(maxDb, std::max(a[x], c[x]));
    const float lo = minDb >= -17.0f ? -18.0f : (minDb >= -35.0f ? -36.0f : -60.0f);
    const float hi = maxDb <= 17.0f ? 18.0f : 36.0f;
    std::memcpy(u.winKey, vals, sizeof u.winKey);
    u.haveWin = true;
    if (lo != u.winLo || hi != u.winHi)
    {
        u.winLo = lo; u.winHi = hi;
        u.lay.dbLo = lo; u.lay.dbHi = hi;
        buildBackground(u);
    }
}

// ---- The little keyboard along the bottom of the spectrum --------------------------------------------------------------
// One cell per semitone on the plot's own log axis (about 2.5 pixels each): white notes light, black notes dark and
// shorter, the way a piano looks. The notes the EQ points are set to light up in their colours, and are named just
// above (the name of the selected point carries its offset in cents).
constexpr float kSemitoneUp = 1.0293022f;   // 2^(1/24): from a note to the border with the next one
inline int keyboardHeight(const Layout& l) { return l.strip ? 7 : 9; }

// The pixel columns [x0, x1) of the note's cell, clipped to the plot.
void noteCell(const Layout& l, int midi, int& x0, int& x1)
{
    const float f = kq::midiToFreq((float)midi);
    x0 = std::max(l.plotX, (int)std::floor(freqToXf(l, f / kSemitoneUp) - 0.5f));
    x1 = std::min(l.plotX + l.plotW, std::max(x0 + 1, (int)std::floor(freqToXf(l, f * kSemitoneUp) - 0.5f)));
}

struct LitNote { int band, midi, cents; bool on; };
int litNotes(const Kontroleq& s, LitNote* out)
{
    int n = 0;
    for (int b = 0; b < kq::kBands; ++b)
    {
        const kq::BandParams p = s.readBand(b);
        if (!p.on) continue;
        int cents = 0;
        const int midi = std::min(std::max(kq::noteFromFreq(p.freq, &cents), kq::kMidiLow), kq::kMidiHigh);
        out[n++] = { b, midi, cents, true };
    }
    return n;
}

void drawKeyboard(gfx::Canvas& g, const Layout& l, const LitNote* lit, int count, int sel)
{
    const int kbH = keyboardHeight(l), top = l.plotBottom() - kbH, blackH = kbH * 6 / 10;
    g.clip(l.plotX, l.plotY, l.plotW, l.plotH);
    g.fill(l.plotX, top - 1, l.plotW, 1, rgb(4, 8, 16));                  // an edge under the spectrum
    g.fill(l.plotX, top, l.plotW, kbH, rgb(226, 232, 242));               // the white keys
    for (int m = kq::kMidiLow; m <= kq::kMidiHigh; ++m)
    {
        int x0, x1;
        noteCell(l, m, x0, x1);
        if (kq::noteIsBlack(m))
        {
            g.fill(x0, top, x1 - x0, blackH, rgb(18, 24, 38));            // a black key
            g.fill((x0 + x1 - 1) / 2, top + blackH, 1, kbH - blackH, rgb(120, 132, 156));   // the white keys' border below it
        }
        else if (!kq::noteIsBlack(m + 1) && m < kq::kMidiHigh)
            g.fill(x1 - 1, top, 1, kbH, rgb(120, 132, 156));              // E-F and B-C: no black key between
        if (((m % 12) + 12) % 12 == 0) g.fill(x0, top + kbH - 2, 1, 2, rgb(70, 82, 110));   // a C: the octave's mark
    }
    // The notes in use, the selected point last
    for (int pass = 0; pass < 2; ++pass)
        for (int i = 0; i < count; ++i)
        {
            if ((lit[i].band == sel) != (pass == 1)) continue;
            int x0, x1;
            noteCell(l, lit[i].midi, x0, x1);
            const uint32_t c = kBandColour[lit[i].band];
            const int h = kq::noteIsBlack(lit[i].midi) ? blackH : kbH;
            g.fillBlend(x0 - 1, top - 3, x1 - x0 + 2, 3, c, 90);          // a glow just above the key
            g.fill(x0, top, x1 - x0, h, c);
            if (lit[i].band == sel) g.fill(x0, top, x1 - x0, 1, rgb(255, 255, 255));
        }
    g.clipReset();
}

void drawNoteLabels(gfx::Canvas& g, const Layout& l, const LitNote* lit, int count, int sel)
{
    if (l.plotH < 70) return;
    const int kbH = keyboardHeight(l), keyTop = l.plotBottom() - kbH, face = kqfont::F_AXIS, pillH = 12;
    struct Label { int band, xc, w; char text[40]; };
    Label labels[kq::kBands];
    int n = 0;
    for (int i = 0; i < count; ++i)
    {
        char name[16];
        kq::noteName(lit[i].midi, name, sizeof name);
        Label& lb = labels[n++];
        lb.band = lit[i].band;
        if (lit[i].band == sel && lit[i].cents != 0) std::snprintf(lb.text, sizeof lb.text, "%s %+dc", name, lit[i].cents);
        else std::snprintf(lb.text, sizeof lb.text, "%s", name);
        int x0, x1;
        noteCell(l, lit[i].midi, x0, x1);
        lb.xc = (x0 + x1) / 2;
        lb.w = gfx::Canvas::textWidth(face, lb.text) + 8;
    }
    std::sort(labels, labels + n, [](const Label& a, const Label& b) { return a.xc < b.xc; });
    int rowRight[3] = { -1000, -1000, -1000 };
    g.clip(l.plotX, l.plotY, l.plotW, l.plotH);
    for (int pass = 0; pass < 2; ++pass)   // the selected point's label last, over the others
        for (int i = 0; i < n; ++i)
        {
            const Label& lb = labels[i];
            if ((lb.band == sel) != (pass == 1)) continue;
            int x = std::min(std::max(lb.xc - lb.w / 2, l.plotX + 1), l.plotX + l.plotW - 1 - lb.w);
            int row = 0;
            while (row < 2 && x < rowRight[row] + 2) ++row;
            rowRight[row] = std::max(rowRight[row], x + lb.w);
            const int y = keyTop - 3 - pillH - row * (pillH + 1);
            const uint32_t c = kBandColour[lb.band];
            g.fill(lb.xc, y + pillH, 1, keyTop - 2 - (y + pillH), c);     // from the label down to its key
            g.roundRect((float)x, (float)y, (float)lb.w, (float)pillH, 5.0f, rgb(5, 9, 18), 230);
            g.roundRect((float)x + 0.5f, (float)y + 0.5f, (float)lb.w - 1.0f, (float)pillH - 1.0f, 5.0f, lb.band == sel ? rgb(255, 255, 255) : c, 200, 1.0f);
            g.text(face, x + 4, y + 9, lb.text, lb.band == sel ? rgb(255, 255, 255) : c);
        }
    g.clipReset();
}

bool screenDraw(const void* pluginPtr, const sample_screen_frame_t* f)
{
    Kontroleq& s = self_of(pluginPtr);
    Ui& u = s.ui;
    s.shiftHeld.store(f->shift != 0, std::memory_order_relaxed);

    bool force = f->redraw_all != 0;
    if (u.lay.w != (int)f->width || u.lay.h != (int)f->height || u.area != f->area || u.bg.empty())
    {
        layoutFor(u, (int)f->width, (int)f->height, f->area);
        force = true;
    }
    const Layout& l = u.lay;

    // What there is to show now
    float vals[kTotalParams];
    for (uint32_t i = 0; i < kTotalParams; ++i) vals[i] = s.get(i);
    const int sel = std::min(std::max(s.sel.load(std::memory_order_relaxed), 0), kq::kBands - 1);
    const int page = effectivePage(s);
    const uint32_t seq = s.specSeq.load(std::memory_order_acquire);
    const uint32_t liveSig = s.liveSignature();

    bool changed = force || !u.haveVals || std::memcmp(vals, u.vals, sizeof vals) != 0 || sel != u.sel || page != u.page || seq != u.specSeq ||
                   liveSig != u.liveSig;
    for (int k = 0; k < 3; ++k) changed = changed || f->pots[k] != u.pots[k] || f->pots_live[k] != u.live[k];
    if (!changed) return false;

    if (seq != u.specSeq || force)
    {
        std::lock_guard<std::mutex> lk(s.specMx);
        std::memcpy(u.spec, s.specAll, sizeof u.spec);
    }
    std::memcpy(u.vals, vals, sizeof vals);
    u.haveVals = true;
    u.sel = sel; u.page = page; u.specSeq = seq; u.liveSig = liveSig;

    // What the dynamics do right now
    LiveView lv {};
    bool anyDyn = false;
    for (int b = 0; b < kq::kBands; ++b)
    {
        lv.active[b] = s.dynActive(b);
        lv.offset[b] = lv.active[b] ? s.engine.dynOffsetDb(b) : 0.0f;
        lv.amount[b] = lv.active[b] ? s.engine.dynAmount(b) : 0.0f;
        lv.level[b] = lv.active[b] ? s.engine.dynLevelDb(b) : -120.0f;
        anyDyn = anyDyn || lv.active[b];
    }
    lv.keyIdle = s.sidechainIdle();
    lv.scLevel = s.engine.sidechainLevelDb();
    for (int b = 0; b < kq::kBands; ++b) lv.usesKey = lv.usesKey || (lv.active[b] && vals[dynParamId(b, kDKey)] >= 0.5f);
    for (int k = 0; k < 3; ++k) { u.pots[k] = f->pots[k]; u.live[k] = f->pots_live[k]; }

    // The curve: only when a band parameter moved
    const float fs = s.rate.load(std::memory_order_relaxed);
    if (fs != u.curveFs || l.plotW != u.curveCols)
    {
        u.curve.prepare(fs, l.plotW);
        u.curveFs = fs; u.curveCols = l.plotW; u.haveCurve = false;
    }
    if (!u.haveWin || std::memcmp(vals, u.winKey, sizeof u.winKey) != 0) chooseWindow(s, u, vals);
    if (!u.haveCurve || std::memcmp(vals, u.curveKey, sizeof u.curveKey) != 0)
    {
        kq::BandParams bp[kq::kBands];
        for (int b = 0; b < kq::kBands; ++b) bp[b] = s.readBand(b);
        u.curve.compute(bp, u.curveMid, u.curveSide);
        std::memcpy(u.curveKey, vals, sizeof u.curveKey);
        u.haveCurve = true;
    }
    if (anyDyn)
    {
        kq::BandParams bp[kq::kBands];
        for (int b = 0; b < kq::kBands; ++b) { bp[b] = s.readBand(b); bp[b].gain = liveGain(bp[b].gain, lv.offset[b]); }
        u.curve.compute(bp, u.liveMid, u.liveSide);
        // which dynamic point is the nearest to each column (its colour tints the modulation)
        for (int x = 0; x < l.plotW; ++x)
        {
            const float lf = std::log(kq::colFreq(x, l.plotW));
            float best = 1.0e9f; int bi = -1;
            for (int b = 0; b < kq::kBands; ++b)
                if (lv.active[b])
                {
                    const float d = std::fabs(lf - std::log(kq::freqFromNorm(vals[bandParamId(b, kPFreq)])));
                    if (d < best) { best = d; bi = b; }
                }
            u.colBand[x] = bi;
        }
    }
    else
    {
        std::memcpy(u.liveMid, u.curveMid, sizeof(float) * (size_t)l.plotW);
        std::memcpy(u.liveSide, u.curveSide, sizeof(float) * (size_t)l.plotW);
    }
    if (u.colXWidth != l.plotW)
    {
        for (int x = 0; x < l.plotW; ++x) u.colX[x] = spectrumColour(kq::colFreq(x, l.plotW));
        u.colXWidth = l.plotW;
    }

    // ---- paint ----
    for (int y = 0; y < l.h; ++y) std::memcpy(f->pixels + (size_t)y * f->stride, u.bg.data() + (size_t)y * (size_t)l.w, (size_t)l.w * sizeof(uint32_t));
    gfx::Canvas g(f->pixels, l.w, l.h, (int)f->stride);

    const int pb = l.plotBottom() - keyboardHeight(l);   // the spectrum stands on the keyboard
    const int zeroY = dbToY(l, 0.0f);
    g.clip(l.plotX, l.plotY, l.plotW, l.plotH);

    // The selected point's frequency, as a faint column
    {
        const kq::BandParams p = s.readBand(sel);
        g.fillBlend(freqToX(l, p.freq) - 1, l.plotY, 3, l.plotH, kBandColour[sel], p.on ? 26 : 12);
    }

    // The spectrum (post EQ): a filled area coloured by frequency, brighter on its edge
    {
        const float range = kShowHiDb - kShowLoDb;
        for (int x = 0; x < l.plotW; ++x)
        {
            const float pos = ((float)x + 0.5f) / (float)l.plotW * (float)kq::kSpecCols - 0.5f;
            const int i1 = (int)std::floor(pos);
            const float t = pos - (float)i1;
            auto at = [&](int i) { return u.spec[std::min(std::max(i, 0), kq::kSpecCols - 1)]; };
            const float p0 = at(i1 - 1), p1 = at(i1), p2 = at(i1 + 1), p3 = at(i1 + 2);
            const float db = p1 + 0.5f * t * (p2 - p0 + t * (2.0f * p0 - 5.0f * p1 + 4.0f * p2 - p3 + t * (3.0f * (p1 - p2) + p3 - p0)));
            const float n = std::min(std::max((db - kShowLoDb) / range, 0.0f), 1.0f);
            u.top[x] = (float)pb - n * (float)(l.plotH - keyboardHeight(l) - 2);
        }
        for (int x = 0; x < l.plotW; ++x)
        {
            const float top = u.top[x];
            if (top >= (float)pb - 0.6f) continue;
            const uint32_t c = u.colX[x];
            const int y0 = (int)std::ceil(top);
            const float span = std::max(1.0f, (float)pb - top);
            for (int y = y0; y < pb; ++y)
            {
                const float k = ((float)y - top) / span;   // 0 at the edge, 1 at the floor
                g.blend(l.plotX + x, y, c, (int)(205.0f - 150.0f * k));
            }
            if (y0 > top) g.blend(l.plotX + x, y0 - 1, c, (int)((float)(y0 - top) * 205.0f));
        }
        for (int x = 1; x < l.plotW; ++x)
            g.line((float)(l.plotX + x) - 0.5f, u.top[x - 1], (float)(l.plotX + x) + 0.5f, u.top[x], 1.6f, gfx::mixf(u.colX[x], rgb(255, 255, 255), 0.35f), 235);
    }

    // The EQ curve: Mid (white) over Side (light green); the green shows only where a band treats Side differently.
    // With dynamics, the curve is the live one; the EQ as set stays as a thin ghost line, and the area between them
    // is filled in the colour of the nearest dynamic point: that area is the modulation.
    {
        float diff = 0.0f;
        for (int x = 0; x < l.plotW; ++x) diff = std::max(diff, std::fabs(u.liveMid[x] - u.liveSide[x]));
        if (anyDyn)
            for (int x = 0; x < l.plotW; ++x)
            {
                if (u.colBand[x] < 0) continue;
                const int ys = dbToY(l, u.curveMid[x]), yl = dbToY(l, u.liveMid[x]);
                if (ys == yl) continue;
                const uint32_t c = kBandColour[u.colBand[x]];
                for (int yy = std::min(ys, yl); yy <= std::max(ys, yl); ++yy) g.blend(l.plotX + x, yy, c, 120);
            }
        for (int x = 0; x < l.plotW; ++x)
        {
            const int y = dbToY(l, u.liveMid[x]);
            const int y0 = std::min(y, zeroY), y1 = std::max(y, zeroY);
            for (int yy = y0; yy <= y1; ++yy) g.blend(l.plotX + x, yy, kMidColour, 30);
        }
        if (anyDyn)
            for (int x = 1; x < l.plotW; ++x)
                g.line((float)(l.plotX + x) - 0.5f, dbToYf(l, u.curveMid[x - 1]), (float)(l.plotX + x) + 0.5f, dbToYf(l, u.curveMid[x]), 1.2f, rgb(255, 255, 255), 110);
        auto trace = [&](const float* db, uint32_t col) {
            for (int x = 1; x < l.plotW; ++x)
                g.line((float)(l.plotX + x) - 0.5f, dbToYf(l, db[x - 1]), (float)(l.plotX + x) + 0.5f, dbToYf(l, db[x]), 5.0f, col, 34);
            for (int x = 1; x < l.plotW; ++x)
                g.line((float)(l.plotX + x) - 0.5f, dbToYf(l, db[x - 1]), (float)(l.plotX + x) + 0.5f, dbToYf(l, db[x]), 2.2f, col, 255);
        };
        if (diff > 0.05f) trace(u.liveSide, kSideColour);
        trace(u.liveMid, kMidColour);
    }

    // Modulation bars: from each dynamic point's set gain to where the dynamics have taken it, with a live handle
    {
        g.clipReset();
        g.clip(l.plotX - 8, l.plotY - 8, l.plotW + 16, l.plotH + 16);
        for (int b = 0; b < kq::kBands; ++b)
        {
            if (!lv.active[b]) continue;
            const kq::BandParams p = s.readBand(b);
            const float px = freqToXf(l, p.freq);
            const float y0 = dbToYf(l, p.gain), y1 = dbToYf(l, liveGain(p.gain, lv.offset[b]));
            g.line(px, y0, px, y1, 4.0f, kBandColour[b], 235);
            g.disc(px, y1, 5.0f, rgb(255, 255, 255));
            g.disc(px, y1, 3.0f, kBandColour[b]);
        }
        g.clip(l.plotX, l.plotY, l.plotW, l.plotH);
    }

    // The keyboard, with the notes of the points lit
    LitNote lit[kq::kBands];
    const int litCount = litNotes(s, lit);
    drawKeyboard(g, l, lit, litCount, sel);

    // The eight points
    {
        g.clipReset();
        g.clip(l.plotX - 8, l.plotY - 8, l.plotW + 16, l.plotH + 16);
        for (int pass = 0; pass < 2; ++pass)
            for (int b = 0; b < kq::kBands; ++b)
            {
                if ((b == sel) != (pass == 1)) continue;
                const kq::BandParams p = s.readBand(b);
                const float px = freqToXf(l, p.freq);
                const float py = dbToYf(l, kq::typeUsesGain(p.type) ? p.gain : 0.0f);
                const float r = l.strip ? 7.0f : 8.5f;
                const uint32_t c = kBandColour[b];
                char num[16];
                std::snprintf(num, sizeof num, "%d", b + 1);
                if (b == sel)
                {
                    g.disc(px, py, r + 6.0f, c, 40);
                    g.ring(px, py, r + 3.0f, 2.0f, rgb(255, 255, 255), 255);
                }
                if (p.on)
                {
                    g.disc(px, py, r + 1.5f, kInk, 150);
                    g.disc(px, py, r, c);
                    g.textCentered(kqfont::F_SMALL, (int)std::lround(px), (int)std::lround(py) + 4, num, kInk);
                }
                else
                {
                    g.disc(px, py, r, rgb(12, 20, 34), 235);
                    g.ring(px, py, r - 0.75f, 1.5f, c, 170);
                    g.textCentered(kqfont::F_SMALL, (int)std::lround(px), (int)std::lround(py) + 4, num, c, 190);
                }
                if (p.mode != kq::kFull)
                    g.text(kqfont::F_AXIS, (int)std::lround(px + r - 1.0f), (int)std::lround(py + r + 7.0f), p.mode == kq::kMid ? "M" : "S", p.mode == kq::kMid ? kMidColour : kSideColour);
            }
        g.clipReset();
    }

    drawNoteLabels(g, l, lit, litCount, sel);

    // The selected point's dynamics: where its key comes from, how loud the key is against the threshold, and the
    // gain the dynamics add right now
    {
        const bool dynPage = page == kPageDyn1 || page == kPageDyn2;
        const bool dynOnSel = vals[dynParamId(sel, kDOn)] >= 0.5f;
        const bool keyPage = page == kPageKey;
        if (dynPage || dynOnSel || keyPage)
        {
            char t[48];
            uint32_t tc = kTextBright;
            bool meter = false;
            if (keyPage)
            {
                if (!s.hostTakesKey())
                {
                    // In the strip the user is one notch of the wheel from Melodee's KEY; on the full page, B3 first
                    std::snprintf(t, sizeof t, "%s", l.strip ? "WHEEL 1 NOTCH RIGHT: KEY ON K1" : "CHOOSE KEY: B3, THEN WHEEL 1 NOTCH");
                    tc = rgb(255, 150, 60);
                }
                else if (lv.keyIdle) { std::snprintf(t, sizeof t, "KEY SENT, NOTHING ARRIVES YET"); tc = rgb(255, 150, 60); }
                else std::snprintf(t, sizeof t, "THE KEY ARRIVES");
            }
            else if (!bandHasGain(s, sel)) { std::snprintf(t, sizeof t, "DYNAMICS: BELL / SHELF ONLY"); tc = kTextDim; }
            else if (!dynOnSel) { std::snprintf(t, sizeof t, "DYNAMIC OFF"); tc = kTextDim; }
            else if (vals[bandParamId(sel, kPOn)] < 0.5f) { std::snprintf(t, sizeof t, "POINT OFF"); tc = kTextDim; }
            else
            {
                const int source = (int)std::lround(vals[dynParamId(sel, kDKey)]);
                if (vals[dynParamId(sel, kDGain)] == 0.0f) { std::snprintf(t, sizeof t, "DYN GAIN IS 0: SET IT (PAGE 4)"); tc = rgb(255, 150, 60); }
                else if (source == 0) std::snprintf(t, sizeof t, "KEY SELF");
                else if (lv.keyIdle) { std::snprintf(t, sizeof t, s.hostTakesKey() ? "NO KEY: SIDECHAIN PAGE" : (l.strip ? "NO KEY: TURN WHEEL" : "NO KEY: B3 + WHEEL")); tc = rgb(255, 150, 60); }
                else std::snprintf(t, sizeof t, "KEY SIDECHAIN");
                meter = true;
            }
            const int face = kqfont::F_SMALL, tw = gfx::Canvas::textWidth(face, t);
            char ot[16];
            dbText(lv.offset[sel], ot, sizeof ot);
            const int meterW = 56, otw = meter ? gfx::Canvas::textWidth(face, ot) : 0;
            const int w = tw + 14 + (meter ? meterW + 14 + otw : 0), x = l.plotX + 5, y = l.plotY + 4;
            g.clip(l.plotX, l.plotY, l.plotW, l.plotH);
            g.roundRect((float)x, (float)y, (float)w, 17.0f, 8.5f, rgb(5, 10, 20), 220);
            g.roundRect((float)x + 0.5f, (float)y + 0.5f, (float)w - 1.0f, 16.0f, 8.0f, kBandColour[sel], 150, 1.2f);
            g.text(face, x + 7, y + 13, t, tc);
            if (meter)
            {
                const int bx = x + tw + 14, by = y + 6;
                const float thr = vals[dynParamId(sel, kDThr)];
                g.roundRect((float)bx, (float)by, (float)meterW, 5.0f, 2.5f, rgb(30, 42, 60));
                const float fillN = std::min(std::max((lv.level[sel] - kThrMin) / (0.0f - kThrMin), 0.0f), 1.0f);
                if (fillN > 0.0f) g.roundRect((float)bx, (float)by, std::max(5.0f, fillN * (float)meterW), 5.0f, 2.5f, kBandColour[sel]);
                const float thrN = std::min(std::max((thr - kThrMin) / (0.0f - kThrMin), 0.0f), 1.0f);
                g.fill(bx + (int)(thrN * (float)(meterW - 1)), by - 2, 2, 9, rgb(255, 255, 255));
                g.text(face, bx + meterW + 7, y + 13, ot, lv.amount[sel] > 0.02f ? kBandColour[sel] : kTextDim);
            }
            g.clipReset();
        }
    }

    // The sidechain input's own level, whenever a point listens to it (or on the SIDECHAIN page): it shows that the key
    // arrives, and how loud it is before any point filters it
    if (lv.usesKey || page == kPageKey)
    {
        const int face = kqfont::F_SMALL, meterW = 60;
        char num[16];
        if (lv.keyIdle || lv.scLevel < -90.0f) std::snprintf(num, sizeof num, "--");
        else std::snprintf(num, sizeof num, "%.0f dB", (double)lv.scLevel);
        const int w = gfx::Canvas::textWidth(face, "KEY IN") + 14 + meterW + 8 + gfx::Canvas::textWidth(face, "-99 dB"), x = l.plotX + 5, y = l.plotY + (page == kPageKey ? 24 : 24);
        g.clip(l.plotX, l.plotY, l.plotW, l.plotH);
        g.roundRect((float)x, (float)y, (float)w, 17.0f, 8.5f, rgb(5, 10, 20), 220);
        g.roundRect((float)x + 0.5f, (float)y + 0.5f, (float)w - 1.0f, 16.0f, 8.0f, kKeyColour, 150, 1.2f);
        g.text(face, x + 7, y + 13, "KEY IN", kKeyColour);
        const int bx = x + 7 + gfx::Canvas::textWidth(face, "KEY IN") + 7;
        g.roundRect((float)bx, (float)y + 6.0f, (float)meterW, 5.0f, 2.5f, rgb(30, 42, 60));
        const float fill = std::min(std::max((lv.scLevel + 60.0f) / 60.0f, 0.0f), 1.0f);
        if (!lv.keyIdle && fill > 0.0f) g.roundRect((float)bx, (float)y + 6.0f, std::max(5.0f, fill * (float)meterW), 5.0f, 2.5f, kKeyColour);
        g.text(face, bx + meterW + 8, y + 13, num, lv.keyIdle ? kTextDim : kTextBright);
        g.clipReset();
    }

    // Header: the pages, the current one named, the others as dots
    if (!l.strip)
    {
        static const char* const names[kPages] = { "EQ", "FILTER", "DYNAMIC 1", "DYNAMIC 2", "SIDECHAIN", "OUT" };
        int x = l.w - 8;
        for (int i = kPages - 1; i >= 0; --i)
        {
            const uint32_t c = i == kPageOut ? kOutColour : (i == kPageKey ? kKeyColour : kBandColour[sel]);
            if (i == page)
            {
                const int tw = gfx::Canvas::textWidth(kqfont::F_SMALL, names[i]) + 16;
                x -= tw;
                g.roundRect((float)x, 5.0f, (float)tw, 17.0f, 8.5f, c);
                g.text(kqfont::F_SMALL, x + 8, 17, names[i], kInk);
                x -= 5;
            }
            else
            {
                x -= 8;
                g.disc((float)x + 4.0f, 13.5f, 3.5f, i == kPageOut ? kOutColour : (i == kPageKey ? kKeyColour : gfx::mixf(kTextDim, c, 0.35f)), 200);
                x -= 5;
            }
        }
    }

    // The eight point chips
    if (l.chips)
    {
        const int total = l.w - 2 * l.margin;
        const int gapc = 4, cw = (total - 7 * gapc) / 8;
        for (int b = 0; b < kq::kBands; ++b)
        {
            const kq::BandParams p = s.readBand(b);
            const int cx = l.margin + b * (cw + gapc);
            const uint32_t c = kBandColour[b];
            char num[16];
            std::snprintf(num, sizeof num, "%d", b + 1);
            if (p.on) g.roundRect((float)cx, (float)l.chipsY, (float)cw, 18.0f, 6.0f, c);
            else
            {
                g.roundRect((float)cx, (float)l.chipsY, (float)cw, 18.0f, 6.0f, rgb(14, 22, 36));
                g.roundRect((float)cx + 0.5f, (float)l.chipsY + 0.5f, (float)cw - 1.0f, 17.0f, 6.0f, c, 150, 1.2f);
            }
            const int nx = cx + (p.mode == kq::kFull ? cw / 2 : cw / 2 - 5);
            g.textCentered(kqfont::F_MEDIUM, nx, l.chipsY + 14, num, p.on ? kInk : c);
            if (p.mode != kq::kFull) g.text(kqfont::F_AXIS, cx + cw - 11, l.chipsY + 13, p.mode == kq::kMid ? "M" : "S", p.on ? kInk : c);
            if (lv.active[b])
            {
                // dynamic point: a dot, and a small meter of how much the dynamics are acting
                const uint32_t ink = p.on ? kInk : c;
                g.disc((float)cx + 6.0f, (float)l.chipsY + 5.0f, 1.8f, ink);
                g.roundRect((float)cx + 5.0f, (float)l.chipsY + 15.0f, (float)cw - 10.0f, 2.0f, 1.0f, ink, 70);
                if (lv.amount[b] > 0.02f) g.roundRect((float)cx + 5.0f, (float)l.chipsY + 15.0f, std::max(2.0f, (float)(cw - 10) * lv.amount[b]), 2.0f, 1.0f, ink);
            }
            if (b == sel) g.roundRect((float)cx - 1.5f, (float)l.chipsY - 1.5f, (float)cw + 3.0f, 21.0f, 7.5f, rgb(255, 255, 255), 255, 1.8f);
        }
    }

    // The three coloured cells: K1 K2 K3, the values all in the same (largest possible) size
    CellInfo cells[3];
    int face = l.strip ? kqfont::F_LARGE : kqfont::F_HUGE;
    for (int k = 0; k < 3; ++k)
    {
        cells[k] = cellInfo(s, vals, lv, page, k, sel);
        face = std::min(face, gfx::Canvas::fitFace(cells[k].value, l.cellW - 12, face, kqfont::F_SMALL));
    }
    for (int k = 0; k < 3; ++k)
    {
        drawCell(g, l, l.margin + k * (l.cellW + l.gap), cells[k], face, f->pots[k], f->pots_live[k] != 0);
    }
    return true;
}

bool screenInput(const void* pluginPtr, const sample_screen_input_t* in)
{
    Kontroleq& s = self_of(pluginPtr);
    s.shiftHeld.store(in->shift != 0, std::memory_order_relaxed);
    auto wrap = [](int v, int n) { v %= n; return v < 0 ? v + n : v; };
    switch (in->kind)
    {
        case SAMPLE_SCREEN_STEP:    // + / - pick the point
            s.sel.store(wrap(s.sel.load() + in->value, kq::kBands), std::memory_order_relaxed);
            s.requestRedraw(0);
            return true;
        case SAMPLE_SCREEN_WHEEL:   // the notched encoder walks through the pages
            s.page.store(wrap(s.page.load() + in->value, kPages), std::memory_order_relaxed);
            s.requestRedraw(0);
            return true;
        case SAMPLE_SCREEN_PUSH:    // pushing it goes to the next page
            s.page.store(wrap(s.page.load() + 1, kPages), std::memory_order_relaxed);
            s.requestRedraw(0);
            return true;
        default: return false;
    }
}

void screenControls(const void* pluginPtr, uint32_t ids[3])
{
    const Kontroleq& s = self_of(pluginPtr);
    const int page = effectivePage(s), band = std::min(std::max(s.sel.load(std::memory_order_relaxed), 0), kq::kBands - 1);
    for (int k = 0; k < 3; ++k) ids[k] = controlId(page, k, band, s);
}

const sample_screen_t kScreen = { screenDraw, screenInput, screenControls };

// ---------------------------------------------------------------------------------------------------------------
// CLAP: parameters
// ---------------------------------------------------------------------------------------------------------------
uint32_t paramsCount(const clap_plugin_t*) { return kTotalParams; }

bool paramsGetInfo(const clap_plugin_t*, uint32_t idx, clap_param_info_t* info)
{
    if (idx >= kTotalParams) return false;
    std::memset(info, 0, sizeof(*info));
    const ParamSpec sp = paramSpec(idx);
    info->id = idx;
    info->flags = CLAP_PARAM_IS_AUTOMATABLE | (sp.stepped ? CLAP_PARAM_IS_STEPPED : 0);
    info->min_value = sp.lo; info->max_value = sp.hi; info->default_value = sp.def;
    if (idx >= kParamKey)
    {
        static const char* const kn[3] = { "Sidechain Key", "Key Gain", "Key Listen" };
        std::snprintf(info->name, sizeof info->name, "%s", kn[idx - kParamKey]);
        return true;
    }
    if (idx >= kDynBase)
    {
        static const char* const dn[kDCount] = { "Dynamic", "SC Track", "SC Pad", "Dyn Gain", "Dyn Threshold", "Dyn Release" };
        const int b = (int)((idx - kDynBase) / kDCount);
        std::snprintf(info->name, sizeof info->name, "P%d %s", b + 1, dn[(idx - kDynBase) % kDCount]);
        return true;
    }
    if (idx >= kParamOut)
    {
        std::snprintf(info->name, sizeof info->name, "%s", idx == kParamOut ? "Output" : (idx == kParamSpectrum ? "Spectrum" : "Spectrum Speed"));
        return true;
    }
    static const char* const names[kPCount] = { "Active", "Type", "M/S", "Freq", "Gain", "Q" };
    const int b = (int)(idx / kPCount);
    std::snprintf(info->name, sizeof info->name, "P%d %s", b + 1, names[idx % kPCount]);
    return true;
}
bool paramsGetValue(const clap_plugin_t* p, clap_id id, double* out)
{
    if (id >= kTotalParams || !out) return false;
    *out = (double)self_of(p).get(id);
    return true;
}
bool paramsValueToText(const clap_plugin_t*, clap_id id, double v, char* buf, uint32_t cap)
{
    if (id >= kTotalParams) return false;
    valueText(id, v, buf, cap);
    return true;
}
bool paramsTextToValue(const clap_plugin_t*, clap_id id, const char* text, double* out)
{
    if (!text || !out || id >= kTotalParams) return false;
    if (id >= kDynBase && (id - kDynBase) % kDCount == kDKey && std::isalpha((unsigned char)text[0])) { *out = (std::tolower((unsigned char)text[1]) == 'e') ? 0.0 : 1.0; return true; }   // "Self" / "Sidechain"
    if (id >= kDynBase && (id - kDynBase) % kDCount == kDBand && std::isalpha((unsigned char)text[0])) { *out = std::tolower((unsigned char)text[0]) == 'w' ? 0.0 : 1.0; return true; }  // "Wide" / "Band"
    char* end = nullptr;
    double v = std::strtod(text, &end);
    if (end == text) return false;
    if (id < kParamOut && id % kPCount == kPFreq)   // typed in Hz (or kHz)
    {
        if (std::strchr(text, 'k') || std::strchr(text, 'K')) v *= 1000.0;
        v = (double)kq::normFromFreq((float)v);
    }
    else if (id < kParamOut && id % kPCount == kPQ) v = (double)kq::normFromQ((float)v);
    else if (id >= kDynBase && (id - kDynBase) % kDCount == kDRel)   // typed in ms (or s)
    {
        if (std::strchr(text, 's') && !std::strchr(text, 'm')) v *= 1000.0;
        v = (double)normFromRelMs((float)v);
    }
    *out = v;
    return true;
}
void paramsFlush(const clap_plugin_t* p, const clap_input_events_t* in, const clap_output_events_t*)
{
    Kontroleq& s = self_of(p);
    if (s.handleEvents(in)) { s.pushToEngine(); s.requestRedraw(0); }
}
const clap_plugin_params_t kParamsExt = { paramsCount, paramsGetInfo, paramsGetValue, paramsValueToText, paramsTextToValue, paramsFlush };

// One stereo main input and output, plus a second stereo input, not main: the sidechain. Melodee plays the track or the
// bus picked on the effect's SIDECHAIN page into it; the points whose key is the sidechain listen to it.
uint32_t portsCount(const clap_plugin_t*, bool input) { return input ? 2u : 1u; }
bool portsGet(const clap_plugin_t* p, uint32_t idx, bool input, clap_audio_port_info_t* info)
{
    if (idx >= portsCount(p, input)) return false;
    std::memset(info, 0, sizeof(*info));
    info->channel_count = 2;
    info->port_type = CLAP_PORT_STEREO;
    info->in_place_pair = CLAP_INVALID_ID;
    if (input && idx == 1)
    {
        info->id = 2;
        std::snprintf(info->name, sizeof info->name, "Sidechain");
        info->flags = 0;
        return true;
    }
    info->id = input ? 0 : 1;
    std::snprintf(info->name, sizeof info->name, "%s", input ? "In" : "Out");
    info->flags = CLAP_AUDIO_PORT_IS_MAIN;
    return true;
}
const clap_plugin_audio_ports_t kAudioPortsExt = { portsCount, portsGet };

// ---------------------------------------------------------------------------------------------------------------
// CLAP: state (the host's presets and projects). Version 1 (the first build) is still read.
// ---------------------------------------------------------------------------------------------------------------
bool writeAll(const clap_ostream_t* out, const void* data, size_t size)
{
    const uint8_t* ptr = static_cast<const uint8_t*>(data);
    while (size > 0)
    {
        const int64_t w = out->write(out, ptr, size);
        if (w <= 0) return false;
        ptr += w; size -= (size_t)w;
    }
    return true;
}
bool readAll(const clap_istream_t* in, void* data, size_t size)
{
    uint8_t* ptr = static_cast<uint8_t*>(data);
    while (size > 0)
    {
        const int64_t r = in->read(in, ptr, size);
        if (r <= 0) return false;
        ptr += r; size -= (size_t)r;
    }
    return true;
}
bool stateSave(const clap_plugin_t* p, const clap_ostream_t* out)
{
    const Kontroleq& s = self_of(p);
    StateV6 st {};
    st.magic = kStateMagic; st.version = kStateVersion;
    st.selectedBand = s.sel.load(); st.page = s.page.load();
    for (uint32_t i = 0; i < kTotalParams; ++i) st.values[i] = s.get(i);
    return writeAll(out, &st, sizeof st);
}
int convertOldType(double t) { return kOldTypeToNew[std::min(std::max((int)std::lround(t), 0), 8)]; }
bool stateLoad(const clap_plugin_t* p, const clap_istream_t* in)
{
    Kontroleq& s = self_of(p);
    uint32_t head[2] = {};
    if (!readAll(in, head, sizeof head) || head[0] != kStateMagic) return false;
    if (head[1] == 6u)
    {
        StateV6 st {};
        st.magic = head[0]; st.version = head[1];
        if (!readAll(in, reinterpret_cast<uint8_t*>(&st) + sizeof head, sizeof st - sizeof head)) return false;
        for (uint32_t i = 0; i < kTotalParams; ++i) s.val[i].store(clampParam(i, (double)st.values[i]), std::memory_order_relaxed);
        s.sel.store(std::min(std::max(st.selectedBand, 0), kq::kBands - 1));
        s.page.store(std::min(std::max(st.page, 0), kPages - 1));
    }
    else if (head[1] >= 3u && head[1] <= 5u)
    {
        StateV5 st {};
        st.magic = head[0]; st.version = head[1];
        if (!readAll(in, reinterpret_cast<uint8_t*>(&st) + sizeof head, sizeof st - sizeof head)) return false;
        for (int b = 0; b < kq::kBands; ++b)
        {
            float& key = st.values[dynParamId(b, kDKey)];
            float& band = st.values[dynParamId(b, kDBand)];
            if (head[1] < 5u) { key = key > 0.5f ? 1.0f : 0.0f; band = 1.0f; }   // 1.4 and before: a track and a pad per point; the key was always band-passed
            else band = band >= 0.5f ? 1.0f : 2.0f;                                 // 1.5: Band was 1, Wide 0; now Auto 0, Band 1, Wide 2
        }
        for (uint32_t i = 0; i < kParamsV5; ++i) s.val[i].store(clampParam(i, (double)st.values[i]), std::memory_order_relaxed);
        for (uint32_t i = kParamsV5; i < kTotalParams; ++i) s.val[i].store((float)paramSpec(i).def, std::memory_order_relaxed);
        s.sel.store(std::min(std::max(st.selectedBand, 0), kq::kBands - 1));
        s.page.store(st.page >= 4 ? kPageOut : std::min(std::max(st.page, 0), 3));   // OUT was page 4, before the SIDECHAIN page
    }
    else if (head[1] == 2u)   // before the dynamics and the 24 dB filters
    {
        StateV2 st {};
        st.magic = head[0]; st.version = head[1];
        if (!readAll(in, reinterpret_cast<uint8_t*>(&st) + sizeof head, sizeof st - sizeof head)) return false;
        for (uint32_t i = 0; i < kDynBase; ++i)
        {
            double v = (double)st.values[i];
            if (i < kParamOut && i % kPCount == kPType) v = (double)convertOldType(v);
            s.val[i].store(clampParam(i, v), std::memory_order_relaxed);
        }
        for (uint32_t i = kDynBase; i < kTotalParams; ++i) s.val[i].store((float)paramSpec(i).def, std::memory_order_relaxed);
        s.sel.store(std::min(std::max(st.selectedBand, 0), kq::kBands - 1));
        s.page.store(std::min(std::max(st.page, 0), 2));
    }
    else if (head[1] == 1u)
    {
        StateV1 st {};
        st.magic = head[0]; st.version = head[1];
        if (!readAll(in, reinterpret_cast<uint8_t*>(&st) + sizeof head, sizeof st - sizeof head)) return false;
        s.sel.store(std::min(std::max(st.selectedBand, 0), kq::kBands - 1));
        s.set(kParamOut, (double)st.outDb);
        for (int b = 0; b < kq::kBands; ++b)
        {
            s.set(bandParamId(b, kPOn), st.bands[b].on ? 1.0 : 0.0);
            s.set(bandParamId(b, kPType), (double)convertOldType(st.bands[b].type));
            s.set(bandParamId(b, kPMode), (double)st.bands[b].mode);
            s.set(bandParamId(b, kPFreq), (double)kq::normFromFreq(st.bands[b].freq));
            s.set(bandParamId(b, kPGain), (double)st.bands[b].gain);
            s.set(bandParamId(b, kPQ), (double)kq::normFromQ(st.bands[b].q));
        }
    }
    else return false;
    if (std::lround(s.get(kParamKey)) != 0) s.keyTouched.store(true, std::memory_order_relaxed);   // a KEY loaded from a preset is told to the host
    s.pushToEngine();
    s.requestRedraw(0);
    return true;
}
const clap_plugin_state_t kStateExt = { stateSave, stateLoad };

// ---------------------------------------------------------------------------------------------------------------
// CLAP: plug-in
// ---------------------------------------------------------------------------------------------------------------
const char* const kFeatures[] = { CLAP_PLUGIN_FEATURE_AUDIO_EFFECT, CLAP_PLUGIN_FEATURE_EQUALIZER, CLAP_PLUGIN_FEATURE_STEREO, nullptr };
const clap_plugin_descriptor_t kDescriptor = {
    CLAP_VERSION_INIT, "com.ztm.kontroleq8", "ZTM KontrolEQ8", "ZTM", "", "", "", "1.7.0",
    "8-point Mid/Side dynamic parametric EQ with a live spectrum, for Melodee on the MPC Sample", kFeatures
};

bool pluginInit(const clap_plugin_t* p)
{
    Kontroleq& s = self_of(p);
    if (s.host && s.host->get_extension)
    {
        s.screenHost = static_cast<const sample_screen_host_t*>(s.host->get_extension(s.host, SAMPLE_SCREEN_CLAP_HOST));
        s.scHost = static_cast<const sample_sidechain_host*>(s.host->get_extension(s.host, SAMPLE_SIDECHAIN_CLAP_HOST));
        s.hostParams = static_cast<const clap_host_params_t*>(s.host->get_extension(s.host, CLAP_EXT_PARAMS));
    }
    s.thread = std::thread([&s] { s.analyserLoop(); });
    return true;
}
void pluginDestroy(const clap_plugin_t* p) { delete &self_of(p); }
bool pluginActivate(const clap_plugin_t* p, double sr, uint32_t, uint32_t)
{
    Kontroleq& s = self_of(p);
    s.engine.prepare((float)sr);
    s.pushToEngine();
    s.rate.store((float)sr, std::memory_order_relaxed);
    return true;
}
void pluginDeactivate(const clap_plugin_t*) {}
bool pluginStartProcessing(const clap_plugin_t*) { return true; }
void pluginStopProcessing(const clap_plugin_t*) {}
void pluginReset(const clap_plugin_t* p) { self_of(p).engine.reset(); }

clap_process_status pluginProcess(const clap_plugin_t* p, const clap_process_t* proc)
{
    Kontroleq& s = self_of(p);
    const bool moved = s.handleEvents(proc->in_events);
    s.pushToEngine();
    if (moved) s.requestRedraw(0);
    if (proc->audio_inputs_count < 1 || proc->audio_outputs_count < 1) return CLAP_PROCESS_CONTINUE;
    const clap_audio_buffer_t& in = proc->audio_inputs[0];
    const clap_audio_buffer_t& out = proc->audio_outputs[0];
    if (!in.data32 || !out.data32) return CLAP_PROCESS_CONTINUE;
    // The sidechain: the input port after the main one. A host with no key on it flags it silent and constant (its
    // constant_mask): after a while the screen says so.
    const float* scL = nullptr;
    const float* scR = nullptr;
    if (proc->audio_inputs_count > 1 && proc->audio_inputs[1].data32 && proc->audio_inputs[1].channel_count >= 1)
    {
        const clap_audio_buffer_t& sc = proc->audio_inputs[1];
        scL = sc.data32[0];
        scR = sc.channel_count > 1 ? sc.data32[1] : nullptr;
        const uint64_t both = sc.channel_count > 1 ? 3u : 1u;
        if ((sc.constant_mask & both) == both) s.scConstSamples.fetch_add(proc->frames_count, std::memory_order_relaxed);
        else s.scConstSamples.store(0, std::memory_order_relaxed);
    }
    else s.scConstSamples.fetch_add(proc->frames_count, std::memory_order_relaxed);
    s.engine.process(in.data32[0], in.channel_count > 1 ? in.data32[1] : nullptr, out.data32[0],
                     out.channel_count > 1 ? out.data32[1] : nullptr, (int)proc->frames_count, scL, scR);
    return CLAP_PROCESS_CONTINUE;
}
// ---------------------------------------------------------------------------------------------------------------
// CLAP: remote controls
// ---------------------------------------------------------------------------------------------------------------
// Melodee turns an effect's parameters into rows of three and puts its own SIDECHAIN row (K1 = KEY) after the last
// one: 34 notches of the wheel away with all 102 listed. The plug-in draws its own screen and needs none of those
// rows, so it declares a single one: the KEY is then one notch away.
uint32_t remoteCount(const clap_plugin_t*) { return 1; }
bool remoteGet(const clap_plugin_t*, uint32_t index, clap_remote_controls_page_t* page)
{
    if (index != 0 || !page) return false;
    std::memset(page, 0, sizeof(*page));
    std::snprintf(page->section_name, sizeof page->section_name, "EQ");
    std::snprintf(page->page_name, sizeof page->page_name, "MAIN");
    page->page_id = 1;
    for (clap_id& id : page->param_ids) id = CLAP_INVALID_ID;
    page->param_ids[0] = kParamOut;
    page->param_ids[1] = kParamKeyGain;
    page->param_ids[2] = kParamKeyListen;
    return true;
}
const clap_plugin_remote_controls_t kRemoteExt = { remoteCount, remoteGet };

const void* pluginGetExtension(const clap_plugin_t*, const char* id)
{
    if (!std::strcmp(id, CLAP_EXT_REMOTE_CONTROLS) || !std::strcmp(id, CLAP_EXT_REMOTE_CONTROLS_COMPAT)) return &kRemoteExt;
    if (!std::strcmp(id, CLAP_EXT_PARAMS)) return &kParamsExt;
    if (!std::strcmp(id, CLAP_EXT_AUDIO_PORTS)) return &kAudioPortsExt;
    if (!std::strcmp(id, CLAP_EXT_STATE)) return &kStateExt;
    if (!std::strcmp(id, SAMPLE_SCREEN_CLAP)) return &kScreen;
    return nullptr;
}
void pluginOnMainThread(const clap_plugin_t*) {}

uint32_t factoryCount(const clap_plugin_factory_t*) { return 1; }
const clap_plugin_descriptor_t* factoryGetDesc(const clap_plugin_factory_t*, uint32_t i) { return i == 0 ? &kDescriptor : nullptr; }
const clap_plugin_t* factoryCreate(const clap_plugin_factory_t*, const clap_host_t* host, const char* id)
{
    if (!clap_version_is_compatible(host->clap_version) || std::strcmp(id, kDescriptor.id) != 0) return nullptr;
    auto* s = new Kontroleq(host);
    s->plugin.desc = &kDescriptor;
    s->plugin.plugin_data = s;
    s->plugin.init = pluginInit;
    s->plugin.destroy = pluginDestroy;
    s->plugin.activate = pluginActivate;
    s->plugin.deactivate = pluginDeactivate;
    s->plugin.start_processing = pluginStartProcessing;
    s->plugin.stop_processing = pluginStopProcessing;
    s->plugin.reset = pluginReset;
    s->plugin.process = pluginProcess;
    s->plugin.get_extension = pluginGetExtension;
    s->plugin.on_main_thread = pluginOnMainThread;
    return &s->plugin;
}
const clap_plugin_factory_t kFactory = { factoryCount, factoryGetDesc, factoryCreate };
bool entryInit(const char*) { return true; }
void entryDeinit() {}
const void* entryGetFactory(const char* id) { return !std::strcmp(id, CLAP_PLUGIN_FACTORY_ID) ? &kFactory : nullptr; }

}  // namespace

extern "C" CLAP_EXPORT const clap_plugin_entry_t clap_entry = { CLAP_VERSION_INIT, entryInit, entryDeinit, entryGetFactory };
