// kontroleq_engine.h - ZTM KontrolEQ8: 8-band Mid/Side dynamic EQ engine, display curve and Mid/Side analyser.
//
// SPDX-License-Identifier: MIT
// Derived from TouchEQ 8 (c) 2026 GreasyCratez, MIT. Filter maths after A. Simper, "Linear trap optimised SVF"
// (Cytomic, 2013). Header-only and free of any plug-in format, so tests/dsp_test.cpp exercises exactly this code.
//
// Signal flow (stereo):
//   L/R -> M = (L+R)/2, S = (L-R)/2 -> band 1 .. band 8 -> dry/wet mix -> L = M+S, R = M-S -> output gain
// Every band works on the Mid channel, the Side channel or both (its `mode`). All bands "Full" is the same as a plain
// stereo EQ. The post-EQ Mid and Side signals are also copied into a lock-free tap for the analyser.
//
// Filter types, in the order of the Type knob (a saved preset stores the index: the plug-in converts older ones):
//   HP48 / HP24 / HP12 Butterworth high-pass, LoShelf, Bell, HiShelf, Notch, BandPass (unity peak),
//   LP12 / LP24 / LP48 Butterworth low-pass. Gain acts on LoShelf, Bell and HiShelf only.
//
// Dynamic EQ: a band with `dynOn` is modulated by a key signal: the plug-in's own input ("Self") or its sidechain input
// (the sound the host plays into the plug-in's second audio input: Melodee's SIDECHAIN page picks a track or a bus). Every
// band chooses; all that choose the sidechain hear the same one. The key goes through a band-pass at the band's
// frequency and width (`dynBand`; only what happens in the band's own region counts), or goes in whole; a peak follower
// (fast attack, `dynRel` release) and a 12 dB window above `dynThr` follow. The band's gain becomes
// gain + dynGain * amount, amount 0..1, kept between kGainMin and kGainEffMax. Only bell and shelves can be dynamic.
//
#ifndef KONTROLEQ_ENGINE_H
#define KONTROLEQ_ENGINE_H

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace kq {

constexpr int kBands = 8;
constexpr int kMaxCols = 320;            // most curve columns a screen can ask for (one per pixel)
constexpr int kSpecCols = 160;           // analyser columns, log-spaced 20 Hz .. 20 kHz
constexpr float kFMin = 20.0f, kFMax = 20000.0f;
constexpr float kGainMin = -60.0f, kGainMax = 15.0f;   // the gain of a band
constexpr float kGainEffMax = 30.0f;     // what the dynamics may take it up to (it never goes under kGainMin)
constexpr float kSpecFloorDb = -90.0f;   // analyser axis: -90 dBFS (bottom) .. 0 dBFS (top)
constexpr float kSpecTiltDb = 4.5f;      // analyser tilt per octave around 1 kHz (makes pink noise look flat)
constexpr int kFftSize = 4096;           // 10.8 Hz per bin at 44.1 kHz: enough detail for the bass
constexpr float kDynWindowDb = 12.0f;    // the key must rise this far above the threshold for the full dynamic gain
constexpr int kChunk = 16;               // coefficient update interval while gliding
constexpr float kPi = 3.14159265358979f;

enum FilterType { kHP48, kHP24, kHP12, kLoShelf, kBell, kHiShelf, kNotch, kBandPass, kLP12, kLP24, kLP48, kNumTypes };
enum Mode { kFull, kMid, kSide, kNumModes };

inline const char* typeName(int t)
{
    static const char* n[kNumTypes] = { "HP 48", "HP 24", "HP 12", "LoShelf", "Bell", "HiShelf", "Notch", "BandPass", "LP 12", "LP 24", "LP 48" };
    return n[std::min(std::max(t, 0), kNumTypes - 1)];
}
inline const char* modeName(int m)
{
    static const char* n[kNumModes] = { "Full", "Mid", "Side" };
    return n[std::min(std::max(m, 0), kNumModes - 1)];
}
inline bool typeUsesGain(int t) { return t == kLoShelf || t == kBell || t == kHiShelf; }

// Q knob: 0..1 -> 0.10 .. 18, log in two halves so the centre is 0.71 (Butterworth).
constexpr float kQMin = 0.1f, kQMid = 0.70710678f, kQMax = 18.0f;
inline float qFromNorm(float u)
{
    u = std::min(std::max(u, 0.0f), 1.0f);
    return u <= 0.5f ? kQMin * std::pow(kQMid / kQMin, 2.0f * u) : kQMid * std::pow(kQMax / kQMid, 2.0f * u - 1.0f);
}
inline float normFromQ(float q)
{
    q = std::min(std::max(q, kQMin), kQMax);
    return q <= kQMid ? 0.5f * std::log(q / kQMin) / std::log(kQMid / kQMin)
                      : 0.5f + 0.5f * std::log(q / kQMid) / std::log(kQMax / kQMid);
}
// Frequency knob: 0..1 -> 20 Hz .. 20 kHz, log.
inline float freqFromNorm(float u) { return kFMin * std::pow(kFMax / kFMin, std::min(std::max(u, 0.0f), 1.0f)); }
inline float normFromFreq(float f) { return std::log(std::min(std::max(f, kFMin), kFMax) / kFMin) / std::log(kFMax / kFMin); }

// Musical notes (A4 = 440 Hz, equal temperament; C4 = middle C, so 36.71 Hz is D1 and 2.58 Hz is E-3).
constexpr int kMidiLow = 15, kMidiHigh = 135;   // D#0 (19.4 Hz) .. D#10 (19.9 kHz): the nearest notes of 20 Hz .. 20 kHz
inline float midiToFreq(float midi) { return 440.0f * std::pow(2.0f, (midi - 69.0f) / 12.0f); }
// The note nearest to a frequency, and how far off it is in cents (-50..+50).
inline int noteFromFreq(float hz, int* cents = nullptr)
{
    const float m = 69.0f + 12.0f * std::log2(std::max(hz, 1.0e-3f) / 440.0f);
    const int n = (int)std::lround(m);
    if (cents) *cents = (int)std::lround((m - (float)n) * 100.0f);
    return n;
}
inline bool noteIsBlack(int midi) { const int pc = ((midi % 12) + 12) % 12; return pc == 1 || pc == 3 || pc == 6 || pc == 8 || pc == 10; }
// "D1", "C#4", "E-3" into out (8 bytes are enough).
inline void noteName(int midi, char* out, size_t size)
{
    static const char* const names[12] = { "C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B" };
    const int pc = ((midi % 12) + 12) % 12;
    const int octave = (int)std::floor((double)midi / 12.0) - 1;
    std::snprintf(out, size, "%s%d", names[pc], octave);
}

// Column centre frequency, log spaced over 20 Hz .. 20 kHz.
inline float colFreq(int i, int n) { return kFMin * std::pow(kFMax / kFMin, ((float)i + 0.5f) / (float)n); }

struct BandParams
{
    bool on = false;
    int type = kBell;
    int mode = kFull;
    float freq = 1000.0f;   // Hz
    float gain = 0.0f;      // dB, -15..15
    float q = kQMid;
    // Dynamics
    bool dynOn = false;
    int dynKey = 0;          // the key: 0 Self (the plug-in's own input), 1 the sidechain input
    bool dynBand = true;     // the key goes through a band-pass at the band's frequency and width; false: whole
    float dynGain = 0.0f;    // dB, -60..+30: the gain change at full key level
    float dynThr = -30.0f;   // dBFS (peak of the band-passed key)
    float dynRel = 120.0f;   // ms
};

// One SVF section: kernel (a1..a3 from g and k) plus the output mix m0 v0 + m1 v1 + m2 v2.
struct Section
{
    float g = 0.0f, k = 1.0f;
    float a1 = 1.0f, a2 = 0.0f, a3 = 0.0f;
    float m0 = 1.0f, m1 = 0.0f, m2 = 0.0f;

    void setKernel(float gg, float kk)
    {
        g = gg; k = kk;
        a1 = 1.0f / (1.0f + g * (g + k));
        a2 = g * a1;
        a3 = g * a2;
    }
    // |H|^2 at a frequency whose pre-warped value is t = tan(pi f / fs).
    float magSq(float t) const
    {
        const float w = t / g;
        const float nr = (m0 + m2) - m0 * w * w, ni = (m0 * k + m1) * w;
        const float dr = 1.0f - w * w, di = k * w;
        return (nr * nr + ni * ni) / std::max(dr * dr + di * di, 1.0e-30f);
    }
};

struct SectionState { float ic1 = 0.0f, ic2 = 0.0f; };

inline float tick(const Section& c, SectionState& s, float v0)
{
    const float v3 = v0 - s.ic2;
    const float v1 = c.a1 * s.ic1 + c.a2 * v3;
    const float v2 = s.ic2 + c.a2 * s.ic1 + c.a3 * v3;
    s.ic1 = 2.0f * v1 - s.ic1;
    s.ic2 = 2.0f * v2 - s.ic2;
    return c.m0 * v0 + c.m1 * v1 + c.m2 * v2;
}

// Butterworth 8th order = four 2nd-order sections with these Qs.
constexpr float kBw4Q[2] = { 0.54119610f, 1.30656296f };   // Butterworth 4th order = two sections
constexpr float kBw8Q[4] = { 0.50979558f, 0.60134489f, 0.89997622f, 2.56291545f };

// Design one band into up to four sections. Returns the section count.
inline int designBand(int type, float freq, float gainDb, float q, float fs, Section* sec)
{
    freq = std::min(std::max(freq, 10.0f), 0.45f * fs);
    q = std::min(std::max(q, kQMin), kQMax);
    const float g = std::tan(kPi * freq / fs);
    switch (type)
    {
        case kHP12:
        case kLP12:
        {
            const float k = 1.0f / q;
            sec[0].setKernel(g, k);
            if (type == kHP12) { sec[0].m0 = 1.0f; sec[0].m1 = -k; sec[0].m2 = -1.0f; }
            else               { sec[0].m0 = 0.0f; sec[0].m1 = 0.0f; sec[0].m2 = 1.0f; }
            return 1;
        }
        case kHP24:
        case kLP24:
        {
            const float reso = q / kQMid;
            for (int i = 0; i < 2; ++i)
            {
                const float qi = i == 1 ? kBw4Q[i] * reso : kBw4Q[i];
                const float k = 1.0f / std::max(qi, 0.05f);
                sec[i].setKernel(g, k);
                if (type == kHP24) { sec[i].m0 = 1.0f; sec[i].m1 = -k; sec[i].m2 = -1.0f; }
                else               { sec[i].m0 = 0.0f; sec[i].m1 = 0.0f; sec[i].m2 = 1.0f; }
            }
            return 2;
        }
        case kHP48:
        case kLP48:
        {
            const float reso = q / kQMid;   // 1 at the centre of the Q knob = plain Butterworth
            for (int i = 0; i < 4; ++i)
            {
                const float qi = i == 3 ? kBw8Q[i] * reso : kBw8Q[i];
                const float k = 1.0f / std::max(qi, 0.05f);
                sec[i].setKernel(g, k);
                if (type == kHP48) { sec[i].m0 = 1.0f; sec[i].m1 = -k; sec[i].m2 = -1.0f; }
                else               { sec[i].m0 = 0.0f; sec[i].m1 = 0.0f; sec[i].m2 = 1.0f; }
            }
            return 4;
        }
        case kNotch:
        {
            const float k = 1.0f / q;
            sec[0].setKernel(g, k);
            sec[0].m0 = 1.0f; sec[0].m1 = -k; sec[0].m2 = 0.0f;
            return 1;
        }
        case kBandPass:
        {
            const float k = 1.0f / q;
            sec[0].setKernel(g, k);
            sec[0].m0 = 0.0f; sec[0].m1 = k; sec[0].m2 = 0.0f;   // unity gain at the centre
            return 1;
        }
        case kLoShelf:
        {
            const float A = std::pow(10.0f, gainDb / 40.0f);
            const float k = 1.0f / q;
            sec[0].setKernel(g / std::sqrt(A), k);
            sec[0].m0 = 1.0f; sec[0].m1 = k * (A - 1.0f); sec[0].m2 = A * A - 1.0f;
            return 1;
        }
        case kHiShelf:
        {
            const float A = std::pow(10.0f, gainDb / 40.0f);
            const float k = 1.0f / q;
            sec[0].setKernel(g * std::sqrt(A), k);
            sec[0].m0 = A * A; sec[0].m1 = k * (1.0f - A) * A; sec[0].m2 = 1.0f - A * A;
            return 1;
        }
        case kBell:
        default:
        {
            const float A = std::pow(10.0f, gainDb / 40.0f);
            const float k = 1.0f / (q * A);
            sec[0].setKernel(g, k);
            sec[0].m0 = 1.0f; sec[0].m1 = k * (A * A - 1.0f); sec[0].m2 = 0.0f;
            return 1;
        }
    }
}

// ---------------------------------------------------------------------------------------------------------------
// One band: smoothing, per-channel fades (channel 0 = Mid, 1 = Side), sections and their state.
// ---------------------------------------------------------------------------------------------------------------
class Band
{
public:
    void prepare(float fs)
    {
        fs_ = fs;
        glide_ = 1.0f - std::exp(-(float)kChunk / (0.012f * fs));   // one-pole per chunk, ~12 ms
        fadeStep_ = 1.0f / (0.006f * fs);
    }
    void setDynOffset(float db) { dyn_ = db; }
    void setTarget(const BandParams& p)
    {
        if (p.freq != tgt_.freq) tgtLogF_ = std::log(p.freq);
        if (p.q != tgt_.q) tgtLogQ_ = std::log(p.q);
        tgt_ = p;
    }
    void reset()
    {
        clearState();
        cur_ = tgt_;
        curLogF_ = std::log(std::min(std::max(tgt_.freq, kFMin * 0.5f), kFMax * 1.1f));
        dyn_ = 0.0f;
        curGain_ = tgt_.gain;
        curLogQ_ = std::log(tgt_.q);
        for (int c = 0; c < 2; ++c) mix_[c] = chanWanted(c) ? 1.0f : 0.0f;
        redesign();
    }
    // Once per chunk: glide, fades and coefficients. Returns a bit mask of the channels to process (0 = skip band).
    int beginChunk()
    {
        const float effGain = std::min(std::max(tgt_.gain + dyn_, kGainMin), kGainEffMax);   // the set gain plus what the dynamics add right now, kept in range
        const bool typeChange = tgt_.type != cur_.type;
        for (int c = 0; c < 2; ++c) fadeTarget_[c] = (chanWanted(c) && !typeChange) ? 1.0f : 0.0f;
        const bool allFaded = mix_[0] <= 0.0f && mix_[1] <= 0.0f;
        if (typeChange && allFaded)
        {
            // Faded out: swap the filter now, from a clean state, and snap to the target values.
            cur_.type = tgt_.type;
            curLogF_ = tgtLogF_; curGain_ = effGain; curLogQ_ = tgtLogQ_;
            clearState();
            redesign();
            for (int c = 0; c < 2; ++c) fadeTarget_[c] = chanWanted(c) ? 1.0f : 0.0f;
        }
        if (allFaded && fadeTarget_[0] <= 0.0f && fadeTarget_[1] <= 0.0f)
        {
            // Off: track the targets silently so switching on starts from the right place.
            curLogF_ = tgtLogF_; curGain_ = effGain; curLogQ_ = tgtLogQ_;
            if (needDesign()) { clearState(); redesign(); }
            return 0;
        }
        bool moved = false;
        moved |= glide(curLogF_, tgtLogF_, 1.0e-4f);
        moved |= glide(curGain_, effGain, 1.0e-3f);
        moved |= glide(curLogQ_, tgtLogQ_, 1.0e-4f);
        if (moved || needDesign()) redesign();
        // A settled bell or shelf at exactly 0 dB passes the signal untouched: skip it.
        if (mix_[0] == fadeTarget_[0] && mix_[1] == fadeTarget_[1] && curGain_ == 0.0f && effGain == 0.0f && typeUsesGain(cur_.type))
        {
            clearState();
            return 0;
        }
        int mask = 0;
        for (int c = 0; c < 2; ++c)
        {
            if (mix_[c] > 0.0f || fadeTarget_[c] > 0.0f) mask |= 1 << c;
            else for (auto& s : st_[c]) s = SectionState();   // idle channel: restart clean when it comes back
        }
        return mask;
    }
    // Process n samples in place for one channel (0 Mid, 1 Side).
    void processChannel(int ch, float* x, int n)
    {
        float m = mix_[ch];
        const float target = fadeTarget_[ch];
        SectionState* s = st_[ch];
        const int ns = nsec_;
        for (int i = 0; i < n; ++i)
        {
            float y = x[i];
            for (int k = 0; k < ns; ++k) y = tick(sec_[k], s[k], y);
            if (m != target)
            {
                m += m < target ? fadeStep_ : -fadeStep_;
                if ((target >= 1.0f && m > 1.0f) || (target <= 0.0f && m < 0.0f)) m = target;
            }
            x[i] = m >= 1.0f ? y : x[i] + m * (y - x[i]);
        }
        mix_[ch] = m;
        for (int k = 0; k < ns; ++k)   // runaway guard
            if (!(std::fabs(s[k].ic1) < 1.0e6f) || !(std::fabs(s[k].ic2) < 1.0e6f)) { for (auto& t : st_[ch]) t = SectionState(); break; }
    }

private:
    bool chanWanted(int c) const { return tgt_.on && (tgt_.mode == kFull || (tgt_.mode == kMid && c == 0) || (tgt_.mode == kSide && c == 1)); }
    void clearState() { for (auto& ch : st_) for (auto& s : ch) s = SectionState(); }
    bool glide(float& v, float target, float eps) const
    {
        if (v == target) return false;
        const float d = target - v;
        if (std::fabs(d) < eps) { v = target; return true; }
        v += d * glide_;
        return true;
    }
    bool needDesign() const
    {
        return curLogF_ != designedLogF_ || curGain_ != designedG_ || curLogQ_ != designedLogQ_ || cur_.type != designedType_;
    }
    void redesign()
    {
        designedLogF_ = curLogF_; designedG_ = curGain_; designedLogQ_ = curLogQ_; designedType_ = cur_.type;
        nsec_ = designBand(cur_.type, std::exp(curLogF_), curGain_, std::exp(curLogQ_), fs_, sec_);
    }

    float fs_ = 44100.0f, glide_ = 0.1f, fadeStep_ = 0.004f;
    BandParams tgt_, cur_;
    float tgtLogF_ = std::log(1000.0f), tgtLogQ_ = std::log(kQMid);
    float curLogF_ = std::log(1000.0f), curGain_ = 0.0f, curLogQ_ = std::log(kQMid);
    float dyn_ = 0.0f;
    float designedLogF_ = -1.0f, designedG_ = 0.0f, designedLogQ_ = -100.0f;
    int designedType_ = -1;
    float mix_[2] = { 0.0f, 0.0f }, fadeTarget_[2] = { 0.0f, 0.0f };
    Section sec_[4];
    SectionState st_[2][4];
    int nsec_ = 1;
};

// ---------------------------------------------------------------------------------------------------------------
// Lock-free single-producer tap: the audio thread appends the post-EQ Mid and Side signals, the analyser thread
// copies the newest kFftSize samples of each whenever it wants a frame. Nothing waits.
// ---------------------------------------------------------------------------------------------------------------
class SampleTap
{
public:
    static constexpr uint32_t kSize = 16384, kMask = kSize - 1;
    void clear()
    {
        for (auto& s : mid_) s.store(0.0f, std::memory_order_relaxed);
        for (auto& s : side_) s.store(0.0f, std::memory_order_relaxed);
        written_.store(0, std::memory_order_release);
    }
    void push(const float* m, const float* s, int n)
    {
        uint32_t w = written_.load(std::memory_order_relaxed);
        for (int i = 0; i < n; ++i, ++w)
        {
            mid_[w & kMask].store(m[i], std::memory_order_relaxed);
            side_[w & kMask].store(s[i], std::memory_order_relaxed);
        }
        written_.store(w, std::memory_order_release);
    }
    uint32_t written() const { return written_.load(std::memory_order_acquire); }
    void copyLatest(uint32_t end, float* outMid, float* outSide) const
    {
        for (uint32_t i = 0; i < (uint32_t)kFftSize; ++i)
        {
            outMid[i] = mid_[(end - (uint32_t)kFftSize + i) & kMask].load(std::memory_order_relaxed);
            outSide[i] = side_[(end - (uint32_t)kFftSize + i) & kMask].load(std::memory_order_relaxed);
        }
    }

private:
    std::atomic<float> mid_[kSize] = {};
    std::atomic<float> side_[kSize] = {};
    std::atomic<uint32_t> written_{ 0 };
};

// ---------------------------------------------------------------------------------------------------------------
// Spectrum analyser (analyser thread). One complex 4096-point FFT carries both signals (Mid as the real part, Side as
// the imaginary part) and is split by symmetry, so Mid and Side cost one FFT. Output: three sets of kSpecCols log
// columns in dB, tilt applied: Mid, Side and Total (Mid power + Side power = the stereo spectrum). Fast attack
// (about 35 ms), then a steady fall in dB/s (the caller picks the speed), so the picture moves smoothly.
// ---------------------------------------------------------------------------------------------------------------
class Analyzer
{
public:
    static constexpr float kFallDbPerSec = 30.0f;
    void prepare(float fs)
    {
        fs_ = fs;
        for (int i = 0; i < kFftSize; ++i) win_[i] = 0.5f - 0.5f * std::cos(2.0f * kPi * (float)i / (float)kFftSize);
        for (int i = 0; i < kFftSize / 2; ++i)
        {
            twr_[i] = std::cos(2.0f * kPi * (float)i / (float)kFftSize);
            twi_[i] = -std::sin(2.0f * kPi * (float)i / (float)kFftSize);
        }
        int bits = 0; while ((1 << bits) < kFftSize) ++bits;
        for (int i = 0; i < kFftSize; ++i)
        {
            int r = 0; for (int b = 0; b < bits; ++b) if (i & (1 << b)) r |= 1 << (bits - 1 - b);
            rev_[i] = (uint16_t)r;
        }
        const float binHz = fs / (float)kFftSize;
        for (int c = 0; c < kSpecCols; ++c)
        {
            const float lo = kFMin * std::pow(kFMax / kFMin, (float)c / kSpecCols);
            const float hi = kFMin * std::pow(kFMax / kFMin, (float)(c + 1) / kSpecCols);
            const float mid = std::sqrt(lo * hi);
            colLo_[c] = (int)std::ceil(lo / binHz);
            colHi_[c] = (int)std::floor(hi / binHz);
            colMid_[c] = mid / binHz;
            colTilt_[c] = kSpecTiltDb * std::log2(mid / 1000.0f);
        }
        reset();
    }
    void reset() { for (int c = 0; c < kSpecCols; ++c) dbMid_[c] = dbSide_[c] = dbAll_[c] = kSpecFloorDb; }
    const float* dbMid() const { return dbMid_; }
    const float* dbSide() const { return dbSide_; }
    const float* dbAll() const { return dbAll_; }

    // Powers of one frame (full-scale mono sine = 0 dB in `pm`), for tests: bins 0..kFftSize/2.
    void powers(const float* mid, const float* side, float* pm, float* ps)
    {
        for (int i = 0; i < kFftSize; ++i) { re_[rev_[i]] = mid[i] * win_[i]; im_[rev_[i]] = side[i] * win_[i]; }
        fft();
        const float norm = 1.0f / ((float)kFftSize * 0.25f * (float)kFftSize * 0.25f);
        for (int k = 0; k <= kFftSize / 2; ++k)
        {
            const int j = (kFftSize - k) & (kFftSize - 1);
            const float mr = 0.5f * (re_[k] + re_[j]), mi = 0.5f * (im_[k] - im_[j]);
            const float sr = 0.5f * (im_[k] + im_[j]), si = -0.5f * (re_[k] - re_[j]);
            pm[k] = (mr * mr + mi * mi) * norm;
            ps[k] = (sr * sr + si * si) * norm;
        }
    }

    // One frame. `dt` is the time (seconds) since the previous frame, `fall` the release in dB per second.
    void analyse(const float* mid, const float* side, float dt, float fall)
    {
        powers(mid, side, pm_, ps_);
        for (int k = 0; k <= kFftSize / 2; ++k) pa_[k] = pm_[k] + ps_[k];
        columns(pm_, dbMid_, dt, fall);
        columns(ps_, dbSide_, dt, fall);
        columns(pa_, dbAll_, dt, fall);
    }
    // No new audio (silence, host stopped): the picture just falls.
    void decay(float dt, float fall)
    {
        const float step = fall * dt;
        for (int c = 0; c < kSpecCols; ++c)
        {
            dbMid_[c] = std::max(kSpecFloorDb, dbMid_[c] - step);
            dbSide_[c] = std::max(kSpecFloorDb, dbSide_[c] - step);
            dbAll_[c] = std::max(kSpecFloorDb, dbAll_[c] - step);
        }
    }
    bool atFloor() const
    {
        for (int c = 0; c < kSpecCols; ++c) if (dbAll_[c] > kSpecFloorDb + 0.05f || dbMid_[c] > kSpecFloorDb + 0.05f || dbSide_[c] > kSpecFloorDb + 0.05f) return false;
        return true;
    }

private:
    void fft()
    {
        for (int len = 2; len <= kFftSize; len <<= 1)
        {
            const int half = len >> 1, step = kFftSize / len;
            for (int i = 0; i < kFftSize; i += len)
                for (int j = 0; j < half; ++j)
                {
                    const float wr = twr_[j * step], wi = twi_[j * step];
                    const int a = i + j, b = a + half;
                    const float tr = re_[b] * wr - im_[b] * wi, ti = re_[b] * wi + im_[b] * wr;
                    re_[b] = re_[a] - tr; im_[b] = im_[a] - ti;
                    re_[a] += tr; im_[a] += ti;
                }
        }
    }
    void columns(const float* pw, float* disp, float dt, float fall) const
    {
        const float up = 1.0f - std::exp(-dt / 0.035f);   // attack: ~35 ms
        const float down = fall * dt;
        for (int c = 0; c < kSpecCols; ++c)
        {
            const float m = std::min(colMid_[c], (float)(kFftSize / 2 - 1));
            const int k0 = (int)m; const float f = m - (float)k0;
            float p = pw[k0] + f * (pw[k0 + 1] - pw[k0]);
            for (int k = std::max(colLo_[c], 1); k <= std::min(colHi_[c], kFftSize / 2); ++k) p = std::max(p, pw[k]);
            float d = 10.0f * std::log10(p + 1.0e-12f) + colTilt_[c];
            d = std::min(std::max(d, kSpecFloorDb), 6.0f);
            if (d > disp[c]) disp[c] += (d - disp[c]) * up;
            else disp[c] = std::max(d, disp[c] - down);
        }
    }

    float fs_ = 44100.0f;
    float win_[kFftSize], re_[kFftSize], im_[kFftSize];
    float pm_[kFftSize / 2 + 1], ps_[kFftSize / 2 + 1], pa_[kFftSize / 2 + 1];
    float twr_[kFftSize / 2], twi_[kFftSize / 2];
    uint16_t rev_[kFftSize];
    int colLo_[kSpecCols], colHi_[kSpecCols];
    float colMid_[kSpecCols], colTilt_[kSpecCols];
    float dbMid_[kSpecCols], dbSide_[kSpecCols], dbAll_[kSpecCols];
};

// ---------------------------------------------------------------------------------------------------------------
// The curve: the EQ's exact magnitude response at n columns, from the band settings. Mid and Side respond differently
// when a band is Mid-only or Side-only, so there are two curves; `curve` is what the plot draws: the response of the
// Mid path and of the Side path, and `db` (their power average) a good single answer for a mono-compatible view.
// ---------------------------------------------------------------------------------------------------------------
class CurveModel
{
public:
    void prepare(float fs, int cols)
    {
        fs_ = fs;
        cols_ = std::min(cols, kMaxCols);
        for (int i = 0; i < cols_; ++i) t_[i] = std::tan(kPi * std::min(colFreq(i, cols_), 0.49f * fs) / fs);
    }
    int cols() const { return cols_; }
    // dbMid[i]: response of the Mid path; dbSide[i]: of the Side path.
    void compute(const BandParams* p, float* dbMid, float* dbSide) const
    {
        double m2[2][kMaxCols];
        for (auto& a : m2) for (int i = 0; i < cols_; ++i) a[i] = 1.0;
        Section sec[4];
        for (int b = 0; b < kBands; ++b)
        {
            if (!p[b].on) continue;
            const int ns = designBand(p[b].type, p[b].freq, p[b].gain, p[b].q, fs_, sec);
            for (int c = 0; c < 2; ++c)
            {
                if (p[b].mode == kMid && c == 1) continue;
                if (p[b].mode == kSide && c == 0) continue;
                for (int i = 0; i < cols_; ++i)
                    for (int k = 0; k < ns; ++k) m2[c][i] *= (double)sec[k].magSq(t_[i]);
            }
        }
        for (int i = 0; i < cols_; ++i)
        {
            dbMid[i] = (float)(10.0 * std::log10(std::max(m2[0][i], 1.0e-30)));
            dbSide[i] = (float)(10.0 * std::log10(std::max(m2[1][i], 1.0e-30)));
        }
    }
    // Response at any frequency, for one path (0 Mid, 1 Side).
    float at(const BandParams* p, int path, float freq) const
    {
        const float t = std::tan(kPi * std::min(freq, 0.49f * fs_) / fs_);
        double m2 = 1.0;
        Section sec[4];
        for (int b = 0; b < kBands; ++b)
        {
            if (!p[b].on) continue;
            if (p[b].mode == kMid && path == 1) continue;
            if (p[b].mode == kSide && path == 0) continue;
            const int ns = designBand(p[b].type, p[b].freq, p[b].gain, p[b].q, fs_, sec);
            for (int k = 0; k < ns; ++k) m2 *= (double)sec[k].magSq(t);
        }
        return (float)(10.0 * std::log10(std::max(m2, 1.0e-30)));
    }

private:
    float fs_ = 44100.0f;
    int cols_ = 0;
    float t_[kMaxCols] = {};
};

// ---------------------------------------------------------------------------------------------------------------
// The whole EQ.
// ---------------------------------------------------------------------------------------------------------------
class Engine
{
public:
    void prepare(float fs)
    {
        fs_ = fs;
        for (auto& b : bands_) b.prepare(fs);
        curve_.prepare(fs, 256);
        gainStep_ = 1.0f - std::exp(-1.0f / (0.015f * fs));
        scFall_ = std::exp(-(float)kChunk / (0.3f * fs));
        reset();
    }
    void reset()
    {
        for (auto& b : bands_) b.reset();
        for (int b = 0; b < kBands; ++b)
        {
            dyn_[b] = DynState();
            dynOffset_[b].store(0.0f); dynAmount_[b].store(0.0f); dynLevel_[b].store(-120.0f);
        }
        scLevelLin_ = 0.0f; scLevelDb_.store(-120.0f);
        tap_.clear();
        outGain_ = tgtOut_;
    }
    void setGlobal(float outDb, bool analyzerOn)
    {
        if (outDb != outDb_) { outDb_ = outDb; tgtOut_ = std::pow(10.0f, outDb / 20.0f); }
        analyzerOn_ = analyzerOn;
    }
    // The sidechain: a gain on it before anything listens (dB), and "listen": the output is the key itself, to hear
    // that it arrives and what it is.
    void setKey(float gainDb, bool listen)
    {
        keyGain_ = std::pow(10.0f, std::min(std::max(gainDb, -60.0f), 60.0f) / 20.0f);
        listen_ = listen;
    }
    void setBand(int b, const BandParams& p) { params_[b] = p; bands_[b].setTarget(p); }

    // In place is fine. outR may be null for mono (the Side channel is then silent). scL / scR: the sidechain input
    // (null when the host gives none): the key of every band whose key is the sidechain.
    void process(const float* inL, const float* inR, float* outL, float* outR, int n, const float* scL = nullptr, const float* scR = nullptr)
    {
        int done = 0;
        while (done < n)
        {
            const int m = std::min(kChunk, n - done);
            float mid[kChunk], side[kChunk], keySelf[kChunk], keyExt[kChunk];
            float scPeak = 0.0f;
            for (int i = 0; i < m; ++i)
            {
                const float l = inL[done + i], r = inR ? inR[done + i] : l;
                mid[i] = 0.5f * (l + r);
                side[i] = 0.5f * (l - r);
                keySelf[i] = mid[i];
                keyExt[i] = scL ? keyGain_ * 0.5f * (scL[done + i] + (scR ? scR[done + i] : scL[done + i])) : 0.0f;   // the sidechain, as mono
                scPeak = std::max(scPeak, std::fabs(keyExt[i]));
            }
            {   // the sidechain input's own level (after its gain): instant rise, about 300 ms fall
                float lvl = scLevelLin_;
                lvl = scPeak > lvl ? scPeak : lvl * scFall_;
                scLevelLin_ = lvl < 1.0e-9f ? 0.0f : lvl;
                scLevelDb_.store(20.0f * std::log10(scLevelLin_ + 1.0e-9f), std::memory_order_relaxed);
            }
            for (int b = 0; b < kBands; ++b) runDynamics(b, keySelf, keyExt, m);
            for (auto& b : bands_)
            {
                const int mask = b.beginChunk();
                if (mask & 1) b.processChannel(0, mid, m);
                if (mask & 2) b.processChannel(1, side, m);
            }
            for (int i = 0; i < m; ++i)
            {
                outGain_ += gainStep_ * (tgtOut_ - outGain_);
                const float M = listen_ ? keyExt[i] : mid[i], S = listen_ ? 0.0f : side[i];   // listen: the key, in the middle
                outL[done + i] = (M + S) * outGain_;
                if (outR) outR[done + i] = (M - S) * outGain_;
            }
            if (analyzerOn_)
            {
                if (listen_) for (int i = 0; i < m; ++i) { mid[i] = keyExt[i]; side[i] = 0.0f; }
                if (outGain_ != 1.0f) for (int i = 0; i < m; ++i) { mid[i] *= outGain_; side[i] *= outGain_; }
                tap_.push(mid, side, m);
            }
            done += m;
        }
    }

    float responseDbAt(int path, float freq) const { return curve_.at(params_, path, freq); }

    // What the dynamics are doing right now, for the screen (any thread): the gain they add to each band (dB), the
    // amount 0..1, and the level of the band-passed key (dBFS).
    float dynOffsetDb(int b) const { return dynOffset_[b].load(std::memory_order_relaxed); }
    float dynAmount(int b) const { return dynAmount_[b].load(std::memory_order_relaxed); }
    float dynLevelDb(int b) const { return dynLevel_[b].load(std::memory_order_relaxed); }
    float sidechainLevelDb() const { return scLevelDb_.load(std::memory_order_relaxed); }
    SampleTap& tap() { return tap_; }
    float sampleRate() const { return fs_; }

private:
    struct DynState
    {
        Section bp;
        SectionState st;
        float env = 0.0f, freq = -1.0f, q = -1.0f;
        bool active = false;
    };
    void runDynamics(int b, const float* keySelf, const float* keyExt, int m)
    {
        const BandParams& p = params_[b];
        DynState& d = dyn_[b];
        const bool active = p.dynOn && p.on && typeUsesGain(p.type);
        if (!active)
        {
            if (d.active) { d = DynState(); bands_[b].setDynOffset(0.0f); }
            dynOffset_[b].store(0.0f, std::memory_order_relaxed);
            dynAmount_[b].store(0.0f, std::memory_order_relaxed);
            dynLevel_[b].store(-120.0f, std::memory_order_relaxed);
            return;
        }
        d.active = true;
        if (p.freq != d.freq || p.q != d.q)
        {
            designBand(kBandPass, p.freq, 0.0f, p.q, fs_, &d.bp);
            d.freq = p.freq; d.q = p.q;
        }
        const float* key = p.dynKey != 0 ? keyExt : keySelf;
        const bool bandKey = p.dynBand;
        const float atk = 1.0f - std::exp(-1.0f / (0.0015f * fs_));
        const float rel = 1.0f - std::exp(-1.0f / (std::max(p.dynRel, 1.0f) * 0.001f * fs_));
        float e = d.env;
        for (int i = 0; i < m; ++i)
        {
            const float a = std::fabs(bandKey ? tick(d.bp, d.st, key[i]) : key[i]);
            e += (a > e ? atk : rel) * (a - e);
        }
        if (!(e > 1.0e-20f)) e = 0.0f;
        d.env = e;
        // A sine at unity (through the band-pass at its centre, or whole): the mean of |sine| is 2/pi of its peak, so scale
        // back to the peak.
        const float level = 20.0f * std::log10(e * 1.5707963f + 1.0e-9f);
        float x = std::min(std::max((level - p.dynThr) / kDynWindowDb, 0.0f), 1.0f);
        x = x * x * (3.0f - 2.0f * x);
        const float offset = p.dynGain * x;
        bands_[b].setDynOffset(offset);
        dynOffset_[b].store(offset, std::memory_order_relaxed);
        dynAmount_[b].store(x, std::memory_order_relaxed);
        dynLevel_[b].store(level, std::memory_order_relaxed);
    }

    float fs_ = 44100.0f;
    float keyGain_ = 1.0f;
    bool listen_ = false;
    std::atomic<float> scLevelDb_ { -120.0f };
    float scLevelLin_ = 0.0f, scFall_ = 0.9f;
    DynState dyn_[kBands];
    std::atomic<float> dynOffset_[kBands] = {}, dynAmount_[kBands] = {}, dynLevel_[kBands] = {};
    Band bands_[kBands];
    BandParams params_[kBands];
    CurveModel curve_;
    SampleTap tap_;
    bool analyzerOn_ = true;
    float outDb_ = 0.0f;
    float tgtOut_ = 1.0f, outGain_ = 1.0f, gainStep_ = 0.001f;
};

}  // namespace kq

#endif
