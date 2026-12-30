// dsp_test.cpp - checks of the EQ engine (tests the code the plug-in runs). Build: see the Makefile line in README.
// SPDX-License-Identifier: MIT
#include "../src/kontroleq_engine.h"

#include <cstdio>
#include <random>
#include <string>
#include <vector>

static int failures = 0;
static void check(bool ok, const char* what, double a = 0, double b = 0)
{
    std::printf("%-62s %s   (%.3f / %.3f)\n", what, ok ? "ok" : "FAIL", a, b);
    failures += ok ? 0 : 1;
}

constexpr float kFs = 44100.0f;

// Plays a stereo sine through the engine, returns the output level of each channel in dB relative to the input.
static void gainDb(kq::Engine& e, float hz, float amL, float amR, double* dbL, double* dbR, float scHz = 0.0f, float scAmp = 0.0f)
{
    const int n = (int)(kFs * 1.5f), tail = (int)(kFs * 0.5f);
    std::vector<float> l(n), r(n), ol(n), orr(n), sc(n, 0.0f);
    for (int i = 0; i < n; ++i)
    {
        const float s = std::sin(2.0f * kq::kPi * hz * (float)i / kFs);
        l[i] = amL * s; r[i] = amR * s;
        if (scAmp > 0.0f) sc[i] = scAmp * std::sin(2.0f * kq::kPi * scHz * (float)i / kFs);
    }
    e.process(l.data(), r.data(), ol.data(), orr.data(), n, scAmp > 0.0f ? sc.data() : nullptr, scAmp > 0.0f ? sc.data() : nullptr);
    double sl = 0, sr = 0, il = 0, ir = 0;
    for (int i = n - tail; i < n; ++i) { sl += ol[i] * ol[i]; sr += orr[i] * orr[i]; il += l[i] * l[i]; ir += r[i] * r[i]; }
    *dbL = il > 0 ? 10 * std::log10(sl / il + 1e-20) : -200;
    *dbR = ir > 0 ? 10 * std::log10(sr / ir + 1e-20) : -200;
}
static void setup(kq::Engine& e, const kq::BandParams* bands, int count)
{
    e.prepare(kFs);
    for (int b = 0; b < kq::kBands; ++b) e.setBand(b, b < count ? bands[b] : kq::BandParams{});
    e.reset();
}

int main()
{
    // 1. Everything flat: the output is the input
    {
        kq::BandParams p[3];
        p[0].on = true; p[0].type = kq::kLoShelf; p[0].freq = 80;
        p[1].on = true; p[1].type = kq::kBell; p[1].freq = 800;
        p[2].on = true; p[2].type = kq::kHiShelf; p[2].freq = 10000;
        kq::Engine e; setup(e, p, 3);
        std::mt19937 rng(1);
        std::uniform_real_distribution<float> u(-1.0f, 1.0f);
        std::vector<float> l(8192), r(8192), ol(8192), orr(8192);
        for (auto& v : l) v = u(rng);
        for (auto& v : r) v = u(rng);
        e.process(l.data(), r.data(), ol.data(), orr.data(), 8192);
        float worst = 0;
        for (int i = 0; i < 8192; ++i) worst = std::max(worst, std::max(std::fabs(ol[i] - l[i]), std::fabs(orr[i] - r[i])));
        check(worst < 1e-5f, "flat EQ is transparent (max error)", worst, 1e-5);
    }
    // 2. A bell does what the curve says
    {
        kq::BandParams p[1];
        p[0].on = true; p[0].type = kq::kBell; p[0].freq = 1000; p[0].gain = 6; p[0].q = 1.0f;
        kq::Engine e; setup(e, p, 1);
        double l, r;
        gainDb(e, 1000, 0.5f, 0.5f, &l, &r);
        check(std::fabs(l - 6.0) < 0.15 && std::fabs(r - 6.0) < 0.15, "bell +6 dB at 1 kHz: measured gain", l, 6.0);
        const float curve = e.responseDbAt(0, 1000.0f);
        check(std::fabs(curve - 6.0f) < 0.05f, "the displayed curve says +6 dB there", curve, 6.0);
        kq::Engine e2; setup(e2, p, 1);
        gainDb(e2, 4000, 0.5f, 0.5f, &l, &r);
        check(std::fabs(l - e.responseDbAt(0, 4000.0f)) < 0.2, "curve = measurement at 4 kHz", l, e.responseDbAt(0, 4000.0f));
    }
    // 3. Mid / Side routing
    {
        kq::BandParams p[1];
        p[0].on = true; p[0].type = kq::kBell; p[0].freq = 1000; p[0].gain = 8; p[0].q = 1.0f; p[0].mode = kq::kMid;
        kq::Engine e; setup(e, p, 1);
        double l, r;
        gainDb(e, 1000, 0.5f, 0.5f, &l, &r);            // L = R: pure Mid
        check(std::fabs(l - 8.0) < 0.2, "Mid-only band boosts a Mid (L=R) signal", l, 8.0);
        kq::Engine e2; setup(e2, p, 1);
        gainDb(e2, 1000, 0.5f, -0.5f, &l, &r);          // L = -R: pure Side
        check(std::fabs(l) < 0.05, "Mid-only band leaves a Side (L=-R) signal alone", l, 0.0);
        p[0].mode = kq::kSide;
        kq::Engine e3; setup(e3, p, 1);
        gainDb(e3, 1000, 0.5f, -0.5f, &l, &r);
        check(std::fabs(l - 8.0) < 0.2, "Side-only band boosts a Side signal", l, 8.0);
        kq::Engine e4; setup(e4, p, 1);
        gainDb(e4, 1000, 0.5f, 0.5f, &l, &r);
        check(std::fabs(l) < 0.05, "Side-only band leaves a Mid signal alone", l, 0.0);
        check(std::fabs(e4.responseDbAt(1, 1000.0f) - 8.0f) < 0.05f && std::fabs(e4.responseDbAt(0, 1000.0f)) < 0.05f,
              "the curves: Side path +8 dB, Mid path flat");
    }
    // 4. Filter types
    {
        kq::BandParams p[1];
        p[0].on = true; p[0].type = kq::kHP48; p[0].freq = 1000;
        kq::Engine e; setup(e, p, 1);
        double l, r;
        gainDb(e, 100, 0.5f, 0.5f, &l, &r);
        check(l < -70.0, "8th-order high-pass at 1 kHz: 100 Hz is far down", l, -70.0);
        p[0].type = kq::kLP12;
        kq::Engine e2; setup(e2, p, 1);
        gainDb(e2, 10000, 0.5f, 0.5f, &l, &r);
        check(l < -30.0, "2nd-order low-pass at 1 kHz: 10 kHz is down", l, -30.0);
        p[0].type = kq::kNotch; p[0].q = 4.0f;
        kq::Engine e3; setup(e3, p, 1);
        gainDb(e3, 1000, 0.5f, 0.5f, &l, &r);
        check(l < -40.0, "notch kills its centre", l, -40.0);
        p[0].type = kq::kBandPass; p[0].q = 2.0f;
        kq::Engine e4; setup(e4, p, 1);
        gainDb(e4, 1000, 0.5f, 0.5f, &l, &r);
        check(std::fabs(l) < 0.2, "band-pass has unity gain at its centre", l, 0.0);
    }
    // 5. The analyser tells Mid from Side
    {
        kq::Analyzer an;
        an.prepare(kFs);
        std::vector<float> mid(kq::kFftSize), side(kq::kFftSize, 0.0f);
        for (int i = 0; i < kq::kFftSize; ++i) mid[i] = std::sin(2.0f * kq::kPi * 1000.0f * (float)i / kFs);
        for (int k = 0; k < 40; ++k) an.analyse(mid.data(), side.data(), 0.02f, 20.0f);
        int col = 0; float best = -999;
        for (int c = 0; c < kq::kSpecCols; ++c) if (an.dbMid()[c] > best) { best = an.dbMid()[c]; col = c; }
        const float hz = kq::colFreq(col, kq::kSpecCols);
        check(std::fabs(hz - 1000.0f) < 120.0f, "Mid spectrum peaks at the sine's frequency", hz, 1000.0);
        check(best > -6.0f && best < 3.0f, "full-scale sine reads about 0 dB", best, 0.0);
        check(an.dbSide()[col] < -60.0f, "…and the Side spectrum is empty there", an.dbSide()[col], -60.0);
        kq::Analyzer an2;
        an2.prepare(kFs);
        std::vector<float> zero(kq::kFftSize, 0.0f);
        for (int k = 0; k < 40; ++k) an2.analyse(zero.data(), mid.data(), 0.02f, 20.0f);
        check(an2.dbSide()[col] > -6.0f && an2.dbMid()[col] < -60.0f, "a Side-only sine shows in Side, not in Mid", an2.dbSide()[col], an2.dbMid()[col]);
        an.decay(10.0f, 20.0f);
        check(an.atFloor(), "the spectrum falls to the floor in silence");
    }
    // 7. The 24 dB filters: -24 dB one octave out (Butterworth)
    {
        kq::BandParams p[1];
        p[0].on = true; p[0].type = kq::kHP24; p[0].freq = 1000;
        kq::Engine e; setup(e, p, 1);
        double l, r;
        gainDb(e, 500, 0.5f, 0.5f, &l, &r);
        check(std::fabs(l + 24.1) < 0.6, "HP 24 at 1 kHz: -24 dB at 500 Hz", l, -24.1);
        kq::Engine e2; setup(e2, p, 1);
        gainDb(e2, 1000, 0.5f, 0.5f, &l, &r);
        check(std::fabs(l + 3.0) < 0.3, "HP 24: -3 dB at its corner", l, -3.0);
        p[0].type = kq::kLP24; p[0].freq = 2000;
        kq::Engine e3; setup(e3, p, 1);
        gainDb(e3, 4000, 0.5f, 0.5f, &l, &r);
        check(std::fabs(l + 24.1) < 1.0, "LP 24 at 2 kHz: about -24 dB at 4 kHz (bilinear warping)", l, -24.1);
        check(std::fabs(e3.responseDbAt(0, 4000.0f) - l) < 0.3f, "…and the curve agrees", e3.responseDbAt(0, 4000.0f), l);
    }
    // 8. Dynamic EQ
    {
        kq::BandParams p[1];
        p[0].on = true; p[0].type = kq::kBell; p[0].freq = 1000; p[0].gain = 0; p[0].q = 2.0f;
        p[0].dynOn = true; p[0].dynKey = 0; p[0].dynGain = -12.0f; p[0].dynThr = -40.0f; p[0].dynRel = 100.0f;
        double l, r;
        kq::Engine e; setup(e, p, 1);
        gainDb(e, 1000, 0.3f, 0.3f, &l, &r);   // -10 dBFS tone is its own key: well above threshold + 12 dB
        check(std::fabs(l + 12.0) < 0.6, "self key: a loud 1 kHz tone is cut by the dynamic gain", l, -12.0);
        check(std::fabs(e.dynOffsetDb(0) + 12.0f) < 0.3f && e.dynAmount(0) > 0.97f, "the screen sees the offset and the amount", e.dynOffsetDb(0), e.dynAmount(0));
        kq::Engine e2; setup(e2, p, 1);
        gainDb(e2, 1000, 0.003f, 0.003f, &l, &r);   // -50 dBFS: below the threshold
        check(std::fabs(l) < 0.2, "self key: a quiet tone is left alone", l, 0.0);
        kq::Engine e3; setup(e3, p, 1);
        gainDb(e3, 5000, 0.3f, 0.3f, &l, &r);       // loud, but far from the band
        check(std::fabs(l) < 0.3, "frequency-selective key: a loud 5 kHz tone does not trigger the 1 kHz band", l, 0.0);
        p[0].dynOn = false;
        kq::Engine e4; setup(e4, p, 1);
        gainDb(e4, 1000, 0.3f, 0.3f, &l, &r);
        check(std::fabs(l) < 0.05, "dynamics off: nothing happens", l, 0.0);
        // Sidechain input: a quiet programme, a loud key
        p[0].dynOn = true; p[0].dynKey = 1; p[0].dynGain = 9.0f;
        kq::Engine e5; setup(e5, p, 1);
        gainDb(e5, 1000, 0.01f, 0.01f, &l, &r, 1000.0f, 0.5f);
        check(std::fabs(l - 9.0) < 0.6, "sidechain key: the programme is boosted by +9 dB", l, 9.0);
        check(e5.dynLevelDb(0) > -10.0f, "the band's key level is metered", e5.dynLevelDb(0), -10.0);
        kq::Engine e6; setup(e6, p, 1);
        gainDb(e6, 1000, 0.01f, 0.01f, &l, &r);     // the host gives no sidechain
        check(std::fabs(l) < 0.1, "no sidechain connected: no modulation", l, 0.0);
        // A dynamic band the type cannot modulate stays static
        p[0].type = kq::kNotch; p[0].dynKey = 0; p[0].dynGain = 20.0f;
        kq::Engine e7; setup(e7, p, 1);
        check(e7.dynAmount(0) == 0.0f, "a notch is never dynamic", e7.dynAmount(0), 0.0);
    }
    // 9. Note names
    {
        char n[16];
        int cents = 0;
        kq::noteName(kq::noteFromFreq(36.71f, &cents), n, sizeof n);
        check(std::string(n) == "D1" && std::abs(cents) <= 1, "36.71 Hz is D1");
        kq::noteName(kq::noteFromFreq(2.58f, &cents), n, sizeof n);
        check(std::string(n) == "E-3", "2.58 Hz is E-3");
        kq::noteName(kq::noteFromFreq(440.0f), n, sizeof n);
        check(std::string(n) == "A4", "440 Hz is A4");
        kq::noteName(kq::noteFromFreq(261.63f), n, sizeof n);
        check(std::string(n) == "C4", "261.63 Hz is C4");
        kq::noteName(kq::noteFromFreq(466.16f, &cents), n, sizeof n);
        check(std::string(n) == "A#4" && std::abs(cents) <= 1, "466.16 Hz is A#4");
        kq::noteFromFreq(450.0f, &cents);
        check(cents > 30 && cents < 45, "450 Hz is 39 cents above A4", cents, 39);
        check(kq::noteFromFreq(20.0f) == kq::kMidiLow && kq::noteFromFreq(20000.0f) == kq::kMidiHigh, "20 Hz .. 20 kHz span D#0 .. D#10");
        check(kq::noteIsBlack(61) && !kq::noteIsBlack(60) && kq::noteIsBlack(-2), "black and white keys");
    }
    // 8b. The sidechain is one for all the bands that choose it; each band-passes it at its own frequency
    {
        kq::BandParams p[3];
        for (int i = 0; i < 3; ++i)
        {
            p[i].on = true; p[i].type = kq::kBell; p[i].freq = i == 1 ? 4000.0f : 1000.0f; p[i].q = 2.0f; p[i].gain = 0;
            p[i].dynOn = true; p[i].dynKey = i == 2 ? 0 : 1; p[i].dynGain = -10.0f; p[i].dynThr = -20.0f; p[i].dynRel = 100.0f;
        }
        kq::Engine e; setup(e, p, 3);
        const int n = (int)(kFs * 1.5f);
        std::vector<float> l(n, 0.0f), r(n, 0.0f), ol(n), orr(n), key(n);
        for (int i = 0; i < n; ++i) key[i] = 0.5f * std::sin(2.0f * kq::kPi * 1000.0f * (float)i / kFs);   // the host's key: a loud 1 kHz
        e.process(l.data(), r.data(), ol.data(), orr.data(), n, key.data(), key.data());
        check(e.dynAmount(0) > 0.97f, "sidechain key at 1 kHz: the 1 kHz band acts", e.dynAmount(0), 1.0);
        check(e.dynAmount(1) < 0.01f, "…the 4 kHz band, band-passed, does not", e.dynAmount(1), 0.0);
        check(e.dynAmount(2) == 0.0f, "…and a band on Self ignores it (silent input)", e.dynAmount(2), 0.0);
        // The same key taken whole: the 4 kHz band now hears the 1 kHz key
        p[1].dynBand = false;
        kq::Engine e2; setup(e2, p, 3);
        e2.process(l.data(), r.data(), ol.data(), orr.data(), n, key.data(), key.data());
        check(e2.dynAmount(1) > 0.97f, "key taken whole: the 4 kHz band hears it too", e2.dynAmount(1), 1.0);
    }
    // 8c. Down to -60 dB
    {
        kq::BandParams p[1];
        p[0].on = true; p[0].type = kq::kBell; p[0].freq = 1000; p[0].gain = -60.0f; p[0].q = 1.0f;
        kq::Engine e; setup(e, p, 1);
        double l, r;
        gainDb(e, 1000, 0.5f, 0.5f, &l, &r);
        check(std::fabs(l + 60.0) < 1.5, "a bell at -60 dB takes 60 dB off at its centre", l, -60.0);
        check(std::fabs(e.responseDbAt(0, 1000.0f) + 60.0f) < 0.05f, "the displayed curve says -60 dB", e.responseDbAt(0, 1000.0f), -60.0);
        p[0].type = kq::kLoShelf; p[0].freq = 500; p[0].q = 0.7071f;
        kq::Engine e2; setup(e2, p, 1);
        gainDb(e2, 50, 0.5f, 0.5f, &l, &r);
        check(l < -57.0, "a low shelf at -60 dB: the bass is far down", l, -60.0);
        // the dynamics take a point down to -60 as well, and no further
        p[0].type = kq::kBell; p[0].freq = 1000; p[0].q = 1.0f; p[0].gain = -20.0f;
        p[0].dynOn = true; p[0].dynKey = 0; p[0].dynGain = -60.0f; p[0].dynThr = -40.0f; p[0].dynRel = 100.0f;
        kq::Engine e3; setup(e3, p, 1);
        gainDb(e3, 1000, 0.3f, 0.3f, &l, &r);   // a loud 1 kHz is its own key: -20 + -60 asked, -60 given
        check(std::fabs(l + 60.0) < 2.0, "dynamics take a -20 dB point to -60 dB, and stop there", l, -60.0);
    }
    // 8d. The key: a gain on it, and listening to it
    {
        kq::BandParams p[1];
        p[0].on = true; p[0].type = kq::kBell; p[0].freq = 1000; p[0].q = 1.0f; p[0].gain = 0;
        p[0].dynOn = true; p[0].dynKey = 1; p[0].dynBand = false; p[0].dynGain = -10.0f; p[0].dynThr = -20.0f; p[0].dynRel = 100.0f;
        const int n = (int)(kFs * 1.0f);
        std::vector<float> l(n, 0.0f), r(n, 0.0f), ol(n), orr(n), key(n);
        for (int i = 0; i < n; ++i) key[i] = 0.05f * std::sin(2.0f * kq::kPi * 1000.0f * (float)i / kFs);   // -26 dBFS: under the threshold
        kq::Engine e; setup(e, p, 1);
        e.process(l.data(), r.data(), ol.data(), orr.data(), n, key.data(), key.data());
        check(e.dynAmount(0) < 0.01f, "a quiet key (-26 dBFS) is under the threshold", e.dynAmount(0), 0.0);
        check(std::fabs(e.sidechainLevelDb() + 26.0f) < 1.5f, "the key's own level is metered (about -26 dB)", e.sidechainLevelDb(), -26.0);
        kq::Engine e2; setup(e2, p, 1);
        e2.setKey(18.0f, false);                      // +18 dB on the key: -8 dBFS, over the window
        e2.process(l.data(), r.data(), ol.data(), orr.data(), n, key.data(), key.data());
        check(e2.dynAmount(0) > 0.97f, "+18 dB of key gain brings it over the threshold", e2.dynAmount(0), 1.0);
        check(std::fabs(e2.sidechainLevelDb() + 8.0f) < 1.5f, "…and the meter follows (about -8 dB)", e2.sidechainLevelDb(), -8.0);
        kq::Engine e3; setup(e3, p, 1);
        e3.setKey(0.0f, true);                        // listen: the output is the key
        e3.process(l.data(), r.data(), ol.data(), orr.data(), n, key.data(), key.data());
        double d = 0; for (int i = n / 2; i < n; ++i) d = std::max(d, (double)std::fabs(ol[i] - key[i]));
        check(d < 1e-5, "listen: the output is the key, in the middle", d, 0.0);
    }
    // 6. Random settings never blow up
    {
        std::mt19937 rng(7);
        std::uniform_real_distribution<float> u(0.0f, 1.0f);
        kq::Engine e;
        e.prepare(kFs);
        std::vector<float> l(512), r(512), ol(512), orr(512);
        bool sane = true;
        for (int round = 0; round < 300 && sane; ++round)
        {
            for (int b = 0; b < kq::kBands; ++b)
            {
                kq::BandParams p;
                p.on = u(rng) > 0.3f; p.type = (int)(u(rng) * kq::kNumTypes) % kq::kNumTypes; p.mode = (int)(u(rng) * 3) % 3;
                p.freq = kq::freqFromNorm(u(rng)); p.gain = kq::kGainMin + u(rng) * (kq::kGainMax - kq::kGainMin); p.q = kq::qFromNorm(u(rng));
                p.dynOn = u(rng) > 0.5f; p.dynKey = (int)(u(rng) * 2); p.dynBand = u(rng) > 0.5f; p.dynGain = -60.0f + u(rng) * 90.0f; p.dynThr = -60.0f * u(rng); p.dynRel = 10.0f + 990.0f * u(rng);
                e.setBand(b, p);
            }
            for (auto& v : l) v = (u(rng) - 0.5f) * 2.0f;
            for (auto& v : r) v = (u(rng) - 0.5f) * 2.0f;
            e.process(l.data(), r.data(), ol.data(), orr.data(), 512, round % 2 ? l.data() : nullptr, nullptr);
            for (int i = 0; i < 512; ++i) if (!std::isfinite(ol[i]) || !std::isfinite(orr[i]) || std::fabs(ol[i]) > 1e4f) sane = false;
        }
        check(sane, "300 rounds of random bands: output stays finite and bounded");
    }
    std::printf(failures ? "%d FAILED\n" : "all tests passed\n", failures);
    return failures ? 1 : 0;
}
