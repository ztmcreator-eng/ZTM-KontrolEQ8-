// render.cpp - loads the built .clap like Melodee would, plays a music-like stereo signal through it in real time,
// drives its screen (encoder, + / -, SHIFT, K1-K3) and writes what the MPC would show as PNG files. Also checks the
// screen's behaviour and prints how many redraws the plug-in asked for and how long a draw takes.
//
//   render PLUGIN.clap OUT_DIR
//
// SPDX-License-Identifier: MIT
#include <clap/clap.h>
#include "../src/sample_screen.h"
#include "../src/sample_sidechain.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dlfcn.h>
#include <random>
#include <string>
#include <thread>
#include <vector>

// ---- PNG (stored deflate: no zlib needed) --------------------------------------------------------------------
static uint32_t crcTable[256];
static uint32_t crc32(const uint8_t* d, size_t n, uint32_t c = 0xFFFFFFFFu)
{
    if (!crcTable[1]) for (uint32_t i = 0; i < 256; ++i) { uint32_t v = i; for (int k = 0; k < 8; ++k) v = v & 1 ? 0xEDB88320u ^ (v >> 1) : v >> 1; crcTable[i] = v; }
    for (size_t i = 0; i < n; ++i) c = crcTable[(c ^ d[i]) & 255] ^ (c >> 8);
    return c;
}
static void be32(std::vector<uint8_t>& v, uint32_t x) { for (int s = 24; s >= 0; s -= 8) v.push_back((uint8_t)(x >> s)); }
static void chunk(std::vector<uint8_t>& out, const char* type, const std::vector<uint8_t>& data)
{
    be32(out, (uint32_t)data.size());
    std::vector<uint8_t> body(type, type + 4);
    body.insert(body.end(), data.begin(), data.end());
    out.insert(out.end(), body.begin(), body.end());
    be32(out, crc32(body.data(), body.size()) ^ 0xFFFFFFFFu);
}
static void writePng(const std::string& path, const uint32_t* px, int w, int h, int stride, int zoom)
{
    const int W = w * zoom, H = h * zoom;
    std::vector<uint8_t> raw;
    for (int y = 0; y < H; ++y)
    {
        raw.push_back(0);
        for (int x = 0; x < W; ++x) { const uint32_t c = px[(y / zoom) * stride + x / zoom]; raw.push_back((uint8_t)(c >> 16)); raw.push_back((uint8_t)(c >> 8)); raw.push_back((uint8_t)c); }
    }
    std::vector<uint8_t> z = { 0x78, 0x01 };
    uint32_t a = 1, b = 0;
    for (uint8_t v : raw) { a = (a + v) % 65521; b = (b + a) % 65521; }
    for (size_t at = 0; at < raw.size(); at += 65535)
    {
        const size_t n = std::min<size_t>(65535, raw.size() - at);
        z.push_back(at + n >= raw.size() ? 1 : 0);
        z.push_back((uint8_t)n); z.push_back((uint8_t)(n >> 8)); z.push_back((uint8_t)~n); z.push_back((uint8_t)(~n >> 8));
        z.insert(z.end(), raw.begin() + (long)at, raw.begin() + (long)(at + n));
    }
    be32(z, (b << 16) | a);
    std::vector<uint8_t> png = { 0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A }, ihdr;
    be32(ihdr, (uint32_t)W); be32(ihdr, (uint32_t)H);
    ihdr.insert(ihdr.end(), { 8, 2, 0, 0, 0 });
    chunk(png, "IHDR", ihdr); chunk(png, "IDAT", z); chunk(png, "IEND", {});
    FILE* f = std::fopen(path.c_str(), "wb");
    if (f) { std::fwrite(png.data(), 1, png.size(), f); std::fclose(f); }
}

// ---- A host ---------------------------------------------------------------------------------------------------
static std::atomic<int> g_redraws { 0 };
static void hostRedraw(const void*, uint32_t) { g_redraws.fetch_add(1); }
static const sample_screen_host_t g_screenHost = { hostRedraw, nullptr };
static void hostRescan(const clap_host_t*, clap_param_rescan_flags) {}
static void hostClear(const clap_host_t*, clap_id, clap_param_clear_flags) {}
static void hostRequestFlush(const clap_host_t*) {}
static const clap_host_params_t g_hostParams = { hostRescan, hostClear, hostRequestFlush };
// A patched Melodee's sidechain extension: the KEY the plug-in last asked its effect slot to have
static std::atomic<int> g_keyAsked { -1 }, g_keyCalls { 0 };
static void hostSetKey(const void*, uint32_t key) { g_keyAsked = (int)key; g_keyCalls.fetch_add(1); }
static const sample_sidechain_host g_scHost = { hostSetKey };
static bool g_patchedHost = true;   // false: a stock Melodee, which takes no KEY from a plug-in
static const void* hostExt(const clap_host_t*, const char* id)
{
    if (g_patchedHost && !std::strcmp(id, SAMPLE_SIDECHAIN_CLAP_HOST)) return &g_scHost;
    if (!std::strcmp(id, SAMPLE_SCREEN_CLAP_HOST)) return &g_screenHost;
    if (!std::strcmp(id, CLAP_EXT_PARAMS)) return &g_hostParams;
    return nullptr;
}
static void hostNop(const clap_host_t*) {}
static clap_host_t g_host = { CLAP_VERSION_INIT, nullptr, "render", "ZTM", "", "1", hostExt, hostNop, hostNop, hostNop };

// ---- Parameter ids, as in the plug-in ---------------------------------------------------------------------------
static clap_id pid(int band, int off) { return (clap_id)(band * 6 + off); }   // On, Type, Mode, Freq, Gain, Q
static clap_id did(int band, int off) { return (clap_id)(51 + band * 6 + off); } // Dynamic, source, key band, Dyn gain, Threshold, Release
enum { On, Type, Mode, Freq, Gain, Q };
enum { DOn, DKey, DBand, DGain, DThr, DRel };
enum { TLoShelf = 3, TBell = 4, THP48 = 0 };   // Type knob values
static double fnorm(double hz) { return std::log(hz / 20.0) / std::log(1000.0); }
static double qnorm(double q)
{
    const double qmin = 0.1, qmid = 0.70710678, qmax = 18.0;
    return q <= qmid ? 0.5 * std::log(q / qmin) / std::log(qmid / qmin) : 0.5 + 0.5 * std::log(q / qmid) / std::log(qmax / qmid);
}

// ---- Signal: kick, bass, a detuned (wide) pad, wide hats and a little pink-ish noise ----------------------------
struct Music
{
    double t = 0;
    std::mt19937 rng { 5 };
    float b0[2] = {}, b1[2] = {}, b2[2] = {}, hp[2] = {};
    float nz(int c)
    {
        std::uniform_real_distribution<float> u(-1.0f, 1.0f);
        const float w = u(rng);
        b0[c] = 0.99765f * b0[c] + w * 0.0990460f; b1[c] = 0.96300f * b1[c] + w * 0.2965164f; b2[c] = 0.57000f * b2[c] + w * 1.0526913f;
        return (b0[c] + b1[c] + b2[c] + w * 0.1848f) * 0.2f;
    }
    void block(float* l, float* r, int n, double fs)
    {
        for (int i = 0; i < n; ++i, t += 1.0 / fs)
        {
            const double beat = std::fmod(t, 0.5), hat = std::fmod(t + 0.25, 0.5);
            const double kick = std::sin(2 * M_PI * (50.0 * beat + 60.0 * (1.0 - std::exp(-beat * 40.0)) / 40.0)) * std::exp(-beat * 9.0) * 0.55;
            double bass = 0;
            for (int h = 1; h <= 6; ++h) bass += std::sin(2 * M_PI * 55.0 * h * t) / h;
            bass *= 0.16 * (0.6 + 0.4 * std::sin(2 * M_PI * 0.5 * t));
            double padL = 0, padR = 0;
            const double chord[3] = { 220.0, 261.63, 329.63 };
            for (double f0 : chord)
                for (int h = 1; h <= 10; ++h) { padL += std::sin(2 * M_PI * f0 * 1.003 * h * t) / (h * 1.3); padR += std::sin(2 * M_PI * f0 * 0.997 * h * t + 1.1) / (h * 1.3); }
            padL *= 0.05; padR *= 0.05;
            const float envh = (float)std::exp(-hat * 38.0);
            float hh[2];
            for (int c = 0; c < 2; ++c) { const float w = nz(c) * 3.0f; hh[c] = (w - hp[c]) * envh * 0.5f; hp[c] += 0.35f * (w - hp[c]); }
            l[i] = (float)(kick + bass + padL) + hh[0] + 0.05f * nz(0);
            r[i] = (float)(kick + bass + padR) + hh[1] + 0.05f * nz(1);
        }
    }
};

// ---- Run --------------------------------------------------------------------------------------------------------
struct Scene
{
    const clap_plugin_t* plugin = nullptr;
    const sample_screen_t* screen = nullptr;
    std::vector<clap_event_param_value_t> pending;
    Music music;
    double fs = 44100.0;
    int scPorts = 1;                // input ports the host gives: 1 only the main one, 2 the main one and the sidechain
    bool scConstant = false;        // the sidechain port flagged silent and constant (a host with no key set)
    double scAmp = 0.0, scHz = 900.0, scPhase = 0.0;   // the key: a tone
    int pots[3] = { -1, -1, -1 };
    uint8_t live[3] = { 1, 1, 1 };
    int failures = 0;

    void setParam(clap_id id, double v)
    {
        clap_event_param_value_t e {};
        e.header.size = sizeof e; e.header.type = CLAP_EVENT_PARAM_VALUE; e.header.space_id = CLAP_CORE_EVENT_SPACE_ID;
        e.param_id = id; e.value = v; e.note_id = -1; e.port_index = -1; e.channel = -1; e.key = -1;
        pending.push_back(e);
    }
    static uint32_t evSize(const clap_input_events_t* l) { return static_cast<const Scene*>(l->ctx)->pending.size(); }
    static const clap_event_header_t* evGet(const clap_input_events_t* l, uint32_t i) { return &static_cast<const Scene*>(l->ctx)->pending[i].header; }

    // Plays `seconds` of audio in real time (the plug-in's analyser thread works on the wall clock).
    void play(double seconds)
    {
        const int block = 256;
        std::vector<float> l(block), r(block), sc(block);
        float* scs[2] = { sc.data(), sc.data() };
        float* ins[2] = { l.data(), r.data() };
        float* outs[2] = { new float[block], new float[block] };
        clap_audio_buffer_t in[2] = {}, out {};
        in[0].channel_count = out.channel_count = 2; in[0].data32 = ins; out.data32 = outs;
        in[1].channel_count = 2; in[1].data32 = scs;
        in[1].constant_mask = scConstant ? 3u : 0u;
        const auto start = std::chrono::steady_clock::now();
        for (long n = 0; n < (long)(seconds * fs / block); ++n)
        {
            music.block(l.data(), r.data(), block, fs);
            for (int i = 0; i < block; ++i) { sc[i] = scConstant ? 0.0f : (float)(scAmp * std::sin(scPhase)); scPhase += 2 * M_PI * scHz / fs; }
            clap_input_events_t ev { this, evSize, evGet };
            clap_process_t p {};
            p.frames_count = block; p.audio_inputs = in; p.audio_inputs_count = (uint32_t)scPorts; p.audio_outputs = &out; p.audio_outputs_count = 1; p.in_events = &ev;
            plugin->process(plugin, &p);
            pending.clear();
            std::this_thread::sleep_until(start + std::chrono::duration<double>((double)(n + 1) * block / fs));
        }
        delete[] outs[0]; delete[] outs[1];
    }

    std::vector<uint32_t> px;
    double lastDrawMicros = 0, totalDrawMicros = 0; int draws = 0;
    bool draw(int w, int h, uint32_t area, bool shift, bool all, const std::string& png)
    {
        px.assign((size_t)w * (size_t)h, 0);
        sample_screen_frame_t f {};
        f.pixels = px.data(); f.width = (uint32_t)w; f.height = (uint32_t)h; f.stride = (uint32_t)w; f.area = area;
        f.redraw_all = all; f.colour = 0x3090ff; f.shift = shift; f.playing = 1;
        for (int k = 0; k < 3; ++k) { f.pots[k] = (int16_t)pots[k]; f.pots_live[k] = live[k]; }
        const auto t0 = std::chrono::steady_clock::now();
        const bool drew = screen->draw(plugin, &f);
        lastDrawMicros = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
        if (drew) { totalDrawMicros += lastDrawMicros; ++draws; }
        if (!png.empty() && drew) writePng(png, px.data(), w, h, w, 3);
        return drew;
    }
    void input(uint32_t kind, int value, bool shift = false) { sample_screen_input_t i { kind, value, shift ? 1u : 0u }; screen->input(plugin, &i); }
    void expectControls(const char* what, uint32_t a, uint32_t b, uint32_t c)
    {
        uint32_t ids[3];
        screen->controls(plugin, ids);
        const bool ok = ids[0] == a && ids[1] == b && ids[2] == c;
        std::printf("%-44s K1=%u K2=%u K3=%u  %s\n", what, ids[0], ids[1], ids[2], ok ? "ok" : "FAIL");
        failures += ok ? 0 : 1;
    }
};

int main(int argc, char** argv)
{
    if (argc < 3) { std::printf("usage: render PLUGIN.clap OUT_DIR\n"); return 2; }
    void* lib = dlopen(argv[1], RTLD_NOW | RTLD_LOCAL);
    if (!lib) { std::printf("dlopen: %s\n", dlerror()); return 2; }
    auto* entry = static_cast<const clap_plugin_entry_t*>(dlsym(lib, "clap_entry"));
    if (!entry || !entry->init(argv[1])) { std::printf("no clap_entry\n"); return 2; }
    auto* factory = static_cast<const clap_plugin_factory_t*>(entry->get_factory(CLAP_PLUGIN_FACTORY_ID));
    const clap_plugin_descriptor_t* desc = factory->get_plugin_descriptor(factory, 0);
    std::printf("plug-in: %s %s (%s)\n", desc->name, desc->version, desc->id);
    Scene sc;
    sc.plugin = factory->create_plugin(factory, &g_host, desc->id);
    if (!sc.plugin || !sc.plugin->init(sc.plugin)) { std::printf("create/init failed\n"); return 2; }
    sc.plugin->activate(sc.plugin, 44100.0, 64, 4096);
    sc.plugin->start_processing(sc.plugin);
    sc.screen = static_cast<const sample_screen_t*>(sc.plugin->get_extension(sc.plugin, SAMPLE_SCREEN_CLAP));
    if (!sc.screen) { std::printf("no screen\n"); return 2; }
    const std::string out = argv[2];
    const auto params = static_cast<const clap_plugin_params_t*>(sc.plugin->get_extension(sc.plugin, CLAP_EXT_PARAMS));
    std::printf("parameters: %u\n", params->count(sc.plugin));
    const auto ports = static_cast<const clap_plugin_audio_ports_t*>(sc.plugin->get_extension(sc.plugin, CLAP_EXT_AUDIO_PORTS));
    std::printf("audio inputs: %u, outputs: %u\n", ports->count(sc.plugin, true), ports->count(sc.plugin, false));
    if (params->count(sc.plugin) != 102) { std::printf("FAIL: expected 102 parameters\n"); ++sc.failures; }
    if (ports->count(sc.plugin, true) != 2 || ports->count(sc.plugin, false) != 1) { std::printf("FAIL: expected 2 inputs (main + sidechain) and 1 output\n"); ++sc.failures; }

    // 0. A single row of cards before Melodee's SIDECHAIN row: one remote-controls page, no parameter in a module
    {
        const auto remote = static_cast<const clap_plugin_remote_controls_t*>(sc.plugin->get_extension(sc.plugin, CLAP_EXT_REMOTE_CONTROLS));
        clap_remote_controls_page_t page {};
        int modules = 0;
        for (uint32_t i = 0; i < params->count(sc.plugin); ++i) { clap_param_info_t info {}; params->get_info(sc.plugin, i, &info); modules += info.module[0] != 0; }
        const bool ok = remote && remote->count(sc.plugin) == 1 && remote->get(sc.plugin, 0, &page) && modules == 0;
        std::printf("one row before Melodee's SIDECHAIN row: %s\n", ok ? "ok" : "FAIL");
        sc.failures += ok ? 0 : 1;
    }

    // 0b. A stock Melodee: K1 of the SIDECHAIN page is free (it would do nothing), K2 and K3 still work
    {
        g_patchedHost = false;
        Scene stock;
        stock.plugin = factory->create_plugin(factory, &g_host, desc->id);
        stock.plugin->init(stock.plugin);
        stock.plugin->activate(stock.plugin, 44100.0, 64, 4096);
        stock.screen = sc.screen;
        stock.input(SAMPLE_SCREEN_WHEEL, 4);
        stock.expectControls("stock host: page SIDECHAIN", SAMPLE_SCREEN_NO_CONTROL, 100, 101);
        stock.draw(320, 218, SAMPLE_SCREEN_PAGE, false, true, out + "/s0_stock_key_page.png");
        stock.draw(320, 144, SAMPLE_SCREEN_STRIP, false, true, out + "/s0_stock_key_strip.png");
        sc.failures += stock.failures;
        stock.plugin->deactivate(stock.plugin);
        stock.plugin->destroy(stock.plugin);
        g_patchedHost = true;
    }

    // 1. The first screen, default settings. The encoder turned three times picks point 4.
    sc.draw(320, 218, SAMPLE_SCREEN_PAGE, false, true, "");
    sc.expectControls("point 1, page EQ", pid(0, Freq), pid(0, Gain), pid(0, Q));
    sc.input(SAMPLE_SCREEN_STEP, 3);
    sc.expectControls("+ x3: point 4, page EQ", pid(3, Freq), pid(3, Gain), pid(3, Q));
    g_redraws = 0;
    sc.play(2.2);
    const int redrawsPerSec = (int)(g_redraws.load() / 2.2);
    std::printf("redraw requests while playing: %d per second\n", redrawsPerSec);
    if (redrawsPerSec < 20) { std::printf("FAIL: too few redraws\n"); ++sc.failures; }
    sc.pots[0] = 64; sc.pots[1] = 30; sc.pots[2] = 90; sc.live[1] = 0;
    sc.draw(320, 218, SAMPLE_SCREEN_PAGE, false, true, out + "/1_default.png");

    // 2. The user shapes the sound with the knobs (events, as the host sends them for K1-K3).
    sc.setParam(pid(0, Gain), 5.0);  sc.setParam(pid(0, Freq), fnorm(70));
    sc.setParam(pid(3, Gain), -4.0); sc.setParam(pid(3, Freq), fnorm(900)); sc.setParam(pid(3, Q), qnorm(1.3));
    sc.setParam(pid(5, Gain), 3.5);  sc.setParam(pid(5, Freq), fnorm(3800));
    sc.setParam(pid(7, Gain), 5.0);  sc.setParam(pid(7, Freq), fnorm(11000));
    sc.live[1] = 1;
    sc.play(2.0);
    sc.draw(320, 218, SAMPLE_SCREEN_PAGE, false, false, out + "/2_shaped.png");

    // 3. Mid/Side: point 2 on, a Side-only bell; point 3 on, a Mid-only dip.
    sc.setParam(pid(1, On), 1);  sc.setParam(pid(1, Mode), 2); sc.setParam(pid(1, Gain), 6.0);  sc.setParam(pid(1, Freq), fnorm(200));
    sc.setParam(pid(2, On), 1);  sc.setParam(pid(2, Mode), 1); sc.setParam(pid(2, Gain), -5.0); sc.setParam(pid(2, Freq), fnorm(420)); sc.setParam(pid(2, Q), qnorm(1.8));
    sc.setParam(pid(4, On), 1);  sc.setParam(pid(4, Type), 3); sc.setParam(pid(4, Gain), 4.5);  sc.setParam(pid(4, Freq), fnorm(1900)); sc.setParam(pid(4, Q), qnorm(2.2));
    sc.play(2.0);
    sc.draw(320, 218, SAMPLE_SCREEN_PAGE, false, false, out + "/3_midside.png");

    // 4. SHIFT held: the FILTER page. The encoder walks the five pages, its push goes to the next one.
    sc.input(SAMPLE_SCREEN_STEP, -2);   // point 2
    sc.expectControls("- x2: point 2, page EQ", pid(1, Freq), pid(1, Gain), pid(1, Q));
    sc.input(SAMPLE_SCREEN_WHEEL, 0, true);   // an input with SHIFT held
    sc.play(0.3);
    sc.draw(320, 218, SAMPLE_SCREEN_PAGE, true, false, out + "/4_filter_page.png");
    sc.expectControls("point 2, SHIFT held: page FILTER", pid(1, On), pid(1, Type), pid(1, Mode));
    sc.draw(320, 218, SAMPLE_SCREEN_PAGE, false, false, "");   // SHIFT released
    sc.input(SAMPLE_SCREEN_WHEEL, 1);
    sc.expectControls("encoder +1: page FILTER", pid(1, On), pid(1, Type), pid(1, Mode));
    sc.input(SAMPLE_SCREEN_WHEEL, 1);
    sc.expectControls("encoder +1: page DYNAMIC 1", did(1, DOn), did(1, DKey), did(1, DBand));
    sc.input(SAMPLE_SCREEN_WHEEL, 1);
    sc.expectControls("encoder +1: page DYNAMIC 2", did(1, DGain), did(1, DThr), did(1, DRel));
    sc.input(SAMPLE_SCREEN_WHEEL, 1);
    sc.expectControls("encoder +1: page SIDECHAIN", 99, 100, 101);
    sc.input(SAMPLE_SCREEN_WHEEL, 1);
    sc.expectControls("encoder +1: page OUT", 48, 49, 50);
    sc.play(0.4);
    sc.draw(320, 218, SAMPLE_SCREEN_PAGE, false, false, out + "/5_out_page.png");
    sc.input(SAMPLE_SCREEN_PUSH, 0);
    sc.expectControls("push: next page, back to EQ", pid(1, Freq), pid(1, Gain), pid(1, Q));
    sc.input(SAMPLE_SCREEN_PUSH, 0);
    sc.expectControls("push: page FILTER", pid(1, On), pid(1, Type), pid(1, Mode));
    sc.input(SAMPLE_SCREEN_WHEEL, -1);
    sc.expectControls("encoder -1: page EQ", pid(1, Freq), pid(1, Gain), pid(1, Q));
    sc.input(SAMPLE_SCREEN_WHEEL, -1);
    sc.expectControls("encoder -1: page OUT (wraps)", 48, 49, 50);
    sc.input(SAMPLE_SCREEN_WHEEL, 1);   // back to page EQ

    // 4b. Dynamic EQ on point 4 (the bell at 900 Hz), its key the sidechain. First the host has no key set: the input is
    // flagged silent and constant.
    sc.input(SAMPLE_SCREEN_STEP, 2);    // point 4
    sc.setParam(did(3, DOn), 1); sc.setParam(did(3, DKey), 1);
    sc.setParam(did(3, DGain), -12.0); sc.setParam(did(3, DThr), -35.0); sc.setParam(did(3, DRel), 0.45);
    sc.input(SAMPLE_SCREEN_WHEEL, 2);
    sc.scPorts = 2; sc.scConstant = true;
    sc.play(2.0);
    sc.expectControls("encoder +2: point 4, page DYNAMIC 1", did(3, DOn), did(3, DKey), did(3, DBand));
    sc.draw(320, 218, SAMPLE_SCREEN_PAGE, false, false, out + "/d1_no_key.png");
    // ... then the host plays a key into it: a 900 Hz tone at -6 dBFS pulls the point down
    sc.scConstant = false; sc.scAmp = 0.5; sc.scHz = 900.0;
    sc.play(1.6);
    sc.draw(320, 218, SAMPLE_SCREEN_PAGE, false, false, out + "/d2_dynamic_page1.png");
    sc.input(SAMPLE_SCREEN_WHEEL, 1);
    sc.expectControls("encoder +1: page DYNAMIC 2", did(3, DGain), did(3, DThr), did(3, DRel));
    sc.play(0.3);
    sc.draw(320, 218, SAMPLE_SCREEN_PAGE, false, false, out + "/d3_dynamic_page2.png");
    sc.input(SAMPLE_SCREEN_WHEEL, 3);   // SIDECHAIN, OUT, EQ
    sc.play(0.3);
    sc.draw(320, 218, SAMPLE_SCREEN_PAGE, false, false, out + "/d4_dynamic_on_eq_page.png");
    // the key stops: the point returns to its set gain
    sc.scAmp = 0.0;
    sc.play(1.6);
    sc.draw(320, 218, SAMPLE_SCREEN_PAGE, false, false, out + "/d5_key_released.png");
    sc.scAmp = 0.5;
    // Point 6 (3.8 kHz) listens to the same sidechain: band-passed at its own frequency it does not hear the 900 Hz key...
    sc.setParam(did(5, DOn), 1); sc.setParam(did(5, DKey), 1); sc.setParam(did(5, DBand), 1);   // Band
    sc.setParam(did(5, DGain), 8.0); sc.setParam(did(5, DThr), -40.0);
    sc.input(SAMPLE_SCREEN_STEP, 2);    // point 6
    sc.input(SAMPLE_SCREEN_WHEEL, 2);   // DYNAMIC 1
    sc.play(1.4);
    sc.expectControls("point 6: source and key band free", did(5, DOn), did(5, DKey), did(5, DBand));
    sc.draw(320, 218, SAMPLE_SCREEN_PAGE, false, false, out + "/d6_key_band.png");
    // ... taken whole it does
    sc.setParam(did(5, DBand), 2);   // Wide
    sc.play(1.4);
    sc.draw(320, 218, SAMPLE_SCREEN_PAGE, false, false, out + "/d7_key_wide.png");
    sc.setParam(did(5, DOn), 0);
    sc.play(0.3);
    sc.input(SAMPLE_SCREEN_STEP, -2);   // point 4
    sc.input(SAMPLE_SCREEN_WHEEL, -2);  // EQ

    // 4d. The KEY, picked on the plug-in's own SIDECHAIN page: the host is told only once the user sets it
    if (g_keyCalls != 0) { std::printf("FAIL: the host was told a KEY before any was set\n"); ++sc.failures; }
    sc.input(SAMPLE_SCREEN_WHEEL, 4);   // SIDECHAIN
    sc.setParam(99, 3.0); sc.setParam(100, 6.0);   // KEY Track 3, +6 dB on it
    sc.play(0.4);
    {
        const bool ok = g_keyAsked == 3;
        std::printf("%-48s host asked for KEY %d  %s\n", "KEY = Track 3 on the plug-in's page", g_keyAsked.load(), ok ? "ok" : "FAIL");
        sc.failures += ok ? 0 : 1;
    }
    sc.draw(320, 218, SAMPLE_SCREEN_PAGE, false, false, out + "/s1_key_page.png");
    sc.setParam(99, 18.0); sc.play(0.3);
    { const bool ok = g_keyAsked == 18; std::printf("%-48s host asked for KEY %d  %s\n", "KEY = Bus B", g_keyAsked.load(), ok ? "ok" : "FAIL"); sc.failures += ok ? 0 : 1; }
    sc.setParam(99, 0.0); sc.play(0.3);
    { const bool ok = g_keyAsked == 0; std::printf("%-48s host asked for KEY %d  %s\n", "KEY = Off", g_keyAsked.load(), ok ? "ok" : "FAIL"); sc.failures += ok ? 0 : 1; }
    sc.setParam(100, 0.0);
    sc.input(SAMPLE_SCREEN_WHEEL, 2);   // OUT, EQ
    sc.play(0.2);

    // 4c. Down to -60 dB: the dB window of the plot opens by itself
    sc.setParam(pid(4, Gain), -60.0); sc.setParam(pid(2, Gain), -45.0);
    sc.play(1.2);
    sc.draw(320, 218, SAMPLE_SCREEN_PAGE, false, false, out + "/w1_minus60.png");
    sc.setParam(pid(4, Gain), 4.5); sc.setParam(pid(2, Gain), -5.0);
    sc.play(0.5);

    // 5. A point without gain (high-pass): K2 has nothing to turn.
    sc.input(SAMPLE_SCREEN_STEP, -3);   // point 1
    sc.expectControls("- x3: point 1", pid(0, Freq), pid(0, Gain), pid(0, Q));
    sc.input(SAMPLE_SCREEN_STEP, -1);   // wraps to point 8
    sc.expectControls("- : point 8 (wraps)", pid(7, Freq), pid(7, Gain), pid(7, Q));
    sc.input(SAMPLE_SCREEN_STEP, 1);    // point 1 again
    sc.setParam(pid(0, Type), THP48); sc.play(0.1);
    sc.expectControls("point 1 is a HP: K2 free", pid(0, Freq), SAMPLE_SCREEN_NO_CONTROL, pid(0, Q));
    sc.input(SAMPLE_SCREEN_WHEEL, 2);
    sc.expectControls("a HP cannot be dynamic: DYNAMIC 1 is free", SAMPLE_SCREEN_NO_CONTROL, SAMPLE_SCREEN_NO_CONTROL, SAMPLE_SCREEN_NO_CONTROL);
    sc.input(SAMPLE_SCREEN_WHEEL, -2);
    sc.setParam(pid(0, Type), TLoShelf); sc.play(0.1);

    // 5b. The keyboard: point 1 on D1 (36.71 Hz), points 2 and 3 on A4 (one a little sharp), point 8 on F#9
    sc.setParam(pid(0, Freq), fnorm(36.71));
    sc.setParam(pid(1, Freq), fnorm(440.0 * 1.012));
    sc.setParam(pid(2, Freq), fnorm(440.0));
    sc.setParam(pid(7, Freq), fnorm(11840.0));
    sc.input(SAMPLE_SCREEN_STEP, 1);   // point 2: its label carries the cents
    sc.play(1.0);
    sc.draw(320, 218, SAMPLE_SCREEN_PAGE, false, false, out + "/k1_keyboard.png");

    // 6. An effect's strip (Melodee: 320 x 144) and the smallest sizes.
    sc.draw(320, 144, SAMPLE_SCREEN_STRIP, false, true, out + "/6_strip.png");
    sc.draw(240, 160, SAMPLE_SCREEN_PAGE, false, true, out + "/7_min_page.png");
    sc.draw(240, 96, SAMPLE_SCREEN_STRIP, false, true, out + "/8_min_strip.png");
    sc.draw(320, 240, SAMPLE_SCREEN_PAGE, false, true, out + "/9_max_page.png");

    // 6b. The state (the host's presets and projects): saved, the sound changed, loaded back
    {
        const auto state = static_cast<const clap_plugin_state_t*>(sc.plugin->get_extension(sc.plugin, CLAP_EXT_STATE));
        std::vector<uint8_t> blob;
        clap_ostream_t os { &blob, [](const clap_ostream_t* st, const void* b, uint64_t n) -> int64_t {
            auto* v = static_cast<std::vector<uint8_t>*>(st->ctx); v->insert(v->end(), (const uint8_t*)b, (const uint8_t*)b + n); return (int64_t)n; } };
        auto value = [&](clap_id id) { double v = 0; params->get_value(sc.plugin, id, &v); return v; };
        const double gain3 = value(pid(3, Gain)), key3 = value(did(3, DKey)), band5 = value(did(5, DBand)), dyn3 = value(did(3, DGain));
        const bool saved = state->save(sc.plugin, &os);
        sc.setParam(pid(3, Gain), 9.0); sc.setParam(did(3, DKey), 0); sc.setParam(did(5, DBand), 1); sc.setParam(did(3, DGain), 20.0);
        sc.play(0.2);
        struct Src { const std::vector<uint8_t>* b; size_t at; } src { &blob, 0 };
        clap_istream_t is { &src, [](const clap_istream_t* st, void* b, uint64_t n) -> int64_t {
            auto* r = static_cast<Src*>(st->ctx); const size_t k = std::min<size_t>(n, r->b->size() - r->at);
            std::memcpy(b, r->b->data() + r->at, k); r->at += k; return (int64_t)k; } };
        const bool loaded = state->load(sc.plugin, &is);
        const bool same = std::fabs(value(pid(3, Gain)) - gain3) < 1e-4 && value(did(3, DKey)) == key3 && value(did(5, DBand)) == band5 && std::fabs(value(did(3, DGain)) - dyn3) < 1e-4;
        std::printf("state: %zu bytes, saved %s, loaded %s, values back: %s\n", blob.size(), saved ? "ok" : "FAIL", loaded ? "ok" : "FAIL", same ? "ok" : "FAIL");
        sc.failures += (saved && loaded && same) ? 0 : 1;
    }

    // 7. Nothing moved: the screen must say so. Then silence: the spectrum falls and stops asking.
    bool again = true;   // (the spectrum may still be falling for a moment: look for a quiet moment)
    for (int t = 0; t < 40 && again; ++t)
    {
        sc.draw(320, 218, SAMPLE_SCREEN_PAGE, false, true, "");
        again = sc.draw(320, 218, SAMPLE_SCREEN_PAGE, false, false, "");
        if (again) std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    std::printf("draw with nothing new returns false: %s\n", again ? "FAIL" : "ok");
    sc.failures += again ? 1 : 0;

    // 8. Draw cost
    sc.play(1.0);
    sc.draws = 0; sc.totalDrawMicros = 0;
    for (int i = 0; i < 200; ++i) { sc.play(0.02); sc.draw(320, 218, SAMPLE_SCREEN_PAGE, false, false, ""); }
    std::printf("draw: %.0f us on average over %d draws (this computer)\n", sc.draws ? sc.totalDrawMicros / sc.draws : 0.0, sc.draws);

    sc.plugin->stop_processing(sc.plugin);
    sc.plugin->deactivate(sc.plugin);
    sc.plugin->destroy(sc.plugin);
    entry->deinit();
    std::printf(sc.failures ? "%d FAILED\n" : "all checks passed\n", sc.failures);
    return sc.failures ? 1 : 0;
}
