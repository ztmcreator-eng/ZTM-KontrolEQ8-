// kq_gfx.h - small anti-aliased 2D toolkit for the Kontroleq screen (0x00RRGGBB pixels).
//
// SPDX-License-Identifier: MIT
//
// Rounded boxes, discs, rings and thick lines are drawn with per-pixel coverage (signed distance), text from the
// anti-aliased Barlow Semi Condensed atlas in kq_font_data.h. Everything clips to a rectangle, so the plot can draw
// curves without spilling over its frame.
#ifndef KQ_GFX_H
#define KQ_GFX_H

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

#include "kq_font_data.h"

namespace gfx {

inline int div255(int v) { v += 128; return (v + (v >> 8)) >> 8; }   // v / 255, rounded, for 0 <= v <= 65025
inline uint32_t rgb(int r, int g, int b) { return ((uint32_t)(r & 255) << 16) | ((uint32_t)(g & 255) << 8) | (uint32_t)(b & 255); }
inline int red(uint32_t c) { return (int)((c >> 16) & 255); }
inline int green(uint32_t c) { return (int)((c >> 8) & 255); }
inline int blue(uint32_t c) { return (int)(c & 255); }

// a * (1 - t) + b * t, t in 0..256
inline uint32_t mix(uint32_t a, uint32_t b, int t)
{
    t = std::min(std::max(t, 0), 256);
    const int i = 256 - t;
    return rgb((red(a) * i + red(b) * t) >> 8, (green(a) * i + green(b) * t) >> 8, (blue(a) * i + blue(b) * t) >> 8);
}
inline uint32_t mixf(uint32_t a, uint32_t b, float t) { return mix(a, b, (int)(t * 256.0f + 0.5f)); }
inline uint32_t scale(uint32_t c, float k)
{
    auto f = [&](int v) { return std::min(255, std::max(0, (int)(v * k + 0.5f))); };
    return rgb(f(red(c)), f(green(c)), f(blue(c)));
}

class Canvas
{
public:
    Canvas(uint32_t* px, int w, int h, int stride) : px_(px), w_(w), h_(h), stride_(stride) { clipReset(); }

    int width() const { return w_; }
    int height() const { return h_; }
    uint32_t* row(int y) { return px_ + (size_t)y * (size_t)stride_; }

    void clipReset() { cx0_ = 0; cy0_ = 0; cx1_ = w_; cy1_ = h_; }
    void clip(int x, int y, int w, int h)
    {
        cx0_ = std::max(0, x); cy0_ = std::max(0, y); cx1_ = std::min(w_, x + w); cy1_ = std::min(h_, y + h);
    }

    // Blend colour c over the pixel with alpha a (0..255).
    void blend(int x, int y, uint32_t c, int a)
    {
        if (x < cx0_ || y < cy0_ || x >= cx1_ || y >= cy1_ || a <= 0) return;
        uint32_t& d = px_[(size_t)y * (size_t)stride_ + (size_t)x];
        if (a >= 255) { d = c & 0xFFFFFF; return; }
        const int i = 255 - a;
        d = rgb(div255(red(d) * i + red(c) * a), div255(green(d) * i + green(c) * a), div255(blue(d) * i + blue(c) * a));
    }
    void put(int x, int y, uint32_t c) { if (x >= cx0_ && y >= cy0_ && x < cx1_ && y < cy1_) px_[(size_t)y * (size_t)stride_ + (size_t)x] = c; }

    void fill(int x, int y, int w, int h, uint32_t c)
    {
        const int x0 = std::max(x, cx0_), x1 = std::min(x + w, cx1_), y0 = std::max(y, cy0_), y1 = std::min(y + h, cy1_);
        for (int j = y0; j < y1; ++j) { uint32_t* r = row(j); for (int i = x0; i < x1; ++i) r[i] = c; }
    }
    void fillBlend(int x, int y, int w, int h, uint32_t c, int a)
    {
        for (int j = y; j < y + h; ++j) for (int i = x; i < x + w; ++i) blend(i, j, c, a);
    }
    void vgradient(int x, int y, int w, int h, uint32_t top, uint32_t bottom)
    {
        for (int j = 0; j < h; ++j) fill(x, y + j, w, 1, mix(top, bottom, h > 1 ? j * 256 / (h - 1) : 0));
    }

    // Rounded box. `thickness` 0 = filled, else an outline of that width (inside the box).
    void roundRect(float x, float y, float w, float h, float r, uint32_t c, int alpha = 255, float thickness = 0.0f)
    {
        r = std::min(r, std::min(w, h) * 0.5f);
        const float cx = x + w * 0.5f, cy = y + h * 0.5f, hx = w * 0.5f - r, hy = h * 0.5f - r;
        for (int j = std::max((int)std::floor(y) - 1, cy0_); j < std::min((int)std::ceil(y + h) + 1, cy1_); ++j)
            for (int i = std::max((int)std::floor(x) - 1, cx0_); i < std::min((int)std::ceil(x + w) + 1, cx1_); ++i)
            {
                const float qx = std::fabs(i + 0.5f - cx) - hx, qy = std::fabs(j + 0.5f - cy) - hy;
                const float ox = std::max(qx, 0.0f), oy = std::max(qy, 0.0f);
                const float d = ((ox > 0.0f && oy > 0.0f) ? std::sqrt(ox * ox + oy * oy) : ox + oy) + std::min(std::max(qx, qy), 0.0f) - r;
                float cov = 0.5f - d;
                if (thickness > 0.0f) cov = std::min(cov, d + thickness + 0.5f);
                cov = std::min(std::max(cov, 0.0f), 1.0f);
                if (cov > 0.0f) blend(i, j, c, (int)(cov * (float)alpha + 0.5f));
            }
    }
    void disc(float cx, float cy, float r, uint32_t c, int alpha = 255)
    {
        for (int j = std::max((int)std::floor(cy - r) - 1, cy0_); j < std::min((int)std::ceil(cy + r) + 1, cy1_); ++j)
            for (int i = std::max((int)std::floor(cx - r) - 1, cx0_); i < std::min((int)std::ceil(cx + r) + 1, cx1_); ++i)
            {
                const float d2 = (i + 0.5f - cx) * (i + 0.5f - cx) + (j + 0.5f - cy) * (j + 0.5f - cy);
                if (d2 > (r + 0.5f) * (r + 0.5f)) continue;
                const float d = std::sqrt(d2) - r;
                const float cov = std::min(std::max(0.5f - d, 0.0f), 1.0f);
                if (cov > 0.0f) blend(i, j, c, (int)(cov * (float)alpha + 0.5f));
            }
    }
    void ring(float cx, float cy, float r, float thickness, uint32_t c, int alpha = 255)
    {
        const float ro = r + thickness * 0.5f;
        for (int j = std::max((int)std::floor(cy - ro) - 1, cy0_); j < std::min((int)std::ceil(cy + ro) + 1, cy1_); ++j)
            for (int i = std::max((int)std::floor(cx - ro) - 1, cx0_); i < std::min((int)std::ceil(cx + ro) + 1, cx1_); ++i)
            {
                const float d2 = (i + 0.5f - cx) * (i + 0.5f - cx) + (j + 0.5f - cy) * (j + 0.5f - cy);
                const float lo = std::max(r - thickness * 0.5f - 0.5f, 0.0f), hi = r + thickness * 0.5f + 0.5f;
                if (d2 < lo * lo || d2 > hi * hi) continue;
                const float d = std::fabs(std::sqrt(d2) - r) - thickness * 0.5f;
                const float cov = std::min(std::max(0.5f - d, 0.0f), 1.0f);
                if (cov > 0.0f) blend(i, j, c, (int)(cov * (float)alpha + 0.5f));
            }
    }
    // A line of `width` pixels with round caps.
    void line(float x0, float y0, float x1, float y1, float width, uint32_t c, int alpha = 255)
    {
        const float hw = width * 0.5f;
        const float dx = x1 - x0, dy = y1 - y0, len2 = dx * dx + dy * dy;
        for (int j = std::max((int)std::floor(std::min(y0, y1) - hw) - 1, cy0_); j < std::min((int)std::ceil(std::max(y0, y1) + hw) + 1, cy1_); ++j)
            for (int i = std::max((int)std::floor(std::min(x0, x1) - hw) - 1, cx0_); i < std::min((int)std::ceil(std::max(x0, x1) + hw) + 1, cx1_); ++i)
            {
                const float px = i + 0.5f - x0, py = j + 0.5f - y0;
                const float t = len2 > 0.0f ? std::min(std::max((px * dx + py * dy) / len2, 0.0f), 1.0f) : 0.0f;
                const float ex = px - dx * t, ey = py - dy * t;
                const float e2 = ex * ex + ey * ey;
                if (e2 > (hw + 0.5f) * (hw + 0.5f)) continue;
                const float d = std::sqrt(e2) - hw;
                const float cov = std::min(std::max(0.5f - d, 0.0f), 1.0f);
                if (cov > 0.0f) blend(i, j, c, (int)(cov * (float)alpha + 0.5f));
            }
    }
    void triangleDown(float cx, float y, float w, float h, uint32_t c)
    {
        for (int j = (int)y; j < (int)(y + h); ++j)
        {
            const float half = w * 0.5f * (1.0f - (j - y) / h);
            for (int i = (int)std::floor(cx - half); i <= (int)std::ceil(cx + half); ++i)
            {
                const float cov = std::min(std::max(half - std::fabs(i + 0.5f - cx) + 0.5f, 0.0f), 1.0f);
                if (cov > 0.0f) blend(i, j, c, (int)(cov * 255.0f));
            }
        }
    }

    // ---- text: `baseline` is the y of the letters' feet ----------------------------------------------------------
    static int textWidth(int face, const char* s)
    {
        const kqfont::Face& f = kqfont::faces[face];
        int adv16 = 0;
        for (; *s; ++s) if (*s >= 32 && *s <= 126) adv16 += f.glyphs[*s - 32].adv16;
        return (adv16 + 8) >> 4;
    }
    void text(int face, int x, int baseline, const char* s, uint32_t c, int alpha = 255)
    {
        const kqfont::Face& f = kqfont::faces[face];
        int pen16 = x << 4;
        for (; *s; ++s)
        {
            if (*s < 32 || *s > 126) continue;
            const kqfont::Glyph& g = f.glyphs[*s - 32];
            const int gx = ((pen16 + 8) >> 4) + g.xo, gy = baseline + g.yo;
            for (int j = 0; j < g.h; ++j)
                for (int i = 0; i < g.w; ++i)
                {
                    const int cov = f.data[g.off + (uint32_t)(j * g.w + i)];
                    if (cov) blend(gx + i, gy + j, c, cov * alpha / 255);
                }
            pen16 += g.adv16;
        }
    }
    void textCentered(int face, int cx, int baseline, const char* s, uint32_t c, int alpha = 255)
    {
        text(face, cx - textWidth(face, s) / 2, baseline, s, c, alpha);
    }
    // The biggest face (from `biggest` down to `smallest`) in which `s` fits `maxWidth`.
    static int fitFace(const char* s, int maxWidth, int biggest, int smallest)
    {
        for (int f = biggest; f > smallest; --f) if (textWidth(f, s) <= maxWidth) return f;
        return smallest;
    }
    // Cap height of a face (a bit under its ascent), for vertical centring.
    static int capHeight(int face) { return (kqfont::faces[face].px * 7 + 5) / 10; }

private:
    uint32_t* px_;
    int w_, h_, stride_;
    int cx0_ = 0, cy0_ = 0, cx1_ = 0, cy1_ = 0;
};

}  // namespace gfx

#endif
