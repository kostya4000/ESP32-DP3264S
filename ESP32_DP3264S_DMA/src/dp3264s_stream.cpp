#include "dp3264s_stream.h"

namespace {

constexpr uint16_t RGB_BITS = 0x003F;
constexpr uint16_t LAT_BIT  = 0x0040;
constexpr uint16_t OE_BIT   = 0x0080;
constexpr uint16_t CLK_BIT  = 0x1000;

// One 128x64 frame is 197244 16-bit LCD words. Require enough room once, then
// the hot loops can write without per-word bounds checks.
constexpr size_t MIN_STREAM_WORDS = 197300;

// 13 DP3264S registers, same sequence as the bit-bang driver.
constexpr uint16_t kRegs[13] = {
    0x1100, 0x020f, 0x033f, 0x043f, 0x0504, 0x0642, 0x0700,
    0x08BF, 0x0960, 0x0ABE, 0x0B8B, 0x0C1C, 0x0D12
};

// The stream is always written in even 16-bit word counts, so a pair of
// consecutive words can be stored with one 32-bit write (little endian).
inline uint32_t pair16(uint16_t lo, uint16_t hi) {
    return (uint32_t)lo | ((uint32_t)hi << 16);
}

struct Builder {
    uint16_t *out;
    size_t n = 0;
    uint16_t sig = 0;

    explicit Builder(uint16_t *o) : out(o) {}

    inline void clock() {
        *(uint32_t *)(out + n) = pair16(sig & ~CLK_BIT, sig | CLK_BIT);
        n += 2;
    }

    inline void clocks(size_t count) {
        sig &= ~RGB_BITS;
        const uint32_t v = pair16(sig & ~CLK_BIT, sig | CLK_BIT);
        uint32_t *o = (uint32_t *)(out + n);
        for (size_t i = 0; i < count; ++i) *o++ = v;
        n += count * 2;
    }

    inline void latches(size_t count) {
        sig |= LAT_BIT;
        clocks(count);
        sig &= ~LAT_BIT;
    }

    inline void setMux(uint8_t row) {
        sig = (sig & ~0x0F00) | ((uint16_t)(row & 0x0F) << 8);
    }

    inline void vsync() {
        sig &= ~(RGB_BITS | CLK_BIT);
        clock();
        latches(3);
    }

    inline void toAllRgb(uint16_t data, uint8_t latch_count) {
        sig &= ~(RGB_BITS | CLK_BIT);
        uint32_t *o = (uint32_t *)(out + n);
        const size_t start = n;
        for (uint16_t i = 0; i < 256; ++i) {
            if (i == (256 - latch_count)) sig |= LAT_BIT;
            const uint8_t byte = ((data << (i & 15)) & 0x8000) ? RGB_BITS : 0;
            sig = (sig & ~RGB_BITS) | byte;
            *o++ = pair16(sig & ~CLK_BIT, sig | CLK_BIT);
        }
        n = start + 256 * 2;
        sig &= ~(LAT_BIT | RGB_BITS);
    }

    // One pixel = 16 panel clocks. Only clocks 5..8 carry RGB data; the rest
    // are blanking. Write 16 packed 32-bit words per pixel.
    inline void sendPixelFast(uint8_t b3, uint8_t b2, uint8_t b1, uint8_t b0,
                              bool latch) {
        const uint16_t base = sig & (uint16_t)~(RGB_BITS | CLK_BIT | LAT_BIT);
        const uint32_t blank = pair16(base, base | CLK_BIT);
        uint32_t *o = (uint32_t *)(out + n);

        for (int i = 0; i < 5; ++i) *o++ = blank;

        *o++ = pair16(base | b3, base | b3 | CLK_BIT);
        *o++ = pair16(base | b2, base | b2 | CLK_BIT);
        *o++ = pair16(base | b1, base | b1 | CLK_BIT);
        *o++ = pair16(base | b0, base | b0 | CLK_BIT);

        for (int i = 0; i < 6; ++i) *o++ = blank;

        const uint16_t lat = base | (latch ? LAT_BIT : 0);
        *o++ = pair16(lat, lat | CLK_BIT);

        n = (size_t)((uint16_t *)o - out);
        sig = base;
    }
};

inline uint8_t packBits(uint8_t rT, uint8_t gT, uint8_t bT,
                        uint8_t rB, uint8_t gB, uint8_t bB, uint8_t p) {
    return ((rT >> p) & 1) |
           (((gT >> p) & 1) << 1) |
           (((bT >> p) & 1) << 2) |
           (((rB >> p) & 1) << 3) |
           (((gB >> p) & 1) << 4) |
           (((bB >> p) & 1) << 5);
}

} // namespace

size_t dp3264s_build_stream(const uint16_t *frame, uint16_t *out,
                            size_t max_words, uint8_t &config_index) {
    if (!frame || !out || max_words < MIN_STREAM_WORDS) return 0;

    Builder b(out);

    // ---- frame prefix / one register write ----
    b.vsync();
    b.clocks(16);
    b.latches(14);
    b.clocks(8);
    b.toAllRgb(kRegs[config_index], 5);
    b.clocks(8);
    config_index = (config_index + 1) % 13;

    // ---- main data ----
    b.setMux(0);
    b.sig |= OE_BIT;
    b.clocks(12);
    b.sig &= ~OE_BIT;

    uint16_t clk_count = 16;
    uint8_t row = 1;

    for (uint8_t y = 0; y < 16; ++y) {
        for (uint8_t x = 0; x < 16; ++x) {
            for (uint8_t sect = 0; sect < 16; ++sect) {
                const uint16_t o = x + (uint16_t)sect * 16;
                uint8_t X, Yt, Yb;
                if (o < 128) {
                    X = (uint8_t)o;
                    Yt = 16 + y;
                    Yb = 48 + y;
                } else {
                    X = (uint8_t)(o - 128);
                    Yt = y;
                    Yb = 32 + y;
                }

                const uint16_t cT = frame[(uint16_t)Yt * 128 + X];
                const uint16_t cB = frame[(uint16_t)Yb * 128 + X];
                const uint8_t rT = ((cT >> 11) & 0x1F) >> 1;
                const uint8_t gT = ((cT >> 5) & 0x3F) >> 2;
                const uint8_t bT = (cT & 0x1F) >> 1;
                const uint8_t rB = ((cB >> 11) & 0x1F) >> 1;
                const uint8_t gB = ((cB >> 5) & 0x3F) >> 2;
                const uint8_t bB = (cB & 0x1F) >> 1;

                if (clk_count == 112) {
                    b.setMux(row);
                    ++row;
                    if (row >= 16) row = 0;
                }
                if (clk_count == 128) b.sig |= OE_BIT;

                b.sendPixelFast(packBits(rT, gT, bT, rB, gB, bB, 3),
                                packBits(rT, gT, bT, rB, gB, bB, 2),
                                packBits(rT, gT, bT, rB, gB, bB, 1),
                                packBits(rT, gT, bT, rB, gB, bB, 0),
                                sect == 15);

                if (clk_count == 128) {
                    b.sig &= ~OE_BIT;
                    clk_count = 0;
                }
                clk_count += 16;
            }
        }
    }

    // ---- row suffix (blanking). 32 passes is the reference; fewer
    // passes leave visible vertical stripes, so keep a short blank. ----
    b.sig &= ~RGB_BITS;
    for (uint16_t pass = 0; pass < 8; ++pass) {
        for (uint8_t r = 0; r < 16; ++r) {
            b.setMux(r);
            b.sig |= OE_BIT;
            if (pass == 0 && r == 0) {
                b.clocks(12);
                b.sig &= ~OE_BIT;
                b.clocks(52);
            } else {
                b.clocks(4);
                b.sig &= ~OE_BIT;
                b.clocks(60);
            }
        }
    }

    return b.n;
}
