/*
 * FM6373 / TC7559KB 128x64 1/64 panel — ESP32-S3 DMA driver
 *
 * The panel is driven by a captured S-PWM waveform skeleton (LAT / OE / A / B /
 * C at every clock) while the RGB data bits are generated on the fly from a
 * 128x64 framebuffer:
 *
 *   - 64 physical rows, each 2048 clocks: 16 channels x 8 chips x 16 bits.
 *   - channel/chip slot p = chip*16 + channel -> left pixel p%64 and right
 *     pixel p%64+64 (full-height split, layout 1: left on RGB2, right on RGB1).
 *   - 11-bit grayscale word, MSB first, in the top 11 of the 16 shifted bits.
 *   - The last 64 bits of each 128-clock channel group stay in the 4-chip
 *     chains, so chips 4..7 repeat chips 0..3 (as in the reference driver).
 *
 * The scan skeleton makes the row shift register advance every 112 clocks,
 * with C on the 64-row wrap; this is what the Pi reference produced.
 */

#include <Arduino.h>
#include <string.h>
#include "gdma_lcd_parallel16.hpp"
#include "frame_data.h"

// ---------------------------------------------------------------------------
// Pin map
// ---------------------------------------------------------------------------
static constexpr int PIN_R0  = 4;
static constexpr int PIN_G0  = 5;
static constexpr int PIN_B0  = 6;
static constexpr int PIN_R1  = 7;
static constexpr int PIN_G1  = 8;
static constexpr int PIN_B1  = 9;
static constexpr int PIN_CLK = 10;
static constexpr int PIN_LAT = 11;
static constexpr int PIN_OE  = 12;
static constexpr int PIN_A   = 13;
static constexpr int PIN_B   = 14;
static constexpr int PIN_C   = 15;

static constexpr uint32_t M_R0  = 1u << PIN_R0;
static constexpr uint32_t M_G0  = 1u << PIN_G0;
static constexpr uint32_t M_B0  = 1u << PIN_B0;
static constexpr uint32_t M_R1  = 1u << PIN_R1;
static constexpr uint32_t M_G1  = 1u << PIN_G1;
static constexpr uint32_t M_B1  = 1u << PIN_B1;
static constexpr uint32_t M_CLK = 1u << PIN_CLK;
static constexpr uint32_t M_LAT = 1u << PIN_LAT;
static constexpr uint32_t M_OE  = 1u << PIN_OE;
static constexpr uint32_t M_A   = 1u << PIN_A;
static constexpr uint32_t M_B   = 1u << PIN_B;
static constexpr uint32_t M_C   = 1u << PIN_C;

static constexpr uint32_t RGB_MASK = M_R0 | M_G0 | M_B0 | M_R1 | M_G1 | M_B1;
static constexpr bool OE_ACTIVE_LOW = true;

static constexpr int CHIPS_PER_ROW = 8;

// ---------------------------------------------------------------------------
// DMA word bits
// ---------------------------------------------------------------------------
enum : uint16_t {
    W_R0 = 1u << 0, W_G0 = 1u << 1, W_B0 = 1u << 2,
    W_R1 = 1u << 3, W_G1 = 1u << 4, W_B1 = 1u << 5,
    W_LAT = 1u << 6, W_OE = 1u << 7,
    W_A = 1u << 8, W_B = 1u << 9, W_C = 1u << 10,
};
// Non-data (scan/timing) part of the template word.
static constexpr uint16_t W_SCAN_MASK = W_LAT | W_OE | W_A | W_B | W_C;

// ---------------------------------------------------------------------------
// FM6373 register profile: 64S DP32020B, register-config 1
// ---------------------------------------------------------------------------
static const uint16_t REG_R[47] = {
    0x0000, 0x0100, 0x023f, 0x033f, 0x0402, 0x0508, 0x0602, 0x0710,
    0x0810, 0x0900, 0x0a00, 0x0b00, 0x0c01, 0x0d03, 0x0e02, 0x0f11,
    0x10c2, 0x1121, 0x1201, 0x1300, 0x1400, 0x1500, 0x1600, 0x17f0,
    0x181f, 0x1900, 0x1a1f, 0x1b10, 0x1cbe, 0x1d0e, 0x1e42, 0x1f24,
    0x2008, 0x2101, 0x221c, 0x5400, 0x5400, 0x5400, 0x5400, 0x5400,
    0x5403, 0x5403, 0x5403, 0x5403, 0x5403, 0x5403, 0x2300,
};
static const uint16_t REG_G[47] = {
    0x0000, 0x0100, 0x023f, 0x033f, 0x0402, 0x0508, 0x0602, 0x0710,
    0x0810, 0x0900, 0x0a00, 0x0b00, 0x0c08, 0x0d03, 0x0e04, 0x0f11,
    0x10c2, 0x1121, 0x1201, 0x1300, 0x1400, 0x1500, 0x1600, 0x17f0,
    0x181f, 0x1950, 0x1a1f, 0x1b10, 0x1cbe, 0x1d0e, 0x1e46, 0x1f20,
    0x2008, 0x2101, 0x221c, 0x5400, 0x5400, 0x5400, 0x5400, 0x5400,
    0x5403, 0x5403, 0x5403, 0x5403, 0x5403, 0x5403, 0x2300,
};
static const uint16_t REG_B[47] = {
    0x0000, 0x0100, 0x023f, 0x033f, 0x0402, 0x0508, 0x0602, 0x0710,
    0x0810, 0x0900, 0x0a00, 0x0b00, 0x0c08, 0x0d01, 0x0e04, 0x0f11,
    0x10c2, 0x1121, 0x1201, 0x1300, 0x1400, 0x1500, 0x1600, 0x17f0,
    0x181f, 0x1900, 0x1a1f, 0x1b10, 0x1cbe, 0x1d0e, 0x1e48, 0x1f20,
    0x2010, 0x2101, 0x221c, 0x5400, 0x5400, 0x5400, 0x5400, 0x5400,
    0x5403, 0x5403, 0x5403, 0x5403, 0x5403, 0x5403, 0x2300,
};

// ---------------------------------------------------------------------------
// Low level GPIO (bit-banged init only)
// ---------------------------------------------------------------------------
static uint32_t s_rgb_mask[64];

static inline void gpio_high(uint32_t mask) { GPIO.out_w1ts = mask; }
static inline void gpio_low (uint32_t mask) { GPIO.out_w1tc = mask; }

static inline void set_rgb(uint8_t v) {
    const uint32_t m = s_rgb_mask[v & 0x3f];
    GPIO.out_w1ts = m;
    GPIO.out_w1tc = RGB_MASK & ~m;
}

static inline void pulse_clk() {
    GPIO.out_w1ts = M_CLK;
    __asm__ volatile("nop;nop;nop;");
    GPIO.out_w1tc = M_CLK;
}

static inline void oe_off() { if (OE_ACTIVE_LOW) gpio_high(M_OE); else gpio_low(M_OE); }

static void build_rgb_mask() {
    for (int v = 0; v < 64; ++v) {
        uint32_t m = 0;
        if (v & 0x01) m |= M_R0;
        if (v & 0x02) m |= M_G0;
        if (v & 0x04) m |= M_B0;
        if (v & 0x08) m |= M_R1;
        if (v & 0x10) m |= M_G1;
        if (v & 0x20) m |= M_B1;
        s_rgb_mask[v] = m;
    }
}

static void send_clocks(uint16_t n) {
    gpio_low(RGB_MASK);
    while (n--) pulse_clk();
}

static void send_latches(uint16_t n) {
    gpio_low(RGB_MASK);
    gpio_high(M_LAT);
    while (n--) pulse_clk();
    gpio_low(M_LAT);
}

static void send_vsync() {
    gpio_low(RGB_MASK);
    pulse_clk();
    send_latches(3);
}

static void send_word_all(uint16_t data, uint8_t latches) {
    const int total = CHIPS_PER_ROW * 16;
    gpio_low(RGB_MASK);
    gpio_low(M_LAT);
    for (int i = 0; i < total; ++i) {
        if (i == total - latches) gpio_high(M_LAT);
        const uint8_t bit = (data >> (15 - (i & 15))) & 1;
        set_rgb(bit ? 0x3f : 0x00);
        pulse_clk();
    }
    gpio_low(M_LAT);
    gpio_low(RGB_MASK);
}

static void send_word_rgb(uint16_t r, uint16_t g, uint16_t b, uint8_t latches) {
    const int total = CHIPS_PER_ROW * 16;
    gpio_low(RGB_MASK);
    gpio_low(M_LAT);
    for (int i = 0; i < total; ++i) {
        if (i == total - latches) gpio_high(M_LAT);
        const uint8_t bit = 15 - (i & 15);
        const uint8_t rb = (r >> bit) & 1;
        const uint8_t gb = (g >> bit) & 1;
        const uint8_t bb = (b >> bit) & 1;
        set_rgb(rb | (gb << 1) | (bb << 2) | (rb << 3) | (gb << 4) | (bb << 5));
        pulse_clk();
    }
    gpio_low(M_LAT);
    gpio_low(RGB_MASK);
}

static void send_config_word(uint8_t idx) {
    send_vsync();
    send_clocks(8);
    send_latches(11);
    send_clocks(8);
    send_latches(14);
    send_clocks(8);
    send_word_all(0x00aa, 5);
    send_word_all(0x01aa, 5);
    send_word_rgb(REG_R[idx], REG_G[idx], REG_B[idx], 5);
    send_word_all(0x0055, 5);
    send_word_all(0x0155, 5);
    send_clocks(8);
}

// ---------------------------------------------------------------------------
// Framebuffer (double buffered: the DMA reads the front, the app draws into
// the back and calls fb_show(); the swap happens at the next frame start).
// ---------------------------------------------------------------------------
static constexpr int FB_W = 128;
static constexpr int FB_H = 64;
static uint8_t g_fb[2][FB_H][FB_W][3];
static volatile int g_fb_front = 0;
static volatile bool g_swap_pending = false;
static volatile uint32_t g_frame_counter = 0;

static inline uint8_t* fb_back() { return &g_fb[1 - g_fb_front][0][0][0]; }
static inline void fb_show() { g_swap_pending = true; }

static inline void put_px(uint8_t* fb, int x, int y, int r, int g, int b) {
    uint8_t* p = &fb[(y * FB_W + x) * 3];
    p[0] = (uint8_t)r; p[1] = (uint8_t)g; p[2] = (uint8_t)b;
}

// Compact integer HSV -> RGB (h 0..255, s/v 0..255).
static void hsv_px(uint8_t* fb, int x, int y, uint8_t h, uint8_t s, uint8_t v) {
    uint8_t region = h >> 5;
    uint8_t rem = (uint8_t)((h & 31) << 3);
    uint8_t p = (uint8_t)((v * (255 - s)) >> 8);
    uint8_t q = (uint8_t)((v * (255 - ((s * rem) >> 8))) >> 8);
    uint8_t t = (uint8_t)((v * (255 - ((s * (255 - rem)) >> 8))) >> 8);
    uint8_t r, g, b;
    switch (region) {
        case 0: r = v; g = t; b = p; break;
        case 1: r = q; g = v; b = p; break;
        case 2: r = p; g = v; b = t; break;
        case 3: r = p; g = q; b = v; break;
        case 4: r = t; g = p; b = v; break;
        default: r = v; g = p; b = q; break;
    }
    put_px(fb, x, y, r, g, b);
}

// Test animation: moving rainbow with a 1px white frame.
static void draw_demo(uint8_t* fb, uint8_t phase) {
    for (int y = 0; y < FB_H; ++y) {
        for (int x = 0; x < FB_W; ++x) {
            if (x < 1 || x >= FB_W - 1 || y < 1 || y >= FB_H - 1) {
                put_px(fb, x, y, 255, 255, 255);
            } else {
                hsv_px(fb, x, y, (uint8_t)(x * 2 + y + phase * 3), 255, 255);
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Stream generator
// ---------------------------------------------------------------------------
static constexpr size_t BUF_WORDS = 4092;   // two DMA descriptors per buffer
static uint16_t* row_buf[2] = {nullptr, nullptr};
static size_t g_next_off = 0;

static inline uint16_t gen_word(uint32_t t) {
    // Keep only the scan/timing part of the captured skeleton.
    uint16_t w = (uint16_t)(kFrame[t] & W_SCAN_MASK);

    const uint32_t r = t >> 11;              // physical row 0..63
    if (r < FB_H) {
        // The scan pipeline shows logical row r on physical row r-1, so shift
        // the source row by one to align the framebuffer with the panel.
        const uint32_t rd = (r + 1) & (FB_H - 1);
        const uint32_t p  = t & 2047;
        const uint32_t ch = p >> 7;          // 0..15
        const uint32_t k  = (p >> 4) & 7;    // chip 0..7
        const uint32_t bp = p & 15;          // shifted bit position (MSB first)
        const int vb = 10 - (int)bp;         // 11-bit value bit, <0 => zero
        if (vb >= 0) {
            // One full 128-pixel row per lane (8 chips x 16 channels).
            const uint32_t x = (k << 4) + ch;
            const uint8_t* const base = &g_fb[g_fb_front][0][0][0];
            const uint8_t* px = base + (rd * FB_W + x) * 3;
            const uint32_t vr = (uint32_t)px[0] << 3;
            const uint32_t vg = (uint32_t)px[1] << 3;
            const uint32_t vbb = (uint32_t)px[2] << 3;
            if ((vr >> vb) & 1)  w |= W_R0 | W_R1;
            if ((vg >> vb) & 1)  w |= W_G0 | W_G1;
            if ((vbb >> vb) & 1) w |= W_B0 | W_B1;
        }
    }
    return w;
}

static void fill_buf(uint16_t* dst, void*) {
    const size_t off = g_next_off;
    if (off + BUF_WORDS >= (size_t)FRAME_WORDS) {
        // Frame boundary: apply a pending buffer swap and count the frame.
        if (g_swap_pending) {
            g_fb_front ^= 1;
            g_swap_pending = false;
        }
        g_frame_counter++;
    }

    uint32_t t = (uint32_t)off;
    for (size_t i = 0; i < BUF_WORDS; ++i) {
        dst[i] = gen_word(t);
        if (++t >= (uint32_t)FRAME_WORDS) t = 0;
    }
    g_next_off = off + BUF_WORDS;
    if (g_next_off >= (size_t)FRAME_WORDS) g_next_off -= (size_t)FRAME_WORDS;
}

void setup() {
    Serial.begin(115200);
    delay(200);

    build_rgb_mask();
    // Preload both buffers with the first demo frame.
    draw_demo(&g_fb[0][0][0][0], 0);
    draw_demo(&g_fb[1][0][0][0], 0);
    g_fb_front = 0;

    pinMode(PIN_OE, OUTPUT);
    digitalWrite(PIN_OE, HIGH);
    const int pins[] = {
        PIN_R0, PIN_G0, PIN_B0, PIN_R1, PIN_G1, PIN_B1,
        PIN_CLK, PIN_LAT, PIN_A, PIN_B, PIN_C,
    };
    for (int p : pins) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
    oe_off();
    delay(10);

    // FM6373 SPWM register init (47 words x 2 passes).
    for (int pass = 0; pass < 2; ++pass)
        for (int i = 0; i < 47; ++i) { send_config_word(i); delay(2); }

    // Seed the row shift register with a single token.
    gpio_low(M_C);
    for (int i = 0; i < 64; ++i) {
        gpio_high(M_B);
        gpio_high(M_A);
        delayMicroseconds(2);
        gpio_low(M_A);
        gpio_low(M_B);
        delayMicroseconds(1);
    }

    for (int i = 0; i < 2; ++i) {
        row_buf[i] = (uint16_t*)heap_caps_aligned_alloc(
            64, BUF_WORDS * 2, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
        if (!row_buf[i]) {
            Serial.println("row buffer allocation failed");
            while (true) delay(1000);
        }
    }
    g_next_off = 0;

    static FM6373Bus bus;
    FM6373Bus::config_t cfg;
    cfg.bus_freq = 820000;          // same PCLK as the Pi reference
    cfg.pin_wr = PIN_CLK;
    cfg.pin_rd = -1;
    cfg.pin_rs = -1;
    cfg.pin_data[0]  = PIN_R0;
    cfg.pin_data[1]  = PIN_G0;
    cfg.pin_data[2]  = PIN_B0;
    cfg.pin_data[3]  = PIN_R1;
    cfg.pin_data[4]  = PIN_G1;
    cfg.pin_data[5]  = PIN_B1;
    cfg.pin_data[6]  = PIN_LAT;
    cfg.pin_data[7]  = PIN_OE;
    cfg.pin_data[8]  = PIN_A;
    cfg.pin_data[9]  = PIN_B;
    cfg.pin_data[10] = PIN_C;
    for (int i = 11; i < 16; ++i) cfg.pin_data[i] = -1;
    cfg.invert_pclk = false;

    bus.config(cfg);
    if (!bus.init()) { Serial.println("LCD_CAM init failed"); while (true) delay(1000); }

    if (!bus.begin_row_engine(row_buf[0], row_buf[1], BUF_WORDS * 2, fill_buf, nullptr)) {
        Serial.println("row engine start failed");
        while (true) delay(1000);
    }
    Serial.println("FM6373 DMA driver running (128x64, 11-bit SPWM)");
}

void loop() {
    // Draw into the back buffer, then wait for the next frame-start swap.
    static uint8_t phase = 0;
    const uint32_t seen = g_frame_counter;
    draw_demo(fb_back(), phase++);
    fb_show();
    while (g_frame_counter == seen) delay(1);
}
