/*
 * FM6373 128x64 (1/64 scan, TC7559KB) backend for FireLamp_JeeUI.
 *
 * Architecture:
 *   - LCD_CAM + GDMA (FM6373Bus) generates the panel bus.
 *   - Two row buffers in internal DMA RAM are alternated by a GDMA EOF
 *     interrupt; a task copies the next ready row into the free buffer.
 *   - The full frame is precomputed in PSRAM by engine_show() (outside the
 *     hot path), so the DMA never reads PSRAM and never glitches.
 */
#pragma once

#include <memory>
#include <mutex>
#include <algorithm>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_heap_caps.h>
#include "ledfb_esp32.hpp"
#include <soc/gpio_struct.h>
#include <LittleFS.h>
#include <cstdarg>
#include "gdma_lcd_parallel16.hpp"

class FM6373_DisplayEngine : public DisplayEngine<CRGB> {
public:
    static constexpr int W = 128;
    static constexpr int H = 64;

private:
    // pin map (same as DP3264S panel wiring)
    static constexpr int PIN_R0 = 4, PIN_G0 = 5, PIN_B0 = 6;
    static constexpr int PIN_R1 = 7, PIN_G1 = 8, PIN_B1 = 9;
    static constexpr int PIN_CLK = 10, PIN_LAT = 11, PIN_OE = 12;
    static constexpr int PIN_A = 13, PIN_B = 14, PIN_C = 15;

    static constexpr uint32_t M_R0 = 1u << PIN_R0, M_G0 = 1u << PIN_G0, M_B0 = 1u << PIN_B0;
    static constexpr uint32_t M_R1 = 1u << PIN_R1, M_G1 = 1u << PIN_G1, M_B1 = 1u << PIN_B1;
    static constexpr uint32_t M_CLK = 1u << PIN_CLK, M_LAT = 1u << PIN_LAT, M_OE = 1u << PIN_OE;
    static constexpr uint32_t M_A = 1u << PIN_A, M_B = 1u << PIN_B, M_C = 1u << PIN_C;
    static constexpr uint32_t RGB_MASK = M_R0 | M_G0 | M_B0 | M_R1 | M_G1 | M_B1;

    enum : uint16_t {
        W_R0 = 1u << 0, W_G0 = 1u << 1, W_B0 = 1u << 2,
        W_R1 = 1u << 3, W_G1 = 1u << 4, W_B1 = 1u << 5,
        W_LAT = 1u << 6, W_OE = 1u << 7,
        W_A = 1u << 8, W_B = 1u << 9, W_C = 1u << 10,
    };

    static constexpr int CHIPS = 8;
    static constexpr int RS_DELAY = 26;
    static constexpr int DATA_WORDS = 16 * (8 * 16 + 1);      // 2064, LAT as a separate word
    static constexpr int DISP_WORDS = 240;                 // ~15 us at 16 MHz
    static constexpr int ROW_WORDS = 4 * RS_DELAY + DATA_WORDS + DISP_WORDS + 4;

    // FM6373 register profile: P2.5 - FM6373 - TC7559KB - 1/64 (regtype6)
    static const uint16_t *regR() {
        static const uint16_t r[47] = {
            0x0000,0x0100,0x023f,0x031f,0x0402,0x0508,0x0602,0x0716,
            0x0816,0x0900,0x0a00,0x0b00,0x0c0b,0x0d01,0x0e04,0x0f01,
            0x10c2,0x1121,0x1201,0x1300,0x1400,0x1500,0x1600,0x17f0,
            0x181f,0x1900,0x1a1f,0x1b10,0x1cd4,0x1d06,0x1e42,0x1f20,
            0x2044,0x2101,0x221c,0x7000,0x7100,0x7200,0x7300,0x7400,
            0xf000,0xf100,0xf200,0xf300,0xf400,0xf500,0x2300};
        return r;
    }
    static const uint16_t *regG() {
        static const uint16_t r[47] = {
            0x0000,0x0100,0x023f,0x031f,0x0402,0x0508,0x0602,0x0716,
            0x0816,0x0900,0x0a00,0x0b00,0x0c0d,0x0d01,0x0e04,0x0f01,
            0x10c2,0x1121,0x1201,0x1300,0x1400,0x1500,0x1600,0x17f0,
            0x181f,0x1990,0x1a1f,0x1b10,0x1cd4,0x1d32,0x1e4b,0x1f20,
            0x204d,0x2101,0x221c,0x7000,0x7100,0x7200,0x7300,0x7400,
            0xf000,0xf100,0xf200,0xf300,0xf400,0xf500,0x2300};
        return r;
    }
    static const uint16_t *regB() {
        static const uint16_t r[47] = {
            0x0000,0x0100,0x023f,0x031f,0x0402,0x0508,0x0602,0x0716,
            0x0816,0x0900,0x0a00,0x0b00,0x0c11,0x0d00,0x0e04,0x0f01,
            0x10c2,0x1121,0x1201,0x1300,0x1400,0x1500,0x1600,0x17f0,
            0x181f,0x1980,0x1a1f,0x1b10,0x1ccf,0x1d3a,0x1e4c,0x1f20,
            0x204d,0x2101,0x221c,0x7000,0x7100,0x7200,0x7300,0x7400,
            0xf000,0xf100,0xf200,0xf300,0xf400,0xf500,0x2300};
        return r;
    }

    FM6373Bus bus;
    FM6373Bus::config_t _cfg{};
    uint16_t *row_buf[2] = {nullptr, nullptr};
    CRGB snap[2][W * H];
    volatile int snap_idx = 0;
    volatile bool snap_ready = false;
    volatile bool snap_writing = false;
    portMUX_TYPE snap_mux = portMUX_INITIALIZER_UNLOCKED;
    volatile uint8_t dither_phase = 0;
    volatile uint8_t dither_slow = 0;
    volatile int next_row = 0;

    uint8_t _brt = 255;

    std::shared_ptr<PixelDataBuffer<CRGB>> canvas;
    std::shared_ptr<PixelDataBuffer<CRGB>> backbuff;
    bool _active_buff = true;

    // ---- bit-bang helpers used only for the FM6373 register init ----
    inline static uint32_t s_rgb_mask[64]{};
    inline static bool s_mask_ready = false;

    static inline void gpio_high(uint32_t m) { GPIO.out_w1ts = m; }
    static inline void gpio_low(uint32_t m) { GPIO.out_w1tc = m; }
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
    static void build_rgb_mask() {
        if (s_mask_ready) return;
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
        s_mask_ready = true;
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
        const int total = CHIPS * 16;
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
        const int total = CHIPS * 16;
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
        send_word_rgb(regR()[idx], regG()[idx], regB()[idx], 5);
        send_word_all(0x0055, 5);
        send_word_all(0x0155, 5);
        send_clocks(8);
    }

    static void fill_cb(uint16_t *buf, void *arg) {
        auto *e = static_cast<FM6373_DisplayEngine *>(arg);
        int y = e->next_row;
        e->build_row_into(buf, y);
        y++;
        if (y >= H) {
            y = 0;
            portENTER_CRITICAL(&e->snap_mux);
            if (e->snap_ready && !e->snap_writing) {
                e->snap_idx = 1 - e->snap_idx;
                e->snap_ready = false;
            }
            portEXIT_CRITICAL(&e->snap_mux);
            // advance the Bayer phase only every 4th frame: keeps the dither
            // texture averaged without the visible per-frame "jump" of blue
            if (((++e->dither_slow) & 3) == 0) e->dither_phase++;
        }
        e->next_row = y;
    }

    void build_row_into(uint16_t *p, int y) {
        const CRGB *src = snap[snap_idx];
        static const uint8_t bayer[64] = {
             0,32, 8,40, 2,34,10,42,
            48,16,56,24,50,18,58,26,
            12,44, 4,36,14,46, 6,38,
            60,28,52,20,62,30,54,22,
             3,35,11,43, 1,33, 9,41,
            51,19,59,27,49,17,57,25,
            15,47, 7,39,13,45, 5,37,
            63,31,55,23,61,29,53,21
        };
        const int sy = (y + H - 1) & (H - 1);
        const uint8_t ph = dither_phase;
        const uint8_t *brow = &bayer[((sy + ph) & 7) * 8];
        const int xsh = (ph >> 3) & 7;

        const uint16_t din = (y == 0) ? W_C : 0;
        for (int i = 0; i < RS_DELAY; ++i) *p++ = W_OE | W_B | din;
        for (int i = 0; i < RS_DELAY; ++i) *p++ = W_OE | W_B | din | W_A;
        for (int i = 0; i < RS_DELAY; ++i) *p++ = W_OE | W_B | din;
        for (int i = 0; i < RS_DELAY; ++i) *p++ = W_OE;

        for (int ch = 0; ch < 16; ++ch) {
            for (int chip = 0; chip < CHIPS; ++chip) {
                const int x = chip * 16 + ch;
                // Two RGB lanes drive two adjacent panel rows (y and y+1).
                // Both RGB lanes drive the two 64px halves of the same row.
                const CRGB p1 = (y == 0) ? CRGB(0,0,0) : src[(size_t)sy * W + x];
                const uint8_t th = brow[(x + xsh) & 7] * 4;
                const uint8_t r = (uint16_t)p1.r * _brt / 255;
                const uint8_t g = (uint16_t)p1.g * _brt / 255;
                const uint8_t b = (uint16_t)p1.b * _brt / 255;
                const uint16_t lane = (r > th) | (((g > th) ? 1 : 0) << 1) | (((b > th) ? 1 : 0) << 2);
                const uint16_t v = (uint16_t)(lane | (lane << 3));
                for (int k = 0; k < 16; ++k) *p++ = v | W_OE;
            }
            *p++ = W_OE | W_LAT;
        }

        for (int k = 0; k < DISP_WORDS; ++k) *p++ = 0;
        for (int k = 0; k < 4; ++k) *p++ = W_OE;
    }

    void engine_show() override {
        const auto &src = (_active_buff || !backbuff) ? canvas->data() : backbuff->data();
        portENTER_CRITICAL(&snap_mux);
        snap_writing = true;
        const int w = 1 - snap_idx;
        portEXIT_CRITICAL(&snap_mux);
        for (size_t i = 0; i < (size_t)W * H; ++i) snap[w][i] = src[i];
        portENTER_CRITICAL(&snap_mux);
        snap_ready = true;
        snap_writing = false;
        portEXIT_CRITICAL(&snap_mux);
    }

public:
    FM6373_DisplayEngine() {
        canvas = std::make_shared<PixelDataBuffer<CRGB>>((size_t)W * H);
        build_rgb_mask();

        pinMode(PIN_OE, OUTPUT); digitalWrite(PIN_OE, HIGH);
        const int pins[] = {PIN_R0, PIN_G0, PIN_B0, PIN_R1, PIN_G1, PIN_B1,
                            PIN_CLK, PIN_LAT, PIN_A, PIN_B, PIN_C};
        for (int p : pins) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
        gpio_high(M_OE);
        delay(10);
        for (int pass = 0; pass < 2; ++pass)
            for (int i = 0; i < 47; ++i) { send_config_word(i); delay(2); }

        // Reset the TC7559 row shift register: shift in 64 zeros so no stale
        // row remains selected when the DMA row engine starts (otherwise the
        // picture is shifted for the first frames and a stray line stays at
        // the top edge).
        gpio_low(M_C);
        for (int i = 0; i < 64; ++i) {
            gpio_high(M_B);
            gpio_high(M_A);
            delayMicroseconds(2);
            gpio_low(M_A);
            gpio_low(M_B);
            delayMicroseconds(1);
        }

        for (int i = 0; i < 2; ++i)
            row_buf[i] = (uint16_t *)heap_caps_aligned_alloc(64, ROW_WORDS * 2,
                                                             MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
        if (!row_buf[0] || !row_buf[1]) return;
        memset(snap, 0, sizeof(snap));
        next_row = 0;

        FM6373Bus::config_t cfg;
        cfg.bus_freq = 4000000;
        cfg.pin_wr = PIN_CLK;
        cfg.pin_rd = -1;
        cfg.pin_rs = -1;
        cfg.pin_data[0] = PIN_R0;
        cfg.pin_data[1] = PIN_G0;
        cfg.pin_data[2] = PIN_B0;
        cfg.pin_data[3] = PIN_R1;
        cfg.pin_data[4] = PIN_G1;
        cfg.pin_data[5] = PIN_B1;
        cfg.pin_data[6] = PIN_LAT;
        cfg.pin_data[7] = PIN_OE;
        cfg.pin_data[8] = PIN_A;
        cfg.pin_data[9] = PIN_B;
        cfg.pin_data[10] = PIN_C;
        for (int i = 11; i < 16; ++i) cfg.pin_data[i] = -1;
        cfg.invert_pclk = false;

        bus.config(cfg);
        bool ok = bus.init();
        if (!ok) return;
        bus.begin_row_engine(row_buf[0], row_buf[1], ROW_WORDS * 2, fill_cb, this);
    }

    void clear() override {
        if (canvas) canvas->clear();
        if (backbuff) backbuff->clear();
    }

    uint8_t brightness(uint8_t b) override {
#ifdef FM6373_DEMO_TEST
        _brt = 255; (void)b; return 255;
#else
        _brt = b; return b;
#endif
    }

    void doubleBuffer(bool active) override {
        if (active && !backbuff) {
            backbuff = std::make_shared<PixelDataBuffer<CRGB>>(canvas->size());
            return;
        }
        if (!active && backbuff) {
            backbuff.reset();
            _active_buff = true;
        }
    }
    bool doubleBuffer() const override { return (bool)backbuff; }
    void flipBuffer() override { if (backbuff) canvas->swap(*backbuff); }
    bool toggleBuffer() override {
        if (backbuff) _active_buff = !_active_buff;
        return _active_buff;
    }

    std::shared_ptr<PixelDataBuffer<CRGB>> getBuffer() override { return canvas; }
    std::shared_ptr<PixelDataBuffer<CRGB>> getBackBuffer() override { return backbuff ? backbuff : canvas; }
    std::shared_ptr<PixelDataBuffer<CRGB>> getActiveBuffer() override {
        return (_active_buff || !backbuff) ? canvas : backbuff;
    }
    void copyBack2Front() override { if (backbuff) *canvas = *backbuff; }
    void copyFront2Back() override { if (backbuff) *backbuff = *canvas; }
};
