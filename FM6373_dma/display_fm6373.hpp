/*
 * FM6373 128x64 (1/64 scan, TC7559KB) backend for FireLamp_JeeUI.
 *
 * Working S-PWM path (same as FM6373_DMA.ino):
 *   - LCD_CAM + GDMA (FM6373Bus) streams the panel bus continuously.
 *   - The 143353-word frame is generated on the fly from a 128x64 RGB
 *     framebuffer. The scan timing (LAT/OE/A/B/C) comes from the captured
 *     skeleton in frame_data.h; only the RGB data bits are replaced.
 *   - 11-bit S-PWM greyscale, full 128-pixel row on both RGB lanes.
 *   - engine_show() snapshots the canvas into a back buffer; the snapshot is
 *     swapped at the stream frame boundary, so there is no tearing.
 *
 * PCLK is 820 kHz: the LCD_CAM divider must be derived from bus_freq. The old
 * 10 MHz default made the 2-clock row-select pulses too short for the TC7559
 * shift register and the image was stretched.
 */
#pragma once

#include <memory>
#include <mutex>
#include <cstring>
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
    static constexpr uint16_t W_SCAN_MASK = W_LAT | W_OE | W_A | W_B | W_C;

    static constexpr int CHIPS = 8;
    // Two DMA descriptors per buffer (FM_DMA_MAX = 4092 bytes each).
    static constexpr int ROW_WORDS = 4092;

    // One captured reference frame: 64 rows x 2048 clocks + free-run tail.
    static constexpr uint32_t UPLOAD_CLOCKS = 64u * 2048u;   // 131072
    static constexpr uint32_t FRAME_CLOCKS  = 143353u;

    // FM6373 register profile: 64S DP32020B (register-config 1).
    static const uint16_t *regR() {
        static const uint16_t r[47] = {
            0x0000,0x0100,0x023f,0x033f,0x0402,0x0508,0x0602,0x0710,
            0x0810,0x0900,0x0a00,0x0b00,0x0c01,0x0d03,0x0e02,0x0f11,
            0x10c2,0x1121,0x1201,0x1300,0x1400,0x1500,0x1600,0x17f0,
            0x181f,0x1900,0x1a1f,0x1b10,0x1cbe,0x1d0e,0x1e42,0x1f24,
            0x2008,0x2101,0x221c,0x5400,0x5400,0x5400,0x5400,0x5400,
            0x5403,0x5403,0x5403,0x5403,0x5403,0x5403,0x2300};
        return r;
    }
    static const uint16_t *regG() {
        static const uint16_t r[47] = {
            0x0000,0x0100,0x023f,0x033f,0x0402,0x0508,0x0602,0x0710,
            0x0810,0x0900,0x0a00,0x0b00,0x0c08,0x0d03,0x0e04,0x0f11,
            0x10c2,0x1121,0x1201,0x1300,0x1400,0x1500,0x1600,0x17f0,
            0x181f,0x1950,0x1a1f,0x1b10,0x1cbe,0x1d0e,0x1e46,0x1f20,
            0x2008,0x2101,0x221c,0x5400,0x5400,0x5400,0x5400,0x5400,
            0x5403,0x5403,0x5403,0x5403,0x5403,0x5403,0x2300};
        return r;
    }
    static const uint16_t *regB() {
        static const uint16_t r[47] = {
            0x0000,0x0100,0x023f,0x033f,0x0402,0x0508,0x0602,0x0710,
            0x0810,0x0900,0x0a00,0x0b00,0x0c08,0x0d01,0x0e04,0x0f11,
            0x10c2,0x1121,0x1201,0x1300,0x1400,0x1500,0x1600,0x17f0,
            0x181f,0x1900,0x1a1f,0x1b10,0x1cbe,0x1d0e,0x1e48,0x1f20,
            0x2010,0x2101,0x221c,0x5400,0x5400,0x5400,0x5400,0x5400,
            0x5403,0x5403,0x5403,0x5403,0x5403,0x5403,0x2300};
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
    volatile size_t next_off = 0;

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

    // Scan timing of the reference frame (LAT/OE/A/C), synthesized instead of
    // keeping a 287 KB lookup table:
    //   A  : 2 clocks, rising every 112 clocks (phase 91)
    //   C  : added on every 64th A pulse (row-register wrap)
    //   OE : 4 clocks at phase 100
    //   LAT: every 128 clocks, upload only (free-run latches no data)
    inline uint16_t scan_bits(uint32_t t) const {
        const uint32_t ph = t % 112;
        uint16_t w = 0;
        if (ph == 91 || ph == 92) {
            w |= W_A;
            if ((((t - 91) / 112) & 63) == 63) w |= W_C;
        }
        if (ph >= 100 && ph <= 103) w |= W_OE;
        if (t < UPLOAD_CLOCKS && (t & 127) == 127) w |= W_LAT;
        return w;
    }

    // One clock of the SPWM stream: scan timing + generated RGB.
    inline uint16_t gen_word(uint32_t t) const {
        uint16_t w = scan_bits(t);

        const uint32_t r = t >> 11;              // physical row 0..63
        if (r < H) {
            // The scan pipeline shows logical row r on physical row r-1.
            const uint32_t rd = (r + 1) & (H - 1);
            const uint32_t p  = t & 2047;
            const uint32_t ch = p >> 7;          // 0..15
            const uint32_t k  = (p >> 4) & 7;    // chip 0..7
            const int vb = 10 - (int)(p & 15);   // 11-bit value bit, <0 => zero
            if (vb >= 0) {
                // Full 128-pixel row on both lanes (8 chips x 16 channels).
                const uint32_t x = (k << 4) + ch;
                const CRGB c = snap[snap_idx][rd * W + x];
                const uint32_t vr = (uint32_t)c.r << 3;
                const uint32_t vg = (uint32_t)c.g << 3;
                const uint32_t vbb = (uint32_t)c.b << 3;
                if ((vr >> vb) & 1)  w |= W_R0 | W_R1;
                if ((vg >> vb) & 1)  w |= W_G0 | W_G1;
                if ((vbb >> vb) & 1) w |= W_B0 | W_B1;
            }
        }
        return w;
    }

    static void fill_cb(uint16_t *buf, void *arg) {
        auto *e = static_cast<FM6373_DisplayEngine *>(arg);
        const size_t off = e->next_off;

        if (off + ROW_WORDS >= (size_t)FRAME_CLOCKS) {
            // Stream frame boundary: publish the latest snapshot.
            portENTER_CRITICAL(&e->snap_mux);
            if (e->snap_ready && !e->snap_writing) {
                e->snap_idx = 1 - e->snap_idx;
                e->snap_ready = false;
            }
            portEXIT_CRITICAL(&e->snap_mux);
        }

        uint32_t t = (uint32_t)off;
        for (int i = 0; i < ROW_WORDS; ++i) {
            buf[i] = e->gen_word(t);
            if (++t >= FRAME_CLOCKS) t = 0;
        }
        e->next_off = off + ROW_WORDS;
        if (e->next_off >= (size_t)FRAME_CLOCKS) e->next_off -= (size_t)FRAME_CLOCKS;
    }

    void engine_show() override {
        const auto &src = (_active_buff || !backbuff) ? canvas->data() : backbuff->data();

        portENTER_CRITICAL(&snap_mux);
        snap_writing = true;
        const int w = 1 - snap_idx;
        portEXIT_CRITICAL(&snap_mux);

        CRGB *dst = snap[w];
        if (_brt == 255) {
            memcpy(dst, src.data(), sizeof(CRGB) * W * H);
        } else {
            for (size_t i = 0; i < (size_t)W * H; ++i) {
                dst[i].r = (uint8_t)((uint16_t)src[i].r * _brt / 255);
                dst[i].g = (uint8_t)((uint16_t)src[i].g * _brt / 255);
                dst[i].b = (uint8_t)((uint16_t)src[i].b * _brt / 255);
            }
        }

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

        // Seed the TC7559 row shift register with one token.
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
        next_off = 0;

        FM6373Bus::config_t cfg;
        cfg.bus_freq = 820000;   // matches the working Pi reference timing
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
        if (!bus.init()) return;
        bus.begin_row_engine(row_buf[0], row_buf[1], ROW_WORDS * 2, fill_cb, this);
    }

    void clear() override {
        if (canvas) canvas->clear();
        if (backbuff) backbuff->clear();
    }

    uint8_t brightness(uint8_t b) override {
        _brt = b;
        return b;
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
