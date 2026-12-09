/*
 * FM6373 128x64 bit-bang backend for FireLamp_JeeUI.
 *
 * Optimised vs the first test sketch: the RGB value is written once per
 * pixel and only the clock is toggled 16 times, so a full row is shifted
 * much faster than the naive per-bit setRGB() loop.
 *
 * A dedicated refresh task runs the scan on PRO_CPU; the effect worker only
 * updates a snapshot of the canvas, so the panel timing does not depend on
 * the effect render time.
 */
#pragma once

#include <memory>
#include <algorithm>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <Arduino.h>
#include <soc/gpio_struct.h>
#include "ledfb_esp32.hpp"

class FM6373BB_DisplayEngine : public DisplayEngine<CRGB> {
public:
    static constexpr int W = 128;
    static constexpr int H = 64;

private:
    static constexpr int PIN_R0 = 4, PIN_G0 = 5, PIN_B0 = 6;
    static constexpr int PIN_R1 = 7, PIN_G1 = 8, PIN_B1 = 9;
    static constexpr int PIN_CLK = 10, PIN_LAT = 11, PIN_OE = 12;
    static constexpr int PIN_A = 13, PIN_B = 14, PIN_C = 15;

    static constexpr uint32_t M_R0 = 1u << PIN_R0, M_G0 = 1u << PIN_G0, M_B0 = 1u << PIN_B0;
    static constexpr uint32_t M_R1 = 1u << PIN_R1, M_G1 = 1u << PIN_G1, M_B1 = 1u << PIN_B1;
    static constexpr uint32_t M_CLK = 1u << PIN_CLK, M_LAT = 1u << PIN_LAT, M_OE = 1u << PIN_OE;
    static constexpr uint32_t M_A = 1u << PIN_A, M_B = 1u << PIN_B, M_C = 1u << PIN_C;
    static constexpr uint32_t RGB_MASK = M_R0 | M_G0 | M_B0 | M_R1 | M_G1 | M_B1;

    static inline uint32_t s_rgb_mask[64];
    static inline bool s_mask_ready = false;

    static inline void gpio_high(uint32_t m) { GPIO.out_w1ts = m; }
    static inline void gpio_low(uint32_t m) { GPIO.out_w1tc = m; }
    static inline void set_rgb(uint8_t v) {
        const uint32_t m = s_rgb_mask[v & 0x3f];
        GPIO.out_w1ts = m;
        GPIO.out_w1tc = RGB_MASK & ~m;
    }
    static inline void pulse_clk() {
        GPIO.out_w1ts = M_CLK;
        GPIO.out_w1tc = M_CLK;
    }
    static inline void oe_on()  { gpio_low(M_OE); }
    static inline void oe_off() { gpio_high(M_OE); }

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

    // FM6373 register init (same regtype6 profile as the test firmware)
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

    static void send_clocks(uint16_t n) { gpio_low(RGB_MASK); while (n--) pulse_clk(); }
    static void send_latches(uint16_t n) {
        gpio_low(RGB_MASK); gpio_high(M_LAT);
        while (n--) pulse_clk();
        gpio_low(M_LAT);
    }
    static void send_vsync() { gpio_low(RGB_MASK); pulse_clk(); send_latches(3); }
    static void send_word_all(uint16_t data, uint8_t latches) {
        gpio_low(RGB_MASK); gpio_low(M_LAT);
        for (int i = 0; i < 128; ++i) {
            if (i == 128 - latches) gpio_high(M_LAT);
            const uint8_t bit = (data >> (15 - (i & 15))) & 1;
            set_rgb(bit ? 0x3f : 0x00);
            pulse_clk();
        }
        gpio_low(M_LAT); gpio_low(RGB_MASK);
    }
    static void send_word_rgb(uint16_t r, uint16_t g, uint16_t b, uint8_t latches) {
        gpio_low(RGB_MASK); gpio_low(M_LAT);
        for (int i = 0; i < 128; ++i) {
            if (i == 128 - latches) gpio_high(M_LAT);
            const uint8_t bit = 15 - (i & 15);
            const uint8_t rb = (r >> bit) & 1, gb = (g >> bit) & 1, bb = (b >> bit) & 1;
            set_rgb(rb | (gb << 1) | (bb << 2) | (rb << 3) | (gb << 4) | (bb << 5));
            pulse_clk();
        }
        gpio_low(M_LAT); gpio_low(RGB_MASK);
    }
    static void send_config_word(uint8_t idx) {
        send_vsync();
        send_clocks(8); send_latches(11);
        send_clocks(8); send_latches(14);
        send_clocks(8);
        send_word_all(0x00aa, 5);
        send_word_all(0x01aa, 5);
        send_word_rgb(regR()[idx], regG()[idx], regB()[idx], 5);
        send_word_all(0x0055, 5);
        send_word_all(0x0155, 5);
        send_clocks(8);
    }

    inline static int s_last_row = -1;
    static void set_row(int row) {
        if (row == s_last_row) return;
        gpio_high(M_B);
        if (row == 0) gpio_high(M_C); else gpio_low(M_C);
        delayMicroseconds(2);
        gpio_high(M_A);
        delayMicroseconds(2);
        gpio_low(M_A);
        gpio_low(M_B);
        s_last_row = row;
    }

    std::shared_ptr<PixelDataBuffer<CRGB>> canvas;
    std::shared_ptr<PixelDataBuffer<CRGB>> backbuff;
    bool _active_buff = true;
    uint8_t _brt = 255;
    TaskHandle_t _task = nullptr;
    CRGB snap[2][W * H];
    volatile int snap_idx = 0;

    static void refresh_task(void *arg) {
        auto *e = static_cast<FM6373BB_DisplayEngine *>(arg);
        for (;;) {
            const CRGB *s = e->snap[e->snap_idx];
            for (int y = 0; y < H; ++y) {
                e->oe_off();
                set_row(y);

                gpio_low(M_LAT);
                const int sy = (y + 1) & (H - 1);
                for (int ch = 0; ch < 16; ++ch) {
                    for (int chip = 0; chip < 8; ++chip) {
                        const int x = chip * 16 + ch;
                        const CRGB px = s[(size_t)sy * W + x];
                        const uint8_t r = (uint16_t)px.r * e->_brt / 255;
                        const uint8_t g = (uint16_t)px.g * e->_brt / 255;
                        const uint8_t b = (uint16_t)px.b * e->_brt / 255;
                        const uint8_t lane = (r > 96) | (((g > 96) ? 1 : 0) << 1) | (((b > 96) ? 1 : 0) << 2);
                        set_rgb((uint8_t)(lane | (lane << 3)));
                        GPIO.out_w1ts = M_CLK; GPIO.out_w1tc = M_CLK;
                        GPIO.out_w1ts = M_CLK; GPIO.out_w1tc = M_CLK;
                        GPIO.out_w1ts = M_CLK; GPIO.out_w1tc = M_CLK;
                        GPIO.out_w1ts = M_CLK; GPIO.out_w1tc = M_CLK;
                        GPIO.out_w1ts = M_CLK; GPIO.out_w1tc = M_CLK;
                        GPIO.out_w1ts = M_CLK; GPIO.out_w1tc = M_CLK;
                        GPIO.out_w1ts = M_CLK; GPIO.out_w1tc = M_CLK;
                        GPIO.out_w1ts = M_CLK; GPIO.out_w1tc = M_CLK;
                        GPIO.out_w1ts = M_CLK; GPIO.out_w1tc = M_CLK;
                        GPIO.out_w1ts = M_CLK; GPIO.out_w1tc = M_CLK;
                        GPIO.out_w1ts = M_CLK; GPIO.out_w1tc = M_CLK;
                        GPIO.out_w1ts = M_CLK; GPIO.out_w1tc = M_CLK;
                        GPIO.out_w1ts = M_CLK; GPIO.out_w1tc = M_CLK;
                        GPIO.out_w1ts = M_CLK; GPIO.out_w1tc = M_CLK;
                        GPIO.out_w1ts = M_CLK; GPIO.out_w1tc = M_CLK;
                        GPIO.out_w1ts = M_CLK; GPIO.out_w1tc = M_CLK;
                    }
                    gpio_high(M_LAT); GPIO.out_w1ts = M_CLK; GPIO.out_w1tc = M_CLK; gpio_low(M_LAT);
                }

                oe_on();
                gpio_low(RGB_MASK);
                for (int k = 0; k < 200; ++k) pulse_clk();
                oe_off();
            }
            vTaskDelay(1);   // let IDLE/Wi-Fi run
        }
    }

    void engine_show() override {
        const auto &src = (_active_buff || !backbuff) ? canvas->data() : backbuff->data();
        const int w = 1 - snap_idx;
        for (size_t i = 0; i < (size_t)W * H; ++i) snap[w][i] = src[i];
        snap_idx = w;
    }

public:
    FM6373BB_DisplayEngine() {
        canvas = std::make_shared<PixelDataBuffer<CRGB>>((size_t)W * H);
        build_rgb_mask();

        pinMode(PIN_OE, OUTPUT); digitalWrite(PIN_OE, HIGH);
        const int pins[] = {PIN_R0, PIN_G0, PIN_B0, PIN_R1, PIN_G1, PIN_B1,
                            PIN_CLK, PIN_LAT, PIN_A, PIN_B, PIN_C};
        for (int p : pins) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
        oe_off();
        delay(10);
        for (int pass = 0; pass < 2; ++pass)
            for (int i = 0; i < 47; ++i) { send_config_word(i); delay(2); }

        xTaskCreatePinnedToCore(refresh_task, "fm6373bb", 4096, this, 20, &_task, 0);
    }

    void clear() override {
        if (canvas) canvas->clear();
        if (backbuff) backbuff->clear();
    }
    uint8_t brightness(uint8_t b) override { _brt = b; return b; }

    void doubleBuffer(bool active) override {
        if (active && !backbuff) { backbuff = std::make_shared<PixelDataBuffer<CRGB>>(canvas->size()); return; }
        if (!active && backbuff) { backbuff.reset(); _active_buff = true; }
    }
    bool doubleBuffer() const override { return (bool)backbuff; }
    void flipBuffer() override { if (backbuff) canvas->swap(*backbuff); }
    bool toggleBuffer() override { if (backbuff) _active_buff = !_active_buff; return _active_buff; }

    std::shared_ptr<PixelDataBuffer<CRGB>> getBuffer() override { return canvas; }
    std::shared_ptr<PixelDataBuffer<CRGB>> getBackBuffer() override { return backbuff ? backbuff : canvas; }
    std::shared_ptr<PixelDataBuffer<CRGB>> getActiveBuffer() override {
        return (_active_buff || !backbuff) ? canvas : backbuff;
    }
    void copyBack2Front() override { if (backbuff) *canvas = *backbuff; }
    void copyFront2Back() override { if (backbuff) *backbuff = *canvas; }
};
