#pragma once

#include <Arduino.h>
#include <mutex>

#include "dp3264s_dma_bus.h"

// Double-buffered LCD_CAM/GDMA driver for a 128x64 DP3264S S-PWM panel.
//
// The panel is refreshed by two background tasks:
//   * builder: turns the latest RGB565 frame into a 394 KB LCD stream in PSRAM;
//   * sender:  feeds that stream to LCD_CAM/GDMA with send_stuff_once().
//
// Usage:
//   DP3264S_DMA panel;
//   if (!panel.begin()) { /* no PSRAM / DMA init failed */ }
//   uint16_t* fb = panel.buffer();   // 128*64 RGB565
//   // ... draw ...
//   panel.show();                    // publish the frame
class DP3264S_DMA {
public:
    static constexpr int WIDTH = 128;
    static constexpr int HEIGHT = 64;
    using Pins = DP3264S_DMA_Pins;

    DP3264S_DMA() = default;
    ~DP3264S_DMA();

    DP3264S_DMA(const DP3264S_DMA &) = delete;
    DP3264S_DMA &operator=(const DP3264S_DMA &) = delete;

    // pclk_hz: 4-5 MHz is stable on the tested panel. PSRAM is required.
    // core: FreeRTOS core for both worker tasks (0 by default).
    bool begin(const Pins &pins = Pins(), uint32_t pclk_hz = 5000000,
               int core = 0);
    void end();

    bool ready() const { return _ready; }

    // Internal user frame (128*64 RGB565). Draw here, then call show().
    uint16_t *buffer() { return _user; }

    // Copy buffer() into the frame consumed by the builder.
    void show();

    // Copy an external 128*64 RGB565 frame and publish it.
    void show(const uint16_t *frame);

    // Optional global brightness scale (0..255, default 255 = unchanged).
    // The DMA path is hardware-timed and can look brighter than a CPU
    // bit-banged driver; use this to match the desired level.
    void setBrightness(uint8_t level) { _brightness = level; }
    uint8_t brightness() const { return _brightness; }

    // Measured panel update rate, frames per second.
    float fps() const { return _fps; }

    uint32_t pclkHz() const { return _bus.pclkHz(); }

private:
    static constexpr size_t SLOT_WORDS = 200000;   // one 197300-word frame
    static constexpr size_t SLOTS = 3;

    static void builderTask(void *arg);
    static void senderTask(void *arg);
    static void flushSlot(const void *p, size_t bytes);

    uint16_t *slot(size_t i) { return _slots + i * SLOT_WORDS; }

    DP3264S_DMA_Bus _bus;
    uint16_t *_slots = nullptr;

    uint16_t _user[WIDTH * HEIGHT] = {};
    uint16_t _frame[WIDTH * HEIGHT] = {};
    uint16_t _build_a[WIDTH * HEIGHT] = {};
    uint16_t _build_b[WIDTH * HEIGHT] = {};
    volatile uint32_t _frame_seq = 0;
    volatile uint32_t _built_seq = 0;

    std::mutex _frameMtx;
    std::mutex _slotMtx;

    volatile uint8_t _state[SLOTS] = {0};   // 0 free, 1 building, 2 ready, 3 sending
    size_t _words[SLOTS] = {0};
    uint8_t _cfg = 0;

    TaskHandle_t _builder = nullptr;
    TaskHandle_t _sender = nullptr;

    bool _ready = false;
    int _core = 0;
    uint8_t _brightness = 255;
    volatile uint32_t _sent = 0;
    volatile float _fps = 0.0f;
    uint32_t _fpsT = 0;
    uint32_t _fpsN = 0;
};
