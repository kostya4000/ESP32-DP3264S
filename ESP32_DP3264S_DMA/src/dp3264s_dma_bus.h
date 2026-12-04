#pragma once

#include <stdint.h>
#include <stddef.h>
#include <esp_err.h>
#include <soc/lcd_cam_struct.h>
#include <esp_private/gdma.h>
#include <hal/dma_types.h>

// ESP32-S3 LCD_CAM (i8080 16-bit) + GDMA transport for the DP3264S panel.
//
// The panel's CLK is driven as a normal data bit, while the LCD PCLK output is
// routed to an unused pin and is NOT connected to the panel. One 16-bit LCD
// word is emitted per half of a panel clock.

struct DP3264S_DMA_Pins {
    int8_t r0   = 4;
    int8_t g0   = 5;
    int8_t b0   = 6;
    int8_t r1   = 7;
    int8_t g1   = 8;
    int8_t b1   = 9;
    int8_t clk  = 10;
    int8_t lat  = 11;
    int8_t oe   = 12;
    int8_t a    = 13;
    int8_t b    = 14;
    int8_t c    = 15;
    int8_t d    = 16;
    int8_t pclk = 17;   // LCD PCLK, not connected to the panel
};

class DP3264S_DMA_Bus {
public:
    struct Config {
        DP3264S_DMA_Pins pins;
        // 4-5 MHz is stable on the tested 128x64 DP3264S panel.
        uint32_t pclk_hz = 5000000;
    };

    DP3264S_DMA_Bus() = default;
    ~DP3264S_DMA_Bus();

    DP3264S_DMA_Bus(const DP3264S_DMA_Bus &) = delete;
    DP3264S_DMA_Bus &operator=(const DP3264S_DMA_Bus &) = delete;

    // Must be called once before send().
    esp_err_t begin(const Config &cfg);
    void end();

    // Sends one finished LCD stream. Blocking: waits for the transfer to end.
    // Must be called from a FreeRTOS task (not from an ISR).
    esp_err_t send(const void *data, size_t bytes);

    uint32_t pclkHz() const { return _pclk_hz; }

private:
    bool allocate_descriptors(size_t count);
    esp_err_t transfer_start();

    Config _cfg{};
    lcd_cam_dev_t *_dev = nullptr;
    gdma_channel_handle_t _dma_chan = nullptr;
    dma_descriptor_t *_desc = nullptr;
    uint32_t _desc_count = 0;
    uint32_t _desc_alloc = 0;
    uint32_t _pclk_hz = 0;
    uint32_t _last_xfer_us = 0;
};
