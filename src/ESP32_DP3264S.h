#pragma once

#include <Arduino.h>
#include <Adafruit_GFX.h>

// Пины ESP32-S3-N16R8 (все < 32, один регистр GPIO).
// Подключение панели:
//   R0=4  G0=5  B0=6  R1=7  G1=8  B1=9
//   CLK=10  LAT=11  OE=12  A=13  B=14  C=15  D=16
class ESP32_DP3264S : public GFXcanvas16 {
public:
    ESP32_DP3264S();

    void begin();
    void show();

    static uint16_t Color888(uint8_t r, uint8_t g, uint8_t b) {
        return ((uint16_t)(r & 0xF8) << 8) |
               ((uint16_t)(g & 0xFC) << 3) |
               ((uint16_t)b >> 3);
    }

private:
    void buildExpand();
    void sendFramePrefix();
    void sendBit(uint32_t dataMask);
    void sendClocks(uint16_t n);
    void sendLatches(uint16_t n);
    void sendVsync();
    void sendToAllRGB(uint16_t data, uint16_t latches);
    void setMux(uint8_t row);
    void sendPixel(const uint32_t bits[16], bool latch);

    uint32_t expand[256];
    uint8_t configIndex = 0;
};
