#include "ESP32_DP3264S.h"
#include <soc/gpio_struct.h>

// ---- pins (ESP32-S3-N16R8, all < 32) ----
static const int PIN_R0  = 4;
static const int PIN_G0  = 5;
static const int PIN_B0  = 6;
static const int PIN_R1  = 7;
static const int PIN_G1  = 8;
static const int PIN_B1  = 9;
static const int PIN_CLK = 10;
static const int PIN_LAT = 11;
static const int PIN_OE  = 12;
static const int PIN_A   = 13;
static const int PIN_B   = 14;
static const int PIN_C   = 15;
static const int PIN_D   = 16;

static const uint32_t M_R0  = 1u << PIN_R0;
static const uint32_t M_G0  = 1u << PIN_G0;
static const uint32_t M_B0  = 1u << PIN_B0;
static const uint32_t M_R1  = 1u << PIN_R1;
static const uint32_t M_G1  = 1u << PIN_G1;
static const uint32_t M_B1  = 1u << PIN_B1;
static const uint32_t M_CLK = 1u << PIN_CLK;
static const uint32_t M_LAT = 1u << PIN_LAT;
static const uint32_t M_OE  = 1u << PIN_OE;
static const uint32_t M_A   = 1u << PIN_A;
static const uint32_t M_B   = 1u << PIN_B;
static const uint32_t M_C   = 1u << PIN_C;
static const uint32_t M_D   = 1u << PIN_D;

static const uint32_t RGB_MASK = M_R0 | M_G0 | M_B0 | M_R1 | M_G1 | M_B1;
static const uint32_t MUX_MASK[4] = { M_A, M_B, M_C, M_D };
static uint32_t MUX_ON[16];
static uint32_t MUX_OFF[16];

// 13 регистров DP3264S: 0x020f = 16 scan, 0x0C1C = mode 0.
static const uint16_t kRegs[13] = {
    0x1100, 0x020f, 0x033f, 0x043f, 0x0504, 0x0642, 0x0700,
    0x08BF, 0x0960, 0x0ABE, 0x0B8B, 0x0C1C, 0x0D12
};

#define SET(m) (GPIO.out_w1ts = (m))
#define CLR(m) (GPIO.out_w1tc = (m))

// Diagnostic: extra delay after CLK low, in busy-loop iterations.
// 0 = normal speed. Used to check whether marginal 3.3V signals cause artifacts.
#ifndef DP3264S_SLOW_CLK
#define DP3264S_SLOW_CLK 0
#endif

// Задержка на бит. При 240 МГц 8 nop ≈ 33 нс; подобрать при необходимости.
#define BIT_DELAY() __asm__ volatile("")

ESP32_DP3264S::ESP32_DP3264S() : GFXcanvas16(128, 64) {
}

void ESP32_DP3264S::buildExpand() {
    for (int i = 0; i < 256; i++) {
        uint32_t m = 0;
        if (i & 0x01) m |= M_R0;
        if (i & 0x02) m |= M_G0;
        if (i & 0x04) m |= M_B0;
        if (i & 0x08) m |= M_R1;
        if (i & 0x10) m |= M_G1;
        if (i & 0x20) m |= M_B1;
        expand[i] = m;
    }
}

void ESP32_DP3264S::begin() {
    const int pins[] = {
        PIN_R0, PIN_G0, PIN_B0, PIN_R1, PIN_G1, PIN_B1,
        PIN_CLK, PIN_LAT, PIN_OE, PIN_A, PIN_B, PIN_C, PIN_D
    };
    // OE активен высоким уровнем: сначала гасим панель, чтобы не было
    // случайных вспышек при инициализации, затем настраиваем остальные линии.
    pinMode(PIN_OE, OUTPUT);
    digitalWrite(PIN_OE, HIGH);
    for (int p : pins) {
        if (p == PIN_OE) continue;
        pinMode(p, OUTPUT);
        digitalWrite(p, LOW);
    }

    buildExpand();

    // precompute A-D bit masks so a row change is two GPIO writes,
    // not four independent pin writes
    for (uint8_t r = 0; r < 16; ++r) {
        uint32_t on = 0, off = 0;
        for (uint8_t j = 0; j < 4; ++j) {
            if (r & (1u << j)) on |= MUX_MASK[j];
            else off |= MUX_MASK[j];
        }
        MUX_ON[r] = on;
        MUX_OFF[r] = off;
    }

    for (int i = 0; i < 13; i++) {
        sendFramePrefix();
        delay(30);
    }

    fillScreen(0);
    show();
}

void ESP32_DP3264S::sendFramePrefix() {
    sendVsync();
    sendClocks(16);
    sendLatches(14);
    sendClocks(8);
    sendToAllRGB(kRegs[configIndex], 5);
    sendClocks(8);
    configIndex++;
    if (configIndex >= 13) configIndex = 0;
}

IRAM_ATTR void ESP32_DP3264S::sendBit(uint32_t dataMask) {
    // данные и CLK поднимаем одной записью: экономит ~60 нс на бит
    GPIO.out_w1ts = dataMask | M_CLK;
    __asm__ volatile("nop;nop;nop;nop;");
    CLR(RGB_MASK | M_CLK);
#if DP3264S_SLOW_CLK > 0
    for (volatile int i = 0; i < DP3264S_SLOW_CLK; ++i) { __asm__ volatile("nop"); }
#endif
    BIT_DELAY();
}

IRAM_ATTR void ESP32_DP3264S::sendClocks(uint16_t n) {
    CLR(RGB_MASK | M_CLK);
    while (n--) {
        SET(M_CLK);
        CLR(M_CLK);
        BIT_DELAY();
    }
}

void ESP32_DP3264S::sendLatches(uint16_t n) {
    CLR(RGB_MASK | M_CLK);
    SET(M_LAT);
    while (n--) {
        SET(M_CLK);
        CLR(M_CLK);
        BIT_DELAY();
    }
    CLR(M_LAT);
}

void ESP32_DP3264S::sendVsync() {
    CLR(RGB_MASK | M_CLK);
    SET(M_CLK);
    sendLatches(3);
}

void ESP32_DP3264S::sendToAllRGB(uint16_t data, uint16_t latches) {
    CLR(RGB_MASK | M_CLK);
    for (uint16_t i = 0; i < 256; i++) {
        if (i == (256 - latches)) SET(M_LAT);
        if ((data << (i & 15)) & 0x8000) SET(RGB_MASK);
        else CLR(RGB_MASK);
        SET(M_CLK);
        CLR(M_CLK);
        BIT_DELAY();
    }
    CLR(M_LAT);
    CLR(RGB_MASK);
}

IRAM_ATTR void ESP32_DP3264S::setMux(uint8_t row) {
    GPIO.out_w1ts = MUX_ON[row & 0x0F];
    GPIO.out_w1tc = MUX_OFF[row & 0x0F];
}

IRAM_ATTR void ESP32_DP3264S::sendPixel(const uint32_t bits[16], bool latch) {
    for (uint8_t i = 0; i < 16; i++) {
        if (latch && i == 15) SET(M_LAT);
        sendBit(bits[i]);
        if (latch && i == 15) CLR(M_LAT);
    }
}

void ESP32_DP3264S::show() {
    uint16_t* buf = getBuffer();
    if (!buf) return;

    sendFramePrefix();

    uint8_t row = 1;
    setMux(0);

    SET(M_OE);
    sendClocks(12);
    CLR(M_OE);

    uint16_t clk_count = 16;

    for (uint8_t y = 0; y < 16; y++) {
        for (uint8_t x = 0; x < 16; x++) {
            for (uint8_t sect = 0; sect < 16; sect++) {
                uint16_t o = x + (uint16_t)sect * 16;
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

                uint16_t cT = buf[(uint16_t)Yt * 128 + X];
                uint16_t cB = buf[(uint16_t)Yb * 128 + X];

                uint8_t rT = ((cT >> 11) & 0x1F) >> 1;
                uint8_t gT = ((cT >> 5) & 0x3F) >> 2;
                uint8_t bT = (cT & 0x1F) >> 1;
                uint8_t rB = ((cB >> 11) & 0x1F) >> 1;
                uint8_t gB = ((cB >> 5) & 0x3F) >> 2;
                uint8_t bB = (cB & 0x1F) >> 1;

                uint32_t bits[16] = {0};

                for (uint8_t p = 0; p < 4; p++) {
                    uint8_t byte =
                        ((rT >> p) & 1) |
                        (((gT >> p) & 1) << 1) |
                        (((bT >> p) & 1) << 2) |
                        (((rB >> p) & 1) << 3) |
                        (((gB >> p) & 1) << 4) |
                        (((bB >> p) & 1) << 5);
                    bits[5 + (3 - p)] = expand[byte];
                }

                if (clk_count == 112) {
                    portDISABLE_INTERRUPTS();
                    setMux(row);
                    portENABLE_INTERRUPTS();
                    row++;
                    if (row >= 16) row = 0;
                }
                if (clk_count == 128) SET(M_OE);

                sendPixel(bits, sect == 15);

                if (clk_count == 128) {
                    CLR(M_OE);
                    clk_count = 0;
                }
                clk_count += 16;
            }
        }
    }

    // Строчный суффикс: 64 прохода x 16 строк, OE 4/12 DCLK, слот 64 DCLK.
    for (uint16_t pass = 0; pass < 32; pass++) {
        for (uint8_t r = 0; r < 16; r++) {
            portDISABLE_INTERRUPTS();
            setMux(r);
            SET(M_OE);
            portENABLE_INTERRUPTS();
            if (pass == 0 && r == 0) {
                sendClocks(12);
                CLR(M_OE);
                sendClocks(52);
            } else {
                sendClocks(4);
                CLR(M_OE);
                sendClocks(60);
            }
        }
    }

    CLR(M_OE);
}
