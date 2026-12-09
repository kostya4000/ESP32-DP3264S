/*
 * FM6373 / TC7559KB test panel — ESP32-S3
 *
 * Panel: P2.5 128x64 (2020) 128x64-2L64S-V1.0
 *   column driver : FM6373 (S-PWM, 16-bit grayscale, 1/64 scan)
 *   row driver    : TC7559KB (595-type serial shift register, 8 x 8 = 64 rows)
 *   input buffer  : 74HC245 (use 74HCT245 between ESP32 and panel for 3.3V -> 5V)
 *
 * Wiring (same GPIO as the DP3264S panel, D is not used):
 *   R0 G0 B0  -> GPIO4  GPIO5  GPIO6
 *   R1 G1 B1  -> GPIO7  GPIO8  GPIO9
 *   CLK LAT OE-> GPIO10 GPIO11 GPIO12
 *   A  B  C   -> GPIO13 GPIO14 GPIO15   (TC7559: A=LCK, B=BK, C=DIN)
 *   D         -> not connected
 *
 * This is an experimental first-light sketch. It initialises the FM6373 with
 * the "P2.5 / FM6373 / TC7559KB / 1/64" register profile (regtype6) and scans
 * a test image (colour bars + border + moving marker).
 *
 * Only one panel should be connected to the ESP32 at a time.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <soc/gpio_struct.h>
#include "gdma_lcd_parallel16.hpp"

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
static constexpr int PIN_A   = 13;   // TC7559 LCK
static constexpr int PIN_B   = 14;   // TC7559 BK
static constexpr int PIN_C   = 15;   // TC7559 DIN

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

// OE is active low on this panel: high = blank, low = display.
static constexpr bool OE_ACTIVE_LOW = true;

static constexpr int PANEL_W = 128;
static constexpr int PANEL_H = 64;

// Panel geometry
static constexpr int CHIPS_PER_ROW = 8;       // 128 px / 16 channels
static constexpr int ROW_CLKS = PANEL_H;

// Data layout: if the left half is dark and the right half works, the panel's
// two RGB lanes are swapped relative to the SPWM layout-1 convention.
static constexpr bool SWAP_LANES = true;
// Chip order inside each lane. Try true if the columns are mirrored in blocks.
static constexpr bool REVERSE_CHIPS = false;

// Display time per scan row, microseconds. With the data transfer itself
// taking ~70 us per row, 0 here gives ~200 Hz frame rate.
static constexpr uint32_t ROW_US = 0;

// OE / GCLK timing: short blank pulse, then a long display-on window.
static constexpr int OE_PRE_CLKS  = 4;
static constexpr int OE_ON_CLKS   = 60;
static constexpr int OE_POST_CLKS = 4;

// ---------------------------------------------------------------------------
// FM6373 register profile: P2.5 - FM6373 - TC7559KB - 1/64 (regtype6)
// 47 words per colour channel; one word is re-sent per frame.
// ---------------------------------------------------------------------------
static const uint16_t REG_R[47] = {
    0x0000, 0x0100, 0x023f, 0x031f, 0x0402, 0x0508, 0x0602, 0x0716,
    0x0816, 0x0900, 0x0a00, 0x0b00, 0x0c0b, 0x0d01, 0x0e04, 0x0f3f,
    0x10c2, 0x1121, 0x1201, 0x1300, 0x1400, 0x1500, 0x1600, 0x17f0,
    0x181f, 0x1900, 0x1a1f, 0x1b10, 0x1cd4, 0x1d06, 0x1e42, 0x1f20,
    0x2044, 0x2101, 0x221c, 0x7000, 0x7100, 0x7200, 0x7300, 0x7400,
    0xf000, 0xf100, 0xf200, 0xf300, 0xf400, 0xf500, 0x2300,
};
static const uint16_t REG_G[47] = {
    0x0000, 0x0100, 0x023f, 0x031f, 0x0402, 0x0508, 0x0602, 0x0716,
    0x0816, 0x0900, 0x0a00, 0x0b00, 0x0c0d, 0x0d01, 0x0e04, 0x0f3f,
    0x10c2, 0x1121, 0x1201, 0x1300, 0x1400, 0x1500, 0x1600, 0x17f0,
    0x181f, 0x1990, 0x1a1f, 0x1b10, 0x1cd4, 0x1d32, 0x1e4b, 0x1f20,
    0x204d, 0x2101, 0x221c, 0x7000, 0x7100, 0x7200, 0x7300, 0x7400,
    0xf000, 0xf100, 0xf200, 0xf300, 0xf400, 0xf500, 0x2300,
};
static const uint16_t REG_B[47] = {
    0x0000, 0x0100, 0x023f, 0x031f, 0x0402, 0x0508, 0x0602, 0x0716,
    0x0816, 0x0900, 0x0a00, 0x0b00, 0x0c11, 0x0d00, 0x0e04, 0x0f3f,
    0x10c2, 0x1121, 0x1201, 0x1300, 0x1400, 0x1500, 0x1600, 0x17f0,
    0x181f, 0x1980, 0x1a1f, 0x1b10, 0x1ccf, 0x1d3a, 0x1e4c, 0x1f20,
    0x204d, 0x2101, 0x221c, 0x7000, 0x7100, 0x7200, 0x7300, 0x7400,
    0xf000, 0xf100, 0xf200, 0xf300, 0xf400, 0xf500, 0x2300,
};

// ---------------------------------------------------------------------------
// Low level GPIO
// ---------------------------------------------------------------------------
static uint32_t s_rgb_mask[64];   // 6-bit colour -> pin mask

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

static inline void oe_on()  { if (OE_ACTIVE_LOW) gpio_low(M_OE);  else gpio_high(M_OE);  }
static inline void oe_off() { if (OE_ACTIVE_LOW) gpio_high(M_OE); else gpio_low(M_OE);   }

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

// Send one 16-bit word to every chip on both lanes (all RGB pins together).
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

// Send three different 16-bit words to the R, G and B lanes.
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

// One config register word: VSYNC + PRE_ACT + register + lock sequence.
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
// Row shift register TC7559KB (A=LCK, B=BK, C=DIN)
// A single '1' walks through the 64-bit chain.
// ---------------------------------------------------------------------------
static int s_last_row = -1;

static void set_row(int row) {
    if (row == s_last_row) return;
    gpio_high(M_B);                        // BK / latch high
    if (row == 0) gpio_high(M_C);          // DIN = 1 on wrap
    else          gpio_low(M_C);
    delayMicroseconds(2);
    gpio_high(M_A);                        // LCK pulse
    delayMicroseconds(2);
    gpio_low(M_A);
    gpio_low(M_B);                         // BK / latch low
    s_last_row = row;
}

// ---------------------------------------------------------------------------
// Pixel transfer
// ---------------------------------------------------------------------------
static void send_row(const uint8_t* row) {
    gpio_low(M_LAT);
    // Walk in the panel's channel-major order: for each channel inside a chip,
    // send that channel of every chip in the lane. Data layout 1 puts the left
    // half on RGB2 (R1/G1/B1) and the right half on RGB1 (R0/G0/B0).
    for (int ch = 0; ch < 16; ++ch) {
        // 8 chips cover the full 128 columns. Both RGB lanes carry the same
        // colour (as in DMD_STM32's FM6373/DP3264 path), so a dead lane does
        // not blank half of the panel.
        for (int chip = 0; chip < 8; ++chip) {
            const int pos = chip * 16 + ch;
            const uint8_t c = row[pos] & 0x07;
            const uint8_t v = (c << 3) | c;
            for (int b = 0; b < 16; ++b) {
                set_rgb(v);
                pulse_clk();
            }
        }
        // Latch this channel group.
        gpio_high(M_LAT);
        pulse_clk();
        gpio_low(M_LAT);
    }
}


// ---------------------------------------------------------------- DMA word bits
enum : uint16_t {
    W_R0 = 1u << 0, W_G0 = 1u << 1, W_B0 = 1u << 2,
    W_R1 = 1u << 3, W_G1 = 1u << 4, W_B1 = 1u << 5,
    W_LAT = 1u << 6, W_OE = 1u << 7,
    W_A = 1u << 8, W_B = 1u << 9, W_C = 1u << 10,
};


static void make_row(int y, uint8_t* row) {
    // Test image: 1px red frame + scrolling white text in the middle.
    static const struct { char c; uint8_t r[7]; } fnt[] = {
        {'D',{0x1E,0x11,0x11,0x11,0x11,0x11,0x1E}},
        {'M',{0x11,0x1B,0x15,0x11,0x11,0x11,0x11}},
        {'A',{0x0E,0x11,0x11,0x1F,0x11,0x11,0x11}},
        {'F',{0x1F,0x10,0x10,0x1E,0x10,0x10,0x10}},
        {'6',{0x0E,0x10,0x10,0x1E,0x11,0x11,0x0E}},
        {'3',{0x1E,0x01,0x01,0x0E,0x01,0x01,0x1E}},
        {'7',{0x1F,0x01,0x02,0x04,0x08,0x08,0x08}},
        {'1',{0x04,0x0C,0x04,0x04,0x04,0x04,0x0E}},
        {'2',{0x0E,0x11,0x01,0x02,0x04,0x08,0x1F}},
        {'8',{0x0E,0x11,0x11,0x0E,0x11,0x11,0x0E}},
        {'X',{0x11,0x11,0x0A,0x04,0x0A,0x11,0x11}},
        {'4',{0x02,0x06,0x0A,0x12,0x1F,0x02,0x02}},
        {'T',{0x1F,0x04,0x04,0x04,0x04,0x04,0x04}},
        {'E',{0x1F,0x10,0x10,0x1E,0x10,0x10,0x1F}},
        {'S',{0x0F,0x10,0x10,0x0E,0x01,0x01,0x1E}},
    };
    static const char txt[] = "DMA FM6373 128X64 TEST  ";
    const int tlen = (int)sizeof(txt) - 1;
    const int cw = 5, gap = 1, sc = 2;
    const int text_w = tlen * (cw + gap) * sc;
    const int y0 = (PANEL_H - 7 * sc) / 2;
    const int off = (int)((millis() / 22) % (PANEL_W + text_w));

    for (int x = 0; x < PANEL_W; ++x) {
        uint8_t c = 0x00;
        if (x == 0 || x == PANEL_W - 1 || y == 0 || y == PANEL_H - 1) {
            c = 0x01;                       // red frame
        } else {
            const int tx = x - (PANEL_W - off);
            if (tx >= 0 && tx < text_w) {
                const int ci = tx / ((cw + gap) * sc);
                const int cx = (tx % ((cw + gap) * sc)) / sc;
                const int cy = (y - y0) / sc;
                if (ci < tlen && cx < cw && cy >= 0 && cy < 7) {
                    const char ch = txt[ci];
                    for (const auto &g : fnt) {
                        if (g.c == ch) { if (g.r[cy] & (1 << (4 - cx))) c = 0x07; break; }
                    }
                }
            }
        }
        row[x] = c;
    }
}

static constexpr int RS_DELAY = 26;   // ~2 us at 13 MHz
static constexpr int DATA_WORDS = 16 * (8 * 16 + 1);
static constexpr int DISP_WORDS = 240; // ~15 us at 16 MHz
static constexpr int ROW_WORDS = 4 * RS_DELAY + DATA_WORDS + DISP_WORDS + 4;
static uint16_t* row_buf[2] = {nullptr, nullptr};
static volatile int g_next_row = 2;

static void build_row(uint16_t* out, int y) {
    uint8_t rowA[PANEL_W], rowB[PANEL_W];
    make_row(y, rowA);
    make_row((y + 1) % PANEL_H, rowB);
    uint16_t* p = out;

    const uint16_t din = (y == 0) ? W_C : 0;
    for (int i = 0; i < RS_DELAY; ++i) *p++ = W_OE | W_B | din;
    for (int i = 0; i < RS_DELAY; ++i) *p++ = W_OE | W_B | din | W_A;
    for (int i = 0; i < RS_DELAY; ++i) *p++ = W_OE | W_B | din;
    for (int i = 0; i < RS_DELAY; ++i) *p++ = W_OE;

    auto emit_data = [&](uint16_t oebit) {
        // One 128-bit chain per lane (8 x 16-output chips): send the whole row.
        for (int ch = 0; ch < 16; ++ch) {
            for (int chip = 0; chip < 8; ++chip) {
                const uint16_t cA = rowA[chip * 16 + ch] & 0x07;   // lane RGB1
                const uint16_t cB = rowB[chip * 16 + ch] & 0x07;   // lane RGB2, +16 rows
                const uint16_t v = cA | (cB << 3);
                for (int b = 0; b < 16; ++b) *p++ = v | oebit;
            }
            *p++ = W_LAT | oebit;
        }
    };
    emit_data(W_OE);  // load the row, blanked

    for (int k = 0; k < DISP_WORDS; ++k) *p++ = 0;
    for (int k = 0; k < 4; ++k) *p++ = W_OE;
}



static void fill_next_row(uint16_t* buf, void* arg) {
    (void)arg;
    int y = g_next_row;
    g_next_row = (y + 1) % PANEL_H;
    build_row(buf, y);
}

void setup() {
    Serial.begin(115200);
    delay(200);

    build_rgb_mask();

    pinMode(PIN_OE, OUTPUT); digitalWrite(PIN_OE, HIGH);
    const int pins[] = {
        PIN_R0, PIN_G0, PIN_B0, PIN_R1, PIN_G1, PIN_B1,
        PIN_CLK, PIN_LAT, PIN_A, PIN_B, PIN_C,
    };
    for (int p : pins) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
    oe_off();
    delay(10);
    for (int pass = 0; pass < 2; ++pass)
        for (int i = 0; i < 47; ++i) { send_config_word(i); delay(2); }

    for (int i = 0; i < 2; ++i) {
        row_buf[i] = (uint16_t*)heap_caps_aligned_alloc(64, ROW_WORDS * 2, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
        if (!row_buf[i]) { Serial.println("row buffer allocation failed"); while (true) delay(1000); }
    }
    build_row(row_buf[0], 0);
    build_row(row_buf[1], 1);
    g_next_row = 2;
    Serial.printf("row buffer %u words x2\n", (unsigned)ROW_WORDS);

    static Bus_Parallel16 bus;
    Bus_Parallel16::config_t cfg;
    cfg.bus_freq = 4000000;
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

    if (!bus.begin_row_engine(row_buf[0], row_buf[1], ROW_WORDS * 2, fill_next_row, nullptr)) {
        Serial.println("row engine start failed"); while (true) delay(1000);
    }
    Serial.println("FM6373 row engine running");
    WiFi.mode(WIFI_STA);
    WiFi.begin("iot", "88888888889999999999");
    Serial.println("wifi begin iot");
}

void loop() { delay(1000); }
