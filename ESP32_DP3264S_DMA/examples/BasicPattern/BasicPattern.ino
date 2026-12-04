#include <DP3264S_DMA.h>

DP3264S_DMA panel;

void setup() {
    Serial.begin(115200);
    delay(1000);

    if (!panel.begin()) {
        Serial.println("DP3264S_DMA: begin failed (ESP32-S3 + PSRAM required)");
        for (;;) delay(1000);
    }
    Serial.printf("DP3264S_DMA ready, PCLK=%u Hz\n", panel.pclkHz());

    // Optional: the DMA path is hardware-timed and can look brighter than a
    // CPU bit-banged driver. Lower this to match, e.g. panel.setBrightness(200).
    // panel.setBrightness(200);
}

void loop() {
    uint16_t *fb = panel.buffer();

    // left red / right blue, white border, moving white bar
    const int bar = (millis() / 20) % DP3264S_DMA::WIDTH;
    for (int y = 0; y < DP3264S_DMA::HEIGHT; ++y) {
        for (int x = 0; x < DP3264S_DMA::WIDTH; ++x) {
            uint16_t c = (x < DP3264S_DMA::WIDTH / 2) ? 0xF800 : 0x001F;
            if (x < 2 || x >= DP3264S_DMA::WIDTH - 2 ||
                y < 2 || y >= DP3264S_DMA::HEIGHT - 2)
                c = 0xFFFF;
            if (x >= bar && x < bar + 4)
                c = 0xFFFF;
            fb[y * DP3264S_DMA::WIDTH + x] = c;
        }
    }
    panel.show();

    static uint32_t last = 0;
    if (millis() - last >= 1000) {
        last = millis();
        Serial.printf("fps=%.1f\n", panel.fps());
    }
    delay(15);
}
