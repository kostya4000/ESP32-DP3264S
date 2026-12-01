// Эталон: 8 вертикальных полос через рабочий bit-bang драйвер.
#include <ESP32_DP3264S.h>

ESP32_DP3264S panel;

void setup() {
    Serial.begin(115200);
    delay(200);
    panel.begin();
    panel.fillScreen(0);
    static const uint16_t cols[8] = {
        0xF800, 0x07E0, 0x001F, 0xFFFF,
        0xFFE0, 0x07FF, 0xF81F, 0x4208
    };
    for (int i = 0; i < 8; i++) {
        panel.fillRect(i * 16, 0, 16, 64, cols[i]);
    }
    panel.drawFastHLine(0, 31, 128, 0);
    panel.drawFastHLine(0, 32, 128, 0);
    Serial.println("BITBANG bars");
}

void loop() {
    static uint32_t n = 0;
    static uint32_t t0 = 0;
    panel.show();
    if ((++n & 63) == 0) {
        uint32_t now = micros();
        Serial.printf("fps %.1f\n", 1000000.0f * 64.0f / (now - t0));
        t0 = now;
    }
}
