#include <ESP32_DP3264S.h>

ESP32_DP3264S panel;

void setup() {
    Serial.begin(115200);
    delay(300);
    Serial.println("DIAG begin");
    panel.begin();
    Serial.println("DIAG begin done");
    panel.setTextWrap(false);
}

void loop() {
    static int x = 128;
    static uint32_t lastPrint = 0;
    static uint32_t frames = 0;

    uint32_t t0 = micros();

    panel.fillScreen(0);
    panel.drawRect(0, 0, 128, 64, panel.Color888(0, 0, 90));
    panel.setTextColor(panel.Color888(255, 255, 255));
    panel.setTextSize(2);
    panel.setCursor(x, 25);
    panel.print("DP3264S 128x64 TEST");
    panel.show();

    uint32_t t1 = micros();
    frames++;

    if (millis() - lastPrint > 1000) {
        lastPrint = millis();
        Serial.print("show_us=");
        Serial.print(t1 - t0);
        Serial.print(" fps=");
        Serial.println(frames);
        frames = 0;
    }

    x -= 2;
    if (x < -19 * 12) x = 128;

    delay(0);
}
