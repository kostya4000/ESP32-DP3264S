#include <ESP32_DP3264S.h>

ESP32_DP3264S panel;

void setup() {
    panel.begin();
    panel.setTextWrap(false);
}

void loop() {
    static int x = 128;

    panel.fillScreen(0);
    panel.drawRect(0, 0, 128, 64, panel.Color888(0, 0, 90));

    panel.setTextColor(panel.Color888(255, 255, 255));
    panel.setTextSize(2);
    panel.setCursor(x, 25);
    panel.print("DP3264S 128x64 TEST");

    panel.show();

    x -= 2;
    if (x < -19 * 12) x = 128;

    delay(0);
}
