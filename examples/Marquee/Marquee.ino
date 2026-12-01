#include <ESP32_DP3264S.h>

ESP32_DP3264S panel;

void setup() {
    panel.begin();
    panel.setTextWrap(false);
}

void loop() {
    static int x = 128;
    static uint16_t frame = 0;

    panel.fillScreen(0);
    panel.drawRect(0, 0, 128, 64, panel.Color888(0, 0, 90));

    panel.setTextColor(panel.Color888(255, 255, 255));
    panel.setTextSize(2);
    panel.setCursor(x, 25);
    panel.print("DP3264S 128x64 TEST");

    panel.show();

    // Текст двигаем раз в 2 кадра: экран обновляется каждый кадр (45 fps),
    // а строка идёт ~22 px/с.
    if ((frame++ & 1) == 0) {
        x -= 1;
        if (x < -19 * 12) x = 128;
    }

    delay(0);
}
