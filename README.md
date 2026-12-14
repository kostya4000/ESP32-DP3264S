# ESP32_DP3264S

Драйвер панели **128x64 DP3264S** (1/16 scan, HUB75) для **ESP32-S3-N16R8**.

Прямой порт рабочей последовательности STM32: mode 0 (`0x0C1C`), ручной скан
строк/OE, 4-битный цвет, буфер `GFXcanvas16` 128×64.

## Подключение

| HUB75 | ESP32-S3 |
|---|---|
| R1 (верх) | GPIO4 |
| G1 | GPIO5 |
| B1 | GPIO6 |
| R2 (низ) | GPIO7 |
| G2 | GPIO8 |
| B2 | GPIO9 |
| CLK | GPIO10 |
| LAT / STB | GPIO11 |
| OE | GPIO12 |
| A | GPIO13 |
| B | GPIO14 |
| C | GPIO15 |
| D | GPIO16 |
| GND | GND |
| 5V | отдельный 5V, GND общий |

Все сигналы — 3.3V. Панель питать от отдельного 5V (2–4A), не от ESP32.
Если панель не реагирует на 3.3V, понадобится буфер 74HCT245 на 5V.

## Установка

Скопировать папку `ESP32_DP3264S` в `~/Arduino/libraries/`.
Зависимость: **Adafruit GFX Library** (1.12.x).

## Сборка

Для N16R8 (16 MB flash, 8 MB PSRAM):

```bash
arduino-cli compile \
  --fqbn "esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi" \
  --library /path/to/ESP32_DP3264S \
  /path/to/ESP32_DP3264S/examples/Marquee
```

Если порт/опции другие — выберите свою плату ESP32-S3 в Arduino IDE.

## Прошивка

```bash
arduino-cli upload \
  --fqbn "esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi" \
  -p /dev/ttyACM0 \
  --input-dir /path/to/build \
  /path/to/ESP32_DP3264S/examples/Marquee
```

Или просто «Загрузить» в Arduino IDE.

## Пример

`examples/Marquee` — бегущая строка `DP3264S 128x64 TEST`, кадр каждые 30 мс.

```cpp
#include <ESP32_DP3264S.h>
ESP32_DP3264S panel;

void setup() {
    panel.begin();
    panel.setTextWrap(false);
}

void loop() {
    panel.fillScreen(0);
    panel.setTextColor(panel.Color888(255, 255, 255));
    panel.setTextSize(2);
    panel.setCursor(10, 25);
    panel.print("HELLO");
    panel.show();
    delay(30);
}
```

## Тайминг

Драйвер bit-bang: `BIT_DELAY()` в `src/ESP32_DP3264S.cpp` — 8 `nop`.
ESP32-S3 быстрее STM32, поэтому при артефактах:

- **артефакты/двоение** — увеличьте задержку (12–16 nop);
- **слишком медленно/мерцает** — уменьшите (4–6 nop).

Частота кадра зависит от `BIT_DELAY` и `delay()` в скетче.

## Текущий результат

Проверено на ESP32-S3-N16R8 (240 МГц):

- `show()` ≈ 22 мс, ~45 fps;
- картинка корректная, лёгкое мерцание mode 0;
- mode 0 (`0x0C1C`), 16 scan, префикс кадра + строчный суффикс 32×16
  (OE 4/12 DCLK, слот 64);
- `sendBit`: data → CLK high → 4 nop → CLK low;
- `BIT_DELAY()` пустой.

Если появляются артефакты — увеличьте `BIT_DELAY` до 4–8 nop.
Если нужен ещё больший fps — перейти на LCD_CAM/DMA.

## DMA-версия

В папке [`ESP32_DP3264S_DMA/`](ESP32_DP3264S_DMA/) — отдельная библиотека
с LCD_CAM/GDMA-драйвером для той же панели:

- двойной буфер в PSRAM, отдельные задачи сборщика и отправителя;
- API RGB565: `buffer()` / `show()`;
- ~40 FPS при PCLK 5 МГц;
- требует ESP32-S3 с PSRAM (N16R8);
- остаточные мерцание и редкий сдвиг на 1 px из-за перезапуска DMA между
  кадрами — непрерывный режим на тестовой панели оказался нестабильным.

Подробности, схема подключения и ограничения — в
[`ESP32_DP3264S_DMA/README.md`](ESP32_DP3264S_DMA/README.md).
Основной bit-bang драйвер при этом остаётся без изменений.

## Эксперименты по ускорению

Что пробовали для снижения мерцания (LCD_CAM/DMA, dedicated GPIO, mode 2)
и почему это не вошло в драйвер — см. [`docs/SPEEDUP-NOTES.md`](docs/SPEEDUP-NOTES.md).

## Драйверы по папкам

- **`bit-bang/`** — классический bit-bang драйвер панели **DP3264S** 128×64
  (HUB75, 1/16 scan), файлы `ESP32_DP3264S.*`.
- **`FM6373_dma/`** — рабочий драйвер панели **FM6373** 128×64 (1/64 scan,
  TC7559KB) на LCD_CAM + GDMA: нативный **S-PWM 11 бит**, генерация кадров из
  буфера 128×64, двойная буферизация. Файлы: `gdma_lcd_parallel16.*`,
  `FM6373_DMA.ino`, `frame_data.h` (скелет строкового тайминга).
  Ключевое исправление — PCLK считается от `bus_freq` (820 кГц); на прежних
  10 МГц терялись строки и картинка растягивалась. `display_fm6373.hpp` —
  адаптер FireLamp (`DisplayEngine<CRGB>`) поверх того же S-PWM драйвера.
- **`FM6373_bit-bang/`** — медленный bit-bang fallback для **FM6373**:
  `display_fm6373_bb.hpp` (адаптер FireLamp).

Папки `src/` и `ESP32_DP3264S_DMA/` оставлены для совместимости с Arduino-библиотекой.
