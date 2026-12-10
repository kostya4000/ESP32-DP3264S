#include "DP3264S_DMA.h"

#include <string.h>
#include <esp_heap_caps.h>
#include <esp_cache.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "dp3264s_stream.h"

DP3264S_DMA::~DP3264S_DMA() {
    end();
}

bool DP3264S_DMA::begin(const Pins &pins, uint32_t pclk_hz, int core) {
    if (_ready) return true;

    _slots = (uint16_t *)heap_caps_aligned_alloc(
        64, SLOTS * SLOT_WORDS * sizeof(uint16_t), MALLOC_CAP_SPIRAM);
    if (!_slots) return false;

    DP3264S_DMA_Bus::Config cfg;
    cfg.pins = pins;
    cfg.pclk_hz = pclk_hz;
    if (_bus.begin(cfg) != ESP_OK) {
        heap_caps_free(_slots);
        _slots = nullptr;
        return false;
    }

    _core = core;
    _sent = 0;
    _fps = 0.0f;
    _fpsT = millis();
    _fpsN = 0;
    _cfg = 0;
    for (size_t i = 0; i < SLOTS; ++i) {
        _state[i] = 0;
        _words[i] = 0;
    }
    _ready = true;

    if (xTaskCreatePinnedToCore(builderTask, "dp3264s_build", 3072, this, 1,
                                &_builder, _core) != pdPASS) {
        _ready = false;
        _bus.end();
        heap_caps_free(_slots);
        _slots = nullptr;
        return false;
    }
    if (xTaskCreatePinnedToCore(senderTask, "dp3264s_send", 3072, this, 2,
                                &_sender, _core) != pdPASS) {
        _ready = false;
        vTaskDelete(_builder);
        _builder = nullptr;
        _bus.end();
        heap_caps_free(_slots);
        _slots = nullptr;
        return false;
    }
    return true;
}

void DP3264S_DMA::end() {
    if (!_ready && !_slots) return;
    _ready = false;
    vTaskDelay(pdMS_TO_TICKS(120));
    if (_builder) { vTaskDelete(_builder); _builder = nullptr; }
    if (_sender)  { vTaskDelete(_sender);  _sender = nullptr; }
    _bus.end();
    if (_slots) {
        heap_caps_free(_slots);
        _slots = nullptr;
    }
}

void DP3264S_DMA::flushSlot(const void *p, size_t bytes) {
    esp_cache_msync(const_cast<void *>(p), (bytes + 63u) & ~63u,
                    ESP_CACHE_MSYNC_FLAG_DIR_C2M);
}

static inline uint16_t scale565(uint16_t c, uint8_t level) {
    uint32_t r = (c >> 11) & 0x1F;
    uint32_t g = (c >> 5) & 0x3F;
    uint32_t b = c & 0x1F;
    r = (r * level + 127) / 255;
    g = (g * level + 127) / 255;
    b = (b * level + 127) / 255;
    return (uint16_t)((r << 11) | (g << 5) | b);
}

void DP3264S_DMA::show() {
    _frameMtx.lock();
    if (_brightness >= 255) {
        memcpy(_frame, _user, sizeof(_frame));
    } else {
        for (size_t i = 0; i < (size_t)WIDTH * HEIGHT; ++i)
            _frame[i] = scale565(_user[i], _brightness);
    }
    _frameMtx.unlock();
}

void DP3264S_DMA::show(const uint16_t *frame) {
    if (!frame) return;
    _frameMtx.lock();
    if (_brightness >= 255) {
        memcpy(_frame, frame, sizeof(_frame));
    } else {
        for (size_t i = 0; i < (size_t)WIDTH * HEIGHT; ++i)
            _frame[i] = scale565(frame[i], _brightness);
    }
    _frameMtx.unlock();
}

void DP3264S_DMA::builderTask(void *arg) {
    auto *e = static_cast<DP3264S_DMA *>(arg);
    for (;;) {
        if (!e->_ready) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        int idx = -1;
        {
            std::lock_guard<std::mutex> lock(e->_slotMtx);
            for (int i = 0; i < (int)SLOTS; ++i) {
                if (e->_state[i] == 0) {
                    e->_state[i] = 1;
                    idx = i;
                    break;
                }
            }
        }
        if (idx < 0) {
            vTaskDelay(1);
            continue;
        }

        // One frame per transfer. DMA tasks live on core 1, away from
        // Wi-Fi; this keeps the full frame rate without duplicated frames.
        e->_frameMtx.lock();
        memcpy(e->_build_a, e->_frame, sizeof(e->_frame));
        e->_frameMtx.unlock();

        uint16_t *dst = e->slot(idx);
        const size_t n = dp3264s_build_stream(e->_build_a, dst,
                                              SLOT_WORDS, e->_cfg);
        if (n) flushSlot(dst, n * 2);

        {
            std::lock_guard<std::mutex> lock(e->_slotMtx);
            e->_words[idx] = n;
            e->_state[idx] = n ? 2 : 0;
        }
        e->_built_seq = e->_frame_seq;
    }
}

void DP3264S_DMA::senderTask(void *arg) {
    auto *e = static_cast<DP3264S_DMA *>(arg);
    int last_idx = -1;          // slot currently kept as "last good frame"
    for (;;) {
        if (!e->_ready) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        int idx = -1;
        size_t words = 0;
        bool resend = false;
        {
            std::lock_guard<std::mutex> lock(e->_slotMtx);
            // Prefer a freshly built frame.
            for (int i = 0; i < (int)SLOTS; ++i) {
                if (e->_state[i] == 2) {
                    e->_state[i] = 3;
                    idx = i;
                    words = e->_words[i];
                    break;
                }
            }
            // No new frame ready: keep the panel alive with the last one.
            if (idx < 0 && last_idx >= 0 && e->_state[last_idx] == 4) {
                e->_state[last_idx] = 3;
                idx = last_idx;
                words = e->_words[last_idx];
                resend = true;
            }
        }
        if (idx < 0) {
            vTaskDelay(1);
            continue;
        }

        e->_bus.send(e->slot(idx), words * 2);

        {
            std::lock_guard<std::mutex> lock(e->_slotMtx);
            if (!resend && last_idx >= 0 && e->_state[last_idx] == 4)
                e->_state[last_idx] = 0;      // builder may reuse the old one
            e->_state[idx] = 4;               // keep this frame as last
            last_idx = idx;
        }

        e->_sent = e->_sent + 1;
        const uint32_t now = millis();
        if ((uint32_t)(now - e->_fpsT) >= 1000) {
            e->_fps = (e->_sent - e->_fpsN) * 1000.0f / (now - e->_fpsT);
            e->_fpsN = e->_sent;
            e->_fpsT = now;
        }
    }
}
