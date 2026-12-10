#include <sdkconfig.h>

#if !defined(CONFIG_IDF_TARGET_ESP32S3)
#error "ESP32_DP3264S_DMA supports ESP32-S3 only"
#endif

#include "dp3264s_dma_bus.h"

#include <Arduino.h>
#include <string.h>
#include <algorithm>
#include <esp_timer.h>
#include <esp_log.h>
#include <esp_idf_version.h>
#include <esp_rom_gpio.h>
#include <driver/gpio.h>
#include <hal/gpio_ll.h>
#include <hal/gpio_hal.h>
#include <hal/lcd_hal.h>
#include <hal/lcd_ll.h>
#include <soc/gpio_sig_map.h>
#include <soc/lcd_cam_reg.h>
#include <soc/lcd_cam_struct.h>
#include <esp_heap_caps.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#if __has_include(<esp_private/periph_ctrl.h>)
#include <esp_private/periph_ctrl.h>
#else
#include <driver/periph_ctrl.h>
#endif

static const char *TAG = "DP3264S_DMA";

static constexpr size_t DMA_CHUNK_SIZE = 4064;   // 127 * 32

DP3264S_DMA_Bus::~DP3264S_DMA_Bus() {
    end();
}

esp_err_t DP3264S_DMA_Bus::begin(const Config &cfg) {
    if (_dma_chan) end();
    _cfg = cfg;
    _dev = &LCD_CAM;

    periph_module_enable(PERIPH_LCD_CAM_MODULE);
    periph_module_reset(PERIPH_LCD_CAM_MODULE);

    _dev->lcd_user.lcd_reset = 1;
    esp_rom_delay_us(100);

    constexpr uint32_t LCD_SRC_HZ = 160000000;
    lcd_hal_context_t hal;
    lcd_hal_init(&hal, 0);
    lcd_ll_select_clk_src(_dev, LCD_CLK_SRC_PLL160M);

    hal_utils_clk_div_t div = {};
    const uint32_t actual = lcd_hal_cal_pclk_freq(&hal, LCD_SRC_HZ, cfg.pclk_hz, &div);
    if (actual == 0) {
        ESP_LOGE(TAG, "invalid PCLK target %u", (unsigned)cfg.pclk_hz);
        return ESP_ERR_INVALID_ARG;
    }
    _pclk_hz = actual;

    lcd_ll_set_group_clock_coeff(_dev, div.integer, div.denominator, div.numerator);
    lcd_ll_set_pixel_clock_prescale(_dev, 1);
    lcd_ll_set_pixel_clock_edge(_dev, false);
    lcd_ll_set_clock_idle_level(_dev, false);
    lcd_ll_enable_clock(_dev, true);

    _dev->lcd_ctrl.lcd_rgb_mode_en = 0;      // i8080 mode, not RGB
    _dev->lcd_rgb_yuv.lcd_conv_bypass = 0;
    _dev->lcd_misc.lcd_next_frame_en = 0;
    _dev->lcd_misc.lcd_bk_en = 1;
    _dev->lcd_data_dout_mode.val = 1;
    _dev->lcd_user.lcd_always_out_en = 1;
    _dev->lcd_user.lcd_8bits_order = 0;
    _dev->lcd_user.lcd_byte_order = 0;
    _dev->lcd_user.lcd_bit_order = 0;
    _dev->lcd_user.lcd_2byte_en = 1;        // 16-bit data mode
    _dev->lcd_user.lcd_dummy = 1;
    _dev->lcd_user.lcd_dummy_cyclelen = 2;
    _dev->lcd_user.lcd_cmd = 0;

    // Data bit order is the same as the bit-bang driver:
    // 0..5 R0 G0 B0 R1 G1 B1, 6 LAT, 7 OE, 8..11 A-D, 12 CLK.
    const int8_t dp[13] = {
        cfg.pins.r0, cfg.pins.g0, cfg.pins.b0,
        cfg.pins.r1, cfg.pins.g1, cfg.pins.b1,
        cfg.pins.lat, cfg.pins.oe,
        cfg.pins.a, cfg.pins.b, cfg.pins.c, cfg.pins.d,
        cfg.pins.clk
    };

    gpio_hal_context_t gh = { GPIO_HAL_GET_HW(0) };
    for (int i = 0; i < 13; ++i) {
        if (dp[i] < 0) continue;
        gpio_set_direction((gpio_num_t)dp[i], GPIO_MODE_OUTPUT);
        gpio_set_level((gpio_num_t)dp[i], 0);
        esp_rom_gpio_connect_out_signal(dp[i], LCD_DATA_OUT0_IDX + i, false, false);
        gpio_hal_func_sel(&gh, dp[i], PIN_FUNC_GPIO);
        gpio_set_drive_capability((gpio_num_t)dp[i], (gpio_drive_cap_t)3);
    }
    // keep the panel disabled until the first frame is sent
    if (cfg.pins.oe >= 0) gpio_set_level((gpio_num_t)cfg.pins.oe, 1);

    if (cfg.pins.pclk >= 0) {
        gpio_set_direction((gpio_num_t)cfg.pins.pclk, GPIO_MODE_OUTPUT);
        gpio_set_level((gpio_num_t)cfg.pins.pclk, 0);
        esp_rom_gpio_connect_out_signal(cfg.pins.pclk, LCD_PCLK_IDX, false, false);
        gpio_hal_func_sel(&gh, cfg.pins.pclk, PIN_FUNC_GPIO);
        gpio_set_drive_capability((gpio_num_t)cfg.pins.pclk, (gpio_drive_cap_t)3);
    }

    gdma_channel_alloc_config_t ch_cfg = {
        .sibling_chan = nullptr,
        .direction = GDMA_CHANNEL_DIRECTION_TX,
        .flags = { .reserve_sibling = 0 }
    };
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 4, 0)
    if (gdma_new_ahb_channel(&ch_cfg, &_dma_chan) != ESP_OK) {
        ESP_LOGE(TAG, "gdma_new_ahb_channel failed");
        return ESP_FAIL;
    }
#else
    if (gdma_new_channel(&ch_cfg, &_dma_chan) != ESP_OK) {
        ESP_LOGE(TAG, "gdma_new_channel failed");
        return ESP_FAIL;
    }
#endif

    if (gdma_connect(_dma_chan, GDMA_MAKE_TRIGGER(GDMA_TRIG_PERIPH_LCD, 0)) != ESP_OK) {
        ESP_LOGE(TAG, "gdma_connect failed");
        return ESP_FAIL;
    }

    gdma_strategy_config_t strat = {
        .owner_check = false,
        .auto_update_desc = false
    };
    gdma_apply_strategy(_dma_chan, &strat);

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 4, 0)
    gdma_transfer_config_t tc = {
        .max_data_burst_size = 32,
        .access_ext_mem = true
    };
    gdma_config_transfer(_dma_chan, &tc);
#else
    gdma_transfer_ability_t ab = {
        .sram_trans_align = 32,
        .psram_trans_align = 64
    };
    gdma_set_transfer_ability(_dma_chan, &ab);
#endif

    gdma_reset(_dma_chan);
    esp_rom_delay_us(10);

    _dev->lcd_user.lcd_dout = 1;
    _dev->lcd_user.lcd_start = 0;
    _dev->lcd_misc.lcd_afifo_reset = 1;
    _dev->lcd_user.lcd_update = 1;

    ESP_LOGI(TAG, "PCLK target=%u actual=%u", (unsigned)cfg.pclk_hz,
             (unsigned)_pclk_hz);
    return ESP_OK;
}

void DP3264S_DMA_Bus::end() {
    if (_dma_chan) {
        gdma_stop(_dma_chan);
        gdma_del_channel(_dma_chan);
        _dma_chan = nullptr;
    }
    if (_desc) {
        heap_caps_free(_desc);
        _desc = nullptr;
    }
    _desc_count = _desc_alloc = 0;
}

bool DP3264S_DMA_Bus::allocate_descriptors(size_t count) {
    if (_desc && count <= _desc_alloc) {
        _desc_count = (uint32_t)count;
        return true;
    }
    dma_descriptor_t *nd = (dma_descriptor_t *)heap_caps_malloc(
        sizeof(dma_descriptor_t) * count, MALLOC_CAP_DMA);
    if (!nd) {
        ESP_LOGE(TAG, "descriptor alloc failed (%u)", (unsigned)count);
        return false;
    }
    if (_desc) heap_caps_free(_desc);
    _desc = nd;
    _desc_alloc = (uint32_t)count;
    _desc_count = (uint32_t)count;
    return true;
}

esp_err_t DP3264S_DMA_Bus::send(const void *data, size_t bytes) {
    if (!data || bytes == 0 || !_dma_chan) return ESP_ERR_INVALID_ARG;

    const size_t need = (bytes + DMA_CHUNK_SIZE - 1) / DMA_CHUNK_SIZE;
    if (!allocate_descriptors(need)) return ESP_ERR_NO_MEM;

    const uint8_t *ptr = (const uint8_t *)data;
    size_t left = bytes;
    size_t n = 0;
    while (left > 0) {
        const size_t chunk = std::min(left, DMA_CHUNK_SIZE);
        _desc[n].dw0.owner = DMA_DESCRIPTOR_BUFFER_OWNER_DMA;
        _desc[n].dw0.suc_eof = 0;
        _desc[n].dw0.size = _desc[n].dw0.length = chunk;
        _desc[n].buffer = (void *)ptr;
        _desc[n].next = (n + 1 < need)
            ? (dma_descriptor_t *)&_desc[n + 1]
            : nullptr;
        left -= chunk;
        ptr += chunk;
        ++n;
    }
    _desc[n - 1].dw0.suc_eof = 1;   // end of this frame
    _desc[n - 1].next = nullptr;

    return transfer_start();
}


bool IRAM_ATTR DP3264S_DMA_Bus::loop_eof_cb(gdma_channel_handle_t chan,
                                            gdma_event_data_t *ev, void *ud) {
    auto *bus = static_cast<DP3264S_DMA_Bus *>(ud);
    if (bus) bus->_loop_frame = bus->_loop_frame + 1;
    return false;
}

esp_err_t DP3264S_DMA_Bus::start_loop(void *slot0, size_t slot_stride_bytes,
                                      size_t frame_bytes, int slots) {
    if (!_dma_chan || !_dev || !slot0 || frame_bytes == 0 || slots <= 0)
        return ESP_ERR_INVALID_ARG;

    const size_t chunks = (frame_bytes + DMA_CHUNK_SIZE - 1) / DMA_CHUNK_SIZE;
    const size_t total = chunks * (size_t)slots;
    if (!allocate_descriptors(total)) return ESP_ERR_NO_MEM;

    for (int s = 0; s < slots; ++s) {
        uint8_t *base = (uint8_t *)slot0 + (size_t)s * slot_stride_bytes;
        for (size_t c = 0; c < chunks; ++c) {
            const size_t idx = (size_t)s * chunks + c;
            const size_t off = c * DMA_CHUNK_SIZE;
            const size_t len = std::min(DMA_CHUNK_SIZE, frame_bytes - off);
            _desc[idx].dw0.owner = DMA_DESCRIPTOR_BUFFER_OWNER_DMA;
            _desc[idx].dw0.suc_eof = (c + 1 == chunks) ? 1 : 0;
            _desc[idx].dw0.size = _desc[idx].dw0.length = len;
            _desc[idx].buffer = base + off;
            _desc[idx].next = &_desc[(idx + 1) % total];
        }
    }

    _loop_frame = 0;
    static gdma_tx_event_callbacks_t tx_cbs = { .on_trans_eof = loop_eof_cb };
    // The EOF callback is only used to expose frameIndex(); some IDF/channel
    // combinations reject it (ESP_FAIL). The circular DMA works without it.
    (void)gdma_register_tx_event_callbacks(_dma_chan, &tx_cbs, this);

    _dev->lcd_user.lcd_start = 0;
    esp_err_t ret = gdma_reset(_dma_chan);
    if (ret != ESP_OK) return ret;
    _dev->lcd_misc.lcd_afifo_reset = 1;
    _dev->lcd_user.lcd_update = 1;
    esp_rom_delay_us(2);

    ret = gdma_start(_dma_chan, (intptr_t)&_desc[0]);
    if (ret != ESP_OK) return ret;
    esp_rom_delay_us(2);
    _dev->lcd_user.lcd_start = 1;
    return ESP_OK;
}

esp_err_t DP3264S_DMA_Bus::transfer_start() {
    if (!_dma_chan || !_desc || !_dev) return ESP_ERR_INVALID_STATE;

    const int64_t t0 = esp_timer_get_time();

    _dev->lcd_user.lcd_start = 0;
    esp_err_t ret = gdma_reset(_dma_chan);
    if (ret != ESP_OK) return ret;
    _dev->lcd_misc.lcd_afifo_reset = 1;
    _dev->lcd_user.lcd_update = 1;
    esp_rom_delay_us(2);

    ret = gdma_start(_dma_chan, (intptr_t)&_desc[0]);
    if (ret != ESP_OK) return ret;
    esp_rom_delay_us(2);

    _dev->lcd_user.lcd_start = 1;

    // lcd_start is cleared by hardware when the transfer is done. Sleep for
    // most of the known frame time, then poll precisely for the last ~2 ms so
    // the next frame can start almost immediately while other tasks still run.
    if (_last_xfer_us > 6000) {
        const int64_t wake = t0 + (int64_t)_last_xfer_us - 2000;
        const int64_t now = esp_timer_get_time();
        if (wake > now)
            vTaskDelay(pdMS_TO_TICKS((wake - now + 999) / 1000));
    }

    const int64_t spin_limit = t0 + 6000;
    constexpr uint32_t timeout_ms = 250;
    for (;;) {
        if (!_dev->lcd_user.lcd_start) break;
        const int64_t now = esp_timer_get_time();
        if ((uint32_t)(now / 1000) - (uint32_t)(t0 / 1000) > timeout_ms) {
            ESP_LOGE(TAG, "transfer timeout");
            gdma_stop(_dma_chan);
            _dev->lcd_user.lcd_start = 0;
            _dev->lcd_user.lcd_update = 1;
            return ESP_ERR_TIMEOUT;
        }
        if (now > spin_limit) vTaskDelay(1);
        else esp_rom_delay_us(8);
    }
    _last_xfer_us = (uint32_t)(esp_timer_get_time() - t0);

    // Let the async FIFO drain the final words before stopping the LCD.
    esp_rom_delay_us(100);
    _dev->lcd_user.lcd_start = 0;
    _dev->lcd_user.lcd_update = 1;
    return ESP_OK;
}
