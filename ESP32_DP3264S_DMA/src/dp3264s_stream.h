#pragma once

#include <stdint.h>
#include <stddef.h>

// Builds one full 128x64 DP3264S frame as a 16-bit LCD_CAM/GDMA stream.
//
// frame: 128*64 RGB565 pixels, row-major.
// out:   destination buffer (must be 4-byte aligned).
// max_words: capacity in 16-bit words; one frame needs 197244 words.
// config_index: advanced by one on each call (cycles the 13 panel registers).
//
// Returns the number of 16-bit words written, or 0 on invalid arguments.
size_t dp3264s_build_stream(const uint16_t *frame, uint16_t *out,
                            size_t max_words, uint8_t &config_index);
