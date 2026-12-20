// Minimal Adafruit GFX font structure definitions for bitmap font headers.
// SPDX-License-Identifier: MIT

#ifndef _ADAFRUIT_GFX_H
#define _ADAFRUIT_GFX_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Glyph metadata for a single character.
typedef struct {
    uint16_t bitmapOffset; // Byte offset into GFXfont->bitmap
    uint8_t  width;        // Bitmap width in pixels
    uint8_t  height;       // Bitmap height in pixels
    uint8_t  xAdvance;     // Cursor advance along X axis
    int8_t   xOffset;      // X offset from cursor to top-left corner
    int8_t   yOffset;      // Y offset from cursor to top-left corner
} GFXglyph;

// Bitmap font descriptor.
typedef struct {
    uint8_t  *bitmap;      // Glyph bitmap array
    GFXglyph *glyph;       // Glyph descriptor array
    uint16_t  first;       // ASCII code of first character
    uint16_t  last;        // ASCII code of last character
    uint8_t   yAdvance;    // Line height along Y axis
} GFXfont;

#ifdef __cplusplus
}
#endif

#endif // _ADAFRUIT_GFX_H
