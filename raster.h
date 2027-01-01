// Vendored from OnelongX/ESP32-S3-PrintServer (MIT License)
// Copyright (c) 2026 Xuan-Son Nguyen <contact@ngxson.com>
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
// Streaming decoder for the raster formats AirPrint / IPP Everywhere clients
// send: Apple URF ("UNIRAST") and PWG raster ("RaS2"). Delivers one decoded
// line at a time, so a page never has to fit in memory.
#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int page;           // 1-based
    int width, height;  // pixels
    int dpi;            // x and y resolution (must be equal)
    int bytes_pp;       // 1 = 8-bit gray, 3 = 8-bit sRGB (white = 0xff)
    int quality;        // 0 = unspecified, 3 = draft, 4 = normal, 5 = high (URF ph[3])
} raster_page_t;

typedef struct {
    // Return 0 to continue, non-zero to stop decoding (returned by raster_decode).
    // Callers distinguishing callback errors from page counts purely by return
    // value should return values < -4; otherwise track error state in user.
    int (*page_begin)(void *user, const raster_page_t *pg);
    // pixels == NULL: the line is entirely white
    int (*line)(void *user, int y, const uint8_t *pixels);
    // Called only if page_begin and all line calls returned 0; on early error
    // the caller must clean up any per-page/job state.
    int (*page_end)(void *user, const raster_page_t *pg);
} raster_cb_t;

// Reads up to n bytes; returns bytes read (> 0), 0 at end of data, < 0 on error.
typedef int (*raster_read_fn)(void *ctx, uint8_t *buf, size_t n);

#define RASTER_ERR_IO -1        // read error / truncated stream
#define RASTER_ERR_FORMAT -2    // not URF/PWG, or corrupt data
#define RASTER_ERR_UNSUPPORTED -3   // valid but unsupported (bit depth, colour space)
#define RASTER_ERR_NOMEM -4

// Returns number of pages decoded (>= 0), a RASTER_ERR_*, or the non-zero
// value a callback returned.
int raster_decode(raster_read_fn read, void *ctx, const raster_cb_t *cb, void *user);

const char *raster_strerror(int err);

#ifdef __cplusplus
}
#endif
