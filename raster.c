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
// URF and PWG raster share the same per-line compression:
//   line repeat byte r: the decoded line is used r + 1 times
//   then packets until the line is full:
//     n < 128 : the next pixel is repeated n + 1 times
//     n = 128 : the rest of the line is white
//     n > 128 : 257 - n literal pixels follow
//
// Revision History:
//   v44:
//     - Add raster_page_t::quality parsed from Apple URF ph[3] (3/4/5) as fallback
//       when IPP print-quality is omitted by the client (0 for PWG RaS2).
//   v39:
//     - Opt: Enable GCC -O2 optimization for RLE decode loop.
//     - Opt: Free old line_buf before growing it to avoid peak (old + new) allocation;
//            allocate reader_t with AP_MALLOC_FAST fallback AP_MALLOC_BULK, and PWG header
//            buffer in PSRAM (AP_MALLOC_BULK).
//     - Fix: Validate PWG RaS2 cupsBitsPerColor (== 8) and cupsColorOrder (== 0 chunky).
#include "raster.h"

#include "ap_mem.h"

#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize("O2")
#endif

#define PWG_HEADER_SIZE 1796

typedef struct {
    raster_read_fn read;
    void *ctx;
    uint8_t buf[4096];
    size_t pos, len;
    int eof;
} reader_t;

// Buffered exact read; returns 0 ok, 1 clean EOF before any byte, -1 error/truncated.
AP_HOT static int rd(reader_t *r, uint8_t *out, size_t n)
{
    size_t got = 0;
    while (got < n) {
        if (r->pos == r->len) {
            if (r->eof)
                return got == 0 ? 1 : -1;
            int k = r->read(r->ctx, r->buf, sizeof(r->buf));
            if (k < 0 || k > (int)sizeof(r->buf))
                return -1;
            if (k == 0) {
                r->eof = 1;
                continue;
            }
            r->pos = 0;
            r->len = (size_t)k;
        }
        size_t take = r->len - r->pos;
        if (take > n - got)
            take = n - got;
        memcpy(out + got, r->buf + r->pos, take);
        r->pos += take;
        got += take;
    }
    return 0;
}

static inline int rd_u8(reader_t *r, uint8_t *out)
{
    if (r->pos < r->len) {
        *out = r->buf[r->pos++];
        return 0;
    }
    return rd(r, out, 1);
}

static uint32_t be32(const uint8_t *p)
{
    return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}

AP_HOT static int decode_page(reader_t *r, const raster_page_t *pg, const raster_cb_t *cb, void *user,
                              uint8_t **line_buf, size_t *line_cap)
{
    const int bpp = pg->bytes_pp;
    const size_t line_bytes = (size_t)pg->width * (size_t)bpp;
    if (*line_cap < line_bytes) {
        // v39: release previous buffer first to avoid holding old + new simultaneously
        free(*line_buf);
        *line_buf = NULL;
        *line_cap = 0;
        uint8_t *nl = (uint8_t *)AP_MALLOC_FAST(line_bytes);
        if (!nl)
            nl = (uint8_t *)AP_MALLOC_BULK(line_bytes); // internal RAM is tight with AP/mDNS/NAPT
        if (!nl)
            return RASTER_ERR_NOMEM;
        *line_buf = nl;
        *line_cap = line_bytes;
    }
    uint8_t *line = *line_buf;
    int ret = cb->page_begin ? cb->page_begin(user, pg) : 0;
    int y = 0;
    while (ret == 0 && y < pg->height) {
        uint8_t rep;
        if (rd_u8(r, &rep)) {
            ret = RASTER_ERR_IO;
            break;
        }
        size_t x = 0;       // in bytes
        bool white = true;  // only white runs / fills so far
        while (x < line_bytes) {
            uint8_t n;
            if (rd_u8(r, &n)) {
                ret = RASTER_ERR_IO;
                break;
            }
            if (n == 128) {
                if (!white)
                    memset(line + x, 0xff, line_bytes - x);
                x = line_bytes;
            } else if (n < 128) {
                size_t count = (size_t)n + 1;
                size_t span = count * (size_t)bpp;
                if (x + span > line_bytes) {
                    ret = RASTER_ERR_FORMAT;
                    break;
                }
                uint8_t px[4];
                if (bpp == 1 ? rd_u8(r, &px[0]) : rd(r, px, (size_t)bpp)) {
                    ret = RASTER_ERR_IO;
                    break;
                }
                bool is_white = (px[0] == 0xff) && (bpp == 1 || (px[1] == 0xff && px[2] == 0xff));
                if (is_white) {
                    if (!white)
                        memset(line + x, 0xff, span);
                } else {
                    if (white) {
                        if (x > 0)
                            memset(line, 0xff, x);
                        white = false;
                    }
                    if (bpp == 1 || (px[0] == px[1] && px[1] == px[2])) {
                        memset(line + x, px[0], span);  // gray runs
                    } else {
                        // copy the pixel once, then double the filled span
                        memcpy(line + x, px, (size_t)bpp);
                        size_t done = (size_t)bpp;
                        while (done < span) {
                            size_t copy_n = done < span - done ? done : span - done;
                            memcpy(line + x + done, line + x, copy_n);
                            done += copy_n;
                        }
                    }
                }
                x += span;
            } else {
                size_t count = (size_t)(257 - n);
                size_t span = count * (size_t)bpp;
                if (x + span > line_bytes) {
                    ret = RASTER_ERR_FORMAT;
                    break;
                }
                if (white) {
                    if (x > 0)
                        memset(line, 0xff, x);
                    white = false;
                }
                if (rd(r, line + x, span)) {
                    ret = RASTER_ERR_IO;
                    break;
                }
                x += span;
            }
        }
        if (ret)
            break;
        // an all-white line is passed as NULL so consumers can skip it
        for (int k = 0; k <= rep && y < pg->height && ret == 0; k++, y++)
            ret = cb->line ? cb->line(user, y, white ? NULL : line) : 0;
    }
    if (ret == 0 && cb->page_end)
        ret = cb->page_end(user, pg);
    return ret;
}

int raster_decode(raster_read_fn read, void *ctx, const raster_cb_t *cb, void *user)
{
    if (!read || !cb)
        return RASTER_ERR_FORMAT;
    // v39: prefer fast internal RAM with PSRAM fallback for 4 KB stream reader
    reader_t *r = (reader_t *)AP_MALLOC_FAST(sizeof(*r));
    if (!r)
        r = (reader_t *)AP_MALLOC_BULK(sizeof(*r));
    if (!r)
        return RASTER_ERR_NOMEM;
    memset(r, 0, sizeof(*r));
    r->read = read;
    r->ctx = ctx;

    uint8_t *line_buf = NULL;
    size_t line_cap = 0;
    int ret = 0, pages = 0;
    uint8_t magic[4];
    int me = rd(r, magic, 4);
    if (me != 0) {
        ret = me < 0 ? RASTER_ERR_IO : RASTER_ERR_FORMAT;
    } else if (memcmp(magic, "UNIR", 4) == 0) {
        // "UNIRAST\0" + page count, then per page a 32-byte header
        uint8_t h[8];
        int he = rd(r, h, 8);
        if (he != 0) {
            ret = RASTER_ERR_IO;
        } else if (memcmp(h, "AST\0", 4) != 0) {
            ret = RASTER_ERR_FORMAT;
        } else {
            uint32_t npages = be32(h + 4);
            uint8_t ph[32];
            for (;;) {
                int e = rd(r, ph, sizeof(ph));
                if (e == 1) {
                    // Zero means unknown length. Otherwise, EOF between
                    // pages is also truncation when pages were promised.
                    if (npages && (uint32_t)pages < npages)
                        ret = RASTER_ERR_IO;
                    break;
                }
                if (e) {
                    ret = RASTER_ERR_IO;
                    break;
                }
                // ph[0] bits per pixel, ph[1] colour space (0=sGray, 1=sRGB,
                // 3=AdobeRGB, 4=DeviceW, 5=DeviceRGB), ph[2] duplex,
                // ph[3] quality, ph[12..23] width, height, dpi
                raster_page_t pg = {
                    .page = pages + 1,
                    .width = (int)be32(ph + 12),
                    .height = (int)be32(ph + 16),
                    .dpi = (int)be32(ph + 20),
                    .bytes_pp = ph[0] / 8,
                    .quality = (ph[3] == 3 || ph[3] == 4 || ph[3] == 5) ? (int)ph[3] : 0,
                };
                bool urf_fmt_ok = (ph[0] == 8 && (ph[1] == 0 || ph[1] == 4)) ||
                                  (ph[0] == 24 && (ph[1] == 1 || ph[1] == 3 || ph[1] == 5));
                if (!urf_fmt_ok) {
                    ret = RASTER_ERR_UNSUPPORTED;
                    break;
                }
                if (pg.width <= 0 || pg.height <= 0 || pg.dpi <= 0 ||
                    pg.width > 20000 || pg.height > 30000) {
                    ret = RASTER_ERR_FORMAT;
                    break;
                }
                if ((ret = decode_page(r, &pg, cb, user, &line_buf, &line_cap)) != 0)
                    break;
                pages++;
                if (npages && (uint32_t)pages == npages)
                    break;
            }
        }
    } else if (memcmp(magic, "RaS2", 4) == 0) {
        uint8_t *ph = (uint8_t *)AP_MALLOC_BULK(PWG_HEADER_SIZE);
        if (!ph)
            ret = RASTER_ERR_NOMEM;
        while (ph) {
            int e = rd(r, ph, PWG_HEADER_SIZE);
            if (e == 1)
                break;
            if (e) {
                ret = RASTER_ERR_IO;
                break;
            }
            uint32_t xres = be32(ph + 276), yres = be32(ph + 280);
            uint32_t bits_pc = be32(ph + 384), bits_pp = be32(ph + 388);
            uint32_t corder = be32(ph + 396), cspace = be32(ph + 400);
            raster_page_t pg = {
                .page = pages + 1,
                .width = (int)be32(ph + 372),
                .height = (int)be32(ph + 376),
                .dpi = (int)xres,
                .bytes_pp = (int)bits_pp / 8,
                .quality = 0,
            };
            // v39: verify cupsBitsPerColor == 8 and cupsColorOrder == 0 (chunky)
            // supported: sgray_8 (colour space 18, 8 bpp), srgb_8 (19, 24 bpp)
            if (bits_pc != 8 || corder != 0 ||
                !((cspace == 18 && bits_pp == 8) || (cspace == 19 && bits_pp == 24)) ||
                xres != yres) {
                ret = RASTER_ERR_UNSUPPORTED;
                break;
            }
            if (pg.width <= 0 || pg.height <= 0 || pg.dpi <= 0 || pg.width > 20000 || pg.height > 30000) {
                ret = RASTER_ERR_FORMAT;
                break;
            }
            if ((ret = decode_page(r, &pg, cb, user, &line_buf, &line_cap)) != 0)
                break;
            pages++;
        }
        free(ph);
    } else {
        ret = RASTER_ERR_FORMAT;
    }
    free(line_buf);
    free(r);
    return ret ? ret : pages;
}

const char *raster_strerror(int err)
{
    switch (err) {
    case RASTER_ERR_IO: return "read error or truncated document";
    case RASTER_ERR_FORMAT: return "not a valid URF / PWG raster document";
    case RASTER_ERR_UNSUPPORTED: return "unsupported raster type";
    case RASTER_ERR_NOMEM: return "out of memory";
    default: return err >= 0 ? "ok" : "error";
    }
}