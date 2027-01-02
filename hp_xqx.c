// Vendored & adapted from OnelongX/ESP32-S3-PrintServer (MIT License)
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
//
// Standalone HP LaserJet P1006 XQX driver.
// Streaming ITU-T T.82 (JBIG1) encoder (D=0, L0=128, LRLTWO|TPDON|TPBON|DPON)
// with FastRes 1200 (VIDEO_BPP=2, 1200x600) Floyd-Steinberg dithering,
// foo2xqx-aligned printable margin clipping, and Big-Endian XQX (",XQX") wire framing.
//
// v44 更新：
//  - 新增 hp_xqx_job_begin_opts() 支援動態設定 PJL DENSITY（1..5）與 ECONOMODE（ON/OFF），
//    並同步連動 XQX XQXI_ECONOMODE 旗標；hp_xqx_job_begin() 預設改回標準 DENSITY=3、ECONOMODE=OFF。
//  - 工作初始化合併 PJL 標頭、結尾 \x00 + ",XQX" 與 XQX_START_DOC 為單次 raw_write() 送出，
//    減少無 PSRAM 直接串流模式下的零碎 USB 封包開銷。
//
// v42 更新：
//  - 比照 jbig1_enc.c 與 raster.c 啟用 GCC -O2 最佳化，加速 FastRes 1200 半色調誤差擴散熱迴圈。
//
// v40 更新：
//  - xqx_dither_row() 移除易因白像素 continue 漏 flush 的位元組累積器，改直接寫入內部 DRAM cur_row。
//  - hp_xqx_paper_for() 尺寸計算升級 int64_t 防溢位。
//  - hp_xqx_page_line() / hp_xqx_page_end() 於 JBIG1 編碼錯誤時明確鎖定 j->failed = true。
#include "hp_xqx.h"
#include "jbig1_enc.h"
#include "ap_mem.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize("O2")
#endif

#define STRIPE_L0 128
#define UEL "\033%-12345X"

enum {
    XQX_START_DOC = 1,
    XQX_END_DOC = 2,
    XQX_START_PAGE = 3,
    XQX_END_PAGE = 4,
    XQX_START_PLANE = 5,
    XQX_END_PLANE = 6,
    XQX_JBIG = 7,
};

#define XQXI_DMDUPLEX        0x10000002u
#define XQXI_DMMEDIATYPE     0x20000000u
#define XQXI_DMPAPER         0x20000001u
#define XQXI_DMDEFAULTSOURCE 0x20000006u
#define XQXI_RESOLUTION_X    0x20000008u
#define XQXI_RESOLUTION_Y    0x20000009u
#define XQXI_VIDEO_BPP       0x2000000au
#define XQXI_RASTER_X        0x2000000du
#define XQXI_RASTER_Y        0x2000000eu
#define XQXI_VIDEO_X         0x2000000fu
#define XQXI_VIDEO_Y         0x20000010u
#define XQXI_ECONOMODE       0x20000011u
#define XQXI_BIH             0x40000002u
#define XQXI_END             0x80000001u

const xqx_paper_t hp_xqx_papers[HP_XQX_NUM_PAPERS] = {
    {"A4", "iso_a4_210x297mm", 21000, 29700},
    {"Letter", "na_letter_8.5x11in", 21590, 27940},
};
static const uint32_t dm_paper_codes[HP_XQX_NUM_PAPERS] = {9, 1}; // DMPAPER_A4 = 9, DMPAPER_LETTER = 1

// Clipped printable dimensions aligned with foo2xqx-wrapper defaults (1200x600, VIDEO_BPP=2):
//   A4:     (9920 - 176 - 176) / 2 = 4784 px @ 600 dpi, height 7016 - 84 - 84 = 6848
//   Letter: (10200 - 176 - 176) / 2 = 4924 px @ 600 dpi, height 6600 - 84 - 84 = 6432
static const int clip_w600_tbl[HP_XQX_NUM_PAPERS] = {4784, 4924};
static const int clip_h600_tbl[HP_XQX_NUM_PAPERS] = {6848, 6432};

struct xqx_job {
    xqx_io_t io;
    int dpi, paper, clip_w600, width, height, row_bytes;
    int density;
    bool economode;
    int src_w, src_h, src_x0, src_y0, bpp, next_y, lines, pages;
    bool open, failed, jbig_init, plane_started, err_cur_dirty, cur_row_dirty;
    uint32_t jbig_chunks;
    uint64_t xqx_bytes;
    jbig1_enc_t jbig;
    uint8_t bih[20];
    uint8_t *cur_row;
    int16_t *err_cur, *err_nxt;
};

static int64_t i64_abs(int64_t v)
{
    return v < 0 ? -v : v;
}

int hp_xqx_paper_for(int width_px, int height_px, int dpi)
{
    if (dpi <= 0)
        return 0;
    int64_t h = ((int64_t)height_px * 2540LL) / (int64_t)dpi;
    if (width_px <= 0) {
        int best = 0;
        for (int i = 1; i < HP_XQX_NUM_PAPERS; i++) {
            if (i64_abs((int64_t)hp_xqx_papers[i].height - h) < i64_abs((int64_t)hp_xqx_papers[best].height - h))
                best = i;
        }
        return best;
    }
    int64_t w = ((int64_t)width_px * 2540LL) / (int64_t)dpi;
    if (w > h) {
        int64_t tmp = w;
        w = h;
        h = tmp;
    }
    int best = 0;
    int64_t best_diff = i64_abs((int64_t)hp_xqx_papers[0].width - w) + i64_abs((int64_t)hp_xqx_papers[0].height - h);
    for (int i = 1; i < HP_XQX_NUM_PAPERS; i++) {
        int64_t diff = i64_abs((int64_t)hp_xqx_papers[i].width - w) + i64_abs((int64_t)hp_xqx_papers[i].height - h);
        if (diff < best_diff) {
            best = i;
            best_diff = diff;
        }
    }
    return best;
}

static void put_be32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)v;
}

static int raw_write(xqx_job_t *j, const void *data, size_t len)
{
    if (!j->failed && len) {
        if (j->io.write(j->io.ctx, (const uint8_t *)data, len) < 0)
            j->failed = true;
        else
            j->xqx_bytes += (uint64_t)len;
    }
    return j->failed ? -1 : 0;
}

static int xqx_hdr(xqx_job_t *j, uint32_t type, uint32_t items)
{
    uint8_t buf[8];
    put_be32(buf + 0, type);
    put_be32(buf + 4, items);
    return raw_write(j, buf, sizeof(buf));
}

static void put_u32_item(uint8_t *p, uint32_t item_id, uint32_t val)
{
    put_be32(p + 0, item_id);
    put_be32(p + 4, 4);
    put_be32(p + 8, val);
}

static int xqx_emit_plane(void *ctx, const uint8_t *data, size_t len)
{
    xqx_job_t *j = (xqx_job_t *)ctx;
    if (j->failed)
        return -1;
    if (!j->plane_started) {
        uint8_t pkt[8 + 12 + 12 + 8 + 20 + 12];
        put_be32(pkt + 0, XQX_START_PLANE);
        put_be32(pkt + 4, 4);
        put_u32_item(pkt + 8 + 0, 0x80000000u, 64);
        put_u32_item(pkt + 8 + 12, 0x40000000u, 0);
        put_be32(pkt + 8 + 24, XQXI_BIH);
        put_be32(pkt + 8 + 28, sizeof(j->bih));
        memcpy(pkt + 8 + 32, j->bih, sizeof(j->bih));
        put_u32_item(pkt + 8 + 52, XQXI_END, 0xdeadbeefu);
        if (raw_write(j, pkt, sizeof(pkt)))
            return -1;
        j->plane_started = true;
    } else {
        uint8_t pkt[8 + 4 * 12];
        put_be32(pkt + 0, XQX_START_PLANE);
        put_be32(pkt + 4, 4);
        put_u32_item(pkt + 8 + 0, 0x80000000u, 48);
        put_u32_item(pkt + 8 + 12, 0x40000000u, 0);
        put_u32_item(pkt + 8 + 24, 0x40000003u, 1);
        put_u32_item(pkt + 8 + 36, XQXI_END, 0xdeadbeefu);
        if (raw_write(j, pkt, sizeof(pkt)))
            return -1;
    }

    if (xqx_hdr(j, XQX_JBIG, (uint32_t)len) || raw_write(j, data, len) || xqx_hdr(j, XQX_END_PLANE, 0))
        return -1;
    j->jbig_chunks++;
    return 0;
}

xqx_job_t *hp_xqx_job_begin_opts(const xqx_io_t *io, int dpi, int paper, int density, bool economode)
{
    if (!io || !io->write || dpi != HP_XQX_DPI || paper < 0 || paper >= HP_XQX_NUM_PAPERS)
        return NULL;
    if (density < 1 || density > 5)
        density = 3;
    xqx_job_t *j = (xqx_job_t *)calloc(1, sizeof(*j));
    if (!j)
        return NULL;
    j->io = *io;
    j->dpi = dpi;
    j->paper = paper;
    j->density = density;
    j->economode = economode;
    j->clip_w600 = clip_w600_tbl[paper];
    int raw_w1200 = j->clip_w600 * 2;
    j->width = (raw_w1200 + 127) & ~127;
    j->height = clip_h600_tbl[paper];
    j->row_bytes = j->width / 8;
    if (j->width < 128 || j->height < 1) {
        free(j);
        return NULL;
    }

    size_t err_bytes = (size_t)(j->clip_w600 + 2) * sizeof(int16_t);
    j->cur_row = (uint8_t *)AP_MALLOC_FAST((size_t)j->row_bytes);
    if (!j->cur_row)
        j->cur_row = (uint8_t *)AP_MALLOC_BULK((size_t)j->row_bytes);
    j->err_cur = (int16_t *)AP_MALLOC_FAST(err_bytes);
    if (!j->err_cur)
        j->err_cur = (int16_t *)AP_MALLOC_BULK(err_bytes);
    j->err_nxt = (int16_t *)AP_MALLOC_FAST(err_bytes);
    if (!j->err_nxt)
        j->err_nxt = (int16_t *)AP_MALLOC_BULK(err_bytes);
    if (!j->cur_row || !j->err_cur || !j->err_nxt) {
        free(j->cur_row);
        free(j->err_cur);
        free(j->err_nxt);
        free(j);
        return NULL;
    }
    memset(j->cur_row, 0, (size_t)j->row_bytes);
    memset(j->err_cur, 0, err_bytes);
    memset(j->err_nxt, 0, err_bytes);

    // 合併 PJL 標頭、\x00 + UEL + ",XQX" 與 XQX_START_DOC（8 + 7 * 12 = 92 bytes）為單次 raw_write()
    // 注意：UEL 含 "%-12345X"，絕不可直接串入 snprintf 格式字串，必須以 "%s" 傳入，
    // 否則 snprintf 會將 %-12345X 誤認為格式符，導致參數錯位與 ESP_RST_PANIC（LoadProhibited）！
    uint8_t init_pkt[300];
    int pjl_len = snprintf(
        (char *)init_pkt, 192,
        "%s@PJL JOB\n"
        "@PJL SET JAMRECOVERY=OFF\n"
        "@PJL SET DENSITY=%d\n"
        "@PJL SET ECONOMODE=%s\n"
        "@PJL SET RET=MEDIUM\n",
        UEL, j->density, j->economode ? "ON" : "OFF");
    static const char pjl_tail[] = "\x00" UEL ",XQX";
    const size_t tail_len = sizeof(pjl_tail) - 1;
    const size_t sdoc_len = 8 + 7 * 12;

    if (pjl_len <= 0 || (size_t)pjl_len >= 192 ||
        (size_t)pjl_len + tail_len + sdoc_len > sizeof(init_pkt)) {
        free(j->cur_row);
        free(j->err_cur);
        free(j->err_nxt);
        free(j);
        return NULL;
    }

    memcpy(init_pkt + pjl_len, pjl_tail, tail_len);
    uint8_t *sdoc = init_pkt + pjl_len + tail_len;
    put_be32(sdoc + 0, XQX_START_DOC);
    put_be32(sdoc + 4, 7);
    put_u32_item(sdoc + 8 + 0 * 12, 0x80000000u, 84);
    put_u32_item(sdoc + 8 + 1 * 12, 0x10000005u, 1);
    put_u32_item(sdoc + 8 + 2 * 12, 0x10000001u, 0);
    put_u32_item(sdoc + 8 + 3 * 12, XQXI_DMDUPLEX, 0);
    put_u32_item(sdoc + 8 + 4 * 12, 0x10000000u, 0);
    put_u32_item(sdoc + 8 + 5 * 12, 0x10000003u, 1);
    put_u32_item(sdoc + 8 + 6 * 12, XQXI_END, 0xdeadbeefu);

    if (raw_write(j, init_pkt, (size_t)pjl_len + tail_len + sdoc_len)) {
        free(j->cur_row);
        free(j->err_cur);
        free(j->err_nxt);
        free(j);
        return NULL;
    }
    return j;
}

xqx_job_t *hp_xqx_job_begin(const xqx_io_t *io, int dpi, int paper)
{
    return hp_xqx_job_begin_opts(io, dpi, paper, 3, false);
}

int hp_xqx_page_begin(xqx_job_t *j, int src_w, int src_h, int bpp)
{
    if (!j || j->open || j->failed || src_w < 1 || src_w > 20000 || src_h < 1 || src_h > 30000 || (bpp != 1 && bpp != 3))
        return -1;

    if (j->jbig_init) {
        if (jbig1_enc_reset(&j->jbig) != 0) {
            jbig1_enc_free(&j->jbig);
            j->jbig_init = false;
            j->failed = true;
            return -1;
        }
    } else {
        if (jbig1_enc_init(&j->jbig, j->width, j->height, STRIPE_L0, xqx_emit_plane, j) != 0) {
            j->failed = true;
            return -1;
        }
        j->jbig_init = true;
    }
    jbig1_enc_bih(&j->jbig, j->bih);

    j->src_x0 = (src_w > j->clip_w600) ? ((src_w - j->clip_w600) / 2) : 0;
    j->src_y0 = (src_h > j->height) ? ((src_h - j->height) / 2) : 0;

    uint8_t spg[8 + 15 * 12];
    put_be32(spg + 0, XQX_START_PAGE);
    put_be32(spg + 4, 15);
    put_u32_item(spg + 8 + 0 * 12, 0x80000000u, 180);
    put_u32_item(spg + 8 + 1 * 12, 0x20000005u, 1);
    put_u32_item(spg + 8 + 2 * 12, XQXI_DMDEFAULTSOURCE, 7);
    put_u32_item(spg + 8 + 3 * 12, XQXI_DMMEDIATYPE, 1);
    put_u32_item(spg + 8 + 4 * 12, 0x20000007u, 1);
    put_u32_item(spg + 8 + 5 * 12, XQXI_RESOLUTION_X, (uint32_t)j->dpi);
    put_u32_item(spg + 8 + 6 * 12, XQXI_RESOLUTION_Y, (uint32_t)j->dpi);
    put_u32_item(spg + 8 + 7 * 12, XQXI_RASTER_X, (uint32_t)j->width);
    put_u32_item(spg + 8 + 8 * 12, XQXI_RASTER_Y, (uint32_t)j->height);
    put_u32_item(spg + 8 + 9 * 12, XQXI_VIDEO_BPP, 2);
    put_u32_item(spg + 8 + 10 * 12, XQXI_VIDEO_X, (uint32_t)j->clip_w600);
    put_u32_item(spg + 8 + 11 * 12, XQXI_VIDEO_Y, (uint32_t)j->height);
    put_u32_item(spg + 8 + 12 * 12, XQXI_ECONOMODE, j->economode ? 1u : 0u);
    put_u32_item(spg + 8 + 13 * 12, XQXI_DMPAPER, dm_paper_codes[j->paper]);
    put_u32_item(spg + 8 + 14 * 12, XQXI_END, 0xdeadbeefu);

    if (raw_write(j, spg, sizeof(spg)))
        return -1;

    j->open = true;
    j->plane_started = false;
    j->src_w = src_w;
    j->src_h = src_h;
    j->bpp = bpp;
    j->next_y = 0;
    j->lines = 0;
    if (j->cur_row_dirty) {
        memset(j->cur_row, 0, (size_t)j->row_bytes);
        j->cur_row_dirty = false;
    }
    j->err_cur_dirty = false;
    return 0;
}

static inline int rgb_lum(const uint8_t *p)
{
    return (int)((77u * p[0] + 150u * p[1] + 29u * p[2] + 128u) >> 8);
}

static inline __attribute__((always_inline)) bool xqx_dither_row(xqx_job_t *j, const uint8_t *px, int limit, int bpp)
{
    int16_t *err_cur = j->err_cur;
    int16_t *err_nxt = j->err_nxt;
    uint8_t *cur_row = j->cur_row;
    bool cur_err_dirty = j->err_cur_dirty;
    bool nxt_has_err = false;
    bool row_has_ink = false;
    const int src_w = j->src_w;
    const int src_x0 = j->src_x0;
    const int line_parity = j->lines & 1;
    const size_t err_bytes = (size_t)(j->clip_w600 + 2) * sizeof(int16_t);
    const uint8_t *p = px + (size_t)src_x0 * (size_t)bpp;

    for (int ox = 0; ox < limit; ox++, p += bpp) {
        int err = cur_err_dirty ? err_cur[ox + 1] : 0;
        int lum;
        if (bpp == 1) {
            lum = (int)p[0];
            if (lum >= 244 && err == 0)
                continue;
        } else {
            if (p[0] >= 244 && p[1] >= 244 && p[2] >= 244 && err == 0)
                continue;
            lum = rgb_lum(p);
            if (lum >= 244 && err == 0)
                continue;
        }

        int val = lum + err;
        if (val < 0)
            val = 0;
        else if (val > 255)
            val = 255;

        uint8_t bits2;
        int qerr;
        if (val < 110) {
            bits2 = 3u; // 11: full 600-dpi black dot
            qerr = (lum <= 64) ? 0 : val;
        } else if (val < 185) {
            int sx = src_x0 + ox;
            int left_lum, right_lum;
            if (bpp == 1) {
                left_lum = (sx > 0) ? (int)p[-1] : lum;
                right_lum = (sx + 1 < src_w) ? (int)p[1] : lum;
            } else {
                left_lum = (sx > 0) ? rgb_lum(p - 3) : lum;
                right_lum = (sx + 1 < src_w) ? rgb_lum(p + 3) : lum;
            }
            if (left_lum + 16 < right_lum)
                bits2 = 2u; // 10: left half-dot
            else if (right_lum + 16 < left_lum)
                bits2 = 1u; // 01: right half-dot
            else
                bits2 = ((ox & 1) ^ line_parity) ? 2u : 1u;
            qerr = val - 128;
        } else {
            bits2 = 0u; // 00: white
            qerr = (lum >= 244) ? 0 : (val - 255);
        }

        if (qerr != 0) {
            if (!cur_err_dirty) {
                memset(err_cur, 0, err_bytes);
                cur_err_dirty = true;
            }
            if (!nxt_has_err) {
                memset(err_nxt, 0, err_bytes);
                nxt_has_err = true;
            }
            err_cur[ox + 2] += (int16_t)((qerr * 7) / 16);
            err_nxt[ox + 0] += (int16_t)((qerr * 3) / 16);
            err_nxt[ox + 1] += (int16_t)((qerr * 5) / 16);
            err_nxt[ox + 2] += (int16_t)(qerr / 16);
        }
        if (bits2) {
            if (!row_has_ink) {
                if (j->cur_row_dirty)
                    memset(cur_row, 0, (size_t)j->row_bytes);
                row_has_ink = true;
            }
            cur_row[ox >> 2] |= (uint8_t)(bits2 << (6 - ((ox & 3) << 1)));
        }
    }

    if (nxt_has_err) {
        j->err_cur = err_nxt;
        j->err_nxt = err_cur;
        j->err_cur_dirty = true;
    } else {
        j->err_cur_dirty = false;
    }
    if (row_has_ink)
        j->cur_row_dirty = true;
    return row_has_ink;
}

int hp_xqx_page_line(xqx_job_t *j, int y, const uint8_t *px)
{
    if (!j || !j->open || j->failed || y != j->next_y || y >= j->src_h)
        return -1;
    j->next_y++;
    if (y < j->src_y0 || y >= j->src_y0 + j->height)
        return 0;

    if (px) {
        int avail = j->src_w - j->src_x0;
        if (avail < 0)
            avail = 0;
        int limit = avail < j->clip_w600 ? avail : j->clip_w600;
        bool row_has_ink = (j->bpp == 1) ? xqx_dither_row(j, px, limit, 1)
                                         : xqx_dither_row(j, px, limit, 3);
        j->lines++;
        if (jbig1_enc_row(&j->jbig, row_has_ink ? j->cur_row : NULL) != 0) {
            j->failed = true;
            return -1;
        }
        return 0;
    }

    j->err_cur_dirty = false;
    j->lines++;
    if (jbig1_enc_row(&j->jbig, NULL) != 0) {
        j->failed = true;
        return -1;
    }
    return 0;
}

int hp_xqx_page_end(xqx_job_t *j)
{
    if (!j || !j->open || j->failed)
        return -1;
    while (j->lines < j->height) {
        j->lines++;
        if (jbig1_enc_row(&j->jbig, NULL) != 0) {
            j->failed = true;
            return -1;
        }
    }
    if (jbig1_enc_finish(&j->jbig, false) != 0 || xqx_hdr(j, XQX_END_PAGE, 0) != 0) {
        j->failed = true;
        return -1;
    }
    j->open = false;
    j->pages++;
    return 0;
}

int hp_xqx_job_end(xqx_job_t *j, bool abort_now)
{
    if (!j)
        return -1;
    int rc = 0;
    if (!abort_now) {
        if (j->open && hp_xqx_page_end(j))
            j->failed = true;
        if (!j->failed && j->pages) {
            static const char eoj[] = UEL "@PJL EOJ\n" UEL;
            if (xqx_hdr(j, XQX_END_DOC, 0) || raw_write(j, eoj, sizeof(eoj) - 1) ||
                (j->io.sync && j->io.sync(j->io.ctx) < 0))
                j->failed = true;
        }
        rc = j->failed ? -1 : 0;
    } else {
        rc = -1;
    }
    if (j->jbig_init)
        jbig1_enc_free(&j->jbig);
    free(j->cur_row);
    free(j->err_cur);
    free(j->err_nxt);
    free(j);
    return rc;
}

void hp_xqx_get_stats(const xqx_job_t *j, xqx_stats_t *out)
{
    if (!out)
        return;
    memset(out, 0, sizeof(*out));
    if (!j)
        return;
    out->video_bpp = 2;
    out->raster_x = j->width;
    out->video_x = j->clip_w600;
    out->video_y = j->height;
    out->jbig_chunks = j->jbig_chunks;
    out->xqx_bytes = j->xqx_bytes;
}