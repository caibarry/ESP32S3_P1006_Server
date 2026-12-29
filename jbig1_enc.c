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
//
// Clean-room MIT streaming ITU-T T.82 (JBIG1) QM-coder encoder.
// Produces D=0, P=1, MX=16, ORDER=0x03 (ILEAVE|SMID), OPTIONS=0x5c (LRLTWO|TPDON|TPBON|DPON, matches foo2xqx) with SDNORM.
//
// v42 更新：
//  - prev_row 配置退路改用 AP_MALLOC_BULK()，與 hp_xqx.c / raster.c 一致（優先 PSRAM 再退預設）。
//  - 補充 prev_all_zero 保守旗標語意註解。
//
// v40 更新：
//  - 利用 prev_all_zero 旗標將全白列（row_bits == NULL）LTP 判斷由 O(row_bytes) 降為 O(1)。
#include "jbig1_enc.h"
#include "ap_mem.h"

#include <limits.h>
#include <stdlib.h>
#include <string.h>

#ifdef ESP_PLATFORM
#include "esp_attr.h"
#define JBIG1_DRAM_ATTR DRAM_ATTR
#else
#define JBIG1_DRAM_ATTR
#endif

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize("O2")
#endif

typedef struct {
    uint8_t nlps;
    uint8_t nmps;
    uint8_t sw;
    uint8_t _pad;
} qm_trans_t;

// ITU-T T.82 Table 24 (113 states): LPS probability Qe and next state transitions.
#define QM_TABLE_ENTRIES \
    X(0x5a1d,  1,  1, 1) X(0x2586, 14,  2, 0) X(0x1114, 16,  3, 0) X(0x080b, 18,  4, 0) \
    X(0x03d8, 20,  5, 0) X(0x01da, 23,  6, 0) X(0x00e5, 25,  7, 0) X(0x006f, 28,  8, 0) \
    X(0x0036, 30,  9, 0) X(0x001a, 33, 10, 0) X(0x000d, 35, 11, 0) X(0x0006,  9, 12, 0) \
    X(0x0003, 10, 13, 0) X(0x0001, 12, 13, 0) X(0x5a7f, 15, 15, 1) X(0x3f25, 36, 16, 0) \
    X(0x2cf2, 38, 17, 0) X(0x207c, 39, 18, 0) X(0x17b9, 40, 19, 0) X(0x1182, 42, 20, 0) \
    X(0x0cef, 43, 21, 0) X(0x09a1, 45, 22, 0) X(0x072f, 46, 23, 0) X(0x055c, 48, 24, 0) \
    X(0x0406, 49, 25, 0) X(0x0303, 51, 26, 0) X(0x0240, 52, 27, 0) X(0x01b1, 54, 28, 0) \
    X(0x0144, 56, 29, 0) X(0x00f5, 57, 30, 0) X(0x00b7, 59, 31, 0) X(0x008a, 60, 32, 0) \
    X(0x0068, 62, 33, 0) X(0x004e, 63, 34, 0) X(0x003b, 32, 35, 0) X(0x002c, 33,  9, 0) \
    X(0x5ae1, 37, 37, 1) X(0x484c, 64, 38, 0) X(0x3a0d, 65, 39, 0) X(0x2ef1, 67, 40, 0) \
    X(0x261f, 68, 41, 0) X(0x1f33, 69, 42, 0) X(0x19a8, 70, 43, 0) X(0x1518, 72, 44, 0) \
    X(0x1177, 73, 45, 0) X(0x0e74, 74, 46, 0) X(0x0bfb, 75, 47, 0) X(0x09f8, 77, 48, 0) \
    X(0x0861, 78, 49, 0) X(0x0706, 79, 50, 0) X(0x05cd, 48, 51, 0) X(0x04de, 50, 52, 0) \
    X(0x040f, 50, 53, 0) X(0x0363, 51, 54, 0) X(0x02d4, 52, 55, 0) X(0x025c, 53, 56, 0) \
    X(0x01f8, 54, 57, 0) X(0x01a4, 55, 58, 0) X(0x0160, 56, 59, 0) X(0x0125, 57, 60, 0) \
    X(0x00f6, 58, 61, 0) X(0x00cb, 59, 62, 0) X(0x00ab, 61, 63, 0) X(0x008f, 61, 32, 0) \
    X(0x5b12, 65, 65, 1) X(0x4d04, 80, 66, 0) X(0x412c, 81, 67, 0) X(0x37d8, 82, 68, 0) \
    X(0x2fe8, 83, 69, 0) X(0x293c, 84, 70, 0) X(0x2379, 86, 71, 0) X(0x1edf, 87, 72, 0) \
    X(0x1aa9, 87, 73, 0) X(0x174e, 72, 74, 0) X(0x1424, 72, 75, 0) X(0x119c, 74, 76, 0) \
    X(0x0f6b, 74, 77, 0) X(0x0d51, 75, 78, 0) X(0x0bb6, 77, 79, 0) X(0x0a40, 77, 48, 0) \
    X(0x5832, 80, 81, 1) X(0x4d1c, 88, 82, 0) X(0x438e, 89, 83, 0) X(0x3bdd, 90, 84, 0) \
    X(0x34ee, 91, 85, 0) X(0x2eae, 92, 86, 0) X(0x299a, 93, 87, 0) X(0x2516, 86, 71, 0) \
    X(0x5570, 88, 89, 1) X(0x4ca9, 95, 90, 0) X(0x44d9, 96, 91, 0) X(0x3e22, 97, 92, 0) \
    X(0x3824, 99, 93, 0) X(0x32b4, 99, 94, 0) X(0x2e17, 93, 86, 0) X(0x56a8, 95, 96, 1) \
    X(0x4f46, 101, 97, 0) X(0x47e5, 102, 98, 0) X(0x41cf, 103, 99, 0) X(0x3c3d, 104, 100, 0) \
    X(0x375e, 99, 93, 0) X(0x5231, 105, 102, 0) X(0x4c0f, 106, 103, 0) X(0x4639, 107, 104, 0) \
    X(0x415e, 103, 99, 0) X(0x5627, 105, 106, 1) X(0x50e7, 108, 107, 0) X(0x4b85, 109, 103, 0) \
    X(0x5597, 110, 109, 0) X(0x504f, 111, 107, 0) X(0x5a10, 110, 111, 1) X(0x5522, 112, 109, 0) \
    X(0x59eb, 112, 111, 1)

static const JBIG1_DRAM_ATTR uint16_t qm_qe[113] = {
#define X(qe, nlps, nmps, sw) (qe),
    QM_TABLE_ENTRIES
#undef X
};

static const JBIG1_DRAM_ATTR qm_trans_t qm_trans[113] = {
#define X(qe, nlps, nmps, sw) {(nlps), (nmps), (sw), 0},
    QM_TABLE_ENTRIES
#undef X
};

static int bid_flush(jbig1_enc_t *e, bool pad_word)
{
    if (e->failed)
        return -1;
    if (pad_word) {
        while (e->bid_used & 3u)
            e->bid_buf[e->bid_used++] = 0x00;
    }
    if (e->bid_used == 0)
        return 0;
    int rc = e->emit(e->emit_ctx, e->bid_buf, e->bid_used);
    if (rc < 0)
        e->failed = true;
    e->bid_used = 0;
    return e->failed ? -1 : 0;
}

static int bid_byte(jbig1_enc_t *e, uint8_t b)
{
    if (e->failed)
        return -1;
    if (e->bid_used >= e->bid_cap && bid_flush(e, false))
        return -1;
    e->bid_buf[e->bid_used++] = b;
    return 0;
}

static void qm_init_stripe(jbig1_enc_t *e, bool reset_contexts)
{
    if (reset_contexts)
        memset(e->st, 0, sizeof(e->st));
    e->qm_c = 0;
    e->qm_a = 0x10000u;
    e->qm_sc = 0;
    e->qm_ct = 11;
    e->qm_buf = -1;
}

static void qm_byte_out(jbig1_enc_t *e)
{
    uint32_t temp = e->qm_c >> 19;
    if (temp > 0xffu) {
        if (e->qm_buf >= 0) {
            uint8_t b = (uint8_t)(e->qm_buf + 1);
            bid_byte(e, b);
            if (b == 0xff)
                bid_byte(e, 0x00);
        }
        for (; e->qm_sc; e->qm_sc--)
            bid_byte(e, 0x00);
        e->qm_buf = (int)(temp & 0xffu);
    } else if (temp == 0xffu) {
        e->qm_sc++;
    } else {
        if (e->qm_buf >= 0)
            bid_byte(e, (uint8_t)e->qm_buf);
        for (; e->qm_sc; e->qm_sc--) {
            bid_byte(e, 0xff);
            bid_byte(e, 0x00);
        }
        e->qm_buf = (int)temp;
    }
    e->qm_c &= 0x7ffffu;
    e->qm_ct = 8;
}

static void __attribute__((noinline)) qm_renorm(jbig1_enc_t *e)
{
    uint32_t a = e->qm_a;
    uint32_t c = e->qm_c;
    int ct = e->qm_ct;

    do {
        a <<= 1;
        c <<= 1;
        if (--ct == 0) {
            e->qm_c = c;
            e->qm_ct = ct;
            qm_byte_out(e);
            c = e->qm_c;
            ct = e->qm_ct;
        }
    } while (a < 0x8000u);

    e->qm_a = a;
    e->qm_c = c;
    e->qm_ct = ct;
}

static void qm_encode(jbig1_enc_t *e, int cx, int pix)
{
    uint8_t entry = e->st[cx];
    uint8_t ss = entry & 0x7fu;
    uint8_t mps = (uint8_t)(entry >> 7);
    uint32_t qe = qm_qe[ss];

    if (pix != mps) {
        e->qm_a -= qe;
        if (e->qm_a >= qe) {
            e->qm_c += e->qm_a;
            e->qm_a = qe;
        }
        mps ^= qm_trans[ss].sw;
        e->st[cx] = (uint8_t)((mps << 7) | qm_trans[ss].nlps);
    } else {
        e->qm_a -= qe;
        if (e->qm_a & 0xffff8000u)
            return;
        if (e->qm_a < qe) {
            e->qm_c += e->qm_a;
            e->qm_a = qe;
        }
        e->st[cx] = (uint8_t)((mps << 7) | qm_trans[ss].nmps);
    }

    qm_renorm(e);
}

static inline __attribute__((always_inline)) void qm_encode_fast(
    jbig1_enc_t *e, int cx, int pix,
    uint32_t *pa, uint32_t *pc, int *pct)
{
    uint8_t entry = e->st[cx];
    uint8_t ss = entry & 0x7fu;
    uint8_t mps = (uint8_t)(entry >> 7);
    uint32_t qe = qm_qe[ss];
    uint32_t a = *pa - qe;

    if (pix != mps) {
        if (a >= qe) {
            *pc += a;
            a = qe;
        }
        mps ^= qm_trans[ss].sw;
        e->st[cx] = (uint8_t)((mps << 7) | qm_trans[ss].nlps);
    } else {
        if (a & 0xffff8000u) {
            *pa = a;
            return;
        }
        if (a < qe) {
            *pc += a;
            a = qe;
        }
        e->st[cx] = (uint8_t)((mps << 7) | qm_trans[ss].nmps);
    }

    e->qm_a = a;
    e->qm_c = *pc;
    e->qm_ct = *pct;
    qm_renorm(e);
    *pa = e->qm_a;
    *pc = e->qm_c;
    *pct = e->qm_ct;
}

static int qm_flush_stripe(jbig1_enc_t *e)
{
    uint32_t temp = (e->qm_a - 1u + e->qm_c) & 0xffff0000u;
    e->qm_c = (temp < e->qm_c) ? (temp + 0x8000u) : temp;
    e->qm_c <<= e->qm_ct;
    if (e->qm_c & 0xf8000000u) {
        if (e->qm_buf >= 0) {
            uint8_t b = (uint8_t)(e->qm_buf + 1);
            bid_byte(e, b);
            if (b == 0xff)
                bid_byte(e, 0x00);
        }
        if (e->qm_c & 0x07fff800u) {
            for (; e->qm_sc; e->qm_sc--)
                bid_byte(e, 0x00);
        } else {
            e->qm_sc = 0;
        }
    } else {
        if (e->qm_buf >= 0)
            bid_byte(e, (uint8_t)e->qm_buf);
        for (; e->qm_sc; e->qm_sc--) {
            bid_byte(e, 0xff);
            bid_byte(e, 0x00);
        }
    }
    if (e->qm_c & 0x07fff800u) {
        uint8_t b1 = (uint8_t)((e->qm_c >> 19) & 0xffu);
        bid_byte(e, b1);
        if (b1 == 0xff)
            bid_byte(e, 0x00);
        if (e->qm_c & 0x0007f800u) {
            uint8_t b2 = (uint8_t)((e->qm_c >> 11) & 0xffu);
            bid_byte(e, b2);
            if (b2 == 0xff)
                bid_byte(e, 0x00);
        }
    }
    return bid_byte(e, 0xff) || bid_byte(e, 0x02) ? -1 : 0; // SDNORM
}

int jbig1_enc_init(jbig1_enc_t *e, int width, int height, uint32_t l0, jbig1_emit_fn emit, void *ctx)
{
    if (!e || !emit || width < 8 || width > INT_MAX - 7 || height < 1 || l0 < 1)
        return -1;
    memset(e, 0, sizeof(*e));
    e->failed = true;
    e->width = width;
    e->height = height;
    e->row_bytes = (width + 7) / 8;
    e->l0 = l0;
    e->emit = emit;
    e->emit_ctx = ctx;
    e->prev_row = (uint8_t *)AP_MALLOC_FAST((size_t)e->row_bytes);
    if (!e->prev_row)
        e->prev_row = (uint8_t *)AP_MALLOC_BULK((size_t)e->row_bytes);
    if (!e->prev_row)
        return -1;
    memset(e->prev_row, 0, (size_t)e->row_bytes);
    e->prev_all_zero = true;
    e->bid_buf = (uint8_t *)AP_MALLOC_BULK(JBIG1_CHUNK_SIZE + 4u);
    e->bid_cap = JBIG1_CHUNK_SIZE;
    if (!e->bid_buf) {
        e->bid_buf = (uint8_t *)malloc(4096u + 4u);
        e->bid_cap = 4096u;
    }
    if (!e->bid_buf) {
        free(e->prev_row);
        e->prev_row = NULL;
        e->bid_cap = 0;
        return -1;
    }
    qm_init_stripe(e, true);
    e->failed = false;
    return 0;
}

int jbig1_enc_reset(jbig1_enc_t *e)
{
    if (!e || !e->emit || !e->prev_row || !e->bid_buf || e->row_bytes < 1 || e->height < 1 || e->l0 < 1)
        return -1;
    e->lines = 0;
    e->failed = false;
    e->finished = false;
    e->ltp_old = false;
    e->prev_all_zero = true;
    e->bid_used = 0;
    memset(e->prev_row, 0, (size_t)e->row_bytes);
    qm_init_stripe(e, true);
    return 0;
}

void jbig1_enc_bih(const jbig1_enc_t *e, uint8_t bih[20])
{
    if (!e || !bih)
        return;
    memset(bih, 0, 20);
    bih[0] = 0; // DL
    bih[1] = 0; // D
    bih[2] = 1; // P
    bih[4] = (uint8_t)((uint32_t)e->width >> 24);
    bih[5] = (uint8_t)((uint32_t)e->width >> 16);
    bih[6] = (uint8_t)((uint32_t)e->width >> 8);
    bih[7] = (uint8_t)(uint32_t)e->width;
    bih[8] = (uint8_t)((uint32_t)e->height >> 24);
    bih[9] = (uint8_t)((uint32_t)e->height >> 16);
    bih[10] = (uint8_t)((uint32_t)e->height >> 8);
    bih[11] = (uint8_t)(uint32_t)e->height;
    bih[12] = (uint8_t)(e->l0 >> 24);
    bih[13] = (uint8_t)(e->l0 >> 16);
    bih[14] = (uint8_t)(e->l0 >> 8);
    bih[15] = (uint8_t)e->l0;
    bih[16] = e->no_tp ? 0 : 16;    // MX = 16 (matches foo2xqx)
    bih[17] = 0;                    // MY = 0
    bih[18] = e->no_tp ? 0x00 : 0x03; // ILEAVE | SMID
    bih[19] = e->no_tp ? 0x40 : 0x5c; // LRLTWO | TPDON | TPBON | DPON (matches foo2xqx)
}

int jbig1_enc_row(jbig1_enc_t *e, const uint8_t *row_bits)
{
    if (!e || e->failed || e->finished || !e->prev_row || !e->bid_buf || e->lines >= e->height)
        return -1;

    const int bytes = e->row_bytes;
    const int tail_bits = e->width & 7;
    const uint8_t tail_mask = tail_bits ? (uint8_t)(0xffu << (8 - tail_bits)) : 0xffu;

    bool ltp = false;
    if (!e->no_tp) {
        if (row_bits) {
            ltp = (bytes == 1 || memcmp(row_bits, e->prev_row, (size_t)(bytes - 1)) == 0) &&
                  (((row_bits[bytes - 1] ^ e->prev_row[bytes - 1]) & tail_mask) == 0);
        } else {
            // prev_all_zero == true 保證 prev_row 全為 0，達成 O(1) 全白列 LTP 判定
            ltp = e->prev_all_zero;
        }
    }

    if (!e->no_tp)
        qm_encode(e, 0x195 /* TPB2CX */, ltp == e->ltp_old ? 1 : 0);
    e->ltp_old = ltp;

    if (!ltp && !e->failed) {
        uint32_t a = e->qm_a;
        uint32_t c = e->qm_c;
        int ct = e->qm_ct;
        const uint8_t *prev = e->prev_row;

        uint32_t h1 = 0;
        uint32_t h2 = (uint32_t)prev[0] << 8;

        for (int byte_i = 0; byte_i < bytes - 1; byte_i++) {
            if (e->failed)
                break;

            if (row_bits)
                h1 |= row_bits[byte_i];
            h2 |= prev[byte_i + 1];

            // 8-pixel all-white fast path: equivalent to 8 consecutive qm_encode(e, 0, 0).
            if (((h1 & 0x0fffu) | (h2 & 0x7ffc0u)) == 0) {
                uint8_t st0 = e->st[0];
                uint32_t qe8 = (uint32_t)qm_qe[st0 & 0x7fu] << 3;
                if ((st0 >> 7) == 0 && a >= 0x8000u + qe8) {
                    a -= qe8;
                    h1 <<= 8;
                    h2 <<= 8;
                    continue;
                }
            }

            for (int bit = 0; bit < 8; bit++) {
                h1 <<= 1;
                h2 <<= 1;
                int cx = (int)(((h2 >> 10) & 0x3f0u) | ((h1 >> 9) & 0x00fu));
                qm_encode_fast(e, cx, (int)((h1 >> 8) & 1u), &a, &c, &ct);
            }
        }

        if (!e->failed) {
            const int last = bytes - 1;
            const int bits = tail_bits ? tail_bits : 8;
            if (row_bits)
                h1 |= (uint32_t)(row_bits[last] & tail_mask);
            for (int bit = 0; bit < bits; bit++) {
                h1 <<= 1;
                h2 <<= 1;
                int cx = (int)(((h2 >> 10) & 0x3f0u) | ((h1 >> 9) & 0x00fu));
                qm_encode_fast(e, cx, (int)((h1 >> 8) & 1u), &a, &c, &ct);
            }
        }

        e->qm_a = a;
        e->qm_c = c;
        e->qm_ct = ct;

        if (!e->failed) {
            if (row_bits) {
                memcpy(e->prev_row, row_bits, (size_t)bytes);
                e->prev_row[bytes - 1] &= tail_mask;
                // 保守標記：僅 row_bits == NULL 時確定全白並設 true，非 NULL 一律設 false，
                // 以避免額外掃描整列且保證解碼端與編碼端 context 完全一致。
                e->prev_all_zero = false;
            } else {
                memset(e->prev_row, 0, (size_t)bytes);
                e->prev_all_zero = true;
            }
        }
    }

    e->lines++;
    if (((uint32_t)e->lines % e->l0) == 0 && e->lines < e->height) {
        if (qm_flush_stripe(e))
            return -1;
        qm_init_stripe(e, false);
    }
    return e->failed ? -1 : 0;
}

int jbig1_enc_finish(jbig1_enc_t *e, bool pad_word)
{
    if (!e || e->failed || e->finished || !e->bid_buf)
        return -1;
    e->finished = true;
    if (qm_flush_stripe(e) || bid_flush(e, pad_word))
        return -1;
    return e->failed ? -1 : 0;
}

void jbig1_enc_free(jbig1_enc_t *e)
{
    if (!e)
        return;
    free(e->prev_row);
    e->prev_row = NULL;
    free(e->bid_buf);
    e->bid_buf = NULL;
    e->bid_cap = 0;
    e->bid_used = 0;
    e->prev_all_zero = false;
    e->failed = true;
}