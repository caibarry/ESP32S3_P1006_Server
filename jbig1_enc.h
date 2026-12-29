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
// Shared by HP ZjStream (hp_zjstream.c) and HP XQX (hp_xqx.c).
//
// v40 更新：
//  - 新增 prev_all_zero 旗標，全白列（row_bits == NULL）之 LTP 判定由 O(row_bytes) 優化為 O(1)。
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define JBIG1_CHUNK_SIZE 65536u

typedef int (*jbig1_emit_fn)(void *ctx, const uint8_t *data, size_t len);

typedef struct {
    int width, height, row_bytes, lines;
    uint32_t l0;
    bool failed, finished, ltp_old, prev_all_zero;
    bool no_tp; // set after init: no typical prediction (OPTIONS 0x40), ORDER 0
    uint32_t qm_c, qm_a, qm_sc;
    int qm_ct, qm_buf;
    uint8_t st[1024]; // bit 7: MPS, bits 6..0: Table 24 state [0..112]
    uint8_t *prev_row;
    uint8_t *bid_buf;
    size_t bid_cap;
    size_t bid_used;
    jbig1_emit_fn emit;
    void *emit_ctx;
} jbig1_enc_t;

int jbig1_enc_init(jbig1_enc_t *e, int width, int height, uint32_t l0, jbig1_emit_fn emit, void *ctx);
int jbig1_enc_reset(jbig1_enc_t *e);
void jbig1_enc_bih(const jbig1_enc_t *e, uint8_t bih[20]);
// Encodes one packed 1-bpp MSB-first row (row_bits NULL = white row).
int jbig1_enc_row(jbig1_enc_t *e, const uint8_t *row_bits);
int jbig1_enc_finish(jbig1_enc_t *e, bool pad_word);
void jbig1_enc_free(jbig1_enc_t *e);

#ifdef __cplusplus
}
#endif