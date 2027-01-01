// Vendored & adapted from OnelongX/ESP32-S3-PrintServer (MIT License)
// Copyright (c) 2026 Xuan-Son Nguyen <contact@ngxson.com>
//
// Standalone HP LaserJet P1006 XQX raster-to-JBIG1 driver.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define HP_XQX_DPI        600
#define HP_XQX_MARGIN_HMM 423
#define HP_XQX_NUM_PAPERS 2

typedef struct {
    const char *name;           // "A4"
    const char *pwg;            // "iso_a4_210x297mm"
    int width, height;          // 1/100 mm
} xqx_paper_t;

extern const xqx_paper_t hp_xqx_papers[HP_XQX_NUM_PAPERS];

typedef struct {
    int (*write)(void *ctx, const uint8_t *data, size_t len);
    int (*sync)(void *ctx);
    void *ctx;
} xqx_io_t;

typedef struct xqx_job xqx_job_t;

typedef struct {
    int video_bpp;
    int raster_x;
    int video_x;
    int video_y;
    uint32_t jbig_chunks;
    uint64_t xqx_bytes;
} xqx_stats_t;

int hp_xqx_paper_for(int width_px, int height_px, int dpi);
xqx_job_t *hp_xqx_job_begin(const xqx_io_t *io, int dpi, int paper);
xqx_job_t *hp_xqx_job_begin_opts(const xqx_io_t *io, int dpi, int paper, int density, bool economode);
int hp_xqx_page_begin(xqx_job_t *j, int src_w, int src_h, int bpp);
int hp_xqx_page_line(xqx_job_t *j, int y, const uint8_t *px);
int hp_xqx_page_end(xqx_job_t *j);
int hp_xqx_job_end(xqx_job_t *j, bool abort_now);
void hp_xqx_get_stats(const xqx_job_t *j, xqx_stats_t *out);

#ifdef __cplusplus
}
#endif
