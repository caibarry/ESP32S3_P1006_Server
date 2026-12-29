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
// Revision History:
//   v39:
//     - Opt: Increase initial ipp_out_t capacity in put() from 1024 to 4096 bytes (PSRAM)
//            to eliminate 2 reallocs on every Get-Printer-Attributes response.
#include "ipp.h"
#include "ap_mem.h"

#include <stdlib.h>
#include <string.h>
#include <time.h>

#define IPP_MAX_ATTR_SECTION (32 * 1024)
#define IPP_MAX_OUT_BUF      (64 * 1024)
#define IPP_OUT_INIT_CAP     4096       // v39: fits typical Get-Printer-Attributes without realloc
#define IPP_TAG_MAX_DELIM    0x0a       // IANA IPP delimiter tags: 0x01..0x0a (RFC 8010 + PWG 5100.5/5100.22)

// --- request ----------------------------------------------------------------

static int read_n(ipp_read_fn read, void *ctx, uint8_t *buf, size_t n)
{
    return n == 0 ? 0 : (read(ctx, buf, n) == (int)n ? 0 : -1);
}

int ipp_request_read(ipp_request_t *req, ipp_read_fn read, void *ctx)
{
    if (!req || !read)
        return IPP_BAD_REQUEST;
    memset(req, 0, sizeof(*req));

    int err = 0;
    uint8_t hdr[8];
    if (read_n(read, ctx, hdr, 8))
        return IPP_BAD_REQUEST;
    req->major = hdr[0];
    req->minor = hdr[1];
    req->op = (uint16_t)(((uint32_t)hdr[2] << 8) | hdr[3]);
    req->request_id = ((uint32_t)hdr[4] << 24) | ((uint32_t)hdr[5] << 16) |
                      ((uint32_t)hdr[6] << 8) | hdr[7];

    // Copy the attribute section into one buffer, then index it. Values are
    // read with their length prefixes so the parse below is bounds-safe.
    size_t cap = 2048;
    req->raw = (uint8_t *)AP_MALLOC_BULK(cap);
    if (!req->raw)
        return IPP_INTERNAL_ERROR;
    for (;;) {
        uint8_t tag;
        if (read_n(read, ctx, &tag, 1)) {
            err = IPP_BAD_REQUEST;
            goto fail;
        }
        size_t need = 1 + (tag > 0x0f ? 4 : 0);
        if (req->raw_len + need + 1 > cap) {
            if (cap >= IPP_MAX_ATTR_SECTION) {
                err = IPP_REQUEST_ENTITY_TOO_LARGE;
                goto fail;
            }
            cap *= 2;
            if (cap > IPP_MAX_ATTR_SECTION)
                cap = IPP_MAX_ATTR_SECTION;
            uint8_t *nb = (uint8_t *)AP_REALLOC_BULK(req->raw, cap);
            if (!nb) {
                err = IPP_INTERNAL_ERROR;
                goto fail;
            }
            req->raw = nb;
        }
        req->raw[req->raw_len++] = tag;
        if (tag == IPP_TAG_END)
            break;
        if (tag <= 0x0f) {
            if (tag < IPP_TAG_OPERATION || tag > IPP_TAG_MAX_DELIM) {
                err = IPP_BAD_REQUEST;
                goto fail;
            }
            continue;
        }
        // name-length, name, value-length, value
        for (int part = 0; part < 2; part++) {
            uint8_t lenb[2];
            if (read_n(read, ctx, lenb, 2)) {
                err = IPP_BAD_REQUEST;
                goto fail;
            }
            size_t len = ((size_t)lenb[0] << 8) | lenb[1];
            if (req->raw_len + 2 + len + 1 > IPP_MAX_ATTR_SECTION) {
                err = IPP_REQUEST_ENTITY_TOO_LARGE;
                goto fail;
            }
            if (req->raw_len + 2 + len + 1 > cap) {
                while (req->raw_len + 2 + len + 1 > cap)
                    cap *= 2;
                if (cap > IPP_MAX_ATTR_SECTION)
                    cap = IPP_MAX_ATTR_SECTION;
                uint8_t *nb = (uint8_t *)AP_REALLOC_BULK(req->raw, cap);
                if (!nb) {
                    err = IPP_INTERNAL_ERROR;
                    goto fail;
                }
                req->raw = nb;
            }
            req->raw[req->raw_len++] = lenb[0];
            req->raw[req->raw_len++] = lenb[1];
            if (read_n(read, ctx, req->raw + req->raw_len, len)) {
                err = IPP_BAD_REQUEST;
                goto fail;
            }
            req->raw_len += len;
        }
    }

    // index
    uint8_t group = 0;
    bool group_start = false;
    size_t p = 0;
    while (p < req->raw_len) {
        uint8_t tag = req->raw[p++];
        if (tag == IPP_TAG_END)
            break;
        if (tag <= 0x0f) {
            group = tag;
            group_start = true;
            continue;
        }
        if (group == 0) {
            err = IPP_BAD_REQUEST;
            goto fail;
        }
        // A truncated attribute must never read past the copied section.
        if (req->raw_len - p < 2) {
            err = IPP_BAD_REQUEST;
            goto fail;
        }
        uint16_t nl = (uint16_t)(((uint32_t)req->raw[p] << 8) | req->raw[p + 1]);
        p += 2;
        if (req->raw_len - p < (size_t)nl + 2) {
            err = IPP_BAD_REQUEST;
            goto fail;
        }
        const char *name = (const char *)req->raw + p;
        p += nl;
        uint16_t vl = (uint16_t)(((uint32_t)req->raw[p] << 8) | req->raw[p + 1]);
        p += 2;
        if (req->raw_len - p < (size_t)vl) {
            err = IPP_BAD_REQUEST;
            goto fail;
        }
        const uint8_t *val = req->raw + p;
        p += vl;
        // Silently dropping attributes would hide printer-uri or
        // requested-attributes, so refuse the request instead.
        if (req->nattrs >= IPP_MAX_ATTRS) {
            err = IPP_REQUEST_ENTITY_TOO_LARGE;
            goto fail;
        }
        ipp_attr_t *a = &req->attrs[req->nattrs++];
        a->group = group;
        a->group_start = group_start;
        group_start = false;
        a->tag = tag;
        a->name = name;
        a->name_len = nl;
        a->value = val;
        a->value_len = vl;
    }
    // Accepted versions must match the advertised ipp-versions-supported
    // (1.0, 1.1, 2.0, 2.1), the same set cupsd advertises.
    if (!((req->major == 1 || req->major == 2) && req->minor <= 1)) {
        err = IPP_VERSION_NOT_SUPPORTED;
        goto fail;
    }
    return 0;

fail:
    free(req->raw);
    req->raw = NULL;
    req->raw_len = 0;
    req->nattrs = 0;
    return err;
}

void ipp_request_free(ipp_request_t *req)
{
    if (!req)
        return;
    free(req->raw);
    req->raw = NULL;
    req->raw_len = 0;
    req->nattrs = 0;
}

static bool name_eq(const ipp_attr_t *a, const char *name)
{
    size_t n = strlen(name);
    return a->name_len == n && memcmp(a->name, name, n) == 0;
}

int ipp_find_index(const ipp_request_t *req, uint8_t group, const char *name)
{
    if (!req || !name)
        return -1;
    for (int i = 0; i < req->nattrs; i++)
        if ((group == 0 || req->attrs[i].group == group) && name_eq(&req->attrs[i], name))
            return i;
    return -1;
}

const ipp_attr_t *ipp_find(const ipp_request_t *req, uint8_t group, const char *name)
{
    int i = ipp_find_index(req, group, name);
    return i < 0 ? NULL : &req->attrs[i];
}

const char *ipp_attr_str(const ipp_attr_t *a, char *out, size_t out_len)
{
    if (!out || !out_len)
        return "";
    out[0] = 0;
    if (!a)
        return out;
    size_t n = a->value_len < out_len - 1 ? a->value_len : out_len - 1;
    if (n > 0)
        memcpy(out, a->value, n);
    out[n] = 0;
    return out;
}

int ipp_attr_int(const ipp_attr_t *a, int def)
{
    if (!a || (a->tag != IPP_TAG_INTEGER && a->tag != IPP_TAG_ENUM) || a->value_len != 4)
        return def;
    return (int32_t)((uint32_t)a->value[0] << 24 | (uint32_t)a->value[1] << 16 |
                     (uint32_t)a->value[2] << 8 | a->value[3]);
}

bool ipp_attr_is(const ipp_attr_t *a, const char *s)
{
    if (!a || !s)
        return false;
    size_t n = strlen(s);
    return a->value_len == n && memcmp(a->value, s, n) == 0;
}

// --- response ---------------------------------------------------------------

void ipp_out_init(ipp_out_t *o)
{
    if (!o)
        return;
    memset(o, 0, sizeof(*o));
}

void ipp_out_free(ipp_out_t *o)
{
    if (!o)
        return;
    free(o->buf);
    memset(o, 0, sizeof(*o));
}

static void put(ipp_out_t *o, const void *data, size_t n)
{
    if (!o || !n || o->oom) // unnamed values and empty collections may pass NULL
        return;
    if (!data || n > IPP_MAX_OUT_BUF || o->len > IPP_MAX_OUT_BUF - n) {
        o->oom = true;
        return;
    }
    if (o->len + n > o->cap) {
        size_t cap = o->cap ? o->cap : IPP_OUT_INIT_CAP;
        while (cap < o->len + n)
            cap *= 2;
        if (cap > IPP_MAX_OUT_BUF)
            cap = IPP_MAX_OUT_BUF;
        uint8_t *nb = (uint8_t *)AP_REALLOC_BULK(o->buf, cap);
        if (!nb) {
            o->oom = true;
            return;
        }
        o->buf = nb;
        o->cap = cap;
    }
    memcpy(o->buf + o->len, data, n);
    o->len += n;
}

static void put8(ipp_out_t *o, uint8_t v)
{
    put(o, &v, 1);
}

static void put16(ipp_out_t *o, uint16_t v)
{
    uint8_t b[2] = {(uint8_t)(v >> 8), (uint8_t)v};
    put(o, b, 2);
}

static void put32(ipp_out_t *o, int32_t v)
{
    uint32_t u = (uint32_t)v;
    uint8_t b[4] = {(uint8_t)(u >> 24), (uint8_t)(u >> 16), (uint8_t)(u >> 8), (uint8_t)u};
    put(o, b, 4);
}

void ipp_out_header(ipp_out_t *o, uint8_t major, uint8_t minor, uint16_t status, uint32_t request_id)
{
    put8(o, major);
    put8(o, minor);
    put16(o, status);
    put32(o, (int32_t)request_id);
}

void ipp_out_group(ipp_out_t *o, uint8_t group_tag)
{
    put8(o, group_tag);
}

void ipp_out_end(ipp_out_t *o)
{
    put8(o, IPP_TAG_END);
}

void ipp_out_append(ipp_out_t *dst, const ipp_out_t *src)
{
    if (!dst || !src)
        return;
    if (src->oom)
        dst->oom = true;
    else
        put(dst, src->buf, src->len);
}

void ipp_out_raw(ipp_out_t *o, uint8_t tag, const char *name, const void *value, size_t len)
{
    if (!o || o->oom)
        return;
    size_t nl = name ? strlen(name) : 0;
    if (nl > 0xffffu || len > 0xffffu || (len > 0 && !value)) {
        o->oom = true;
        return;
    }
    put8(o, tag);
    put16(o, (uint16_t)nl);
    put(o, name, nl);
    put16(o, (uint16_t)len);
    put(o, value, len);
}

void ipp_out_str(ipp_out_t *o, uint8_t tag, const char *name, const char *s)
{
    if (!o || o->oom)
        return;
    if (!s) {
        o->oom = true;
        return;
    }
    ipp_out_raw(o, tag, name, s, strlen(s));
}

void ipp_out_int(ipp_out_t *o, uint8_t tag, const char *name, int32_t v)
{
    uint32_t u = (uint32_t)v;
    uint8_t b[4] = {(uint8_t)(u >> 24), (uint8_t)(u >> 16), (uint8_t)(u >> 8), (uint8_t)u};
    ipp_out_raw(o, tag, name, b, 4);
}

void ipp_out_bool(ipp_out_t *o, const char *name, bool v)
{
    uint8_t b = v ? 1 : 0;
    ipp_out_raw(o, IPP_TAG_BOOLEAN, name, &b, 1);
}

void ipp_out_range(ipp_out_t *o, const char *name, int32_t lo, int32_t hi)
{
    uint8_t b[8];
    for (int i = 0; i < 4; i++) {
        b[i] = (uint8_t)((uint32_t)lo >> (24 - 8 * i));
        b[4 + i] = (uint8_t)((uint32_t)hi >> (24 - 8 * i));
    }
    ipp_out_raw(o, IPP_TAG_RANGE, name, b, 8);
}

void ipp_out_res(ipp_out_t *o, const char *name, int32_t xres, int32_t yres)
{
    uint8_t b[9];
    for (int i = 0; i < 4; i++) {
        b[i] = (uint8_t)((uint32_t)xres >> (24 - 8 * i));
        b[4 + i] = (uint8_t)((uint32_t)yres >> (24 - 8 * i));
    }
    b[8] = 3;   // dots per inch
    ipp_out_raw(o, IPP_TAG_RESOLUTION, name, b, 9);
}

void ipp_out_date(ipp_out_t *o, const char *name, int64_t unix_time)
{
    if (!o || o->oom)
        return;
    time_t t = (time_t)unix_time;
    struct tm tm;
    memset(&tm, 0, sizeof(tm));
    if (!gmtime_r(&t, &tm) || tm.tm_year + 1900 < 0 || tm.tm_year + 1900 > 65535) {
        uint8_t z[11] = {0, 0, 1, 1, 0, 0, 0, 0, '+', 0, 0};
        ipp_out_raw(o, IPP_TAG_DATE, name, z, sizeof(z));
        return;
    }
    uint16_t year = (uint16_t)(tm.tm_year + 1900);
    uint8_t b[11] = {
        (uint8_t)(year >> 8), (uint8_t)year, (uint8_t)(tm.tm_mon + 1),
        (uint8_t)tm.tm_mday, (uint8_t)tm.tm_hour, (uint8_t)tm.tm_min, (uint8_t)tm.tm_sec, 0, '+', 0, 0,
    };
    ipp_out_raw(o, IPP_TAG_DATE, name, b, sizeof(b));
}

void ipp_out_strs(ipp_out_t *o, uint8_t tag, const char *name, const char *const *values)
{
    if (!o || !values)
        return;
    for (int i = 0; values[i]; i++)
        ipp_out_str(o, tag, i == 0 ? name : NULL, values[i]);
}

void ipp_out_coll_begin(ipp_out_t *o, const char *name)
{
    ipp_out_raw(o, IPP_TAG_BEGIN_COLLECTION, name, NULL, 0);
}

void ipp_out_member(ipp_out_t *o, const char *member)
{
    if (!o || o->oom)
        return;
    if (!member) {
        o->oom = true;
        return;
    }
    ipp_out_raw(o, IPP_TAG_MEMBERNAME, NULL, member, strlen(member));
}

void ipp_out_coll_end(ipp_out_t *o)
{
    ipp_out_raw(o, IPP_TAG_END_COLLECTION, NULL, NULL, 0);
}