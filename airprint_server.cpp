// Port 631 AirPrint / IPP Everywhere server for ESP32-S3 HP LaserJet P1006.
// Adapted from OnelongX/ESP32-S3-PrintServer (MIT License) for cooperative
// single-threaded execution inside Arduino-ESP32 Core 4.0.0 loopTask.
//
// Revision History:
//   v39:
//     - Fix: airprint_server_stop() now immediately cancels any idle AP_JOB_PENDING job,
//            and s_start_us is initialized once so restarts never break ap_expire_pending().
//     - Fix: Skip draining/sending IPP response if server stopped mid-job (avoids 5s stall).
//     - Fix: printer-icons URI now explicitly targets Port 631 (/icon.png) via ap_ipp_http_uri().
//     - Fix: Send-Document checks printer readiness before printing and preserves AP_JOB_PENDING
//            on transient IPP_BUSY so AirPrint retries succeed.
//     - Fix: Auto-correct s_start_time after NTP sync and track printer-state-change-time/date-time.
//     - Fix: Harden HTTP parsing (trim trailing Host whitespace, return 431 on oversized headers,
//            strict 3-token request line & HTTP/1.x check, strict hex chunk size, strtol job-uri).
//     - Fix: RFC 8011 conformance (Get-Jobs limit <= 0 -> BAD_REQUEST, Cancel-My-Jobs no match ->
//            NOT_FOUND, ap_check_job_request checks group_start).
//     - Opt: Allocate ipp_request_t in PSRAM (AP_MALLOC_BULK) to preserve Internal DRAM.
//     - Opt: Add time budget + round-robin cursor to poll_control and absolute header deadline.
//
// Supported IPP operations:
//   Get-Printer-Attributes, Validate-Job, Create-Job, Send-Document,
//   Print-Job, Close-Job, Cancel-Job, Cancel-My-Jobs, Get-Job-Attributes,
//   Get-Jobs, Identify-Printer.
//
// Supported document formats (client-side rasterization only; no PDF engine):
//   image/urf (Apple URF "UNIRAST\0"), image/pwg-raster ("RaS2"),
//   application/octet-stream (auto-detected).

#include "airprint_server.h"

#include <WiFi.h>
#include <arpa/inet.h>
#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include <esp_timer.h>

#include "ap_icon_png.h"
#include "ap_mem.h"
#include "hp_xqx.h"
#include "ipp.h"
#include "raster.h"

#define AP_MAX_CONNS                 8
#define AP_MAX_JOBS                  8
#define AP_CONN_BUF_SIZE             2048
#define AP_IDLE_TIMEOUT_MS           15000U
#define AP_HDR_TIMEOUT_MS            2000U
#define AP_CTRL_BODY_TIMEOUT_MS      2000U
#define AP_CTRL_POLL_BODY_TIMEOUT_MS 500U
#define AP_CTRL_POLL_SEND_TIMEOUT_MS 500U
#define AP_CTRL_POLL_BUDGET_MS       100U   // v39: cap single poll_control slice during active printing
#define AP_DOC_BODY_TIMEOUT_MS       30000U
#define AP_SEND_TIMEOUT_MS           5000U
#define AP_DRAIN_TIMEOUT_MS          1500U
#define AP_SUCCESS_DRAIN_BYTES       256U
#define AP_SUCCESS_DRAIN_TIMEOUT_MS  300U
#define AP_CTRL_POLL_MS              30U
#define AP_PENDING_TIMEOUT_S         60
#define AP_MAX_HDR_LINE              512
#define AP_MAX_HEADERS               48
#define AP_NTP_VALID_EPOCH           1700000000LL // v39: threshold to detect NTP sync

#define AP_HW_ALERT_PAPER_EMPTY      0x01U
#define AP_HW_ALERT_ERROR            0x02U

enum {
    AP_JOB_PENDING    = 3,
    AP_JOB_HELD       = 4,
    AP_JOB_PROCESSING = 5,
    AP_JOB_CANCELED   = 7,
    AP_JOB_ABORTED    = 8,
    AP_JOB_COMPLETED  = 9,
};

struct ApJob {
    int id;
    int state;
    bool cancel;
    bool opening;
    bool closing;
    char name[64];
    char user[32];
    char host[32];
    char format[64];
    const char* reason;
    time_t created, processing, completed;
    int32_t created_at, processing_at, completed_at;
    int impressions;
    int sheets;
    uint64_t bytes;
    int line;
    int height;
    IPAddress peer_ip;
};

struct ApConn {
    int fd;
    IPAddress peer_ip;
    uint8_t buf[AP_CONN_BUF_SIZE];
    size_t pos;
    size_t len;
    uint32_t last_active_ms;
    uint32_t req_start_ms; // v39: absolute header start time (anti-slowloris)

    // Incremental HTTP header state
    bool req_started;
    bool hdr_done;
    int hdr_count;
    char req_line[256];
    size_t req_line_len;
    bool req_line_done;
    bool req_line_ovf;
    char hdr_line[AP_MAX_HDR_LINE];
    size_t hdr_line_len;
    bool hdr_line_ovf;

    // Parsed request fields
    char method[8];
    char path[128];
    char host[96];
    bool http10;
    bool keep_alive;
    bool has_length;
    bool length_valid;
    bool transfer_encoding;
    bool te_invalid;
    bool hdr_too_large; // v39: distinct 431 error for oversized header line
    bool chunked;
    bool expect_continue;
    int64_t remaining;
    bool body_eof;
    bool body_broken;
    bool in_chunks;
};

// =====================================================
// Module state
// =====================================================
static AirPrintBridge s_bridge;
static bool s_bridge_valid = false;
static bool s_running = false;
static int s_listen_fd = -1;
static ApConn* s_conns = NULL;      // allocated once in PSRAM
static ApJob s_jobs[AP_MAX_JOBS];
static int s_next_job_id = 1;
static ApJob* s_active_job = NULL;
static int s_active_slot = -1;
static bool s_in_poll_ctrl = false;
static bool s_in_poll = false;
static uint32_t s_jobs_completed = 0;
static int s_active_page = 0;
static int s_active_line_pct = 0;
static bool s_clock_inited = false;        // v39: preserve monotonic uptime across restarts
static time_t s_start_time = 0;
static int64_t s_start_us = 0;
static time_t s_state_change_time = 0;     // v39: track printer-state transitions
static int32_t s_state_change_uptime = 1;
static int s_last_printer_state = -1;
static uint32_t s_last_ctrl_poll_ms = 0;
static int s_ctrl_poll_cursor = 0;         // v39: round-robin cursor for poll_control fairness

// =====================================================
// Utility helpers
// =====================================================
static int64_t ap_now_us(void)
{
    return esp_timer_get_time();
}

static uint32_t ap_now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

static int32_t ap_uptime(void)
{
    return (int32_t)((ap_now_us() - s_start_us) / 1000000LL) + 1;
}

// v39: Backfill wall-clock timestamps once NTP finishes syncing after boot.
static void ap_sync_ntp_clock(time_t now)
{
    if ((int64_t)s_start_time < AP_NTP_VALID_EPOCH && (int64_t)now >= AP_NTP_VALID_EPOCH) {
        int32_t up = ap_uptime();
        time_t boot_t = now - (time_t)(up > 1 ? up - 1 : 0);
        s_start_time = boot_t;
        if ((int64_t)s_state_change_time < AP_NTP_VALID_EPOCH) {
            s_state_change_time = boot_t + (time_t)(s_state_change_uptime > 1 ? s_state_change_uptime - 1 : 0);
        }
    }
}

static void ap_logf(const char* fmt, ...)
{
    if (!s_bridge_valid || !s_bridge.log_msg) {
        return;
    }
    char buf[220];
    va_list args;
    va_start(args, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    if (n > 0) {
        s_bridge.log_msg(buf);
    }
}

static void ap_pump(bool allow_ctrl)
{
    if (s_bridge_valid && s_bridge.pump_system) {
        s_bridge.pump_system(true);
    }
    if (allow_ctrl && !s_in_poll_ctrl) {
        uint32_t now = ap_now_ms();
        if ((now - s_last_ctrl_poll_ms) >= AP_CTRL_POLL_MS) {
            s_last_ctrl_poll_ms = now;
            airprint_server_poll_control();
        }
    }
}

static const char* ap_strcasestr(const char* hay, const char* needle)
{
    if (!hay || !needle) {
        return NULL;
    }
    size_t nlen = strlen(needle);
    if (nlen == 0) {
        return hay;
    }
    for (const char* p = hay; *p; p++) {
        if (strncasecmp(p, needle, nlen) == 0) {
            return p;
        }
    }
    return NULL;
}

static bool ap_te_ends_chunked(const char* v)
{
    size_t n = strlen(v);
    while (n > 0 && (v[n - 1] == ' ' || v[n - 1] == '\t')) {
        n--;
    }
    if (n < 7 || strncasecmp(v + n - 7, "chunked", 7) != 0) {
        return false;
    }
    return (n == 7) || (v[n - 8] == ' ') || (v[n - 8] == '\t') || (v[n - 8] == ',');
}

static void ap_reset_req(ApConn* c)
{
    c->req_started = false;
    c->req_start_ms = 0;
    c->hdr_done = false;
    c->hdr_count = 0;
    c->req_line[0] = '\0';
    c->req_line_len = 0;
    c->req_line_done = false;
    c->req_line_ovf = false;
    c->hdr_line[0] = '\0';
    c->hdr_line_len = 0;
    c->hdr_line_ovf = false;

    c->method[0] = '\0';
    c->path[0] = '\0';
    c->host[0] = '\0';
    c->http10 = false;
    c->keep_alive = true;
    c->has_length = false;
    c->length_valid = false;
    c->transfer_encoding = false;
    c->te_invalid = false;
    c->hdr_too_large = false;
    c->chunked = false;
    c->expect_continue = false;
    c->remaining = 0;
    c->body_eof = false;
    c->body_broken = false;
    c->in_chunks = false;
}

static void ap_close_conn(ApConn* c)
{
    if (c->fd >= 0) {
        close(c->fd);
        c->fd = -1;
    }
    c->pos = 0;
    c->len = 0;
    ap_reset_req(c);
}

static bool ap_set_nonblock(int fd)
{
    int flags = fcntl(fd, F_GETFL, 0);
    if (flags < 0) {
        return false;
    }
    return fcntl(fd, F_SETFL, flags | O_NONBLOCK) == 0;
}

// =====================================================
// Non-blocking socket I/O
// =====================================================
static int ap_conn_fill_nb(ApConn* c)
{
    if (c->pos < c->len) {
        return 1;
    }
    ssize_t n = recv(c->fd, c->buf, sizeof(c->buf), 0);
    if (n > 0) {
        c->pos = 0;
        c->len = (size_t)n;
        c->last_active_ms = ap_now_ms();
        return 1;
    }
    if (n == 0) {
        errno = 0;
        return -1;
    }
    if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
        return 0;
    }
    return -1;
}

static int ap_conn_fill_until(ApConn* c, uint32_t deadline_ms, bool allow_ctrl, bool check_cancel)
{
    if (c->pos < c->len) {
        return 0;
    }
    for (;;) {
        if (check_cancel) {
            if (!s_running ||
                (s_active_job && s_active_job->cancel) ||
                (s_bridge_valid && s_bridge.is_cancel_requested && s_bridge.is_cancel_requested())) {
                if (s_active_job) {
                    s_active_job->cancel = true;
                }
                errno = ECANCELED;
                return -1;
            }
        }
        int r = ap_conn_fill_nb(c);
        if (r > 0) {
            return 0;
        }
        if (r < 0) {
            return -1;
        }
        if ((int32_t)(ap_now_ms() - deadline_ms) >= 0) {
            errno = ETIMEDOUT;
            return -1;
        }
        ap_pump(allow_ctrl);
        delay(1);
    }
}

static int ap_send_all(int fd, const void* data, size_t len)
{
    const uint8_t* p = (const uint8_t*)data;
    uint32_t deadline = ap_now_ms() + (s_in_poll_ctrl ? AP_CTRL_POLL_SEND_TIMEOUT_MS : AP_SEND_TIMEOUT_MS);

    while (len > 0) {
        ssize_t n = send(fd, p, len, 0);
        if (n > 0) {
            p += (size_t)n;
            len -= (size_t)n;
            continue;
        }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
            if ((int32_t)(ap_now_ms() - deadline) >= 0) {
                return -1;
            }
            ap_pump(false);
            delay(1);
            continue;
        }
        return -1;
    }
    return 0;
}

static bool ap_send_http(
    ApConn* c,
    const char* status,
    const char* type,
    const char* extra_headers,
    const void* body,
    size_t len
)
{
    char hdr[512];
    int n = snprintf(
        hdr,
        sizeof(hdr),
        "HTTP/1.1 %s\r\n"
        "Content-Type: %s\r\n"
        "Content-Length: %u\r\n"
        "%s"
        "Connection: %s\r\n\r\n",
        status,
        type,
        (unsigned)len,
        extra_headers ? extra_headers : "",
        c->keep_alive ? "keep-alive" : "close"
    );
    if (n <= 0 || (size_t)n >= sizeof(hdr)) {
        c->keep_alive = false;
        return false;
    }
    if (ap_send_all(c->fd, hdr, (size_t)n) != 0) {
        c->keep_alive = false;
        return false;
    }
    if (len > 0 && strcmp(c->method, "HEAD") != 0) {
        if (ap_send_all(c->fd, body, len) != 0) {
            c->keep_alive = false;
            return false;
        }
    }
    return true;
}

// =====================================================
// Chunked / Content-Length body reader
// =====================================================
static int ap_read_line_until(ApConn* c, char* out, size_t out_len, uint32_t deadline_ms, bool allow_ctrl, bool check_cancel)
{
    size_t n = 0;
    bool ovf = false;
    for (;;) {
        if (ap_conn_fill_until(c, deadline_ms, allow_ctrl, check_cancel) != 0) {
            return -1;
        }
        char ch = (char)c->buf[c->pos++];
        if (ch == '\n') {
            break;
        }
        if (ch != '\r') {
            if (n < out_len - 1) {
                out[n++] = ch;
            } else {
                ovf = true;
            }
            if (ch == '\0') {
                ovf = true;
            }
        }
    }
    out[n] = '\0';
    return ovf ? -2 : (int)n;
}

static int ap_body_read_until(ApConn* c, uint8_t* out, size_t n, uint32_t deadline_ms, bool allow_ctrl, bool check_cancel)
{
    if (c->body_eof) {
        return 0;
    }
    if (c->chunked && c->remaining == 0) {
        char line[256];
        if (c->in_chunks && ap_read_line_until(c, line, sizeof(line), deadline_ms, allow_ctrl, check_cancel) != 0) {
            c->body_broken = true;
            return -1;
        }
        if (ap_read_line_until(c, line, sizeof(line), deadline_ms, allow_ctrl, check_cancel) < 0) {
            c->body_broken = true;
            return -1;
        }
        // v39: RFC 9112 requires 1*HEXDIG (reject leading space, '+', '-', or "0x" prefix)
        if (!isxdigit((unsigned char)line[0]) ||
            (line[0] == '0' && (line[1] == 'x' || line[1] == 'X'))) {
            c->body_broken = true;
            return -1;
        }
        char* end = NULL;
        errno = 0;
        long long sz = strtoll(line, &end, 16);
        while (end && (*end == ' ' || *end == '\t')) {
            end++;
        }
        if (end == line || errno != 0 || sz < 0 || (end && *end != '\0' && *end != ';')) {
            c->body_broken = true;
            return -1;
        }
        c->in_chunks = true;
        if (sz == 0) {
            for (;;) {
                int tr = ap_read_line_until(c, line, sizeof(line), deadline_ms, allow_ctrl, check_cancel);
                if (tr < 0) {
                    c->body_broken = true;
                    return -1;
                }
                if (tr == 0) {
                    break;
                }
            }
            c->body_eof = true;
            return 0;
        }
        c->remaining = sz;
    }
    if (c->remaining <= 0) {
        c->body_eof = true;
        return 0;
    }
    if (ap_conn_fill_until(c, deadline_ms, allow_ctrl, check_cancel) != 0) {
        c->body_broken = true;
        return -1;
    }
    size_t take = c->len - c->pos;
    if (take > n) {
        take = n;
    }
    if ((int64_t)take > c->remaining) {
        take = (size_t)c->remaining;
    }
    memcpy(out, c->buf + c->pos, take);
    c->pos += take;
    c->remaining -= (int64_t)take;
    if (!c->chunked && c->remaining == 0) {
        c->body_eof = true;
    }
    return (int)take;
}

static int ap_body_read(ApConn* c, uint8_t* out, size_t n, uint32_t timeout_ms, bool allow_ctrl, bool check_cancel)
{
    return ap_body_read_until(c, out, n, ap_now_ms() + timeout_ms, allow_ctrl, check_cancel);
}

struct ApExactReader {
    ApConn* conn;
    uint32_t deadline_ms;
};

static int ap_body_read_exact(void* ctx, uint8_t* buf, size_t n)
{
    ApExactReader* r = (ApExactReader*)ctx;
    size_t got = 0;
    while (got < n) {
        int k = ap_body_read_until(r->conn, buf + got, n - got, r->deadline_ms, false, false);
        if (k <= 0) {
            return -1;
        }
        got += (size_t)k;
    }
    return (int)n;
}

static void ap_drain_body_limited(ApConn* c, size_t max_bytes, uint32_t timeout_ms)
{
    if (c->body_eof || c->body_broken) {
        if (!c->body_eof) {
            c->keep_alive = false;
        }
        return;
    }
    uint32_t deadline = ap_now_ms() + timeout_ms;
    uint8_t tmp[512];
    size_t drained = 0;
    while (!c->body_eof && drained < max_bytes) {
        size_t want = max_bytes - drained;
        if (want > sizeof(tmp)) {
            want = sizeof(tmp);
        }
        int k = ap_body_read_until(c, tmp, want, deadline, false, false);
        if (k <= 0) {
            break;
        }
        drained += (size_t)k;
    }
    if (!c->body_eof) {
        c->keep_alive = false;
    }
}

// =====================================================
// Incremental HTTP request header parser
// Returns: 0 = need more data, 1 = headers complete, -1 = error/close
// =====================================================
static void ap_process_header_line(ApConn* c, char* line, bool ovf)
{
    if (ovf) {
        // v39: report 431 Request Header Fields Too Large instead of mislabeling as TE error
        c->hdr_too_large = true;
        return;
    }
    char* v = strchr(line, ':');
    if (!v) {
        return;
    }
    *v++ = '\0';
    while (*v == ' ' || *v == '\t') {
        v++;
    }
    if (strcasecmp(line, "Content-Length") == 0) {
        char* end = NULL;
        errno = 0;
        long long val = strtoll(v, &end, 10);
        while (end && (*end == ' ' || *end == '\t')) {
            end++;
        }
        c->length_valid = !c->has_length && v[0] >= '0' && v[0] <= '9' && errno == 0 && end && *end == '\0' && val >= 0;
        c->remaining = val;
        c->has_length = true;
    } else if (strcasecmp(line, "Transfer-Encoding") == 0) {
        if (c->transfer_encoding || !ap_te_ends_chunked(v)) {
            c->te_invalid = true;
        }
        c->transfer_encoding = true;
        if (!c->te_invalid) {
            c->chunked = true;
        }
    } else if (strcasecmp(line, "Expect") == 0 && ap_strcasestr(v, "100-continue") != NULL) {
        c->expect_continue = true;
    } else if (strcasecmp(line, "Connection") == 0) {
        if (ap_strcasestr(v, "close") != NULL) {
            c->keep_alive = false;
        } else if (ap_strcasestr(v, "keep-alive") != NULL) {
            c->keep_alive = true;
        }
    } else if (strcasecmp(line, "Host") == 0) {
        // v39: trim trailing OWS so generated IPP/HTTP URIs never contain spaces
        size_t hlen = strlen(v);
        while (hlen > 0 && (v[hlen - 1] == ' ' || v[hlen - 1] == '\t')) {
            hlen--;
        }
        if (hlen > 0 && hlen < sizeof(c->host)) {
            memcpy(c->host, v, hlen);
            c->host[hlen] = '\0';
        }
    }
}

// v39: Strict request-line parser ("METHOD SP REQUEST-TARGET SP HTTP/1.x")
static bool ap_parse_request_line(ApConn* c)
{
    const char* s = c->req_line;
    const char* sp1 = strchr(s, ' ');
    if (!sp1 || sp1 == s) {
        return false;
    }
    size_t mlen = (size_t)(sp1 - s);
    if (mlen >= sizeof(c->method)) {
        return false;
    }
    const char* p = sp1 + 1;
    const char* sp2 = strchr(p, ' ');
    if (!sp2 || sp2 == p) {
        return false;
    }
    size_t plen = (size_t)(sp2 - p);
    if (plen >= sizeof(c->path)) {
        return false;
    }
    const char* ver = sp2 + 1;
    if (strcmp(ver, "HTTP/1.1") == 0) {
        c->http10 = false;
    } else if (strcmp(ver, "HTTP/1.0") == 0) {
        c->http10 = true;
    } else {
        return false;
    }
    memcpy(c->method, s, mlen);
    c->method[mlen] = '\0';
    memcpy(c->path, p, plen);
    c->path[plen] = '\0';
    c->keep_alive = !c->http10;
    return true;
}

static int ap_try_parse_headers(ApConn* c)
{
    for (;;) {
        if (c->pos >= c->len) {
            int r = ap_conn_fill_nb(c);
            if (r == 0) {
                return 0;
            }
            if (r < 0) {
                return -1;
            }
        }
        while (c->pos < c->len) {
            char ch = (char)c->buf[c->pos++];
            if (!c->req_line_done) {
                if (!c->req_started && (ch == '\r' || ch == '\n')) {
                    continue;
                }
                if (!c->req_started) {
                    c->req_started = true;
                    c->req_start_ms = ap_now_ms();
                }
                if (ch == '\r') {
                    continue;
                }
                if (ch == '\n') {
                    c->req_line[c->req_line_len] = '\0';
                    if (c->req_line_ovf || c->req_line_len == 0 || !ap_parse_request_line(c)) {
                        return -1;
                    }
                    c->req_line_done = true;
                    continue;
                }
                if (c->req_line_len < sizeof(c->req_line) - 1) {
                    c->req_line[c->req_line_len++] = ch;
                } else {
                    c->req_line_ovf = true;
                }
            } else {
                if (ch == '\r') {
                    continue;
                }
                if (ch == '\n') {
                    if (c->hdr_line_len == 0 && !c->hdr_line_ovf) {
                        c->hdr_done = true;
                        if (!c->chunked && !c->has_length) {
                            c->body_eof = true;
                        }
                        return 1;
                    }
                    if (++c->hdr_count > AP_MAX_HEADERS) {
                        return -1;
                    }
                    c->hdr_line[c->hdr_line_len] = '\0';
                    ap_process_header_line(c, c->hdr_line, c->hdr_line_ovf);
                    c->hdr_line_len = 0;
                    c->hdr_line_ovf = false;
                    continue;
                }
                if (c->hdr_line_len < sizeof(c->hdr_line) - 1) {
                    c->hdr_line[c->hdr_line_len++] = ch;
                } else {
                    c->hdr_line_ovf = true;
                }
            }
        }
    }
}

// =====================================================
// IPP attribute filtering & helpers
// =====================================================
struct ApFilter {
    const ipp_request_t* req;
    int idx;
    bool all;
};

static void ap_filter_init(ApFilter* f, const ipp_request_t* req)
{
    f->req = req;
    f->idx = ipp_find_index(req, IPP_TAG_OPERATION, "requested-attributes");
    f->all = (f->idx < 0);
    for (int i = f->idx; i >= 0 && i < req->nattrs && (i == f->idx || (req->attrs[i].name_len == 0 && req->attrs[i].group == IPP_TAG_OPERATION && !req->attrs[i].group_start)); i++) {
        const ipp_attr_t* a = &req->attrs[i];
        bool job_query = (req->op == IPP_OP_GET_JOB_ATTRIBUTES || req->op == IPP_OP_GET_JOBS);
        if (ipp_attr_is(a, "all") ||
            ipp_attr_is(a, "printer-description") ||
            ipp_attr_is(a, "job-template") ||
            (job_query && ipp_attr_is(a, "job-description"))) {
            f->all = true;
        }
    }
}

static bool ap_want(const ApFilter* f, const char* name)
{
    bool explicit_only = (strcmp(name, "media-col-database") == 0);
    if (f->all && !explicit_only) {
        return true;
    }
    for (int i = f->idx; i >= 0 && i < f->req->nattrs && (i == f->idx || (f->req->attrs[i].name_len == 0 && f->req->attrs[i].group == IPP_TAG_OPERATION && !f->req->attrs[i].group_start)); i++) {
        if (ipp_attr_is(&f->req->attrs[i], name)) {
            return true;
        }
    }
    return false;
}

static void ap_uri_for(const ApConn* c, char* out, size_t n, const char* scheme, const char* path)
{
    if (c->host[0] != '\0') {
        snprintf(out, n, "%s://%s%s", scheme, c->host, path);
    } else {
        IPAddress ip = WiFi.localIP();
        if (strcmp(scheme, "ipp") == 0 && s_bridge.ipp_port != 631) {
            snprintf(out, n, "%s://%u.%u.%u.%u:%u%s", scheme, ip[0], ip[1], ip[2], ip[3], (unsigned)s_bridge.ipp_port, path);
        } else {
            snprintf(out, n, "%s://%u.%u.%u.%u%s", scheme, ip[0], ip[1], ip[2], ip[3], path);
        }
    }
}

// v39: Build HTTP URI pointing specifically to this IPP server port (e.g., Port 631 /icon.png).
static void ap_ipp_http_uri(const ApConn* c, char* out, size_t n, const char* path)
{
    uint16_t port = s_bridge.ipp_port ? s_bridge.ipp_port : 631;
    if (c->host[0] != '\0') {
        if (strchr(c->host, ':') != NULL || port == 80) {
            snprintf(out, n, "http://%s%s", c->host, path);
        } else {
            snprintf(out, n, "http://%s:%u%s", c->host, (unsigned)port, path);
        }
    } else {
        IPAddress ip = WiFi.localIP();
        if (port == 80) {
            snprintf(out, n, "http://%u.%u.%u.%u%s", ip[0], ip[1], ip[2], ip[3], path);
        } else {
            snprintf(out, n, "http://%u.%u.%u.%u:%u%s", ip[0], ip[1], ip[2], ip[3], (unsigned)port, path);
        }
    }
}

static void ap_web_uri(char* out, size_t n, const char* path)
{
    IPAddress ip = WiFi.localIP();
    uint16_t port = s_bridge.web_port ? s_bridge.web_port : 80;
    if (port != 80) {
        snprintf(out, n, "http://%u.%u.%u.%u:%u%s", ip[0], ip[1], ip[2], ip[3], (unsigned)port, path);
    } else {
        snprintf(out, n, "http://%u.%u.%u.%u%s", ip[0], ip[1], ip[2], ip[3], path);
    }
}

static void ap_media_size(ipp_out_t* o, const char* member, int x, int y)
{
    if (member) {
        ipp_out_member(o, member);
    }
    ipp_out_coll_begin(o, NULL);
    ipp_out_member(o, "x-dimension");
    ipp_out_int(o, IPP_TAG_INTEGER, NULL, x);
    ipp_out_member(o, "y-dimension");
    ipp_out_int(o, IPP_TAG_INTEGER, NULL, y);
    ipp_out_coll_end(o);
}

static void ap_media_col(ipp_out_t* o, const char* name, const char* key, int x, int y)
{
    ipp_out_coll_begin(o, name);
    ipp_out_member(o, "media-key");
    ipp_out_str(o, IPP_TAG_KEYWORD, NULL, key);
    ap_media_size(o, "media-size", x, y);
    ipp_out_member(o, "media-size-name");
    ipp_out_str(o, IPP_TAG_KEYWORD, NULL, key);
    ipp_out_member(o, "media-left-margin");
    ipp_out_int(o, IPP_TAG_INTEGER, NULL, HP_XQX_MARGIN_HMM);
    ipp_out_member(o, "media-right-margin");
    ipp_out_int(o, IPP_TAG_INTEGER, NULL, HP_XQX_MARGIN_HMM);
    ipp_out_member(o, "media-top-margin");
    ipp_out_int(o, IPP_TAG_INTEGER, NULL, HP_XQX_MARGIN_HMM);
    ipp_out_member(o, "media-bottom-margin");
    ipp_out_int(o, IPP_TAG_INTEGER, NULL, HP_XQX_MARGIN_HMM);
    ipp_out_member(o, "media-source");
    ipp_out_str(o, IPP_TAG_KEYWORD, NULL, "auto");
    ipp_out_member(o, "media-type");
    ipp_out_str(o, IPP_TAG_KEYWORD, NULL, "stationery");
    ipp_out_coll_end(o);
}

static void ap_media_cols(ipp_out_t* o, const char* name)
{
    for (int i = 0; i < HP_XQX_NUM_PAPERS; i++) {
        ap_media_col(o, i ? NULL : name, hp_xqx_papers[i].pwg, hp_xqx_papers[i].width, hp_xqx_papers[i].height);
    }
}

static int ap_printer_state(bool* out_ready, bool* out_busy, uint8_t* out_alerts)
{
    bool fault = s_bridge.is_system_fault && s_bridge.is_system_fault();
    bool ready = !fault && s_bridge.is_printer_ready && s_bridge.is_printer_ready();
    bool busy = (s_bridge.is_usb_job_active && s_bridge.is_usb_job_active()) ||
                (s_active_job && s_active_job->state == AP_JOB_PROCESSING);
    uint8_t alerts = s_bridge.get_hw_alert_flags ? s_bridge.get_hw_alert_flags() : 0;
    alerts &= (AP_HW_ALERT_PAPER_EMPTY | AP_HW_ALERT_ERROR);
    if (out_ready) {
        *out_ready = ready;
    }
    if (out_busy) {
        *out_busy = busy;
    }
    if (out_alerts) {
        *out_alerts = alerts;
    }
    int state = !ready ? 5 : (busy ? 4 : 3); // 5=stopped, 4=processing, 3=idle
    // v39: record state transition timestamps
    if (s_last_printer_state >= 0 && state != s_last_printer_state) {
        s_state_change_uptime = ap_uptime();
        s_state_change_time = time(NULL);
    }
    s_last_printer_state = state;
    return state;
}

static void ap_add_printer_attrs(ipp_out_t* o, const ApConn* c, const ApFilter* f)
{
    static const char* const kCharsets[]      = {"us-ascii", "utf-8", NULL};
    static const char* const kFormats[]       = {"application/octet-stream", "image/pwg-raster", "image/urf", NULL};
    static const char* const kFeatures[]      = {"airprint-1.4", "ipp-everywhere", NULL};
    static const char* const kVersions[]      = {"1.0", "1.1", "2.0", "2.1", NULL};
    static const char* const kJobCreate[]     = {
        "copies", "finishings", "job-name", "media", "media-col",
        "multiple-document-handling", "orientation-requested", "output-bin",
        "print-color-mode", "print-content-optimize", "print-quality",
        "print-rendering-intent", "printer-resolution", "sides", NULL
    };
    static const char* const kMediaColSup[]   = {
        "media-bottom-margin", "media-left-margin", "media-right-margin", "media-size",
        "media-size-name", "media-source", "media-top-margin", "media-type", NULL
    };
    static const char* const kPwgDocTypes[]   = {"sgray_8", NULL};
    static const char* const kSidesSup[]      = {"one-sided", NULL};
    static const char* const kUrfSup[]        = {"V1.4", "CP1", "W8", "RS600", "MT1", "PQ3-4-5", NULL};
    static const char* const kWhichJobs[]     = {"completed", "not-completed", "all", NULL};
    static const int kOps[] = {
        IPP_OP_PRINT_JOB, IPP_OP_VALIDATE_JOB, IPP_OP_CREATE_JOB, IPP_OP_SEND_DOCUMENT,
        IPP_OP_CANCEL_JOB, IPP_OP_GET_JOB_ATTRIBUTES, IPP_OP_GET_JOBS,
        IPP_OP_GET_PRINTER_ATTRIBUTES, IPP_OP_CANCEL_MY_JOBS, IPP_OP_CLOSE_JOB,
        IPP_OP_IDENTIFY_PRINTER
    };

    bool ready = false, busy = false;
    uint8_t alerts = 0;
    int pstate = ap_printer_state(&ready, &busy, &alerts);
    time_t now = time(NULL);
    ap_sync_ntp_clock(now); // v39: sync boot/state timestamps once NTP is valid
    char uri[160];

#define W(name) ap_want(f, name)
    if (W("charset-configured"))
        ipp_out_str(o, IPP_TAG_CHARSET, "charset-configured", "utf-8");
    if (W("charset-supported"))
        ipp_out_strs(o, IPP_TAG_CHARSET, "charset-supported", kCharsets);
    if (W("color-supported"))
        ipp_out_bool(o, "color-supported", false);
    if (W("compression-supported"))
        ipp_out_str(o, IPP_TAG_KEYWORD, "compression-supported", "none");
    if (W("copies-default"))
        ipp_out_int(o, IPP_TAG_INTEGER, "copies-default", 1);
    if (W("copies-supported"))
        ipp_out_range(o, "copies-supported", 1, 1);
    if (W("document-format-default"))
        ipp_out_str(o, IPP_TAG_MIMETYPE, "document-format-default", "image/pwg-raster");
    if (W("document-format-supported"))
        ipp_out_strs(o, IPP_TAG_MIMETYPE, "document-format-supported", kFormats);
    if (W("finishings-default"))
        ipp_out_int(o, IPP_TAG_ENUM, "finishings-default", 3);
    if (W("finishings-supported"))
        ipp_out_int(o, IPP_TAG_ENUM, "finishings-supported", 3);
    if (W("generated-natural-language-supported"))
        ipp_out_str(o, IPP_TAG_LANGUAGE, "generated-natural-language-supported", "en");
    if (W("identify-actions-default"))
        ipp_out_str(o, IPP_TAG_KEYWORD, "identify-actions-default", "flash");
    if (W("identify-actions-supported"))
        ipp_out_str(o, IPP_TAG_KEYWORD, "identify-actions-supported", "flash");
    if (W("ipp-features-supported"))
        ipp_out_strs(o, IPP_TAG_KEYWORD, "ipp-features-supported", kFeatures);
    if (W("ipp-versions-supported"))
        ipp_out_strs(o, IPP_TAG_KEYWORD, "ipp-versions-supported", kVersions);
    if (W("job-creation-attributes-supported"))
        ipp_out_strs(o, IPP_TAG_KEYWORD, "job-creation-attributes-supported", kJobCreate);
    if (W("job-ids-supported"))
        ipp_out_bool(o, "job-ids-supported", true);
    if (W("media-bottom-margin-supported"))
        ipp_out_int(o, IPP_TAG_INTEGER, "media-bottom-margin-supported", HP_XQX_MARGIN_HMM);
    if (W("media-left-margin-supported"))
        ipp_out_int(o, IPP_TAG_INTEGER, "media-left-margin-supported", HP_XQX_MARGIN_HMM);
    if (W("media-right-margin-supported"))
        ipp_out_int(o, IPP_TAG_INTEGER, "media-right-margin-supported", HP_XQX_MARGIN_HMM);
    if (W("media-top-margin-supported"))
        ipp_out_int(o, IPP_TAG_INTEGER, "media-top-margin-supported", HP_XQX_MARGIN_HMM);
    if (W("media-col-database"))
        ap_media_cols(o, "media-col-database");
    if (W("media-col-default"))
        ap_media_col(o, "media-col-default", hp_xqx_papers[0].pwg, hp_xqx_papers[0].width, hp_xqx_papers[0].height);
    if (W("media-col-ready"))
        ap_media_cols(o, "media-col-ready");
    if (W("media-col-supported"))
        ipp_out_strs(o, IPP_TAG_KEYWORD, "media-col-supported", kMediaColSup);
    if (W("media-default"))
        ipp_out_str(o, IPP_TAG_KEYWORD, "media-default", hp_xqx_papers[0].pwg);
    if (W("media-ready")) {
        for (int i = 0; i < HP_XQX_NUM_PAPERS; i++) {
            ipp_out_str(o, IPP_TAG_KEYWORD, i ? NULL : "media-ready", hp_xqx_papers[i].pwg);
        }
    }
    if (W("media-size-supported")) {
        for (int i = 0; i < HP_XQX_NUM_PAPERS; i++) {
            ipp_out_coll_begin(o, i ? NULL : "media-size-supported");
            ipp_out_member(o, "x-dimension");
            ipp_out_int(o, IPP_TAG_INTEGER, NULL, hp_xqx_papers[i].width);
            ipp_out_member(o, "y-dimension");
            ipp_out_int(o, IPP_TAG_INTEGER, NULL, hp_xqx_papers[i].height);
            ipp_out_coll_end(o);
        }
    }
    if (W("media-source-supported"))
        ipp_out_str(o, IPP_TAG_KEYWORD, "media-source-supported", "auto");
    if (W("media-supported")) {
        for (int i = 0; i < HP_XQX_NUM_PAPERS; i++) {
            ipp_out_str(o, IPP_TAG_KEYWORD, i ? NULL : "media-supported", hp_xqx_papers[i].pwg);
        }
    }
    if (W("media-type-supported"))
        ipp_out_str(o, IPP_TAG_KEYWORD, "media-type-supported", "stationery");
    if (W("multiple-document-handling-supported"))
        ipp_out_str(o, IPP_TAG_KEYWORD, "multiple-document-handling-supported",
                    "separate-documents-uncollated-copies");
    if (W("multiple-document-jobs-supported"))
        ipp_out_bool(o, "multiple-document-jobs-supported", false);
    if (W("multiple-operation-time-out"))
        ipp_out_int(o, IPP_TAG_INTEGER, "multiple-operation-time-out", AP_PENDING_TIMEOUT_S);
    if (W("multiple-operation-time-out-action"))
        ipp_out_str(o, IPP_TAG_KEYWORD, "multiple-operation-time-out-action", "abort-job");
    if (W("natural-language-configured"))
        ipp_out_str(o, IPP_TAG_LANGUAGE, "natural-language-configured", "en");
    if (W("operations-supported")) {
        for (size_t i = 0; i < sizeof(kOps) / sizeof(kOps[0]); i++) {
            ipp_out_int(o, IPP_TAG_ENUM, i == 0 ? "operations-supported" : NULL, kOps[i]);
        }
    }
    if (W("orientation-requested-default"))
        ipp_out_int(o, IPP_TAG_ENUM, "orientation-requested-default", 3);
    if (W("orientation-requested-supported"))
        ipp_out_int(o, IPP_TAG_ENUM, "orientation-requested-supported", 3);
    if (W("output-bin-default"))
        ipp_out_str(o, IPP_TAG_KEYWORD, "output-bin-default", "face-up");
    if (W("output-bin-supported"))
        ipp_out_str(o, IPP_TAG_KEYWORD, "output-bin-supported", "face-up");
    if (W("page-ranges-supported"))
        ipp_out_bool(o, "page-ranges-supported", false);
    if (W("pages-per-minute"))
        ipp_out_int(o, IPP_TAG_INTEGER, "pages-per-minute", 18);
    if (W("pdl-override-supported"))
        ipp_out_str(o, IPP_TAG_KEYWORD, "pdl-override-supported", "attempted");
    if (W("preferred-attributes-supported"))
        ipp_out_bool(o, "preferred-attributes-supported", false);
    if (W("print-color-mode-default"))
        ipp_out_str(o, IPP_TAG_KEYWORD, "print-color-mode-default", "monochrome");
    if (W("print-color-mode-supported"))
        ipp_out_str(o, IPP_TAG_KEYWORD, "print-color-mode-supported", "monochrome");
    if (W("print-content-optimize-default"))
        ipp_out_str(o, IPP_TAG_KEYWORD, "print-content-optimize-default", "auto");
    if (W("print-content-optimize-supported"))
        ipp_out_str(o, IPP_TAG_KEYWORD, "print-content-optimize-supported", "auto");
    if (W("print-quality-default"))
        ipp_out_int(o, IPP_TAG_ENUM, "print-quality-default", 4);
    if (W("print-quality-supported")) {
        ipp_out_int(o, IPP_TAG_ENUM, "print-quality-supported", 3);
        ipp_out_int(o, IPP_TAG_ENUM, NULL, 4);
        ipp_out_int(o, IPP_TAG_ENUM, NULL, 5);
    }
    if (W("print-rendering-intent-default"))
        ipp_out_str(o, IPP_TAG_KEYWORD, "print-rendering-intent-default", "auto");
    if (W("print-rendering-intent-supported"))
        ipp_out_str(o, IPP_TAG_KEYWORD, "print-rendering-intent-supported", "auto");
    if (W("printer-config-change-date-time"))
        ipp_out_date(o, "printer-config-change-date-time", s_start_time);
    if (W("printer-config-change-time"))
        ipp_out_int(o, IPP_TAG_INTEGER, "printer-config-change-time", 1);
    if (W("printer-current-time"))
        ipp_out_date(o, "printer-current-time", now);
    if (W("printer-device-id"))
        ipp_out_str(o, IPP_TAG_TEXT, "printer-device-id", s_bridge.device_id ? s_bridge.device_id : "");
    if (W("printer-geo-location"))
        ipp_out_raw(o, IPP_TAG_UNKNOWN, "printer-geo-location", NULL, 0);
    if (W("printer-icons")) {
        // v39: point to Port 631 where /icon.png is served
        ap_ipp_http_uri(c, uri, sizeof(uri), "/icon.png");
        ipp_out_str(o, IPP_TAG_URI, "printer-icons", uri);
    }
    if (W("printer-info"))
        ipp_out_str(o, IPP_TAG_TEXT, "printer-info", s_bridge.printer_name ? s_bridge.printer_name : "HP LaserJet P1006");
    if (W("printer-is-accepting-jobs"))
        ipp_out_bool(o, "printer-is-accepting-jobs", ready);
    if (W("printer-kind"))
        ipp_out_str(o, IPP_TAG_KEYWORD, "printer-kind", "document");
    if (W("printer-location"))
        ipp_out_str(o, IPP_TAG_TEXT, "printer-location", "");
    if (W("printer-make-and-model"))
        ipp_out_str(o, IPP_TAG_TEXT, "printer-make-and-model", s_bridge.make_model ? s_bridge.make_model : "HP LaserJet P1006");
    if (W("printer-more-info")) {
        ap_web_uri(uri, sizeof(uri), "/status");
        ipp_out_str(o, IPP_TAG_URI, "printer-more-info", uri);
    }
    if (W("printer-name"))
        ipp_out_str(o, IPP_TAG_NAME, "printer-name", s_bridge.printer_name ? s_bridge.printer_name : "HP LaserJet P1006");
    if (W("printer-organization"))
        ipp_out_str(o, IPP_TAG_TEXT, "printer-organization", "");
    if (W("printer-organizational-unit"))
        ipp_out_str(o, IPP_TAG_TEXT, "printer-organizational-unit", "");
    if (W("printer-resolution-default"))
        ipp_out_res(o, "printer-resolution-default", HP_XQX_DPI, HP_XQX_DPI);
    if (W("printer-resolution-supported"))
        ipp_out_res(o, "printer-resolution-supported", HP_XQX_DPI, HP_XQX_DPI);
    if (W("printer-state"))
        ipp_out_int(o, IPP_TAG_ENUM, "printer-state", pstate);
    if (W("printer-state-change-date-time"))
        ipp_out_date(o, "printer-state-change-date-time", s_state_change_time);
    if (W("printer-state-change-time"))
        ipp_out_int(o, IPP_TAG_INTEGER, "printer-state-change-time", s_state_change_uptime);
    if (W("printer-state-message")) {
        const char* msg = !ready ? "Printer not ready"
                          : (alerts & AP_HW_ALERT_PAPER_EMPTY) ? "Out of paper"
                          : (alerts & AP_HW_ALERT_ERROR) ? "Printer error"
                          : busy ? "Printing"
                          : "Ready";
        ipp_out_str(o, IPP_TAG_TEXT, "printer-state-message", msg);
    }
    if (W("printer-state-reasons")) {
        if (!ready) {
            ipp_out_str(o, IPP_TAG_KEYWORD, "printer-state-reasons", "offline-report");
        } else if (alerts != 0) {
            bool first = true;
            if (alerts & AP_HW_ALERT_PAPER_EMPTY) {
                ipp_out_str(o, IPP_TAG_KEYWORD, first ? "printer-state-reasons" : NULL, "media-empty-error");
                first = false;
            }
            if (alerts & AP_HW_ALERT_ERROR) {
                ipp_out_str(o, IPP_TAG_KEYWORD, first ? "printer-state-reasons" : NULL, "other-error");
            }
        } else {
            ipp_out_str(o, IPP_TAG_KEYWORD, "printer-state-reasons", "none");
        }
    }
    if (W("printer-supply"))
        ipp_out_raw(o, IPP_TAG_NOVALUE, "printer-supply", NULL, 0);
    if (W("printer-supply-description"))
        ipp_out_raw(o, IPP_TAG_NOVALUE, "printer-supply-description", NULL, 0);
    if (W("printer-supply-info-uri")) {
        ap_web_uri(uri, sizeof(uri), "/status");
        ipp_out_str(o, IPP_TAG_URI, "printer-supply-info-uri", uri);
    }
    if (W("printer-up-time"))
        ipp_out_int(o, IPP_TAG_INTEGER, "printer-up-time", ap_uptime());
    if (W("printer-uri-supported")) {
        ap_uri_for(c, uri, sizeof(uri), "ipp", "/ipp/print");
        ipp_out_str(o, IPP_TAG_URI, "printer-uri-supported", uri);
    }
    if (W("printer-uuid")) {
        snprintf(uri, sizeof(uri), "urn:uuid:%s", s_bridge.uuid ? s_bridge.uuid : "00000000-0000-0000-0000-000000000000");
        ipp_out_str(o, IPP_TAG_URI, "printer-uuid", uri);
    }
    if (W("pwg-raster-document-resolution-supported"))
        ipp_out_res(o, "pwg-raster-document-resolution-supported", HP_XQX_DPI, HP_XQX_DPI);
    if (W("pwg-raster-document-sheet-back"))
        ipp_out_str(o, IPP_TAG_KEYWORD, "pwg-raster-document-sheet-back", "normal");
    if (W("pwg-raster-document-type-supported"))
        ipp_out_strs(o, IPP_TAG_KEYWORD, "pwg-raster-document-type-supported", kPwgDocTypes);
    if (W("queued-job-count"))
        ipp_out_int(o, IPP_TAG_INTEGER, "queued-job-count", busy ? 1 : (s_active_job ? 1 : 0));
    if (W("sides-default"))
        ipp_out_str(o, IPP_TAG_KEYWORD, "sides-default", "one-sided");
    if (W("sides-supported"))
        ipp_out_strs(o, IPP_TAG_KEYWORD, "sides-supported", kSidesSup);
    if (W("uri-authentication-supported"))
        ipp_out_str(o, IPP_TAG_KEYWORD, "uri-authentication-supported", "none");
    if (W("uri-security-supported"))
        ipp_out_str(o, IPP_TAG_KEYWORD, "uri-security-supported", "none");
    if (W("urf-supported"))
        ipp_out_strs(o, IPP_TAG_KEYWORD, "urf-supported", kUrfSup);
    if (W("which-jobs-supported"))
        ipp_out_strs(o, IPP_TAG_KEYWORD, "which-jobs-supported", kWhichJobs);
#undef W
}

// =====================================================
// Job table helpers
// =====================================================
static const char* ap_job_reason(const ApJob* j)
{
    if (j->reason) {
        return j->reason;
    }
    switch (j->state) {
        case AP_JOB_PENDING:    return "job-incoming";
        case AP_JOB_PROCESSING: return "job-printing";
        case AP_JOB_CANCELED:   return "job-canceled-by-user";
        case AP_JOB_ABORTED:    return "aborted-by-system";
        case AP_JOB_COMPLETED:  return "job-completed-successfully";
        default:                return "none";
    }
}

static bool ap_job_done(const ApJob* j)
{
    return j->state >= AP_JOB_CANCELED;
}

static ApJob* ap_job_find(int id)
{
    if (id <= 0) {
        return NULL;
    }
    for (int i = 0; i < AP_MAX_JOBS; i++) {
        if (s_jobs[i].id == id) {
            return &s_jobs[i];
        }
    }
    return NULL;
}

static ApJob* ap_job_before(int id)
{
    ApJob* best = NULL;
    for (int i = 0; i < AP_MAX_JOBS; i++) {
        ApJob* j = &s_jobs[i];
        if (j->id > 0 && j->id < id && (!best || j->id > best->id)) {
            best = j;
        }
    }
    return best;
}

static void ap_job_finish(ApJob* j, int state)
{
    j->state = state;
    j->opening = false;
    j->closing = false;
    j->completed = time(NULL);
    j->completed_at = ap_uptime();
    if (state == AP_JOB_CANCELED) {
        j->reason = "job-canceled-by-user";
    } else if (state == AP_JOB_COMPLETED) {
        j->reason = "job-completed-successfully";
        s_jobs_completed++;
    }
    if (s_active_job == j) {
        s_active_job = NULL;
    }
    s_active_page = 0;
    s_active_line_pct = 0;
}

static void ap_expire_pending(void)
{
    if (s_active_job &&
        s_active_job->state == AP_JOB_PENDING &&
        !s_active_job->opening &&
        (ap_uptime() - s_active_job->created_at) > AP_PENDING_TIMEOUT_S) {
        ap_logf("[IPP] 工作 #%d 等待文件逾時，已中止。\n", s_active_job->id);
        s_active_job->reason = "aborted-by-system";
        ap_job_finish(s_active_job, AP_JOB_ABORTED);
    }
}

static ApJob* ap_job_create(const ipp_request_t* req, IPAddress peer_ip)
{
    ApJob* j = NULL;
    for (int i = 0; i < AP_MAX_JOBS; i++) {
        if (&s_jobs[i] != s_active_job && (!j || s_jobs[i].id < j->id)) {
            j = &s_jobs[i];
        }
    }
    memset(j, 0, sizeof(*j));
    j->id = s_next_job_id++;
    j->state = AP_JOB_PENDING;
    j->created = time(NULL);
    j->created_at = ap_uptime();
    j->peer_ip = peer_ip;
    snprintf(j->host, sizeof(j->host), "%u.%u.%u.%u", peer_ip[0], peer_ip[1], peer_ip[2], peer_ip[3]);
    ipp_attr_str(ipp_find(req, IPP_TAG_OPERATION, "job-name"), j->name, sizeof(j->name));
    ipp_attr_str(ipp_find(req, IPP_TAG_OPERATION, "requesting-user-name"), j->user, sizeof(j->user));
    s_active_job = j;
    return j;
}

static void ap_add_job_attrs(ipp_out_t* o, const ApConn* c, const ApJob* j, const ApFilter* f)
{
    char uri[160], path[48];
#define W(name) (!f || ap_want(f, name))
    if (W("job-id"))
        ipp_out_int(o, IPP_TAG_INTEGER, "job-id", j->id);
    if (W("job-uri")) {
        snprintf(path, sizeof(path), "/ipp/print/%d", j->id);
        ap_uri_for(c, uri, sizeof(uri), "ipp", path);
        ipp_out_str(o, IPP_TAG_URI, "job-uri", uri);
    }
    if (W("job-printer-uri")) {
        ap_uri_for(c, uri, sizeof(uri), "ipp", "/ipp/print");
        ipp_out_str(o, IPP_TAG_URI, "job-printer-uri", uri);
    }
    if (W("job-state"))
        ipp_out_int(o, IPP_TAG_ENUM, "job-state", j->state);
    if (W("job-state-reasons"))
        ipp_out_str(o, IPP_TAG_KEYWORD, "job-state-reasons", ap_job_reason(j));
    if (f) {
        if (W("job-name"))
            ipp_out_str(o, IPP_TAG_NAME, "job-name", j->name[0] ? j->name : "Untitled");
        if (W("job-originating-user-name"))
            ipp_out_str(o, IPP_TAG_NAME, "job-originating-user-name", j->user[0] ? j->user : "anonymous");
        if (W("job-originating-host-name") && j->host[0])
            ipp_out_str(o, IPP_TAG_NAME, "job-originating-host-name", j->host);
        if (W("job-impressions-completed"))
            ipp_out_int(o, IPP_TAG_INTEGER, "job-impressions-completed", j->impressions);
        if (W("job-media-sheets-completed"))
            ipp_out_int(o, IPP_TAG_INTEGER, "job-media-sheets-completed", j->sheets);
        if (W("job-k-octets-processed"))
            ipp_out_int(o, IPP_TAG_INTEGER, "job-k-octets-processed", (int32_t)(j->bytes / 1024ULL));
        if (W("document-format") && j->format[0])
            ipp_out_str(o, IPP_TAG_MIMETYPE, "document-format", j->format);
        if (W("job-printer-up-time"))
            ipp_out_int(o, IPP_TAG_INTEGER, "job-printer-up-time", ap_uptime());
        if (W("time-at-creation"))
            ipp_out_int(o, IPP_TAG_INTEGER, "time-at-creation", j->created_at);
        if (W("time-at-processing")) {
            if (j->processing_at) ipp_out_int(o, IPP_TAG_INTEGER, "time-at-processing", j->processing_at);
            else ipp_out_raw(o, IPP_TAG_NOVALUE, "time-at-processing", NULL, 0);
        }
        if (W("time-at-completed")) {
            if (j->completed_at) ipp_out_int(o, IPP_TAG_INTEGER, "time-at-completed", j->completed_at);
            else ipp_out_raw(o, IPP_TAG_NOVALUE, "time-at-completed", NULL, 0);
        }
        if (W("date-time-at-creation"))
            ipp_out_date(o, "date-time-at-creation", j->created);
        if (W("date-time-at-processing")) {
            if (j->processing_at) ipp_out_date(o, "date-time-at-processing", j->processing);
            else ipp_out_raw(o, IPP_TAG_NOVALUE, "date-time-at-processing", NULL, 0);
        }
        if (W("date-time-at-completed")) {
            if (j->completed_at) ipp_out_date(o, "date-time-at-completed", j->completed);
            else ipp_out_raw(o, IPP_TAG_NOVALUE, "date-time-at-completed", NULL, 0);
        }
    }
#undef W
}

// =====================================================
// Request validation
// =====================================================
static void ap_doc_format(const ipp_request_t* req, char fmt[64])
{
    ipp_attr_str(ipp_find(req, IPP_TAG_OPERATION, "document-format"), fmt, 64);
    static const char* const kTypes[] = {"application/octet-stream", "image/urf", "image/pwg-raster"};
    for (size_t i = 0; i < 3; i++) {
        if (strcasecmp(fmt, kTypes[i]) == 0) {
            strcpy(fmt, kTypes[i]);
            break;
        }
    }
}

static bool ap_format_supported(const char* fmt)
{
    return (fmt[0] == '\0') ||
           (strcmp(fmt, "application/octet-stream") == 0) ||
           (strcmp(fmt, "image/urf") == 0) ||
           (strcmp(fmt, "image/pwg-raster") == 0);
}

static bool ap_attr_bool(const ipp_attr_t* a, bool def)
{
    return (a && a->tag == IPP_TAG_BOOLEAN && a->value_len == 1) ? (a->value[0] != 0) : def;
}

static bool ap_paper_named(const ipp_attr_t* v)
{
    for (int i = 0; i < HP_XQX_NUM_PAPERS; i++) {
        if (ipp_attr_is(v, hp_xqx_papers[i].pwg)) {
            return true;
        }
    }
    return false;
}

static bool ap_paper_sized(int w, int h)
{
    for (int i = 0; i < HP_XQX_NUM_PAPERS; i++) {
        if (hp_xqx_papers[i].width == w && hp_xqx_papers[i].height == h) {
            return true;
        }
    }
    return false;
}

static int ap_requested_dpi(const ipp_attr_t* v)
{
    if (!v || v->tag != IPP_TAG_RESOLUTION || v->value_len != 9 || v->value[8] != 3) {
        return 0;
    }
    int x = (int)((uint32_t)v->value[0] << 24 | v->value[1] << 16 | v->value[2] << 8 | v->value[3]);
    int y = (int)((uint32_t)v->value[4] << 24 | v->value[5] << 16 | v->value[6] << 8 | v->value[7]);
    return (x == y && x == HP_XQX_DPI) ? x : 0;
}

static bool ap_template_value_supported(const char* name, const ipp_attr_t* v)
{
    if (strcmp(name, "copies") == 0) return ipp_attr_int(v, -1) == 1;
    if (strcmp(name, "sides") == 0) return ipp_attr_is(v, "one-sided");
    if (strcmp(name, "finishings") == 0) return ipp_attr_int(v, -1) == 3;
    if (strcmp(name, "orientation-requested") == 0) return ipp_attr_int(v, -1) == 3;
    if (strcmp(name, "print-quality") == 0) {
        int q = ipp_attr_int(v, -1);
        return q == 3 || q == 4 || q == 5;
    }
    if (strcmp(name, "print-color-mode") == 0)
        return ipp_attr_is(v, "monochrome") || ipp_attr_is(v, "auto") || ipp_attr_is(v, "auto-monochrome");
    if (strcmp(name, "output-bin") == 0) return ipp_attr_is(v, "face-up");
    if (strcmp(name, "media") == 0) return ap_paper_named(v);
    if (strcmp(name, "media-type") == 0) return ipp_attr_is(v, "stationery") || ipp_attr_is(v, "auto");
    if (strcmp(name, "media-source") == 0) return ipp_attr_is(v, "auto") || ipp_attr_is(v, "main");
    if (strcmp(name, "printer-resolution") == 0) return ap_requested_dpi(v) != 0;
    if (strcmp(name, "multiple-document-handling") == 0)
        return ipp_attr_is(v, "separate-documents-uncollated-copies");
    if (strcmp(name, "print-content-optimize") == 0) return ipp_attr_is(v, "auto");
    if (strcmp(name, "print-rendering-intent") == 0) return ipp_attr_is(v, "auto");
    if (strcmp(name, "pwg-raster-document-type") == 0) return ipp_attr_is(v, "sgray_8");
    if (strcmp(name, "pwg-raster-document-sheet-back") == 0) return ipp_attr_is(v, "normal");
    if (strcmp(name, "job-name") == 0) return true;
    return false;
}

static bool ap_media_col_supported(const ipp_request_t* req, int begin, int* end)
{
    char member[64] = "";
    int depth = 0, w = -1, h = -1, last = begin;
    bool ok = false, closed = false;
    for (int i = begin; i < req->nattrs && !closed; i++) {
        const ipp_attr_t* a = &req->attrs[i];
        if (a->group != IPP_TAG_JOB || (i > begin && (a->name_len != 0 || a->group_start))) {
            break;
        }
        last = i;
        if (a->tag == IPP_TAG_BEGIN_COLLECTION) {
            if (++depth == 2 && strcmp(member, "media-size") != 0) {
                break;
            }
            continue;
        }
        if (a->tag == IPP_TAG_END_COLLECTION) {
            if (depth == 2 && (w < 0 || h < 0 || !ap_paper_sized(w, h))) {
                break;
            }
            member[0] = '\0';
            if (--depth == 0) {
                ok = true;
                closed = true;
            }
            continue;
        }
        if (a->tag == IPP_TAG_MEMBERNAME) {
            ipp_attr_str(a, member, sizeof(member));
            continue;
        }
        if (depth == 1) {
            if (strcmp(member, "media-key") == 0 || strcmp(member, "media-size-name") == 0) {
                if (!ap_paper_named(a)) break;
            } else if (strcmp(member, "media-source") == 0) {
                if (!ipp_attr_is(a, "auto") && !ipp_attr_is(a, "main")) break;
            } else if (strcmp(member, "media-type") == 0) {
                if (!ipp_attr_is(a, "stationery") && !ipp_attr_is(a, "auto")) break;
            } else if (strcmp(member, "media-size") == 0) {
                break;
            } else if (strcmp(member, "media-bottom-margin") == 0 ||
                       strcmp(member, "media-left-margin") == 0 ||
                       strcmp(member, "media-right-margin") == 0 ||
                       strcmp(member, "media-top-margin") == 0) {
                // Accept requested margins (driver clips/pads onto page safely)
                if (ipp_attr_int(a, -1) < 0) break;
            } else {
                break;
            }
        } else if (depth == 2) {
            if (strcmp(member, "x-dimension") == 0) w = ipp_attr_int(a, -1);
            else if (strcmp(member, "y-dimension") == 0) h = ipp_attr_int(a, -1);
            else break;
        } else {
            break;
        }
    }
    *end = last;
    return ok && closed;
}

static void ap_echo_unsupported(ipp_out_t* unsup, const ipp_request_t* req, int begin, int end, const char* name)
{
    if (req->attrs[begin].tag == IPP_TAG_BEGIN_COLLECTION) {
        ipp_out_raw(unsup, IPP_TAG_UNSUPPORTED_VALUE, name, NULL, 0);
        return;
    }
    for (int i = begin; i <= end; i++) {
        ipp_out_raw(unsup, req->attrs[i].tag, (i == begin) ? name : NULL, req->attrs[i].value, req->attrs[i].value_len);
    }
}

static int ap_check_job_request(const ipp_request_t* req, ipp_out_t* unsup, const char** message)
{
    char fmt[64];
    ap_doc_format(req, fmt);
    if (!ap_format_supported(fmt)) {
        ipp_out_str(unsup, IPP_TAG_MIMETYPE, "document-format", fmt);
        return IPP_DOCUMENT_FORMAT_NOT_SUPPORTED;
    }
    char comp[16];
    ipp_attr_str(ipp_find(req, IPP_TAG_OPERATION, "compression"), comp, sizeof(comp));
    if (comp[0] != '\0' && strcmp(comp, "none") != 0) {
        ipp_out_str(unsup, IPP_TAG_KEYWORD, "compression", comp);
        return IPP_COMPRESSION_NOT_SUPPORTED;
    }

    bool fidelity = ap_attr_bool(ipp_find(req, IPP_TAG_OPERATION, "ipp-attribute-fidelity"), false);
    bool any_unsup = false;

    for (int i = 0; i < req->nattrs; i++) {
        const ipp_attr_t* a = &req->attrs[i];
        if (a->group != IPP_TAG_JOB || a->name_len == 0) {
            continue;
        }
        char name[128];
        if (a->name_len >= sizeof(name)) {
            any_unsup = true;
            continue;
        }
        memcpy(name, a->name, a->name_len);
        name[a->name_len] = '\0';

        int end = i;
        bool ok = true;
        if (a->tag == IPP_TAG_BEGIN_COLLECTION) {
            ok = (strcmp(name, "media-col") == 0) && ap_media_col_supported(req, i, &end);
        } else {
            for (int j = i; j < req->nattrs; j++) {
                // v39: also break on group_start for consistency with ap_filter_init
                if (j > i && (req->attrs[j].name_len != 0 || req->attrs[j].group != IPP_TAG_JOB || req->attrs[j].group_start)) {
                    break;
                }
                if (!ap_template_value_supported(name, &req->attrs[j])) {
                    ok = false;
                }
                end = j;
            }
        }
        if (!ok) {
            ap_echo_unsupported(unsup, req, i, end, name);
            any_unsup = true;
        }
        i = end;
    }

    if (any_unsup) {
        if (fidelity) {
            if (message) {
                *message = "Unsupported job attribute with fidelity=true";
            }
            return IPP_ATTRIBUTES_NOT_SUPPORTED;
        }
        return IPP_OK_IGNORED;
    }
    return IPP_OK;
}

static bool ap_attr_id_listed(const ipp_request_t* req, int idx, int id)
{
    for (int i = idx; i < req->nattrs && (i == idx || (req->attrs[i].name_len == 0 && req->attrs[i].group == IPP_TAG_OPERATION && !req->attrs[i].group_start)); i++) {
        if (ipp_attr_int(&req->attrs[i], -1) == id) {
            return true;
        }
    }
    return false;
}

// v39: Strict integer parsing for trailing job-id segment in job-uri
static int ap_parse_job_uri_id(const char* juri)
{
    if (!juri || !juri[0]) {
        return 0;
    }
    size_t len = strlen(juri);
    while (len > 0 && juri[len - 1] == '/') {
        len--;
    }
    if (len == 0) {
        return 0;
    }
    size_t pos = len;
    while (pos > 0 && juri[pos - 1] != '/') {
        pos--;
    }
    const char* seg = juri + pos;
    size_t seg_len = len - pos;
    if (seg_len == 0 || seg_len > 10 || !isdigit((unsigned char)seg[0])) {
        return 0;
    }
    char num[12];
    memcpy(num, seg, seg_len);
    num[seg_len] = '\0';
    char* end = NULL;
    errno = 0;
    long v = strtol(num, &end, 10);
    if (errno != 0 || !end || *end != '\0' || v <= 0 || v > INT_MAX) {
        return 0;
    }
    return (int)v;
}

// =====================================================
// Raster -> HP XQX JBIG1 -> USB Spooler pipeline
// =====================================================
struct ApPipe {
    ApConn* conn;
    ApJob* job;
    xqx_job_t* xqx;
    bool write_failed;
    bool input_failed;
    int err;
    int cur_page;
    int cur_height;
    int dpi;
};

static bool ap_pipe_canceled(const ApPipe* p)
{
    if (!s_running || p->job->cancel) {
        p->job->cancel = true;
        return true;
    }
    if (s_bridge.is_cancel_requested && s_bridge.is_cancel_requested()) {
        p->job->cancel = true;
        return true;
    }
    return false;
}

static int ap_doc_read(void* ctx, uint8_t* buf, size_t n)
{
    ApPipe* p = (ApPipe*)ctx;
    if (ap_pipe_canceled(p)) {
        return -1;
    }
    int k = ap_body_read(p->conn, buf, n, AP_DOC_BODY_TIMEOUT_MS, true, true);
    if (k < 0) {
        if (ap_pipe_canceled(p)) {
            return -1;
        }
        p->input_failed = true;
        return -1;
    }
    if (k > 0) {
        p->job->bytes += (uint64_t)k;
    }
    return k;
}

static int ap_xqx_write(void* ctx, const uint8_t* data, size_t len)
{
    ApPipe* p = (ApPipe*)ctx;
    if (ap_pipe_canceled(p)) {
        return -1;
    }
    if (!s_bridge.usb_job_write || !s_bridge.usb_job_write(data, len)) {
        p->write_failed = true;
        return -1;
    }
    ap_pump(true);
    return 0;
}

static int ap_xqx_sync(void* ctx)
{
    ApPipe* p = (ApPipe*)ctx;
    if (ap_pipe_canceled(p)) {
        return -1;
    }
    if (s_bridge.usb_job_flush && !s_bridge.usb_job_flush()) {
        p->write_failed = true;
        return -1;
    }
    return 0;
}

enum {
    AP_PIPE_ERR_CANCELED = -101,
    AP_PIPE_ERR_BAD_DPI  = -102,
    AP_PIPE_ERR_NOMEM    = -103,
    AP_PIPE_ERR_DEVICE   = -104,
};

static int ap_pipe_page_begin(void* user, const raster_page_t* pg)
{
    ApPipe* p = (ApPipe*)user;
    if (ap_pipe_canceled(p)) {
        return AP_PIPE_ERR_CANCELED;
    }
    if (pg->dpi != HP_XQX_DPI) {
        ap_logf("[IPP] 工作 #%d 不支援解析度 %d dpi（僅支援 600 dpi）。\n", p->job->id, pg->dpi);
        p->err = IPP_DOCUMENT_FORMAT_ERROR;
        return AP_PIPE_ERR_BAD_DPI;
    }
    if (!p->xqx) {
        int paper = hp_xqx_paper_for(pg->width, pg->height, pg->dpi);
        xqx_io_t io = {ap_xqx_write, ap_xqx_sync, p};
        p->dpi = pg->dpi;
        ap_logf("[IPP] 工作 #%d 開始轉碼：%s %d dpi (%dx%d, %s)\n",
                p->job->id, hp_xqx_papers[paper].name, pg->dpi, pg->width, pg->height,
                pg->bytes_pp == 3 ? "sRGB" : "gray");
        p->xqx = hp_xqx_job_begin(&io, pg->dpi, paper);
        if (!p->xqx) {
            p->err = IPP_INTERNAL_ERROR;
            return AP_PIPE_ERR_NOMEM;
        }
    }
    p->cur_page = pg->page;
    p->cur_height = pg->height;
    p->job->line = 0;
    p->job->height = pg->height;
    s_active_page = pg->page;
    s_active_line_pct = 0;
    if (hp_xqx_page_begin(p->xqx, pg->width, pg->height, pg->bytes_pp) != 0) {
        p->err = IPP_DEVICE_ERROR;
        return AP_PIPE_ERR_DEVICE;
    }
    return 0;
}

static int ap_pipe_line(void* user, int y, const uint8_t* px)
{
    ApPipe* p = (ApPipe*)user;
    if (ap_pipe_canceled(p)) {
        return AP_PIPE_ERR_CANCELED;
    }
    if ((y & 31) == 31) {
        int pct = (p->cur_height > 0) ? (int)(((int64_t)(y + 1) * 100LL) / p->cur_height) : 0;
        if (pct > 100) pct = 100;
        s_active_line_pct = pct;
        if (s_bridge.usb_job_progress) {
            s_bridge.usb_job_progress(p->job->bytes, p->cur_page, y + 1, p->cur_height);
        }
        ap_pump(true);
        if (ap_pipe_canceled(p)) {
            return AP_PIPE_ERR_CANCELED;
        }
    }
    if (hp_xqx_page_line(p->xqx, y, px) != 0) {
        if (!p->write_failed && !ap_pipe_canceled(p)) {
            p->err = IPP_DEVICE_ERROR;
        }
        return AP_PIPE_ERR_DEVICE;
    }
    p->job->line = y + 1;
    return 0;
}

static int ap_pipe_page_end(void* user, const raster_page_t* pg)
{
    ApPipe* p = (ApPipe*)user;
    if (hp_xqx_page_end(p->xqx) != 0) {
        if (!p->write_failed && !ap_pipe_canceled(p)) {
            p->err = IPP_DEVICE_ERROR;
        }
        return AP_PIPE_ERR_DEVICE;
    }
    p->job->impressions++;
    p->job->sheets++;
    s_active_line_pct = 100;
    xqx_stats_t st;
    hp_xqx_get_stats(p->xqx, &st);
    ap_logf("[IPP] 工作 #%d 第 %d 頁轉碼完成（已收 %llu bytes | XQX 1200x600 BPP=%d %dx%d (raster %d), chunks=%lu, out=%llu B）。\n",
            p->job->id, pg->page, (unsigned long long)p->job->bytes,
            st.video_bpp, st.video_x, st.video_y, st.raster_x,
            (unsigned long)st.jbig_chunks, (unsigned long long)st.xqx_bytes);
    return 0;
}

// v39: abort_on_busy=false for Send-Document preserves AP_JOB_PENDING so AirPrint retries work.
static int ap_run_document(int slot, ApJob* j, bool abort_on_busy, const char** message)
{
    ApConn* c = &s_conns[slot];
    uint32_t start_ms = ap_now_ms();

    if (!s_bridge.usb_job_begin || !s_bridge.usb_job_begin(c->peer_ip)) {
        if (abort_on_busy) {
            j->reason = "printer-stopped";
            ap_job_finish(j, AP_JOB_ABORTED);
        } else {
            j->opening = false;
        }
        *message = "Printer is busy or unavailable";
        return IPP_BUSY;
    }

    j->opening = false;
    j->state = AP_JOB_PROCESSING;
    j->processing = time(NULL);
    j->processing_at = ap_uptime();
    s_active_slot = slot;
    s_active_page = 0;
    s_active_line_pct = 0;
    s_last_ctrl_poll_ms = ap_now_ms();

    ap_logf("[IPP] 開始列印工作 #%d（%s，來源 %s）\n",
            j->id, j->format[0] ? j->format : "auto", j->host);

    ApPipe p;
    memset(&p, 0, sizeof(p));
    p.conn = c;
    p.job = j;

    raster_cb_t cb = {ap_pipe_page_begin, ap_pipe_line, ap_pipe_page_end};
    int r = raster_decode(ap_doc_read, &p, &cb, &p);

    bool canceled = ap_pipe_canceled(&p);
    bool ok = (r > 0) && !canceled && !p.err && !p.write_failed && !p.input_failed;

    if (p.xqx) {
        int end_rc = hp_xqx_job_end(p.xqx, !ok);
        p.xqx = NULL;
        if (end_rc != 0) {
            ok = false;
        }
    }

    canceled = !s_running || j->cancel || (s_bridge.is_cancel_requested && s_bridge.is_cancel_requested());
    j->closing = true;
    uint32_t duration_ms = ap_now_ms() - start_ms;

    if (s_bridge.usb_job_end) {
        s_bridge.usb_job_end(ok && !canceled, canceled, j->peer_ip, duration_ms, j->impressions);
    }

    s_active_slot = -1;

    int status = IPP_OK;
    if (canceled) {
        ap_job_finish(j, AP_JOB_CANCELED);
        ap_logf("[IPP] 工作 #%d 已取消（%d 頁，%llu bytes）。\n",
                j->id, j->impressions, (unsigned long long)j->bytes);
    } else if (ok) {
        ap_job_finish(j, AP_JOB_COMPLETED);
        ap_logf("[IPP] 工作 #%d 完成（%d 頁，%llu bytes，耗時 %.1f s）。\n",
                j->id, j->impressions, (unsigned long long)j->bytes, (double)duration_ms / 1000.0);
    } else {
        if (p.write_failed) {
            j->reason = "printer-stopped";
            status = IPP_DEVICE_ERROR;
        } else if (p.err) {
            j->reason = (p.err == IPP_INTERNAL_ERROR) ? "aborted-by-system" : "document-unprintable-error";
            status = p.err;
        } else if (r == 0) {
            j->reason = "document-format-error";
            status = IPP_DOCUMENT_FORMAT_ERROR;
        } else if (r == RASTER_ERR_NOMEM) {
            j->reason = "aborted-by-system";
            status = IPP_INTERNAL_ERROR;
        } else if (r < 0 && r >= RASTER_ERR_NOMEM) {
            bool bad_data = (r == RASTER_ERR_UNSUPPORTED || r == RASTER_ERR_FORMAT);
            j->reason = bad_data ? "document-unprintable-error" : "aborted-by-system";
            status = (r == RASTER_ERR_IO && p.input_failed) ? IPP_BAD_REQUEST
                     : (r == RASTER_ERR_UNSUPPORTED && j->impressions == 0) ? IPP_DOCUMENT_FORMAT_NOT_SUPPORTED
                     : IPP_DOCUMENT_FORMAT_ERROR;
        } else {
            j->reason = "printer-stopped";
            status = IPP_DEVICE_ERROR;
        }
        ap_job_finish(j, AP_JOB_ABORTED);
        ap_logf("[IPP] 工作 #%d 失敗（r=%d：%s，%llu bytes）。\n",
                j->id, r, (r < 0 && r >= RASTER_ERR_NOMEM) ? raster_strerror(r) : "error", (unsigned long long)j->bytes);
    }
    return status;
}

// =====================================================
// IPP request dispatcher
// =====================================================
static void ap_handle_ipp(int slot, bool allow_print)
{
    ApConn* c = &s_conns[slot];

    if (c->expect_continue && !c->body_eof) {
        if (ap_send_all(c->fd, "HTTP/1.1 100 Continue\r\n\r\n", 25) != 0) {
            c->keep_alive = false;
            return;
        }
        c->expect_continue = false;
    }

    // v39: place ipp_request_t (~6 KB) in PSRAM to preserve Internal DRAM
    ipp_request_t* req = (ipp_request_t*)AP_MALLOC_BULK(sizeof(*req));
    if (!req) {
        c->keep_alive = false;
        ap_send_http(c, "500 Internal Server Error", "text/plain", NULL, "", 0);
        return;
    }
    memset(req, 0, sizeof(*req));

    ipp_out_t out, unsup, body;
    ipp_out_init(&out);
    ipp_out_init(&unsup);
    ipp_out_init(&body);

    ApExactReader exact_rd = {
        c,
        ap_now_ms() + (allow_print ? AP_CTRL_BODY_TIMEOUT_MS : AP_CTRL_POLL_BODY_TIMEOUT_MS)
    };
    int status = ipp_request_read(req, ap_body_read_exact, &exact_rd);
    bool ver_ok = (req->major == 1 || req->major == 2) && req->minor <= 1;
    uint8_t major = ver_ok ? req->major : 1;
    uint8_t minor = ver_ok ? req->minor : 1;

    if (status == IPP_BAD_REQUEST || status == IPP_INTERNAL_ERROR) {
        c->keep_alive = false;
        ipp_request_free(req);
        free(req);
        ap_send_http(c,
                     status == IPP_INTERNAL_ERROR ? "500 Internal Server Error" : "400 Bad Request",
                     "text/plain", NULL, "", 0);
        return;
    }

    if (status == 0) {
        const ipp_attr_t* a0 = (req->nattrs > 0) ? &req->attrs[0] : NULL;
        const ipp_attr_t* a1 = (req->nattrs > 1) ? &req->attrs[1] : NULL;
        if (req->request_id == 0 ||
            !a0 || a0->group != IPP_TAG_OPERATION || a0->tag != IPP_TAG_CHARSET ||
            a0->name_len != 18 || memcmp(a0->name, "attributes-charset", 18) != 0 ||
            !a1 || a1->group != IPP_TAG_OPERATION || a1->tag != IPP_TAG_LANGUAGE ||
            a1->name_len != 27 || memcmp(a1->name, "attributes-natural-language", 27) != 0 ||
            (!ipp_find(req, IPP_TAG_OPERATION, "printer-uri") && !ipp_find(req, IPP_TAG_OPERATION, "job-uri"))) {
            status = IPP_BAD_REQUEST;
        }
    }

    const char* message = NULL;
    bool skip_drain = false;

    if (status == 0) {
        ApFilter f;
        ap_filter_init(&f, req);
        char fmt[64];
        ap_doc_format(req, fmt);

        int job_id = ipp_attr_int(ipp_find(req, IPP_TAG_OPERATION, "job-id"), 0);
        if (!job_id) {
            char juri[160];
            ipp_attr_str(ipp_find(req, IPP_TAG_OPERATION, "job-uri"), juri, sizeof(juri));
            job_id = ap_parse_job_uri_id(juri); // v39: strict job-uri ID parsing
        }

        switch (req->op) {
        case IPP_OP_GET_PRINTER_ATTRIBUTES:
            ipp_out_group(&body, IPP_TAG_PRINTER);
            ap_add_printer_attrs(&body, c, &f);
            break;

        case IPP_OP_VALIDATE_JOB:
            status = ap_check_job_request(req, &unsup, &message);
            break;

        case IPP_OP_PRINT_JOB:
        case IPP_OP_CREATE_JOB: {
            int check_st = ap_check_job_request(req, &unsup, &message);
            if (check_st != IPP_OK && check_st != IPP_OK_IGNORED) {
                status = check_st;
                if (req->op == IPP_OP_PRINT_JOB && !allow_print) {
                    skip_drain = true;
                    c->keep_alive = false;
                }
                break;
            }
            bool ready = false, busy = false;
            ap_printer_state(&ready, &busy, NULL);
            if (!ready) {
                status = IPP_NOT_ACCEPTING_JOBS;
                message = "Printer not ready";
                if (req->op == IPP_OP_PRINT_JOB && !allow_print) {
                    skip_drain = true;
                    c->keep_alive = false;
                }
                break;
            }
            ap_expire_pending();
            if (!allow_print || busy || s_active_job != NULL) {
                status = IPP_BUSY;
                message = "Printer is busy";
                if (req->op == IPP_OP_PRINT_JOB) {
                    // Do not stall the active job draining a second phone's upload.
                    skip_drain = true;
                    c->keep_alive = false;
                }
                break;
            }
            ApJob* j = ap_job_create(req, c->peer_ip);
            j->opening = (req->op == IPP_OP_PRINT_JOB);
            snprintf(j->format, sizeof(j->format), "%s", fmt[0] ? fmt : "application/octet-stream");
            if (req->op == IPP_OP_PRINT_JOB) {
                int run_st = ap_run_document(slot, j, true, &message);
                status = (run_st == IPP_OK && check_st == IPP_OK_IGNORED) ? IPP_OK_IGNORED : run_st;
                if (!c->body_eof) {
                    if (s_running && j->state == AP_JOB_COMPLETED) {
                        ap_drain_body_limited(c, AP_SUCCESS_DRAIN_BYTES, AP_SUCCESS_DRAIN_TIMEOUT_MS);
                    } else {
                        c->keep_alive = false;
                    }
                    skip_drain = true;
                }
            } else {
                status = check_st;
            }
            ipp_out_group(&body, IPP_TAG_JOB);
            ap_add_job_attrs(&body, c, j, NULL);
            break;
        }

        case IPP_OP_SEND_DOCUMENT: {
            ApJob* j = ap_job_find(job_id);
            const ipp_attr_t* last_doc = ipp_find(req, IPP_TAG_OPERATION, "last-document");
            bool ready = false, busy = false;
            ap_printer_state(&ready, &busy, NULL);
            if (!last_doc || last_doc->tag != IPP_TAG_BOOLEAN || last_doc->value_len != 1) {
                status = IPP_BAD_REQUEST;
                message = "Missing or invalid last-document";
            } else if (last_doc->value[0] == 0) {
                status = IPP_MULTIPLE_DOCUMENT_JOBS_NOT_SUPPORTED;
                message = "Multiple document jobs not supported";
            } else if (!j) {
                status = IPP_NOT_FOUND;
            } else if (j->state != AP_JOB_PENDING || j->opening) {
                status = IPP_NOT_POSSIBLE;
                message = "Job does not accept documents";
            } else if (!ap_format_supported(fmt)) {
                status = IPP_DOCUMENT_FORMAT_NOT_SUPPORTED;
            } else if (!ready) {
                // v39: check printer readiness before attempting USB lock
                status = IPP_NOT_ACCEPTING_JOBS;
                message = "Printer not ready";
                skip_drain = true;
                c->keep_alive = false;
            } else if (!allow_print || busy) {
                status = IPP_BUSY;
                message = "Printer is busy";
                skip_drain = true;
                c->keep_alive = false;
            } else {
                if (fmt[0]) {
                    snprintf(j->format, sizeof(j->format), "%s", fmt);
                }
                j->opening = true;
                // v39: abort_on_busy=false keeps PENDING state if USB lock transiently busy
                status = ap_run_document(slot, j, false, &message);
                if (!c->body_eof) {
                    if (s_running && j->state == AP_JOB_COMPLETED) {
                        ap_drain_body_limited(c, AP_SUCCESS_DRAIN_BYTES, AP_SUCCESS_DRAIN_TIMEOUT_MS);
                    } else {
                        c->keep_alive = false;
                    }
                    skip_drain = true;
                }
            }
            if (j) {
                ipp_out_group(&body, IPP_TAG_JOB);
                ap_add_job_attrs(&body, c, j, NULL);
            }
            break;
        }

        case IPP_OP_CLOSE_JOB: {
            ApJob* j = ap_job_find(job_id);
            if (!j) {
                status = IPP_NOT_FOUND;
            } else if (j->state == AP_JOB_PENDING && !j->opening) {
                ap_job_finish(j, AP_JOB_COMPLETED);
            }
            break;
        }

        case IPP_OP_CANCEL_JOB:
        case IPP_OP_CANCEL_MY_JOBS: {
            char cancel_user[32];
            ipp_attr_str(ipp_find(req, IPP_TAG_OPERATION, "requesting-user-name"), cancel_user, sizeof(cancel_user));
            ApJob* j = (req->op == IPP_OP_CANCEL_JOB) ? ap_job_find(job_id) : s_active_job;
            if (req->op == IPP_OP_CANCEL_JOB && !j) {
                status = IPP_NOT_FOUND;
                break;
            }
            if (j && (req->op == IPP_OP_CANCEL_JOB || strcmp(j->user, cancel_user) == 0)) {
                if (ap_job_done(j) || j->closing) {
                    status = (req->op == IPP_OP_CANCEL_JOB) ? IPP_NOT_POSSIBLE : IPP_NOT_FOUND;
                } else {
                    j->cancel = true;
                    if (j->state == AP_JOB_PENDING && !j->opening) {
                        ap_job_finish(j, AP_JOB_CANCELED);
                    } else if (s_bridge.request_cancel) {
                        s_bridge.request_cancel();
                    }
                    ap_logf("[IPP] 收到取消工作請求：#%d\n", j->id);
                }
            } else if (req->op == IPP_OP_CANCEL_MY_JOBS) {
                // v39: RFC 8011 requires client-error-not-found when no matching active job exists
                status = IPP_NOT_FOUND;
            }
            break;
        }

        case IPP_OP_GET_JOB_ATTRIBUTES: {
            ApJob* j = ap_job_find(job_id);
            if (!j) {
                status = IPP_NOT_FOUND;
            } else {
                ipp_out_group(&body, IPP_TAG_JOB);
                ap_add_job_attrs(&body, c, j, &f);
            }
            break;
        }

        case IPP_OP_GET_JOBS: {
            char which[24], user[32];
            ipp_attr_str(ipp_find(req, IPP_TAG_OPERATION, "which-jobs"), which, sizeof(which));
            ipp_attr_str(ipp_find(req, IPP_TAG_OPERATION, "requesting-user-name"), user, sizeof(user));
            int ids = ipp_find_index(req, IPP_TAG_OPERATION, "job-ids");
            const ipp_attr_t* limit_attr = ipp_find(req, IPP_TAG_OPERATION, "limit");
            int limit = ipp_attr_int(limit_attr, 0);
            int first_id = ipp_attr_int(ipp_find(req, IPP_TAG_OPERATION, "first-job-id"), 0);
            bool my_jobs = ap_attr_bool(ipp_find(req, IPP_TAG_OPERATION, "my-jobs"), false);
            if (ids >= 0 && (which[0] || limit_attr)) {
                status = IPP_CONFLICTING_ATTRIBUTES;
                break;
            }
            // v39: RFC 8011 limit is integer(1:MAX)
            if (limit_attr && limit <= 0) {
                status = IPP_BAD_REQUEST;
                break;
            }
            if (my_jobs && !user[0]) {
                status = IPP_BAD_REQUEST;
                break;
            }
            if (which[0] && strcmp(which, "completed") != 0 && strcmp(which, "not-completed") != 0 && strcmp(which, "all") != 0) {
                ipp_out_str(&unsup, IPP_TAG_KEYWORD, "which-jobs", which);
                status = IPP_ATTRIBUTES_NOT_SUPPORTED;
                break;
            }
            bool completed = (strcmp(which, "completed") == 0);
            bool all = (strcmp(which, "all") == 0);
            bool minimal = (f.idx < 0);
            int sent = 0;
            for (ApJob* jj = ap_job_before(s_next_job_id); jj; jj = ap_job_before(jj->id)) {
                if (ids >= 0 ? !ap_attr_id_listed(req, ids, jj->id) : (!all && ap_job_done(jj) != completed)) {
                    continue;
                }
                if ((first_id && jj->id < first_id) || (my_jobs && strcmp(jj->user, user) != 0)) {
                    continue;
                }
                if (limit > 0 && sent >= limit) {
                    break;
                }
                ipp_out_group(&body, IPP_TAG_JOB);
                if (minimal) {
                    char juri[160], path[48];
                    ipp_out_int(&body, IPP_TAG_INTEGER, "job-id", jj->id);
                    snprintf(path, sizeof(path), "/ipp/print/%d", jj->id);
                    ap_uri_for(c, juri, sizeof(juri), "ipp", path);
                    ipp_out_str(&body, IPP_TAG_URI, "job-uri", juri);
                } else {
                    ap_add_job_attrs(&body, c, jj, &f);
                }
                sent++;
            }
            break;
        }

        case IPP_OP_IDENTIFY_PRINTER:
            ap_logf("[IPP] 收到 Identify-Printer 請求。\n");
            break;

        default:
            status = IPP_OPERATION_NOT_SUPPORTED;
            break;
        }
    }

    // v39: If server stopped mid-request (e.g. OTA/disconnect), skip drain/send to avoid 5s stall.
    if (!s_running) {
        c->keep_alive = false;
        ipp_out_free(&out);
        ipp_out_free(&unsup);
        ipp_out_free(&body);
        ipp_request_free(req);
        free(req);
        return;
    }

    ipp_out_header(&out, major, minor, (uint16_t)status, req->request_id);
    ipp_out_group(&out, IPP_TAG_OPERATION);
    ipp_out_str(&out, IPP_TAG_CHARSET, "attributes-charset", "utf-8");
    ipp_out_str(&out, IPP_TAG_LANGUAGE, "attributes-natural-language", "en");
    if (message) {
        ipp_out_str(&out, IPP_TAG_TEXT, "status-message", message);
    }
    if (unsup.len > 0) {
        ipp_out_group(&out, IPP_TAG_UNSUPPORTED_GROUP);
        ipp_out_append(&out, &unsup);
    }
    ipp_out_append(&out, &body);
    ipp_out_end(&out);

    if (!skip_drain) {
        ap_drain_body_limited(c, allow_print ? 65536U : 4096U,
                              allow_print ? AP_DRAIN_TIMEOUT_MS : AP_CTRL_POLL_BODY_TIMEOUT_MS);
    }
    if (out.oom || body.oom || unsup.oom) {
        c->keep_alive = false;
        ap_send_http(c, "500 Internal Server Error", "text/plain", NULL, "", 0);
    } else {
        ap_send_http(c, "200 OK", "application/ipp", NULL, out.buf, out.len);
    }

    ipp_out_free(&out);
    ipp_out_free(&unsup);
    ipp_out_free(&body);
    ipp_request_free(req);
    free(req);
}

static void ap_handle_request(int slot, bool allow_print)
{
    ApConn* c = &s_conns[slot];
    if (c->hdr_too_large) {
        c->keep_alive = false;
        ap_send_http(c, "431 Request Header Fields Too Large", "text/plain", NULL, "header too large", 16);
        return;
    }
    if (c->te_invalid || (c->has_length && !c->length_valid) || (c->chunked && c->has_length)) {
        c->keep_alive = false;
        ap_send_http(c, "400 Bad Request", "text/plain", NULL, "invalid length or transfer encoding", 35);
        return;
    }

    uint32_t drain_timeout = allow_print ? AP_DRAIN_TIMEOUT_MS : AP_CTRL_POLL_BODY_TIMEOUT_MS;
    bool is_post = (strcmp(c->method, "POST") == 0);
    bool is_get = (strcmp(c->method, "GET") == 0 || strcmp(c->method, "HEAD") == 0);

    if (is_post && (strcmp(c->path, "/") == 0 || strncmp(c->path, "/ipp", 4) == 0)) {
        ap_handle_ipp(slot, allow_print);
    } else if (is_get && strcmp(c->path, "/icon.png") == 0) {
        ap_drain_body_limited(c, 4096U, drain_timeout);
        ap_send_http(c, "200 OK", "image/png", "Cache-Control: max-age=86400\r\n", ICON_PNG, sizeof(ICON_PNG));
    } else if (is_get && strcmp(c->path, "/") == 0) {
        ap_drain_body_limited(c, 4096U, drain_timeout);
        char url[96], extra[128];
        ap_web_uri(url, sizeof(url), "/status");
        snprintf(extra, sizeof(extra), "Location: %s\r\n", url);
        ap_send_http(c, "302 Found", "text/plain", extra, "", 0);
    } else {
        ap_drain_body_limited(c, 4096U, drain_timeout);
        c->keep_alive = false;
        ap_send_http(c, "404 Not Found", "text/plain", NULL, "not found", 9);
    }
}

static void ap_accept_new(void)
{
    if (s_listen_fd < 0 || !s_conns) {
        return;
    }
    for (;;) {
        struct sockaddr_in peer;
        socklen_t peer_len = sizeof(peer);
        int fd = accept(s_listen_fd, (struct sockaddr*)&peer, &peer_len);
        if (fd < 0) {
            break;
        }
        IPAddress peer_ip((uint32_t)peer.sin_addr.s_addr);
        if (s_bridge.is_client_ip_allowed && !s_bridge.is_client_ip_allowed(peer_ip)) {
            close(fd);
            continue;
        }
        int free_slot = -1;
        uint32_t oldest_ms = 0;
        int oldest_slot = -1;
        uint32_t now = ap_now_ms();
        for (int i = 0; i < AP_MAX_CONNS; i++) {
            if (s_conns[i].fd < 0) {
                free_slot = i;
                break;
            }
            if (i != s_active_slot && !s_conns[i].req_started) {
                uint32_t age = now - s_conns[i].last_active_ms;
                if (oldest_slot < 0 || age > oldest_ms) {
                    oldest_slot = i;
                    oldest_ms = age;
                }
            }
        }
        if (free_slot < 0 && oldest_slot >= 0) {
            ap_close_conn(&s_conns[oldest_slot]);
            free_slot = oldest_slot;
        }
        if (free_slot < 0) {
            close(fd);
            break;
        }
        int one = 1;
        setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
        ap_set_nonblock(fd);

        ApConn* c = &s_conns[free_slot];
        c->fd = fd;
        c->peer_ip = peer_ip;
        c->pos = 0;
        c->len = 0;
        c->last_active_ms = now;
        ap_reset_req(c);
    }
}

static void ap_poll_slots(bool allow_print)
{
    ap_accept_new();
    ap_expire_pending();

    uint32_t slice_start_ms = ap_now_ms();
    int start_idx = allow_print ? 0 : s_ctrl_poll_cursor;

    for (int step = 0; step < AP_MAX_CONNS; step++) {
        int i = (start_idx + step) % AP_MAX_CONNS;
        if (!allow_print) {
            s_ctrl_poll_cursor = (i + 1) % AP_MAX_CONNS;
        }
        if (i == s_active_slot || s_conns[i].fd < 0) {
            continue;
        }
        ApConn* c = &s_conns[i];
        int r = ap_try_parse_headers(c);
        if (r < 0) {
            ap_close_conn(c);
            continue;
        }
        if (r == 0) {
            // v39: enforce absolute header completion deadline once request starts
            uint32_t now = ap_now_ms();
            bool expired = c->req_started
                ? ((int32_t)(now - c->req_start_ms) >= (int32_t)AP_HDR_TIMEOUT_MS)
                : ((int32_t)(now - c->last_active_ms) >= (int32_t)AP_IDLE_TIMEOUT_MS);
            if (expired) {
                ap_close_conn(c);
            }
            continue;
        }
        ap_handle_request(i, allow_print);
        if (!s_running) {
            ap_close_conn(c);
            break;
        }
        if (!c->keep_alive || c->fd < 0) {
            ap_close_conn(c);
        } else {
            ap_reset_req(c);
            c->last_active_ms = ap_now_ms();
        }
        // v39: cap control-poll duration so stalled peers cannot starve the active print pipeline
        if (!allow_print && (ap_now_ms() - slice_start_ms) >= AP_CTRL_POLL_BUDGET_MS) {
            break;
        }
    }
}

// =====================================================
// Public API
// =====================================================
bool airprint_server_start(const AirPrintBridge* bridge)
{
    if (!bridge) {
        return false;
    }
    s_bridge = *bridge;
    if (s_bridge.ipp_port == 0) {
        s_bridge.ipp_port = 631;
    }
    if (s_bridge.web_port == 0) {
        s_bridge.web_port = 80;
    }
    s_bridge_valid = true;

    if (s_running) {
        return true;
    }

    if (!s_conns) {
        s_conns = (ApConn*)AP_MALLOC_BULK(sizeof(ApConn) * AP_MAX_CONNS);
        if (!s_conns) {
            ap_logf("[IPP] 連線池記憶體配置失敗。\n");
            return false;
        }
        for (int i = 0; i < AP_MAX_CONNS; i++) {
            s_conns[i].fd = -1;
            ap_reset_req(&s_conns[i]);
        }
    }

    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        ap_logf("[IPP] 建立 socket 失敗（errno=%d）。\n", errno);
        return false;
    }
    int one = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons(s_bridge.ipp_port ? s_bridge.ipp_port : 631);
    addr.sin_addr.s_addr = INADDR_ANY;

    if (bind(fd, (struct sockaddr*)&addr, sizeof(addr)) != 0 || listen(fd, 6) != 0) {
        ap_logf("[IPP] Port %u bind/listen 失敗（errno=%d）。\n",
                (unsigned)(s_bridge.ipp_port ? s_bridge.ipp_port : 631), errno);
        close(fd);
        return false;
    }
    ap_set_nonblock(fd);

    s_listen_fd = fd;
    s_running = true;
    // v39: keep s_start_us monotonic across stop/start cycles so job timestamps remain valid
    if (!s_clock_inited) {
        s_start_us = ap_now_us();
        s_start_time = time(NULL);
        s_state_change_time = s_start_time;
        s_state_change_uptime = 1;
        s_last_printer_state = -1;
        s_clock_inited = true;
    }

    ap_logf("[IPP] AirPrint / IPP 伺服器已啟動，Port %u（/ipp/print）。\n",
            (unsigned)(s_bridge.ipp_port ? s_bridge.ipp_port : 631));
    return true;
}

void airprint_server_stop(void)
{
    if (s_active_job) {
        s_active_job->cancel = true;
        // v39: finish idle pending jobs immediately so restarts never leave a stuck job
        if (s_active_job->state == AP_JOB_PENDING && !s_active_job->opening) {
            ap_job_finish(s_active_job, AP_JOB_CANCELED);
        }
    }
    if (s_bridge_valid && s_bridge.request_cancel) {
        s_bridge.request_cancel();
    }
    if (s_listen_fd >= 0) {
        close(s_listen_fd);
        s_listen_fd = -1;
    }
    if (s_conns) {
        for (int i = 0; i < AP_MAX_CONNS; i++) {
            if (i != s_active_slot) {
                ap_close_conn(&s_conns[i]);
            }
        }
    }
    s_running = false;
    ap_logf("[IPP] AirPrint / IPP 伺服器已停止。\n");
}

bool airprint_server_is_running(void)
{
    return s_running;
}

void airprint_server_poll(void)
{
    if (!s_running || s_in_poll || s_in_poll_ctrl || !s_conns) {
        return;
    }
    s_in_poll = true;
    ap_poll_slots(true);
    s_in_poll = false;
}

void airprint_server_poll_control(void)
{
    if (!s_running || s_in_poll_ctrl || !s_conns) {
        return;
    }
    s_in_poll_ctrl = true;
    ap_poll_slots(false);
    s_in_poll_ctrl = false;
}

uint32_t airprint_server_jobs_completed(void)
{
    return s_jobs_completed;
}

uint32_t airprint_server_active_clients(void)
{
    if (!s_conns) {
        return 0;
    }
    uint32_t n = 0;
    for (int i = 0; i < AP_MAX_CONNS; i++) {
        if (s_conns[i].fd >= 0) {
            n++;
        }
    }
    return n;
}

int airprint_server_active_page(void)
{
    return s_active_page;
}

int airprint_server_active_line_pct(void)
{
    return s_active_line_pct;
}