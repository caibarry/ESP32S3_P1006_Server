// Port 631 AirPrint / IPP Everywhere server for ESP32-S3 HP LaserJet P1006.
// Cooperative single-threaded design running entirely on Arduino loopTask,
// keeping USB Host, NVS, Web OTA, and logging race-free without mutexes.
#pragma once

#include <Arduino.h>
#include <IPAddress.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

struct AirPrintBridge {
    // Printer identity
    const char* printer_name;       // e.g. "HP LaserJet P1006"
    const char* make_model;         // e.g. "HP LaserJet P1006"
    const char* mdns_hostname;      // e.g. "p1006"
    const char* uuid;               // UUID without "urn:uuid:"
    const char* device_id;          // IEEE 1284 Device ID string
    uint16_t ipp_port;              // 631
    uint16_t web_port;              // 80 (0 = status web server disabled)

    // Policy & live status hooks
    bool (*is_client_ip_allowed)(IPAddress ip);
    bool (*is_printer_ready)(void);
    bool (*is_system_fault)(void);
    bool (*is_usb_job_active)(void);
    bool (*is_cancel_requested)(void);
    void (*request_cancel)(void);
    uint8_t (*get_hw_alert_flags)(void);  // bit0 = paper_empty, bit1 = error
    void (*get_toner_settings)(uint8_t* out_density, bool* out_economode);  // optional; default D=3, ECO=false

    // Cooperative runtime & logging hooks
    void (*pump_system)(bool poll_http);
    void (*log_msg)(const char* msg);

    // USB print job lifecycle hooks (reuses sketch's PSRAM spooler & DMA path)
    bool (*usb_job_begin)(IPAddress peer_ip);
    bool (*usb_job_write)(const uint8_t* data, size_t len);
    void (*usb_job_progress)(uint64_t rx_bytes, int page, int line, int height);
    bool (*usb_job_flush)(void);
    void (*usb_job_end)(bool ok, bool canceled, IPAddress peer_ip, uint32_t duration_ms, int pages);
};

bool airprint_server_start(const AirPrintBridge* bridge);
void airprint_server_stop(void);
bool airprint_server_is_running(void);
void airprint_server_poll(void);
void airprint_server_poll_control(void);

uint32_t airprint_server_jobs_completed(void);
uint32_t airprint_server_active_clients(void);
int airprint_server_active_page(void);
int airprint_server_active_line_pct(void);
