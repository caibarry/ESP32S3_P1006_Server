// Vendored & adapted from OnelongX/ESP32-S3-PrintServer (MIT License)
// Copyright (c) 2026 Xuan-Son Nguyen <contact@ngxson.com>
//
// Memory allocation helpers for AirPrint / raster buffers on ESP32-S3.
// AP_HOT is intentionally empty here to avoid IRAM bloat under Arduino-ESP32 Core 4.0.0.
#pragma once

#include <stdlib.h>

#define AP_HOT

#ifdef ESP_PLATFORM
#include "esp_heap_caps.h"
// per-line working buffers: internal RAM (faster than PSRAM for pixel loops)
#define AP_MALLOC_FAST(n) heap_caps_malloc((n), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)
// large / long-lived buffers: PSRAM when available
#define AP_REALLOC_BULK(p, n) heap_caps_realloc_prefer((p), (n), 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT, MALLOC_CAP_DEFAULT)
#define AP_MALLOC_BULK(n) heap_caps_malloc_prefer((n), 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT, MALLOC_CAP_DEFAULT)
#else
#define AP_MALLOC_FAST(n) malloc(n)
#define AP_MALLOC_BULK(n) malloc(n)
#define AP_REALLOC_BULK(p, n) realloc((p), (n))
#endif
