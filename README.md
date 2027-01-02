# ESP32-S3 HP LaserJet P1006 網路列印伺服器（v45）

將 **HP LaserJet P1006** USB 雷射印表機轉為具備 **PC 端 Port 9100 RAW** 與 **手機端 AirPrint / IPP Everywhere（Port 631）** 雙通道的無線網路列印伺服器。


---

## 硬體與開發環境需求

- **開發板**：ESP32-S3 N16R8（**16 MB SPI Flash + 8 MB OPI PSRAM**）
- **印表機**：HP LaserJet P1006（`VID 0x03F0 / PID 0x3E17`）
- **Arduino Core**：`esp32:esp32` **4.0.0**
- **FQBN / Arduino IDE 設定**：
  - Flash Size: `16MB (128Mb)`
  - Partition Scheme: `app3M_fat9M_16MB`（3MB APP × 2 + 9.9MB FATFS）
  - PSRAM: `OPI PSRAM`
  - USB Mode: `Hardware CDC and JTAG`

---

## 主要功能

- **雙通道列印架構（互斥保護）**：
  - **Port 9100 RAW**：維持電腦端原生驅動高速列印，搭配 **6 MB PSRAM Spooler** 環形緩衝。
  - **Port 631 AirPrint / IPP Everywhere**：支援 iPhone / iPad 免安裝驅動直接列印（Apple URF `image/urf` / PWG Raster `image/pwg-raster`）。
- **HP P1006 專屬轉碼管線與穩定性強化（v39～v45）**：
  - 支援 **FastRes 1200（`1200×600`，`VIDEO_BPP=2`）** 3 階邊緣感知誤差擴散，對齊 `foo2xqx` 標準可列印邊界裁切（A4 `4784×6848` / Letter `4924×6432`）。
  - JBIG1 編碼緩衝區使用 PSRAM **`65536` bytes** 分塊，對齊 `foo2xqx` BIH 標頭（`MX=16`、`OPTIONS=0x5c`），並以 `prev_all_zero` 達成全白列 O(1) LTP 判斷。
  - PJL `DENSITY` 預設改回標準 **`3`**（`ECONOMODE=OFF`），極黑（`<=64`）與極白（`>=244`）略過誤差擴散以減少雜點；支援網頁端動態切換 `DENSITY`（1～5）與省碳模式（單鍵原子寫入 NVS `"p1006_cfg"` 斷電保留），並自動對應手機 AirPrint `print-quality`／URF `ph[3]`（Draft → D2+省碳 ON、Normal → 依網頁設定、High → D5+省碳 OFF）。
  - v40～v45 重入防護與底層強化：`ipp_request_t` 移入 PSRAM、EP0 IN 控制傳輸緩衝對齊 64 B MPS、純 POD 化 `ApJob`/`ApConn` 消除 C++ UB、`Send-Document` 壓縮與格式嚴格校驗、`Print-Job` 早期拒收 `skip_drain`、NTP 後補 `printer-up-time`、PJL+XQX 初始化合併單次寫入、`Expect: 100-continue` OTA 支援、故障模式即時撤銷 mDNS 列印服務、Wi-Fi 短暫重連自動刷新 mDNS、`airprint_server_stop()` 不誤砍 Port 9100 工作、Port 631 標頭防無換行串流卡死 WDT 與 Port 80 列印期間回應總逾時保護。
- **冷啟動韌體自動上傳**：偵測無 `FWVER` 時自動透過 USB 傳送 `sihpP1006.dl`（`p1006_fw.h`）並驗證。
- **網頁狀態與管理介面**（`http://p1006.local/` 或裝置 IP）：
  - 即時狀態、進度條、缺紙／錯誤硬體狀態偵測（USB `GET_PORT_STATUS`）。
  - 手動「取消目前列印」、「印表機軟重置（`SOFT_RESET`）」、「重啟 ESP32」。
  - AirPrint 碳粉濃度（`DENSITY` 1～5）與省碳模式（`ECONOMODE`）設定（`/toner.json`、`POST /toner`，寫入 NVS 斷電保留）。
  - 32 KB PSRAM 網頁環形日誌（`/logs`）與下載。
  - NVS 持久化累計統計與最近 20 筆列印歷史（含 RAW / AirPrint 通道欄位）。
  - Web OTA 線上韌體更新（`/ota`）。
- **網路與可靠性**：
  - mDNS（`http://p1006.local`、`_ipp._tcp` 含 `_universal` / `_print` 子型別）。
  - NTP 台灣時區對時、Watchdog 看門狗、自癒重啟與 CSRF Origin / Token 防護。

---

## 快速開始

1. **建立本機設定檔**：
   複製 [`secrets.h.example`](secrets.h.example) 為 `secrets.h`，並填入你的 2.4 GHz Wi-Fi 名稱與密碼（`secrets.h` 已加入 `.gitignore`，不會被提交）。
   - `CANCEL_AUTH_TOKEN` 留空時，仍會以 Origin / `Sec-Fetch-Site` 阻擋跨站請求；若需額外保護，可設定非空字串。
2. **使用 Arduino IDE 或 `arduino-cli` 編譯並燒錄**：
   ```powershell
   arduino-cli compile --fqbn "esp32:esp32:esp32s3:FlashSize=16M,PartitionScheme=app3M_fat9M_16MB,PSRAM=opi,USBMode=hwcdc,CDCOnBoot=default" .
   ```
3. **後續更新**：可直接透過網頁 `/ota` 上傳編譯出的 `.bin` 檔（請勿上傳 bootloader / partitions / merged）。

---

## 檔案結構

| 檔案 | 說明 |
| --- | --- |
| `ESP32S3_P1006_Server.ino` | 主程式（USB Host、Port 9100、PSRAM Spooler、HTTP/OTA、mDNS、NVS、日誌） |
| `airprint_server.h` / `.cpp` | 單執行緒協作式 Port 631 IPP / AirPrint 伺服器 |
| `hp_xqx.h` / `.c` | HP LaserJet P1006 XQX 轉碼與 FastRes 1200 半色調處理 |
| `jbig1_enc.h` / `.c` | 串流式 ITU-T T.82 (JBIG1) 編碼器 |
| `ipp.h` / `.c` | IPP 1.0–2.1 封包解析與序列化 |
| `raster.h` / `.c` | Apple URF / PWG Raster 解碼器 |
| `ap_mem.h` / `ap_icon_png.h` | PSRAM 記憶體巨集與 AirPrint 圖示 |
| `p1006_fw.h` | HP LaserJet P1006 冷啟動韌體資料 |
| `secrets.h.example` | `secrets.h` 本機敏感設定範本 |

---

## 致謝與授權

AirPrint / IPP / Raster / JBIG1 / XQX 相關核心模組改編自 MIT 授權開源專案：
- [OnelongX/ESP32-S3-PrintServer](https://github.com/OnelongX/ESP32-S3-PrintServer)（Copyright (c) 2026 Xuan-Son Nguyen）

各引用檔案開頭均已完整保留原 MIT 授權聲明。HP LaserJet P1006 XQX 與 JBIG1 參數參考自 Linux `foo2zjs` / `foo2xqx` 實作。
