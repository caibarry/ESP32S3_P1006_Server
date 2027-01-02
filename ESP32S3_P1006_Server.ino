// =====================================================
// ESP32-S3 → HP LaserJet P1006 USB 網路列印伺服器（最終定版 v45，Arduino-ESP32 Core 4.0.0）
//
// v45 相對 v44 的更新：
//  1. mDNS 故障隔離與 Wi-Fi 短暫重連自動刷新：
//     - enter_fault_state() 進入故障保護時，若先前已啟用 mDNS，立即撤銷 _pdl-datastream._tcp 與
//       _ipp._tcp 廣播（僅保留 _http._tcp 狀態診斷頁），避免區網裝置持續搜到已停用的列印服務。
//     - 註冊輕量 WiFi.onEvent() 監聽 ARDUINO_EVENT_WIFI_STA_GOT_IP，即使 Wi-Fi 在 10 秒輪詢間隔內
//       或列印途中短暫閃斷重連，回到主迴圈後亦立即刷新 mDNS（並視需要補啟 AirPrint / NTP）。
//  2. AirPrint 停服保護、防看門狗卡死與協定細節（airprint_server.cpp）：
//     - airprint_server_stop() 改為僅在實際有 AirPrint 工作佔用 USB 時才觸發 request_cancel()，
//       避免停服時誤中止無關的 Port 9100 列印工作。
//     - ap_try_parse_headers() 遇內嵌 NUL 或請求行/標頭行超長立即中斷關閉，並限制單次輪詢
//       refill 上限（最多 4 次 / 8 KB），防止無換行二進位串流獨佔 loopTask 觸發 WDT。
//     - ap_media_col_supported() 拒絕深度 > 2 的巢狀集合，並於進入 media-size 時重置 w/h。
//     - ap_body_read_until() chunked 長度解析嚴格驗證首字元為十六進位並拒絕 0x/0X（RFC 9112）。
//  3. Port 80 狀態伺服器防阻塞與錯誤紀錄精準化：
//     - write_all_client() 加入整份回應總逾時上限（列印期間 600 ms、待機 3000 ms），
//       防止慢速 HTTP 客戶端緩慢讀取網頁或 /logs 拖慢進行中的列印工作。
//     - handle_one_status_client() 請求行緩衝擴充至 256 B，超長時明確回傳 414 URI Too Long。
//     - ap_usb_job_end() 排除 system_fault 觸發的停機取消，避免故障中止的 AirPrint 工作誤記為 CANCELED。
//
// v44 相對 v43 的更新：
//  1. AirPrint 碳粉濃度與省碳模式可調化：
//     - hp_xqx.h/.c：新增 hp_xqx_job_begin_opts()，預設改回標準 DENSITY=3、ECONOMODE=OFF，
//       動態產生 PJL DENSITY/ECONOMODE 並同步連動 XQX XQXI_ECONOMODE 旗標；工作初始化合併
//       PJL 標頭、\x00 + ",XQX" 與 XQX_START_DOC 為單次 raw_write() 送出。
//     - Port 80 新增 GET /toner.json、POST /toner?density=1..5&economode=0|1 與網頁控制卡片，
//       改以單一 NVS 鍵值 "toner"（命名空間 "p1006_cfg"）原子寫入斷電保留（相容舊鍵值讀取），
//       /status 同步顯示。
//  2. 手機端 print-quality 對應與 IPP 排空優化：
//     - airprint_server.h/.cpp、raster.h/.c：新增 get_toner_settings 回呼並解析 IPP print-quality
//       （未帶時退回 Apple URF ph[3] 品質欄位）：Draft(3) → D2+省碳 ON、Normal(4) → 依網頁/NVS 設定、
//       High(5) → D5+省碳 OFF。
//     - Print-Job 早期拒收分支比照 Send-Document 一律設 skip_drain / 關閉 keep-alive，避免送出
//       100 Continue 後白耗時間排空最多 64 KB。
//  3. 條件編譯解耦與穩定性補強：
//     - 碳粉設定狀態、NVS 函式、網頁卡片、/toner* 路由與 /status 欄位完整納入
//       #if ENABLE_AIRPRINT / #if ENABLE_STATUS_SERVER 保護，消除關閉功能時的警告與無效介面。
//     - status_body 擴大至 2048 B、status_html_escaped 擴大至 2560 B，避免長狀態文字截斷。
//     - 前端 saveTonerSettings() 改回 ES5 寫法並補上 cache: 'no-store' 與 actionBusy 同步，
//       POST /toner 並於重啟待命期間回傳 409 Conflict。
//
// v43 相對 v42 的更新：
//  1. 修正 AirPrint C++ 未定義行為與 IPP 協定邊界（airprint_server.cpp）：
//     - ApJob / ApConn 改以純 POD uint8_t peer_ip[4] 儲存來源 IP，徹底消除對含 Printable vptr 之
//       IPAddress 執行 memset / 裸 malloc 的未定義行為與 -Wclass-memaccess 警告。
//     - Send-Document 補上 compression 檢查與不支援格式之 unsupported-attributes-group 回顯，並於早期
//       錯誤分支設定 skip_drain / 關閉 keep-alive，避免送出 100 Continue 後白耗時間排空無用文件。
//     - NTP 對時完成後自動補算 s_start_time，避免 printer-*-change-date-time 永久停留在 1970-01-01。
//  2. 修正 mDNS 故障模式廣播與 Bonjour 規格細節：
//     - system_fault 狀態下呼叫 start_mdns() 僅保留 _http._tcp（/status 診斷頁），不再廣播已停用的
//       _pdl-datastream._tcp 與 _ipp._tcp，避免區網裝置誤連被拒。
//     - Bonjour TXT 的 PaperMax 由 <legal-A4 修正為 legal-A4（符合支援 A4/Letter 之規格定義）。
//  3. 記憶體與操作體驗補強：
//     - 新增 WEB_LOGS_ACTIVE（ENABLE_STATUS_SERVER && ENABLE_WEB_LOGS），關閉 Port 80 時自動停用
//       32 KB PSRAM / 4 KB DRAM 環形日誌緩衝與時間戳格式化開銷。
//     - 直接串流模式（無 PSRAM 或停用 Spooler）於 pump_until() 長等待停頓期間補上 GET_PORT_STATUS
//       硬體狀態查詢，與 PSRAM Spooler 模式行為一致。
//     - Web OTA（POST /ota）支援 Expect: 100-continue（通過基本檢查後立即回覆），提升 curl 上傳速度。
//
// v42 相對 v41 的更新：
//  1. 修正 AirPrint 停服重啟狀態與協定邊界：
//     - airprint_server.cpp：停服時立即結案尚未接收文件的 Create-Job 待命工作，且僅於首次啟動
//       設定基準時間，避免 Web OTA 失敗重啟 AirPrint 後 printer-up-time 倒退並持續回傳 IPP_BUSY。
//     - web_port == 0（關閉 Port 80）時省略 printer-supply-info-uri，避免回報無效 Port 631 /status。
//     - Get-Jobs 補上 RFC 8011 limit <= 0 驗證（回傳 IPP_BAD_REQUEST）。
//  2. 效能與輪詢節流優化：
//     - hp_xqx.c：比照 jbig1_enc.c 與 raster.c 啟用 GCC -O2 最佳化。
//     - jbig1_enc.c：prev_row 配置退路改用 AP_MALLOC_BULK()，並補充 prev_all_zero 註解。
//     - pump_until() 與 handle_print_job_direct() 閒置等待輪詢補上 STATUS_JOB_POLL_INTERVAL_MS 節流，
//       避免每 1 ms～10 ms 高頻輪詢 Port 80 與 Port 631。
//  3. 控制流程與細節補強：
//     - loop() 將 ota_reboot_requested / manual_reboot_requested 提前至最前段統一處理並消除重複區塊，
//       避免重啟前誤跑 USB 新裝置列舉與韌體上傳。
//     - send_http_logs() 補齊環形緩衝尾端無換行時的半行略過邏輯，避免 /logs 首行斷裂。
//     - manual_soft_reset_requested 加上 #if ENABLE_PRINTER_SOFT_RESET 保護，消除關閉該功能時的未使用警告。
//
// v41 相對 v40 的更新：
//  1. 記憶體、USB 與 IPP 協定補強：
//     - airprint_server.cpp：ap_handle_ipp() 改用 AP_MALLOC_BULK 將 ipp_request_t（~5.1 KB）配置於 PSRAM，
//       與 ipp.h 註解對齊並減輕內部 DRAM 壓力；Send-Document 補上印表機離線（!ready）檢查，與 Print-Job 一致
//       回傳 IPP_NOT_ACCEPTING_JOBS 並立即釋放 job 槽位。
//     - send_control_request()：對 EP0 IN 控制傳輸（如 GET_PORT_STATUS 1 byte）將配置緩衝區對齊 EP0 MPS（64 B）
//       倍數，同時維持 setup->wLength 與 ctrl->num_bytes 為實際長度，避免 DWC2 IN DMA 對齊或溢位風險。
//     - history_json_buf 由 3072 B 擴充至 3584 B，確保 20 筆最壞長度紀錄亦不截斷。
//  2. 條件編譯解耦與可攜性修正：
//     - 解除累計統計變數與 ENABLE_STATUS_SERVER 的耦合（改為 ENABLE_STATUS_SERVER || ENABLE_NVS_HISTORY），
//       避免關閉 Port 80 且開啟 NVS 歷史時將已存累計統計覆寫歸零。
//     - 關閉 Port 80（ENABLE_STATUS_SERVER=0）時：airprint_server 以 web_port=0 自動將 printer-icons 改指
//       Port 631 /icon.png、略過無效 printer-more-info 與 mDNS adminurl；ap_icon_png.h 與
//       ap_last_status_poll_ms 納入條件編譯消除未使用警告。
//     - 補齊 format_port_status_str() 與 start_airprint() 明確 static 前向宣告（相容 PlatformIO／標準 C++）。
//     - Web 狀態頁依 ENABLE_PRINTER_SOFT_RESET / ENABLE_WEB_LOGS / ENABLE_WEB_OTA 條件顯示對應按鈕與區塊。
//  3. 維護性重構：
//     - 抽取 restore_print_services_after_ota() 消除 handle_ota_upload() 內 8 處重複恢復邏輯。
//     - 抽取共用 USB Bulk OUT DMA 輪詢／提交／異常收尾輔助函式（spool_usb_poll_tx / spool_usb_submit_next /
//       usb_job_abort_cleanup），收斂 Port 9100 Spooler 與 AirPrint 兩條路徑的重複程式碼。
//
// v40 相對 v38/v39 的更新：
//  1. 修正高風險狀態機與並發重入問題：
//     - ap_pump_system() 僅於 job_active == true 時輪詢 Port 80，徹底阻斷非列印 IPP 請求期間
//       因同時觸發 POST /ota 呼叫 airprint_server_stop() 導致重入 UAF / 崩潰。
//     - airprint_server.cpp 新增 s_handling_slot 重入保護，且在 I/O 迴圈檢查 !s_running || fd < 0。
//     - 解除 RAW 列印路徑對 ENABLE_STATUS_SERVER 的耦合：即使關閉 Port 80（ENABLE_STATUS_SERVER=0）
//       且開啟 AirPrint，job_active / cancel_requested 與 AirPrint Cancel-Job 仍完整生效。
//     - 補齊 ap_usb_job_end() 與 handle_print_job_spooled() 在「USB DMA 失敗後又撞上 cancel_requested」
//       時的防禦性 recover_endpoint()，避免端點殘留 HALTED。
//  2. 修正影像與協定邊界細節：
//     - hp_xqx.c：xqx_dither_row() 移除易漏寫尾端 1～3 像素的 out_byte 暫存，改直寫內部 DRAM cur_row；
//       hp_xqx_paper_for() 面積差改用 int64_t；JBIG1 失敗明確鎖定 j->failed = true；首頁略過重複 memset。
//     - jbig1_enc.h / jbig1_enc.c：新增 prev_all_zero 標記，全白列 LTP 判斷降為 O(1)。
//     - airprint_server.cpp：修正 Host 尾端空白修剪，並為 media-col 與集合屬性補上巢狀略過與 group 邊界檢查。
//     - raster.c / ipp.h / ipp.c（沿用 v39）：raster.c 補齊 -O2、重新配置前先釋放舊 line_buf、驗證
//       cupsBitsPerColor == 8 && cupsColorOrder == 0 與 URF 全零高寬除零保護；ipp 補齊多值上限防截斷等檢查。
//  3. 效能與網頁細節優化：
//     - loop() 閒置 USB 輪詢逾時由 10 ms 縮短為 5 ms，且僅於 client_hdl == NULL 時呼叫 delay(1)，
//       降低閒置 HTTP / IPP / Port 9100 回應延遲。
//     - Web OTA 早期拒絕回應前先短暫排空最多 4 KB 請求體，降低瀏覽器遇 TCP RST 看不到錯誤訊息的機率。
//     - 網頁狀態頁頁尾依 ENABLE_AIRPRINT / ENABLE_MDNS / 埠號設定動態產生，並修正 NVS 欄位名稱。
//
// v38 相對 v37 的更新：
//  1. 修正 AirPrint 連線穩定度與協定邊界（4 項高優先 Bug）：
//     - ap_poll_slots() 閒置逾時改即時讀取 ap_now_ms() 並使用有號差值，避免無號數下溢誤殺連線。
//     - URF 列印成功後若 !c->body_eof（chunked 結尾 0\r\n\r\n 尚未讀出），改以短上限/短超時排空，
//       避免立即關閉 socket 送出 TCP RST 導致 iOS / CUPS 誤判失敗。
//     - 控制輪詢模式（ap_read_line_until / ap_body_read_until / ap_drain_body_limited / ap_send_all）
//       改用共用總 deadline 與較短上限（500 ms），避免慢速次連線阻塞列印；文件讀取維持單次 30 s。
//     - airprint_server_stop() 同步取消進行中工作，且 ap_poll_slots() 停服後立即 break。
//  2. 協定合規性、記憶體與細節補強：
//     - airprint_server：驗證 chunk 結尾 CRLF、標頭異常檢查移至 ap_handle_request() 最開頭、
//       正規化 ipp_port/web_port 與 ap_web_uri()、補齊 job-creation-attributes-supported 與
//       last-document 布林驗證、change-time 改為 1、alerts 位元遮罩、多值屬性 group 邊界檢查、
//       ap_send_all() 移除 512 B 堆疊緩衝、移除未使用 content_type、media-* 動態迴圈輸出。
//     - raster：新增 Apple URF ph[1] 色彩空間檢查（8-bpp: 0/4，24-bpp: 1/3/5，拒絕 CMYK/CIELab）。
//     - ipp：req->raw 與 ipp_out_t 改用 AP_MALLOC_BULK / AP_REALLOC_BULK；新增 IPP_MULTIPLE_DOCUMENT_JOBS_NOT_SUPPORTED。
//     - hp_xqx：hp_xqx_paper_for() 同時考量寬高並支援橫向光柵辨識。
//     - 主程式：移除 ap_usb_* 中殘餘的 #if ENABLE_STATUS_SERVER 條件保護。
//
// v37 相對 v36 的更新：
//  1. 全面優化 AirPrint 轉碼與 USB 平行管線：
//     - jbig1_enc：拆表至內部 DRAM、暫存器提升、noinline qm_renorm、8 像素全白快速路徑、
//       -O2 最佳化、tail_mask 修正、jbig1_enc_reset() 多頁重用緩衝與邊界防呆。
//     - hp_xqx：延遲歸零與全白列快速路徑、特化 1/3 bpp 迴圈與 sRGB 白像素快篩、
//       cur_row 改用內部 DRAM、合併 XQX 標頭寫入、修正 page_begin 失敗鎖定 failed、移除未使用 dots()。
//     - raster：延遲填白、rd_u8() 快速路徑、多頁重用 line 緩衝區、修正錯誤碼與 dpi 邊界檢查。
//     - ap_pump_system() 補呼叫 ap_usb_step_tx(false) 與 30 ms 控制輪詢節流，達成轉碼與 USB DMA 重疊。
//  2. IPP / AirPrint / OTA / 狀態機健壯性補強：
//     - ipp：集中 fail 清理 req->raw、嚴格 delimiter 與 group==0 驗證、輸出溢位與年份範圍防呆。
//     - airprint_server：修正 Content-Length/chunked 衝突、trailer 吞錯、負數回呼錯誤碼與狀態映射、
//       media-col 未閉合漏驗、停服關閉殘餘連線與啟用 AP_HDR_TIMEOUT_MS。
//     - 主程式：離線/故障清 manual_soft_reset_requested、job_active/cancel_requested 移出條件編譯、
//       OTA 入口防重啟倒數重複觸發、拒收重複 Content-Length、/status 新增 loop_stack_min 高水位觀測。
//
// v36 相對 v35 的更新：
//  1. 微調 AirPrint（HP P1006 XQX）列印濃淡與小字銳利度：
//     - PJL DENSITY 由 3 調升為 4，強化細筆畫與垂直線條濃度。
//     - FastRes 1200 閾值調整（純黑 <110、半點 <185），並對極黑（<=64）與極白（>=244）
//       略過誤差擴散，減少雜訊網點、提升文字實心度並加速轉碼。
//
// v35 相對 v34 的更新：
//  1. 修正 AirPrint（HP P1006 XQX）列印品質：對齊 foo2xqx 預設值，升級為 FastRes 1200（1200x600,
//     VIDEO_BPP=2, 邊緣感知 3 階半點誤差擴散）、標準可列印邊界裁切（A4 4784x6848 / Letter 4924x6432）。
//  2. JBIG1 編碼緩衝區升級為 65536 bytes（配置於 PSRAM）以符合 P1006 XQX_JBIG 分塊要求，
//     並對齊 foo2xqx BIH 標頭（MX=16, OPTIONS=0x5c）。
//  3. AirPrint 完成日誌新增 XQX 輸出遙測（BPP、裁切尺寸、raster 寬度、JBIG chunk 數與輸出 bytes）。
//
// v34 相對 v33 的更新：
//  1. 新增 AirPrint / IPP Everywhere 通道（Port 631，與 PC 端 Port 9100 RAW 共存）：
//     - 整合 OnelongX/ESP32-S3-PrintServer（MIT）核心模組（ipp、raster、jbig1_enc、hp_xqx）。
//     - 支援 Apple URF 與 PWG Raster 串流解碼 + Floyd-Steinberg 半色調 + JBIG1/XQX 轉碼。
//     - 採單執行緒協作架構（16 KB loopTask 堆疊），複用既有 6 MB PSRAM Spooler 與 DMA 傳輸。
//     - mDNS 廣播 _ipp._tcp（含 _universal 與 _print 子型別）與完整 Bonjour Printing TXT。
//  2. 列印歷史（含 NVS）新增「通道」欄位（RAW / AirPrint），向下相容 v33 NVS 紀錄。
//  3. 網頁狀態頁更新為 v34，同步顯示 AirPrint 狀態、轉碼頁數進度條與 Port 80 /icon.png。
//
// v33 相對 v32 的修正：
//  1. 補齊網頁日誌（/logs）完整 USB 事件紀錄（插拔、清理、端點恢復、韌體與傳輸錯誤全面納入 srv_log_*）。
//  2. 新增 NVS 持久化（Preferences）：自動保存累計列印統計與最近 20 筆列印紀錄，重啟或 OTA 後不遺失。
//  3. 網頁按鈕依系統狀態自動聯動（減少誤觸 409/503），並在切回瀏覽器分頁時自動即時刷新狀態。
//  4. 細節防呆補強：Wi-Fi 加入路由器作為備援 DNS、時區顯示改為 (UTC+8)、日誌新增下載 .log 按鈕、
//     Web OTA 上傳前檢查 .bin 副檔名並阻擋 bootloader/partitions/merged 誤選。
//  5. 新增 USB Printer Class GET_PORT_STATUS 硬體狀態輪詢（缺紙／卡紙錯誤偵測），網頁頂部即時顯示警示。
//
// v32 相對 v31 的修正：
//  1. 底層 4 項優化：
//     - PSRAM 緩衝滿載背壓期間刷新 lastDataTime，避免解除背壓瞬間誤觸 TCP_IDLE_TIMEOUT_MS。
//     - Wi-Fi 斷線自動重連成功後自動重啟 mDNS（MDNS.end() + start_mdns()）。
//     - handle_status_server() 單次最多連續處理 2 條連線，減少瀏覽器預連線空 socket 拖慢按鈕與進度條。
//     - USB_CHUNK_SIZE 由 4096 放大至 16384（16 KB），降低 USB 傳輸提交與中斷開銷。
//  2. 新增網頁 OTA 遠端更新（POST /ota，接收 raw .bin 串流）：
//     - 驗證 ESP32 韌體魔數（0xE9）、同源 CSRF 與選用 X-Cancel-Token，限待機狀態執行，
//       寫入期間持續餵狗並在完成後自動清除自癒計數並重啟。
//  3. 新增 PSRAM 環形即時日誌（GET /logs，32 KB PSRAM／無 PSRAM 時退回 4 KB DRAM），
//     搭配 srv_log_println() / srv_log_printf() 同步記錄帶時間戳記之系統事件，網頁可隨時展開檢視。
//  4. 新增 NTP 背景對時（CST-8）與最近 20 筆列印歷史紀錄（GET /history.json），
//     於狀態頁直接以表格顯示時間、來源 IP、大小、耗時與列印結果。
//
// v31 相對 v30 的修正：
//  1. 新增 8MB OPI PSRAM 列印緩衝佇列（Spooler 環形緩衝，上限 6MB、保留 512KB 餘量），
//     電腦端可高速送完並釋放 Port 9100 連線，背景以非阻塞方式送往 USB；無 PSRAM 時自動退回
//     直接串流模式。網頁狀態頁同步新增即時進度條與列印階段快速輪詢（1.5 秒）。
//  2. 新增網頁端「印表機軟重置（POST /soft-reset）」與「重啟 ESP32（POST /reboot）」按鈕，
//     共用嚴格同源 CSRF 與選用 X-Cancel-Token 驗證；指令均於 HTTP 202 回應後由主迴圈執行。
//  3. 新增 mDNS 本機網域（http://p1006.local），同時廣播 _http._tcp 與 _pdl-datastream._tcp；
//     is_same_origin() 同步允許來自 http://p1006.local 的同源控制請求。
//
// v30 相對 v29 的修正：
//  1. GET / 與 GET /status 改回傳互動式 HTML 狀態與取消頁面（零 Arduino String 配置），
//     內建「取消目前列印」、「重新整理」按鈕與選用 3 秒自動更新；原純文字狀態保留於
//     GET /status.txt 與 ?raw=1（GET /?raw=1、GET /status?raw=1）。
//  2. POST /cancel 的 CSRF 防護改為嚴格同源驗證：Origin 必須完全符合 ESP32 本機
//     http://<local_ip>（與埠號），若帶有 Sec-Fetch-Site 則必須為 same-origin；
//     可允許狀態頁按鈕送出取消，同時阻擋跨站與 null Origin 請求，並維持 curl / PowerShell 相容。
//  3. POST /cancel 讀取 Header 改以獨立的 STATUS_HTTP_TIMEOUT_MS（500ms）計時並放寬上限至
//     4096 bytes，避免列印期間瀏覽器多段 TCP Header 誤觸 400 Incomplete headers。
//
// v29 相對 v28 的修正：
//  1. SOFT_RESET 失敗維持 Fail-Closed 一致性：若裝置仍在線且非故障狀態，改由 selfheal_restart()
//     處理，避免印表機殘留半份資料導致下一份工作異常。
//  2. POST /cancel 新增 CSRF 與選用 Token 保護：拒絕任何帶有 Origin 標頭的跨站請求；
//     若於 secrets.h 設定非空 CANCEL_AUTH_TOKEN，則必須附帶 X-Cancel-Token 標頭。
//  3. Wi-Fi 憑證與取消端點 Token 抽離至 secrets.h（另附 secrets.h.example 範本）。
//  4. 新增 wdt_enabled 旗標與 feed_watchdog() 包裝函式，避免故障保護路徑下 WDT 啟用失敗時
//     持續呼叫 esp_task_wdt_reset() 產生錯誤日誌。
//  5. handle_status_server() 細節補強：檢查 client.read() 負值、非 GET /status 改回 405
//     （Allow: GET）、列印中縮短請求行逾時（STATUS_HTTP_BUSY_TIMEOUT_MS=100ms）降低預連線停頓。
//  6. 空連線被手動取消時同步將 /status 的 last_job 更新為 CANCELED (0 bytes)。
//  7. p1006_fw.h 改為條件式引入（#if P1006_SEND_FIRMWARE），並移除 Core 4.0.0+ 無法觸及的舊版 IDF 分支。
//
// v28 相對 v27 的修正：
//  1. 依實機驗證結果（Printer SOFT_RESET 0x21 OK、端點恢復全 ESP_OK、FWVER 保留），
//     將 ENABLE_PRINTER_SOFT_RESET 正式設為 1。
//  2. 新增限 POST /cancel 手動取消列印端點（match_http_path_ci() + send_http_text()）：
//     - 非 POST 回傳 405 Method Not Allowed（Allow: POST）。
//     - 故障保護／印表機未就緒回傳 503；無進行中工作回傳 409；受理／重複請求回傳 202。
//     - /status 標題更新為 (v28)，並新增 cancel_pending 欄位。
//  3. 整合手動取消旗標（cancel_requested）至列印全路徑：
//     - handle_print_job() 高速串流期間每 200ms 輪詢 Port 80，TCP 待機逾 500ms 亦同步處理，
//       結束收尾前補查避免最後一塊邊界漏接，並將 last_job 標記為 CANCELED。
//     - pump_until() 與 usb_send_data() 僅於 allow_status == true（列印資料）時檢查
//       cancel_requested（不干擾韌體上傳），立即退出並銜接 cancel_usb_transfer() 與 SOFT_RESET。
//
// v27 相對 v26 的修正：
//  1. setup() 中的 init_usb_host() 失敗改由 selfheal_restart() 管理，納入 SELFHEAL_MAX_RESTARTS
//     上限保護；達上限進入故障保護前補呼叫 init_watchdog()（Wi-Fi 失敗仍刻意維持持續重試）。
//     init_usb_host() 中途失敗時亦清理已建立的 Client 或未啟動 Daemon 前的 Host 資源。
//  2. 新增 refresh_fw_upload_streak() 共用函式，同時於 start_firmware_upload() 與
//     handle_status_server() 呼叫，確保超過 60 秒冷卻期後 /status 顯示的 streak 即時歸零。
//
// v26 相對 v25 的修正：
//  1. cleanup_device() 與 close_device_quick() 檢查 release / close 回傳值，非 ESP_OK 則自癒重啟。
//  2. loop() 的 system_fault 區塊於 Wi-Fi 晚連上時補開 start_status_server()。
//  3. 新增連續韌體上傳保護（fw_upload_streak + FW_UPLOAD_COOLDOWN_MS 60 秒，上限 4 次）。
//
// v21～v25 核心更新：
//  - handle_new_device() 於 interface_claimed 後補呼叫 send_clear_halt() 同步 Data Toggle
//  - 新增 job_active 旗標，於 TCP 待機逾 500ms 回應 /status 並顯示 PRINTING_BUSY
//  - SOFT_RESET 先送 0x21 失敗再退 0x23，等待 500ms 後補呼叫 recover_endpoint()
//  - enum_filter_cb() 列舉階段直篩 HP P1006、cancel_usb_transfer() / recover_endpoint() 嚴格檢查
//  - /status 放寬 500ms 逾時、預連線空 socket 靜默關閉防 404、等待請求行時補輪詢 USB 事件
//  - 編譯期強制檢查 USB_HOST_RESET_ENDPOINT_PID_SUPPORTED（鎖定 Core 4.0.0 以上）
//  - 重啟／故障原因存於 RTC_NOINIT_ATTR（rtc_last_restart_reason），單次工作計數升級 uint64_t
//
// v12～v20 核心設計：
//  - 嚴格 Fail-Closed：一律以 USB GET_DEVICE_ID 的 FWVER: 為唯一依據，並檢查截斷異常
//  - 統一韌體狀態機（FwState + fw_state_wait_ms）
//  - 三狀態列印結果（JOB_COMPLETED / JOB_IDLE_ENDED / JOB_FAILED）、首字 15 秒逾時與收尾防誤判
//  - 擴大非 STALL 錯誤與 Submit INVALID_STATE 的端點恢復、Panic / WDT 納入自癒上限
//  - 極簡 Port 80 /status 純文字狀態頁（原生 WiFiServer，零 Arduino String 配置）
//
// 硬體與電腦端提醒：
//  - 印表機直連 USB OTG 口（GPIO19/20），且 OTG 口必須提供 5V VBUS（若日後改接 USB Hub 需調整 enum_filter_cb）
//  - Serial 監控用 UART 口；Arduino IDE：USB Mode 勿選 TinyUSB，USB CDC On Boot = Disabled
//  - 電腦端設定 Port 9100 印表機時，務必關閉「啟用雙向支援」與「SNMP 狀態」
//  - p1006_fw.h 的陣列為 const（約 223KB），放在 flash，不佔用 RAM
//  - 若在多人共用網路運作，建議將 ENABLE_IP_WHITELIST 設為 1 並填入允許的電腦 IP
// =====================================================

#include <WiFi.h>
#include <ESPmDNS.h>
#include <Update.h>
#include <Preferences.h>
#include <time.h>
#include <stdarg.h>
#include <string.h>
#include <esp_system.h>
#include <esp_mac.h>
#include <esp_netif.h>
#include <esp_timer.h>
#include <esp_task_wdt.h>
#include <esp_idf_version.h>
#include <esp_heap_caps.h>
#include "usb/usb_host.h"
#ifndef USB_HOST_RESET_ENDPOINT_PID_SUPPORTED
#error "需要支援 usb_host_endpoint_reset_data_toggle() 的 Arduino-ESP32 Core 4.0.0 以上版本"
#endif
#include "secrets.h"
#include "airprint_server.h"

// =====================================================
// Wi-Fi 固定 IP 設定（SSID / 密碼請於 secrets.h 修改）
// =====================================================
IPAddress local_IP(192, 168, 31, 232);
IPAddress gateway(192, 168, 31, 1);
IPAddress subnet(255, 255, 255, 0);
IPAddress primaryDNS(8, 8, 8, 8);

// =====================================================
// 系統參數
// =====================================================
#define HP_VID                      0x03F0
#define P1006_PID                   0x3E17

#define USB_CHUNK_SIZE              16384     // 16 KB 單次 USB DMA 區塊，降低傳輸中斷開銷
#define USB_FW_TIMEOUT_MS           30000     // 韌體每個 chunk 的逾時
#define USB_PRINT_TIMEOUT_MS        600000    // 列印資料每個 chunk 的逾時（缺紙/卡紙時等待）
#define USB_CANCEL_TIMEOUT_MS       3000
#define USB_CTRL_TIMEOUT_MS         5000      // EP0 控制傳輸逾時（逾時會觸發自癒重啟，故放寬）
#define USB_DEVID_MAX_LEN           256       // GET_DEVICE_ID 接收緩衝大小（必須為 EP0 MPS 64 的倍數）
static_assert(USB_DEVID_MAX_LEN % 64 == 0, "USB_DEVID_MAX_LEN must be a multiple of 64");

#define TCP_PORT                    9100
#define TCP_FIRST_BYTE_TIMEOUT_MS   15000     // 連線後遲遲未送任何資料的逾時，避免空連線鎖死服務
#define TCP_IDLE_TIMEOUT_MS         120000    // 已開始傳送列印資料後的閒置逾時
#define TCP_FLUSH_GAP_MS            20        // TCP 沒有新資料超過這段時間，就先送出已累積的部分
#define WIFI_LOSS_GRACE_MS          10000     // 列印期間 Wi-Fi 持續中斷超過此時間才結束工作

// 極簡 HTTP 狀態頁與控制端點（GET /、/status、/status.txt、/logs、/history.json、/toner.json；POST /cancel、/soft-reset、/reboot、/toner、/ota）
#define ENABLE_STATUS_SERVER            1
#if ENABLE_STATUS_SERVER
#include "ap_icon_png.h"
#endif
#define STATUS_HTTP_PORT                80
#define STATUS_HTTP_TIMEOUT_MS          500       // 讀取 HTTP 請求行的最長等待時間（避免 Wi-Fi 抖動誤逾時）
#define STATUS_HTTP_BUSY_TIMEOUT_MS     100       // 列印進行中讀取 HTTP 請求行的最長等待時間，減少預連線空 socket 停頓
#define STATUS_PUMP_DELAY_MS            500       // 列印期間（USB 或 TCP 等待）超過此時間才回應 /status
#define STATUS_JOB_POLL_INTERVAL_MS     200       // 連續高速傳輸時，每隔多久檢查一次 Port 80（讓 /cancel 即時生效）
#define STATUS_HTTP_MAX_CLIENTS_PER_POLL 2        // 單次輪詢最多處理 2 條連線，避免 Chrome 空預連線卡住正式請求

// 網頁 OTA 遠端韌體更新（POST /ota，需搭配支援 OTA 之分割表如 16M Flash 3MB APP）
#define ENABLE_WEB_OTA                  1
#define OTA_IO_TIMEOUT_MS               15000     // OTA 接收串流逾時
#define OTA_MIN_BYTES                   (64UL * 1024UL)
#define OTA_MAX_BYTES                   (3UL * 1024UL * 1024UL)

// PSRAM 網頁即時日誌環形緩衝（GET /logs；僅於 Port 80 狀態頁啟用時實際配置）
#define ENABLE_WEB_LOGS                 1
#define WEB_LOGS_ACTIVE                 (ENABLE_STATUS_SERVER && ENABLE_WEB_LOGS)
#define WEB_LOG_PSRAM_BYTES             (32UL * 1024UL)
#define WEB_LOG_FALLBACK_BYTES          (4UL * 1024UL)

// NTP 背景對時、NVS 歷史持久化與最近列印歷史紀錄（GET /history.json）
#define ENABLE_NTP                      1
#define NTP_TZ_INFO                     "CST-8"
#define NTP_TZ_LABEL                    "UTC+8"
#define NTP_SERVER_1                    "pool.ntp.org"
#define NTP_SERVER_2                    "time.google.com"
#define NTP_SERVER_3                    "time.windows.com"
#define PRINT_HISTORY_MAX               20
#define ENABLE_NVS_HISTORY              1
#define NVS_HISTORY_NAMESPACE           "p1006_hist"

// USB Printer Class GET_PORT_STATUS 硬體狀態偵測（缺紙 / 錯誤）
#define ENABLE_PORT_STATUS_POLL         1
#define PORT_STATUS_POLL_INTERVAL_MS    5000      // 待機或停頓期間每隔多久查詢一次硬體狀態
#define PORT_STATUS_STALL_POLL_MS       3000      // 列印期間單筆 USB 等待超過此時間才補查硬體狀態
#define PORT_STATUS_MAX_FAILS           3         // 連續查詢失敗達上限則視為不支援並停止輪詢

// mDNS 本機網域（http://p1006.local）
#define ENABLE_MDNS                 1
#define MDNS_HOSTNAME               "p1006"

// AirPrint / IPP Everywhere（Port 631，與 PC 端 Port 9100 RAW 共存）
#define ENABLE_AIRPRINT             1
#define AIRPRINT_IPP_PORT           631
#define AIRPRINT_PRINTER_NAME       "HP LaserJet P1006"
#define AIRPRINT_MAKE_MODEL         "HP LaserJet P1006"
#if ENABLE_AIRPRINT
#define NVS_CONFIG_NAMESPACE        "p1006_cfg"

// AirPrint 碳粉設定（可由網頁 Port 80 動態切換並寫入 NVS 斷電保留）
static uint8_t airprint_density = 3;    // 1..5（預設 3 = 標準）
static bool airprint_economode = false; // 省碳模式（預設 false = OFF）
#endif

// PSRAM 列印緩衝佇列（Spooler，需開啟 Arduino IDE 的 OPI PSRAM；偵測不到時自動退回直接串流）
#define ENABLE_PSRAM_SPOOLER        1
#define SPOOL_MAX_BYTES             (6UL * 1024UL * 1024UL)  // 環形緩衝上限 6MB（替 8MB PSRAM 保留餘量）
#define SPOOL_RESERVE_PSRAM_BYTES   (512UL * 1024UL)         // 至少保留 512KB PSRAM
#define SPOOL_MIN_BYTES             (256UL * 1024UL)         // 可用容量低於 256KB 時不啟用 Spooler
#define SPOOL_TCP_BURST_BYTES       (32UL * 1024UL)          // 每輪主迴圈最多讀取的 TCP 位元組（保持 USB 與 HTTP 即時回應）

#define WDT_TIMEOUT_MS              30000

// P1006 韌體相關
#define P1006_SEND_FIRMWARE         1         // 若要強制略過韌體檢查與傳送，可改成 0
#if P1006_SEND_FIRMWARE
#include "p1006_fw.h"
#endif
#define P1006_SETTLE_MS             4000      // 印表機就緒或送完韌體後，首次等待時間
#define FW_PROBE_INTERVAL_MS        1000      // 初始 Device ID 查詢失敗後，每隔多久重查一次
#define FW_PROBE_MAX_TRIES          5         // 初始查詢最多重查幾次
#define FW_VERIFY_INTERVAL_MS       1000      // 韌體送完後，每隔多久重查一次 FWVER
#define FW_VERIFY_MAX_TRIES         8         // 韌體送完後最多查幾次才判定載入失敗
#define FW_MAX_RETRY                3         // 傳送失敗、查詢失敗或驗證失敗後，最多重新流程幾次
#define FW_RETRY_DELAY_MS           2000
#define FW_UPLOAD_MAX_STREAK        (FW_MAX_RETRY + 1)  // 含首次上傳的連續上限（防重列舉無限灌入）
#define FW_UPLOAD_COOLDOWN_MS       60000     // 連續上傳冷卻視窗（超過此時間自動歸零）

// Printer Class SOFT_RESET：列印工作中途失敗或手動取消後，清除印表機殘留的半份資料。
// 已實機確認 P1006 接受 0x21、端點恢復全 ESP_OK 且 FWVER:20100617 仍保留在 RAM 中，正式啟用。
// 啟用時（且 P1006_SEND_FIRMWARE=1），SOFT_RESET 後若查不到 FWVER 會自動重新載入。
#define ENABLE_PRINTER_SOFT_RESET   1

// 自癒重啟
#define SELFHEAL_MAX_RESTARTS       3         // 連續自癒重啟上限，達到後停止服務等待人工處理
#define SELFHEAL_STABLE_MS          300000    // 印表機就緒後穩定運作超過這段時間，自癒計數歸零

// 來源 IP 白名單（1 = 啟用，請同時修改下方 ALLOWED_IPS）
#define ENABLE_IP_WHITELIST         0

#if ENABLE_IP_WHITELIST
const IPAddress ALLOWED_IPS[] = {
    IPAddress(192, 168, 31, 10),
    IPAddress(192, 168, 31, 11)
};
#endif

// =====================================================
// 狀態列舉（需置於第一個函式之前，確保 Arduino 自動原型編譯正常）
// =====================================================
enum FwQueryResult {
    FW_QUERY_LOADED,
    FW_QUERY_NOT_LOADED,
    FW_QUERY_FAILED
};

enum FwState {
    FW_STATE_IDLE,
    FW_STATE_PROBE_WAIT,
    FW_STATE_SETTLE_READY,
    FW_STATE_VERIFY_WAIT
};

enum PrintJobResult {
    JOB_COMPLETED,
    JOB_IDLE_ENDED,
    JOB_FAILED
};

enum JobPhase {
    JOB_PHASE_IDLE,
    JOB_PHASE_RECEIVING,
    JOB_PHASE_SPOOL_PRINTING,
    JOB_PHASE_STREAMING,
    JOB_PHASE_AIRPRINT
};

struct SpoolUsbTxState {
    bool pending;
    size_t inflight_len;
    unsigned long start_ms;
    bool started;
};

struct PrintHistoryEntry {
    uint32_t seq;
    time_t end_epoch;
    uint32_t uptime_sec;
    uint32_t duration_ms;
    uint64_t bytes;
    uint8_t client_ip[4];
    uint8_t source_code;   // 0 = RAW, 1 = AirPrint
    const char* result;
};

#if ENABLE_NVS_HISTORY
#define NVS_HISTORY_MAGIC   0x50313037UL
#define NVS_HISTORY_VERSION 1

struct NvsHistoryRecord {
    uint32_t seq;
    int64_t end_epoch;
    uint32_t uptime_sec;
    uint32_t duration_ms;
    uint64_t bytes;
    uint8_t client_ip[4];
    uint8_t result_code;
    uint8_t source_code;   // 向下相容 v33：沿用原 reserved[0]（預設 0 = RAW）
    uint8_t reserved[2];
};

struct NvsPrintStore {
    uint32_t magic;
    uint16_t version;
    uint8_t last_job_code;
    uint8_t history_head;
    uint8_t history_count;
    uint8_t reserved[3];
    uint32_t history_seq;
    uint32_t stat_completed;
    uint32_t stat_idle_ended;
    uint32_t stat_failed;
    uint64_t stat_total_bytes;
    uint64_t stat_last_job_bytes;
    NvsHistoryRecord entries[PRINT_HISTORY_MAX];
};
#endif

// 覆寫 Arduino-ESP32 weak symbol，提供 AirPrint / IPP / JBIG1 協作執行所需堆疊（內部 DRAM）
// 必須置於所有 enum/struct 之後，避免 Arduino 自動原型插在 enum 之前
size_t getArduinoLoopTaskStackSize(void) {
    return 16384;
}

// =====================================================
// 全域物件
// =====================================================
WiFiServer printServer(TCP_PORT);

static uint8_t tcp_buf[USB_CHUNK_SIZE];

usb_host_client_handle_t client_hdl = NULL;
usb_device_handle_t dev_hdl = NULL;
usb_transfer_t* usb_tx_transfer = NULL;

uint8_t printer_ep_out = 0;
uint8_t printer_iface = 0;
uint8_t current_dev_addr = 0;

bool interface_claimed = false;
bool server_running = false;

// USB 狀態旗標
volatile uint8_t pending_new_dev_addr = 0;
volatile bool dev_gone_pending = false;
volatile bool printer_ready = false;

volatile bool transfer_done = false;
volatile bool transfer_in_flight = false;
volatile usb_transfer_status_t last_status = USB_TRANSFER_STATUS_COMPLETED;
volatile int last_actual_bytes = 0;

// 控制傳輸（EP0）用
volatile bool ctrl_done = false;
volatile usb_transfer_status_t ctrl_status = USB_TRANSFER_STATUS_COMPLETED;
volatile int ctrl_actual_bytes = 0;

// 韌體 / 就緒狀態機
FwState fw_state = FW_STATE_IDLE;
unsigned long fw_state_start_ms = 0;
uint32_t fw_state_wait_ms = 0;
uint8_t fw_probe_tries = 0;
uint8_t fw_verify_tries = 0;
unsigned long printer_ready_since_ms = 0;

uint8_t fw_retry_count = 0;
bool fw_retry_pending = false;
uint8_t fw_retry_addr = 0;
unsigned long fw_retry_start_ms = 0;

uint8_t fw_upload_streak = 0;
unsigned long last_fw_upload_ms = 0;

#if P1006_SEND_FIRMWARE || ENABLE_STATUS_SERVER
// 若已超過冷卻視窗，將連續上傳計數即時歸零，供上傳保護與 /status 共用
static void refresh_fw_upload_streak() {

    if (
        fw_upload_streak > 0 &&
        (millis() - last_fw_upload_ms) >= FW_UPLOAD_COOLDOWN_MS
    ) {
        fw_upload_streak = 0;
    }
}
#endif

// Wi-Fi 與 mDNS 狀態
unsigned long lastWifiCheck = 0;
int wifiFailCount = 0;

#if ENABLE_MDNS
static bool mdns_running = false;
#endif

#if ENABLE_NTP
static bool ntp_started = false;
#endif

#if WEB_LOGS_ACTIVE
static char* web_log_buf = NULL;
static size_t web_log_cap = 0;
static size_t web_log_head = 0;
static bool web_log_wrapped = false;
static bool web_log_in_psram = false;
#endif

static PrintHistoryEntry print_history[PRINT_HISTORY_MAX];
static uint32_t print_history_seq = 0;
static uint8_t print_history_head = 0;
static uint8_t print_history_count = 0;

#if ENABLE_PORT_STATUS_POLL
static bool port_status_valid = false;
static bool port_status_supported = true;
static uint8_t port_status_byte = 0;
static uint8_t port_status_fail_count = 0;
static unsigned long last_port_status_poll_ms = 0;
#endif

// PSRAM 列印緩衝佇列（Spooler）與進度統計
#if ENABLE_PSRAM_SPOOLER
static uint8_t* spool_buf = NULL;
static size_t spool_cap = 0;
static size_t spool_head = 0;
static size_t spool_tail = 0;
static size_t spool_used = 0;
#endif

static JobPhase job_phase = JOB_PHASE_IDLE;
static uint64_t job_rx_bytes = 0;
static uint64_t job_tx_bytes = 0;
static bool job_active = false;
static bool cancel_requested = false;

#if ENABLE_AIRPRINT
static char airprint_uuid[40] = "";
static SpoolUsbTxState ap_usb_tx = {false, 0, 0, false};
static bool ap_usb_failed = false;
static bool ap_using_spool = false;
#if ENABLE_STATUS_SERVER
static unsigned long ap_last_status_poll_ms = 0;
#endif
static unsigned long ap_last_ctrl_poll_ms = 0;
static bool ap_in_pump = false;
#endif

// 故障保護狀態：自癒重啟已達上限，停止所有 USB 傳輸與列印服務
volatile bool system_fault = false;

// 累計列印統計（獨立於 ENABLE_STATUS_SERVER，確保關閉 Port 80 且啟用 NVS 歷史時不覆寫歸零）
#if ENABLE_STATUS_SERVER || ENABLE_NVS_HISTORY
static uint32_t stat_jobs_completed = 0;
static uint32_t stat_jobs_idle_ended = 0;
static uint32_t stat_jobs_failed = 0;
static uint64_t stat_total_print_bytes = 0;
static uint64_t stat_last_job_bytes = 0;
static const char* stat_last_job_result = "NONE";
#endif

// 極簡 HTTP 狀態頁與維運診斷快取
#if ENABLE_STATUS_SERVER
WiFiServer statusServer(STATUS_HTTP_PORT);
bool status_server_running = false;
#if ENABLE_PRINTER_SOFT_RESET
static bool manual_soft_reset_requested = false;
#endif
static bool manual_reboot_requested = false;
static bool ota_reboot_requested = false;
static char status_body[2048];
static char status_html_escaped[2560];
static char history_json_buf[3584];

static char cached_fwver[32] = "unknown";
#endif

// 明確 static 前向宣告（避免跨檔案／PlatformIO 建置依賴 Arduino 自動原型）
#if ENABLE_PORT_STATUS_POLL
static bool query_printer_port_status();
static void format_port_status_str(char* out, size_t out_size);
#endif
#if ENABLE_AIRPRINT
static void start_airprint();
#endif

// =====================================================
// NTP 時間工具、PSRAM 環形日誌與列印歷史紀錄
// 注意：srv_log_println / srv_log_printf 僅於主任務呼叫，不可在 USB 回呼／中斷中呼叫
// =====================================================
static bool is_ntp_synced() {
#if ENABLE_NTP
    return time(NULL) >= 1700000000L;
#else
    return false;
#endif
}

static void format_epoch_local(time_t t, char* out, size_t out_size) {

    if (out_size == 0) {
        return;
    }
    if (t < 1700000000L) {
        snprintf(out, out_size, "unsynced");
        return;
    }
    struct tm tm_info;
    if (localtime_r(&t, &tm_info) != NULL) {
        strftime(out, out_size, "%Y-%m-%d %H:%M:%S", &tm_info);
    } else {
        snprintf(out, out_size, "unsynced");
    }
}

#if WEB_LOGS_ACTIVE
static void init_web_logs() {

    web_log_head = 0;
    web_log_wrapped = false;
    web_log_in_psram = false;

    if (psramFound() && heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM) >= WEB_LOG_PSRAM_BYTES) {
        web_log_buf = (char*)heap_caps_malloc(WEB_LOG_PSRAM_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (web_log_buf != NULL) {
            web_log_cap = WEB_LOG_PSRAM_BYTES;
            web_log_in_psram = true;
            return;
        }
    }

    web_log_buf = (char*)malloc(WEB_LOG_FALLBACK_BYTES);
    if (web_log_buf != NULL) {
        web_log_cap = WEB_LOG_FALLBACK_BYTES;
    } else {
        web_log_cap = 0;
    }
}

static void web_log_append_bytes(const char* data, size_t len) {

    if (web_log_buf == NULL || web_log_cap == 0 || data == NULL || len == 0) {
        return;
    }

    if (len >= web_log_cap) {
        data += (len - web_log_cap);
        len = web_log_cap;
        memcpy(web_log_buf, data, web_log_cap);
        web_log_head = 0;
        web_log_wrapped = true;
        return;
    }

    size_t first = web_log_cap - web_log_head;
    if (first > len) {
        first = len;
    }
    memcpy(web_log_buf + web_log_head, data, first);
    if (len > first) {
        memcpy(web_log_buf, data + first, len - first);
        web_log_wrapped = true;
    }
    web_log_head = (web_log_head + len) % web_log_cap;
    if (web_log_head == 0) {
        web_log_wrapped = true;
    }
}

static void web_log_record_line(const char* line, size_t len) {

    if (web_log_buf == NULL || web_log_cap == 0 || line == NULL) {
        return;
    }

    while (len > 0 && (line[len - 1] == '\n' || line[len - 1] == '\r')) {
        len--;
    }
    if (len == 0) {
        return;
    }

    char prefix[32];
    if (is_ntp_synced()) {
        char ts[24];
        format_epoch_local(time(NULL), ts, sizeof(ts));
        snprintf(prefix, sizeof(prefix), "[%s] ", ts);
    } else {
        uint64_t up_s = (uint64_t)(esp_timer_get_time() / 1000000ULL);
        snprintf(prefix, sizeof(prefix), "[+%06llus] ", (unsigned long long)up_s);
    }

    web_log_append_bytes(prefix, strlen(prefix));
    web_log_append_bytes(line, len);
    web_log_append_bytes("\n", 1);
}
#endif

static void srv_log_println(const char* msg) {

    if (msg == NULL) {
        return;
    }
    Serial.println(msg);
#if WEB_LOGS_ACTIVE
    web_log_record_line(msg, strlen(msg));
#endif
}

static void srv_log_printf(const char* fmt, ...) {

    char buf[256];
    va_list args;
    va_start(args, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);

    if (n <= 0) {
        return;
    }
    Serial.print(buf);
#if WEB_LOGS_ACTIVE
    size_t len = ((size_t)n >= sizeof(buf)) ? (sizeof(buf) - 1) : (size_t)n;
    web_log_record_line(buf, len);
#endif
}

#if ENABLE_NTP
static void start_ntp() {

    if (ntp_started || WiFi.status() != WL_CONNECTED) {
        return;
    }
    configTzTime(NTP_TZ_INFO, NTP_SERVER_1, NTP_SERVER_2, NTP_SERVER_3);
    ntp_started = true;
    srv_log_printf("[NTP] 已啟動背景對時（%s）。\n", NTP_TZ_LABEL);
}
#endif

#if ENABLE_NVS_HISTORY
static uint8_t job_result_to_code(const char* s) {
    if (s == NULL) return 0;
    if (strcmp(s, "COMPLETED") == 0)  return 1;
    if (strcmp(s, "IDLE_ENDED") == 0) return 2;
    if (strcmp(s, "CANCELED") == 0)   return 3;
    if (strcmp(s, "FAILED") == 0)     return 4;
    return 0;
}

static const char* job_code_to_str(uint8_t c) {
    switch (c) {
        case 1: return "COMPLETED";
        case 2: return "IDLE_ENDED";
        case 3: return "CANCELED";
        case 4: return "FAILED";
        default: return "NONE";
    }
}

static void load_print_history_nvs() {

    Preferences prefs;
    if (!prefs.begin(NVS_HISTORY_NAMESPACE, true)) {
        return;
    }

    NvsPrintStore store = {};
    size_t got = prefs.getBytes("store", &store, sizeof(store));
    prefs.end();

    if (
        got != sizeof(store) ||
        store.magic != NVS_HISTORY_MAGIC ||
        store.version != NVS_HISTORY_VERSION ||
        store.history_head >= PRINT_HISTORY_MAX ||
        store.history_count > PRINT_HISTORY_MAX
    ) {
        return;
    }

    stat_jobs_completed = store.stat_completed;
    stat_jobs_idle_ended = store.stat_idle_ended;
    stat_jobs_failed = store.stat_failed;
    stat_total_print_bytes = store.stat_total_bytes;
    stat_last_job_bytes = store.stat_last_job_bytes;
    stat_last_job_result = job_code_to_str(store.last_job_code);
    print_history_seq = store.history_seq;
    print_history_head = store.history_head;
    print_history_count = store.history_count;

    for (uint8_t i = 0; i < PRINT_HISTORY_MAX; i++) {
        const NvsHistoryRecord& r = store.entries[i];
        PrintHistoryEntry& e = print_history[i];
        e.seq = r.seq;
        e.end_epoch = (time_t)r.end_epoch;
        e.uptime_sec = r.uptime_sec;
        e.duration_ms = r.duration_ms;
        e.bytes = r.bytes;
        e.client_ip[0] = r.client_ip[0];
        e.client_ip[1] = r.client_ip[1];
        e.client_ip[2] = r.client_ip[2];
        e.client_ip[3] = r.client_ip[3];
        e.source_code = (r.source_code == 1) ? 1 : 0;
        e.result = job_code_to_str(r.result_code);
    }

    srv_log_printf(
        "[NVS] 已還原列印歷史（%u 筆，累計完成 %lu 次）。\n",
        (unsigned)print_history_count,
        (unsigned long)store.stat_completed
    );
}

static void save_print_history_nvs() {

    Preferences prefs;
    if (!prefs.begin(NVS_HISTORY_NAMESPACE, false)) {
        srv_log_println("[NVS] 開啟歷史命名空間失敗，略過儲存。");
        return;
    }

    NvsPrintStore store = {};
    store.magic = NVS_HISTORY_MAGIC;
    store.version = NVS_HISTORY_VERSION;
    store.history_head = print_history_head;
    store.history_count = print_history_count;
    store.history_seq = print_history_seq;
    store.stat_completed = stat_jobs_completed;
    store.stat_idle_ended = stat_jobs_idle_ended;
    store.stat_failed = stat_jobs_failed;
    store.stat_total_bytes = stat_total_print_bytes;
    store.stat_last_job_bytes = stat_last_job_bytes;
    store.last_job_code = job_result_to_code(stat_last_job_result);

    for (uint8_t i = 0; i < PRINT_HISTORY_MAX; i++) {
        const PrintHistoryEntry& e = print_history[i];
        NvsHistoryRecord& r = store.entries[i];
        r.seq = e.seq;
        r.end_epoch = (int64_t)e.end_epoch;
        r.uptime_sec = e.uptime_sec;
        r.duration_ms = e.duration_ms;
        r.bytes = e.bytes;
        r.client_ip[0] = e.client_ip[0];
        r.client_ip[1] = e.client_ip[1];
        r.client_ip[2] = e.client_ip[2];
        r.client_ip[3] = e.client_ip[3];
        r.result_code = job_result_to_code(e.result);
        r.source_code = (e.source_code == 1) ? 1 : 0;
    }

    size_t written = prefs.putBytes("store", &store, sizeof(store));
    prefs.end();

    if (written != sizeof(store)) {
        srv_log_println("[NVS] 列印歷史寫入不完整。");
    }
}
#endif

#if ENABLE_AIRPRINT
static void load_toner_settings_nvs() {
    Preferences prefs;
    if (!prefs.begin(NVS_CONFIG_NAMESPACE, true)) {
        return;
    }
    // 優先讀取單一原子鍵值 "toner"（bit7 = ECONOMODE, bits0..2 = DENSITY 1..5）；
    // 若不存在則退回相容舊版 "density" / "eco" 雙鍵。
    uint8_t packed = prefs.getUChar("toner", 0);
    uint8_t d = 3;
    bool eco = false;
    if (packed != 0) {
        d = packed & 0x07U;
        eco = (packed & 0x80U) != 0;
    } else {
        d = prefs.getUChar("density", 3);
        eco = prefs.getBool("eco", false);
    }
    prefs.end();
    if (d < 1 || d > 5) {
        d = 3;
    }
    airprint_density = d;
    airprint_economode = eco;
    srv_log_printf(
        "[NVS] 已載入 AirPrint 碳粉設定：DENSITY=%u, ECONOMODE=%s。\n",
        (unsigned)airprint_density,
        airprint_economode ? "ON" : "OFF"
    );
}

#if ENABLE_STATUS_SERVER
static bool save_toner_settings_nvs(uint8_t density, bool economode) {
    if (density < 1 || density > 5) {
        return false;
    }
    if (airprint_density == density && airprint_economode == economode) {
        return true;
    }
    Preferences prefs;
    if (!prefs.begin(NVS_CONFIG_NAMESPACE, false)) {
        srv_log_println("[NVS] 開啟設定命名空間失敗，無法儲存碳粉設定。");
        return false;
    }
    uint8_t packed = (uint8_t)((economode ? 0x80U : 0x00U) | (density & 0x07U));
    size_t w = prefs.putUChar("toner", packed);
    prefs.end();
    if (w == 0) {
        srv_log_println("[NVS] AirPrint 碳粉設定寫入失敗。");
        return false;
    }
    airprint_density = density;
    airprint_economode = economode;
    srv_log_printf(
        "[NVS] 已更新 AirPrint 碳粉設定：DENSITY=%u, ECONOMODE=%s。\n",
        (unsigned)airprint_density,
        airprint_economode ? "ON" : "OFF"
    );
    return true;
}
#endif
#endif

static void record_print_history(
    IPAddress client_ip,
    uint64_t bytes,
    uint32_t duration_ms,
    const char* result,
    uint8_t source_code
) {

    PrintHistoryEntry& e = print_history[print_history_head];
    print_history_seq++;
    e.seq = print_history_seq;
    e.end_epoch = is_ntp_synced() ? time(NULL) : 0;
    e.uptime_sec = (uint32_t)(esp_timer_get_time() / 1000000ULL);
    e.duration_ms = duration_ms;
    e.bytes = bytes;
    e.client_ip[0] = client_ip[0];
    e.client_ip[1] = client_ip[1];
    e.client_ip[2] = client_ip[2];
    e.client_ip[3] = client_ip[3];
    e.source_code = (source_code == 1) ? 1 : 0;
    e.result = (result != NULL) ? result : "UNKNOWN";

    print_history_head = (uint8_t)((print_history_head + 1) % PRINT_HISTORY_MAX);
    if (print_history_count < PRINT_HISTORY_MAX) {
        print_history_count++;
    }

#if ENABLE_NVS_HISTORY
    save_print_history_nvs();
#endif
}

// -----------------------------------------------------
// RTC 保留資料（軟體重啟 / 看門狗 / panic 後仍然存在）
// 上電時內容不確定，所以用 magic 驗證
// -----------------------------------------------------
#define RTC_STATE_MAGIC         0x50313036UL    // "P106"

static RTC_NOINIT_ATTR uint32_t rtc_magic;
static RTC_NOINIT_ATTR uint32_t rtc_selfheal_count;        // 連續自癒重啟次數
static RTC_NOINIT_ATTR char rtc_last_restart_reason[96];   // 前次重啟或故障原因

static void set_rtc_restart_reason(const char* why) {

    snprintf(
        rtc_last_restart_reason,
        sizeof(rtc_last_restart_reason),
        "%s",
        (why != NULL && why[0] != '\0') ? why : "unknown"
    );

    rtc_last_restart_reason[sizeof(rtc_last_restart_reason) - 1] = '\0';
}

// 只有「程式自己造成」或異常崩潰的重啟才保留 RTC 狀態；
// 上電、reset 鍵、brownout 等一律視為冷啟動並清除。
static void rtc_state_init() {

    esp_reset_reason_t reason = esp_reset_reason();

    bool crash_restart =
        reason == ESP_RST_PANIC ||
        reason == ESP_RST_INT_WDT ||
        reason == ESP_RST_TASK_WDT ||
        reason == ESP_RST_WDT;

    bool soft_restart = (reason == ESP_RST_SW) || crash_restart;

    if (!soft_restart || rtc_magic != RTC_STATE_MAGIC) {
        rtc_magic = RTC_STATE_MAGIC;
        rtc_selfheal_count = 0;
        set_rtc_restart_reason("none");
    } else if (crash_restart) {
        if (rtc_selfheal_count <= SELFHEAL_MAX_RESTARTS) {
            // Panic / WDT 不會經過 selfheal_restart()，改由開機時補計一次
            rtc_selfheal_count++;
        }
        set_rtc_restart_reason("Panic / WDT");
    }

    // 確保 RTC 字串以 NUL 結尾，避免異常記憶體內容造成讀取越界
    rtc_last_restart_reason[sizeof(rtc_last_restart_reason) - 1] = '\0';

    srv_log_printf(
        "[SYSTEM] 重啟原因：%d，自癒重啟次數：%lu，前次異常：%s\n",
        (int)reason,
        (unsigned long)rtc_selfheal_count,
        rtc_last_restart_reason
    );
}

// =====================================================
// 看門狗
// =====================================================
static bool wdt_enabled = false;

static void feed_watchdog() {

    if (wdt_enabled) {
        esp_task_wdt_reset();
    }
}

bool init_watchdog() {

    esp_task_wdt_config_t wdt_config = {};
    wdt_config.timeout_ms = WDT_TIMEOUT_MS;
    wdt_config.idle_core_mask = 0;
    wdt_config.trigger_panic = true;

    esp_err_t err = esp_task_wdt_reconfigure(&wdt_config);

    if (err == ESP_ERR_INVALID_STATE) {
        err = esp_task_wdt_init(&wdt_config);
    }

    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        srv_log_printf("[WDT] 初始化失敗：%s\n", esp_err_to_name(err));
        return false;
    }

    // 先檢查主迴圈是否已註冊，避免重複註冊
    err = esp_task_wdt_status(NULL);

    if (err == ESP_ERR_NOT_FOUND) {
        err = esp_task_wdt_add(NULL);
    }

    if (err != ESP_OK) {
        srv_log_printf("[WDT] 註冊主迴圈失敗：%s\n", esp_err_to_name(err));
        return false;
    }

    wdt_enabled = true;
    srv_log_println("[WDT] 看門狗已啟用。");
    return true;
}

// =====================================================
// Wi-Fi 初始化與重連事件
// =====================================================
static bool wifi_event_registered = false;
static volatile bool wifi_got_ip_ready = false;
static volatile bool wifi_reconnected_event = false;

static void on_wifi_event(WiFiEvent_t event) {

    if (event == ARDUINO_EVENT_WIFI_STA_GOT_IP && wifi_got_ip_ready) {
        wifi_reconnected_event = true;
    }
}

bool connect_wifi() {

    if (!wifi_event_registered) {
        WiFi.onEvent(on_wifi_event);
        wifi_event_registered = true;
    }

    WiFi.persistent(false);   // 不把 SSID/密碼寫入 flash
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    WiFi.setAutoReconnect(true);

    if (!WiFi.config(local_IP, gateway, subnet, primaryDNS, gateway)) {
        srv_log_println("[Wi-Fi] 固定 IP 設定失敗。");
        return false;
    }

    WiFi.begin(WIFI_SSID, WIFI_PASS);

    Serial.print("[Wi-Fi] 正在連線");

    unsigned long startTime = millis();

    while (WiFi.status() != WL_CONNECTED) {

        delay(500);
        Serial.print(".");

        if (millis() - startTime > 30000) {
            Serial.println();
            srv_log_println("[Wi-Fi] 連線逾時。");
            return false;
        }
    }

    Serial.println();
    IPAddress ip = WiFi.localIP();
    srv_log_printf(
        "[Wi-Fi] 連線成功，IP：%u.%u.%u.%u\n",
        (unsigned)ip[0],
        (unsigned)ip[1],
        (unsigned)ip[2],
        (unsigned)ip[3]
    );

    wifi_got_ip_ready = true;
    wifi_reconnected_event = false;
    return true;
}

// =====================================================
// TCP 列印伺服器
// =====================================================
void start_print_server() {

    if (!server_running && printer_ready) {

        printServer.begin();
        printServer.setNoDelay(true);

        server_running = true;

        srv_log_printf("[TCP] RAW Printing 已啟動，Port %d\n", TCP_PORT);
    }
}

void stop_print_server() {

    if (server_running) {

        printServer.stop();
        server_running = false;

        srv_log_println("[TCP] 列印伺服器已關閉。");
    }
}

bool is_client_allowed(WiFiClient& client) {

#if ENABLE_IP_WHITELIST

    IPAddress ip = client.remoteIP();

    for (size_t i = 0; i < sizeof(ALLOWED_IPS) / sizeof(ALLOWED_IPS[0]); i++) {
        if (ALLOWED_IPS[i] == ip) {
            return true;
        }
    }

    return false;

#else

    (void)client;
    return true;

#endif
}

#if ENABLE_AIRPRINT
static void init_airprint_uuid() {
    if (airprint_uuid[0] != '\0') {
        return;
    }
    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    snprintf(
        airprint_uuid,
        sizeof(airprint_uuid),
        "a4d1e9b2-0b6f-4c3e-9d2a-%02x%02x%02x%02x%02x%02x",
        mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]
    );
}
#endif

#if ENABLE_MDNS
// 啟動 mDNS 廣播（http://p1006.local、Port 9100 RAW 與 AirPrint _ipp._tcp）
static void start_mdns() {

    if (mdns_running || WiFi.status() != WL_CONNECTED) {
        return;
    }

    if (MDNS.begin(MDNS_HOSTNAME)) {
        mdns_running = true;
#if ENABLE_AIRPRINT
        MDNS.setInstanceName(AIRPRINT_PRINTER_NAME);
#endif
#if ENABLE_STATUS_SERVER
        MDNS.addService("http", "tcp", STATUS_HTTP_PORT);
#endif
        // 故障保護模式下僅廣播 HTTP 狀態頁供遠端診斷，不廣播已停用的列印服務
        if (!system_fault) {
            MDNS.addService("pdl-datastream", "tcp", TCP_PORT);

#if ENABLE_AIRPRINT
            init_airprint_uuid();
#if ENABLE_STATUS_SERVER
            char adminurl[96];
#if STATUS_HTTP_PORT == 80
            snprintf(adminurl, sizeof(adminurl), "http://%s.local/", MDNS_HOSTNAME);
#else
            snprintf(adminurl, sizeof(adminurl), "http://%s.local:%d/", MDNS_HOSTNAME, STATUS_HTTP_PORT);
#endif
#endif
            char product[64];
            snprintf(product, sizeof(product), "(%s)", AIRPRINT_MAKE_MODEL);

            mdns_txt_item_t ipp_txt[] = {
                {(char*)"txtvers",     (char*)"1"},
                {(char*)"qtotal",      (char*)"1"},
                {(char*)"rp",          (char*)"ipp/print"},
                {(char*)"ty",          (char*)AIRPRINT_MAKE_MODEL},
                {(char*)"product",     product},
                {(char*)"note",        (char*)""},
#if ENABLE_STATUS_SERVER
                {(char*)"adminurl",    adminurl},
#endif
                {(char*)"priority",    (char*)"50"},
                {(char*)"pdl",         (char*)"application/octet-stream,image/urf,image/pwg-raster"},
                {(char*)"URF",         (char*)"V1.4,CP1,W8,RS600,MT1,PQ3-4-5"},
                {(char*)"UUID",        airprint_uuid},
                {(char*)"Color",       (char*)"F"},
                {(char*)"Duplex",      (char*)"F"},
                {(char*)"Copies",      (char*)"F"},
                {(char*)"kind",        (char*)"document"},
                {(char*)"PaperMax",    (char*)"legal-A4"},
                {(char*)"usb_MFG",     (char*)"Hewlett-Packard"},
                {(char*)"usb_MDL",     (char*)AIRPRINT_MAKE_MODEL},
                {(char*)"air",         (char*)"none"},
                {(char*)"Transparent", (char*)"T"},
                {(char*)"Binary",      (char*)"T"},
                {(char*)"TBCP",        (char*)"F"},
                {(char*)"Scan",        (char*)"F"},
                {(char*)"Fax",         (char*)"F"},
            };

            esp_err_t ipp_err = mdns_service_add(
                AIRPRINT_PRINTER_NAME,
                "_ipp",
                "_tcp",
                AIRPRINT_IPP_PORT,
                ipp_txt,
                sizeof(ipp_txt) / sizeof(ipp_txt[0])
            );
            if (ipp_err == ESP_OK) {
                mdns_service_subtype_add_for_host(AIRPRINT_PRINTER_NAME, "_ipp", "_tcp", NULL, "_universal");
                mdns_service_subtype_add_for_host(AIRPRINT_PRINTER_NAME, "_ipp", "_tcp", NULL, "_print");
                srv_log_printf(
                    "[mDNS] 已廣播 AirPrint：_ipp._tcp（_universal / _print，Port %d）\n",
                    AIRPRINT_IPP_PORT
                );
            } else {
                srv_log_printf("[mDNS] AirPrint _ipp._tcp 註冊失敗：%s\n", esp_err_to_name(ipp_err));
            }

            esp_netif_t* sta_netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
            if (sta_netif != NULL) {
                mdns_netif_action(sta_netif, (mdns_event_actions_t)(MDNS_EVENT_ENABLE_IP4 | MDNS_EVENT_ANNOUNCE_IP4));
            }
#endif
        }

#if ENABLE_STATUS_SERVER
        if (system_fault) {
            srv_log_printf(
                "[mDNS] 故障診斷模式已啟動：http://%s.local/status（已略過列印服務廣播）\n",
                MDNS_HOSTNAME
            );
        } else {
            srv_log_printf(
                "[mDNS] 已啟動：http://%s.local/status（Port %d：%s.local）\n",
                MDNS_HOSTNAME,
                TCP_PORT,
                MDNS_HOSTNAME
            );
        }
#else
        srv_log_printf(
            "[mDNS] 已啟動：%s.local（Port %d）\n",
            MDNS_HOSTNAME,
            TCP_PORT
        );
#endif
    } else {
        srv_log_println("[mDNS] 啟動失敗，仍可透過固定 IP 連線。");
    }
}
#endif

// =====================================================
// 極簡 HTTP 狀態與控制伺服器（Port 80：GET /、GET /status、GET /status.txt、POST /cancel、/soft-reset、/reboot）
// =====================================================
#if ENABLE_STATUS_SERVER

static const char* fw_state_to_str(FwState st) {

    switch (st) {
        case FW_STATE_IDLE:         return "IDLE";
        case FW_STATE_PROBE_WAIT:   return "PROBE_WAIT";
        case FW_STATE_SETTLE_READY: return "SETTLE_READY";
        case FW_STATE_VERIFY_WAIT:  return "VERIFY_WAIT";
        default:                    return "UNKNOWN";
    }
}

// 不分大小寫檢查 str 是否以 prefix 開頭
static bool starts_with_ci(const char* str, const char* prefix) {

    size_t i = 0;
    while (prefix[i] != '\0') {
        char a = str[i];
        char b = prefix[i];
        if (a >= 'A' && a <= 'Z') {
            a = (char)(a - 'A' + 'a');
        }
        if (b >= 'A' && b <= 'Z') {
            b = (char)(b - 'A' + 'a');
        }
        if (a != b) {
            return false;
        }
        i++;
    }
    return true;
}

// 不分大小寫比對 /name、/name/、/name?...（避免誤配 /cancelled 等前綴）
static bool match_http_path_ci(const char* path, const char* name) {

    if (path[0] != '/') {
        return false;
    }

    size_t i = 0;
    while (name[i] != '\0') {
        char c = path[i + 1];
        if (c >= 'A' && c <= 'Z') {
            c = (char)(c - 'A' + 'a');
        }
        if (c != name[i]) {
            return false;
        }
        i++;
    }

    char end = path[i + 1];
    if (end == ' ' || end == '?' || end == '\0') {
        return true;
    }
    if (end == '/') {
        char next = path[i + 2];
        return (next == ' ' || next == '?' || next == '\0');
    }
    return false;
}

// 不分大小寫比對兩個字串是否完全相等（ASCII）
static bool equals_ci(const char* a, const char* b) {

    size_t i = 0;
    while (a[i] != '\0' && b[i] != '\0') {
        char ca = a[i];
        char cb = b[i];
        if (ca >= 'A' && ca <= 'Z') {
            ca = (char)(ca - 'A' + 'a');
        }
        if (cb >= 'A' && cb <= 'Z') {
            cb = (char)(cb - 'A' + 'a');
        }
        if (ca != cb) {
            return false;
        }
        i++;
    }
    return a[i] == '\0' && b[i] == '\0';
}

// 就地去除字串前後的 HTTP OWS（空白與 Tab）
static char* trim_http_ows(char* s) {

    while (*s == ' ' || *s == '\t') {
        s++;
    }
    size_t len = strlen(s);
    while (len > 0 && (s[len - 1] == ' ' || s[len - 1] == '\t')) {
        len--;
    }
    s[len] = '\0';
    return s;
}

// 檢查 Origin 標頭是否嚴格符合 ESP32 本機來源（固定 IP 或 mDNS .local[:port]）
static bool is_same_origin(const char* origin_val) {

    if (origin_val == NULL || origin_val[0] == '\0') {
        return false;
    }

    IPAddress ip = WiFi.localIP();
    char expected[80];

#if STATUS_HTTP_PORT == 80
    snprintf(
        expected,
        sizeof(expected),
        "http://%u.%u.%u.%u",
        (unsigned)ip[0],
        (unsigned)ip[1],
        (unsigned)ip[2],
        (unsigned)ip[3]
    );
    if (equals_ci(origin_val, expected)) {
        return true;
    }

    snprintf(
        expected,
        sizeof(expected),
        "http://%u.%u.%u.%u:80",
        (unsigned)ip[0],
        (unsigned)ip[1],
        (unsigned)ip[2],
        (unsigned)ip[3]
    );
    if (equals_ci(origin_val, expected)) {
        return true;
    }

#if ENABLE_MDNS
    snprintf(expected, sizeof(expected), "http://%s.local", MDNS_HOSTNAME);
    if (equals_ci(origin_val, expected)) {
        return true;
    }

    snprintf(expected, sizeof(expected), "http://%s.local:80", MDNS_HOSTNAME);
    if (equals_ci(origin_val, expected)) {
        return true;
    }
#endif

    return false;
#else
    snprintf(
        expected,
        sizeof(expected),
        "http://%u.%u.%u.%u:%d",
        (unsigned)ip[0],
        (unsigned)ip[1],
        (unsigned)ip[2],
        (unsigned)ip[3],
        STATUS_HTTP_PORT
    );
    if (equals_ci(origin_val, expected)) {
        return true;
    }

#if ENABLE_MDNS
    snprintf(
        expected,
        sizeof(expected),
        "http://%s.local:%d",
        MDNS_HOSTNAME,
        STATUS_HTTP_PORT
    );
    if (equals_ci(origin_val, expected)) {
        return true;
    }
#endif

    return false;
#endif
}

// 檢查 HTTP request target 的 query string 是否含有指定的獨立鍵值參數（如 raw=1、download=1）
static bool has_query_param(const char* path, const char* kv) {

    const char* q = NULL;
    const char* p = path;
    while (*p != '\0' && *p != ' ') {
        if (*p == '?') {
            q = p + 1;
            break;
        }
        p++;
    }
    if (q == NULL) {
        return false;
    }

    size_t kv_len = strlen(kv);
    while (*q != '\0' && *q != ' ') {
        const char* seg = q;
        while (*q != '\0' && *q != ' ' && *q != '&') {
            q++;
        }
        if ((size_t)(q - seg) == kv_len && strncmp(seg, kv, kv_len) == 0) {
            return true;
        }
        if (*q == '&') {
            q++;
        }
    }
    return false;
}

// 分段寫出 HTTP 回應內容；緩衝滿時同步餵狗並以非阻塞方式處理 USB 事件
static bool status_resp_deadline_active = false;
static unsigned long status_resp_deadline_ms = 0;

static bool write_all_client(
    WiFiClient& client,
    const uint8_t* data,
    size_t len,
    uint32_t timeout_ms
) {

    unsigned long now_ms = millis();
    if (!status_resp_deadline_active) {
        // 整份 HTTP 回應共用總時限：列印期間壓縮至 600 ms，避免慢速客戶端拖慢協作列印迴圈
        status_resp_deadline_ms = now_ms + (job_active ? 600UL : 3000UL);
        status_resp_deadline_active = true;
    }

    size_t written_total = 0;
    unsigned long start_ms = now_ms;

    while (written_total < len) {
        if ((long)(millis() - status_resp_deadline_ms) >= 0) {
            return false;
        }
        size_t n = client.write(data + written_total, len - written_total);
        if (n > 0) {
            written_total += n;
            start_ms = millis();
            continue;
        }

        if (!client.connected()) {
            return false;
        }
        if ((millis() - start_ms) >= timeout_ms) {
            return false;
        }

        feed_watchdog();
        if (client_hdl != NULL) {
            usb_host_client_handle_events(client_hdl, 0);
        }
        delay(1);
    }

    return true;
}

// HTML 文字跳脫（固定緩衝、確保 NUL 結尾）
static size_t escape_html_text(const char* src, char* dst, size_t dst_size) {

    if (dst_size == 0) {
        return 0;
    }

    size_t out = 0;
    while (*src != '\0') {
        const char* rep = NULL;
        size_t rep_len = 0;
        switch (*src) {
            case '&':  rep = "&amp;";  rep_len = 5; break;
            case '<':  rep = "&lt;";   rep_len = 4; break;
            case '>':  rep = "&gt;";   rep_len = 4; break;
            case '"':  rep = "&quot;"; rep_len = 6; break;
            case '\'': rep = "&#39;";  rep_len = 5; break;
            default:   break;
        }

        if (rep != NULL) {
            if (out + rep_len >= dst_size) {
                break;
            }
            memcpy(dst + out, rep, rep_len);
            out += rep_len;
        } else {
            if (out + 1 >= dst_size) {
                break;
            }
            dst[out++] = *src;
        }
        src++;
    }

    dst[out] = '\0';
    return out;
}

static void send_http_text(
    WiFiClient& client,
    const char* status_line,
    const char* extra_headers,
    const char* body
) {

    size_t body_len = (body != NULL) ? strlen(body) : 0;
    char hdr[256];
    int hdr_len = snprintf(
        hdr,
        sizeof(hdr),
        "HTTP/1.1 %s\r\n"
        "Content-Type: text/plain; charset=utf-8\r\n"
        "Cache-Control: no-store\r\n"
        "X-Content-Type-Options: nosniff\r\n"
        "%s"
        "Content-Length: %u\r\n"
        "Connection: close\r\n\r\n",
        status_line,
        (extra_headers != NULL) ? extra_headers : "",
        (unsigned)body_len
    );

    if (hdr_len > 0) {
        if ((size_t)hdr_len >= sizeof(hdr)) {
            hdr_len = (int)sizeof(hdr) - 1;
        }
        if (!write_all_client(client, (const uint8_t*)hdr, (size_t)hdr_len, STATUS_HTTP_TIMEOUT_MS)) {
            return;
        }
    }
    if (body_len > 0) {
        write_all_client(client, (const uint8_t*)body, body_len, STATUS_HTTP_TIMEOUT_MS);
    }
}

static const char* sys_state_badge_class(const char* sys_state) {

    if (strcmp(sys_state, "READY") == 0) {
        return "badge ok";
    }
    if (strcmp(sys_state, "PRINTING_BUSY") == 0) {
        return "badge busy";
    }
    if (strcmp(sys_state, "FAULT") == 0) {
        return "badge fault";
    }
    return "badge warn";
}

static const char* job_phase_to_str(JobPhase ph) {

    switch (ph) {
        case JOB_PHASE_RECEIVING:      return "RECEIVING";
        case JOB_PHASE_SPOOL_PRINTING: return "SPOOL_PRINTING";
        case JOB_PHASE_STREAMING:      return "STREAMING";
        case JOB_PHASE_AIRPRINT:       return "AIRPRINT";
        case JOB_PHASE_IDLE:
        default:                       return "IDLE";
    }
}
// 格式化純文字狀態內容至 status_body，供 /status.txt 與 HTML 狀態頁共用
static int format_status_body(const char** out_sys_state) {

    // 查詢前先套用冷卻期檢查，避免狀態頁顯示已過期的 streak 數值
    refresh_fw_upload_streak();

    uint64_t up_sec = (uint64_t)(esp_timer_get_time() / 1000000ULL);
    uint32_t up_days = (uint32_t)(up_sec / 86400ULL);
    uint32_t up_hours = (uint32_t)((up_sec % 86400ULL) / 3600ULL);
    uint32_t up_mins = (uint32_t)((up_sec % 3600ULL) / 60ULL);
    uint32_t up_secs = (uint32_t)(up_sec % 60ULL);

    const char* sys_state = "WAITING_PRINTER";
    if (system_fault) {
        sys_state = "FAULT";
    } else if (job_active) {
        sys_state = "PRINTING_BUSY";
    } else if (printer_ready) {
        sys_state = "READY";
    } else if (fw_state != FW_STATE_IDLE) {
        sys_state = "INIT_FW";
    }

    if (out_sys_state != NULL) {
        *out_sys_state = sys_state;
    }

    char spool_desc[40];
    size_t queued_bytes = 0;
#if ENABLE_PSRAM_SPOOLER
    if (spool_buf != NULL && spool_cap >= USB_CHUNK_SIZE) {
        snprintf(spool_desc, sizeof(spool_desc), "PSRAM (%u KB)", (unsigned)(spool_cap / 1024U));
        queued_bytes = spool_used;
    } else {
        snprintf(spool_desc, sizeof(spool_desc), "direct (no PSRAM)");
    }
#else
    snprintf(spool_desc, sizeof(spool_desc), "direct (disabled)");
#endif

    unsigned job_pct = 0;
#if ENABLE_AIRPRINT
    if (job_phase == JOB_PHASE_AIRPRINT) {
        int ap_pct = airprint_server_active_line_pct();
        if (ap_pct > 0) {
            job_pct = (ap_pct > 100) ? 100U : (unsigned)ap_pct;
        }
    } else
#endif
    if (job_rx_bytes > 0) {
        job_pct = (unsigned)((job_tx_bytes * 100ULL) / job_rx_bytes);
        if (job_pct > 100U) {
            job_pct = 100U;
        }
    }

    char airprint_desc[48];
#if ENABLE_AIRPRINT
    if (airprint_server_is_running()) {
        snprintf(airprint_desc, sizeof(airprint_desc), "listening (clients=%lu)", (unsigned long)airprint_server_active_clients());
    } else {
        snprintf(airprint_desc, sizeof(airprint_desc), "stopped");
    }
#else
    snprintf(airprint_desc, sizeof(airprint_desc), "disabled");
#endif

    char job_source_desc[32];
#if ENABLE_AIRPRINT
    if (job_phase == JOB_PHASE_AIRPRINT) {
        int ap_pg = airprint_server_active_page();
        if (ap_pg > 0) {
            snprintf(job_source_desc, sizeof(job_source_desc), "AirPrint (p.%d)", ap_pg);
        } else {
            snprintf(job_source_desc, sizeof(job_source_desc), "AirPrint");
        }
    } else
#endif
    if (job_active) {
        snprintf(job_source_desc, sizeof(job_source_desc), "RAW-9100");
    } else {
        snprintf(job_source_desc, sizeof(job_source_desc), "none");
    }

    char mdns_desc[64];
#if ENABLE_MDNS
    snprintf(mdns_desc, sizeof(mdns_desc), "%s.local (%s)", MDNS_HOSTNAME, mdns_running ? "active" : "inactive");
#else
    snprintf(mdns_desc, sizeof(mdns_desc), "disabled");
#endif

    char ntp_desc[40];
#if ENABLE_NTP
    if (is_ntp_synced()) {
        char ts[24];
        format_epoch_local(time(NULL), ts, sizeof(ts));
        snprintf(ntp_desc, sizeof(ntp_desc), "%s (%s)", ts, NTP_TZ_LABEL);
    } else {
        snprintf(ntp_desc, sizeof(ntp_desc), "unsynced");
    }
#else
    snprintf(ntp_desc, sizeof(ntp_desc), "disabled");
#endif

    char port_st_desc[32];
#if ENABLE_PORT_STATUS_POLL
    format_port_status_str(port_st_desc, sizeof(port_st_desc));
#else
    snprintf(port_st_desc, sizeof(port_st_desc), "disabled");
#endif

    char log_desc[32];
#if WEB_LOGS_ACTIVE
    if (web_log_buf != NULL && web_log_cap > 0) {
        snprintf(
            log_desc,
            sizeof(log_desc),
            "%u KB (%s)",
            (unsigned)(web_log_cap / 1024U),
            web_log_in_psram ? "PSRAM" : "DRAM"
        );
    } else {
        snprintf(log_desc, sizeof(log_desc), "unavailable");
    }
#else
    snprintf(log_desc, sizeof(log_desc), "disabled");
#endif

    IPAddress ip = WiFi.localIP();

    int body_len = snprintf(
        status_body,
        sizeof(status_body),
        "ESP32-S3 HP LaserJet P1006 Print Server (v45)\n"
        "---------------------------------------------\n"
        "state            : %s\n"
        "uptime           : %lud %02luh %02lum %02lus (%llu s)\n"
        "reset_reason     : %d\n"
        "selfheal_count   : %lu / %d\n"
        "last_restart     : %s\n"
        "\n"
        "[Printer / USB]\n"
        "usb_connected    : %s (addr=%u)\n"
        "printer_ready    : %s\n"
        "port_status      : %s\n"
        "port_9100        : %s\n"
        "airprint_631     : %s\n"
#if ENABLE_AIRPRINT
        "airprint_toner   : D%u / ECO=%s (Normal)\n"
#endif
        "cancel_pending   : %s\n"
        "spool_mode       : %s\n"
        "usb_chunk        : %u bytes\n"
        "fw_state         : %s (retry=%u/%d, streak=%u/%d)\n"
        "fwver            : %s\n"
        "reset_toggle_api : yes\n"
        "\n"
        "[Print Jobs]\n"
        "job_phase        : %s\n"
        "job_source       : %s\n"
        "job_progress     : %u%% (tx=%llu, rx=%llu, queued=%u)\n"
        "completed        : %lu\n"
        "idle_ended       : %lu\n"
        "failed           : %lu\n"
        "total_bytes      : %llu\n"
        "last_job         : %s (%llu bytes)\n"
        "\n"
        "[Network / System]\n"
        "ip               : %u.%u.%u.%u\n"
        "mdns             : %s\n"
        "ntp_time         : %s\n"
        "web_log          : %s\n"
        "nvs_history      : %s\n"
        "wifi_rssi        : %d dBm\n"
        "wifi_fail_count  : %d\n"
        "free_heap        : %lu bytes (min=%lu)\n"
        "free_psram       : %lu bytes\n"
        "loop_stack_min   : %u bytes\n",
        sys_state,
        (unsigned long)up_days,
        (unsigned long)up_hours,
        (unsigned long)up_mins,
        (unsigned long)up_secs,
        (unsigned long long)up_sec,
        (int)esp_reset_reason(),
        (unsigned long)rtc_selfheal_count,
        SELFHEAL_MAX_RESTARTS,
        rtc_last_restart_reason,
        (dev_hdl != NULL) ? "yes" : "no",
        (unsigned)current_dev_addr,
        printer_ready ? "yes" : "no",
        port_st_desc,
        server_running ? "listening" : "stopped",
        airprint_desc,
#if ENABLE_AIRPRINT
        (unsigned)airprint_density,
        airprint_economode ? "ON" : "OFF",
#endif
        cancel_requested ? "yes" : "no",
        spool_desc,
        (unsigned)USB_CHUNK_SIZE,
        fw_state_to_str(fw_state),
        (unsigned)fw_retry_count,
        FW_MAX_RETRY,
        (unsigned)fw_upload_streak,
        FW_UPLOAD_MAX_STREAK,
        cached_fwver,
        job_phase_to_str(job_phase),
        job_source_desc,
        job_pct,
        (unsigned long long)job_tx_bytes,
        (unsigned long long)job_rx_bytes,
        (unsigned)queued_bytes,
        (unsigned long)stat_jobs_completed,
        (unsigned long)stat_jobs_idle_ended,
        (unsigned long)stat_jobs_failed,
        (unsigned long long)stat_total_print_bytes,
        stat_last_job_result,
        (unsigned long long)stat_last_job_bytes,
        (unsigned)ip[0],
        (unsigned)ip[1],
        (unsigned)ip[2],
        (unsigned)ip[3],
        mdns_desc,
        ntp_desc,
        log_desc,
#if ENABLE_NVS_HISTORY
        "enabled",
#else
        "disabled",
#endif
        (int)WiFi.RSSI(),
        wifiFailCount,
        (unsigned long)ESP.getFreeHeap(),
        (unsigned long)ESP.getMinFreeHeap(),
        (unsigned long)ESP.getFreePsram(),
        (unsigned)uxTaskGetStackHighWaterMark(NULL)
    );

    if (body_len < 0) {
        status_body[0] = '\0';
        return 0;
    }
    if ((size_t)body_len >= sizeof(status_body)) {
        body_len = (int)sizeof(status_body) - 1;
    }
    return body_len;
}

// 送出 PSRAM 環形系統日誌（GET /logs 或 GET /logs?download=1，text/plain，零額外記憶體配置）
static void send_http_logs(WiFiClient& client, bool as_download) {

#if !WEB_LOGS_ACTIVE
    (void)as_download;
    send_http_text(client, "404 Not Found", NULL, "Web logs disabled\n");
    return;
#else
    if (web_log_buf == NULL || web_log_cap == 0) {
        send_http_text(client, "200 OK", NULL, "(log buffer unavailable)\n");
        return;
    }

    const char* seg1 = NULL;
    size_t seg1_len = 0;
    const char* seg2 = NULL;
    size_t seg2_len = 0;

    if (!web_log_wrapped) {
        seg1 = web_log_buf;
        seg1_len = web_log_head;
    } else {
        size_t tail_start = web_log_head;
        bool found_nl = false;
        for (size_t i = web_log_head; i < web_log_cap; i++) {
            if (web_log_buf[i] == '\n') {
                tail_start = i + 1;
                found_nl = true;
                break;
            }
        }
        if (found_nl) {
            if (tail_start < web_log_cap) {
                seg1 = web_log_buf + tail_start;
                seg1_len = web_log_cap - tail_start;
            }
            if (web_log_head > 0) {
                seg2 = web_log_buf;
                seg2_len = web_log_head;
            }
        } else if (web_log_head > 0) {
            // 尾端折返處未見換行：改從開頭略過跨界殘缺的半行再輸出，避免 /logs 首行斷裂
            size_t head_start = 0;
            for (size_t i = 0; i < web_log_head; i++) {
                if (web_log_buf[i] == '\n') {
                    head_start = i + 1;
                    break;
                }
            }
            if (head_start < web_log_head) {
                seg2 = web_log_buf + head_start;
                seg2_len = web_log_head - head_start;
            }
        }
    }

    size_t total_len = seg1_len + seg2_len;
    if (total_len == 0) {
        send_http_text(
            client,
            "200 OK",
            as_download ? "Content-Disposition: attachment; filename=\"p1006.log\"\r\n" : NULL,
            "(no logs yet)\n"
        );
        return;
    }

    char hdr[320];
    int hdr_len = snprintf(
        hdr,
        sizeof(hdr),
        "HTTP/1.1 200 OK\r\n"
        "Content-Type: text/plain; charset=utf-8\r\n"
        "Cache-Control: no-store\r\n"
        "X-Content-Type-Options: nosniff\r\n"
        "%s"
        "Content-Length: %u\r\n"
        "Connection: close\r\n\r\n",
        as_download ? "Content-Disposition: attachment; filename=\"p1006.log\"\r\n" : "",
        (unsigned)total_len
    );
    if (hdr_len > 0) {
        if ((size_t)hdr_len >= sizeof(hdr)) {
            hdr_len = (int)sizeof(hdr) - 1;
        }
        if (!write_all_client(client, (const uint8_t*)hdr, (size_t)hdr_len, STATUS_HTTP_TIMEOUT_MS)) {
            return;
        }
    }
    if (seg1_len > 0) {
        if (!write_all_client(client, (const uint8_t*)seg1, seg1_len, STATUS_HTTP_TIMEOUT_MS)) {
            return;
        }
    }
    if (seg2_len > 0) {
        write_all_client(client, (const uint8_t*)seg2, seg2_len, STATUS_HTTP_TIMEOUT_MS);
    }
#endif
}

#if ENABLE_AIRPRINT
// 送出目前 AirPrint 碳粉設定（GET /toner.json）
static void send_http_toner_json(WiFiClient& client) {
    char body[64];
    int len = snprintf(
        body,
        sizeof(body),
        "{\"density\":%u,\"economode\":%s}",
        (unsigned)airprint_density,
        airprint_economode ? "true" : "false"
    );
    if (len < 0) {
        len = 0;
    } else if ((size_t)len >= sizeof(body)) {
        len = (int)sizeof(body) - 1;
    }
    char hdr[256];
    int hdr_len = snprintf(
        hdr,
        sizeof(hdr),
        "HTTP/1.1 200 OK\r\n"
        "Content-Type: application/json; charset=utf-8\r\n"
        "Cache-Control: no-store\r\n"
        "X-Content-Type-Options: nosniff\r\n"
        "Content-Length: %d\r\n"
        "Connection: close\r\n\r\n",
        len
    );
    if (hdr_len > 0 && (size_t)hdr_len < sizeof(hdr)) {
        if (write_all_client(client, (const uint8_t*)hdr, (size_t)hdr_len, STATUS_HTTP_TIMEOUT_MS) && len > 0) {
            write_all_client(client, (const uint8_t*)body, (size_t)len, STATUS_HTTP_TIMEOUT_MS);
        }
    }
}
#endif

// 送出最近列印歷史紀錄（GET /history.json，最新在前）
static void send_http_history_json(WiFiClient& client) {

    size_t pos = 0;
    history_json_buf[pos++] = '[';

    for (uint8_t i = 0; i < print_history_count; i++) {
        uint8_t idx = (uint8_t)((print_history_head + PRINT_HISTORY_MAX - 1 - i) % PRINT_HISTORY_MAX);
        const PrintHistoryEntry& e = print_history[idx];

        char time_str[24];
        if (e.end_epoch >= 1700000000L) {
            format_epoch_local(e.end_epoch, time_str, sizeof(time_str));
        } else {
            snprintf(time_str, sizeof(time_str), "up %lus", (unsigned long)e.uptime_sec);
        }

        size_t rem = sizeof(history_json_buf) - pos;
        if (rem <= 2) {
            break;
        }

        int n = snprintf(
            history_json_buf + pos,
            rem - 1,
            "%s{\"seq\":%lu,\"time\":\"%s\",\"src\":\"%s\",\"ip\":\"%u.%u.%u.%u\",\"bytes\":%llu,\"ms\":%lu,\"result\":\"%s\"}",
            (i > 0) ? "," : "",
            (unsigned long)e.seq,
            time_str,
            (e.source_code == 1) ? "AirPrint" : "RAW",
            (unsigned)e.client_ip[0],
            (unsigned)e.client_ip[1],
            (unsigned)e.client_ip[2],
            (unsigned)e.client_ip[3],
            (unsigned long long)e.bytes,
            (unsigned long)e.duration_ms,
            e.result
        );
        if (n <= 0 || (size_t)n >= rem - 1) {
            break;
        }
        pos += (size_t)n;
    }

    history_json_buf[pos++] = ']';
    history_json_buf[pos] = '\0';

    char hdr[256];
    int hdr_len = snprintf(
        hdr,
        sizeof(hdr),
        "HTTP/1.1 200 OK\r\n"
        "Content-Type: application/json; charset=utf-8\r\n"
        "Cache-Control: no-store\r\n"
        "X-Content-Type-Options: nosniff\r\n"
        "Content-Length: %u\r\n"
        "Connection: close\r\n\r\n",
        (unsigned)pos
    );
    if (hdr_len > 0) {
        if ((size_t)hdr_len >= sizeof(hdr)) {
            hdr_len = (int)sizeof(hdr) - 1;
        }
        if (!write_all_client(client, (const uint8_t*)hdr, (size_t)hdr_len, STATUS_HTTP_TIMEOUT_MS)) {
            return;
        }
    }
    write_all_client(client, (const uint8_t*)history_json_buf, pos, STATUS_HTTP_TIMEOUT_MS);
}

// 處理網頁 OTA 韌體串流上傳（POST /ota，raw .bin，須提供正確 Content-Length）
#if ENABLE_WEB_OTA
// 早期拒絕 OTA 請求前先短暫排空少量已抵達的 body（不動用 tcp_buf），
// 降低直接關閉 socket 觸發 TCP RST 導致瀏覽器收不到 HTTP 錯誤內容的機率。
static void drain_client_limited(WiFiClient& client, size_t max_bytes, uint32_t timeout_ms) {

    size_t drained = 0;
    unsigned long start_ms = millis();
    uint8_t sink[256];

    while (drained < max_bytes && (millis() - start_ms) < timeout_ms) {
        int avail = client.available();
        if (avail <= 0) {
            if (!client.connected()) {
                break;
            }
            feed_watchdog();
            if (client_hdl != NULL) {
                usb_host_client_handle_events(client_hdl, 0);
            }
            delay(1);
            continue;
        }

        size_t want = (size_t)avail;
        if (want > sizeof(sink)) {
            want = sizeof(sink);
        }
        if (want > (max_bytes - drained)) {
            want = max_bytes - drained;
        }
        int n = client.read(sink, want);
        if (n <= 0) {
            break;
        }
        drained += (size_t)n;
    }
}

static void restore_print_services_after_ota(
    bool should_restore_print_server
#if ENABLE_AIRPRINT
    , bool should_restore_airprint
#endif
) {
    if (should_restore_print_server && !system_fault && printer_ready) {
        start_print_server();
    }
#if ENABLE_AIRPRINT
    if (should_restore_airprint && !system_fault && WiFi.status() == WL_CONNECTED) {
        start_airprint();
    }
#endif
}

static void handle_ota_upload(WiFiClient& client, size_t content_length, bool expect_100_continue) {

    if (job_active || transfer_in_flight || ota_reboot_requested || manual_reboot_requested) {
        drain_client_limited(client, (content_length < 4096) ? content_length : 4096, 50);
        send_http_text(
            client,
            "409 Conflict",
            NULL,
            "Print job is active; cancel job first\n"
        );
        return;
    }

    if (content_length < OTA_MIN_BYTES) {
        drain_client_limited(client, (content_length < 4096) ? content_length : 4096, 50);
        send_http_text(
            client,
            "400 Bad Request",
            NULL,
            "Firmware image too small\n"
        );
        return;
    }

    if (content_length > OTA_MAX_BYTES) {
        drain_client_limited(client, 4096, 50);
        send_http_text(
            client,
            "413 Payload Too Large",
            NULL,
            "Firmware image exceeds 3MB limit\n"
        );
        return;
    }

    // 暫停 Port 9100 與 AirPrint Port 631 列印服務，確保 OTA 寫入期間無其他連線干擾
    bool should_restore_print_server = server_running;
    stop_print_server();
#if ENABLE_AIRPRINT
    bool should_restore_airprint = airprint_server_is_running();
    airprint_server_stop();
#endif

    auto restore_services = [&]() {
        restore_print_services_after_ota(
            should_restore_print_server
#if ENABLE_AIRPRINT
            , should_restore_airprint
#endif
        );
    };

    if (expect_100_continue) {
        static const char CONT_HDR[] = "HTTP/1.1 100 Continue\r\n\r\n";
        if (!write_all_client(client, (const uint8_t*)CONT_HDR, sizeof(CONT_HDR) - 1, STATUS_HTTP_TIMEOUT_MS)) {
            restore_services();
            return;
        }
    }

    srv_log_printf("[OTA] 開始接收韌體更新（%u bytes）...\n", (unsigned)content_length);

    // 先讀取第一塊並檢查 ESP32 映像魔數（0xE9），避免誤傳非韌體檔動到 Flash
    const size_t ota_chunk_max = 4096;
    size_t first_want = (content_length < ota_chunk_max) ? content_length : ota_chunk_max;
    size_t first_got = 0;
    unsigned long last_rx_ms = millis();

    while (first_got == 0) {
        feed_watchdog();
        if (client_hdl != NULL) {
            usb_host_client_handle_events(client_hdl, 0);
        }

        int avail = client.available();
        if (avail > 0) {
            size_t to_read = ((size_t)avail < first_want) ? (size_t)avail : first_want;
            int n = client.read(tcp_buf, to_read);
            if (n > 0) {
                first_got = (size_t)n;
                last_rx_ms = millis();
                break;
            }
        }

        if (!client.connected()) {
            srv_log_println("[OTA] 連線提前中斷（尚未收到資料）。");
            restore_services();
            send_http_text(client, "400 Bad Request", NULL, "Upload aborted\n");
            return;
        }

        if ((millis() - last_rx_ms) >= OTA_IO_TIMEOUT_MS) {
            srv_log_println("[OTA] 等待首塊資料逾時。");
            restore_services();
            send_http_text(client, "408 Request Timeout", NULL, "Upload timeout\n");
            return;
        }

        delay(1);
    }

    if (tcp_buf[0] != 0xE9) {
        srv_log_printf("[OTA] 韌體檔頭魔數錯誤（0x%02X，應為 0xE9）。\n", (unsigned)tcp_buf[0]);
        size_t rem_bad = (content_length > first_got) ? (content_length - first_got) : 0;
        drain_client_limited(client, (rem_bad < 4096) ? rem_bad : 4096, 50);
        restore_services();
        send_http_text(
            client,
            "400 Bad Request",
            NULL,
            "Invalid ESP32 firmware image (bad magic byte)\n"
        );
        return;
    }

    feed_watchdog();
    if (!Update.begin(content_length, U_FLASH)) {
        const char* err_str = Update.errorString();
        srv_log_printf("[OTA] Update.begin 失敗：%s\n", (err_str != NULL) ? err_str : "unknown");
        restore_services();
        char msg[128];
        snprintf(msg, sizeof(msg), "OTA begin failed: %s\n", (err_str != NULL) ? err_str : "unknown");
        send_http_text(client, "500 Internal Server Error", NULL, msg);
        return;
    }
    feed_watchdog();

    if (Update.write(tcp_buf, first_got) != first_got) {
        const char* err_str = Update.errorString();
        srv_log_printf("[OTA] 首塊寫入失敗：%s\n", (err_str != NULL) ? err_str : "unknown");
        Update.abort();
        restore_services();
        char msg[128];
        snprintf(msg, sizeof(msg), "OTA write failed: %s\n", (err_str != NULL) ? err_str : "unknown");
        send_http_text(client, "500 Internal Server Error", NULL, msg);
        return;
    }

    size_t received = first_got;
    last_rx_ms = millis();

    while (received < content_length) {
        feed_watchdog();
        if (client_hdl != NULL) {
            usb_host_client_handle_events(client_hdl, 0);
        }

        int avail = client.available();
        if (avail > 0) {
            size_t rem = content_length - received;
            size_t to_read = (size_t)avail;
            if (to_read > rem) {
                to_read = rem;
            }
            if (to_read > ota_chunk_max) {
                to_read = ota_chunk_max;
            }

            int n = client.read(tcp_buf, to_read);
            if (n > 0) {
                size_t got = (size_t)n;
                if (Update.write(tcp_buf, got) != got) {
                    const char* err_str = Update.errorString();
                    srv_log_printf("[OTA] 寫入失敗（已收 %u/%u）：%s\n",
                        (unsigned)received,
                        (unsigned)content_length,
                        (err_str != NULL) ? err_str : "unknown"
                    );
                    Update.abort();
                    restore_services();
                    char msg[128];
                    snprintf(msg, sizeof(msg), "OTA write failed: %s\n", (err_str != NULL) ? err_str : "unknown");
                    send_http_text(client, "500 Internal Server Error", NULL, msg);
                    return;
                }
                received += got;
                last_rx_ms = millis();
                continue;
            }
        }

        if (!client.connected()) {
            srv_log_printf("[OTA] 連線中斷（僅收到 %u/%u bytes）。\n", (unsigned)received, (unsigned)content_length);
            Update.abort();
            restore_services();
            send_http_text(client, "400 Bad Request", NULL, "Upload interrupted before completion\n");
            return;
        }

        if ((millis() - last_rx_ms) >= OTA_IO_TIMEOUT_MS) {
            srv_log_printf("[OTA] 接收逾時（已收 %u/%u bytes）。\n", (unsigned)received, (unsigned)content_length);
            Update.abort();
            restore_services();
            send_http_text(client, "408 Request Timeout", NULL, "Upload timeout\n");
            return;
        }

        delay(1);
    }

    feed_watchdog();
    bool end_ok = Update.end(false) && Update.isFinished();
    if (!end_ok) {
        const char* err_str = Update.errorString();
        srv_log_printf("[OTA] 驗證收尾失敗：%s\n", (err_str != NULL) ? err_str : "unknown");
        Update.abort();
        restore_services();
        char msg[128];
        snprintf(msg, sizeof(msg), "OTA finalize failed: %s\n", (err_str != NULL) ? err_str : "unknown");
        send_http_text(client, "500 Internal Server Error", NULL, msg);
        return;
    }

    srv_log_printf("[OTA] 韌體更新成功（%u bytes），即將重新啟動...\n", (unsigned)received);
    ota_reboot_requested = true;
    send_http_text(client, "200 OK", NULL, "OTA update successful. Rebooting...\n");
}
#endif

// 送出互動式 HTML 狀態與控制頁面（常數區塊存於 flash，零動態字串配置）
static void send_http_html_status(
    WiFiClient& client,
    const char* sys_state,
    const char* plain_status
) {

    static const char HTML_PART1[] = R"HTML(<!DOCTYPE html>
<html lang="zh-Hant">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<link rel="icon" href="data:,">
<title>HP LaserJet P1006 列印伺服器</title>
<style>
*{box-sizing:border-box}
body{margin:0;padding:16px;font-family:-apple-system,BlinkMacSystemFont,"Segoe UI","Noto Sans TC",sans-serif;background:#f4f6f8;color:#1f2937}
.card{max-width:740px;margin:0 auto 14px;background:#fff;border:1px solid #e5e7eb;border-radius:12px;padding:18px;box-shadow:0 1px 3px rgba(0,0,0,.06)}
.hdr{display:flex;align-items:center;justify-content:space-between;gap:12px;flex-wrap:wrap;margin-bottom:14px}
h1{margin:0;font-size:18px;line-height:1.3}
h2{margin:0 0 10px;font-size:15px;color:#111827}
.badge{display:inline-block;padding:4px 10px;border-radius:999px;font-size:12px;font-weight:700;letter-spacing:.3px}
.ok{background:#dcfce7;color:#166534}
.busy{background:#dbeafe;color:#1e40af}
.fault{background:#fee2e2;color:#991b1b}
.warn{background:#fef3c7;color:#92400e}
.actions{display:flex;align-items:center;gap:10px;flex-wrap:wrap;margin-bottom:10px}
.actions-sub{display:flex;align-items:center;gap:10px;flex-wrap:wrap;margin-bottom:12px}
button{padding:9px 15px;border:1px solid transparent;border-radius:8px;font-size:14px;font-weight:600;cursor:pointer}
button:disabled{opacity:.6;cursor:not-allowed}
.btn-cancel{background:#dc2626;color:#fff}
.btn-cancel:hover:not(:disabled){background:#b91c1c}
.btn-refresh{background:#f3f4f6;color:#111827;border-color:#d1d5db}
.btn-refresh:hover:not(:disabled){background:#e5e7eb}
.btn-soft{background:#fef3c7;color:#92400e;border-color:#fcd34d;font-size:13px;padding:7px 13px}
.btn-soft:hover:not(:disabled){background:#fde68a}
.btn-reboot{background:#fff;color:#374151;border-color:#d1d5db;font-size:13px;padding:7px 13px}
.btn-reboot:hover:not(:disabled){background:#f3f4f6}
.btn-ota{background:#2563eb;color:#fff;font-size:13px;padding:8px 14px}
.btn-ota:hover:not(:disabled){background:#1d4ed8}
.auto{display:inline-flex;align-items:center;gap:6px;font-size:13px;color:#374151;cursor:pointer;user-select:none}
.prog{display:none;margin-bottom:12px;padding:10px 12px;background:#eff6ff;border:1px solid #bfdbfe;border-radius:8px}
.prog.show{display:block}
.prog-hdr{display:flex;justify-content:space-between;align-items:center;font-size:13px;font-weight:600;color:#1e40af;margin-bottom:6px;gap:8px}
.pbar{width:100%;height:10px;background:#dbeafe;border-radius:999px;overflow:hidden}
.pfill{height:100%;width:0%;background:#2563eb;transition:width .25s ease}
.pbytes{margin-top:6px;font-size:12px;color:#1e3a8a}
.tok{display:flex;align-items:center;gap:8px;flex-wrap:wrap;margin-bottom:12px;font-size:13px}
.tok input{flex:1;min-width:180px;padding:7px 10px;border:1px solid #d1d5db;border-radius:6px;font-size:13px}
.msg{display:none;margin-bottom:12px;padding:10px 12px;border-radius:8px;font-size:13px;line-height:1.5;border:1px solid transparent}
.msg.show{display:block}
.msg.info{background:#eff6ff;color:#1e40af;border-color:#bfdbfe}
.msg.success{background:#f0fdf4;color:#166534;border-color:#bbf7d0}
.msg.error{background:#fef2f2;color:#991b1b;border-color:#fecaca}
.hw-alert{display:none;margin-bottom:12px;padding:10px 12px;border-radius:8px;font-size:13px;font-weight:600;line-height:1.5;background:#fef2f2;color:#991b1b;border:1px solid #fca5a5}
.hw-alert.show{display:block}
.note{margin:0 0 12px;font-size:12px;color:#4b5563;line-height:1.5}
pre{margin:0;padding:12px;background:#0f172a;color:#e2e8f0;border-radius:8px;overflow-x:auto;font-family:ui-monospace,SFMono-Regular,Consolas,monospace;font-size:12.5px;line-height:1.5}
.log-pre{max-height:320px;overflow-y:auto;font-size:12px}
.tbl-wrap{overflow-x:auto}
table{width:100%;border-collapse:collapse;font-size:12.5px}
th,td{padding:7px 8px;border-bottom:1px solid #e5e7eb;text-align:left;white-space:nowrap}
th{background:#f9fafb;color:#374151;font-weight:600}
.res-pill{display:inline-block;padding:2px 7px;border-radius:999px;font-size:11px;font-weight:700}
.res-ok{background:#dcfce7;color:#166534}
.res-warn{background:#fef3c7;color:#92400e}
.res-err{background:#fee2e2;color:#991b1b}
details summary{cursor:pointer;font-size:14px;font-weight:600;color:#111827;user-select:none}
.det-body{margin-top:12px}
.ota-row{display:flex;align-items:center;gap:10px;flex-wrap:wrap;margin-bottom:10px}
.ftr{margin-top:12px;font-size:12px;color:#6b7280;display:flex;justify-content:space-between;gap:8px;flex-wrap:wrap}
.ftr a, .det-body a{color:#2563eb;text-decoration:none}
.ftr a:hover, .det-body a:hover{text-decoration:underline}
</style>
</head>
<body>
<div class="card">
<div class="hdr">
<h1>HP LaserJet P1006 列印伺服器 (v45)</h1>
<span id="badge" class=")HTML";

    static const char HTML_PART2[] = R"HTML(">)HTML";

    static const char HTML_PART3[] =
        R"HTML(</span>
</div>
<div id="hwAlert" class="hw-alert"></div>
<div class="actions">
<button id="cancelBtn" type="button" class="btn-cancel">取消目前列印</button>
<button id="refreshBtn" type="button" class="btn-refresh">重新整理</button>
<label class="auto"><input id="autoRefresh" type="checkbox">自動更新 (3秒)</label>
</div>
<div class="actions-sub">
)HTML"
#if ENABLE_PRINTER_SOFT_RESET
        R"HTML(<button id="softResetBtn" type="button" class="btn-soft">印表機軟重置 (SOFT_RESET)</button>
)HTML"
#endif
        R"HTML(<button id="rebootBtn" type="button" class="btn-reboot">重啟 ESP32</button>
</div>
)HTML";

    static const char HTML_TOKEN_ROW[] = R"HTML(<div class="tok">
<label for="tokenInput">控制 Token：</label>
<input id="tokenInput" type="password" autocomplete="off" placeholder="請輸入 X-Cancel-Token">
</div>
)HTML";

    static const char HTML_PART4[] = R"HTML(<div id="progWrap" class="prog">
<div class="prog-hdr"><span id="plabel">列印中…</span><span id="ppct">0%</span></div>
<div class="pbar"><div id="pfill" class="pfill"></div></div>
<div id="pbytes" class="pbytes"></div>
</div>
<div id="msg" class="msg"></div>
<p class="note">提示：取消時建議同步在電腦端的印表機佇列取消該工作，避免電腦自動重送；若資料已全數送入印表機記憶體但仍持續出紙，請直接關閉並重開印表機電源。</p>
<pre id="st">)HTML";

    static const char HTML_PART5[] = R"HTML(</pre>
<div class="ftr">
<span>)HTML";

    static const char HTML_PART6[] =
        R"HTML(</span>
<span><a href="/status.txt">純文字狀態</a>)HTML"
#if WEB_LOGS_ACTIVE
        R"HTML( · <a href="/logs" target="_blank">原始日誌</a>)HTML"
#endif
        R"HTML(</span>
</div>
</div>
)HTML"
#if ENABLE_AIRPRINT
        R"HTML(
<div class="card">
<h2>AirPrint 碳粉濃度設定（寫入 NVS 斷電保留）</h2>
<div class="actions" style="align-items:center">
<label style="font-size:13px;font-weight:600" for="tonerDensity">濃度（DENSITY）</label>
<select id="tonerDensity" style="padding:6px 10px;border:1px solid #cbd5e1;border-radius:6px;font-size:13px;background:#fff">
<option value="1">1（最淡）</option>
<option value="2">2（偏淡）</option>
<option value="3" selected>3（標準）</option>
<option value="4">4（偏濃）</option>
<option value="5">5（最濃）</option>
</select>
<label style="font-size:13px;display:inline-flex;align-items:center;gap:6px;cursor:pointer">
<input id="tonerEco" type="checkbox"> 省碳模式（ECONOMODE）
</label>
<button id="tonerSaveBtn" type="button" class="btn-refresh" style="padding:7px 14px;font-size:13px">套用並儲存</button>
</div>
<p class="note" style="margin:8px 0 0">手機 AirPrint 選擇列印品質時會自動對應：<b>草稿 (Draft)</b> → 省碳 ON + D2；<b>一般 (Normal)</b> → 依上方設定；<b>高品質 (High)</b> → D5 + 省碳 OFF（下一個 AirPrint 工作生效）。</p>
</div>
)HTML"
#endif
        R"HTML(
<div class="card">
<h2>最近列印紀錄（最多 20 筆）</h2>
<div class="tbl-wrap">
<table>
<thead><tr><th>#</th><th>時間</th><th>通道</th><th>來源 IP</th><th>大小</th><th>耗時</th><th>結果</th></tr></thead>
<tbody id="histBody"><tr><td colspan="7" style="color:#6b7280">載入中…</td></tr></tbody>
</table>
</div>
</div>
)HTML"
#if WEB_LOGS_ACTIVE
        R"HTML(
<div class="card">
<details id="logBox">
<summary>系統即時日誌（PSRAM 環形緩衝）</summary>
<div class="det-body">
<div class="actions">
<button id="logRefreshBtn" type="button" class="btn-refresh" style="padding:6px 12px;font-size:13px">重新整理日誌</button>
<a href="/logs?download=1" download="p1006.log" style="font-size:13px;font-weight:600">下載日誌 (.log)</a>
<a href="/logs" target="_blank" style="font-size:13px">開啟 /logs 原檔</a>
</div>
<pre id="logPre" class="log-pre">展開後自動載入…</pre>
</div>
</details>
</div>
)HTML"
#endif
#if ENABLE_WEB_OTA
        R"HTML(
<div class="card">
<details id="otaBox">
<summary>韌體遠端更新（Web OTA）</summary>
<div class="det-body">
<p class="note">在 Arduino IDE 選擇「草稿碼 → 匯出已編譯的二進位檔」，再選擇 <b>ESP32S3_P1006_Server.ino.bin</b> 上傳（請勿選 bootloader 或 partitions 檔，僅待機時可更新）。</p>
<div class="ota-row">
<input id="otaFile" type="file" accept=".bin">
<button id="otaBtn" type="button" class="btn-ota">開始上傳並更新</button>
</div>
<div id="otaProg" class="prog">
<div class="prog-hdr"><span id="otaInfo">上傳中…</span><span id="otaPct">0%</span></div>
<div class="pbar"><div id="otaFill" class="pfill"></div></div>
</div>
</div>
</details>
</div>
)HTML"
#endif
        R"HTML(
<script>
(function(){
  var badge = document.getElementById('badge');
  var hwAlert = document.getElementById('hwAlert');
  var st = document.getElementById('st');
  var msg = document.getElementById('msg');
  var cancelBtn = document.getElementById('cancelBtn');
  var refreshBtn = document.getElementById('refreshBtn');
  var softResetBtn = document.getElementById('softResetBtn');
  var rebootBtn = document.getElementById('rebootBtn');
  var autoBox = document.getElementById('autoRefresh');
  var tokenInput = document.getElementById('tokenInput');
  var progWrap = document.getElementById('progWrap');
  var plabel = document.getElementById('plabel');
  var ppct = document.getElementById('ppct');
  var pfill = document.getElementById('pfill');
  var pbytes = document.getElementById('pbytes');
  var histBody = document.getElementById('histBody');
  var logBox = document.getElementById('logBox');
  var logPre = document.getElementById('logPre');
  var logRefreshBtn = document.getElementById('logRefreshBtn');
  var tonerDensity = document.getElementById('tonerDensity');
  var tonerEco = document.getElementById('tonerEco');
  var tonerSaveBtn = document.getElementById('tonerSaveBtn');
  var otaFile = document.getElementById('otaFile');
  var otaBtn = document.getElementById('otaBtn');
  var otaProg = document.getElementById('otaProg');
  var otaInfo = document.getElementById('otaInfo');
  var otaPct = document.getElementById('otaPct');
  var otaFill = document.getElementById('otaFill');
  var autoTimer = null;
  var fastTimer = null;
  var refreshing = false;
  var lastWasBusy = false;
  var curStateGlobal = '';
  var actionBusy = false;

  if (tokenInput) {
    try {
      var saved = sessionStorage.getItem('p1006_cancel_token');
      if (saved) tokenInput.value = saved;
      tokenInput.addEventListener('change', function(){
        try { sessionStorage.setItem('p1006_cancel_token', tokenInput.value.trim()); } catch (e) {}
      });
    } catch (e) {}
  }

  function badgeClass(s) {
    if (s === 'READY') return 'badge ok';
    if (s === 'PRINTING_BUSY') return 'badge busy';
    if (s === 'FAULT') return 'badge fault';
    return 'badge warn';
  }

  function fmtBytes(n) {
    if (n >= 1048576) return (n / 1048576).toFixed(2) + ' MB';
    if (n >= 1024) return (n / 1024).toFixed(1) + ' KB';
    return n + ' B';
  }

  function fmtMs(ms) {
    if (ms >= 60000) return (ms / 60000).toFixed(1) + ' min';
    return (ms / 1000).toFixed(1) + ' s';
  }

  function setMsg(text, kind) {
    msg.textContent = text;
    msg.className = 'msg show ' + kind;
  }

  function setFastPoll(enable) {
    if (enable) {
      if (!fastTimer) {
        fastTimer = setInterval(function(){
          if (!document.hidden && !refreshing) refreshStatus();
        }, 1500);
      }
    } else if (fastTimer) {
      clearInterval(fastTimer);
      fastTimer = null;
    }
  }

  function refreshHistory() {
    fetch('/history.json', { cache: 'no-store' })
      .then(function(r){ return r.ok ? r.json() : []; })
      .then(function(rows){
        while (histBody.firstChild) histBody.removeChild(histBody.firstChild);
        if (!rows || rows.length === 0) {
          var tr0 = document.createElement('tr');
          var td0 = document.createElement('td');
          td0.colSpan = 7;
          td0.style.color = '#6b7280';
          td0.textContent = '尚無列印紀錄';
          tr0.appendChild(td0);
          histBody.appendChild(tr0);
          return;
        }
        for (var i = 0; i < rows.length; i++) {
          var r = rows[i];
          var tr = document.createElement('tr');
          var vals = [ '#' + r.seq, r.time, r.src || 'RAW', r.ip, fmtBytes(r.bytes), fmtMs(r.ms) ];
          for (var j = 0; j < vals.length; j++) {
            var td = document.createElement('td');
            td.textContent = vals[j];
            tr.appendChild(td);
          }
          var tdRes = document.createElement('td');
          var pill = document.createElement('span');
          var pcls = 'res-pill res-err';
          if (r.result === 'COMPLETED') pcls = 'res-pill res-ok';
          else if (r.result === 'IDLE_ENDED' || r.result === 'CANCELED') pcls = 'res-pill res-warn';
          pill.className = pcls;
          pill.textContent = r.result;
          tdRes.appendChild(pill);
          tr.appendChild(tdRes);
          histBody.appendChild(tr);
        }
      })
      .catch(function(){});
  }

  function refreshLogs() {
    logPre.textContent = '載入中…';
    fetch('/logs', { cache: 'no-store' })
      .then(function(r){ return r.ok ? r.text() : '讀取失敗（HTTP ' + r.status + '）'; })
      .then(function(txt){
        logPre.textContent = txt || '(無日誌)';
        logPre.scrollTop = logPre.scrollHeight;
      })
      .catch(function(){
        logPre.textContent = '無法連線取得日誌。';
      });
  }

  function syncButtons() {
    var stName = curStateGlobal;
    cancelBtn.disabled = actionBusy || (stName !== 'PRINTING_BUSY');
    cancelBtn.title = (stName === 'PRINTING_BUSY') ? '立即中斷目前列印並軟重置印表機' : '目前沒有進行中的列印工作';
    if (softResetBtn) {
      softResetBtn.disabled = actionBusy || (stName !== 'READY');
      softResetBtn.title = (stName === 'READY') ? '對印表機送出 USB SOFT_RESET' : '僅印表機 READY 待機時可執行';
    }
    rebootBtn.disabled = actionBusy || (stName === 'PRINTING_BUSY');
    rebootBtn.title = (stName === 'PRINTING_BUSY') ? '請先取消列印工作再重啟' : '重新啟動 ESP32 列印伺服器';
    if (otaBtn) {
      otaBtn.disabled = actionBusy || (stName === 'PRINTING_BUSY');
      otaBtn.title = (stName === 'PRINTING_BUSY') ? '請先取消列印工作再更新韌體' : '上傳 .bin 韌體並無線更新';
    }
    if (tonerSaveBtn) {
      tonerSaveBtn.disabled = actionBusy;
    }
  }

  function applyStatusText(txt) {
    st.textContent = txt;
    var ms = txt.match(/^state\s*:\s*(\S+)/m);
    var curState = ms ? ms[1] : '';
    if (curState) {
      curStateGlobal = curState;
      badge.textContent = curState;
      badge.className = badgeClass(curState);
    }

    var mps = txt.match(/^port_status\s*:\s*(.+)$/m);
    var ps = mps ? mps[1].trim() : '';
    if (ps.indexOf('PAPER_EMPTY') !== -1 && ps.indexOf('ERROR') !== -1) {
      hwAlert.textContent = '印表機硬體警示：偵測到缺紙且處於錯誤狀態（' + ps + '），請檢查紙匣與卡紙！';
      hwAlert.className = 'hw-alert show';
    } else if (ps.indexOf('PAPER_EMPTY') !== -1) {
      hwAlert.textContent = '印表機硬體警示：偵測到缺紙（' + ps + '），請補充紙張！';
      hwAlert.className = 'hw-alert show';
    } else if (ps.indexOf('ERROR') !== -1) {
      hwAlert.textContent = '印表機硬體警示：偵測到錯誤或卡紙（' + ps + '），請檢查印表機！';
      hwAlert.className = 'hw-alert show';
    } else {
      hwAlert.textContent = '';
      hwAlert.className = 'hw-alert';
    }

    var isBusy = (curState === 'PRINTING_BUSY');
    if (isBusy) {
      var mp = txt.match(/^job_phase\s*:\s*(\S+)/m);
      var msrc = txt.match(/^job_source\s*:\s*(.+)$/m);
      var mg = txt.match(/^job_progress\s*:\s*(\d+)%\s*\(tx=(\d+),\s*rx=(\d+),\s*queued=(\d+)\)/m);
      var ph = mp ? mp[1] : '';
      var src = msrc ? msrc[1].trim() : '';
      if (ph === 'AIRPRINT') {
        plabel.textContent = 'AirPrint 轉碼列印中' + (src ? '（' + src + '）' : '…');
      } else if (ph === 'SPOOL_PRINTING') {
        plabel.textContent = 'PSRAM 緩衝列印中（電腦已送完）';
      } else if (ph === 'RECEIVING') {
        plabel.textContent = '接收並緩衝列印中…';
      } else {
        plabel.textContent = '直接串流列印中…';
      }
      if (mg) {
        var pct = parseInt(mg[1], 10) || 0;
        var tx = parseInt(mg[2], 10) || 0;
        var rx = parseInt(mg[3], 10) || 0;
        var q = parseInt(mg[4], 10) || 0;
        ppct.textContent = pct + '%';
        pfill.style.width = pct + '%';
        if (ph === 'AIRPRINT') {
          pbytes.textContent = '已送 USB (JBIG1)：' + fmtBytes(tx) + ' ／ 已收 Raster：' + fmtBytes(rx) + ' ／ 佇列剩餘：' + fmtBytes(q);
        } else {
          pbytes.textContent = '已送 USB：' + fmtBytes(tx) + ' ／ 已收 TCP：' + fmtBytes(rx) + ' ／ 佇列剩餘：' + fmtBytes(q);
        }
      }
      progWrap.className = 'prog show';
      setFastPoll(true);
    } else {
      progWrap.className = 'prog';
      setFastPoll(false);
      if (lastWasBusy) {
        refreshHistory();
      }
    }
    lastWasBusy = isBusy;
    syncButtons();
  }

  function refreshStatus() {
    if (refreshing) return;
    refreshing = true;
    fetch('/status.txt', { cache: 'no-store' })
      .then(function(r){
        if (!r.ok) throw new Error('HTTP ' + r.status);
        return r.text();
      })
      .then(applyStatusText)
      .catch(function(){})
      .then(function(){ refreshing = false; });
  }

  function buildHeaders() {
    var headers = { 'X-Cancel-Request': '1' };
    if (tokenInput) {
      var tok = tokenInput.value.trim();
      if (!tok) {
        setMsg('請先輸入控制 Token。', 'error');
        tokenInput.focus();
        return null;
      }
      try { sessionStorage.setItem('p1006_cancel_token', tok); } catch (e) {}
      headers['X-Cancel-Token'] = tok;
    }
    return headers;
  }

  function setActionButtonsDisabled(disabled) {
    actionBusy = disabled;
    syncButtons();
  }

  function postAction(path, confirmText, pendingText, onDone) {
    var headers = buildHeaders();
    if (!headers) return;
    if (!confirm(confirmText)) return;

    setActionButtonsDisabled(true);
    setMsg(pendingText, 'info');

    fetch(path, { method: 'POST', headers: headers, cache: 'no-store' })
      .then(function(r){
        return r.text().then(function(txt){ return { status: r.status, text: txt.trim() }; });
      })
      .then(onDone)
      .catch(function(){
        setMsg('無法連線至 ESP32，請確認網路狀態或稍後重試。', 'error');
      })
      .then(function(){
        setActionButtonsDisabled(false);
      });
  }

  function cancelPrint() {
    postAction(
      '/cancel',
      '確定要取消目前的列印工作嗎？\n\n建議同時在電腦端印表機佇列取消工作，避免電腦自動重送。',
      '正在送出取消請求…',
      function(res){
        if (res.status === 202) {
          setMsg('已受理取消請求（' + (res.text || '202 Accepted') + '），印表機正在重置清除殘留資料。', 'success');
          setTimeout(function(){ refreshStatus(); refreshHistory(); }, 1500);
          setTimeout(function(){ refreshStatus(); refreshHistory(); }, 3500);
        } else if (res.status === 409) {
          setMsg('目前沒有進行中的列印傳輸（409）。若印表機仍在出紙，資料可能已全數送入印表機記憶體，請直接關閉並重開印表機電源。', 'info');
          refreshStatus();
        } else if (res.status === 503) {
          setMsg('印表機尚未就緒或處於故障保護狀態（503），無法執行取消。', 'error');
          refreshStatus();
        } else if (res.status === 403) {
          setMsg('取消請求遭拒絕（403）：' + (res.text || 'Forbidden'), 'error');
        } else {
          setMsg('取消失敗（HTTP ' + res.status + '）：' + (res.text || '未知錯誤'), 'error');
        }
      }
    );
  }

  function softResetPrinter() {
    postAction(
      '/soft-reset',
      '確定要對 HP P1006 執行 USB 軟重置（SOFT_RESET）嗎？\n\n此操作會清除印表機殘留資料並自動確認韌體狀態。',
      '正在送出印表機軟重置請求…',
      function(res){
        if (res.status === 202) {
          setMsg('已受理印表機軟重置（' + (res.text || '202 Accepted') + '），正在同步端點並確認韌體。', 'success');
          setTimeout(refreshStatus, 1500);
          setTimeout(refreshStatus, 3500);
        } else if (res.status === 409) {
          setMsg('目前有進行中的列印工作（409），請先取消列印後再執行軟重置。', 'info');
          refreshStatus();
        } else if (res.status === 503) {
          setMsg('印表機未連線、未就緒或系統故障保護中（503），無法執行軟重置。', 'error');
          refreshStatus();
        } else if (res.status === 403) {
          setMsg('軟重置請求遭拒絕（403）：' + (res.text || 'Forbidden'), 'error');
        } else {
          setMsg('軟重置失敗（HTTP ' + res.status + '）：' + (res.text || '未知錯誤'), 'error');
        }
      }
    );
  }

  function rebootEsp() {
    postAction(
      '/reboot',
      '確定要重新啟動 ESP32-S3 列印伺服器嗎？\n\n重啟期間約 5～10 秒無法列印。',
      '正在送出重啟 ESP32 請求…',
      function(res){
        if (res.status === 202) {
          setMsg('ESP32 正在重新啟動，將於 8 秒後自動重新整理狀態…', 'success');
          setTimeout(function(){ refreshStatus(); refreshHistory(); }, 8000);
          setTimeout(function(){ refreshStatus(); refreshHistory(); }, 12000);
        } else if (res.status === 409) {
          setMsg('目前有進行中的列印工作（409），請先取消列印後再重啟。', 'info');
          refreshStatus();
        } else if (res.status === 403) {
          setMsg('重啟請求遭拒絕（403）：' + (res.text || 'Forbidden'), 'error');
        } else {
          setMsg('重啟失敗（HTTP ' + res.status + '）：' + (res.text || '未知錯誤'), 'error');
        }
      }
    );
  }

  function uploadOta() {
    var headers = buildHeaders();
    if (!headers) return;
    if (!otaFile.files || otaFile.files.length === 0) {
      setMsg('請先選擇編譯好的 .bin 韌體檔。', 'error');
      return;
    }
    var file = otaFile.files[0];
    var lname = (file.name || '').toLowerCase();
    if (lname.slice(-4) !== '.bin') {
      setMsg('請選擇 .bin 韌體檔案（目前檔案：' + file.name + '）。', 'error');
      return;
    }
    if (
      lname.indexOf('bootloader') !== -1 ||
      lname.indexOf('partitions') !== -1 ||
      lname.indexOf('boot_app0') !== -1 ||
      lname.indexOf('merged') !== -1
    ) {
      setMsg('偵測到非主程式韌體檔（' + file.name + '），請選擇主程式 .bin 檔（勿選 bootloader / partitions / merged）。', 'error');
      return;
    }
    if (file.size < 65536 || file.size > 3145728) {
      setMsg('檔案大小異常（' + fmtBytes(file.size) + '），請確認是否選到正確的 .ino.bin 檔。', 'error');
      return;
    }
    if (!confirm('確定要上傳「' + file.name + '」（' + fmtBytes(file.size) + '）並更新 ESP32 韌體嗎？\n\n更新期間請勿斷電，完成後將自動重啟。')) {
      return;
    }

    setActionButtonsDisabled(true);
    otaProg.className = 'prog show';
    otaInfo.textContent = '正在上傳並寫入 Flash…';
    otaPct.textContent = '0%';
    otaFill.style.width = '0%';
    setMsg('正在進行 OTA 韌體更新，請勿關閉電源…', 'info');

    var xhr = new XMLHttpRequest();
    xhr.open('POST', '/ota', true);
    xhr.setRequestHeader('Content-Type', 'application/octet-stream');
    for (var k in headers) {
      if (Object.prototype.hasOwnProperty.call(headers, k)) {
        xhr.setRequestHeader(k, headers[k]);
      }
    }
    xhr.upload.onprogress = function(ev) {
      if (ev.lengthComputable && ev.total > 0) {
        var p = Math.min(100, Math.round((ev.loaded * 100) / ev.total));
        otaPct.textContent = p + '%';
        otaFill.style.width = p + '%';
        otaInfo.textContent = '上傳中：' + fmtBytes(ev.loaded) + ' / ' + fmtBytes(ev.total);
      }
    };
    xhr.onload = function() {
      var txt = (xhr.responseText || '').trim();
      if (xhr.status === 200) {
        otaPct.textContent = '100%';
        otaFill.style.width = '100%';
        otaInfo.textContent = '寫入完成，ESP32 重新啟動中…';
        setMsg('OTA 韌體更新成功！ESP32 正在重啟，10 秒後將自動重新載入頁面…', 'success');
        setTimeout(function(){ location.reload(); }, 10000);
      } else {
        otaInfo.textContent = '更新失敗（HTTP ' + xhr.status + '）';
        setMsg('OTA 更新失敗（HTTP ' + xhr.status + '）：' + (txt || '未知錯誤'), 'error');
        setActionButtonsDisabled(false);
      }
    };
    xhr.onerror = function() {
      otaInfo.textContent = '連線中斷';
      setMsg('OTA 上傳過程中連線中斷，請稍後重新整理確認狀態。', 'error');
      setActionButtonsDisabled(false);
    };
    xhr.send(file);
  }

  refreshBtn.addEventListener('click', function(){ refreshStatus(); refreshHistory(); });
  cancelBtn.addEventListener('click', cancelPrint);
  function loadTonerSettings() {
    if (!tonerDensity || !tonerEco) return;
    fetch('/toner.json', {cache: 'no-store'}).then(function(r){
      return r.ok ? r.json() : null;
    }).then(function(cfg){
      if (!cfg) return;
      if (cfg.density >= 1 && cfg.density <= 5) tonerDensity.value = String(cfg.density);
      tonerEco.checked = !!cfg.economode;
    }).catch(function(){});
  }

  function saveTonerSettings() {
    if (!tonerDensity || !tonerEco) return;
    var d = parseInt(tonerDensity.value, 10);
    if (!(d >= 1 && d <= 5)) d = 3;
    var eco = tonerEco.checked ? 1 : 0;
    var headers = buildHeaders();
    if (!headers) return;
    setActionButtonsDisabled(true);
    setMsg('正在儲存碳粉設定…', 'info');
    fetch('/toner?density=' + d + '&economode=' + eco, {
      method: 'POST',
      headers: headers,
      cache: 'no-store'
    }).then(function(r){
      return r.text().then(function(t){ return {status: r.status, text: t}; });
    }).then(function(res){
      if (res.status === 200) {
        setMsg('已儲存碳粉設定：DENSITY=' + d + '，ECONOMODE=' + (eco ? 'ON' : 'OFF') + '（下一個 AirPrint 工作生效）。', 'success');
        refreshStatus();
      } else {
        setMsg('儲存碳粉設定失敗（HTTP ' + res.status + '）：' + (res.text || '未知錯誤'), 'error');
      }
    }).catch(function(){
      setMsg('無法連線至 ESP32，儲存失敗。', 'error');
    }).then(function(){
      setActionButtonsDisabled(false);
    });
  }

  if (tonerSaveBtn) tonerSaveBtn.addEventListener('click', saveTonerSettings);
  if (softResetBtn) softResetBtn.addEventListener('click', softResetPrinter);
  rebootBtn.addEventListener('click', rebootEsp);
  if (otaBtn) otaBtn.addEventListener('click', uploadOta);
  if (logRefreshBtn) logRefreshBtn.addEventListener('click', refreshLogs);
  if (logBox) {
    logBox.addEventListener('toggle', function(){
      if (logBox.open) refreshLogs();
    });
  }
  autoBox.addEventListener('change', function(){
    if (autoBox.checked) {
      if (!autoTimer) {
        autoTimer = setInterval(function(){
          if (!document.hidden && !refreshing) refreshStatus();
        }, 3000);
      }
      refreshStatus();
    } else if (autoTimer) {
      clearInterval(autoTimer);
      autoTimer = null;
    }
  });

  document.addEventListener('visibilitychange', function(){
    if (!document.hidden) refreshStatus();
  });
  window.addEventListener('focus', refreshStatus);

  applyStatusText(st.textContent);
  refreshHistory();
  loadTonerSettings();
})();
</script>
</body>
</html>
)HTML";

    const char* badge_cls = sys_state_badge_class(sys_state);
    size_t esc_len = escape_html_text(
        plain_status,
        status_html_escaped,
        sizeof(status_html_escaped)
    );
    bool show_token_row = (CANCEL_AUTH_TOKEN[0] != '\0');

    char footer_info[160];
    int fpos = snprintf(footer_info, sizeof(footer_info), "Port %d RAW", TCP_PORT);
    if (fpos < 0) {
        fpos = 0;
    }
    if ((size_t)fpos >= sizeof(footer_info)) {
        fpos = (int)sizeof(footer_info) - 1;
    }
#if ENABLE_AIRPRINT
    {
        int n = snprintf(
            footer_info + fpos,
            sizeof(footer_info) - (size_t)fpos,
            " · AirPrint IPP %d",
            AIRPRINT_IPP_PORT
        );
        if (n > 0) {
            fpos += n;
            if ((size_t)fpos >= sizeof(footer_info)) {
                fpos = (int)sizeof(footer_info) - 1;
            }
        }
    }
#endif
#if ENABLE_MDNS
    {
        int n;
#if STATUS_HTTP_PORT == 80
        n = snprintf(
            footer_info + fpos,
            sizeof(footer_info) - (size_t)fpos,
            " · mDNS: http://%s.local",
            MDNS_HOSTNAME
        );
#else
        n = snprintf(
            footer_info + fpos,
            sizeof(footer_info) - (size_t)fpos,
            " · mDNS: http://%s.local:%d",
            MDNS_HOSTNAME,
            STATUS_HTTP_PORT
        );
#endif
        if (n > 0) {
            fpos += n;
            if ((size_t)fpos >= sizeof(footer_info)) {
                fpos = (int)sizeof(footer_info) - 1;
            }
        }
    }
#endif
    footer_info[fpos] = '\0';

    size_t total_len =
        (sizeof(HTML_PART1) - 1) +
        strlen(badge_cls) +
        (sizeof(HTML_PART2) - 1) +
        strlen(sys_state) +
        (sizeof(HTML_PART3) - 1) +
        (show_token_row ? (sizeof(HTML_TOKEN_ROW) - 1) : 0) +
        (sizeof(HTML_PART4) - 1) +
        esc_len +
        (sizeof(HTML_PART5) - 1) +
        (size_t)fpos +
        (sizeof(HTML_PART6) - 1);

    char hdr[256];
    int hdr_len = snprintf(
        hdr,
        sizeof(hdr),
        "HTTP/1.1 200 OK\r\n"
        "Content-Type: text/html; charset=utf-8\r\n"
        "Cache-Control: no-store\r\n"
        "X-Content-Type-Options: nosniff\r\n"
        "Content-Length: %u\r\n"
        "Connection: close\r\n\r\n",
        (unsigned)total_len
    );

    if (hdr_len > 0) {
        if ((size_t)hdr_len >= sizeof(hdr)) {
            hdr_len = (int)sizeof(hdr) - 1;
        }
        if (!write_all_client(client, (const uint8_t*)hdr, (size_t)hdr_len, STATUS_HTTP_TIMEOUT_MS)) {
            return;
        }
    }

    if (!write_all_client(client, (const uint8_t*)HTML_PART1, sizeof(HTML_PART1) - 1, STATUS_HTTP_TIMEOUT_MS)) return;
    if (!write_all_client(client, (const uint8_t*)badge_cls, strlen(badge_cls), STATUS_HTTP_TIMEOUT_MS)) return;
    if (!write_all_client(client, (const uint8_t*)HTML_PART2, sizeof(HTML_PART2) - 1, STATUS_HTTP_TIMEOUT_MS)) return;
    if (!write_all_client(client, (const uint8_t*)sys_state, strlen(sys_state), STATUS_HTTP_TIMEOUT_MS)) return;
    if (!write_all_client(client, (const uint8_t*)HTML_PART3, sizeof(HTML_PART3) - 1, STATUS_HTTP_TIMEOUT_MS)) return;
    if (show_token_row) {
        if (!write_all_client(client, (const uint8_t*)HTML_TOKEN_ROW, sizeof(HTML_TOKEN_ROW) - 1, STATUS_HTTP_TIMEOUT_MS)) return;
    }
    if (!write_all_client(client, (const uint8_t*)HTML_PART4, sizeof(HTML_PART4) - 1, STATUS_HTTP_TIMEOUT_MS)) return;
    if (esc_len > 0) {
        if (!write_all_client(client, (const uint8_t*)status_html_escaped, esc_len, STATUS_HTTP_TIMEOUT_MS)) return;
    }
    if (!write_all_client(client, (const uint8_t*)HTML_PART5, sizeof(HTML_PART5) - 1, STATUS_HTTP_TIMEOUT_MS)) return;
    if (fpos > 0) {
        if (!write_all_client(client, (const uint8_t*)footer_info, (size_t)fpos, STATUS_HTTP_TIMEOUT_MS)) return;
    }
    write_all_client(client, (const uint8_t*)HTML_PART6, sizeof(HTML_PART6) - 1, STATUS_HTTP_TIMEOUT_MS);
}
void start_status_server() {

    if (!status_server_running) {

        statusServer.begin();
        statusServer.setNoDelay(true);
        status_server_running = true;

        IPAddress ip = WiFi.localIP();
        srv_log_printf(
            "[HTTP] 狀態頁已啟動：http://%u.%u.%u.%u/status\n",
            (unsigned)ip[0],
            (unsigned)ip[1],
            (unsigned)ip[2],
            (unsigned)ip[3]
        );
    }
}

static bool handle_one_status_client() {

    if (!status_server_running || WiFi.status() != WL_CONNECTED) {
        return false;
    }

    WiFiClient client = statusServer.accept();

    if (!client) {
        return false;
    }

    if (!is_client_allowed(client)) {
        client.stop();
        return true;
    }

    // 重置本筆回應的總逾時上限（於首次 write_all_client() 啟動計時）
    status_resp_deadline_active = false;

    // 只讀取第一行 HTTP Request Line；列印期間縮短等待時間，降低預連線空 socket 的停頓
    uint32_t req_timeout_ms = job_active ? STATUS_HTTP_BUSY_TIMEOUT_MS : STATUS_HTTP_TIMEOUT_MS;
    char req_line[256];
    size_t req_len = 0;
    unsigned long start_ms = millis();
    bool line_done = false;
    bool req_line_truncated = false;

    while (
        (client.connected() || client.available()) &&
        (millis() - start_ms) < req_timeout_ms
    ) {
        feed_watchdog();

        // 等待 HTTP 請求行期間同步以非阻塞方式處理 USB 事件，避免延誤回呼
        if (client_hdl != NULL) {
            usb_host_client_handle_events(client_hdl, 0);
        }

        while (client.available()) {
            int b = client.read();
            if (b < 0) {
                break;
            }
            char c = (char)b;
            if (c == '\n') {
                line_done = true;
                break;
            }
            if (c != '\r') {
                if (req_len < sizeof(req_line) - 1) {
                    req_line[req_len++] = c;
                } else {
                    req_line_truncated = true;
                }
            }
        }

        if (line_done) {
            break;
        }

        delay(1);
    }

    req_line[req_len] = '\0';

    // 若逾時未收到完整請求行（常見於 Chrome / Edge 預連線空 socket），
    // 直接靜默關閉，不可回傳 404 Not Found 污染瀏覽器下一次請求。
    if (!line_done || req_len == 0) {
        client.stop();
        return true;
    }

    if (req_line_truncated) {
        send_http_text(client, "414 URI Too Long", NULL, "URI Too Long\n");
        client.stop();
        return true;
    }

    const char* first_space = strchr(req_line, ' ');
    bool is_get = (strncmp(req_line, "GET ", 4) == 0);
    bool is_post = (strncmp(req_line, "POST ", 5) == 0);

    bool is_status_html_path = false;
    bool is_status_text_path = false;
    bool is_logs_path = false;
    bool is_logs_download = false;
    bool is_history_path = false;
#if ENABLE_AIRPRINT
    bool is_toner_path = false;
    bool is_toner_json_path = false;
    uint8_t req_toner_density = 0;
    int req_toner_eco = -1;
#endif
    bool is_icon_path = false;
    bool is_cancel_path = false;
    bool is_soft_reset_path = false;
    bool is_reboot_path = false;
    bool is_ota_path = false;

    if (first_space != NULL) {
        const char* path = first_space + 1;
        if (
            (path[0] == '/' && (path[1] == ' ' || path[1] == '?' || path[1] == '\0')) ||
            match_http_path_ci(path, "status")
        ) {
            if (has_query_param(path, "raw=1")) {
                is_status_text_path = true;
            } else {
                is_status_html_path = true;
            }
        } else if (match_http_path_ci(path, "status.txt")) {
            is_status_text_path = true;
        } else if (match_http_path_ci(path, "logs")) {
            is_logs_path = true;
            is_logs_download = has_query_param(path, "download=1");
        } else if (match_http_path_ci(path, "history.json")) {
            is_history_path = true;
#if ENABLE_AIRPRINT
        } else if (match_http_path_ci(path, "toner.json")) {
            is_toner_json_path = true;
        } else if (match_http_path_ci(path, "toner")) {
            is_toner_path = true;
            if (has_query_param(path, "density=1")) req_toner_density = 1;
            else if (has_query_param(path, "density=2")) req_toner_density = 2;
            else if (has_query_param(path, "density=3")) req_toner_density = 3;
            else if (has_query_param(path, "density=4")) req_toner_density = 4;
            else if (has_query_param(path, "density=5")) req_toner_density = 5;
            if (has_query_param(path, "economode=0")) req_toner_eco = 0;
            else if (has_query_param(path, "economode=1")) req_toner_eco = 1;
#endif
        } else if (match_http_path_ci(path, "icon.png")) {
            is_icon_path = true;
        } else if (match_http_path_ci(path, "cancel")) {
            is_cancel_path = true;
        } else if (match_http_path_ci(path, "soft-reset")) {
            is_soft_reset_path = true;
        } else if (match_http_path_ci(path, "reboot")) {
            is_reboot_path = true;
        } else if (match_http_path_ci(path, "ota")) {
            is_ota_path = true;
        }
    }

#if ENABLE_AIRPRINT
    bool is_get_resource_path = (is_status_html_path || is_status_text_path || is_logs_path || is_history_path || is_toner_json_path || is_icon_path);
    bool is_action_path = (is_cancel_path || is_soft_reset_path || is_reboot_path || is_toner_path || is_ota_path);
#else
    bool is_get_resource_path = (is_status_html_path || is_status_text_path || is_logs_path || is_history_path || is_icon_path);
    bool is_action_path = (is_cancel_path || is_soft_reset_path || is_reboot_path || is_ota_path);
#endif
    bool headers_done = false;
    bool origin_forbidden = false;
    bool token_matched = (CANCEL_AUTH_TOKEN[0] == '\0');
    bool has_content_length = false;
    bool content_length_valid = false;
    uint64_t parsed_content_length = 0;
    bool has_transfer_encoding = false;
    bool expect_100_continue = false;

    if (is_action_path && is_post) {
        // 讀取 HTTP Headers 以檢查同源（Origin / Sec-Fetch-Site）、X-Cancel-Token 與 Content-Length；
        // 使用獨立的 STATUS_HTTP_TIMEOUT_MS（500ms）並放寬至 4096 bytes，
        // 避免列印期間瀏覽器多段 TCP Header 誤觸 400 Incomplete headers。
        char hdr_line[128];
        size_t hdr_len = 0;
        bool hdr_truncated = false;
        int hdr_total_bytes = 0;
        unsigned long hdr_start_ms = millis();

        while (
            (client.connected() || client.available()) &&
            (millis() - hdr_start_ms) < STATUS_HTTP_TIMEOUT_MS &&
            hdr_total_bytes < 4096
        ) {
            feed_watchdog();

            if (client_hdl != NULL) {
                usb_host_client_handle_events(client_hdl, 0);
            }

            bool got_byte = false;
            while (client.available() && hdr_total_bytes < 4096) {
                int b = client.read();
                if (b < 0) {
                    break;
                }
                got_byte = true;
                hdr_total_bytes++;
                char c = (char)b;

                if (c == '\r') {
                    continue;
                }

                if (c == '\n') {
                    if (hdr_len == 0 && !hdr_truncated) {
                        headers_done = true;
                        break;
                    }
                    hdr_line[hdr_len] = '\0';

                    if (starts_with_ci(hdr_line, "origin:")) {
                        if (hdr_truncated) {
                            origin_forbidden = true;
                        } else {
                            char* val = trim_http_ows(hdr_line + 7);
                            if (!is_same_origin(val)) {
                                origin_forbidden = true;
                            }
                        }
                    } else if (starts_with_ci(hdr_line, "sec-fetch-site:")) {
                        if (hdr_truncated) {
                            origin_forbidden = true;
                        } else {
                            char* val = trim_http_ows(hdr_line + 15);
                            if (!equals_ci(val, "same-origin")) {
                                origin_forbidden = true;
                            }
                        }
                    } else if (
                        !hdr_truncated &&
                        CANCEL_AUTH_TOKEN[0] != '\0' &&
                        starts_with_ci(hdr_line, "x-cancel-token:")
                    ) {
                        char* val = trim_http_ows(hdr_line + 15);
                        if (strcmp(val, CANCEL_AUTH_TOKEN) == 0) {
                            token_matched = true;
                        }
                    } else if (starts_with_ci(hdr_line, "content-length:")) {
                        if (has_content_length || hdr_truncated) {
                            has_content_length = true;
                            content_length_valid = false;
                        } else {
                            has_content_length = true;
                            char* val = trim_http_ows(hdr_line + 15);
                            if (val[0] == '\0') {
                                content_length_valid = false;
                            } else {
                                uint64_t acc = 0;
                                bool ok_digits = true;
                                for (size_t k = 0; val[k] != '\0'; k++) {
                                    if (val[k] < '0' || val[k] > '9') {
                                        ok_digits = false;
                                        break;
                                    }
                                    uint64_t next_acc = acc * 10ULL + (uint64_t)(val[k] - '0');
                                    if (next_acc < acc || next_acc > 64ULL * 1024ULL * 1024ULL) {
                                        ok_digits = false;
                                        break;
                                    }
                                    acc = next_acc;
                                }
                                content_length_valid = ok_digits;
                                if (ok_digits) {
                                    parsed_content_length = acc;
                                }
                            }
                        }
                    } else if (starts_with_ci(hdr_line, "transfer-encoding:")) {
                        has_transfer_encoding = true;
                    } else if (!hdr_truncated && starts_with_ci(hdr_line, "expect:")) {
                        char* val = trim_http_ows(hdr_line + 7);
                        if (equals_ci(val, "100-continue")) {
                            expect_100_continue = true;
                        }
                    }

                    hdr_len = 0;
                    hdr_truncated = false;
                    continue;
                }

                if (hdr_len < sizeof(hdr_line) - 1) {
                    hdr_line[hdr_len++] = c;
                } else {
                    hdr_truncated = true;
                }
            }

            if (headers_done) {
                break;
            }

            if (!got_byte) {
                delay(1);
            }
        }
    } else {
        // 排空已抵達的剩餘 Header（最多 2048 bytes，不額外等待），減少 close 時送出 RST
        int drained = 0;
        while (client.available() && drained < 2048) {
            if (client.read() < 0) {
                break;
            }
            drained++;
        }
    }

    if (is_action_path) {
        if (!is_post) {
            send_http_text(
                client,
                "405 Method Not Allowed",
                "Allow: POST\r\n",
                "Method Not Allowed\n"
            );
        } else if (!headers_done) {
            send_http_text(
                client,
                "400 Bad Request",
                NULL,
                "Incomplete headers\n"
            );
        } else if (origin_forbidden) {
#if ENABLE_WEB_OTA
            if (is_ota_path && has_content_length && content_length_valid && parsed_content_length > 0) {
                size_t dmax = (parsed_content_length < 4096ULL) ? (size_t)parsed_content_length : 4096U;
                drain_client_limited(client, dmax, 50);
            }
#endif
            send_http_text(
                client,
                "403 Forbidden",
                NULL,
                "Cross-origin request forbidden\n"
            );
        } else if (!token_matched) {
#if ENABLE_WEB_OTA
            if (is_ota_path && has_content_length && content_length_valid && parsed_content_length > 0) {
                size_t dmax = (parsed_content_length < 4096ULL) ? (size_t)parsed_content_length : 4096U;
                drain_client_limited(client, dmax, 50);
            }
#endif
            send_http_text(
                client,
                "403 Forbidden",
                NULL,
                "Invalid or missing token\n"
            );
        } else if (is_cancel_path) {
            if (system_fault || !printer_ready) {
                send_http_text(
                    client,
                    "503 Service Unavailable",
                    NULL,
                    "Printer not ready\n"
                );
            } else if (!job_active) {
                send_http_text(
                    client,
                    "409 Conflict",
                    NULL,
                    "No active print job\n"
                );
            } else if (cancel_requested) {
                send_http_text(
                    client,
                    "202 Accepted",
                    NULL,
                    "Cancel already requested\n"
                );
            } else {
                cancel_requested = true;
                srv_log_println("[HTTP] 收到手動取消列印請求（POST /cancel）。");
                send_http_text(
                    client,
                    "202 Accepted",
                    NULL,
                    "Cancel requested\n"
                );
            }
        } else if (is_soft_reset_path) {
#if !ENABLE_PRINTER_SOFT_RESET
            send_http_text(
                client,
                "501 Not Implemented",
                NULL,
                "SOFT_RESET disabled\n"
            );
#else
            if (system_fault || !printer_ready || dev_hdl == NULL || dev_gone_pending) {
                send_http_text(
                    client,
                    "503 Service Unavailable",
                    NULL,
                    "Printer not ready\n"
                );
            } else if (job_active) {
                send_http_text(
                    client,
                    "409 Conflict",
                    NULL,
                    "Print job is active; cancel job first\n"
                );
            } else if (manual_soft_reset_requested) {
                send_http_text(
                    client,
                    "202 Accepted",
                    NULL,
                    "Soft reset already requested\n"
                );
            } else {
                manual_soft_reset_requested = true;
                srv_log_println("[HTTP] 收到手動印表機軟重置請求（POST /soft-reset）。");
                send_http_text(
                    client,
                    "202 Accepted",
                    NULL,
                    "Soft reset requested\n"
                );
            }
#endif
        } else if (is_reboot_path) {
            if (job_active) {
                send_http_text(
                    client,
                    "409 Conflict",
                    NULL,
                    "Print job is active; cancel job first\n"
                );
            } else if (manual_reboot_requested) {
                send_http_text(
                    client,
                    "202 Accepted",
                    NULL,
                    "Reboot already requested\n"
                );
            } else {
                manual_reboot_requested = true;
                srv_log_println("[HTTP] 收到手動重啟 ESP32 請求（POST /reboot）。");
                send_http_text(
                    client,
                    "202 Accepted",
                    NULL,
                    "Rebooting ESP32...\n"
                );
            }
#if ENABLE_AIRPRINT
        } else if (is_toner_path) {
            if (ota_reboot_requested || manual_reboot_requested) {
                send_http_text(
                    client,
                    "409 Conflict",
                    NULL,
                    "System is rebooting\n"
                );
            } else if (req_toner_density < 1 || req_toner_density > 5 || (req_toner_eco != 0 && req_toner_eco != 1)) {
                send_http_text(
                    client,
                    "400 Bad Request",
                    NULL,
                    "Expected density=1..5 and economode=0|1\n"
                );
            } else if (!save_toner_settings_nvs(req_toner_density, req_toner_eco == 1)) {
                send_http_text(
                    client,
                    "500 Internal Server Error",
                    NULL,
                    "Failed to save toner settings\n"
                );
            } else {
                send_http_toner_json(client);
            }
#endif
        } else if (is_ota_path) {
#if !ENABLE_WEB_OTA
            (void)has_content_length;
            (void)content_length_valid;
            (void)parsed_content_length;
            (void)has_transfer_encoding;
            (void)expect_100_continue;
            send_http_text(
                client,
                "501 Not Implemented",
                NULL,
                "Web OTA disabled\n"
            );
#else
            if (has_transfer_encoding || !has_content_length || !content_length_valid) {
                send_http_text(
                    client,
                    "411 Length Required",
                    NULL,
                    "Valid Content-Length required\n"
                );
            } else {
                handle_ota_upload(client, (size_t)parsed_content_length, expect_100_continue);
            }
#endif
        }
        client.stop();
        return true;
    }

    if (is_get_resource_path && !is_get) {
        send_http_text(
            client,
            "405 Method Not Allowed",
            "Allow: GET\r\n",
            "Method Not Allowed\n"
        );
        client.stop();
        return true;
    }

    if (!is_get || !is_get_resource_path) {
        srv_log_printf("[HTTP] 404 req: \"%s\"\n", req_line);
        send_http_text(client, "404 Not Found", NULL, "Not Found\n");
        client.stop();
        return true;
    }

    if (is_logs_path) {
        send_http_logs(client, is_logs_download);
        client.stop();
        return true;
    }

    if (is_history_path) {
        send_http_history_json(client);
        client.stop();
        return true;
    }

#if ENABLE_AIRPRINT
    if (is_toner_json_path) {
        send_http_toner_json(client);
        client.stop();
        return true;
    }
#endif

    if (is_icon_path) {
        char hdr[256];
        int hdr_len = snprintf(
            hdr,
            sizeof(hdr),
            "HTTP/1.1 200 OK\r\n"
            "Content-Type: image/png\r\n"
            "Cache-Control: max-age=86400\r\n"
            "X-Content-Type-Options: nosniff\r\n"
            "Content-Length: %u\r\n"
            "Connection: close\r\n\r\n",
            (unsigned)sizeof(ICON_PNG)
        );
        if (hdr_len > 0) {
            if ((size_t)hdr_len >= sizeof(hdr)) {
                hdr_len = (int)sizeof(hdr) - 1;
            }
            if (write_all_client(client, (const uint8_t*)hdr, (size_t)hdr_len, STATUS_HTTP_TIMEOUT_MS)) {
                write_all_client(client, ICON_PNG, sizeof(ICON_PNG), STATUS_HTTP_TIMEOUT_MS);
            }
        }
        client.stop();
        return true;
    }

    const char* sys_state = "WAITING_PRINTER";
    int body_len = format_status_body(&sys_state);

    if (body_len > 0) {
        if (is_status_text_path) {
            send_http_text(client, "200 OK", NULL, status_body);
        } else {
            send_http_html_status(client, sys_state, status_body);
        }
    } else {
        send_http_text(client, "500 Internal Server Error", NULL, "Status format error\n");
    }

    client.stop();
    return true;
}

void handle_status_server() {

    for (int i = 0; i < STATUS_HTTP_MAX_CLIENTS_PER_POLL; i++) {
        if (!handle_one_status_client()) {
            break;
        }
        if (cancel_requested || manual_reboot_requested || ota_reboot_requested) {
            break;
        }
    }
}

#endif

// =====================================================
// 故障保護與自癒重啟
// =====================================================

// 自癒重啟已達上限：停止服務，等待人工斷電處理。
// 此狀態下不會再提交任何 USB 傳輸（可能仍有未完成的傳輸佔用緩衝區）。
static void enter_fault_state(const char* why) {

    bool was_fault = system_fault;
    system_fault = true;
    printer_ready = false;
    fw_state = FW_STATE_IDLE;
    fw_retry_pending = false;
#if ENABLE_STATUS_SERVER && ENABLE_PRINTER_SOFT_RESET
    manual_soft_reset_requested = false;
#endif

    set_rtc_restart_reason(why);

    srv_log_printf(
        "[SYSTEM] 嚴重錯誤，且自癒重啟已達上限（%d 次）：%s\n",
        SELFHEAL_MAX_RESTARTS,
        why
    );

    srv_log_println(
        "[SYSTEM] 已停止列印服務，請將 ESP32 與印表機斷電後重新啟動。"
    );

    stop_print_server();
#if ENABLE_AIRPRINT
    airprint_server_stop();
#endif
#if ENABLE_MDNS
    // 若先前在正常模式已廣播列印服務，立刻重設 mDNS 僅保留 _http._tcp 狀態診斷頁
    if (!was_fault && mdns_running) {
        MDNS.end();
        mdns_running = false;
#if ENABLE_STATUS_SERVER
        start_mdns();
#endif
    }
#else
    (void)was_fault;
#endif
}

// 嘗試自癒重啟。
// 只有在「連續重啟次數已達上限」時才會返回（改為進入故障保護狀態），
// 呼叫端返回後必須當作操作失敗處理，且不得重用 USB 傳輸緩衝區。
static void selfheal_restart(const char* why) {

    if (rtc_selfheal_count >= SELFHEAL_MAX_RESTARTS) {
        enter_fault_state(why);
        return;
    }

    rtc_selfheal_count++;
    set_rtc_restart_reason(why);

    srv_log_printf(
        "[SYSTEM] 自癒重啟 (%lu/%d)：%s\n",
        (unsigned long)rtc_selfheal_count,
        SELFHEAL_MAX_RESTARTS,
        why
    );

    delay(200);
    ESP.restart();
}

// =====================================================
// USB 傳輸完成回呼
// =====================================================
void transfer_cb(usb_transfer_t* transfer) {

    last_status = transfer->status;
    last_actual_bytes = transfer->actual_num_bytes;

    transfer_in_flight = false;
    transfer_done = true;
}

void ctrl_cb(usb_transfer_t* transfer) {

    ctrl_status = transfer->status;
    ctrl_actual_bytes = transfer->actual_num_bytes;
    ctrl_done = true;
}

// =====================================================
// 處理 USB 事件，直到旗標變 true / 逾時 / 裝置離線 / 手動取消
//
// 回傳 true：旗標已達成
// 回傳 false：逾時、（abort_on_gone 為 true 時）裝置離線、或收到手動取消請求
// timeout_ms 為 0 代表不設逾時
// allow_status 為 true 且等待滿 STATUS_PUMP_DELAY_MS 後，允許回應 HTTP /status、POST /cancel 與 AirPrint 控制輪詢
// =====================================================
bool pump_until(
    volatile bool& flag,
    uint32_t timeout_ms,
    bool abort_on_gone,
    bool allow_status
) {

    unsigned long startTime = millis();
#if ENABLE_STATUS_SERVER
    unsigned long last_status_poll_ms = startTime;
#endif

    while (!flag) {

        feed_watchdog();

        if (client_hdl != NULL) {
            usb_host_client_handle_events(client_hdl, pdMS_TO_TICKS(10));
        } else {
            delay(1);
        }

        if (flag) {
            return true;
        }

        if (abort_on_gone && dev_gone_pending) {
            return false;
        }

        if (timeout_ms > 0 && millis() - startTime >= timeout_ms) {
            return false;
        }

#if ENABLE_STATUS_SERVER || ENABLE_AIRPRINT
        if (allow_status && (millis() - startTime >= STATUS_PUMP_DELAY_MS)) {
#if ENABLE_STATUS_SERVER
            // 節流 Port 80 輪詢，避免 USB 長等待期間每 10 ms 重複 accept()
            if (millis() - last_status_poll_ms >= STATUS_JOB_POLL_INTERVAL_MS) {
                last_status_poll_ms = millis();
                handle_status_server();
            }
#endif
#if ENABLE_AIRPRINT
            if (!ap_in_pump && (millis() - ap_last_ctrl_poll_ms) >= 30UL) {
                ap_last_ctrl_poll_ms = millis();
                airprint_server_poll_control();
            }
#endif
            if (flag) {
                return true;
            }
            if (abort_on_gone && dev_gone_pending) {
                return false;
            }
        }
#endif
#if ENABLE_PORT_STATUS_POLL
        // 直接串流模式下單筆 USB 傳輸等待超過 3 秒（疑似缺紙或卡紙）時，透過獨立 EP0 查詢硬體狀態
        // （send_control_request 呼叫 pump_until 時 allow_status 為 false，確保不發生重入）
        if (
            allow_status &&
            port_status_supported &&
            (millis() - startTime >= PORT_STATUS_STALL_POLL_MS) &&
            (millis() - last_port_status_poll_ms >= PORT_STATUS_POLL_INTERVAL_MS)
        ) {
            last_port_status_poll_ms = millis();
            query_printer_port_status();
            if (flag) {
                return true;
            }
            if (system_fault || (abort_on_gone && dev_gone_pending)) {
                return false;
            }
        }
#endif
        if (allow_status && cancel_requested) {
            return false;
        }
    }

    return true;
}

// =====================================================
// 通用 EP0 控制傳輸（支援無資料階段或 Device→Host 讀取）
// =====================================================
bool send_control_request(
    uint8_t bmRequestType,
    uint8_t bRequest,
    uint16_t wValue,
    uint16_t wIndex,
    uint8_t* rx_buf,
    uint16_t rx_buf_size,
    size_t* out_rx_len
) {

    ctrl_status = USB_TRANSFER_STATUS_ERROR;

    if (out_rx_len != NULL) {
        *out_rx_len = 0;
    }

    if (dev_hdl == NULL || client_hdl == NULL || system_fault) {
        return false;
    }

    uint16_t data_len = (rx_buf != NULL) ? rx_buf_size : 0;
    size_t total_size = sizeof(usb_setup_packet_t) + data_len;
    size_t alloc_size = total_size;
    // IN 控制傳輸將配置緩衝區對齊 EP0 MPS（64 B）倍數，避免 DWC2 DMA 對齊或短緩衝溢位風險；
    // setup->wLength 與 ctrl->num_bytes 仍維持實際請求長度。
    if (((bmRequestType & 0x80U) != 0) && data_len > 0) {
        alloc_size = sizeof(usb_setup_packet_t) + (((size_t)data_len + 63U) & ~63U);
    }

    usb_transfer_t* ctrl = NULL;

    esp_err_t err = usb_host_transfer_alloc(alloc_size, 0, &ctrl);

    if (err != ESP_OK || ctrl == NULL) {
        srv_log_println("[USB] 控制傳輸配置失敗。");
        return false;
    }

    usb_setup_packet_t* setup =
        (usb_setup_packet_t*)ctrl->data_buffer;

    setup->bmRequestType = bmRequestType;
    setup->bRequest = bRequest;
    setup->wValue = wValue;
    setup->wIndex = wIndex;
    setup->wLength = data_len;

    ctrl->device_handle = dev_hdl;
    ctrl->bEndpointAddress = 0;
    ctrl->callback = ctrl_cb;
    ctrl->context = NULL;
    ctrl->num_bytes = total_size;

    ctrl_done = false;
    ctrl_actual_bytes = 0;

    err = usb_host_transfer_submit_control(client_hdl, ctrl);

    if (err != ESP_OK) {
        srv_log_printf(
            "[USB] 控制傳輸 Submit 失敗：%s\n",
            esp_err_to_name(err)
        );
        usb_host_transfer_free(ctrl);
        return false;
    }

    // 印表機斷線時底層會自動沖掉 EP0 並回呼 NO_DEVICE，因此不需 abort_on_gone；
    // 若仍超過逾時未回呼，執行自癒重啟（達上限則進入故障保護狀態）。
    if (!pump_until(ctrl_done, USB_CTRL_TIMEOUT_MS, false, false)) {

        srv_log_println("[USB] 控制傳輸回呼逾時。");

        selfheal_restart("EP0 控制傳輸回呼逾時");

        // 只有達到重啟上限才會走到這裡；
        // 傳輸可能仍在進行中，ctrl 不能釋放，寧可放棄這塊記憶體。
        return false;
    }

    bool ok = (ctrl_status == USB_TRANSFER_STATUS_COMPLETED);

    if (ok && rx_buf != NULL && data_len > 0) {
        int actual = ctrl_actual_bytes;
        if (actual > (int)sizeof(usb_setup_packet_t)) {
            size_t payload_len = (size_t)actual - sizeof(usb_setup_packet_t);
            if (payload_len > data_len) {
                payload_len = data_len;
            }
            memcpy(rx_buf, ctrl->data_buffer + sizeof(usb_setup_packet_t), payload_len);
            if (out_rx_len != NULL) {
                *out_rx_len = payload_len;
            }
        }
    }

    usb_host_transfer_free(ctrl);

    return ok;
}

// 對裝置送 CLEAR_FEATURE(ENDPOINT_HALT)，同步重置裝置端點狀態與 DATA0/DATA1 toggle
bool send_clear_halt(uint8_t ep) {

    return send_control_request(
        0x02,   // Host→Device, Standard, Endpoint
        0x01,   // CLEAR_FEATURE
        0,      // ENDPOINT_HALT
        ep,
        NULL,
        0,
        NULL
    );
}

// 對印表機送 USB Printer Class SOFT_RESET，清除殘留的半份列印工作。
// 先依 Printer Class 1.1 送 0x21（Interface），若失敗且裝置仍在線則退回 1.0 / usblp 的 0x23（Other）。
bool send_printer_soft_reset() {

    if (dev_hdl == NULL || dev_gone_pending || system_fault) {
        return false;
    }

    uint8_t used_req_type = 0x21;

    bool ok = send_control_request(
        0x21,          // Host→Device, Class, Interface（Printer Class 1.1）
        0x02,          // SOFT_RESET
        0,
        printer_iface,
        NULL,
        0,
        NULL
    );

    if (!ok && !dev_gone_pending && !system_fault) {
        used_req_type = 0x23;
        ok = send_control_request(
            0x23,      // Host→Device, Class, Other（Printer Class 1.0 / usblp）
            0x02,      // SOFT_RESET
            0,
            printer_iface,
            NULL,
            0,
            NULL
        );
    }

    if (ok) {
        srv_log_printf("[USB] Printer SOFT_RESET (0x%02X): OK\n", used_req_type);
    } else {
        srv_log_println("[USB] Printer SOFT_RESET (0x21/0x23): FAIL");
    }

    return ok;
}

#if ENABLE_PORT_STATUS_POLL
// 透過 USB Printer Class GET_PORT_STATUS 查詢硬體狀態（Bit5: PaperEmpty, Bit4: Selected, Bit3: NotError）
static bool query_printer_port_status() {

    if (dev_hdl == NULL || dev_gone_pending || system_fault || !port_status_supported) {
        return false;
    }

    uint8_t st = 0;
    size_t rx_len = 0;

    bool ok = send_control_request(
        0xA1,          // Device→Host, Class, Interface
        0x01,          // GET_PORT_STATUS
        0,
        printer_iface,
        &st,
        1,
        &rx_len
    );

    if (system_fault || dev_gone_pending) {
        return false;
    }

    if (!ok || rx_len < 1) {
        port_status_fail_count++;
        if (port_status_fail_count >= PORT_STATUS_MAX_FAILS) {
            port_status_supported = false;
            port_status_valid = false;
            srv_log_println("[P1006] 印表機不支援 GET_PORT_STATUS，已停用硬體狀態輪詢。");
        }
        return false;
    }

    bool prev_valid = port_status_valid;
    uint8_t prev_st = port_status_byte;
    port_status_byte = st;
    port_status_valid = true;
    port_status_fail_count = 0;

    // 僅於狀態發生變化（缺紙或錯誤出現／解除）時寫入日誌，避免洗版
    uint8_t mask = 0x38;  // PaperEmpty(0x20) | Selected(0x10) | NotError(0x08)
    if (!prev_valid || ((prev_st & mask) != (st & mask))) {
        bool paper_empty = (st & 0x20) != 0;
        bool selected = (st & 0x10) != 0;
        bool has_error = (st & 0x08) == 0;
        srv_log_printf(
            "[P1006] 硬體狀態變更 (0x%02X)：paper=%s, selected=%s, error=%s\n",
            (unsigned)st,
            paper_empty ? "EMPTY" : "ok",
            selected ? "yes" : "no",
            has_error ? "YES" : "no"
        );
    }

    return true;
}

static void format_port_status_str(char* out, size_t out_size) {

    if (!port_status_supported) {
        snprintf(out, out_size, "unsupported");
        return;
    }
    if (!port_status_valid) {
        snprintf(out, out_size, "unknown");
        return;
    }

    bool paper_empty = (port_status_byte & 0x20) != 0;
    bool selected = (port_status_byte & 0x10) != 0;
    bool has_error = (port_status_byte & 0x08) == 0;

    if (paper_empty && has_error) {
        snprintf(out, out_size, "PAPER_EMPTY+ERROR (0x%02X)", (unsigned)port_status_byte);
    } else if (paper_empty) {
        snprintf(out, out_size, "PAPER_EMPTY (0x%02X)", (unsigned)port_status_byte);
    } else if (has_error) {
        snprintf(out, out_size, "ERROR (0x%02X)", (unsigned)port_status_byte);
    } else if (!selected) {
        snprintf(out, out_size, "NOT_SELECTED (0x%02X)", (unsigned)port_status_byte);
    } else {
        snprintf(out, out_size, "OK (0x%02X)", (unsigned)port_status_byte);
    }
}
#endif

// 透過 USB Printer Class GET_DEVICE_ID 檢查 HP P1006 是否已載入韌體（含 "FWVER:"）
FwQueryResult query_printer_fw_loaded() {

    uint8_t raw[USB_DEVID_MAX_LEN];
    size_t rx_len = 0;

    // USB Printer Class 1.1: GET_DEVICE_ID 的 wIndex 高位元組為 interface，低位元組為 alt setting (0)
    bool ok = send_control_request(
        0xA1,                                  // Device→Host, Class, Interface
        0x00,                                  // GET_DEVICE_ID
        0,                                     // config_index = 0
        (uint16_t)printer_iface << 8,          // (interface << 8) | alternate_setting
        raw,
        sizeof(raw),
        &rx_len
    );

    if (!ok || rx_len <= 2) {
        srv_log_printf(
            "[P1006] GET_DEVICE_ID 查詢失敗（status=%d, len=%u）。\n",
            (int)ctrl_status,
            (unsigned)rx_len
        );
        return FW_QUERY_FAILED;
    }

    // 前 2 bytes 為 big-endian 總長度（含這 2 bytes）
    uint16_t declared_len = ((uint16_t)raw[0] << 8) | raw[1];

    bool length_ok = (declared_len > 2 && declared_len <= rx_len);

    // 長度可信就用宣告長度，否則退而用實際收到的內容
    size_t str_len = length_ok ? (size_t)(declared_len - 2) : (rx_len - 2);

    char id_str[USB_DEVID_MAX_LEN + 1];
    memcpy(id_str, raw + 2, str_len);
    id_str[str_len] = '\0';

    srv_log_printf("[P1006] Device ID: %s\n", id_str);

    // 已經看到 FWVER：不論長度是否異常都可以確定已載入
    const char* fwver_pos = strstr(id_str, "FWVER:");
    if (fwver_pos != NULL) {
#if ENABLE_STATUS_SERVER
        fwver_pos += 6; // 略過 "FWVER:"
        size_t i = 0;
        while (
            fwver_pos[i] != '\0' &&
            fwver_pos[i] != ';' &&
            i < sizeof(cached_fwver) - 1
        ) {
            cached_fwver[i] = fwver_pos[i];
            i++;
        }
        cached_fwver[i] = '\0';
#endif
        return FW_QUERY_LOADED;
    }

    // 沒看到 FWVER，但長度不可信：可能只是被截掉，不能判定「未載入」
    if (!length_ok) {
        srv_log_printf(
            "[P1006] Device ID 長度異常（declared=%u, rx=%u），無法確認是否已載入。\n",
            (unsigned)declared_len,
            (unsigned)rx_len
        );
        return FW_QUERY_FAILED;
    }

#if ENABLE_STATUS_SERVER
    snprintf(cached_fwver, sizeof(cached_fwver), "not_loaded");
#endif

    return FW_QUERY_NOT_LOADED;
}

// =====================================================
// 安全取消 USB 傳輸
//
// 取消後透過 pump_until 同步等待 transfer callback 執行，才能重用緩衝區；
// 若超過逾時上限仍無回呼，執行自癒重啟（達上限則進入故障保護狀態）。
// =====================================================
bool cancel_usb_transfer() {

    if (!transfer_in_flight) {
        return true;
    }

    srv_log_println("[USB] 正在取消 USB 傳輸...");

    if (dev_hdl != NULL) {

        esp_err_t halt_err =
            usb_host_endpoint_halt(dev_hdl, printer_ep_out);

        esp_err_t flush_err =
            usb_host_endpoint_flush(dev_hdl, printer_ep_out);

        srv_log_printf(
            "[USB] Halt: %s, Flush: %s\n",
            esp_err_to_name(halt_err),
            esp_err_to_name(flush_err)
        );
    }

    if (!pump_until(transfer_done, USB_CANCEL_TIMEOUT_MS, false, false)) {

        srv_log_println("[USB] 取消回呼逾時。");

        // 傳輸緩衝區仍可能被底層使用，不能繼續；重啟是唯一安全的做法。
        // 若已達重啟上限，selfheal_restart 會進入故障保護狀態並返回。
        selfheal_restart("USB 取消回呼逾時");

        return false;
    }

    srv_log_println("[USB] 傳輸取消回呼已完成。");

    // 只有裝置仍在線上，才同步清除印表機與主機端點狀態。
    if (dev_hdl != NULL && !dev_gone_pending && !system_fault) {

        // 先對印表機送 CLEAR_FEATURE(ENDPOINT_HALT)，讓裝置端的 DATA0/DATA1 toggle 與主機同步
        bool feature_ok = send_clear_halt(printer_ep_out);

        if (system_fault || dev_gone_pending) {
            return false;
        }

        // Fail-Closed：印表機端未成功清除 HALT 時，不可視為端點已安全恢復，
        // 直接回傳 false 交由呼叫端執行自癒重啟，避免 DATA0/DATA1 失步。
        if (!feature_ok) {
            srv_log_println("[USB] Cancel Clear Halt: FAIL");
            return false;
        }

        esp_err_t toggle_err =
            usb_host_endpoint_reset_data_toggle(dev_hdl, printer_ep_out);

        esp_err_t clear_err =
            usb_host_endpoint_clear(dev_hdl, printer_ep_out);

        srv_log_printf(
            "[USB] Cancel Clear Halt: OK, Reset Toggle: %s, Endpoint Clear: %s\n",
            esp_err_to_name(toggle_err),
            esp_err_to_name(clear_err)
        );

        return toggle_err == ESP_OK && clear_err == ESP_OK;
    }

    return true;
}

// 傳輸遇到 STALL / ERROR / OVERFLOW 或端點異常狀態後的恢復
bool recover_endpoint() {

    if (dev_hdl == NULL || dev_gone_pending || system_fault) {
        return false;
    }

    // 確保主機端點處於 HALTED 狀態（非 STALL 錯誤下未必已自動 halt）；
    // 僅允許 ESP_OK（成功停止）或 ESP_ERR_INVALID_STATE（原本已 HALTED），其餘錯誤視為恢復失敗。
    esp_err_t halt_err = usb_host_endpoint_halt(dev_hdl, printer_ep_out);

    if (halt_err != ESP_OK && halt_err != ESP_ERR_INVALID_STATE) {
        srv_log_printf(
            "[USB] Recover Halt 失敗：%s\n",
            esp_err_to_name(halt_err)
        );
        return false;
    }

    bool feature_ok = send_clear_halt(printer_ep_out);

    if (system_fault || dev_gone_pending) {
        return false;
    }

    if (!feature_ok) {
        srv_log_printf(
            "[USB] Recover Halt: %s, Clear Halt: FAIL\n",
            esp_err_to_name(halt_err)
        );
        return false;
    }

    esp_err_t toggle_err =
        usb_host_endpoint_reset_data_toggle(dev_hdl, printer_ep_out);

    esp_err_t clear_err =
        usb_host_endpoint_clear(dev_hdl, printer_ep_out);

    srv_log_printf(
        "[USB] Recover Halt: %s, Clear Halt: OK, Reset Toggle: %s, Endpoint Clear: %s\n",
        esp_err_to_name(halt_err),
        esp_err_to_name(toggle_err),
        esp_err_to_name(clear_err)
    );

    return toggle_err == ESP_OK && clear_err == ESP_OK;
}

// =====================================================
// USB 資料傳送
// timeout_ms：每個 chunk 等待完成的上限
// =====================================================
bool usb_send_data(
    const uint8_t* data,
    size_t len,
    uint32_t timeout_ms
) {

    if (
        system_fault ||
        dev_hdl == NULL ||
        printer_ep_out == 0 ||
        usb_tx_transfer == NULL ||
        dev_gone_pending
    ) {
        return false;
    }

    if (transfer_in_flight) {
        srv_log_println("[USB] 上一筆傳輸尚未完成。");
        return false;
    }

    // 僅於列印長等待（缺紙／卡紙）允許在 pump_until 內回應 /status、POST /cancel 與 AirPrint 控制輪詢
    bool allow_status = (printer_ready && timeout_ms > USB_FW_TIMEOUT_MS);

    size_t offset = 0;

    while (offset < len) {

        if (dev_hdl == NULL || dev_gone_pending) {
            return false;
        }

        if (allow_status && cancel_requested) {
            srv_log_println("[USB] 收到手動取消請求，略過後續資料塊。");
            return false;
        }

        size_t chunk = len - offset;

        if (chunk > USB_CHUNK_SIZE) {
            chunk = USB_CHUNK_SIZE;
        }

        memcpy(usb_tx_transfer->data_buffer, data + offset, chunk);

        usb_tx_transfer->device_handle = dev_hdl;
        usb_tx_transfer->bEndpointAddress = printer_ep_out;
        usb_tx_transfer->callback = transfer_cb;
        usb_tx_transfer->context = NULL;
        usb_tx_transfer->num_bytes = chunk;

        transfer_done = false;
        last_actual_bytes = 0;
        transfer_in_flight = true;

        esp_err_t err = usb_host_transfer_submit(usb_tx_transfer);

        if (err != ESP_OK) {

            transfer_in_flight = false;

            srv_log_printf(
                "[USB] Submit 失敗：%s\n",
                esp_err_to_name(err)
            );

            // 若端點殘留在 HALTED 狀態導致提交遭拒，嘗試恢復以避免後續工作全部失敗
            if (
                err == ESP_ERR_INVALID_STATE &&
                !dev_gone_pending &&
                !system_fault
            ) {
                if (!recover_endpoint() && !system_fault && !dev_gone_pending) {
                    selfheal_restart("Submit INVALID_STATE 端點恢復失敗");
                }
            }

            return false;
        }

        // 等待傳輸完成
        if (!pump_until(transfer_done, timeout_ms, true, allow_status)) {

            if (dev_gone_pending) {
                srv_log_println("[USB] 印表機離線，執行取消程序。");
            }
            else if (allow_status && cancel_requested) {
                srv_log_println("[USB] 收到手動取消請求，執行取消程序。");
            }
            else {
                srv_log_println("[USB] 傳輸逾時，執行取消程序。");
            }

            bool cancel_ok = cancel_usb_transfer();

            // 取消回呼逾時已由 cancel_usb_transfer 內部處理（重啟或進入故障保護）
            if (!cancel_ok && !system_fault && !dev_gone_pending) {
                selfheal_restart("取消傳輸後端點恢復失敗");
            }

            return false;
        }

        if (dev_gone_pending) {
            return false;
        }

        if (last_status != USB_TRANSFER_STATUS_COMPLETED) {

            srv_log_printf(
                "[USB] 傳輸狀態錯誤：%d\n",
                (int)last_status
            );

            // 不只 STALL，USB_TRANSFER_STATUS_ERROR / OVERFLOW 等錯誤在 DWC2 HCD 中
            // 同樣會使 Pipe 進入 HALTED；只要不是離線或已取消，一律嘗試恢復端點。
            if (
                last_status != USB_TRANSFER_STATUS_NO_DEVICE &&
                last_status != USB_TRANSFER_STATUS_CANCELED
            ) {
                if (!recover_endpoint() && !system_fault && !dev_gone_pending) {
                    selfheal_restart("USB 傳輸錯誤後端點恢復失敗");
                }
            }

            return false;
        }

        if (last_actual_bytes <= 0 || (size_t)last_actual_bytes > chunk) {
            srv_log_printf(
                "[USB] 實際傳送長度異常：%d / %u\n",
                last_actual_bytes,
                (unsigned)chunk
            );
            return false;
        }

        offset += (size_t)last_actual_bytes;
    }

    return true;
}
// =====================================================
// USB 印表機描述子掃描
// =====================================================
bool find_printer_endpoint(const usb_config_desc_t* config_desc) {

    if (config_desc == NULL) {
        return false;
    }

    uint16_t totalLength = config_desc->wTotalLength;

    if (totalLength < config_desc->bLength) {
        return false;
    }

    int offset = 0;

    const uint8_t* base = (const uint8_t*)config_desc;

    bool in_printer_iface = false;

    printer_iface = 0;
    printer_ep_out = 0;

    while (offset < totalLength) {

        // 至少要能讀取 descriptor 的前兩個欄位
        if (totalLength - offset < 2) {
            srv_log_println("[USB] 描述子資料不完整。");
            return false;
        }

        const usb_standard_desc_t* desc =
            (const usb_standard_desc_t*)(base + offset);

        // 防止 bLength 為 0 或描述子超出範圍
        if (
            desc->bLength < 2 ||
            desc->bLength > totalLength - offset
        ) {
            srv_log_println("[USB] 描述子長度錯誤。");
            return false;
        }

        if (desc->bDescriptorType == USB_B_DESCRIPTOR_TYPE_INTERFACE) {

            if (desc->bLength < sizeof(usb_intf_desc_t)) {
                return false;
            }

            const usb_intf_desc_t* intf = (const usb_intf_desc_t*)desc;

            // 只使用 Printer Class 的 Alternate Setting 0
            if (
                intf->bInterfaceClass == 0x07 &&
                intf->bAlternateSetting == 0
            ) {
                printer_iface = intf->bInterfaceNumber;
                in_printer_iface = true;
            } else {
                in_printer_iface = false;
            }

        } else if (
            in_printer_iface &&
            desc->bDescriptorType == USB_B_DESCRIPTOR_TYPE_ENDPOINT
        ) {

            if (desc->bLength < sizeof(usb_ep_desc_t)) {
                return false;
            }

            const usb_ep_desc_t* ep = (const usb_ep_desc_t*)desc;

            bool is_bulk = (ep->bmAttributes & 0x03) == 0x02;
            bool is_out = (ep->bEndpointAddress & 0x80) == 0;

            if (is_bulk && is_out) {
                printer_ep_out = ep->bEndpointAddress;
                return true;
            }
        }

        offset += desc->bLength;
    }

    return false;
}

// =====================================================
// USB 裝置事件回呼
// =====================================================
void client_event_cb(
    const usb_host_client_event_msg_t* event_msg,
    void* arg
) {

    if (event_msg == NULL) {
        return;
    }

    if (event_msg->event == USB_HOST_CLIENT_EVENT_NEW_DEV) {

        pending_new_dev_addr = event_msg->new_dev.address;

    } else if (event_msg->event == USB_HOST_CLIENT_EVENT_DEV_GONE) {

        if (
            dev_hdl != NULL &&
            event_msg->dev_gone.dev_hdl == dev_hdl
        ) {
            printer_ready = false;
            dev_gone_pending = true;
        }
    }
}

// =====================================================
// 清理 USB 裝置
// =====================================================
void cleanup_device() {

    printer_ready = false;
    fw_state = FW_STATE_IDLE;
    fw_probe_tries = 0;
    fw_verify_tries = 0;
#if ENABLE_STATUS_SERVER && ENABLE_PRINTER_SOFT_RESET
    manual_soft_reset_requested = false;
#endif

    stop_print_server();

    // 傳輸仍在進行時，不能釋放裝置。
    if (transfer_in_flight) {
        srv_log_println("[USB] 等待傳輸完成後再清理裝置。");
        return;
    }

    bool cleanup_failed = false;

    if (dev_hdl != NULL) {

        if (interface_claimed) {

            esp_err_t err = usb_host_interface_release(
                client_hdl,
                dev_hdl,
                printer_iface
            );

            srv_log_printf(
                "[USB] Interface Release: %s\n",
                esp_err_to_name(err)
            );

            if (err != ESP_OK) {
                cleanup_failed = true;
            }

            interface_claimed = false;
        }

        esp_err_t err = usb_host_device_close(client_hdl, dev_hdl);

        srv_log_printf("[USB] Device Close: %s\n", esp_err_to_name(err));

        if (err != ESP_OK) {
            cleanup_failed = true;
        }

        dev_hdl = NULL;
    }

    printer_ep_out = 0;
    printer_iface = 0;
    current_dev_addr = 0;

    dev_gone_pending = false;

#if ENABLE_STATUS_SERVER
    snprintf(cached_fwver, sizeof(cached_fwver), "unknown");
#endif
#if ENABLE_PORT_STATUS_POLL
    port_status_valid = false;
    port_status_supported = true;
    port_status_byte = 0;
    port_status_fail_count = 0;
    last_port_status_poll_ms = 0;
#endif

    // 正常離線下 release / close 均應回傳 ESP_OK；失敗代表底層仍佔用裝置資源，
    // 直接執行自癒重啟重置 USB Host，避免後續重插無法列舉。
    if (cleanup_failed) {
        srv_log_println("[USB] 裝置清理異常，嘗試自癒重啟。");
        if (!system_fault) {
            selfheal_restart("USB 裝置釋放或關閉失敗");
        }
        return;
    }

    srv_log_println("[USB] 裝置清理完成。");
}

// 尚未 claim 介面時的簡易關閉
static void close_device_quick() {

    bool close_failed = false;

    if (dev_hdl != NULL) {
        esp_err_t err = usb_host_device_close(client_hdl, dev_hdl);
        if (err != ESP_OK) {
            srv_log_printf(
                "[USB] Quick Device Close 失敗：%s\n",
                esp_err_to_name(err)
            );
            close_failed = true;
        }
        dev_hdl = NULL;
    }

    printer_ep_out = 0;
    printer_iface = 0;
    current_dev_addr = 0;

    if (close_failed && !system_fault) {
        selfheal_restart("USB 裝置簡易關閉失敗");
    }
}

// =====================================================
// 韌體狀態機輔助函式
// =====================================================
static void enter_fw_state(FwState next_state, uint32_t wait_ms) {

    fw_state = next_state;
    fw_state_start_ms = millis();
    fw_state_wait_ms = wait_ms;
}

static void mark_printer_ready() {

    fw_state = FW_STATE_IDLE;
    fw_retry_count = 0;
    fw_retry_pending = false;
    fw_upload_streak = 0;

    printer_ready = true;
    printer_ready_since_ms = millis();
#if ENABLE_PORT_STATUS_POLL
    port_status_valid = false;
    port_status_supported = true;
    port_status_fail_count = 0;
    // 讓 loop() 下一次迴圈立即查詢初始硬體狀態
    last_port_status_poll_ms = millis() - PORT_STATUS_POLL_INTERVAL_MS;
#endif

    srv_log_println("[P1006] 印表機就緒。");

    start_print_server();
#if ENABLE_MDNS && ENABLE_AIRPRINT
    if (mdns_running) {
        esp_netif_t* sta_netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
        if (sta_netif != NULL) {
            mdns_netif_action(sta_netif, MDNS_EVENT_ANNOUNCE_IP4);
        }
    }
#endif
}

#if P1006_SEND_FIRMWARE

// 釋放裝置並視情況排程重試；超過上限或已離線則維持 Port 9100 關閉
static void schedule_fw_reload(uint8_t dev_addr, bool device_gone) {

    cleanup_device();

    if (system_fault) {
        return;
    }

    if (device_gone) {
        srv_log_println(
            "[P1006] 印表機已離線，停止重試；重新連線後將自動重新偵測。"
        );
        return;
    }

    if (dev_addr != 0 && fw_retry_count < FW_MAX_RETRY) {

        fw_retry_count++;
        fw_retry_addr = dev_addr;
        fw_retry_start_ms = millis();
        fw_retry_pending = true;

        srv_log_printf(
            "[P1006] %d ms 後重試 (%d/%d)。\n",
            FW_RETRY_DELAY_MS,
            fw_retry_count,
            FW_MAX_RETRY
        );

    } else {

        srv_log_println(
            "[P1006] 重試已達上限，Port 9100 維持關閉。"
            "請重新開啟印表機電源或重新插拔 USB。"
        );
    }
}

// 傳送 sihpP1006.dl 韌體並進入 FWVER 驗證等待狀態
static void start_firmware_upload(uint8_t dev_addr) {

    if (sihpP1006_dl_len == 0) {
        srv_log_println("[P1006] 韌體資料無效，釋放裝置。");
        cleanup_device();
        return;
    }

    refresh_fw_upload_streak();

    // 防止印表機因供電／線材或韌體異常反覆掉線重列舉，造成無限重傳迴圈
    if (fw_upload_streak >= FW_UPLOAD_MAX_STREAK) {
        srv_log_printf(
            "[P1006] %lu ms 內連續上傳韌體已達上限（%d 次）仍未就緒，停止自動上傳。\n",
            (unsigned long)FW_UPLOAD_COOLDOWN_MS,
            FW_UPLOAD_MAX_STREAK
        );
        srv_log_println(
            "[P1006] Port 9100 維持關閉；請檢查 USB 線、供電或韌體檔，待冷卻期過後重新插拔。"
        );
        cleanup_device();
        return;
    }

    fw_upload_streak++;
    last_fw_upload_ms = millis();

    srv_log_printf(
        "[P1006] 開始傳送 sihpP1006.dl 韌體（連續第 %u/%d 次）...\n",
        (unsigned)fw_upload_streak,
        FW_UPLOAD_MAX_STREAK
    );

    bool fw_ok = usb_send_data(
        sihpP1006_dl,
        sihpP1006_dl_len,
        USB_FW_TIMEOUT_MS
    );

    if (fw_ok) {

        srv_log_println("[P1006] 韌體傳送完成，等待初始化後驗證 FWVER。");

        // 注意：這裡不可重置 fw_retry_count / fw_upload_streak，僅在確認 FWVER 後歸零。
        fw_verify_tries = 0;
        enter_fw_state(FW_STATE_VERIFY_WAIT, P1006_SETTLE_MS);

        srv_log_printf(
            "[P1006] 等待印表機初始化 %d ms...\n",
            P1006_SETTLE_MS
        );

    } else {

        srv_log_println("[P1006] 韌體傳送失敗。");

        if (system_fault) {
            return;
        }

        bool gone = dev_gone_pending;
        schedule_fw_reload(dev_addr, gone);
    }
}

#endif

// =====================================================
// 處理新插入的 USB 裝置
// =====================================================
void handle_new_device(uint8_t dev_addr) {

    if (client_hdl == NULL || system_fault) {
        return;
    }

    srv_log_println("[USB] 偵測到 USB 裝置。");

    esp_err_t err = usb_host_device_open(client_hdl, dev_addr, &dev_hdl);

    if (err != ESP_OK) {

        srv_log_printf(
            "[USB] Device Open 失敗：%s\n",
            esp_err_to_name(err)
        );

        dev_hdl = NULL;
        return;
    }

    current_dev_addr = dev_addr;

    // 取得裝置描述子
    const usb_device_desc_t* dev_desc = NULL;

    err = usb_host_get_device_descriptor(dev_hdl, &dev_desc);

    if (err != ESP_OK || dev_desc == NULL) {
        srv_log_println("[USB] 無法取得裝置描述子。");
        close_device_quick();
        return;
    }

    srv_log_printf(
        "[USB] VID: 0x%04X, PID: 0x%04X\n",
        dev_desc->idVendor,
        dev_desc->idProduct
    );

    // 二次防衛：只接受 HP P1006
    if (
        dev_desc->idVendor != HP_VID ||
        dev_desc->idProduct != P1006_PID
    ) {
        srv_log_println("[USB] 非 HP P1006，拒絕此裝置。");
        close_device_quick();
        return;
    }

    // 取得目前使用的組態描述子
    const usb_config_desc_t* config_desc = NULL;

    err = usb_host_get_active_config_descriptor(dev_hdl, &config_desc);

    if (err != ESP_OK || config_desc == NULL) {
        srv_log_println("[USB] 無法取得 USB Config Descriptor。");
        close_device_quick();
        return;
    }

    // 掃描 Printer Class 與 Bulk OUT
    if (!find_printer_endpoint(config_desc)) {
        srv_log_println("[USB] 找不到 Printer Bulk OUT 端點。");
        close_device_quick();
        return;
    }

    // 綁定印表機介面
    err = usb_host_interface_claim(client_hdl, dev_hdl, printer_iface, 0);

    if (err != ESP_OK) {

        srv_log_printf(
            "[USB] Interface Claim 失敗：%s\n",
            esp_err_to_name(err)
        );

        close_device_quick();
        return;
    }

    interface_claimed = true;

    srv_log_printf(
        "[USB] Interface：%d，Bulk OUT：0x%02X\n",
        printer_iface,
        printer_ep_out
    );

    // 讓裝置端 Data Toggle 與新配置的主機端 Pipe 一致從 DATA0 開始，
    // 避免無 USB Bus Reset 的韌體重試時發生首包遺失；
    // 採非致命記錄，以相容未載入韌體前 Boot ROM 可能拒絕 CLEAR_FEATURE 的情況。
    if (!send_clear_halt(printer_ep_out)) {
        srv_log_println("[USB] Claim 後 Clear Halt 失敗。");
    }

    if (system_fault) {
        return;
    }

    if (dev_gone_pending) {
        cleanup_device();
        return;
    }

    // =================================================
    // HP P1006 韌體檢查與載入（Fail-Closed，以 FWVER 為唯一依據）
    // =================================================
#if P1006_SEND_FIRMWARE

    FwQueryResult fw_query = query_printer_fw_loaded();

    if (system_fault) {
        return;
    }

    if (dev_gone_pending) {
        cleanup_device();
        return;
    }

    if (fw_query == FW_QUERY_LOADED) {

        srv_log_println("[P1006] 印表機已載入韌體（偵測到 FWVER），略過傳送。");
        fw_retry_count = 0;
        fw_retry_pending = false;

        enter_fw_state(FW_STATE_SETTLE_READY, P1006_SETTLE_MS);

        srv_log_printf(
            "[P1006] 等待印表機初始化 %d ms...\n",
            P1006_SETTLE_MS
        );
        return;

    } else if (fw_query == FW_QUERY_NOT_LOADED) {

        srv_log_println("[P1006] 印表機尚未載入韌體（無 FWVER），準備傳送。");
        start_firmware_upload(dev_addr);
        return;

    } else {

        // 查詢失敗：維持離線，不啟動 Port 9100，定時重新查詢
        srv_log_println("[P1006] 初始 Device ID 查詢失敗，維持離線並定期重查。");
        fw_probe_tries = 0;
        enter_fw_state(FW_STATE_PROBE_WAIT, FW_PROBE_INTERVAL_MS);
        return;
    }

#else

    srv_log_println("[P1006] 已設定略過韌體傳送。");
#if ENABLE_STATUS_SERVER
    snprintf(cached_fwver, sizeof(cached_fwver), "skipped");
#endif
    enter_fw_state(FW_STATE_SETTLE_READY, P1006_SETTLE_MS);

    srv_log_printf(
        "[P1006] 等待印表機初始化 %d ms...\n",
        P1006_SETTLE_MS
    );

#endif
}

// =====================================================
// 補掃開機前就已連接的 USB 裝置
// =====================================================
void scan_existing_devices() {

    if (client_hdl == NULL) {
        return;
    }

    uint8_t addr_list[8];
    int num_dev = 0;

    esp_err_t err = usb_host_device_addr_list_fill(
        sizeof(addr_list),
        addr_list,
        &num_dev
    );

    if (err != ESP_OK) {
        srv_log_printf(
            "[USB] 掃描既有裝置失敗：%s\n",
            esp_err_to_name(err)
        );
        return;
    }

    if (num_dev > 0) {

        srv_log_printf("[USB] 發現已連接的裝置：%d 個。\n", num_dev);

        // enum_filter_cb 已限定只列舉 HP P1006，取第一個即可
        pending_new_dev_addr = addr_list[0];
    }
}

// =====================================================
// USB Host 背景系統事件
// =====================================================
void usb_daemon_task(void* arg) {

    while (true) {

        uint32_t event_flags = 0;

        esp_err_t err = usb_host_lib_handle_events(
            portMAX_DELAY,
            &event_flags
        );

        if (err != ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        if (event_flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) {
            usb_host_device_free_all();
        }
    }
}

// =====================================================
// USB 列舉過濾回呼
// Arduino-ESP32 3.3.11 之後（含 Core 4.0.0）的預編譯 SDK 啟用了此功能，
// 此時 enum_filter_cb 為 NULL 會被視為「不列舉任何裝置」且不會有錯誤訊息。
// 若巨集不存在，直接讓編譯失敗，避免 NULL callback 導致裝置全部無法列舉。
// =====================================================
#ifndef CONFIG_USB_HOST_ENABLE_ENUM_FILTER_CALLBACK
#error "USB Host enum filter callback is required. Check Arduino-ESP32 Core 4.0.0 USB Host SDK configuration."
#endif

static bool enum_filter_cb(
    const usb_device_desc_t* dev_desc,
    uint8_t* bConfigurationValue
) {

    if (dev_desc == NULL) {
        return false;
    }

    // 僅允許列舉直連的 HP LaserJet P1006，避免非目標裝置進入後續流程
    if (
        dev_desc->idVendor != HP_VID ||
        dev_desc->idProduct != P1006_PID
    ) {
        return false;
    }

    // 本程式限定 HP P1006，已確認使用 Configuration 1（IDF 預設值亦為 1）
    if (bConfigurationValue != NULL) {
        *bConfigurationValue = 1;
    }

    return true;
}

// =====================================================
// USB Host 初始化
// =====================================================
bool init_usb_host() {

    usb_host_config_t host_config = {};

    host_config.skip_phy_setup = false;
    host_config.intr_flags = ESP_INTR_FLAG_LEVEL1;
    host_config.enum_filter_cb = enum_filter_cb;

    esp_err_t err = usb_host_install(&host_config);

    if (err != ESP_OK) {
        srv_log_printf(
            "[USB] Host Install 失敗：%s\n",
            esp_err_to_name(err)
        );
        return false;
    }

    srv_log_println("[USB] Host Install 成功。");
    srv_log_println("[USB] SDK 支援 usb_host_endpoint_reset_data_toggle()（已於編譯期強制檢查）。");

    // 啟動 USB Host Daemon
    BaseType_t taskResult = xTaskCreatePinnedToCore(
        usb_daemon_task,
        "usb_daemon",
        4096,
        NULL,
        2,
        NULL,
        0
    );

    if (taskResult != pdPASS) {
        srv_log_println("[USB] USB Daemon Task 建立失敗。");
        usb_host_uninstall();
        return false;
    }

    // 註冊 USB Host Client
    usb_host_client_config_t client_config = {};

    client_config.is_synchronous = false;
    client_config.max_num_event_msg = 8;
    client_config.async.client_event_callback = client_event_cb;
    client_config.async.callback_arg = NULL;

    err = usb_host_client_register(&client_config, &client_hdl);

    if (err != ESP_OK) {

        srv_log_printf(
            "[USB] Client Register 失敗：%s\n",
            esp_err_to_name(err)
        );

        client_hdl = NULL;
        // Host 與 Daemon Task 交由後續重啟回收
        return false;
    }

    // 預先配置 USB Transfer
    err = usb_host_transfer_alloc(USB_CHUNK_SIZE, 0, &usb_tx_transfer);

    if (err != ESP_OK || usb_tx_transfer == NULL) {

        srv_log_printf(
            "[USB] Transfer Alloc 失敗：%s\n",
            esp_err_to_name(err)
        );

        if (client_hdl != NULL) {
            usb_host_client_deregister(client_hdl);
            client_hdl = NULL;
        }
        usb_tx_transfer = NULL;
        // Host 與 Daemon Task 交由後續重啟回收
        return false;
    }

    srv_log_println("[USB] USB Host 初始化完成。");

    return true;
}

// =====================================================
// PSRAM 列印緩衝佇列（Spooler 環形緩衝）
// 注意：不可將 PSRAM 指標直接交給 usb_host_transfer_submit()，
//       一律於送出前複製進內部 DMA 緩衝（usb_tx_transfer->data_buffer）。
// =====================================================
#if ENABLE_PSRAM_SPOOLER

static void spool_reset() {

    spool_head = 0;
    spool_tail = 0;
    spool_used = 0;
}

// 複製最多 len bytes 到 dst，但暫不推進 spool_tail（待 USB 完成回呼才 consume）
static void spool_peek_copy(uint8_t* dst, size_t len) {

    size_t first = spool_cap - spool_tail;
    if (first > len) {
        first = len;
    }
    memcpy(dst, spool_buf + spool_tail, first);
    if (len > first) {
        memcpy(dst + first, spool_buf, len - first);
    }
}

static void spool_consume(size_t len) {

    if (len > spool_used) {
        len = spool_used;
    }
    spool_tail = (spool_tail + len) % spool_cap;
    spool_used -= len;
}

static void init_psram_spooler() {

    if (!psramFound()) {
        spool_buf = NULL;
        spool_cap = 0;
        srv_log_println("[SPOOL] 未偵測到 PSRAM，改用直接串流模式。");
        return;
    }

    size_t largest = heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM);
    if (largest <= SPOOL_RESERVE_PSRAM_BYTES) {
        spool_buf = NULL;
        spool_cap = 0;
        srv_log_printf(
            "[SPOOL] 可用 PSRAM 連續空間不足（%u KB），改用直接串流模式。\n",
            (unsigned)(largest / 1024U)
        );
        return;
    }

    size_t target = largest - SPOOL_RESERVE_PSRAM_BYTES;
    if (target > SPOOL_MAX_BYTES) {
        target = SPOOL_MAX_BYTES;
    }
    target = (target / USB_CHUNK_SIZE) * USB_CHUNK_SIZE;

    if (target < SPOOL_MIN_BYTES) {
        spool_buf = NULL;
        spool_cap = 0;
        srv_log_printf(
            "[SPOOL] 目標緩衝小於門檻（%u KB < %u KB），改用直接串流模式。\n",
            (unsigned)(target / 1024U),
            (unsigned)(SPOOL_MIN_BYTES / 1024U)
        );
        return;
    }

    spool_buf = (uint8_t*)heap_caps_malloc(target, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (spool_buf != NULL) {
        spool_cap = target;
        spool_reset();
        srv_log_printf(
            "[SPOOL] PSRAM 列印緩衝佇列已啟用：%u KB（可用 PSRAM：%u KB）。\n",
            (unsigned)(spool_cap / 1024U),
            (unsigned)(largest / 1024U)
        );
    } else {
        spool_cap = 0;
        srv_log_println("[SPOOL] PSRAM 緩衝配置失敗，改用直接串流模式。");
    }
}

// 共用背景 USB Bulk OUT 完成輪詢、逾時與停頓期間硬體狀態檢查（供 Port 9100 Spooler 與 AirPrint 共用）
static bool spool_usb_poll_tx(
    SpoolUsbTxState& tx,
    const char* log_tag,
    const char* recover_err_ctx,
    bool* out_did_work
) {
    if (tx.pending && transfer_done) {
        tx.pending = false;

        if (dev_gone_pending) {
            srv_log_printf("%s 印表機離線，中止工作。\n", log_tag);
            return false;
        }
        if (last_status != USB_TRANSFER_STATUS_COMPLETED) {
            srv_log_printf("[USB] 傳輸狀態錯誤：%d\n", (int)last_status);
            if (
                last_status != USB_TRANSFER_STATUS_NO_DEVICE &&
                last_status != USB_TRANSFER_STATUS_CANCELED
            ) {
                if (!recover_endpoint() && !system_fault && !dev_gone_pending) {
                    selfheal_restart(recover_err_ctx);
                }
            }
            return false;
        }
        if (last_actual_bytes <= 0 || (size_t)last_actual_bytes > tx.inflight_len) {
            srv_log_printf(
                "[USB] 實際傳送長度異常：%d / %u\n",
                last_actual_bytes,
                (unsigned)tx.inflight_len
            );
            return false;
        }

        spool_consume((size_t)last_actual_bytes);
        job_tx_bytes += (uint64_t)last_actual_bytes;
        tx.inflight_len = 0;
        if (out_did_work != NULL) {
            *out_did_work = true;
        }
    }

    if (tx.pending && (millis() - tx.start_ms >= USB_PRINT_TIMEOUT_MS)) {
        srv_log_printf("%s USB 傳輸逾時，中止工作。\n", log_tag);
        return false;
    }

#if ENABLE_PORT_STATUS_POLL
    // 若單筆 USB 傳輸等待超過 3 秒（疑似缺紙或卡紙），透過獨立 EP0 查詢硬體狀態
    if (
        tx.pending &&
        port_status_supported &&
        (millis() - tx.start_ms >= PORT_STATUS_STALL_POLL_MS) &&
        (millis() - last_port_status_poll_ms >= PORT_STATUS_POLL_INTERVAL_MS)
    ) {
        last_port_status_poll_ms = millis();
        query_printer_port_status();
        if (system_fault || dev_gone_pending) {
            return false;
        }
    }
#endif

    return true;
}

// 共用背景 USB Bulk OUT 下一塊提交（從 PSRAM 複製到內部 DMA 緩衝並提交）
static bool spool_usb_submit_next(
    SpoolUsbTxState& tx,
    bool flush_now,
    const char* submit_err_ctx,
    bool* out_did_work
) {
    if (!tx.pending && !transfer_in_flight && spool_used > 0) {
        if (flush_now || spool_used >= USB_CHUNK_SIZE) {
            size_t chunk = (spool_used > USB_CHUNK_SIZE) ? USB_CHUNK_SIZE : spool_used;
            spool_peek_copy(usb_tx_transfer->data_buffer, chunk);

            usb_tx_transfer->device_handle = dev_hdl;
            usb_tx_transfer->bEndpointAddress = printer_ep_out;
            usb_tx_transfer->callback = transfer_cb;
            usb_tx_transfer->context = NULL;
            usb_tx_transfer->num_bytes = chunk;

            transfer_done = false;
            last_actual_bytes = 0;
            transfer_in_flight = true;

            esp_err_t err = usb_host_transfer_submit(usb_tx_transfer);
            if (err != ESP_OK) {
                transfer_in_flight = false;
                srv_log_printf("[USB] Submit 失敗：%s\n", esp_err_to_name(err));
                if (err == ESP_ERR_INVALID_STATE && !dev_gone_pending && !system_fault) {
                    if (!recover_endpoint() && !system_fault && !dev_gone_pending) {
                        selfheal_restart(submit_err_ctx);
                    }
                }
                return false;
            }

            tx.pending = true;
            tx.inflight_len = chunk;
            tx.start_ms = millis();
            tx.started = true;
            if (out_did_work != NULL) {
                *out_did_work = true;
            }
        }
    }

    return true;
}

#endif

// 共用工作結束前 USB Bulk OUT 傳輸收尾（取消殘留 in-flight 或對錯誤收尾補做防禦性端點恢復）
#if ENABLE_PSRAM_SPOOLER || ENABLE_AIRPRINT
static void usb_job_abort_cleanup(
    bool& tx_pending,
    const char* cancel_err_ctx,
    const char* recover_err_ctx
) {
    if (transfer_in_flight) {
        bool cancel_ok = cancel_usb_transfer();
        tx_pending = false;
        if (!cancel_ok && !system_fault && !dev_gone_pending) {
            selfheal_restart(cancel_err_ctx);
        }
    } else if (tx_pending) {
        tx_pending = false;
        // 防禦性處理：若上一筆 DMA 恰巧以錯誤收尾同時又撞上 cancel_requested，
        // 補執行 recover_endpoint() 確保 Bulk OUT 端點不殘留 HALTED。
        if (
            transfer_done &&
            last_status != USB_TRANSFER_STATUS_COMPLETED &&
            last_status != USB_TRANSFER_STATUS_NO_DEVICE &&
            last_status != USB_TRANSFER_STATUS_CANCELED &&
            !system_fault &&
            !dev_gone_pending
        ) {
            if (!recover_endpoint() && !system_fault && !dev_gone_pending) {
                selfheal_restart(recover_err_ctx);
            }
        }
    }
}
#endif

// =====================================================
// 執行印表機 SOFT_RESET、端點同步與韌體存在確認（Fail-Closed）
// 供異常／手動取消收尾，以及網頁手動 POST /soft-reset 共用。
// =====================================================
#if ENABLE_PRINTER_SOFT_RESET
static void perform_printer_soft_reset() {

    if (dev_hdl == NULL || dev_gone_pending || system_fault) {
        return;
    }

    if (send_printer_soft_reset()) {

        // 給印表機 500ms 完成重置，同時持續處理 USB 事件與餵狗；
        // 若裝置在重置過程中斷線，pump_until 會提前返回。
        pump_until(dev_gone_pending, 500, false, false);

        if (system_fault || dev_gone_pending) {
            return;
        }

        // SOFT_RESET 可能重置印表機端 Bulk 端點狀態與 Data Toggle，
        // 補執行 recover_endpoint() 確保主機與裝置端 toggle 同步。
        if (!recover_endpoint()) {
            if (!system_fault && !dev_gone_pending) {
                selfheal_restart("SOFT_RESET 後端點恢復失敗");
            }
            return;
        }

#if P1006_SEND_FIRMWARE

        // 確認韌體是否還在（P1006 實機確認 SOFT_RESET 會保留韌體，此處仍維持 Fail-Closed 複查）
        FwQueryResult after_reset = query_printer_fw_loaded();

        if (system_fault || dev_gone_pending) {
            return;
        }

        if (after_reset == FW_QUERY_NOT_LOADED) {

            srv_log_println(
                "[P1006] SOFT_RESET 後韌體消失，直接重新載入。"
            );

            printer_ready = false;
            stop_print_server();

            fw_retry_count = 0;
            fw_retry_pending = false;
            start_firmware_upload(current_dev_addr);

        } else if (after_reset == FW_QUERY_FAILED) {

            srv_log_println(
                "[P1006] SOFT_RESET 後 Device ID 查詢失敗，先關閉 Port 9100 並重查。"
            );

            printer_ready = false;
            stop_print_server();

            fw_probe_tries = 0;
            enter_fw_state(FW_STATE_PROBE_WAIT, FW_PROBE_INTERVAL_MS);
        }

#endif
    } else {
        // Fail-Closed：SOFT_RESET 失敗且裝置仍在線上，不可繼續接收下一份列印工作
        if (!system_fault && !dev_gone_pending) {
            selfheal_restart("Printer SOFT_RESET 失敗");
        }
        return;
    }
}
#endif

// =====================================================
// 列印工作收尾統計與必要時的印表機重置（供 Spooler 與直接串流共用）
// =====================================================
static void finalize_print_job(
    PrintJobResult job_result,
    uint64_t total_bytes,
    bool usb_started,
    bool canceled_by_user,
    IPAddress client_ip,
    uint32_t duration_ms,
    uint8_t source_code
) {

    const char* src_tag = (source_code == 1) ? "[IPP]" : "[TCP]";

    if (job_result == JOB_COMPLETED) {

        if (total_bytes == 0) {
            srv_log_printf("%s 空連線（沒有任何資料），略過。\n", src_tag);
            return;
        }

#if ENABLE_STATUS_SERVER || ENABLE_NVS_HISTORY
        stat_jobs_completed++;
        stat_total_print_bytes += total_bytes;
        stat_last_job_bytes = total_bytes;
        stat_last_job_result = "COMPLETED";
#endif
        record_print_history(client_ip, total_bytes, duration_ms, "COMPLETED", source_code);

        srv_log_printf(
            "%s 列印完成（來源 %u.%u.%u.%u，%llu bytes，耗時 %.1f s）。\n",
            src_tag,
            (unsigned)client_ip[0],
            (unsigned)client_ip[1],
            (unsigned)client_ip[2],
            (unsigned)client_ip[3],
            (unsigned long long)total_bytes,
            (double)duration_ms / 1000.0
        );

        // 成功完成一份有資料的工作，證明系統運作正常
        rtc_selfheal_count = 0;

    } else if (job_result == JOB_IDLE_ENDED) {

#if ENABLE_STATUS_SERVER || ENABLE_NVS_HISTORY
        stat_jobs_idle_ended++;
        stat_total_print_bytes += total_bytes;
        stat_last_job_bytes = total_bytes;
        stat_last_job_result = "IDLE_ENDED";
#endif
        record_print_history(client_ip, total_bytes, duration_ms, "IDLE_ENDED", source_code);

        // 客戶端未主動關閉連線而閒置逾時：不歸零自癒計數，也不誤觸 SOFT_RESET
        srv_log_printf(
            "%s 客戶端未關閉連線，閒置逾時後結束，已傳送 %llu bytes。\n",
            src_tag,
            (unsigned long long)total_bytes
        );

    } else {

        if (total_bytes == 0 && !usb_started) {
            if (canceled_by_user) {
#if ENABLE_STATUS_SERVER || ENABLE_NVS_HISTORY
                stat_last_job_bytes = 0;
                stat_last_job_result = "CANCELED";
#endif
                record_print_history(client_ip, 0, duration_ms, "CANCELED", source_code);
                srv_log_printf("%s 本次連線未傳送任何列印資料（手動取消）。\n", src_tag);
            } else {
                srv_log_printf("%s 本次連線未傳送任何列印資料。\n", src_tag);
            }
            return;
        }

        const char* fail_label = canceled_by_user ? "CANCELED" : "FAILED";
#if ENABLE_STATUS_SERVER || ENABLE_NVS_HISTORY
        stat_jobs_failed++;
        stat_total_print_bytes += total_bytes;
        stat_last_job_bytes = total_bytes;
        stat_last_job_result = fail_label;
#endif
        record_print_history(client_ip, total_bytes, duration_ms, fail_label, source_code);

        srv_log_printf(
            "%s 本次列印工作未完整傳送（%s，已完整送出 %llu bytes）。\n",
            src_tag,
            canceled_by_user ? "手動取消" : "異常中斷",
            (unsigned long long)total_bytes
        );

#if ENABLE_PRINTER_SOFT_RESET
        // 已開始送出列印資料才中斷：對印表機送 SOFT_RESET 清除殘留緩衝，
        // 避免下一份列印工作卡住或印出亂碼。
        perform_printer_soft_reset();
#endif
    }
}

// =====================================================
// AirPrint（Port 631 IPP）與既有 USB / PSRAM Spooler 的協作橋接
// =====================================================
#if ENABLE_AIRPRINT

static bool ap_is_ip_allowed(IPAddress ip) {
#if ENABLE_IP_WHITELIST
    for (size_t i = 0; i < sizeof(ALLOWED_IPS) / sizeof(ALLOWED_IPS[0]); i++) {
        if (ALLOWED_IPS[i] == ip) {
            return true;
        }
    }
    return false;
#else
    (void)ip;
    return true;
#endif
}

static bool ap_is_printer_ready() {
    return printer_ready && !system_fault && dev_hdl != NULL && !dev_gone_pending;
}

static bool ap_is_system_fault() {
    return system_fault;
}

static bool ap_is_usb_job_active() {
    return job_active || transfer_in_flight;
}

static bool ap_is_cancel_requested() {
    return cancel_requested;
}

static void ap_request_cancel() {
    if (job_active) {
        cancel_requested = true;
    }
}

static uint8_t ap_get_hw_alert_flags() {
#if ENABLE_PORT_STATUS_POLL
    if (!port_status_valid) {
        return 0;
    }
    uint8_t flags = 0;
    if ((port_status_byte & 0x20) != 0) flags |= 0x01; // PAPER_EMPTY
    if ((port_status_byte & 0x08) == 0) flags |= 0x02; // ERROR
    return flags;
#else
    return 0;
#endif
}

static void ap_get_toner_settings(uint8_t* out_density, bool* out_economode) {
    if (out_density) {
        *out_density = airprint_density;
    }
    if (out_economode) {
        *out_economode = airprint_economode;
    }
}

#if ENABLE_PSRAM_SPOOLER
static bool ap_usb_step_tx(bool flush_now);
#endif

static void ap_poll_control_throttled() {
    unsigned long now = millis();
    if (now - ap_last_ctrl_poll_ms >= 30) {
        ap_last_ctrl_poll_ms = now;
        airprint_server_poll_control();
    }
}

static void ap_pump_system(bool poll_http) {
    if (ap_in_pump) {
        return;
    }
    ap_in_pump = true;
    feed_watchdog();
    if (client_hdl != NULL) {
        usb_host_client_handle_events(client_hdl, 0);
    }
#if ENABLE_PSRAM_SPOOLER
    // AirPrint 轉碼期間同步推進 PSRAM 佇列至 USB，避免剩餘資料等到下一個 64KB chunk 才送出
    if (job_phase == JOB_PHASE_AIRPRINT && ap_using_spool && !ap_usb_failed) {
        ap_usb_step_tx(false);
    }
#endif
#if ENABLE_STATUS_SERVER
    // 僅於列印進行中（job_active == true）才於此輪詢 Port 80，
    // 徹底阻斷非列印 IPP 請求期間因同時觸發 POST /ota 呼叫 airprint_server_stop() 導致重入。
    if (poll_http && job_active && (millis() - ap_last_status_poll_ms >= STATUS_JOB_POLL_INTERVAL_MS)) {
        ap_last_status_poll_ms = millis();
        handle_status_server();
    }
#else
    (void)poll_http;
#endif
    ap_in_pump = false;
}

static void ap_log_msg(const char* msg) {
    if (msg != NULL) {
        srv_log_printf("%s", msg);
    }
}

#if ENABLE_PSRAM_SPOOLER
// 驅動單步非阻塞 USB Bulk OUT（完成後才推進 spool_tail，與 JBIG1 編碼重疊）
static bool ap_usb_step_tx(bool flush_now) {
    if (ap_usb_failed) {
        return false;
    }
    if (cancel_requested || !printer_ready || dev_gone_pending || system_fault) {
        ap_usb_failed = true;
        return false;
    }

    if (!spool_usb_poll_tx(ap_usb_tx, "[IPP]", "AirPrint USB 傳輸錯誤後端點恢復失敗", NULL)) {
        ap_usb_failed = true;
        return false;
    }

    if (!spool_usb_submit_next(ap_usb_tx, flush_now, "AirPrint Submit INVALID_STATE 端點恢復失敗", NULL)) {
        ap_usb_failed = true;
        return false;
    }

    return true;
}
#endif

static bool ap_usb_job_begin(IPAddress peer_ip) {
    (void)peer_ip;
    if (!printer_ready || system_fault || dev_gone_pending || job_active || transfer_in_flight) {
        return false;
    }

    job_active = true;
    cancel_requested = false;
    job_phase = JOB_PHASE_AIRPRINT;
    job_rx_bytes = 0;
    job_tx_bytes = 0;

    ap_usb_tx = {false, 0, 0, false};
    ap_usb_failed = false;
#if ENABLE_STATUS_SERVER
    ap_last_status_poll_ms = millis();
#endif

#if ENABLE_PSRAM_SPOOLER
    if (spool_buf != NULL && spool_cap >= USB_CHUNK_SIZE) {
        spool_reset();
        ap_using_spool = true;
    } else {
        ap_using_spool = false;
    }
#else
    ap_using_spool = false;
#endif

    return true;
}

static bool ap_usb_job_write(const uint8_t* data, size_t len) {
    if (len == 0) {
        return true;
    }
    if (ap_usb_failed || cancel_requested || !printer_ready || dev_gone_pending || system_fault) {
        ap_usb_failed = true;
        return false;
    }

#if ENABLE_PSRAM_SPOOLER
    if (ap_using_spool) {
        size_t offset = 0;
        while (offset < len) {
            if (!ap_usb_step_tx(false)) {
                return false;
            }
            if (spool_used < spool_cap) {
                size_t space = spool_cap - spool_used;
                size_t contig = spool_cap - spool_head;
                size_t copy_n = len - offset;
                if (copy_n > space) copy_n = space;
                if (copy_n > contig) copy_n = contig;
                memcpy(spool_buf + spool_head, data + offset, copy_n);
                spool_head = (spool_head + copy_n) % spool_cap;
                spool_used += copy_n;
                offset += copy_n;
                continue;
            }
            // PSRAM 滿載：等待 USB 送出並保持系統與控制通道回應
            if (!ap_usb_step_tx(true)) {
                return false;
            }
            ap_pump_system(true);
            ap_poll_control_throttled();
            delay(1);
        }
        return ap_usb_step_tx(false);
    }
#endif

    ap_usb_tx.started = true;
    if (!usb_send_data(data, len, USB_PRINT_TIMEOUT_MS)) {
        ap_usb_failed = true;
        return false;
    }
    job_tx_bytes += (uint64_t)len;
    return true;
}

static void ap_usb_job_progress(uint64_t rx_bytes, int page, int line, int height) {
    (void)page;
    (void)line;
    (void)height;
    job_rx_bytes = rx_bytes;
}

static bool ap_usb_job_flush() {
#if ENABLE_PSRAM_SPOOLER
    if (ap_using_spool) {
        while (spool_used > 0 || ap_usb_tx.pending || transfer_in_flight) {
            ap_pump_system(true);
            ap_poll_control_throttled();
            if (!ap_usb_step_tx(true)) {
                return false;
            }
            if (ap_usb_tx.pending && !transfer_done) {
                delay(1);
            }
        }
    }
#endif
    return !ap_usb_failed && !cancel_requested && !dev_gone_pending && !system_fault;
}

static void ap_usb_job_end(bool ok, bool canceled, IPAddress peer_ip, uint32_t duration_ms, int pages) {
    (void)pages;

    usb_job_abort_cleanup(
        ap_usb_tx.pending,
        "AirPrint 取消傳輸後端點恢復失敗",
        "AirPrint 傳輸錯誤後端點恢復失敗"
    );

    uint64_t final_tx = job_tx_bytes;
    bool usb_started = ap_usb_tx.started;

#if ENABLE_PSRAM_SPOOLER
    if (ap_using_spool) {
        spool_reset();
    }
#endif
    ap_using_spool = false;
    ap_usb_tx = {false, 0, 0, false};
    ap_usb_failed = false;

    bool canceled_by_user = !system_fault && (canceled || cancel_requested);
    job_active = false;
    cancel_requested = false;
    job_phase = JOB_PHASE_IDLE;
    job_rx_bytes = 0;
    job_tx_bytes = 0;

    PrintJobResult res = (ok && !canceled_by_user) ? JOB_COMPLETED : JOB_FAILED;
    finalize_print_job(res, final_tx, usb_started, canceled_by_user, peer_ip, duration_ms, 1);
}

static void start_airprint() {
    if (system_fault || WiFi.status() != WL_CONNECTED || airprint_server_is_running()) {
        return;
    }
    init_airprint_uuid();
    static AirPrintBridge bridge;
    bridge.printer_name         = AIRPRINT_PRINTER_NAME;
    bridge.make_model           = AIRPRINT_MAKE_MODEL;
    bridge.mdns_hostname        = MDNS_HOSTNAME;
    bridge.uuid                 = airprint_uuid;
    bridge.device_id            = "MFG:Hewlett-Packard;MDL:HP LaserJet P1006;CMD:HBS,PJL,ACL;CLS:PRINTER;";
    bridge.ipp_port             = AIRPRINT_IPP_PORT;
#if ENABLE_STATUS_SERVER
    bridge.web_port             = STATUS_HTTP_PORT;
#else
    bridge.web_port             = 0;
#endif
    bridge.is_client_ip_allowed = ap_is_ip_allowed;
    bridge.is_printer_ready     = ap_is_printer_ready;
    bridge.is_system_fault      = ap_is_system_fault;
    bridge.is_usb_job_active    = ap_is_usb_job_active;
    bridge.is_cancel_requested  = ap_is_cancel_requested;
    bridge.request_cancel       = ap_request_cancel;
    bridge.get_hw_alert_flags   = ap_get_hw_alert_flags;
    bridge.get_toner_settings   = ap_get_toner_settings;
    bridge.pump_system          = ap_pump_system;
    bridge.log_msg              = ap_log_msg;
    bridge.usb_job_begin        = ap_usb_job_begin;
    bridge.usb_job_write        = ap_usb_job_write;
    bridge.usb_job_progress     = ap_usb_job_progress;
    bridge.usb_job_flush        = ap_usb_job_flush;
    bridge.usb_job_end          = ap_usb_job_end;

    airprint_server_start(&bridge);
}

#endif
// =====================================================
// 處理一個 TCP 列印工作（直接串流備援模式：無 PSRAM 時使用）
//
// TCP 資料先累積到 USB_CHUNK_SIZE（或短暫沒有新資料）才送 USB，
// 避免每個 ~1460 bytes 的 TCP 封包就觸發一次 USB 傳輸。
// =====================================================
void handle_print_job_direct(WiFiClient& client) {

    IPAddress job_client_ip = client.remoteIP();
    unsigned long job_start_ms = millis();

    job_active = true;
    cancel_requested = false;
#if ENABLE_STATUS_SERVER || ENABLE_AIRPRINT
    unsigned long last_status_poll_ms = millis();
#endif
    job_phase = JOB_PHASE_STREAMING;
    job_rx_bytes = 0;
    job_tx_bytes = 0;

    srv_log_printf(
        "[TCP] 收到新的列印工作（直接串流），來源：%u.%u.%u.%u\n",
        (unsigned)job_client_ip[0],
        (unsigned)job_client_ip[1],
        (unsigned)job_client_ip[2],
        (unsigned)job_client_ip[3]
    );

    size_t buf_len = 0;
    uint64_t total_bytes = 0;
    bool usb_started = false;
    bool peer_closed_cleanly = false;

    unsigned long lastDataTime = millis();
    unsigned long lastFillTime = millis();

    bool wifi_lost = false;
    unsigned long wifi_lost_since = 0;

    PrintJobResult job_result = JOB_COMPLETED;

    while (client.connected() || client.available() || buf_len > 0) {

        feed_watchdog();

        // 持續處理 USB 事件
        if (client_hdl != NULL) {
            usb_host_client_handle_events(client_hdl, 0);
        }

        if (cancel_requested) {
            srv_log_println("[TCP] 收到手動取消請求，中斷列印。");
            job_result = JOB_FAILED;
            break;
        }

        if (!printer_ready || dev_gone_pending) {
            srv_log_println("[TCP] 印表機離線，中斷列印。");
            job_result = JOB_FAILED;
            break;
        }

        // 每輪都更新 Wi-Fi 斷線計時，確保重連後即時收到資料時也能歸零
        if (WiFi.status() != WL_CONNECTED) {
            if (!wifi_lost) {
                wifi_lost = true;
                wifi_lost_since = millis();
            }
        } else {
            wifi_lost = false;
        }

        bool did_read = false;

        int avail = client.available();

        if (avail > 0 && buf_len < USB_CHUNK_SIZE) {

            size_t room = USB_CHUNK_SIZE - buf_len;
            size_t toRead = ((size_t)avail < room) ? (size_t)avail : room;

            int n = client.read(tcp_buf + buf_len, toRead);

            if (n > 0) {
                buf_len += (size_t)n;
                job_rx_bytes += (uint64_t)n;
                lastDataTime = millis();
                lastFillTime = lastDataTime;
                did_read = true;
            }
        }

        int remaining = client.available();

        bool full = (buf_len >= USB_CHUNK_SIZE);

        bool gap =
            buf_len > 0 &&
            remaining == 0 &&
            (millis() - lastFillTime >= TCP_FLUSH_GAP_MS);

        bool closing =
            buf_len > 0 &&
            remaining == 0 &&
            !client.connected();

        if (full || gap || closing) {

            // 在網路正常情況下收到對端關閉且準備送出最後一塊資料，標記為正常收尾，
            // 避免最後一次 USB 阻塞寫入期間 Wi-Fi 短暫閃斷被誤判為 JOB_FAILED。
            if (closing && !wifi_lost && WiFi.status() == WL_CONNECTED) {
                peer_closed_cleanly = true;
            }

            usb_started = true;

            if (!usb_send_data(tcp_buf, buf_len, USB_PRINT_TIMEOUT_MS)) {
                srv_log_println("[TCP] USB 傳送失敗。");
                job_result = JOB_FAILED;
                break;
            }

            total_bytes += (uint64_t)buf_len;
            job_tx_bytes = total_bytes;
            buf_len = 0;

            // USB 可能等了很久（缺紙等），閒置計時重新開始
            lastDataTime = millis();
            lastFillTime = lastDataTime;

#if ENABLE_STATUS_SERVER || ENABLE_AIRPRINT
            // 連續高速傳輸時仍定時檢查 Port 80 / AirPrint 控制通道，確保大檔中途也能即時收到取消請求
            if (millis() - last_status_poll_ms >= STATUS_JOB_POLL_INTERVAL_MS) {
                last_status_poll_ms = millis();
#if ENABLE_STATUS_SERVER
                handle_status_server();
#endif
#if ENABLE_AIRPRINT
                airprint_server_poll_control();
#endif
                if (cancel_requested) {
                    srv_log_println("[TCP] 收到手動取消請求，中斷列印。");
                    job_result = JOB_FAILED;
                    break;
                }
            }
#endif

            continue;
        }

        if (buf_len == 0 && remaining == 0) {

            // Wi-Fi 持續斷線超過寬限期才放棄，容忍短暫換頻道或訊號抖動
            if (wifi_lost && (millis() - wifi_lost_since >= WIFI_LOSS_GRACE_MS)) {
                srv_log_println("[Wi-Fi] 列印期間網路持續中斷，結束本次工作。");
                job_result = JOB_FAILED;
                break;
            }

            uint32_t idle_limit_ms =
                (total_bytes == 0) ? TCP_FIRST_BYTE_TIMEOUT_MS : TCP_IDLE_TIMEOUT_MS;

            if (millis() - lastDataTime > idle_limit_ms) {

                if (total_bytes == 0) {
                    srv_log_println("[TCP] 連線後一直沒有收到資料（首字逾時）。");
                    job_result = JOB_FAILED;
                } else {
                    job_result = JOB_IDLE_ENDED;
                }

                break;
            }

#if ENABLE_STATUS_SERVER || ENABLE_AIRPRINT
            // 等待電腦端 TCP 資料超過 500ms 時仍可回應 /status、POST /cancel 與 AirPrint 控制通道（依間隔節流）
            if (
                millis() - lastDataTime >= STATUS_PUMP_DELAY_MS &&
                millis() - last_status_poll_ms >= STATUS_JOB_POLL_INTERVAL_MS
            ) {
                last_status_poll_ms = millis();
#if ENABLE_STATUS_SERVER
                handle_status_server();
#endif
#if ENABLE_AIRPRINT
                airprint_server_poll_control();
#endif
                if (cancel_requested) {
                    srv_log_println("[TCP] 收到手動取消請求，中斷列印。");
                    job_result = JOB_FAILED;
                    break;
                }
            }
#endif
        }

        if (!did_read) {
            delay(1);
        }
    }

    client.stop();

    bool canceled_by_user = cancel_requested;
    if (canceled_by_user) {
        job_result = JOB_FAILED;
    }
    job_active = false;
    cancel_requested = false;
    job_phase = JOB_PHASE_IDLE;
    job_rx_bytes = 0;
    job_tx_bytes = 0;

    // 若 TCP 連線是因為網路中斷而提早中止，不可當成客戶端正常完成；
    // 但若已在網路正常時收齊最後一塊並收到對端 FIN，則不因後續 Wi-Fi 波動反悔。
    if (
        job_result == JOB_COMPLETED &&
        !peer_closed_cleanly &&
        (wifi_lost || WiFi.status() != WL_CONNECTED)
    ) {
        srv_log_println("[Wi-Fi] 工作結束時網路已中斷，視為失敗。");
        job_result = JOB_FAILED;
    }

    finalize_print_job(
        job_result,
        total_bytes,
        usb_started,
        canceled_by_user,
        job_client_ip,
        (uint32_t)(millis() - job_start_ms),
        0
    );
}

// =====================================================
// 處理一個 TCP 列印工作（PSRAM 環形緩衝佇列模式）
// 電腦端可快速把資料灌進 PSRAM 並結束連線，背景同步以非阻塞方式送往 USB。
// =====================================================
#if ENABLE_PSRAM_SPOOLER
void handle_print_job_spooled(WiFiClient& client) {

    IPAddress job_client_ip = client.remoteIP();
    unsigned long job_start_ms = millis();

    spool_reset();

    job_active = true;
    cancel_requested = false;
#if ENABLE_STATUS_SERVER || ENABLE_AIRPRINT
    unsigned long last_status_poll_ms = millis();
#endif
    job_phase = JOB_PHASE_RECEIVING;
    job_rx_bytes = 0;
    job_tx_bytes = 0;

    srv_log_printf(
        "[SPOOL] 收到新的列印工作，來源：%u.%u.%u.%u\n",
        (unsigned)job_client_ip[0],
        (unsigned)job_client_ip[1],
        (unsigned)job_client_ip[2],
        (unsigned)job_client_ip[3]
    );

    bool job_tcp_open = true;
    bool tcp_idle_ended = false;
    SpoolUsbTxState usb_tx = {false, 0, 0, false};

    unsigned long lastDataTime = millis();
    unsigned long lastFillTime = millis();

    bool wifi_lost = false;
    unsigned long wifi_lost_since = 0;

    PrintJobResult job_result = JOB_COMPLETED;

    while (job_tcp_open || spool_used > 0 || usb_tx.pending || transfer_in_flight) {

        feed_watchdog();

        if (client_hdl != NULL) {
            usb_host_client_handle_events(client_hdl, 0);
        }

        if (cancel_requested) {
            srv_log_println("[SPOOL] 收到手動取消請求，中斷列印。");
            job_result = JOB_FAILED;
            break;
        }

        if (!printer_ready || dev_gone_pending) {
            srv_log_println("[SPOOL] 印表機離線，中斷列印。");
            job_result = JOB_FAILED;
            break;
        }

        bool did_work = false;

        // 1 & 2. 檢查背景 USB 傳輸完成、逾時與停頓期間硬體狀態（完成後才推進 spool_tail）
        if (!spool_usb_poll_tx(usb_tx, "[SPOOL]", "USB 傳輸錯誤後端點恢復失敗", &did_work)) {
            job_result = JOB_FAILED;
            break;
        }

        // 3. 高速接收 TCP 資料寫入 PSRAM 環形緩衝（單輪限額以維持 USB 與 HTTP 即時性）
        if (job_tcp_open) {
            if (WiFi.status() != WL_CONNECTED) {
                if (!wifi_lost) {
                    wifi_lost = true;
                    wifi_lost_since = millis();
                }
            } else {
                wifi_lost = false;
            }

            size_t burst_read = 0;
            while (spool_used < spool_cap && burst_read < SPOOL_TCP_BURST_BYTES) {
                int avail = client.available();
                if (avail <= 0) {
                    break;
                }

                size_t free_space = spool_cap - spool_used;
                size_t contiguous = spool_cap - spool_head;
                size_t to_read = (size_t)avail;
                if (to_read > free_space) {
                    to_read = free_space;
                }
                if (to_read > contiguous) {
                    to_read = contiguous;
                }
                if (to_read > (SPOOL_TCP_BURST_BYTES - burst_read)) {
                    to_read = SPOOL_TCP_BURST_BYTES - burst_read;
                }

                int n = client.read(spool_buf + spool_head, to_read);
                if (n <= 0) {
                    break;
                }

                spool_head = (spool_head + (size_t)n) % spool_cap;
                spool_used += (size_t)n;
                job_rx_bytes += (uint64_t)n;
                burst_read += (size_t)n;
                lastDataTime = millis();
                lastFillTime = lastDataTime;
                did_work = true;
            }

            if (spool_used >= spool_cap) {
                // 緩衝區滿載背壓期間持續刷新閒置計時，避免解除背壓瞬間誤觸 TCP_IDLE_TIMEOUT_MS
                lastDataTime = millis();
            }

            if (client.available() == 0) {
                if (!client.connected()) {
                    client.stop();
                    job_tcp_open = false;
                    if (!wifi_lost && WiFi.status() == WL_CONNECTED) {
                        job_phase = JOB_PHASE_SPOOL_PRINTING;
                        srv_log_printf(
                            "[SPOOL] TCP 接收完成（共 %llu bytes），剩餘 %u bytes 由 PSRAM 佇列送往印表機。\n",
                            (unsigned long long)job_rx_bytes,
                            (unsigned)spool_used
                        );
                    } else {
                        srv_log_println("[Wi-Fi] TCP 接收期間網路中斷，中止工作。");
                        job_result = JOB_FAILED;
                        break;
                    }
                } else if (wifi_lost && (millis() - wifi_lost_since >= WIFI_LOSS_GRACE_MS)) {
                    srv_log_println("[Wi-Fi] 列印期間網路持續中斷，結束本次工作。");
                    job_result = JOB_FAILED;
                    break;
                } else if (spool_used < spool_cap) {
                    // 僅在緩衝區未滿時計算 TCP 閒置逾時；若已滿代表電腦端只是被 TCP 流控暫停。
                    uint32_t idle_limit_ms =
                        (job_rx_bytes == 0) ? TCP_FIRST_BYTE_TIMEOUT_MS : TCP_IDLE_TIMEOUT_MS;
                    if (millis() - lastDataTime > idle_limit_ms) {
                        client.stop();
                        job_tcp_open = false;
                        if (job_rx_bytes == 0) {
                            srv_log_println("[TCP] 連線後一直沒有收到資料（首字逾時）。");
                            job_result = JOB_FAILED;
                            break;
                        } else {
                            tcp_idle_ended = true;
                            job_phase = JOB_PHASE_SPOOL_PRINTING;
                            srv_log_printf(
                                "[SPOOL] 客戶端閒置逾時，關閉 TCP 並繼續送出剩餘 %u bytes。\n",
                                (unsigned)spool_used
                            );
                        }
                    }
                }
            }
        }

        // 4. 若目前無進行中的 USB 傳輸且緩衝內有資料，提交下一塊至 DMA 緩衝
        if (!usb_tx.pending && !transfer_in_flight && spool_used > 0) {
            bool flush_now =
                (!job_tcp_open) ||
                (client.available() == 0 && (millis() - lastFillTime >= TCP_FLUSH_GAP_MS));
            if (!spool_usb_submit_next(usb_tx, flush_now, "Submit INVALID_STATE 端點恢復失敗", &did_work)) {
                job_result = JOB_FAILED;
                break;
            }
        }

#if ENABLE_STATUS_SERVER || ENABLE_AIRPRINT
        // 5. 定時輪詢 Port 80 與 AirPrint 控制通道，確保狀態進度條與取消請求即時回應
        if (millis() - last_status_poll_ms >= STATUS_JOB_POLL_INTERVAL_MS) {
            last_status_poll_ms = millis();
#if ENABLE_STATUS_SERVER
            handle_status_server();
#endif
#if ENABLE_AIRPRINT
            airprint_server_poll_control();
#endif
            if (cancel_requested) {
                srv_log_println("[SPOOL] 收到手動取消請求，中斷列印。");
                job_result = JOB_FAILED;
                break;
            }
        }
#endif

        if (!did_work) {
            delay(1);
        }
    }

    // 必要收尾：關閉仍開啟的 TCP socket 並確保無殘留 in-flight USB 傳輸
    if (job_tcp_open) {
        client.stop();
        job_tcp_open = false;
    }

    usb_job_abort_cleanup(
        usb_tx.pending,
        "取消傳輸後端點恢復失敗",
        "USB 傳輸錯誤後端點恢復失敗"
    );

    uint64_t final_tx = job_tx_bytes;
    bool canceled_by_user = cancel_requested;
    if (canceled_by_user) {
        job_result = JOB_FAILED;
    }
    job_active = false;
    cancel_requested = false;
    if (job_result == JOB_COMPLETED && tcp_idle_ended) {
        job_result = JOB_IDLE_ENDED;
    }

    spool_reset();
    job_phase = JOB_PHASE_IDLE;
    job_rx_bytes = 0;
    job_tx_bytes = 0;

    finalize_print_job(
        job_result,
        final_tx,
        usb_tx.started,
        canceled_by_user,
        job_client_ip,
        (uint32_t)(millis() - job_start_ms),
        0
    );
}
#endif

void handle_print_job(WiFiClient& client) {

#if ENABLE_PSRAM_SPOOLER
    if (spool_buf != NULL && spool_cap >= USB_CHUNK_SIZE) {
        handle_print_job_spooled(client);
        return;
    }
#endif
    handle_print_job_direct(client);
}

// =====================================================
// Arduino Setup
// =====================================================
void setup() {

    Serial.begin(115200);

    delay(1000);

    Serial.println();
    Serial.println("==============================");
    Serial.println("ESP32-S3 HP P1006 Print Server");
    Serial.println("==============================");

#if WEB_LOGS_ACTIVE
    init_web_logs();
    if (web_log_buf != NULL) {
        srv_log_printf(
            "[LOG] 網頁環形日誌已啟用：%u KB（%s）。\n",
            (unsigned)(web_log_cap / 1024U),
            web_log_in_psram ? "PSRAM" : "DRAM"
        );
    }
#endif

#if ENABLE_NVS_HISTORY
    load_print_history_nvs();
#endif
#if ENABLE_AIRPRINT
    load_toner_settings_nvs();
#endif

    // 0. 讀取 RTC 保留狀態（自癒重啟次數與前次重啟原因）
    rtc_state_init();

    // 連續 Panic / WDT 超過上限：不啟動 USB Host，仍嘗試連上 Wi-Fi 開啟 /status 與 mDNS 以便遠端診斷
    if (rtc_selfheal_count > SELFHEAL_MAX_RESTARTS) {
        // 先標記 system_fault = true，確保 start_mdns() 只廣播 _http._tcp 診斷頁
        system_fault = true;
#if ENABLE_STATUS_SERVER
        if (connect_wifi()) {
            start_status_server();
#if ENABLE_MDNS
            start_mdns();
#endif
#if ENABLE_NTP
            start_ntp();
#endif
        }
#endif
        init_watchdog();
        enter_fault_state("連續異常（Panic / WDT）重啟超過上限");
        return;
    }

    // 1. Wi-Fi（刻意不計入自癒上限，容忍停電復電時路由器啟動較慢）
    if (!connect_wifi()) {

        srv_log_println("[SYSTEM] Wi-Fi 初始化失敗，5 秒後重啟。");
        set_rtc_restart_reason("setup: Wi-Fi 初始化失敗");

        delay(5000);
        ESP.restart();
    }

#if ENABLE_STATUS_SERVER
    start_status_server();
#endif
#if ENABLE_MDNS
    start_mdns();
#endif
#if ENABLE_AIRPRINT
    start_airprint();
#endif
#if ENABLE_NTP
    start_ntp();
#endif
#if ENABLE_PSRAM_SPOOLER
    init_psram_spooler();
#endif

    // 2. USB Host（屬本機資源異常，納入自癒重啟上限，避免無限重啟迴圈）
    if (!init_usb_host()) {

        srv_log_println("[SYSTEM] USB Host 初始化失敗。");

        delay(1000);
        selfheal_restart("setup: USB Host 初始化失敗");

        // 只有達到自癒重啟上限進入故障保護時才會走到這裡；
        // 補啟用看門狗，避免 loop() 呼叫 esp_task_wdt_reset() 時尚未註冊。
        init_watchdog();
        return;
    }

    // 3. Watchdog
    if (!init_watchdog()) {

        srv_log_println("[SYSTEM] 看門狗初始化失敗，5 秒後重啟。");
        set_rtc_restart_reason("setup: 看門狗初始化失敗");

        delay(5000);
        ESP.restart();
    }

    // 4. 補掃開機前就已插著的印表機
    scan_existing_devices();

    Serial.println();
    srv_log_println("[SYSTEM] 系統啟動完成。");
    srv_log_println("[SYSTEM] 等待 HP LaserJet P1006...");
}

// =====================================================
// Arduino Loop
// =====================================================
void loop() {

    feed_watchdog();

#if ENABLE_STATUS_SERVER
    // -------------------------------------------------
    // 0. 優先處理 OTA／手動重啟旗標，避免重啟前誤跑 USB 新裝置列舉與韌體上傳
    //    （同時涵蓋 system_fault 與正常待機兩種狀態）
    // -------------------------------------------------
    if (ota_reboot_requested && !job_active) {
        ota_reboot_requested = false;
        stop_print_server();
#if ENABLE_AIRPRINT
        if (airprint_server_is_running()) {
            airprint_server_stop();
        }
#endif
        rtc_selfheal_count = 0;
        set_rtc_restart_reason("OTA 韌體更新完成");
        srv_log_println("[OTA] 執行更新後重新啟動...");
        delay(300);
        ESP.restart();
    }

    if (manual_reboot_requested && !job_active) {
        manual_reboot_requested = false;
        stop_print_server();
#if ENABLE_AIRPRINT
        if (airprint_server_is_running()) {
            airprint_server_stop();
        }
#endif
        rtc_selfheal_count = 0;
        set_rtc_restart_reason("手動網頁重啟 (POST /reboot)");
        srv_log_println("[SYSTEM] 執行手動網頁重啟...");
        delay(300);
        ESP.restart();
    }
#endif

    // -------------------------------------------------
    // 1. USB 事件處理（5 ms 逾時以降低閒置 HTTP / IPP / 9100 回應延遲）
    // -------------------------------------------------
    if (client_hdl != NULL) {
        usb_host_client_handle_events(client_hdl, pdMS_TO_TICKS(5));
    }

    // -------------------------------------------------
    // 1b. 故障保護狀態：維持看門狗、USB 事件與 /status 狀態頁，等待人工斷電
    // -------------------------------------------------
    if (system_fault) {

#if ENABLE_STATUS_SERVER
        // 若 setup() 故障路徑當時 Wi-Fi 逾時未連上，待背景自動重連成功後立即補開 /status 與 mDNS
        if (!status_server_running && WiFi.status() == WL_CONNECTED) {
            start_status_server();
        }
#if ENABLE_MDNS
        if (!mdns_running && WiFi.status() == WL_CONNECTED) {
            start_mdns();
        }
#endif
#if ENABLE_NTP
        if (!ntp_started && WiFi.status() == WL_CONNECTED) {
            start_ntp();
        }
#endif
        handle_status_server();
#endif

        static unsigned long lastFaultLog = 0;

        if (millis() - lastFaultLog >= 30000) {

            lastFaultLog = millis();

            srv_log_println(
                "[SYSTEM] 故障保護中，請將 ESP32 與印表機斷電後重新啟動。"
            );
        }

        delay(10);
        return;
    }

    // -------------------------------------------------
    // 2. USB 裝置離線處理
    // -------------------------------------------------
    if (dev_gone_pending && !transfer_in_flight) {
        cleanup_device();
    }

    // -------------------------------------------------
    // 3. 新裝置處理
    // -------------------------------------------------
    if (pending_new_dev_addr != 0) {

        if (dev_hdl == NULL) {

            uint8_t addr = pending_new_dev_addr;
            pending_new_dev_addr = 0;

            // 來自新事件，重置韌體重試狀態
            fw_retry_count = 0;
            fw_retry_pending = false;

            handle_new_device(addr);

        } else if (
            !dev_gone_pending &&
            pending_new_dev_addr == current_dev_addr
        ) {
            // 已經開啟中的同一個裝置，忽略重複事件
            pending_new_dev_addr = 0;
        }
    }

    // -------------------------------------------------
    // 3b. 韌體傳送 / 查詢 / 驗證失敗後的重試（非阻塞）
    // -------------------------------------------------
    if (
        fw_retry_pending &&
        dev_hdl == NULL &&
        (millis() - fw_retry_start_ms) >= FW_RETRY_DELAY_MS
    ) {
        fw_retry_pending = false;
        handle_new_device(fw_retry_addr);
    }

    // -------------------------------------------------
    // 3c. 韌體狀態機（非阻塞等待、輪詢探測與 FWVER 驗證）
    // -------------------------------------------------
    if (
        fw_state != FW_STATE_IDLE &&
        !dev_gone_pending &&
        millis() - fw_state_start_ms >= fw_state_wait_ms
    ) {

        if (fw_state == FW_STATE_SETTLE_READY) {

            mark_printer_ready();

#if P1006_SEND_FIRMWARE

        } else if (fw_state == FW_STATE_PROBE_WAIT) {

            FwQueryResult probe_result = query_printer_fw_loaded();

            if (system_fault || dev_gone_pending) {
                return;
            }

            if (probe_result == FW_QUERY_LOADED) {

                srv_log_println("[P1006] 重查已確認 FWVER，印表機已載入韌體。");
                mark_printer_ready();

            } else if (probe_result == FW_QUERY_NOT_LOADED) {

                srv_log_println("[P1006] 重查確認尚未載入韌體（無 FWVER），準備傳送。");
                fw_state = FW_STATE_IDLE;
                start_firmware_upload(current_dev_addr);

            } else {

                fw_probe_tries++;

                if (fw_probe_tries < FW_PROBE_MAX_TRIES) {

                    srv_log_printf(
                        "[P1006] Device ID 仍無法取得，稍後重查 (%u/%d)。\n",
                        (unsigned)fw_probe_tries,
                        FW_PROBE_MAX_TRIES
                    );

                    enter_fw_state(FW_STATE_PROBE_WAIT, FW_PROBE_INTERVAL_MS);

                } else {

                    srv_log_println(
                        "[P1006] Device ID 查詢超過重試上限，暫不啟動列印服務。"
                    );

                    schedule_fw_reload(current_dev_addr, false);
                }
            }

        } else if (fw_state == FW_STATE_VERIFY_WAIT) {

            FwQueryResult verify_result = query_printer_fw_loaded();

            if (system_fault || dev_gone_pending) {
                return;
            }

            if (verify_result == FW_QUERY_LOADED) {

                srv_log_println("[P1006] 已確認 FWVER，韌體初始化成功。");
                mark_printer_ready();

            } else {

                fw_verify_tries++;

                if (fw_verify_tries < FW_VERIFY_MAX_TRIES) {

                    srv_log_printf(
                        "[P1006] 尚未查到 FWVER，稍後重查 (%u/%d)。\n",
                        (unsigned)fw_verify_tries,
                        FW_VERIFY_MAX_TRIES
                    );

                    enter_fw_state(FW_STATE_VERIFY_WAIT, FW_VERIFY_INTERVAL_MS);

                } else {

                    srv_log_println(
                        "[P1006] 韌體傳送後仍未能確認 FWVER，暫不啟動列印服務。"
                    );

                    schedule_fw_reload(current_dev_addr, false);
                }
            }

#endif
        }
    }

    // -------------------------------------------------
    // 3d. 印表機就緒並穩定運作一段時間後，自癒重啟計數歸零
    // -------------------------------------------------
    if (
        rtc_selfheal_count != 0 &&
        printer_ready &&
        (millis() - printer_ready_since_ms) >= SELFHEAL_STABLE_MS
    ) {
        rtc_selfheal_count = 0;

        srv_log_println("[SYSTEM] 印表機已穩定運作，自癒重啟計數歸零。");
    }

#if ENABLE_PORT_STATUS_POLL
    // -------------------------------------------------
    // 3e. 待機期間定期透過 EP0 查詢印表機硬體狀態（缺紙／錯誤）
    // -------------------------------------------------
    if (
        printer_ready &&
        !system_fault &&
        dev_hdl != NULL &&
        !dev_gone_pending &&
        port_status_supported &&
        (millis() - last_port_status_poll_ms >= PORT_STATUS_POLL_INTERVAL_MS)
    ) {
        last_port_status_poll_ms = millis();
        query_printer_port_status();
    }
#endif

    // -------------------------------------------------
    // 4. Wi-Fi 斷線自動重連
    // -------------------------------------------------
    if (millis() - lastWifiCheck >= 10000) {

        lastWifiCheck = millis();

        if (WiFi.status() != WL_CONNECTED) {

            wifiFailCount++;

            srv_log_printf(
                "[Wi-Fi] 連線中斷 (%d/6)\n",
                wifiFailCount
            );

            // 前 20 秒先讓底層 setAutoReconnect(true) 完成交握；
            // 第 20 秒、40 秒仍未連上才主動呼叫 WiFi.reconnect()，避免打斷重連流程。
            if (wifiFailCount >= 2 && (wifiFailCount % 2 == 0) && wifiFailCount < 6) {
                srv_log_println("[Wi-Fi] 主動觸發 WiFi.reconnect()...");
                WiFi.reconnect();
            }

            if (wifiFailCount >= 6) {

                srv_log_println("[Wi-Fi] 重連失敗，重新啟動系統。");
                set_rtc_restart_reason("Wi-Fi 斷線重連失敗");

                delay(1000);
                ESP.restart();
            }

        } else {

            if (wifiFailCount > 0) {
                wifiFailCount = 0;
                wifi_reconnected_event = false;
                srv_log_println("[Wi-Fi] 連線已自動恢復。");
#if ENABLE_MDNS
                if (mdns_running) {
                    MDNS.end();
                    mdns_running = false;
                }
                start_mdns();
#endif
#if ENABLE_AIRPRINT
                if (!airprint_server_is_running()) {
                    start_airprint();
                }
#endif
#if ENABLE_NTP
                if (!ntp_started) {
                    start_ntp();
                }
#endif
            }
        }
    }

    // 處理 10 秒輪詢間隔內（或列印期間）短暫斷線自動重連事件，立即刷新 mDNS
    if (wifi_reconnected_event && WiFi.status() == WL_CONNECTED) {
        wifi_reconnected_event = false;
        wifiFailCount = 0;
        srv_log_println("[Wi-Fi] 偵測到短暫斷線重連，重新整理網路服務。");
#if ENABLE_MDNS
        if (mdns_running) {
            MDNS.end();
            mdns_running = false;
        }
        start_mdns();
#endif
#if ENABLE_AIRPRINT
        if (!airprint_server_is_running()) {
            start_airprint();
        }
#endif
#if ENABLE_NTP
        if (!ntp_started) {
            start_ntp();
        }
#endif
    }

#if ENABLE_MDNS
    if (!mdns_running && WiFi.status() == WL_CONNECTED) {
        start_mdns();
    }
#endif
#if ENABLE_AIRPRINT
    if (!airprint_server_is_running() && WiFi.status() == WL_CONNECTED) {
        start_airprint();
    }
#endif
#if ENABLE_NTP
    if (!ntp_started && WiFi.status() == WL_CONNECTED) {
        start_ntp();
    }
#endif

#if ENABLE_STATUS_SERVER && ENABLE_PRINTER_SOFT_RESET
    // -------------------------------------------------
    // 4b. 處理網頁手動軟重置指令（於回應 HTTP 後執行；重啟旗標已提前至 loop() 最前段）
    // -------------------------------------------------
    if (
        manual_soft_reset_requested &&
        printer_ready &&
        !job_active &&
        dev_hdl != NULL &&
        !dev_gone_pending
    ) {
        manual_soft_reset_requested = false;
        srv_log_println("[USB] 執行手動印表機軟重置（POST /soft-reset）...");
        perform_printer_soft_reset();
    }
#endif

    // -------------------------------------------------
    // 5. TCP RAW Printing
    // -------------------------------------------------
    if (
        server_running &&
        printer_ready &&
        WiFi.status() == WL_CONNECTED
    ) {

        WiFiClient client = printServer.accept();

        if (client) {

            if (!is_client_allowed(client)) {

                IPAddress rip = client.remoteIP();
                srv_log_printf(
                    "[TCP] 拒絕來源 IP：%u.%u.%u.%u\n",
                    (unsigned)rip[0],
                    (unsigned)rip[1],
                    (unsigned)rip[2],
                    (unsigned)rip[3]
                );

                client.stop();

            } else {

                handle_print_job(client);
            }
        }
    }

    // -------------------------------------------------
    // 5b. AirPrint / IPP Everywhere（Port 631，與 Port 9100 共用印表機）
    // -------------------------------------------------
#if ENABLE_AIRPRINT
    if (WiFi.status() == WL_CONNECTED) {
        airprint_server_poll();
    }
#endif

    // -------------------------------------------------
    // 6. 極簡 HTTP 狀態頁與取消端點（放在 Port 9100 之後，確保列印優先）
    // -------------------------------------------------
#if ENABLE_STATUS_SERVER
    handle_status_server();
#endif

    if (client_hdl == NULL) {
        delay(1);
    }
}
