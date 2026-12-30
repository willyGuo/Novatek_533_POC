# NT533 Virtual COM：Framing v1／Application API 2

## 使用方式

1. 啟動韌體後，三種輸出模式均會列舉 CDC 與 UVC。連接 CDC 不需先開啟 UVC 預覽。
2. 開啟 Toolkit 的 **Serial Terminal**，選擇 USB CDC COM，按 **Connect**。
3. Toolkit 自動送 `HELLO` → `LIST system settings`／`GET system status`。Device Settings 依韌體回報的 schema 建立控制項。
4. 選擇設定後按 **Write**。讀取 CFG 參數時，介面會顯示保存值和生效時機。`GET system status` 可查詢目前運行狀態。
5. **RAW Capture to PC** 可選 Snapshot 階段，或選 Recording 階段與張數後開始。接收成功後使用既有 **Open Last Result Folder**。

預設輸出：`Thermal_RAW_Results/virtual_com/<timestamp>/`。沿用 Toolkit 全域 output root，不另設 Serial Terminal 專用資料夾欄位。每次 snapshot／recording session 各用一個資料夾，同一次 snapshot 的多個階段放在一起。

正常 Snapshot／Recording 不建立 SoC RAW 輸出目錄、不寫 SD，也不在失敗時退回 SoC 存檔。CFG、校正表仍保存在 SoC。

## 分層

```text
Toolkit UI → QSerialPort → USB CDC RX → command line parser
                                      ↓ bounded queue (8)
                                command worker
                                      ↓
                     existing CFG / Liveview / correction APIs

RAW owner copies a valid frame → fixed RAM capture slot
                                      ↓
                             background RAW sender
                                      ↓ framed chunks / CRC
                       PC background file writer → disk commit
                                      ↓ ACK OK / ERROR / RETRY
                               saved count / event
```

`Driver/CDC` 負責 USB、DMA/cache、接收執行緒與同步傳送。`Control/VirtualCOM` 負責指令、封包與服務生命週期。`Pipeline/Export` 只在來源仍有效時複製資料，最多保留一個 RAW 工作。傳輸由背景執行緒執行。單一快照預留三個 UINT16 RAM buffer，錄影共用 input copy buffer。

命令 worker 不屬於 CDC RX thread，所以 `EXEC liveview RESTART` 不會從 RX thread join 自己。PC 存檔 ACK 直接由 RX handler 處理，不排在 FFC 等較慢控制命令後面。TX frame 鎖保證 header／payload 不會被其他回覆插入；不同 frame 之間可以交錯傳送控制回覆。

## Application Command API 2

韌體使用 Application Command API 2，HELLO 分別回報 Sensor ADC、VTEMP_D 與 Lens 的讀取能力（`sensor_temperature`、`sensor_vtemp`、`lens_temperature`），封包使用 Framing v1。完整指令、36 項 CFG 參數對照和操作說明見 [Application Command API 2](application_command_api.md)。

```text
GET weighted_mapping clip_limit
SET percentile_linear percentile_low 1
GET sensor temperature
GET sensor vtemp
GET liveview output_route
SET liveview output_route 2
SET liveview mipi_source 3
GET liveview status
SET liveview mipi_source 0
GET liveview temporal_nr_strength
SET liveview temporal_nr_strength 2
GET liveview spatial_nr_strength
SET liveview spatial_nr_strength 2
GET lens temperature
EXEC nuc CAPTURE LOW
EXEC raw RECORD corrected 30
EXEC firmware ENTER DFU
LIST system modules
```

上述 `mipi_source 3` 讓雙輸出中的 MIPI 傳送 NUC RAW，`0` 恢復預覽。Virtual COM 只負責這項設定和狀態查詢。接收端要從 DSI 取得影格，像素排列見 [MIPI RAW](mipi_raw.md)。

## 指令格式

Toolkit 傳送的一般 UTF-8 文字與協定指令都以 CRLF（`\r\n`）結束。SoC 收到完整 CRLF 才處理一行，即使 CR 和 LF 分在兩個 USB 接收區塊也能辨識。每行內容最多 1024 bytes。含單獨 CR、單獨 LF、NUL 或超長的資料會丟棄到下一個 CRLF。

```text
@<request_id> <COMMAND> [arguments]\r\n
```

request_id 為非零 UINT32，由 PC 遞增；同時等待的要求最多 8 個。回覆的 header 帶相同 request_id。動作逾時不自動重送，先查 `GET system status` 確認，避免重複校正或擷取。

| 指令 | 行為 |
|---|---|
| `HELLO` | 回報 `protocol:1`、RAW 尺寸與位元格式、`chunk`、`link_session` 及裝置能力。每次重新連線時重新握手，結束舊 RAW session。 |
| `LIST system settings` | 回傳 36 項 Application CFG 及 Gamma、快門、[CPLD Reset](application_command_api.md#cpld-reset) 三項即時設定，共 39 項。Gamma 另附[預覽與 ISP CFG 保存資訊](application_command_api.md#isp-gamma-曲線)。 |
| `GET <module> <parameter>` | 讀取設定或狀態。 |
| `SET <module> <parameter> <value>` | 驗證、保存 CFG 或套用 runtime 控制，回覆 value、apply 與 persistent。 |
| `EXEC <module> <operation> [arguments...]` | 直接執行 RAW 擷取、NUC、TDC、FFC、Liveview restart 或 DFU。完整名稱與參數見 [API 2 指令表](application_command_api.md)。 |
| `LIST <module> commands` / `LIST <module> settings` | 列出該模組的指令或設定；system 代表全部模組。 |
| `FILE ...` | CFG／校正表上下載，見下節檔案傳輸格式。 |
| `@0 ACK transfer_id OK` / `ERROR` / `RETRY` | PC RAW 完成／拒收／重傳通知，保留 request_id=0；不是一般命令回覆。 |

韌體沒有舊版 Application 指令入口，也不將 API 2 轉換成舊指令。舊版指令會回覆 `ok:false`。

Snapshot 與 Recording 支援 `original`、`corrected`、`agc`。指定 `agc` 時需要 Histogram 或 Weighted Mapping 正在生效，否則回 `RAW_AGC_DISABLED`。Snapshot 的 `all` 會傳送 Original 和 Corrected，並在 AGC 生效時加上 AGC output。

一般 `original` 保留 TDC 前的 RAW，依 BPR 開關補點。即時預覽使用未補點的感測器輸入，完成啟用的 TDC、NUC、FFC（含 Shading）後再補點。`corrected` 取自這個階段，適合檢查 AGC 前的補點結果。BPR 校正專用的 `EXEC raw RECORD original <count> BPR` 會略過補點。

範例（Toolkit console 可直接輸入不含 `@id` 的已知指令，會自動補 ID）：

```text
@1 HELLO
@2 LIST system settings
@3 SET weighted_mapping enable 1
@4 SET weighted_mapping clip_limit 2.3
@5 GET weighted_mapping enable
@6 EXEC raw SNAPSHOT all
@7 EXEC raw RECORD corrected 30
@8 EXEC raw STOP
```

一般文字，例如 `hello`，維持 `[CDC Echo] hello` 測試用途。正式回覆、事件及 RAW 全部使用以下 binary frame，不能用純文字終端直接解碼 RAW。

UART 提供 BPR 靜態表重載，以及 TDC 校正指引、重載和讀溫。

## NUC 兩點校正

以下範例每個溫點取一張；每條指令以 CRLF 結尾。要平均 N 張時，重複送出該溫點的 CAPTURE 共 N 次，每次使用新的 request_id，並完成 RAW ACK 與成功回覆後才繼續。

```text
@1 HELLO
@2 EXEC nuc START
@3 EXEC nuc CAPTURE LOW
@4 EXEC nuc FINISH LOW
@5 EXEC nuc CAPTURE HIGH
@6 EXEC nuc FINISH HIGH
@7 GET nuc status
```

START／CANCEL 不帶參數；CAPTURE／FINISH 只接受 LOW 或 HIGH，不帶溫度或張數。`EXEC nuc CANCEL` 可取消未完成的校正。FINISH HIGH 後仍需由 PC 計算 K/B，再執行 FILE BEGIN（單獨 `nuc_kb_x8` 或聯合 `nuc_kb_bpr`）、DATA、END，成功載入後才完成整次校正。

韌體在 `HELLO` 回傳 `nuc_raw_calibration:true` 與 `nuc_unpatched_raw:true`，後者保證 NUC 取得未補點的 VCAP RAW。新版 Toolkit 只對同時宣告這兩個能力且支援 `nuc_kb_x8` 的裝置開放 **Calibrate NUC**。不需預先載入 DPC 表，校正期間保留 `bpr_correction`、現有補點座標與 `dpc_table.bin`。**Average Frames per Point** 預設 32 張，單獨 NUC 可設 1～64 張，聯合校正可設 2～64 張。按 **Start Calibration** 後，Toolkit 固定本次張數及已保存的 **Calibrate BPR** 參數。

待黑體穩定後依序按 **Capture Low**、**Capture High**。Toolkit 每次發一條 `EXEC nuc CAPTURE` 取得一張 640×480 little-endian UINT16 RAW。這些封包使用 `kind:"nuc"` 與 `stage:"nuc_low"` 或 `stage:"nuc_high"`。Toolkit 檢查長度與 CRC 後回 ACK OK，並確認 533 回覆成功。Toolkit 收齊該溫點的張數，於記憶體計算逐像素平均值並保留 Float64 精度，再送出 `EXEC nuc FINISH`。

Toolkit 依兩組平均 RAW 偵測死點、飽和與反應度異常，再以全部 Low 影格的逐像素母體標準差偵測時間雜訊異常（單張時略過）。遮罩包含上述異常、零反應和反向反應的聯集。只用未遮罩像素計算全圖平均反應及中點，遮罩位置固定 `K_q7=128`、`B_x8=0`。**Calibrate NUC** 只以 `FILE BEGIN nuc_kb_x8` 傳回 K/B，無 DPC 交易。533 驗證、成對保存及載入後開啟 NUC，回覆 `completed:"nuc_kb_upload"` 與 `apply:"loaded"`。

`GET system status` 的 `nuc_phase` 為 0（閒置）、1（低溫）、2（高溫）或 3（等候 K/B）。`nuc_table_loaded` 和 `nuc_active` 回報表格載入與 NUC 啟用狀態。校正期間允許讀取狀態、擷取當前溫點的 RAW，以及在等候 K/B 階段上傳。重新握手、連線中斷或閒置 15 分鐘會取消未完成的校正並恢復 FFC 排程。取樣、驗證或傳輸在提交前失敗時保留舊 K/B。

### Calibrate NUC + BPR

`HELLO` 額外宣告 `nuc_bpr_calibration:true` 時，Toolkit 提供聯合校正。沿用同一組 NUC 取樣、逐點平均和遮罩計算。`FINISH HIGH` 後僅在 `nuc_phase=3` 接受 `FILE BEGIN nuc_kb_bpr 1245184 <crc32>`。此類型限校正上傳，下載時分別使用 `nuc_kb_x8` 和 `dpc`。

| 位元組偏移 | 長度 | 內容 |
|---:|---:|---|
| 0 | 614,400 | `K_q7.bin` |
| 614,400 | 614,400 | `B_x8.bin` |
| 1,228,800 | 16,384 | `dpc_table.bin`，由同一份遮罩編碼 |

CRC32 涵蓋三張表。533 檢查整包長度、CRC、K 範圍、DPC 列與座標。DPC 指定位置必須是 `K=128`、`B=0`，否則回覆 `NUC_DPC_MISMATCH`。超過 4,095 點時 Toolkit 直接取消。裝置先建立補點計畫，再整組提交檔案，失敗時回復原表。收到 `completed:"nuc_kb_bpr_upload"`、`apply:"loaded"` 並核對傳輸識別碼、路徑、長度和 CRC 後才顯示成功。保留 BPR 開關，開啟 NUC。若回覆 `NUC_ENABLE_FAILED` 表示檔案已載入，但 NUC 啟用失敗。

## Toolkit BPR 校正

韌體在 `HELLO` 回傳 `bpr_capture:true` 和 DPC 上傳路徑時，Toolkit 在 **Calibration** 提供 **Calibrate BPR**。可在子視窗調整 **BPR Parameters**。開啟 Liveview 和快門，再按 **Start Calibration** 保存並套用參數，依序對準充滿畫面的穩定黑體並按 **Capture Low**（25 °C）及 **Capture High**（50 °C）。兩組各用 `EXEC raw RECORD original <count> BPR` 擷取指定張數的 RAW，逐張由 PC 確認保存。每點預設 32 張，可設 2～64 張，與 NUC 張數分開保存。

BPR 取樣直接使用未補點的 VCAP RAW。擷取期間暫緩 FFC，完成、取消或失敗後自動結束旁路，保留原本的 `bpr_correction` 設定。快門關閉時回覆 `BPR_SHUTTER_CLOSED`。

Toolkit 以兩組平均 RAW 與全部 Low 的時間雜訊計算靜態遮罩，門檻與 NUC 共用。舊法使用兩組第一張及全部 Low 的時間雜訊，僅用於報告比較。成功輸出的 `dpc_table.bin` 會由既有 File Transfer 上傳。存檔後會重新載入 DPC 並保留 BPR 開關狀態。

### TDC 兩點校正

Toolkit 在每個溫點重複 `EXEC tdc CAPTURE SENSOR` 或 `EXEC tdc CAPTURE LENS` 取 4 張 Original RAW。
封包標示 `kind:"tdc"`、`stage:"original"`，RAW 校驗後回 ACK。成功回覆包含該張的 `sensor_c` 和 `lens_c`，
未選的欄位為 `null`。沒有宣告 `tdc_capture_component:true` 的韌體使用無參數指令。Toolkit 平均影像及所選元件的溫度，
以 Sensor 或 Lens 實測溫差計算每個像素的 DN/°C。使用 `tdc_sensor` 或 `tdc_lens` 分開上傳係數。
SoC 驗證 CRC、長度和係數後保存。Liveview 運行中，有一張有效表就立即套用該元件的補償，兩張表齊全時則合併補償。

## 韌體更新

`HELLO` 的 `firmware_dfu:true` 表示目前 Linux 程式可觸發 DFU 重啟。板上的 SPI NOR U-Boot 也需支援 `dfu_update_flag` 及 `update_done`。Toolkit 的 **Maintenance → Firmware Update** 會載入上次用 **Browse** 選定的資料夾，並讀取 `dfu_image` 上一層的 `dfu.cfg` 和 `dfu-util-static.exe`。使用者確認選取的映像後，Toolkit 送出 `EXEC firmware ENTER DFU`。

裝置先回覆 `accepted:"firmware_dfu"`，再用 SDK 的 `fw_setenv` 設定旗標、同步磁碟資料，並以 `reboot -f` 直接重啟。這樣重啟不會等到 rcS 裡的前景 UART 選單結束。若寫旗標或重啟失敗，會回 `firmware_dfu_failed` 事件。擷取、檔案傳輸和 NUC 校正期間，裝置會拒絕重啟指令。

Toolkit 等原本的 COM 消失且偵測到單一 USB DFU 裝置（`VID:PID 07b4:0109`），再確認其分割區，依序寫入 `dfu.cfg` 啟用的映像。全部寫入成功後再送 `UPDATE_DONE:<FW>` 讓裝置清除旗標並重啟。這個流程支援 `uenv=0` 的燒錄設定。

## CFG 與校正表檔案傳輸

在 Toolkit **File Transfer** 選擇下列檔案類型，按 **Send File** 上傳或 **Receive File** 下載。韌體在 `HELLO` 以 `cfg_targets` 和 `table_targets` 回報支援的目的地。

| 類型 | 韌體儲存路徑 |
|---|---|
| `app_cfg` | `/mnt/userdata/tiffany_thermal.cfg` |
| `isp_cfg` | `/mnt/userdata/isp_atto640_0.cfg` |
| `dpc` | `/mnt/userdata/thermal_op/dpc_table.bin` |
| `nuc_kb_x8` | `/mnt/userdata/thermal_op/K_q7.bin` 與 `/mnt/userdata/thermal_op/B_x8.bin` |
| `tdc_sensor` | `/mnt/userdata/thermal_op/DCC_value.bin` |
| `tdc_lens` | `/mnt/userdata/thermal_op/LC_value.bin` |
| `ffc_shading` | `/mnt/userdata/thermal_op/ffc_shading.bin` |

CFG 最多 2 MiB。DPC 必須是 16,384 bytes 的 Novatek SIE 表，韌體會檢查列標記、640×480 座標範圍、順序與結尾。兩種檔案都會驗證長度與 CRC32，再以同目錄暫存檔原樣替換，原檔保留為 `.bak`。PC 收到完成回覆後顯示 **Saved**。

上傳 `app_cfg` 時可省略 `fps`。若有指定，每一筆都必須為 30 或 60。只要有一筆無效，`FILE END` 就回覆 `CFG_INVALID_FPS`，裝置保留原設定檔。舊欄位 `runtime_skip_frames` 會被忽略。

CFG 由 **Restart Liveview** 載入，USB 重新列舉後需重連 COM。Application CFG 上傳後，個別 CFG 項目的儲存需等重啟載入完畢。DPC 和 NUC K/B 存檔後，正在運行的 Liveview 會重新載入該表組並保留校正開關狀態。Liveview 停止時，會在下次啟動載入已存的表。

K 與 B 各為 640×480 個 little-endian 16-bit 值，每份 614,400 bytes。K 的 Q7 數值範圍是 1 到 255，B 是有號 offset，每格代表 1/8 DN。僅在 HELLO 的 table_targets 包含 `nuc_kb_x8` 時啟用新版 NUC，禁止沿用舊 `nuc_kb` 表。Toolkit 會以 K 接 B 的順序傳送一筆 1,228,800 bytes 的資料。533 收到完整資料並通過檢查後成對保存與載入。

FFC Shading 檔共 614,432 bytes。Toolkit 與 533 會驗證 32-byte header、NT533 profile `0x05330003`、尺寸、Q7、TDC 欄位及表格校驗值。上傳通過後替換檔案，運行中的 Liveview 載入新表，套用時沿用現有 FFC Shading、NUC 及 TDC 設定。

| 命令 | 回覆與行為 |
|---|---|
| `FILE BEGIN type size crc32` | 指定表中的檔案類型、位元組數及十進位 IEEE CRC32。回傳 `upload_id`、`chunk` 與目的 `path`。K/B 的 `path` 為保存目錄。 |
| `FILE DATA upload_id sequence hex` | 每段最多 256 原始位元組，以十六進位編碼。序號從 0 開始，逐段等待 `received`、`next_sequence`。 |
| `FILE END upload_id` | 校驗並存檔後回傳 `completed`、路徑、`bytes`、`crc32` 與 `apply`。CFG 回傳 `cfg_upload` 與 `restart`。校正表回傳 `dpc_upload`、`nuc_kb_upload`、`nuc_kb_bpr_upload`、`ffc_shading_upload` 或 `tdc_table_upload`，`apply` 為 `loaded`（已載入）、`next_liveview`（下次啟動載入）或 `reload_failed`（已存檔，載入時發生錯誤）。 |
| `FILE ABORT upload_id` | 放棄本次暫存檔。 |

上傳與 RAW 擷取互斥。擷取中會拒絕 `FILE BEGIN`。上傳建立後，停止、連線世代變更或閒置 30 秒會清理暫存檔。若 `FILE END` 已送出但 PC 未收到確認，重連後先確認狀態再重送。

韌體在 `HELLO` 回傳 `file_download:true` 時，Toolkit 在 **File Transfer** 提供 **Receive File**。選擇檔案類型後即可下載。SoC 會原樣讀取目前保存的檔案。K/B 按 K 接 B 的順序傳回，Toolkit 驗證後存成兩份檔案。

| 命令 | 回覆與行為 |
|---|---|
| `FILE GET type` | 開啟檔案，回傳 `download_id`、`path`、`bytes` 與 `chunk`。 |
| `FILE READ download_id sequence` | 從序號 0 開始逐段讀取，每段最多 1024 bytes。回傳該段 `sequence`、累計 `received` 與十六進位 `hex`。 |
| `FILE DONE download_id` | 完成後回傳 `completed:file_download`、總 `bytes` 與 IEEE `crc32`。 |
| `FILE ABORT download_id` | 取消下載並關閉正在讀取的裝置檔案。 |

下載期間保持單一檔案傳輸。PC 驗證完整長度與 CRC32 後，將下載檔案存到輸出根目錄的 `virtual_com/download_<timestamp>_…`，並更新 **Open Last Result Folder**。

## SoC → PC frame

固定 32-byte header，全為 little-endian；payload 長度最多 32768 bytes。

| Offset | 長度 | 欄位 |
|---:|---:|---|
| 0 | 4 | magic ASCII `NVC1` |
| 4 | 1 | version=1 |
| 5 | 1 | type：1 RESPONSE、2 EVENT、3 RAW_BEGIN、4 RAW_DATA、5 RAW_END |
| 6 | 2 | flags=0 |
| 8 | 4 | request_id |
| 12 | 4 | transfer_id，控制回覆為 0，每個 RAW 檔非零且不同 |
| 16 | 4 | sequence，RAW_BEGIN=0、DATA 從 1 連續增加、END 接續 |
| 20 | 4 | payload length |
| 24 | 4 | payload CRC32 |
| 28 | 4 | header 前 28 bytes 的 CRC32 |

CRC 為 IEEE CRC32，與 `zlib.crc32(data)` 相同。分段計算從 0 開始：`crc = zlib.crc32(chunk, crc)`。CRC 用於偵測傳輸錯誤，不提供身分驗證。

RESPONSE／EVENT／RAW_BEGIN／RAW_END payload 為 UTF-8 JSON object；RAW_DATA 為未改動的 RAW bytes。回覆含 `ok:true` 或 `ok:false,error:<code>`。Snapshot／Recording 的完成狀態透過 EVENT 回傳，accepted 回覆不代表 PC 已有檔案。

RAW_BEGIN metadata：

```json
{"kind":"snapshot","stage":"corrected","filename":"snapshot_0001_corrected_raw16_640x480.raw","session_id":1,"link_session":3,"frame_index":1,"timestamp_us":123456,"width":640,"height":480,"bytes":614400,"format":"u16le","container_bits":16,"sensor_bits":12,"counts_per_dn":1}
```

`session_id` 識別一次 Snapshot、Recording 或單張 NUC 擷取，`link_session` 識別本次 HELLO 協商。一般擷取以兩者和 kind 歸組，`timestamp_us` 來自 SDK frame timestamp。Recording 的 `frame_index` 從 0 起算。NUC 單張擷取的 `frame_index` 和 `timestamp_us` 為 0。`sensor_bits=12` 表示感測器名義範圍，傳輸保留完整 UINT16。

RAW_BEGIN 的 `counts_per_dn` 表示每 DN 有幾格。實際經 NUC 處理的 corrected 和 ffc_input 檔名含 `_x8_`，值為 8。其餘階段為 1。封包 stage 維持原名，原始資料保存為 little-endian UINT16。

韌體在 HELLO 回傳 `ffc_raw_capture:true` 時，Toolkit 的 Calibration 提供 **Run FFC + Save RAW**。533 將此次取樣保留在 RAM，重新打開快門後使用同一個 snapshot session 傳回四組 `ffc_original` 和 `ffc_input`。每組兩檔共用 `frame_index`（1～4）和擷取的 `timestamp_us`。Original 是未補點的 VCAP RAW，FFC 輸入是經當下啟用的 TDC／NUC 後、尚未套用 FFC 的影像。啟用 `runtime_bpr_enable` 時，這四張 FFC 輸入同時用於 Runtime BPR 判定，不受上次動態補點干擾。靜態與動態座標於 Liveview 合併修補，下載的 `dpc_table.bin` 仍只含靜態座標。完成事件記錄 `saved`、`target` 和 `ffc_calibration_ok`。若四組取樣完整且快門重新打開，即使後段校正驗證失敗仍可取回 RAW。

RAW_DATA 每包最多 16384 bytes。640×480 RAW 共 614400 bytes，38 包 DATA。533 可將 RAW_DATA 表頭與 payload 合成一次 CDC 寫入，合併長度需在 USB 封包邊界前結束。RAW_END payload 如下。

```json
{"bytes":614400,"crc32":1234567890}
```

crc32 是整張 RAW 的實際 CRC。PC 檢查每包 CRC、transfer／request／sequence、總長度與整張 CRC。Snapshot 與 Recording 會寫 `.raw.part`、同步寫入磁碟、保存 `frames.jsonl`、改名為 `.raw`，更新 `manifest.json` 後回 ACK OK。NUC 擷取在 Toolkit 記憶體確認整張 RAW 後回 ACK OK，並將數值累加至當前溫點。

SoC 只在收到 RAW_END 之後的有效 ACK OK 才計數。提前 OK 會被忽略，ERROR 可提早取消。RAW_END 後等待 ACK 最多 10 秒。PC 有固定大小背景佇列，佇列滿、磁碟失敗或 20 秒無資料會取消傳輸。錄影在產生 RAW 擷取資料前先預留緩衝區，PC 尚在接收或存檔時會跳過這張擷取並增加 `skipped`，預覽繼續運作。

HELLO 回覆包含 `record_crc_retry:true` 時，由 Toolkit 啟動的一般錄影可在目前影格的 RAW_DATA 或 RAW_END payload CRC 錯誤時回覆 `@0 ACK <transfer_id> RETRY`。Toolkit 會先清除該張的 `.raw.part`。533 中止該 transfer，使用新的 `transfer_id` 重送同一張 RAW，保留原本的 capture session、影格編號與檔名。每張最多重送一次。其他錯誤使用 ACK ERROR。收到停止指令、斷線或重送失敗時，結束本次擷取。

HELLO 回覆包含 `snapshot_crc_retry:true` 時，由 Toolkit 啟動的 `EXEC raw SNAPSHOT` 也可使用同一套 ACK RETRY。每個 RAW 階段最多重送一次，已成功寫入的階段會保留。

FFC 到期時會先完成正在傳送的錄影 RAW，再執行快門校正。校正期間保留同一筆錄影的計數，校正完成後繼續擷取。Toolkit 在收到 `GET system status` 的 `shutter_calibrating:true` 且目前沒有 RAW 傳輸時顯示暫停狀態。USB 寫入失敗、PC 拒收、存檔 ACK 逾時與校正失敗會記錄各自的停止原因，未完成的 RAW 會從 PC 暫存清除。

## CFG 套用方式

下表是內部 CFG key 與既有套用規則；API 2 對外的 module／parameter 對照見 [新版指令表](application_command_api.md)。

`frame` 於下一張相關 frame 套用，`immediate` 立即要求套用，`next_start` 於下一次啟動套用，`restart` 需重啟。FFC enable 在沒有可用 table 時先排程校正，完成校正後才會套用補償。

Histogram 與 Weighted enable 互斥；SET 後重新 LIST 取得連動的新值。Histogram 必須 low < high。小數設定只接受一位有效小數。無效值或保存失敗回覆 rejected，沿用既有 rollback。

完整清單如下；實際程式介面以 LIST 為準。

| Key | Group | Range / step | Apply |
|---|---|---|---|
| `liveview_mirror` | Display | 0..1 / 1 | restart |
| `pseudo_color_mode` | Display | 0..3 / 1 | frame |
| `temporal_nr_strength` | Display | 0..3 / 1 | frame |
| `spatial_nr_strength` | Display | 0..3 / 1 | frame |
| `output_route` | Liveview | 0..2 / 1 | frame |
| `mipi_source` | Liveview | 0..5 / 1 | frame |
| `fps` | Liveview | 30..60 / 30 | restart |
| `startup_skip_frames` | Liveview | 0..2147483647 / 1 | restart |
| `nuc_correction` | NUC | 0..1 / 1 | immediate |
| `bpr_correction` | BPR | 0..1 / 1 | immediate |
| `runtime_bpr_enable` | BPR | 0..1 / 1 | immediate |
| `shutter_interval_sec` | FFC | 0..2147483647 / 1 | immediate |
| `shutter_close_wait_ms` | FFC | 1..2147483647 / 1 | immediate |
| `ffc_correction` | FFC | 0..1 / 1 | immediate |
| `ffc_startup_enable` | FFC | 0..1 / 1 | next_start |
| `ffc_shading_enable` | FFC | 0..1 / 1 | frame |
| `tdc_sensor_enable` | TDC | 0..1 / 1 | immediate |
| `tdc_lens_enable` | TDC | 0..1 / 1 | immediate |
| `tdc_interval_sec` | TDC | 1..2147483647 / 1 | restart |
| `tdc_sensor_reference_temperature_c` | TDC | −40.0..125.0 °C / 0.1 | immediate |
| `tdc_lens_reference_temperature_c` | TDC | −40.0..125.0 °C / 0.1 | immediate |
| `agc_histogram_p1_p99_enable` | AGC | 0..1 / 1 | frame |
| `agc_histogram_p1_p99_temporal_previous_percent` | Histogram | 0..99 / 1 | frame |
| `agc_histogram_p1_p99_percentile_low` | Histogram | 0..99 / 1 | frame |
| `agc_histogram_p1_p99_percentile_high` | Histogram | 1..100 / 1 | frame |
| `agc_histogram_p1_p99_minimum_span_dn` | Histogram | 0..4095 / 1 | frame |
| `agc_weighted_enable` | AGC | 0..1 / 1 | frame |
| `agc_weighted_clip_limit` | Weighted | 0..100 / 0.1 | frame |
| `agc_weighted_gain_limit` | Weighted | 0..429496729.5 / 0.1 | frame |
| `agc_weighted_gain_limit_low` | Weighted | 0..429496729.5 / 0.1 | frame |
| `agc_weighted_gain_limit_high_span_dn` | Weighted | 0..4095 / 1 | frame |
| `agc_weighted_hot_memory_enable` | Weighted | 0..1 / 1 | frame |
| `agc_weighted_adaptive_gain_enable` | Weighted | 0..1 / 1 | frame |
| `agc_weighted_adaptive_gain_min` | Weighted | 0..255 / 0.1 Gray/DN | frame |
| `agc_weighted_adaptive_gain_max` | Weighted | 0..255 / 0.1 Gray/DN | frame |
| `agc_weighted_adaptive_gain_target_span` | Weighted | 1..255 / 1 Gray | frame |

`LIST system settings` 與 `LIST bpr settings` 回傳的 `bpr_correction` 描述含 `"scope":"static"` 時，兩個 BPR 開關各自獨立。舊韌體沒有此標記時，`bpr_correction` 仍是補點總開關。

- `SET bpr enable 0|1` 只切換 Static BPR 的靜態補點，保留已偵測的動態座標。
- `SET bpr runtime_enable 0` 停止動態偵測與補點並立即清除動態表。由關切到 `1` 後，於下次成功的 FFC 或 FFC Shading 建立動態表。即使 Static BPR 關閉，仍會修補所有動態判定的座標。
- 兩個開關都會保存至 CFG，切換時不會主動觸發快門。兩者都開時同一座標只補一次，兩者都關才停用全部補點。單獨關閉 FFC 補償會保留目前的動態表。

## 驗證邊界

- `python tests/integration/test_virtual_com.py`：實際 C service 的指令分流、CRC/chunk、PC ACK、早期 NACK、提前／缺少 ACK、斷線、舊 session、停止取消；另用 Python struct/zlib 驗證完整 614400-byte RAW。
- `python tests/integration/test_virtual_com_capture.py`：實際背景 writer thread、copy buffer、busy 跳幀、Stop 完成當前張、PC failure 不計數、三種階段。
- `python tests/integration/test_app_config.py` 驗證 36 項 CFG 設定、保存與回復、數值和跨欄位限制。
- `python tests/unit/test_cfg_upload.py`：上傳位元組一致性、上一版備份、CRC／序號與暫存清理。Toolkit 有同名測試，涵蓋兩種 CFG、進度、取消與逾時。
- Toolkit：`python -m unittest discover -s tests -p test_virtual_com.py -v` 與 `test_serial_terminal.py`，涵蓋 Qt fake COM、自動握手、設定、RAW 存檔與結果路徑、CRC、磁碟錯誤、重連 ACK 隔離。

以上是原始碼／主機端驗證。ARM SDK build、裝置 USB 列舉、實際吞吐量、UVC 與 RAW 同時傳送、實機斷線／重連及長時間錄影仍需板端測試。
