# NT533 Virtual COM：Framing v1／Application API 2

## 使用方式

1. 使用 UVC output 模式啟動韌體；CDC 與 UVC 一起列舉，不需要先在 PC 開啟 UVC 視窗。
2. 開啟 Toolkit 的 **Serial Terminal**，選擇 USB CDC COM，按 **Connect**。
3. Toolkit 自動送 `HELLO` → `LIST system settings`／`GET system status`。Device Settings 依韌體回報的 schema 建立控制項。
4. 選擇設定後按 **Write**。`GET`／`LIST` 是保存的 CFG 值；介面會提示立即、下一張 frame 或重啟才套用。`GET system status` 回傳部分目前 runtime 狀態。
5. **RAW Capture to PC** 可選 Snapshot 階段，或選 Recording 階段與張數後開始。接收成功後使用既有 **Open Last Result Folder**。

預設輸出：`Thermal_RAW_Results/virtual_com/<timestamp>/`。沿用 Toolkit 全域 output root，不另設 Serial Terminal 專用資料夾欄位。每次 snapshot／recording session 各用一個資料夾，同一次 snapshot 的多個階段放在一起。

正常 Snapshot／Recording 不建立 SoC RAW 輸出目錄、不寫 SD，也不在失敗時退回 SoC 存檔。CFG、校正表仍保存在 SoC；UART 的 **Show current YUV statistics** 是既有獨立診斷，Y8/JPEG 診斷檔仍存在 SoC，不屬於 RAW Capture。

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

`Driver/CDC` 負責 USB、DMA/cache、接收執行緒與同步傳送。`Pipeline/command` 負責指令、封包與服務生命週期。RAW owner 不執行 USB 或磁碟寫入；只有來源仍有效時的 copy，最多一個 RAW job。單一快照預留四個 UINT16 RAM buffer，錄影共用 input copy buffer。

命令 worker 不屬於 CDC RX thread，所以 `EXEC liveview RESTART` 不會從 RX thread join 自己。PC 存檔 ACK 直接由 RX handler 處理，不排在 FFC 等較慢控制命令後面。TX frame 鎖保證 header／payload 不會被其他回覆插入；不同 frame 之間可以交錯傳送控制回覆。

## Application Command API 2

韌體使用 Application Command API 2，HELLO 回報 Sensor／Lens 各自的溫度讀取能力，封包使用 Framing v1。完整指令、46 項參數對照和操作說明見 [Application Command API 2](application_command_api.md)。

```text
GET weighted_mapping clip_limit
SET spatial_mean kernel_size 5
GET sensor temperature
GET lens temperature
EXEC nuc CAPTURE LOW
EXEC raw RECORD corrected 30
EXEC firmware ENTER DFU
LIST system modules
```

## 指令格式

Toolkit 傳送的一般 UTF-8 文字與協定指令都以 CRLF（`\r\n`）結束。SoC 收到完整 CRLF 才處理一行，即使 CR 和 LF 分在兩個 USB 接收區塊也能辨識。每行內容最多 1024 bytes。含單獨 CR、單獨 LF、NUL 或超長的資料會丟棄到下一個 CRLF。

```text
@<request_id> <COMMAND> [arguments]\r\n
```

request_id 為非零 UINT32，由 PC 遞增；同時等待的要求最多 8 個。回覆的 header 帶相同 request_id。動作逾時不自動重送，先查 `GET system status` 確認，避免重複校正或擷取。

| 指令 | 行為 |
|---|---|
| `HELLO` | 回報 `protocol:1`、RAW 尺寸與位元格式、`chunk`、`link_session` 及裝置能力。每次重新連線時重新握手，結束舊 RAW session。 |
| `LIST system settings` | 回傳全部 46 個 CFG 及 Gamma／快門兩個 runtime 設定，共 48 項。 |
| `GET <module> <parameter>` | 讀取設定或狀態。 |
| `SET <module> <parameter> <value>` | 驗證、保存 CFG 或套用 runtime 控制，回覆 value、apply 與 persistent。 |
| `EXEC <module> <operation> [arguments...]` | 直接執行 RAW 擷取、NUC、TDC、FFC、Liveview restart 或 DFU。完整名稱與參數見 [API 2 指令表](application_command_api.md)。 |
| `LIST <module> commands` / `LIST <module> settings` | 列出該模組的指令或設定；system 代表全部模組。 |
| `FILE ...` | CFG／校正表上下載，見下節檔案傳輸格式。 |
| `@0 ACK transfer_id OK` / `ERROR` / `RETRY` | PC RAW 完成／拒收／重傳通知，保留 request_id=0；不是一般命令回覆。 |

韌體沒有舊版 Application 指令入口，也不將 API 2 轉換成舊指令。舊版指令會回覆 `ok:false`。

Snapshot 與 Recording 開始前共用 RAW 階段檢查。指定 `agc` 時需要 Histogram 或 Weighted Mapping 正在生效，否則回 `RAW_AGC_DISABLED`。指定 `dns` 時需要啟用 RAW denoise，否則回 `RAW_DENOISE_DISABLED`。Original 與 Corrected 可在 AGC／降噪關閉時擷取。

範例（Toolkit console 可直接輸入不含 `@id` 的已知指令，會自動補 ID）：

```text
@1 HELLO
@2 LIST system settings
@3 SET weighted_mapping enable 1
@4 SET weighted_mapping clip_limit 2.3
@5 SET spatial_mean enable 1
@6 EXEC raw SNAPSHOT all
@7 EXEC raw RECORD corrected 30
@8 EXEC raw STOP
```

一般文字，例如 `hello`，維持 `[CDC Echo] hello` 測試用途。正式回覆、事件及 RAW 全部使用以下 binary frame，不能用純文字終端直接解碼 RAW。

UART 提供 Bright/Dark BPR，以及 TDC 校正指引、重載和讀溫。切換 output_mode=RTSP 並重啟後需要 UART 切回 UVC，才能重新使用 CDC。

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

START／CANCEL 不帶參數；CAPTURE／FINISH 只接受 LOW 或 HIGH，不帶溫度或張數。`EXEC nuc CANCEL` 可取消未完成的校正。FINISH HIGH 後仍需由 PC 計算 K/B，再執行 FILE BEGIN nuc_kb／DATA／END，成功載入後才完成整次校正。

韌體在 `HELLO` 回傳 `nuc_raw_calibration:true`。Toolkit 的 **Calibrate NUC** 子視窗提供 **Average Frames per Point**，範圍 1～64，預設 4。按 **Start Calibration** 後，Toolkit 保存畫面上的張數供本次低溫和高溫擷取使用，533 驗證並載入 DPC 表。無法載入時回覆 `NUC_DPC_REQUIRED`，請先執行 **Calibrate BPR** 或上傳有效 DPC 表。

待黑體穩定後依序按 **Capture Low**、**Capture High**。Toolkit 每次發一條 `EXEC nuc CAPTURE` 取得一張 640×480 little-endian UINT16 RAW。這些封包使用 `kind:"nuc"` 與 `stage:"nuc_low"` 或 `stage:"nuc_high"`。Toolkit 檢查長度與 CRC 後回 ACK OK，並確認 533 回覆成功。Toolkit 收齊該溫點的張數，於記憶體逐像素平均並四捨五入，再送出 `EXEC nuc FINISH`。兩組平均 RAW 用來計算 Q7 K 和有號加法 B，並以 `FILE BEGIN nuc_kb` 傳回。533 驗證、成對保存及載入後開啟 NUC，回覆 `completed:"nuc_kb_upload"` 與 `apply:"loaded"`。

`GET system status` 的 `nuc_phase` 為 0（閒置）、1（低溫）、2（高溫）或 3（等候 K/B）。`nuc_table_loaded` 和 `nuc_active` 回報表格載入與 NUC 啟用狀態。校正期間允許讀取狀態、擷取當前溫點的 RAW，以及在等候 K/B 階段上傳。重新握手、連線中斷或閒置 15 分鐘會取消未完成的校正並恢復 FFC 排程。取樣、驗證或傳輸在提交前失敗時保留舊 K/B。

## Toolkit BPR 校正

韌體在 `HELLO` 回傳 `bpr_capture:true` 和 DPC 上傳路徑時，Toolkit 在 **Calibration** 提供 **Calibrate BPR**。可在子視窗調整 **BPR Parameters**。開啟 Liveview 和快門，再按 **Start Calibration** 保存並套用參數，依序對準充滿畫面的穩定黑體並按 **Capture Low**（25 °C）及 **Capture High**（50 °C）。兩組各用 `EXEC raw RECORD original 12 BPR` 擷取 12 張 PC 已確認保存的 RAW。

BPR 擷取開始前會暫停 ISP DPC，並丟棄管線內尚未更新的影像。擷取期間會暫緩 FFC，避免在 DPC 停用時更新補償表。每組擷取完成、停止或失敗時，恢復先前 ISP DPC 狀態。若快門關閉或 ISP DPC 無法停用，裝置分別回覆 `BPR_SHUTTER_CLOSED` 或 `BPR_DPC_BYPASS_FAILED`。

Toolkit 取 Low 第一張作為 Temperature A、High 第一張作為 Temperature B、Low 全部 12 張供 NETD，執行現有 Bad pixel calibration。成功輸出的 `dpc_table.bin` 會由既有 File Transfer 上傳。存檔後會重新載入 DPC 並保留 BPR 開關狀態。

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
| `nuc_kb` | `/mnt/userdata/thermal_op/K.bin` 與 `/mnt/userdata/thermal_op/B.bin` |
| `tdc_sensor` | `/mnt/userdata/thermal_op/DCC_value.bin` |
| `tdc_lens` | `/mnt/userdata/thermal_op/LC_value.bin` |
| `ffc_shading` | `/mnt/userdata/thermal_op/ffc_shading.bin` |

CFG 最多 2 MiB。DPC 必須是 16,384 bytes 的 Novatek SIE 表，韌體會檢查列標記、座標順序與結尾。兩種檔案都會驗證長度與 CRC32，再以同目錄暫存檔原樣替換，原檔保留為 `.bak`。PC 收到完成回覆後顯示 **Saved**。

CFG 由 **Restart Liveview** 載入，USB 重新列舉後需重連 COM。Application CFG 上傳後，個別 CFG 項目的儲存需等重啟載入完畢。DPC 和 NUC K/B 存檔後，正在運行的 Liveview 會重新載入該表組並保留校正開關狀態。Liveview 停止時，會在下次啟動載入已存的表。

K 與 B 各為 640×480 個 little-endian 16-bit 值，每份 614,400 bytes。K 的 Q7 數值範圍是 1 到 255，B 是有號 offset。Toolkit 會以 K 接 B 的順序傳送一筆 1,228,800 bytes 的資料。533 收到完整資料並通過檢查後成對保存與載入。

FFC Shading 檔共 614,432 bytes。Toolkit 與 533 會驗證 32-byte header、NT533 profile、尺寸、Q7、TDC 欄位及表格校驗值。上傳通過後替換檔案，運行中的 Liveview 載入新表，套用時沿用現有 FFC Shading、NUC 及 TDC 設定。

| 命令 | 回覆與行為 |
|---|---|
| `FILE BEGIN type size crc32` | 指定表中的檔案類型、位元組數及十進位 IEEE CRC32。回傳 `upload_id`、`chunk` 與目的 `path`。K/B 的 `path` 為保存目錄。 |
| `FILE DATA upload_id sequence hex` | 每段最多 256 原始位元組，以十六進位編碼。序號從 0 開始，逐段等待 `received`、`next_sequence`。 |
| `FILE END upload_id` | 校驗並存檔後回傳 `completed`、路徑、`bytes`、`crc32` 與 `apply`。CFG 回傳 `cfg_upload` 與 `restart`。校正表回傳 `dpc_upload`、`nuc_kb_upload`、`ffc_shading_upload` 或 `tdc_table_upload`，`apply` 為 `loaded`（已載入）、`next_liveview`（下次啟動載入）或 `reload_failed`（已存檔，載入時發生錯誤）。 |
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
{"kind":"snapshot","stage":"corrected","filename":"snapshot_0001_corrected_raw16_640x480.raw","session_id":1,"link_session":3,"frame_index":1,"timestamp_us":123456,"width":640,"height":480,"bytes":614400,"format":"u16le","container_bits":16,"sensor_bits":12}
```

`session_id` 識別一次 Snapshot、Recording 或單張 NUC 擷取，`link_session` 識別本次 HELLO 協商。一般擷取以兩者和 kind 歸組，`timestamp_us` 來自 SDK frame timestamp。Recording 的 `frame_index` 從 0 起算。NUC 單張擷取的 `frame_index` 和 `timestamp_us` 為 0。`sensor_bits=12` 表示感測器名義範圍，傳輸保留完整 UINT16。

韌體在 HELLO 回傳 `ffc_raw_capture:true` 時，Toolkit 的 Calibration 提供 **Run FFC + Save RAW**。533 將此次取樣保留在 RAM，重新打開快門後使用同一個 snapshot session 傳回四組 `ffc_original` 和 `ffc_input`。每組兩檔共用 `frame_index`（1～4）和擷取的 `timestamp_us`。Original 是 VCAP RAW，FFC 輸入則是經當下啟用的 TDC／NUC 後實際用來平均的 RAW。完成事件記錄 `saved`、`target` 和 `ffc_calibration_ok`。若四組取樣完整且快門重新打開，即使後段校正驗證失敗仍可取回 RAW。

RAW_DATA 每包最多 16384 bytes。640×480 RAW 共 614400 bytes，38 包 DATA。533 可將 RAW_DATA 表頭與 payload 合成一次 CDC 寫入，合併長度需在 USB 封包邊界前結束。RAW_END payload 如下。

```json
{"bytes":614400,"crc32":1234567890}
```

crc32 是整張 RAW 的實際 CRC。PC 檢查每包 CRC、transfer／request／sequence、總長度與整張 CRC。Snapshot 與 Recording 會寫 `.raw.part`、同步寫入磁碟、保存 `frames.jsonl`、改名為 `.raw`，更新 `manifest.json` 後回 ACK OK。NUC 擷取在 Toolkit 記憶體確認整張 RAW 後回 ACK OK，並將數值累加至當前溫點。

SoC 只在收到 RAW_END 之後的有效 ACK OK 才計數。提前 OK 會被忽略，ERROR 可提早取消。RAW_END 後等待 ACK 最多 10 秒。PC 有固定大小背景佇列，佇列滿、磁碟失敗或 20 秒無資料會取消傳輸。錄影使用 `skipped` 記錄因 PC 尚在接收或存檔而略過的影格。

HELLO 回覆包含 `record_crc_retry:true` 時，由 Toolkit 啟動的一般錄影可在目前影格的 RAW_DATA 或 RAW_END payload CRC 錯誤時回覆 `@0 ACK <transfer_id> RETRY`。Toolkit 會先清除該張的 `.raw.part`。533 中止該 transfer，使用新的 `transfer_id` 重送同一張 RAW，保留原本的 capture session、影格編號與檔名。每張最多重送一次。其他錯誤使用 ACK ERROR。收到停止指令、斷線或重送失敗時，結束本次擷取。

HELLO 回覆包含 `snapshot_crc_retry:true` 時，由 Toolkit 啟動的 `EXEC raw SNAPSHOT` 也可使用同一套 ACK RETRY。每個 RAW 階段最多重送一次，已成功寫入的階段會保留。

FFC 到期時會先完成正在傳送的錄影 RAW，再執行快門校正。校正期間保留同一筆錄影的計數，校正完成後繼續擷取。Toolkit 在收到 `GET system status` 的 `shutter_calibrating:true` 且目前沒有 RAW 傳輸時顯示暫停狀態。USB 寫入失敗、PC 拒收、存檔 ACK 逾時與校正失敗會記錄各自的停止原因，未完成的 RAW 會從 PC 暫存清除。

## CFG 套用方式

下表是內部 CFG key 與既有套用規則；API 2 對外的 module／parameter 對照見 [新版指令表](application_command_api.md)。

`frame`：下一張相關 frame；`immediate`：立即要求套用；`next_start`：下一次啟動；`restart`：重啟才套用；`restart_disconnect`：重啟並可能失去 CDC。FFC enable 在沒有可用 table 時先排程校正，並非收到 SET 回覆即已完成補償。

Histogram 與 Weighted enable 互斥；SET 後重新 LIST 取得連動的新值。Histogram 必須 low < high；Spatial kernel 只允許 3／5／9；動態保護 hysteresis 必須小於 motion threshold。小數設定只接受一位有效小數。無效值或保存失敗回覆 rejected，沿用既有 rollback。

完整清單如下；實際程式介面以 LIST 為準。

| Key | Group | Range / step | Apply |
|---|---|---|---|
| `output_mode` | Liveview | 0..1 / 1 | restart_disconnect |
| `liveview_mirror` | Display | 0..1 / 1 | restart |
| `pseudo_color_mode` | Display | 0..3 / 1 | frame |
| `fps` | Liveview | 1..60 / 1 | restart |
| `startup_skip_frames` | Liveview | 0..2147483647 / 1 | restart |
| `runtime_skip_frames` | Liveview | 0..2147483647 / 1 | frame |
| `nuc_correction` | NUC | 0..1 / 1 | immediate |
| `bpr_correction` | BPR | 0..1 / 1 | immediate |
| `bpr_threshold` | BPR | 0..2147483647 / 1 | restart |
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
| `agc_weighted_gain_limit` | Weighted | 0..4 / 0.1 | frame |
| `agc_weighted_gain_limit_low` | Weighted | 0..4 / 0.1 | frame |
| `agc_weighted_gain_limit_high_span_dn` | Weighted | 0..4095 / 1 | frame |
| `agc_weighted_fast_optimize_enable` | Weighted | 0..1 / 1 | frame |
| `agc_weighted_fast_optimize_strength_percent` | Weighted | 0..200 / 1 | frame |
| `agc_weighted_band_weight` | Weighted | 1..4 / 0.1 | frame |
| `agc_weighted_band_low_percentile` | Weighted | 0..99 / 1 | frame |
| `agc_weighted_band_high_percentile` | Weighted | 1..100 / 1 | frame |
| `raw_temporal_denoise_spatial_enable` | Denoise | 0..1 / 1 | frame |
| `raw_temporal_denoise_spatial_kernel_size` | Denoise | 3..9 / 1 | frame |
| `raw_temporal_denoise_legacy_enable` | Denoise | 0..1 / 1 | frame |
| `raw_temporal_denoise_threshold_dn` | Denoise | 1..16383 / 1 | frame |
| `raw_temporal_denoise_history_shift` | Denoise | 1..3 / 1 | frame |
| `raw_temporal_denoise_legacy_history_limit_dn` | Denoise | 0..16383 / 1 | frame |
| `raw_temporal_denoise_motion_protection_enable` | Denoise | 0..1 / 1 | frame |
| `raw_temporal_denoise_motion_history_permille` | Denoise | 0..990 / 1 | frame |
| `raw_temporal_denoise_motion_strong_threshold_dn` | Denoise | 2..16383 / 1 | frame |
| `raw_temporal_denoise_motion_hysteresis_dn` | Denoise | 0..16383 / 1 | frame |
| `raw_temporal_denoise_motion_hold_frames` | Denoise | 0..255 / 1 | frame |
| `raw_temporal_denoise_motion_history_limit_dn` | Denoise | 0..16383 / 1 | frame |

## 驗證邊界

- `python tests/test_virtual_com.py`：實際 C service 的指令分流、CRC/chunk、PC ACK、早期 NACK、提前／缺少 ACK、斷線、舊 session、停止取消；另用 Python struct/zlib 驗證完整 614400-byte RAW。
- `python tests/test_virtual_com_capture.py`：實際背景 writer thread、copy buffer、busy 跳幀、Stop 完成當前張、PC failure 不計數、四種階段。
- `python tests/test_raw_denoise_config.py` 驗證 46 項 CFG 設定、保存與回復、數值和跨欄位限制。
- `python tests/test_cfg_upload.py`：上傳位元組一致性、上一版備份、CRC／序號與暫存清理。Toolkit 有同名測試，涵蓋兩種 CFG、進度、取消與逾時。
- Toolkit：`python -m unittest discover -s tests -p test_virtual_com.py -v` 與 `test_serial_terminal.py`，涵蓋 Qt fake COM、自動握手、設定、RAW 存檔與結果路徑、CRC、磁碟錯誤、重連 ACK 隔離。

以上是原始碼／主機端驗證。ARM SDK build、裝置 USB 列舉、實際吞吐量、UVC 與 RAW 同時傳送、實機斷線／重連及長時間錄影仍需板端測試。
