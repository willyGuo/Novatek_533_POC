# Virtual COM Application Command API 2

韌體使用 Application Command API 2。HELLO 回覆封包版本 `protocol:1` 與裝置能力。Binary Header／CRC32／RAW 傳輸使用 Framing v1。

```text
@ID GET  <module> <parameter>
@ID SET  <module> <parameter> <value>
@ID EXEC <module> <operation> [arguments...]
@ID LIST <module> <item>
```

Action 與 operation 大寫；module、parameter 小寫，完整名稱保留底線。ID 為非零 UINT32；每條指令以 CRLF 結束。下列清單省略 `@ID`。

## 設定參數

下表 46 項均支援 GET／SET。GET 回傳保存值。SET 驗證、保存並依各欄位的套用方式更新。`LIST system settings` 回傳這 46 項及 Gamma、快門兩項 runtime-only 設定，共 48 項。

| Module | Parameter | CFG key | apply |
|---|---|---|---|
| `liveview` | `fps` | `fps` | `restart` |
| `liveview` | `output_mode` | `output_mode` | `restart_disconnect` |
| `liveview` | `mirror` | `liveview_mirror` | `restart` |
| `liveview` | `pseudo_color_mode` | `pseudo_color_mode` | `frame` |
| `liveview` | `startup_skip_frames` | `startup_skip_frames` | `restart` |
| `liveview` | `runtime_skip_frames` | `runtime_skip_frames` | `frame` |
| `weighted_mapping` | `enable` | `agc_weighted_enable` | `frame` |
| `weighted_mapping` | `clip_limit` | `agc_weighted_clip_limit` | `frame` |
| `weighted_mapping` | `gain_limit` | `agc_weighted_gain_limit` | `frame` |
| `weighted_mapping` | `gain_limit_low` | `agc_weighted_gain_limit_low` | `frame` |
| `weighted_mapping` | `gain_limit_high_span_dn` | `agc_weighted_gain_limit_high_span_dn` | `frame` |
| `weighted_mapping` | `fast_optimize_enable` | `agc_weighted_fast_optimize_enable` | `frame` |
| `weighted_mapping` | `fast_optimize_strength_percent` | `agc_weighted_fast_optimize_strength_percent` | `frame` |
| `weighted_mapping` | `band_weight` | `agc_weighted_band_weight` | `frame` |
| `weighted_mapping` | `band_low_percentile` | `agc_weighted_band_low_percentile` | `frame` |
| `weighted_mapping` | `band_high_percentile` | `agc_weighted_band_high_percentile` | `frame` |
| `percentile_linear` | `enable` | `agc_histogram_p1_p99_enable` | `frame` |
| `percentile_linear` | `percentile_low` | `agc_histogram_p1_p99_percentile_low` | `frame` |
| `percentile_linear` | `percentile_high` | `agc_histogram_p1_p99_percentile_high` | `frame` |
| `percentile_linear` | `temporal_previous_percent` | `agc_histogram_p1_p99_temporal_previous_percent` | `frame` |
| `percentile_linear` | `minimum_span_dn` | `agc_histogram_p1_p99_minimum_span_dn` | `frame` |
| `spatial_mean` | `enable` | `raw_temporal_denoise_spatial_enable` | `frame` |
| `spatial_mean` | `kernel_size` | `raw_temporal_denoise_spatial_kernel_size` | `frame` |
| `temporal_basic` | `enable` | `raw_temporal_denoise_legacy_enable` | `frame` |
| `temporal_basic` | `threshold_dn` | `raw_temporal_denoise_threshold_dn` | `frame` |
| `temporal_basic` | `history_shift` | `raw_temporal_denoise_history_shift` | `frame` |
| `temporal_basic` | `history_limit_dn` | `raw_temporal_denoise_legacy_history_limit_dn` | `frame` |
| `temporal_motion` | `enable` | `raw_temporal_denoise_motion_protection_enable` | `frame` |
| `temporal_motion` | `history_permille` | `raw_temporal_denoise_motion_history_permille` | `frame` |
| `temporal_motion` | `strong_threshold_dn` | `raw_temporal_denoise_motion_strong_threshold_dn` | `frame` |
| `temporal_motion` | `hysteresis_dn` | `raw_temporal_denoise_motion_hysteresis_dn` | `frame` |
| `temporal_motion` | `hold_frames` | `raw_temporal_denoise_motion_hold_frames` | `frame` |
| `temporal_motion` | `history_limit_dn` | `raw_temporal_denoise_motion_history_limit_dn` | `frame` |
| `bpr` | `enable` | `bpr_correction` | `immediate` |
| `bpr` | `threshold` | `bpr_threshold` | `restart` |
| `nuc` | `enable` | `nuc_correction` | `immediate` |
| `ffc` | `enable` | `ffc_correction` | `immediate` |
| `ffc` | `startup_enable` | `ffc_startup_enable` | `next_start` |
| `ffc` | `shading_enable` | `ffc_shading_enable` | `frame` |
| `ffc` | `interval_sec` | `shutter_interval_sec` | `immediate` |
| `ffc` | `close_wait_ms` | `shutter_close_wait_ms` | `immediate` |
| `tdc` | `sensor_enable` | `tdc_sensor_enable` | `immediate` |
| `tdc` | `lens_enable` | `tdc_lens_enable` | `immediate` |
| `tdc` | `interval_sec` | `tdc_interval_sec` | `restart` |
| `tdc` | `sensor_reference_temperature_c` | `tdc_sensor_reference_temperature_c` | `immediate` |
| `tdc` | `lens_reference_temperature_c` | `tdc_lens_reference_temperature_c` | `immediate` |

Weighted Mapping 與 Percentile Linear 維持互斥。三種降噪可依既有設計組合。`spatial_mean kernel_size` 支援 3、5、9；Percentile Linear 預設 P1／P99，可調整百分位，`temporal_previous_percent` 平滑的是映射上下限。

```text
GET weighted_mapping clip_limit
SET weighted_mapping clip_limit 2.3
SET weighted_mapping band_weight 1.5
GET weighted_mapping band_weight
SET percentile_linear percentile_low 1
SET percentile_linear percentile_high 99
SET spatial_mean kernel_size 5
SET temporal_basic threshold_dn 12
SET temporal_motion history_permille 900
```

設定回覆保留 `key` 與字串 `value`，並提供 `module`、`parameter`、`apply`、`persistent`。Schema 另提供 `group`、`min`、`max`、`step`；目前生效方式包含 `frame`、`immediate`、`next_start`、`restart`、`restart_disconnect`。

## 即時控制

| 指令 | 說明 |
|---|---|
| `GET gamma enable` | 目前 Gamma 開關，value 為字串 0／1 |
| `SET gamma enable <value>` | value 為 0／1，立即套用，重啟重新採用 ISP CFG |
| `GET shutter state` | GPIO 回報的 `open`、`closed` 或 `unknown` |
| `SET shutter state <value>` | value 為 OPEN／CLOSE，立即控制快門 |

這兩項回覆 `persistent:false`、`apply:runtime_only`，不保存至 Application CFG。

## 個別溫度

```text
GET sensor temperature
GET lens temperature
```

兩條指令各自只呼叫對應的讀取函式，不依賴 TDC enable。HELLO 的 `sensor_temperature:true`、`lens_temperature:true` 分別代表支援。成功回覆：

```json
{"ok":true,"module":"sensor","parameter":"temperature","value":31.1250,"unit":"C"}
```

失敗或非有限值回覆 `ok:false`，error 為 `SENSOR_TEMPERATURE_READ_FAILED` 或 `LENS_TEMPERATURE_READ_FAILED`。Toolkit 只更新該通道的數值或失敗狀態，顯示 °C 小數四位。沒有合併溫度指令；先前的 `TDC TEMPERATURE` 已移除。

## ATTO640 GSK

```text
GET sensor gsk
SET sensor gsk 0x016D
```

SET 接受 `0x0000` 到 `0x03FF`，寫入後回讀驗證，並將 `sensor_gsk` 儲存至 `/mnt/userdata/tiffany_thermal.cfg`。兩項操作都成功後回覆如下。GET 回傳感測器目前值，回覆為 `apply:"runtime_only"`、`persistent:false`。

```json
{"ok":true,"module":"sensor","parameter":"gsk","value":"0x016D","apply":"immediate","persistent":true}
```

輸入錯誤回覆 `INVALID_GSK_VALUE`。讀取失敗回覆 `SENSOR_GSK_READ_FAILED`，寫入或回讀驗證失敗回覆 `SENSOR_GSK_WRITE_FAILED`。CFG 存檔失敗回覆 `SENSOR_GSK_CFG_SAVE_FAILED`，並還原原先的硬體值。若無法還原，回覆 `SENSOR_GSK_RESTORE_FAILED`。剛上傳 Application CFG 時，先執行 **Restart Liveview** 載入檔案，否則 SET 回覆 `SENSOR_GSK_CFG_RESTART_REQUIRED`。

開機或 **Restart Liveview** 時，SoC 在 Sensor 初始化後套用 CFG 的 `sensor_gsk`。預設 `off`，缺少欄位時也略過寫入。也可用 Toolkit 的 **Application CFG** 上傳帶有該欄位的設定檔。UART 的 **9. Lynred GSK** 選單提供即時試調，按 `w` 後在 `0x` 提示後輸入 `016D`，按 `r` 讀取目前值。

## 狀態

| 指令 | 內容 |
|---|---|
| `GET system status` | 整體狀態與 firmware，包含目前 AGC 模式 |
| `GET liveview status` | liveview、fps、output_mode、liveview_mirror、pseudo_color_mode |
| `GET nuc status` | nuc_active、nuc_table_loaded、nuc_phase |
| `GET tdc status` | tdc_active、sensor_active、lens_active、sensor_table_loaded、lens_table_loaded、interval_sec、sensor_reference_temperature_c、lens_reference_temperature_c、reference_update_pending |
| `GET tdc diagnostic` | 10 點虛擬 TDC CPU 與 GFX 比對診斷 |
| `GET ffc status` | ffc、ffc_ready、shutter_calibrating |
| `GET raw status` | capture_busy、recording、saved、skipped、target、reason |

`tdc_active` 表示至少一個元件正在套用補償，`sensor_active` 與 `lens_active` 顯示各自的套用狀態。`SET tdc sensor_enable 0` 或 `SET tdc lens_enable 0` 各自關閉該元件，存檔後排程背景更新。後續溫度讀取失敗時沿用最近一次有效補償表。
`SET tdc sensor_reference_temperature_c 26.5` 和 `SET tdc lens_reference_temperature_c 30.0` 分別保存兩個元件的參考溫度。在 TDC 啟用時，存檔成功後就要求背景重算，完成後於影格間切換。兩者的範圍皆為 −40.0 至 125.0°C，步進 0.1°C，預設 25.0°C。`GET tdc status` 回傳目前補償表使用的值，有有效表且已保存的值仍待套用時，`reference_update_pending` 為 `true`。

`GET liveview fps` 讀取保存值，`GET liveview status` 回報現在套用的 FPS。保存值在 Liveview 重啟後生效。VCAP 固定以 60 FPS 設定擷取，`fps=30` 時 APP 在 RAW 運算前依擷取時間戳取樣到約 30 FPS。

`SET liveview runtime_skip_frames 1` 表示每處理一張，略過下一張通過 FPS 取樣的影格。指令成功儲存設定後，APP 從下一張影格套用。以 60→30 FPS 為例，設 `1` 後 RAWALL 輸入約為 15 FPS，UVC 仍宣告 30 FPS。舊版在此設定下以 `3` 達到約 15 FPS，更新後請改為 `1`。

要使用 60 FPS 預覽，設定 `fps=60` 和 `runtime_skip_frames=0`，再執行 `EXEC liveview RESTART`。USB 重新列舉後，以 640×480 MJPEG 60 FPS 開啟預覽。實際幀率取決於擷取、影像處理與 USB 傳輸速度。

## 功能操作

| 指令 | 說明 |
|---|---|
| `EXEC raw SNAPSHOT [stage]` | 省略 stage 時採 all |
| `EXEC raw RECORD <stage> <count>` | 一般錄影，count 為 1～1,000,000 |
| `EXEC raw RECORD original <count> BPR` | BPR 取樣，期間暫停 ISP DPC |
| `EXEC raw STOP` | 停止錄影／BPR 取樣，完成目前傳送的一張 |
| `EXEC nuc START` | 開始 NUC 校正 |
| `EXEC nuc CAPTURE LOW` | 取得一張低溫 RAW |
| `EXEC nuc FINISH LOW` | 確認低溫取樣完成，進入高溫階段 |
| `EXEC nuc CAPTURE HIGH` | 取得一張高溫 RAW |
| `EXEC nuc FINISH HIGH` | 確認高溫取樣完成，等候上傳 K/B |
| `EXEC nuc CANCEL` | 取消未完成的校正，保留既有 K/B |
| `EXEC tdc CAPTURE [SENSOR\|LENS]` | 取得一張 Original RAW 與指定元件的溫度。省略參數會讀取兩路 |
| `EXEC tdc RELOAD` | 重新載入可用的 TDC 表並立即套用 |
| `EXEC ffc RUN` | 執行 FFC |
| `EXEC ffc RUN RAW` | 執行 FFC，傳回四組 Original／FFC 輸入 RAW |
| `EXEC ffc SHADING` | 執行 Shading 校正 |
| `EXEC liveview RESTART` | 重啟影像，USB 會重新列舉 |
| `EXEC firmware ENTER DFU` | 重啟進入 USB DFU，後續燒錄沿用 DFU 工具 |

NUC 的 START／CANCEL 無參數，CAPTURE／FINISH 的唯一參數為大寫 LOW 或 HIGH。指令不帶溫度值或平均張數；PC 對同一溫點逐次送出 CAPTURE，每次收到完整 RAW、驗證 CRC、回 `@0 ACK <transfer_id> OK` 並確認裝置成功回覆，才送下一條。Toolkit 每點預設 4 張，可設 1～64 張。

執行順序為 START → CAPTURE LOW（重複所需張數）→ FINISH LOW → CAPTURE HIGH（重複所需張數）→ FINISH HIGH。完成高溫取樣後，PC 計算 Q7 K／signed additive B，再使用 FILE 上傳 nuc_kb；收到 `completed:"nuc_kb_upload"`、`apply:"loaded"` 才代表整次校正完成。開始前須有運行中的 Liveview 及有效 DPC 表；否則分別回覆 `NUC_LIVEVIEW_REQUIRED`、`NUC_DPC_REQUIRED`。狀態可由 `GET nuc status` 查詢，nuc_phase 為 0（閒置）、1（低溫）、2（高溫）、3（等候 K/B）。

TDC 透過 HELLO 的 `tdc_raw_calibration:true` 宣告支援。`tdc_capture_component:true` 表示可傳入
`SENSOR` 或 `LENS`，只讀取該路溫度。回傳 `kind:"tdc"`、`stage:"original"` 的 640×480 RAW16。
PC 完成 RAW ACK 後，同一 request ID 的成功回覆包含 `sensor_c`、`lens_c`，未選的欄位為 `null`。
Toolkit 管理 Low／High、逐點平均和係數計算，
以 `FILE BEGIN tdc_sensor` 或 `FILE BEGIN tdc_lens` 上傳單張 1,228,800-byte float32 表。
上傳完成回覆 `completed:"tdc_table_upload"`。Liveview 運行時，表會載入記憶體並回覆 `apply:"loaded"`，對應元件開啟時才納入補償。Liveview 已停止時回覆 `apply:"next_liveview"`。

Liveview 啟動後，`GET tdc diagnostic` 回傳 `diagnostic:"tdc_math"`、`synthetic:true`、`gfx:true`、溫度、輸入 RAW、`passed`、`total` 和 `points`。
每點包含兩個溫度係數、CPU 漂移、整數補償、`predicted_raw_dn`（依補償量推算）與 `gfx_raw_dn`（實際 GFX buffer 讀回）。
`pass` 同時檢查 CPU 漂移及補償量與預期相符，且 GFX 讀回值和推算 RAW 一致。
Liveview 停止時回覆 `TDC_DIAGNOSTIC_LIVEVIEW_REQUIRED`。

Snapshot stage 為 all／original／corrected／dns／agc；錄影 stage 為 original／corrected／dns／agc。NUC／BPR 的取樣、PC 計算、FILE 上傳及裝置提交確認流程維持不變。NUC 校正與檔案交易期間，依既有互斥規則拒絕不允許的操作；狀態、設定讀取與列舉可使用。溫度讀取不列入校正期間允許的查詢。

## 列舉

```text
LIST system modules
LIST system commands
LIST system settings
LIST <module> commands
LIST <module> settings
```

`LIST system commands` 列出全部新指令及特殊協定。指定 module 時僅列出該模組；sensor／lens 沒有可寫設定，settings 回傳空陣列。

## 保留的特殊協定

```text
@ID HELLO
@0 ACK <transfer_id> OK
@0 ACK <transfer_id> ERROR
@0 ACK <transfer_id> RETRY

FILE BEGIN <type> <size> <crc32>
FILE DATA <upload_id> <sequence> <hex>
FILE END <upload_id>
FILE GET <type>
FILE READ <download_id> <sequence>
FILE DONE <download_id>
FILE ABORT <transfer_id>
```

FILE 指令仍需一般的非零 request ID。type 為 app_cfg／isp_cfg／dpc／nuc_kb／ffc_shading／tdc_sensor／tdc_lens。ACK 維持 RX handler 快速處理，不排入控制指令佇列；RETRY 依 HELLO 能力與目前 RAW 傳輸類型決定是否允許。

## 實作與驗證

Application 指令只有 GET／SET／EXEC／LIST 格式。舊版 GET key／SET key value、單獨的 LIST／HELP／STATUS，以及 GAMMA／SHUTTER／NUC／FFC／SNAPSHOT／RECORD／LIVEVIEW／FIRMWARE 入口均已移除，會回覆 `ok:false`。HELLO、FILE 及 ACK 為上節列出的特殊協定。

- `Pipeline/command/application_command.c/.h` 提供 46 項設定對照、模組與 EXEC 註冊表，以及 Action／Module 解析。
- `Pipeline/command/virtual_com.c` 依解析結果直接呼叫 CFG、runtime、狀態、溫度、RAW、校正與 DFU 功能，不重建或重新解析舊指令字串。
- PC 使用 API 2 指令，並讀取 HELLO 回覆的裝置能力。Framing v1 定義封包格式。

主機驗證：`python -B tests/test_application_commands.py`、`python -B tests/test_virtual_com.py`、`python -B tests/test_raw_denoise_config.py`。SDK build、燒錄與實機 USB／溫度驗證需另外執行。
