# Virtual COM Application Command API 2

HELLO 回覆 `command_api:2` 表示支援本文件的指令。Binary Header／CRC32／RAW 傳輸仍使用 Framing v1；應用指令的版本與封包版本分開。

```text
@ID GET  <module> <parameter>
@ID SET  <module> <parameter> <value>
@ID EXEC <module> <operation> [arguments...]
@ID LIST <module> <item>
```

Action 與 operation 大寫；module、parameter 小寫，完整名稱保留底線。ID 為非零 UINT32；每條指令以 CRLF 結束。下列清單省略 `@ID`。

## 設定參數

下表 44 項均支援 GET／SET。GET 回傳保存值。SET 驗證、保存並依各欄位的套用方式更新。`LIST system settings` 回傳這 44 項及 Gamma、快門兩項 runtime-only 設定，共 46 項。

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
| `tdc` | `enable` | `tdc_correction` | `restart` |
| `tdc` | `interval_sec` | `tdc_interval_sec` | `restart` |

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

SET 接受 `0x0000` 到 `0x03FF`。GET 讀取感測器，SET 寫入後回讀驗證。成功時回傳四位十六進位值，僅即時生效。

```json
{"ok":true,"module":"sensor","parameter":"gsk","value":"0x016D","apply":"runtime_only","persistent":false}
```

輸入錯誤回覆 `INVALID_GSK_VALUE`。讀取失敗回覆 `SENSOR_GSK_READ_FAILED`，寫入或回讀驗證失敗回覆 `SENSOR_GSK_WRITE_FAILED`。UART 從主選單進入 **10. Lynred GSK**，按 `w` 後在 `0x` 提示後輸入 `016D`，按 `r` 讀取目前值。

## 狀態

| 指令 | 內容 |
|---|---|
| `GET system status` | 整體狀態與 firmware，包含目前 AGC 模式 |
| `GET liveview status` | liveview、fps、output_mode、liveview_mirror、pseudo_color_mode |
| `GET nuc status` | nuc_active、nuc_table_loaded、nuc_phase |
| `GET ffc status` | ffc、ffc_ready、shutter_calibrating |
| `GET raw status` | capture_busy、recording、saved、skipped、target、reason |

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
| `EXEC nuc CAPTURE <point>` | 取得一張 LOW／HIGH RAW |
| `EXEC nuc FINISH <point>` | 確認 LOW／HIGH 取樣完成 |
| `EXEC nuc CANCEL` | 取消未完成的校正，保留既有 K/B |
| `EXEC ffc RUN` | 執行 FFC |
| `EXEC ffc RUN RAW` | 執行 FFC，傳回四組 Original／FFC 輸入 RAW |
| `EXEC ffc SHADING` | 執行 Shading 校正 |
| `EXEC liveview RESTART` | 重啟影像，USB 會重新列舉 |
| `EXEC firmware ENTER DFU` | 重啟進入 USB DFU，後續燒錄沿用 DFU 工具 |

Snapshot stage 為 all／original／corrected／dns／agc；錄影 stage 為 original／corrected／dns／agc。NUC／BPR 的取樣、PC 計算、FILE 上傳及裝置提交確認流程維持不變。NUC 校正與檔案交易期間，依既有互斥規則拒絕不允許的操作；狀態、設定讀取與列舉可使用。溫度讀取不列入校正期間允許的查詢。

## 列舉

```text
LIST system modules
LIST system commands
LIST system settings
LIST <module> commands
LIST <module> settings
```

`LIST system commands` 列出全部新指令及特殊協定。指定 module 時僅列出該模組；sensor／lens 沒有可寫設定，settings 回傳空陣列。舊 `HELP` 對應 `LIST system commands`。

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

FILE 指令仍需一般的非零 request ID。type 為 app_cfg／isp_cfg／dpc／nuc_kb／ffc_shading。ACK 維持 RX handler 快速處理，不排入控制指令佇列；RETRY 依 HELLO 能力與目前 RAW 傳輸類型決定是否允許。

## 相容與實作

韌體保留原本 GET key／SET key value、LIST、STATUS、GAMMA、SHUTTER、NUC、FFC、SNAPSHOT、RECORD、LIVEVIEW、FIRMWARE 的相容入口。新版 EXEC 經註冊表解析後，呼叫同一套既有控制流程及互斥檢查。

Toolkit 依 HELLO 的 `command_api` 選擇新格式；未回報 API 2 的舊韌體沿用舊格式，個別溫度與無相容形式的列舉指令停用或回報不支援。Pending request 保存正規化指令，工作流程以操作種類判斷，避免依實際 wire prefix 判斷校正與逾時。

- `Pipeline/command/application_command.c/.h` 提供 44 項設定對照、模組與 EXEC 註冊表，以及 Action／Module 解析。
- `Pipeline/command/virtual_com.c`：CFG、runtime、狀態、溫度、列舉分派與既有控制入口。
- Toolkit `features/serial_terminal/commands.py`：相同參數對照、指令識別、逾時、控制互斥與新舊 wire 格式。

主機驗證：`python -B tests/test_application_commands.py`、`python -B tests/test_virtual_com.py`。SDK build、燒錄與實機 USB／溫度驗證需另外執行。
