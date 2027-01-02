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

下表 36 項均支援 GET／SET。GET 回傳保存值。SET 驗證、保存並依各欄位的套用方式更新。`LIST system settings` 回傳這 36 項及 Gamma、快門、CPLD Reset 三項即時控制，共 39 項。Gamma 項目另以 `curve` 回報 ISP 曲線。

CFG 已完整保存時，重複 SET 相同值會略過檔案重寫，仍會按原規則套用設定。例如 MIPI 啟動失敗而暫時使用 UVC 時，再送一次 `SET liveview output_route 2` 可重試雙輸出。若開機時 CFG 缺欄位或有無效值，下一次成功寫入會補存完整設定。上傳新 CFG 後仍須重啟 Liveview 才能個別寫入。

| Module | Parameter | CFG key | apply |
|---|---|---|---|
| `liveview` | `fps` | `fps` | `restart` |
| `liveview` | `output_route` | `output_route` | `frame` |
| `liveview` | `mipi_source` | `mipi_source` | `frame` |
| `liveview` | `mirror` | `liveview_mirror` | `restart` |
| `liveview` | `pseudo_color_mode` | `pseudo_color_mode` | `frame` |
| `liveview` | `temporal_nr_strength` | `temporal_nr_strength` | `frame` |
| `liveview` | `spatial_nr_strength` | `spatial_nr_strength` | `frame` |
| `liveview` | `startup_skip_frames` | `startup_skip_frames` | `restart` |
| `weighted_mapping` | `enable` | `agc_weighted_enable` | `frame` |
| `weighted_mapping` | `clip_limit` | `agc_weighted_clip_limit` | `frame` |
| `weighted_mapping` | `gain_limit` | `agc_weighted_gain_limit` | `frame` |
| `weighted_mapping` | `gain_limit_low` | `agc_weighted_gain_limit_low` | `frame` |
| `weighted_mapping` | `gain_limit_high_span_dn` | `agc_weighted_gain_limit_high_span_dn` | `frame` |
| `weighted_mapping` | `hot_memory_enable` | `agc_weighted_hot_memory_enable` | `frame` |
| `weighted_mapping` | `adaptive_gain_enable` | `agc_weighted_adaptive_gain_enable` | `frame` |
| `weighted_mapping` | `adaptive_gain_min` | `agc_weighted_adaptive_gain_min` | `frame` |
| `weighted_mapping` | `adaptive_gain_max` | `agc_weighted_adaptive_gain_max` | `frame` |
| `weighted_mapping` | `adaptive_gain_target_span` | `agc_weighted_adaptive_gain_target_span` | `frame` |
| `percentile_linear` | `enable` | `agc_histogram_p1_p99_enable` | `frame` |
| `percentile_linear` | `percentile_low` | `agc_histogram_p1_p99_percentile_low` | `frame` |
| `percentile_linear` | `percentile_high` | `agc_histogram_p1_p99_percentile_high` | `frame` |
| `percentile_linear` | `temporal_previous_percent` | `agc_histogram_p1_p99_temporal_previous_percent` | `frame` |
| `percentile_linear` | `minimum_span_dn` | `agc_histogram_p1_p99_minimum_span_dn` | `frame` |
| `bpr` | `enable` | `bpr_correction` | `immediate` |
| `bpr` | `runtime_enable` | `runtime_bpr_enable` | `immediate` |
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

`LIST bpr settings` 中的 `bpr_correction` 描述含 `"scope":"static"` 時，`bpr enable` 控制 Static BPR，`bpr runtime_enable` 控制 Runtime BPR 偵測與補點。兩者獨立。只補動態點時使用 `SET bpr enable 0` 與 `SET bpr runtime_enable 1`。若尚無動態表，需等一次成功的 FFC 或 Shading。單獨切換 `ffc enable` 不清除動態表。

Liveview 執行時，`SET nuc enable` 和 `SET bpr enable` 會先套用再存檔。`NUC_APPLY_FAILED` 請檢查 NUC 表，`BPR_APPLY_FAILED` 請檢查 RAW 擷取狀態。兩種拒絕都保留原 CFG。存檔失敗回覆 `CORRECTION_CFG_SAVE_FAILED`，若連原狀態也無法恢復則回覆 `CORRECTION_RESTORE_FAILED`。Liveview 停止時先存檔，下一次啟動才套用。剛上傳 CFG 時，請先重啟 Liveview 以解除 `CFG_RESTART_REQUIRED`。

上傳 `app_cfg` 時，韌體檢查格式、已知欄位、Histogram 百分位及 Adaptive Gain 上下限。檔案須包含至少一個可識別的設定，可保留舊版額外欄位。驗證失敗保留原檔，回覆 `CFG_INVALID_SETTING`、`CFG_INVALID_FPS` 或 `CFG_INVALID_SENSOR`。

`SET liveview output_route 2` 啟用雙輸出，`1` 僅送 MIPI DSI，`0` 僅送 UVC。三種模式保留 CDC。`GET liveview output_route` 讀取 CFG 保存值。`GET liveview status` 的 `output_route_active` 回報目前路徑，請搭配 `liveview` 判斷是否運行。切換影像來源時維持 LCD0 開啟。USB 逾時只暫停 UVC 送幀。

`dsi_submitted` 是 HDAL 接受的影格數，`dsi_dropped` 計入影像展開、RAW 準備及送幀失敗。`dsi_overruns` 是送幀時佇列已滿（`-55`）的次數，已計入 `dsi_dropped`。`dsi_error` 是最近一次 DSI 操作結果，成功送幀後會清為 0。佇列連續滿 2 秒會觸發背景復原，`dsi_restarts` 記錄成功重啟 LCD0 的次數。啟動或復原失敗，或其他準備、提交錯誤連續發生 30 次時，系統退回 UVC，運行路徑可能與保存值不同。

`GET liveview temporal_nr_strength` 讀取 Temporal_NR（時間降噪）的設定。`SET liveview temporal_nr_strength 2` 設為 Medium，寫入 CFG 後於下一個處理幀套用。只接受整數 0 Off、1 Low、2 Medium、3 High。切換檔位時重新建立歷史。預設 High，關閉此項不會修改 ISP 3DNR。

`GET liveview spatial_nr_strength` 讀取 Spatial NR（空間降噪）的設定。`SET liveview spatial_nr_strength 2` 設為 Medium，保存後於下一個處理幀生效。只接受整數 0 Off、1 Low、2 Medium、3 High。新建 CFG 預設 Low，舊 CFG 缺少此欄位時使用 Off。此項與 Temporal_NR 獨立，僅作用於 UVC／DSI 預覽，保留原始 AGC 統計及 RAW 匯出。

Weighted Mapping 與 Percentile Linear 維持互斥。Percentile Linear 預設 P1／P99，可調整百分位，`temporal_previous_percent` 平滑的是映射上下限。

```text
GET weighted_mapping clip_limit
SET weighted_mapping clip_limit 2.3
SET percentile_linear percentile_low 1
SET percentile_linear percentile_high 99
```

設定回覆保留 `key` 與字串 `value`，並提供 `module`、`parameter`、`apply`、`persistent`。Schema 另提供 `group`、`min`、`max`、`step`。目前生效方式包含 `frame`、`immediate`、`next_start` 和 `restart`。

## 即時控制

| 指令 | 說明 |
|---|---|
| `GET gamma enable` | 目前 Gamma 開關，value 為字串 0／1 |
| `SET gamma enable <value>` | value 為 0／1，立即套用，重啟重新採用 ISP CFG |
| `GET shutter state` | GPIO 回報的 `open`、`closed` 或 `unknown` |
| `SET shutter state <value>` | value 為 OPEN／CLOSE，立即控制快門 |
| `GET cpld reset` | 查詢 NT533 的 L_GPIO(3) 模式、輸出電位及計時狀態 |
| `SET cpld reset <value>` | 可用 AUTO、LOW、HIGH。即使 DSI 未啟動也可控制 |

以上即時控制回覆 `persistent:false`、`apply:runtime_only`，不保存至 Application CFG。

### CPLD Reset

`LIST cpld settings` 和 `LIST system settings` 使用 `key=cpld_reset`。GET 和 SET 成功時回報同一時間點的模式與電位。例如第一幀成功提交後，100 ms 尚未到期時的回覆如下。

```json
{"ok":true,"key":"cpld_reset","module":"cpld","parameter":"reset","value":"AUTO","mode":"AUTO","level":"LOW","delay_ms":100,"pending":true,"apply":"runtime_only","persistent":false}
```

`level` 表示軟體記錄的輸出電位。未取得 GPIO 或自動切換失敗時為 `UNKNOWN`。實際電壓需另行量測。`GET liveview status` 和 `GET system status` 也會回報 `cpld_mode`、`cpld_level`、`cpld_pending`。

手動設定不受 DSI 啟停影響，直到切回 AUTO 或重啟 APP。NT533 沿用本輪首幀的起算時間，詳見 [CPLD Reset 時序](mipi_raw.md#cpld-reset-時序)。模式名稱錯誤回覆 `INVALID_CPLD_MODE`，GPIO 或計時失敗回覆 `CPLD_GPIO_FAILED` 或 `CPLD_TIMER_FAILED`。SET 失敗時保留原控制模式。

## ISP Gamma 曲線

Liveview 啟動並成功載入 ISP CFG 後，`LIST system settings` 和 `LIST gamma settings` 在 `key=gamma` 內附加 `curve`。既有的 `enable` 指令仍是即時開關。支援曲線的 Toolkit 使用下列指令操作。

| 指令 | 功能 |
|---|---|
| `GET gamma value` | 讀回上次載入或成功保存的數值，同時回報當前預覽 |
| `SET gamma preview <value\|keep> [enable]` | 即時預覽，不寫檔 |
| `SET gamma value <value\|keep> [enable]` | 即時套用並保存至 ISP CFG，上一版保留於 `.bak` |

`value` 範圍為 0.10～3.00，間距 0.05，最多兩位小數。`enable` 為 0 或 1，省略時維持目前開關。`keep` 代表沿用上次保存的完整曲線，可用於單獨控制開關。預覽和保存均不會修改 Application CFG。

```text
SET gamma preview 1.50 1
GET gamma value
SET gamma value 1.50 1
```

若原本保存 0.70，預覽 1.50 後執行 `GET gamma value` 會收到下列欄位。

```json
{"ok":true,"module":"gamma","parameter":"value","value":0.70,"persistent":true,"curve":{"enabled":1,"value":1.50,"saved_enabled":1,"saved_value":0.70,"restart_required":false}}
```

`curve.value` 是目前套用的數值，`curve.saved_value` 是已保存的數值。`null` 代表無法以單一支援的 Gamma 數值精確表達。保存時先驗證原檔與上次載入的曲線一致，寫入並同步暫存檔，再設定 ISP 並替換原檔。若替換失敗會嘗試恢復寫入前的預覽。

| 錯誤 | 處理 |
|---|---|
| `GAMMA_INVALID_VALUE` | 核對範圍、步進與開關 |
| `GAMMA_FAILED_OR_UNAVAILABLE`、`GAMMA_APPLY_FAILED` | 確認 Liveview 已啟動且 ISP CFG 載入成功 |
| `GAMMA_CFG_READ_FAILED`、`GAMMA_CFG_INVALID` | 檢查原檔與唯一的 `[GAMMA]` 區段。須有 enable、mode 和完整的 129 點 manual_lut |
| `GAMMA_CFG_SAVE_FAILED` | 檢查儲存空間及權限，再讀取使用中與已保存的設定 |
| `GAMMA_RESTART_REQUIRED`、`GAMMA_RESTORE_FAILED` | 重新啟動 Liveview，重新讀取 ISP CFG |

## 個別溫度

```text
GET sensor temperature
GET sensor vtemp
GET lens temperature
```

三條指令分別讀取 Sensor ADC、VTEMP_D 與 Lens，均不依賴 TDC 開關。HELLO 分別回報 `sensor_temperature`、`sensor_vtemp`、`lens_temperature`。這些旗標代表韌體支援指令，讀值是否有效以各次回覆為準。以下為 ADC 回覆範例。

```json
{"ok":true,"module":"sensor","parameter":"temperature","value":31.1250,"unit":"C"}
```

ADC 和 Lens 讀取失敗或得到非有限值時，回覆 `ok:false`，錯誤分別是 `SENSOR_TEMPERATURE_READ_FAILED` 和 `LENS_TEMPERATURE_READ_FAILED`。

`GET sensor vtemp` 只讀取 Liveview 最近一秒內最多 30 個有效幀的 VTEMP_D 平均溫度。`frames` 是參與平均的幀數，`age_ms` 是最近有效幀距今的毫秒數。下例為模擬值。

```json
{"ok":true,"module":"sensor","parameter":"vtemp","value":49.2180,"unit":"C","frames":30,"age_ms":12}
```

ATTO640 驅動固定接收 648 欄，每行最後 8 欄包含 VTEMP_D 資料。Liveview 停止、使用舊版 640 欄驅動或有效幀少於 4 幀時回覆 `VTEMP_UNAVAILABLE`。不以 ADC 代替 VTEMP_D，也不改變 TDC 的溫度來源。Toolkit 只更新本次讀取的通道，以 °C 顯示到小數四位。

## 校正後 RAW 的 Min、Max、Center

`HELLO` 回報 `"raw_points":true` 時，可用 `GET raw points` 讀取一次，或用 `LIST raw commands` 確認指令。板端 Liveview 必須啟動，電腦端可以不開 UVC 預覽。

收到查詢後，韌體從下一張有效 RAW 取得三點。取樣位置在 FFC、BPR 處理之後，降噪與 AGC 之前。各項校正沿用現有開關，不會觸發 FFC。每次查詢只掃描一次 640×480 有效區，不傳整張影像。沒有查詢時不做三點統計。

下例為 `@42 GET raw points` 的回覆內容。

```json
{
  "ok": true,
  "counts_per_dn": 8,
  "min":    {"x": 75,  "y": 311, "value": 17202},
  "max":    {"x": 448, "y": 120, "value": 22884},
  "center": {"x": 320, "y": 240, "value": 19283}
}
```

- 座標以未鏡像的 RAW 左上角 `(0, 0)` 為原點。每列從左至右，由上至下掃描，極值重複時保留第一點。全圖同值時 Min、Max 均為 `(0, 0)`，Center 固定在 `(320, 240)`。
- `DN = value / counts_per_dn`。實際套用 NUC 並輸出 Q3 時倍率為 8，未套用時為 1。上例中心點為 `19283 / 8 = 2410.375 DN`。
- Liveview 停止、校正中或快門未開啟時，會回覆 `LIVEVIEW_REQUIRED`、`CALIBRATION_BUSY` 或 `SHUTTER_NOT_OPEN`。三點查詢忙碌、讀取失敗或等候超過 250 ms 時，會回覆 `RAW_POINTS_BUSY`、`RAW_POINTS_READ_FAILED` 或 `RAW_POINTS_TIMEOUT`。失敗時不沿用前次讀值。

## ATTO640 感測器暫存器

`LIST sensor commands` 列出各欄位的 GET、SET 與目前模式的寫入範圍。以下指令分別示範讀取與寫入。每次 SET 都會改變硬體並儲存 CFG。

```text
GET sensor gsk
SET sensor gsk 0x016D
GET sensor gfid
SET sensor gfid 0x00AE
GET sensor tint
SET sensor tint 0x0273
GET sensor cint
SET sensor cint 0x0005
```

| 參數 | CFG key | ATTO640D-04 暫存器 | 可寫入值 |
|---|---|---|---|
| `gsk` | `sensor_gsk` | `0x004C[1:0]`、`0x004D[7:0]` | 沿用 `0x0000–0x03FF` |
| `gfid` | `sensor_gfid` | `0x004B[7:0]` | `0x0018–0x00DD`，原廠建議用預設 `0x00AE` |
| `tint` | `sensor_tint` | `0x004F[5:0]`、`0x0050[7:0]` | `0x000A–0x05D6`（兩種輸出幀率相同），單位為 PSYNC 週期 |
| `cint` | `sensor_cint` | `0x0040[6:4]` | `0x0000–0x0005` 依序對應 1–6 pF |

依據 Lynred UG038 Issue 06 第 23、31、37–39、41、43–44 頁。TINT 依表 15 的位元配置與表 22 的 `TINT[13:8]` 使用高位元組的低 6 bits。寫入時暫停 `0x005C` 的 `I2C_DIFF_EN`，驗證兩個位元組後恢復，保留 START_SEQ 和 WINDOW。CINT 輸入未移位的 GAIN 欄位碼。例如 `0x0040` 原值 `0x57`，設定 `cint=0x0002` 後得到 `0x27`，即 3 pF。

**TINT 與幀率**　依表 4，640 欄且 `USER_INTERLINE=0` 時，TINT 小於 628 時每列使用 665 個時脈，從 628 起則為 `TINT + 41`。超過預設 `0x0273` 可能降低實際幀率。兩種輸出設定的感測器都固定在 `CTL_SEN_MODE_2`，PCLK 為 19,191,919 Hz。TINT 上限為 `floor(PCLK × 80 µs) − 41 = 1494`（`0x05D6`）。寫入前會再讀取 `0x0062` 加入額外行間隔。切換輸出幀率時可保留原 TINT。

**讀寫與儲存**　GET 讀取感測器目前值，回覆 `apply:"runtime_only"`、`persistent:false`。SET 接受帶 `0x` 的十六進位值，寫入後回讀驗證，並儲存至 `/mnt/userdata/tiffany_thermal.cfg`。兩者成功後才回覆以下結果。

```json
{"ok":true,"module":"sensor","parameter":"gfid","value":"0x00AE","apply":"immediate","persistent":true}
```

錯誤名稱中的 `GFID` 會依欄位替換為 `GSK`、`TINT` 或 `CINT`。輸入錯誤回覆 `INVALID_GFID_VALUE`。讀取失敗回覆 `SENSOR_GFID_READ_FAILED`，寫入或回讀失敗回覆 `SENSOR_GFID_WRITE_FAILED`。存檔失敗時還原先前的硬體值並回覆 `SENSOR_GFID_CFG_SAVE_FAILED`。若無法確認已還原，回覆 `SENSOR_GFID_RESTORE_FAILED`，請重啟 Liveview 後重新讀取。

**開機與重啟**　VCAP 啟動後、RAW 處理與啟動 FFC 前，韌體依序套用四個欄位。各欄位預設 `off`，缺少或無效的欄位會略過。上傳 Application CFG 時若指定了無效值，回覆 `CFG_INVALID_SENSOR` 並保留原檔。成功上傳後先執行 **Restart Liveview**，否則 SET 會回覆 `SENSOR_GFID_CFG_RESTART_REQUIRED`。

**UART**　選擇 **9. Lynred Sensor**，預選 GSK。按 `1`、`2`、`3`、`4` 分別切換 GSK、GFID、TINT、CINT。按 `r` 讀取、`w` 暫時寫入、`s` 寫入並儲存 CFG、`q` 返回。在 `0x` 提示後輸入十六進位數字。

## 狀態

| 指令 | 內容 |
|---|---|
| `GET system status` | 整體狀態與 firmware，包含目前 AGC 模式 |
| `GET liveview status` | liveview、fps、liveview_mirror、pseudo_color_mode、output_route_active、dsi_submitted、dsi_dropped、dsi_overruns、dsi_restarts、dsi_error、test_pattern、mipi_source_active、mipi_raw_skipped |
| `GET liveview tone_curve` | ISP API 讀回 Tone Curve 開關、模式、Y/V 混合及手動節點 |
| `GET nuc status` | nuc_active、nuc_table_loaded、nuc_phase |
| `GET tdc status` | tdc_active、sensor_active、lens_active、sensor_table_loaded、lens_table_loaded、interval_sec、sensor_reference_temperature_c、lens_reference_temperature_c、reference_update_pending |
| `GET tdc diagnostic` | 10 點虛擬 TDC CPU 與 GFX 比對診斷 |
| `GET ffc status` | ffc、ffc_ready、shutter_calibrating |
| `GET raw status` | capture_busy、recording、saved、skipped、target、reason |
| `GET raw points` | 同一張校正後 RAW 的 min、max、center 座標與數值，以及 counts_per_dn |

### MIPI RAW

`SET liveview output_route 2` 啟用雙輸出。用 `SET liveview mipi_source 3` 讓 MIPI 傳送 NUC RAW，同時保留 UVC 正常預覽。來源依序為 0 Normal Video、1 Sensor、2 TDC、3 NUC、4 FFC、5 BPR。`fps` 統一設定 UVC 與 MIPI 的目標幀率，重啟 Liveview 後套用。

`GET liveview mipi_source` 讀取保存值。用 `GET liveview status` 確認實際輸出。當 `output_route_active` 為 1 或 2，`mipi_source_active=1～5` 代表使用對應的 RAW 階段，`mipi_raw_skipped` 記錄略過張數。當來源為 0，`test_pattern=0` 代表一般影像，1～10 代表測試圖。僅啟用 UVC 時可預先保存來源。切換失敗時，請以當次 SET 回覆的 `error` 為準。所有 MIPI 來源共用 1280×480，均啟用 YCbCr → RGB。RAW 以相鄰兩個灰階 RGB888 像素依序傳送低、高位元組（little-endian），影格內不含位元組順序標記、來源或時間戳。詳見 [MIPI RAW](mipi_raw.md)。

### Test Pattern

`EXEC liveview TEST PATTERN <0-10>` 在 UVC 和 MIPI DSI 分流前切換影像來源。`1`～`10` 選擇 12/26 範例的 640×480 NV12 灰階圖樣，`0` 關閉測試圖，若目前在傳 RAW 則保持 RAW。三種輸出模式均支援此功能。雙輸出時 UVC 將 640×480 圖樣編成 MJPEG。MIPI 的測試圖與一般影像都以 1280×480 RGB888 傳送，沒有資訊列。每列從 1 開始編號，奇數位置送 `00 00 00`，偶數位置依序送 P1～P640。切換來源時 LCD0 持續運作。一般灰階和測試圖直接交錯寫入黑色，僅偽彩使用 FB0 遮罩。RAW 模式關閉遮罩。

Toolkit 將兩種指令整合在 **Image Source**。從 RAW 選擇 `1`～`10` 的測試圖時，韌體先準備圖樣，再切回一般影像並保存 `mipi_source=0`，最後才顯示圖樣。若無法建立圖樣、切回一般影像或儲存 CFG，會回覆錯誤。`SET liveview mipi_source <0-5>` 成功時會清除圖樣，之後切回一般影像不會恢復舊圖樣。失敗後可用 `GET liveview status` 核對 `test_pattern` 與 `mipi_source_active`。

成功回覆含 `test_pattern` 和 `persistent:false`，`GET liveview status` 也會顯示目前選擇。切換輸出路徑會沿用目前的圖樣。停止 Liveview 會將選擇歸零，停止時送指令會回覆 `LIVEVIEW_REQUIRED`。

### Tone Curve 讀回

在 Toolkit Serial Terminal 輸入 `GET liveview tone_curve`。Toolkit 自動加入 request ID，線上指令例如 `@25 GET liveview tone_curve\r\n`。UART 可使用 **Liveview → 7. Read current Tone Curve**，兩者都透過 `vendor_isp_get_iq(IQT_ITEM_TONE_PARAM)` 讀回目前 SDK 設定。讀取期間與曲線更新、停止串流互斥，複製完成後即釋放鎖，再組合與傳送表格。

回覆包含 `readback:"isp_api"`、`pipeline_id`、`agc`、`revision`、`enabled`、`mode`、`manual_lut_active`、`auto_select`、`input_scale`、`normalization_offset_dn`、`normalization_gain`、`input_yv_blend`、`manual_left` 及 `manual_right`。`revision` 是 APP 最近成功提交的 LUT 版本，為 64-bit 整數。`mode` 的 0 代表 Auto，1 代表 Manual。`manual_lut_active` 只在 Tone Curve 開啟且為 Manual 時為 true。APP 正在套用 AGC 手動曲線時 `input_scale` 為固定的 RAWALL 格式倍率 16，其餘狀態為 null。`normalization_offset_dn` 與 `normalization_gain` 是該 APP 結果配對的動態前級展開參數，計算 `u=clamp((RAW12-offset)*gain,0,4095)`，再以 `u*16` 寫入 RAWALL。沒有可用的 APP LUT 版本時，這兩欄分別為 0、1。

`manual_left` 是 65 組 `[X,Y]`，X 為 0、32、…、2048。`manual_right` 是 17 組 `[X,Y]`，X 為 2048、2176、…、4096。`x_domain` 為 `normalized_raw12_before_x16`，X 使用展開後、乘以 16 前的 RAW12 座標，對應原始 RAW 約為 `offset+X/gain`。4096 是曲線端點，最後一個有效輸入座標是 4095。Y 為 0～4095。兩表共用 X=2048，合計 81 個不重複節點。`input_yv_blend` 是 9 個混合設定值，0 代表 Y，63 代表 V。

這是 SDK 參數讀回，並非硬體暫存器或像素輸出量測。Tone Curve 關閉或處於 Auto 時，回覆中的手動表可能未被使用，不能視為當時的有效映射。讀取不修改 CFG、Gamma 或 ISP 設定。串流未啟動時回覆 `TONE_CURVE_LIVEVIEW_REQUIRED`，SDK 讀取失敗時回覆 `TONE_CURVE_READ_FAILED`。

`tdc_active` 表示至少一個元件正在套用補償，`sensor_active` 與 `lens_active` 顯示各自的套用狀態。`SET tdc sensor_enable 0` 或 `SET tdc lens_enable 0` 各自關閉該元件，存檔後排程背景更新。後續溫度讀取失敗時沿用最近一次有效補償表。
`SET tdc sensor_reference_temperature_c 26.5` 和 `SET tdc lens_reference_temperature_c 30.0` 分別保存兩個元件的參考溫度。在 TDC 啟用時，存檔成功後就要求背景重算，完成後於影格間切換。兩者的範圍皆為 −40.0 至 125.0°C，步進 0.1°C，預設 25.0°C。`GET tdc status` 回傳目前補償表使用的值，有有效表且已保存的值仍待套用時，`reference_update_pending` 為 `true`。

`SET liveview fps 30` 或 `SET liveview fps 60` 儲存 APP 抽幀目標與 UVC 宣告幀率。`GET liveview fps` 讀取保存值，`GET liveview status` 回報目前套用的設定。舊 CFG 的 `runtime_skip_frames` 會被忽略，GET 和 SET 均不再支援此參數。

執行 `EXEC liveview RESTART` 或重新開機後，VCAP 固定以 ATTO640 的 60 FPS 模式取像。選擇 30 FPS 時由 APP 依時間戳抽幀，60 FPS 時逐張處理。USB 重新列舉後，使用對應幀率開啟 640×480 MJPEG 預覽。

`SET ffc startup_enable 0` 或 `SET ffc startup_enable 1` 只儲存下次 Liveview 啟動時的校正設定。即使在啟動略幀期間修改，本次啟動仍使用先前載入的值。

## 功能操作

| 指令 | 說明 |
|---|---|
| `EXEC raw SNAPSHOT [stage]` | 省略 stage 時採 all |
| `EXEC raw RECORD <stage> <count>` | 一般錄影，count 為 1～1,000,000 |
| `EXEC raw RECORD original <count> BPR` | BPR 取樣，期間略過 CPU 補點 |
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

NUC 的 START／CANCEL 無參數，CAPTURE／FINISH 的唯一參數為大寫 LOW 或 HIGH。指令不帶溫度值或平均張數；PC 對同一溫點逐次送出 CAPTURE，每次收到完整 RAW、驗證 CRC、回 `@0 ACK <transfer_id> OK` 並確認裝置成功回覆，才送下一條。Toolkit 每點預設 32 張，單獨 NUC 可設 1～64 張，NUC + BPR 可設 2～64 張。

執行順序為 START → CAPTURE LOW（重複所需張數）→ FINISH LOW → CAPTURE HIGH（重複所需張數）→ FINISH HIGH。完成高溫取樣後，PC 計算分散取整的 Q7 K 與 1/8 DN 有號 B，再使用 FILE 上傳 nuc_kb_x8；收到 `completed:"nuc_kb_upload"`、`apply:"loaded"` 才代表整次校正完成。開始前須有運行中的 Liveview，否則回覆 `NUC_LIVEVIEW_REQUIRED`。`HELLO` 的 `nuc_unpatched_raw:true` 表示 LOW／HIGH 都取未補點的 RAW。Toolkit 以本次取樣重建暫時遮罩，遮罩位置使用 `K_q7=128`、`B_x8=0`。單獨校正 NUC 不需 DPC 表，也不更新 DPC 表或 BPR 開關。狀態可由 `GET nuc status` 查詢，nuc_phase 為 0（閒置）、1（低溫）、2（高溫）、3（等候 K/B）。

`HELLO` 宣告 `nuc_bpr_calibration:true` 時，**Calibrate NUC + BPR** 沿用上述指令至 FINISH HIGH，改以 `FILE BEGIN nuc_kb_bpr 1245184 <crc32>` 一次傳送 K、B 與相同遮罩產生的 DPC。僅在 `nuc_phase=3` 接受。裝置整組驗證並載入後回覆 `completed:"nuc_kb_bpr_upload"`、`apply:"loaded"`，開啟 NUC 並保留 BPR 開關。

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

停止錄影後，若背景執行緒還沒取出上一段的停止通知，新的 `EXEC raw RECORD`（含 BPR）會回覆 `RAW_CAPTURE_BUSY`。收到原錄影請求的 `recording` 事件且 `active` 為 `false` 後即可重試。

Snapshot 和 Recording 支援 `original`、`corrected`、`agc`。Snapshot 另支援 `all`，會傳回所有可用階段。NUC／BPR 的取樣、PC 計算、FILE 上傳及裝置提交確認流程維持不變。NUC 校正與檔案交易期間，依既有互斥規則拒絕不允許的操作；狀態、設定讀取與列舉可使用。溫度讀取不列入校正期間允許的查詢。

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

FILE 指令仍需一般的非零 request ID。type 為 app_cfg／isp_cfg／dpc／nuc_kb_x8／ffc_shading／tdc_sensor／tdc_lens，另有聯合校正專用的 nuc_kb_bpr 上傳。ACK 維持 RX handler 快速處理，不排入控制指令佇列；RETRY 依 HELLO 能力與目前 RAW 傳輸類型決定是否允許。

## 實作與驗證

Application 指令只有 GET／SET／EXEC／LIST 格式。舊版 GET key／SET key value、單獨的 LIST／HELP／STATUS，以及 GAMMA／SHUTTER／NUC／FFC／SNAPSHOT／RECORD／LIVEVIEW／FIRMWARE 入口均已移除，會回覆 `ok:false`。HELLO、FILE 及 ACK 為上節列出的特殊協定。

- `Control/API/application_command.c/.h` 從 `Config/config_settings.def` 取得 36 項設定對照，並提供模組與 EXEC 註冊表，以及 Action／Module 解析。
- `Control/VirtualCOM/virtual_com.c` 依解析結果直接呼叫 CFG、runtime、狀態、溫度、RAW、校正與 DFU 功能，不重建或重新解析舊指令字串。
- PC 使用 API 2 指令，並讀取 HELLO 回覆的裝置能力。Framing v1 定義封包格式。

主機驗證：`python -B tests/integration/test_application_commands.py`、`python -B tests/integration/test_virtual_com.py`、`python -B tests/integration/test_app_config.py`。SDK build、燒錄與實機 USB／溫度驗證需另外執行。
