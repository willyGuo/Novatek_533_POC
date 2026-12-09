# Tiffany Thermal

`Tiffany_thermal` 是 Novatek NS02302 Linux 平台上的 thermal sensor 整合程式，包含：

- Thermal liveview
- BPR／ISP DPC 壞點校正
- NUC 兩點式非均勻性校正
- FFC shutter offset 校正
- 設定檔保存與開機載入
- GPIO shutter 控制

程式啟動時會同步完成 liveview 初始化，再進入互動式主選單。持續拉取與處理 RAW 的工作由 `raw_pipeline_thread` 執行；離開程式時會先停止並 join RAW thread，再依序釋放 HDAL、ISP 與影像 buffer 資源。

## 目錄與模組

目前 `Makefile` 實際編譯以下來源：

```text
Tiffany_thermal/
├─ main.c                         程式入口
├─ app.c                          app 初始化、主選單與結束流程
├─ Makefile
├─ Pipeline/
│  ├─ menu.c                     主選單
│  └─ liveview.c                 HDAL、ISP、VCAP、NUC、FFC 與輸出 pipeline
├─ Config/
│  └─ app_config.c               tiffany_thermal.cfg 讀寫
├─ Correction/
│  ├─ BPR/bpr.c                  DPC table 產生、載入與 runtime enable
│  ├─ NUC/nuc.c                  NUC K/B table 校正、載入與套用
│  └─ FFC/ffc.c                  shutter offset table 產生與套用
├─ Enhancement/
│  └─ Gamma/gamma.c              ISP Gamma 設定與 LUT 載入
└─ Driver/GPIO/
   └─ gpio_control.c             shutter GPIO 控制
```

根目錄的舊版 `video_liveview_with_vcap_thermal.c` 不在目前 `Makefile` 的 `SRC` 中，不是整合版程式的 runtime owner；目前請以 `Pipeline/liveview.c` 為準。

## Build

將目錄放在 Novatek SDK 的 HDAL samples 下，例如：

```sh
cd ~/ns02302_linux_sdk/code/hdal/samples/Tiffany_thermal
make clean
make
```

`Correction/BPR/bpr.c` 只提供 BPR 功能，ISP lifecycle 由 `Pipeline/liveview.c` 統一管理。

目前 Windows checkout 沒有 SDK `make` 環境，最終編譯與上板測試需在 Novatek SDK Linux 環境執行。

## 執行

手動執行並使用文字選單：

```sh
/usr/bin/Tiffany_thermal_533
```

目前固定 ATTO640、640x480、pipeline ID 0，不接受 sensor 數字參數。FPS 與略過張數由 `/mnt/userdata/tiffany_thermal.cfg` 載入。

### SDK 開機啟動與 UART 選單

對應 SDK：`ns2501_linux_sdk-atto640_parallel_pega`。開機腳本：

```text
BSP/root-fs/rootfs/etc_Model/etc_COMMON/init.d/S99_Z_UvcCam
```

保留既有腳本名稱與順序，改為在 UART console 前景執行：

```sh
exec /usr/bin/Tiffany_thermal_533 </dev/console >/dev/console 2>&1
```

開機即可在 UART 看到初始化訊息和原有 menu，直接輸入選項操作。不要加背景符號 &，也不要把 stdin 接到 /dev/null。rcS 會等待 APP 結束，避免稍後啟動的串口 login shell 與 APP 同時讀取 UART。輸入 q 後 APP 清理影像流程並退出，rcS 繼續執行，之後才進入系統登入/shell；若後方還有其他啟動腳本，也會等到 APP 退出後才執行。

不再自動啟動 hd_uvc_cam，也不使用背景無選單模式。若要從 shell 再次開啟選單，直接手動執行 APP；不能同時啟動第二份占用 HDAL/UVC。

同步 main.c 與 SDK 開機腳本到 VM。載入正確 SDK 環境後，於 SDK 根目錄執行：

```sh
chmod +x BSP/root-fs/rootfs/etc_Model/etc_COMMON/init.d/S99_Z_UvcCam
make hdal
```

確認 `BSP/root-fs/rootfs/usr/bin/Tiffany_thermal_533` 是新執行檔後，重新產生韌體：

```sh
make rootfs && make pack
```

依板子既有流程更新 rootfs/韌體。開機後從 UART 驗證 menu 可操作，並確認 ps 中沒有原廠 hd_uvc_cam。上述操作方式不代表已完成 SDK 編譯、燒錄或 UART 上板驗證。


## 啟動流程

```text
main()
  -> app_init()
       -> liveview_init()
       -> liveview_start()
            -> 同步初始化 HDAL / ISP / thermal buffer
            -> 建立 raw_pipeline_thread
            -> 啟動 VCAP / VideoProc / VideoOut
            -> 返回 menu thread
  -> app_run()
       -> 顯示 Thermal menu
  -> app_deinit()
       -> 停止並 join raw_pipeline_thread
       -> 釋放 runtime 資源
```

Liveview 啟動期間由 `Pipeline/liveview.c` 負責：

- `hd_common` 與 common memory pool
- `hd_videocap`、`hd_videoproc`、`hd_videoout`
- `hd_gfx`
- `vendor_isp_init()`／`vendor_isp_uninit()`
- shutter GPIO
- NUC／FFC runtime buffer
- capture thread 與 VideoProc 輸出

## 主選單

```text
Thermal menu
1. Liveview
2. CFG Setting
1. Liveview setting
2. BPR setting
3. NUC setting
4. FFC setting
5. TDC setting
6. AGC setting
7. ISP setting
8. RAW Preprocessing
9. Show current tiffany_thermal.cfg
10. Generate tiffany_thermal.cfg
0. Back
```

在任一選單的 `>>` 提示直接按 Enter，不會返回上一層或結束程式；使用 `fgets()` 的選單會重畫目前選單，BPR 選單則維持等待輸入。輸入非法字串時會顯示 `Invalid option` 並留在原選單；子選單明確輸入 `0` 或 `q` 才返回上一層，最外層輸入 `q` 才結束程式。

各設定選單會更新 `/mnt/userdata/tiffany_thermal.cfg`，並在存檔後顯示各項設定的套用時機。

## Liveview

Liveview 在程式啟動時已完成初始化，RAW pipeline 在工作 thread 中執行。選單用來查看或控制整條 pipeline：

```text
Liveview menu
1. Status
2. Liveview control
3. Shutter control
4. Snapshot RAW
5. Recording RAW
6. Show current YUV statistics
0. Back
```

`Liveview control` 與 `Shutter control` 進入後再選擇實際動作：

```text
Liveview control
1. Start
2. Stop
3. Restart
0. Back

Shutter control
1. Open
2. Close
0. Back
```

FPS、startup skip 與 runtime skip 可在 `CFG Setting -> Liveview setting` 設定。啟用 `runtime_skip_frames` 後，每成功送入一張影像到 VideoProc，APP 會在下一輪略過指定張數的候選影格。`0` 表示保留所有通過 FPS 取樣的影格，`1` 表示再每兩張取一張。

VCAP 固定以 60 FPS 設定擷取。設定 `fps=30` 並重啟 Liveview 後，APP 依擷取時間戳在 NUC、降噪與 AGC 前取樣到約 30 FPS，其餘影格立即歸還 VCAP。設定 `fps=60` 時全速處理，UVC 使用對應的幀率。實際預覽幀率取決於擷取與後段處理速度。

在 Sensor 60 FPS、APP 取樣 30 FPS 的模式下，設定 `runtime_skip_frames=1` 可將處理幀率降到約 15 FPS。若先前以 `3` 達到約 15 FPS，更新後請改成 `1`。在 CFG 選單或 Virtual COM 單獨寫入此項並成功存檔後，APP 從下一張影格採用新值，UVC 仍宣告 30 FPS。使用 `RAW_STAGE_TIMING=1` 時，UART 的 `pace_skip` 和 `runtime_skip` 分別顯示兩處略過的幀數。

自動 FFC 校正期間，`Shutter open` 與 `Shutter close` 指令會立即被拒絕。

`Snapshot RAW` 與 `Recording RAW` 改由背景 sender 經 USB Virtual COM 傳回 Toolkit，不在 SoC 寫入 RAW 檔。先於 PC 的 Serial Terminal 選擇 CDC COM 並連線；Toolkit 自動完成協定握手，UART 選單的 Snapshot／Recording 也使用相同 PC 接收端。

有效影像區為 `640x480`，little-endian UINT16，每檔 `614400 bytes`，保留 16-bit container，沒有額外 shift 或壓成 8-bit：

- Original：`snapshot_NNNN_input_raw16_640x480.raw`，校正前的 VCAP RAW。
- Corrected：`snapshot_NNNN_corrected_raw16_640x480.raw`，TDC／NUC／FFC 之後、降噪之前；校正全部關閉時等於 Original。
- DNS：`snapshot_NNNN_post_denoise_raw16_640x480.raw`，降噪後、AGC 前。至少啟用一種 RAW 降噪且處理成功即可擷取。
- AGC：`snapshot_NNNN_agc_output_raw16_640x480.raw`，需要 Histogram 或 Weighted CPU AGC。

快照可選單一階段或所有可用階段；錄影選一個階段與目標張數。PC 每個 session 會在 `Thermal_RAW_Results/virtual_com/<timestamp>/` 建立資料夾，包含 RAW、`manifest.json` 與 `frames.jsonl`。Toolkit 會更新 **Open Last Result Folder**。

RAW worker 只在釋放來源 frame 前複製到固定 RAM buffer；USB 傳輸與 PC 磁碟寫入在背景進行。忙碌時跳過影格，不承諾每張或固定 FPS。每張通過長度、sequence、CRC 並由 PC 完成存檔回 ACK 後才增加 saved。Stop 會完成正在傳送的一張；斷線、PC 拒收、逾時或所選階段不可用則停止，不回退成 SoC 存檔。詳細指令與封包格式見 [Virtual COM 協定](docs/virtual_com_protocol.md)。

RAW Statistics（包含開機第一張 RAW 的統計）已移除。YUV Statistics 保留，使用主路 OUT_0，在 VPE 鏡像與偽彩前讀取影像；手動統計與存檔可能暫時增加顯示延遲。

`Show current YUV statistics` 會對下一張 VideoProc OUT_0 的 Y plane 顯示 min／max／mean、P1／P50／P99、unique value 數量、Y=0／Y=255 的 pixel 數量與比例，以及可能被 limited-range 顯示截斷的 Y<=16／Y>=235 比例，並在 `/mnt/userdata/` 保存：

- `display_diag_NNNN_videoproc_y8_640x512.raw`：VideoProc 後、JPEG 前的 8-bit Y plane，固定為 `640 * 512 = 327680 bytes`
- `display_diag_NNNN_uvc_mjpeg_640x512.jpg`：UVC encoder 產生、送往 USB 前的單張 MJPEG bitstream；檔案大小依影像內容而變動

兩個檔案共用相同的 `NNNN` 診斷編號且不覆蓋既有檔案。OUT1 YUV 與 OUT0 encoder 由不同執行緒取得，因此是同一次請求附近的 frame，不保證為硬體鎖定的相同 timestamp。

即時 RAW pipeline：

```text
VCAP RAW (Original)
  -> optional TDC -> optional NUC -> optional FFC
  -> Corrected RAW
  -> optional CPU spatial / temporal denoise
  -> DNS RAW (when denoise is enabled)
  -> optional Histogram / Weighted AGC
  -> AGC output RAW
  -> existing display scaling -> VideoProc -> VideoOut
```

校正取樣始終使用前降噪前的 VCAP RAW。RAW worker 在釋放 VCAP frame 前複製快照／錄影資料，DNS 使用獨立 HDAL buffer；停止 worker 後再釋放降噪歷史與 buffer。

## CFG Setting 選單

主選單選擇 `2. CFG Setting` 後會顯示：

```text
CFG Setting
1. Liveview setting
2. BPR setting
3. NUC setting
4. FFC setting
5. TDC setting
6. AGC setting
7. ISP setting
8. RAW Preprocessing
9. Show current tiffany_thermal.cfg
10. Generate tiffany_thermal.cfg
0. Back
```

所有手動調整的持久化參數都集中在這裡。目前應用 CFG 路徑為 `/mnt/userdata/tiffany_thermal.cfg`。RAW 前降噪參數保存後於下一張 frame 套用；其他項目依各選單提示即時套用或需要 Liveview Restart。所有 on/off 項目都會再要求明確輸入 `0: off` 或 `1: on`，不會直接反轉目前設定。

- `Liveview setting` 提供 FPS、startup skip frames 和 runtime skip frames。
- `BPR setting` 提供 BPR 開關與 Bright/Dark 校正門檻。
- `Shutter / FFC setting` 提供 FFC 開關、週期性 FFC 間隔與關快門等待時間。
- `NUC setting`：固定兩點 NUC enable；開關會立即套用。
- `TDC setting` 提供 Sensor 和 Lens 各自的補償開關與參考溫度，以及共用的更新間隔。
- `AGC setting`：Histogram P1/P99 CPU AGC（選項 1）、Weighted Mapping CPU AGC（選項 2）與 Disable all AGC（選項 3）；兩種 AGC 互斥。
- `ISP setting`：Gamma、Horizontal mirror 與 Pseudo color。
- `RAW Preprocessing`：CPU 空間／時間前降噪，參數可即時套用並保存 CFG。
- `Show current tiffany_thermal.cfg`：直接顯示 SD 卡上的完整 cfg。
- `Generate tiffany_thermal.cfg`：將 pending CFG 寫入設定檔。

CFG 固定在啟動與 Liveview Restart 時載入。若檔案不存在，程式會以當下預設值建立；舊檔案中的未知欄位會忽略，重新儲存時只保留目前支援的 key。

## 設定檔

設定檔固定為：

```text
/mnt/userdata/tiffany_thermal.cfg
```

Liveview 啟動時，若 `/mnt/userdata/` 缺少 CFG，會先從舊的 `/mnt/app/isp/` 複製同名檔案，再從新路徑載入。既有的新檔優先。ISP CFG 裡的絕對路徑照原內容使用。

專案內的預設參考檔位於 `Config/tiffany_thermal_default.cfg`，可複製到上述 target 路徑使用。

內容格式範例：

```ini
# Tiffany thermal user settings
fps=30
startup_skip_frames=30
runtime_skip_frames=0
nuc_correction=1
bpr_correction=1
bpr_threshold=15
ffc_correction=1
shutter_interval_sec=60
shutter_close_wait_ms=200
tdc_sensor_enable=1
tdc_lens_enable=1
tdc_interval_sec=60
tdc_sensor_reference_temperature_c=25.0
tdc_lens_reference_temperature_c=25.0
agc_histogram_p1_p99_enable=0
```

欄位說明：

| Key | 說明 |
|---|---|
| `fps` | APP 取樣目標與 UVC 宣告 FPS，預設 `30`。VCAP 固定以 60 FPS 設定擷取 |
| `startup_skip_frames` | 每次 Liveview Start／Restart 後先跳過的 frame 數，預設 `30` |
| `runtime_skip_frames` | 每成功送出一張後，再略過幾張通過 FPS 取樣的影格，預設 `0`，單項寫入後於下一張影格套用 |
| `nuc_correction` | NUC runtime on/off |
| `bpr_correction` | ISP DPC/BPR runtime on/off |
| `bpr_threshold` | BPR calibration threshold，單位為 RAW8 DN，預設 `15` |
| `ffc_correction` | FFC runtime on/off，程式預設為 `1`；啟動後等待第一個 interval 到期才校正 |
| `shutter_interval_sec` | 週期性 FFC 間隔，單位為秒，預設 `60`。設為 `0` 可關閉週期性 FFC |
| `shutter_close_wait_ms` | 快門關閉後開始 FFC 前的等待時間，預設 `200` ms |
| `tdc_sensor_enable` | Sensor 補償開關，預設 `1`，存檔後於背景更新 |
| `tdc_lens_enable` | Lens 補償開關，預設 `1`，存檔後於背景更新 |
| `tdc_interval_sec` | TDC 更新間隔 |
| `tdc_sensor_reference_temperature_c` | Sensor 參考溫度，預設 25.0°C，範圍 −40.0 至 125.0°C，步進 0.1°C，存檔後在背景更新補償表 |
| `tdc_lens_reference_temperature_c` | Lens 參考溫度，預設 25.0°C，範圍 −40.0 至 125.0°C，步進 0.1°C，存檔後在背景更新補償表 |
| `agc_histogram_p1_p99_enable` | Histogram P1/P99 CPU AGC on/off |
如果檔案不存在，程式會建立預設 CFG。各項設定依選單或 Device Settings 顯示的時機套用。

## BPR／DPC

BPR 使用 Novatek DPC library 找出 bright/dark bad pixels，產生 ISP runtime 使用的 DPC table。

固定路徑：

```text
ISP cfg : /mnt/userdata/isp_atto640_0.cfg
DPC bin : /mnt/userdata/thermal_op/dpc_table.bin
```

BPR 選單：

```text
BPR menu
1. Bright/Dark BPR calibration
2. Reload BPR table
3. BPR debug on/off
0. Back
```

功能說明：

- `Bright/Dark BPR calibration`：依序取得 bright 與 dark calibration RAW，產生並保存 `dpc_table.bin`。
- `Reload BPR table`：從 SD 卡重新讀取 DPC table，直接套用到 ISP。
- `BPR debug on/off`：控制 DPC library log 與 `/mnt/userdata/` RAW dump。

BPR 開關與 Bright/Dark 校正門檻位於 `CFG Setting -> BPR setting`。

手動 `Bright/Dark BPR calibration` 會先等正在執行的 FFC 完成，再暫停週期性 FFC。校正結束後會按 `shutter_interval_sec` 重新計時。

BPR calibration 產生 table；runtime 是否補點則由 `bpr_correction` 控制。TY640 RAW14 以 LSB 對齊方式存放在 RAW16 container，每個 pixel 佔 2 bytes；DPC table 產生流程會取有效資料的 bit 13..6 轉成 RAW8，供 calibration library 使用，但 liveview runtime RAW pipeline 仍維持 RAW16，並不因此改成 RAW8。

## NUC

NUC 使用一組固定的兩點校正表。從 Toolkit 的 **Serial Terminal → Calibration → Calibrate NUC** 開啟子視窗，在 **NUC Parameters** 設定每個溫點的平均張數（1～64，預設 4），按 **Start Calibration** 保存並套用，再依序擷取低溫與高溫黑體。533 逐張回傳原始 RAW。Toolkit 對每個溫點分別做逐像素平均，算出 K/B，再傳回 533 保存及載入。

```text
NUC menu (fixed two-point)
Calculate two-point K/B in Toolkit -> Serial Terminal -> Calibrate NUC
2. Reload fixed K/B table
0. Back
```

校正資料固定保存於以下路徑。

```text
/mnt/userdata/thermal_op/K.bin
/mnt/userdata/thermal_op/B.bin
```

每份 table 對應 640x480 個 pixel，檔案大小各為 614400 bytes。K 檔使用 UINT16 儲存 Q7 係數（128 代表 1 倍）；載入時驗證每個 K 必須在 1..255，再轉為現有 GFX 所需 UINT8 table。B 檔使用 INT16 的加法 offset，以 UINT16 位元形式儲存。

```text
stored_K[i] = round((high_mean - low_mean) * 128 / (high[i] - low[i]))
B[i] = round(low_mean - stored_K[i] * low[i] / 128)
output[i] = ((stored_K[i] * input[i]) >> 7) + B[i]
```

本次保留既有 GFX MULTIPLY_DIV / MINUS_SHF / PLUS_SHF 路徑。特別是現有兩次乘法設定及硬體 shift 行為，仍需板端驗證，不能將 table 計算測試視為 GFX 數值驗證。

Toolkit 保留全畫面的分數平均值，K 與有號 B 四捨五入至最近整數，半整數往絕對值較大的方向取整。開始時 533 驗證並載入 `dpc_table.bin`，無有效表時請先做 **Calibrate BPR**。擷取時開啟 BPR、暫停週期 FFC，並略過 TDC／NUC／FFC。K/B 成對保存及載入後，533 開啟 NUC 並恢復 FFC 排程。

K/B 先寫入 .new，驗證後搭配 .bak 替換正式檔；替換失敗會嘗試回復原檔，啟動與重新載入時也會處理中斷的更新。載入時先將兩份檔案完整讀入並驗證，才更新 runtime table；手動 reload 失敗保留既有 runtime table。初次啟動沒有有效 K/B 時保持 NUC off。

舊 sensor_temp/point1..point5 與 blackbody_temp 檔案不再使用，也不會自動刪除或轉換。更新後請重新執行兩點校正，或準備與此 Q7／additive-B 格式相符的 K.bin/B.bin。NUC CFG 只保留 nuc_correction，已移除溫度點與切表週期；舊 CFG 的這些 key 會被略過，重新儲存時不再輸出。

## TDC

在 Toolkit 的 **Serial Terminal → Calibration → Calibrate TDC** 選擇 **Sensor** 或 **Lens**。
固定黑體溫度，依序設定該元件的低、高溫並按 **Capture Low**、**Capture High**。
每點擷取 4 張 `640×480` Original RAW。SoC 提供各張影格的實測 Sensor／Lens 溫度。
Toolkit 對各溫點的 RAW 與溫度取平均，再以所選元件的實測溫差計算逐像素 `DN/°C`。

| 校正項目 | SoC 檔案 | 格式 |
|---|---|---|
| Sensor | `/mnt/userdata/thermal_op/DCC_value.bin` | 640×480 little-endian float32，1,228,800 bytes |
| Lens | `/mnt/userdata/thermal_op/LC_value.bin` | 640×480 little-endian float32，1,228,800 bytes |

Toolkit 自動上傳產生的表。Liveview 運行中，SoC 只會套用已啟用且有有效表的元件。兩者都符合時，會將 Sensor 與 Lens 的補償相加。兩個開關都關閉時，RAW 跳過 TDC。
Liveview 啟動時先準備第一張補償表。之後每隔 `tdc_interval_sec`，由低優先權的背景 thread 讀溫並計算新表。計算期間 GFX 繼續使用上一張有效表。新表完成後，RAW worker 在影格間切換，再由 GFX 套用補償並將 RAW 交給 NUC。讀溫或快取同步失敗時沿用原表。

在 Toolkit 的 **Serial Terminal → Device Settings → TDC** 或 UART 的 **TDC setting** 分別調整 Sensor 和 Lens 的參考溫度。當 TDC 啟用時，存檔會立即排程背景重算。影像沿用上一張有效表直到新表完成。`GET tdc status` 顯示補償表的參考溫度及是否等待更新。SoC 各自用實測溫度減去該元件的參考溫度，再和現有係數表計算補償。載入舊 CFG 時，缺少的欄位會先沿用舊共用值，沒有共用值時則使用 25.0°C。

同一選單可切換 **Sensor TDC** 和 **Lens TDC**。新的開關狀態於背景更新後在影格間套用，TDC 更新只讀取已啟用元件的溫度。設定變更遇到讀溫或 cache 同步失敗時，先沿用上一張有效表，並在背景重試，兩次排程至少間隔 1 秒。舊 CFG 內的 `tdc_correction` 會成為缺少個別開關的元件預設值。

UART 的 TDC 選單提供 **Calibrate TDC (Toolkit)** 操作指引、**Reload TDC tables** 與個別溫度讀取。
Liveview 啟動後，UART 選 `5. Run TDC GFX Diagnostic`，或由 Virtual COM 執行 `GET tdc diagnostic`。
診斷以固定的 25.0°C 參考溫度和 10 組虛擬係數驗證 CPU 漂移與整數補償，再將虛擬 RAW 和校正量送入 TDC 的 GFX 加減流程。
表格並列推算值 `Pred RAW` 和從輸出緩衝區實際讀回的 `GFX RAW`，兩者相等且 CPU 檢查一致時顯示 `PASS`。
Toolkit 的 **Serial Terminal → Sensor & Lens** 也可透過 `GET sensor temperature` 和 `GET lens temperature` 個別讀取溫度。

Virtual COM 只接受 Application Command API 2，指令統一為 GET／SET／EXEC／LIST，直接使用 `weighted_mapping`、`percentile_linear`、`spatial_mean`、`temporal_basic`、`temporal_motion` 等模組。完整指令與 46 項設定對照見 [Application Command API 2](docs/application_command_api.md)。CFG、FILE、ACK 與 Framing v1 維持既有格式。

## FFC 與黑體／快門 Correction

主選單 `5. FFC`：

```text
FFC status
1. Run FFC test
2. Calibrate blackbody / shutter shading (32 frames each)
0. Back
```

`2. CFG Setting -> 4. FFC setting`：

```text
1. FFC on/off
2. Periodic FFC interval
3. Shutter close wait time
4. Blackbody / shutter shading correction on/off
5. FFC at startup on/off
0. Back
```

`ffc_shading_enable=0` 為預設。先完成固定兩點 NUC 並開啟 NUC，再將均勻黑體填滿畫面，執行 FFC 選單第 2 項。RAW worker 取得 32 張黑體影像及 32 張快門關閉影像，各自平均後建立補償表。兩組都取自 **TDC／NUC 後、FFC／Denoise／AGC 前**；期間固定上游校正表。快門每次切換後先清除佇列，再丟棄四張新 frame。完成時會先成功開啟快門，才保存新表；失敗保留原補償表並嘗試恢復開啟快門。

```text
C(x,y) = [Open(x,y) - mean(Open)] - [Shutter(x,y) - mean(Shutter)]
B_base = Shutter(x,y) - mean(Shutter)
B_combined = B_base + C
output = clip_UINT16(input - B_combined)
```

保留未合併的 FFC base，每次都從 base 重建，不重複累加 C。533 使用既有 GFX Minus／Plus 兩步及正負幅值表；若合併超出 signed 16-bit 範圍，整組回退至一般 FFC。開關或模式改變後，下個 FFC frame 更新補償並重設降噪／AGC 歷史。

補償表保存為 `/mnt/userdata/thermal_op/ffc_shading.bin`，包含 32-byte header 與 `640×480` signed 16-bit table，共 `614432 bytes`；header 檢查 NT533 profile、尺寸、NUC Q7、TDC 模式及 checksum。啟動時載入，缺少或不相容時仍可使用一般 FFC。此表屬於 533 目前的校正設定，請在 533 重新校正。更換 NUC／TDC 校正表後也應重新執行此項校正。

可從 Toolkit 的 **File Transfer → FFC Shading (ffc_shading.bin)** 備份及還原。533 驗證表格後保存，新表於運行中的 Liveview 載入，並依既有 FFC Shading 開關及 TDC 條件套用。

Correction 需要 FFC、NUC 開啟，且 TDC 開關與校正時一致；不符合時暫停 shading。CFG 開關保存後於下一個 FFC frame 生效，未保存的新值不會套用。

一般 FFC 仍平均四張；校正平均改用 UINT32 累加，保留校正後 UINT16 範圍。新增的常駐 base 與 correction 各約 600 KiB；32＋32 校正額外使用約 3 MiB 暫存，結束即釋放。一般 FFC base 只在 RAM 更新，僅 shading correction 保存成檔案。

主機回歸：`python tests/test_ffc_shading.py`，涵蓋符號／均值、重複套用、模式限制、儲存失敗／損壞表、實際 worker 的 32＋32 擷取、快門過渡、frame 釋放與失敗回復。未代替目標 SDK build、板端快門與 GFX 驗證。

## VideoProc / ISP

主選單選擇 `9. ISP -> 1. videoproc_isp`，或選擇 `CFG Setting -> 7. ISP setting`：

```text
VideoProc / ISP setting
1. Gamma on/off
2. Horizontal mirror on/off
3. Pseudo color mode
0. Back
```

所有選單使用連續編號，編號前不加空白。Gamma 立即套用，Horizontal mirror 需 Liveview Restart，Pseudo color 於下一個顯示 frame 套用。

## 管線同步與 FFC／AGC 管理（NT533）

RAW worker 使用兩個最終 ×16 RAW buffer 交替送入 VideoProc。上一張由 RAWALL 讀取時，下一張可在另一個 buffer 完成校正／降噪／AGC／×16；送出下一張前才等待上一張完成。RAWALL 同時最多一張已提交，沒有增加 SDK queue depth。每個 buffer 分別登記 timestamp／count；timestamp 為 0 時以非零 count 配對，兩者都為 0 的影格不提交。500 ms 內無法確認完成即停止 pipeline，pending buffer 保留至 VideoProc 成功停止後才清除及釋放。Stop 會喚醒等待並 join worker；AGC 模式切換及 FFC／手動校正先等待前張完成。這次新增一個 RAW16 block（640×480 時有效影像 614400 bytes），尚未加入分段耗時量測或完成板端 FPS 驗證。

Histogram 與 Weighted 失敗時丟棄當張，不送出未經 AGC、但 ISP tone 已關閉的影像。RAWALL 前張完成後，先恢復 baseline ISP tone，成功才將 runtime AGC 設為 Off；CFG 不變。若 tone 恢復失敗，保留原 CPU AGC 模式，下一張重試。UVC 只宣告實際可提供的 MJPEG 格式，不再宣告 H.264。

VCAP／RAWALL frame 使用 `Pipeline/frame_lease.h` 保存持有狀態；釋放失敗保留原 descriptor，停止後再重試。UVC 使用兩個 2 MiB 傳輸 buffer。Encoder worker 複製後即可釋放 bitstream，USB worker 依序提交並等待完成。兩個 buffer 都在使用時跳過新到的預覽影格，Stop 會列出因佇列滿而跳過的張數。USB 等待失敗時保留正在傳輸的 buffer 至 UVAC 關閉。Stop 先 join CDC、encoder 與 USB worker，再關閉 USB、釋放記憶體。清理尚未成功時，Start／Restart 會要求先重試 Stop。

UVC JPEG 同步試驗：`uvc_output_push_frame()` 送入一張 YUV 後，等待 encoder worker 取得相同 timestamp 的 JPEG、完成必要的 USB buffer 複製並成功歸還 bitstream，才返回成功，讓顯示 worker 釋放這張 YUV 並取得下一張。JPEG 同時最多一張輸入，不加入固定 sleep、不等待 USB 傳輸完成。沒有 UVC host 或 USB queue 已滿時，encoder 仍持續取出／歸還 JPEG，並通知完成，避免相互等待。不匹配的 JPEG 會歸還給 encoder，USB 和快照都只接收與當前輸入 timestamp 相符的 JPEG。第一筆不匹配會印出輸入／輸出 timestamp。500 ms 仍未確認完成即停止管線，YUV／VPE output 引用保留到 encoder 成功停止後再釋放。Liveview Stop 先通知取消等待，再 join 顯示 worker。啟動會印出 `UVC JPEG completion wait enabled: one YUV in flight, timeout=500 ms`；Stop 列出 completed／unmatched／timeouts。這是用來查 30 FPS 舊畫面閃回的單點同步試驗；實際 FPS、JPEG timestamp 傳遞與閃回結果仍需上板確認，不能將降至 15 FPS 視為修復。

CPU 降噪、AGC、快照與錄製共用固定 RAW block 的既有映射。硬體寫完後，CPU 讀取前執行 FROM_DEVICE cache 同步。DNS 接 CPU AGC 時直接交接同一個 VA。送給 GFX 的最終 CPU 輸出才執行 TO_DEVICE 同步。VCAP RAW 仍由持有 frame 的 RAW worker 暫時映射。

NUC 成功載入 K/B 後增加校正版本。TDC 在第一次建出有效補償表、或後續補償 DN 改變時增加版本。補償值相同時沿用原表。上傳停用元件的 TDC 表只更新係數。上游的有效補償狀態或版本改變後，舊的一般 FFC reference 失效。FFC 開啟時由 RAW worker 重新取得 shutter reference，Denoise／Histogram／Weighted 的歷史也同步重設。Shading C 與一般 FFC reference 是不同的表，更換 NUC／TDC 校正資料後仍應重新做黑體／快門 shading 校正。

NUC 與 FFC 都在各校正平面的 cache 同步成功後標記表格可用。若寫入途中同步失敗，停用受影響的 runtime 表。重新載入 NUC K/B 或重新建立 FFC 快門參考後可恢復補償。

| CFG key | 預設 | 行為 |
|---|---:|---|
| `ffc_startup_enable` | 1 | 每次 Liveview Start／Restart 在 startup skip 後先執行一次 FFC 校正；與是否持續套用 FFC 分開 |
| `ffc_correction` | 1 | CFG 選單可即時開關；開啟但沒有有效 reference 時，先排程校正再啟用 |
| `shutter_interval_sec` | 60 | 可即時修改。0 關閉週期性 FFC，仍保留 startup、手動與上游變更後必要的 FFC 校正 |
| `shutter_close_wait_ms` | 200 | 可即時修改，下一次校正使用新值 |

FFC 設定位於 `2. CFG Setting -> 4. Shutter / FFC setting`。第 5 項 Startup FFC 是獨立開關，設定在下次 Start 或 Restart 時生效。週期性 FFC 由 FFC 主開關和校正間隔控制。

Histogram 設定入口為 `2. CFG Setting -> 6. AGC setting -> 1. Histogram`：

```text
1. Histogram on/off
2. Temporal Smoothing
3. Low percentile
4. High percentile
5. Minimum span (RAW12 DN; 0 off)
0. Back
```

新增 key 為 `agc_histogram_p1_p99_percentile_low=1`、`agc_histogram_p1_p99_percentile_high=99`、`agc_histogram_p1_p99_minimum_span_dn=0`。需符合 `0 <= low < high <= 100`；Minimum Span 範圍為 0～4095 native RAW12 DN。0 使用原線性拉伸；非零時在低對比場景限制拉伸倍率，並沿用 539 的平滑亮度參考。參數保存後於下一個 Histogram frame 套用，跨欄位設定在整份 CFG 載入後統一驗證，無效組合保留原參數。

Histogram 的映射範圍維持 RAW12。校正後 UINT16 輸入大於 4095 時，先飽和至 4095 再統計及映射。線性映射逐張生成 4096 項 LUT，像素查表沿用原有整數截斷。Corrected／DNS RAW 仍保留 AGC 前的完整 UINT16 值。

新增主機回歸：

```text
python tests/test_raw_completion.py
python tests/test_raw_denoise_pipeline.py
python tests/test_raw_stop_cleanup.py
python tests/test_pipeline_initialization.py
python tests/test_uvc_format.py
python tests/test_uvc_failure_cleanup.py
python tests/test_uvc_jpeg_completion.py
python tests/test_ffc_shading.py
python tests/test_histogram_controls.py
python tests/test_raw_denoise_config.py
python tests/test_tdc_generation.py
```

涵蓋實際同步／控制函式、失敗清理、AGC 切換與 ISP 更新失敗、FFC 上游版本與啟動／週期行為、獨立 Histogram 數值、CFG 保存與 TDC 正負 correction 版本。目標 SDK build、RAWALL timestamp／count 傳遞、USB 拔插、快門與實際 FPS 仍需板端驗證。

## RAW 前降噪（移植 NT539 CPU 版本）

入口：`2. CFG Setting -> 8. RAW Preprocessing`。

```text
1. Spatial mean filter settings
2. Legacy Temporal settings
3. Temporal smoothing + RAW bypass settings
4. Reset RAW denoise defaults
0. Back
```

三個子選單的第 1 項各自控制該濾波器，預設皆為 **Off**。同時啟用時，順序為空間均值 → Legacy Temporal → 動態保護。兩個時間濾波器各自保有歷史，動態判斷仍使用時間濾波前的資料，RAW bypass 輸出當幀的校正 RAW。三個開關皆關閉時，校正 RAW 直接送往下一階段。

載入舊 CFG 時，程式依原本生效的降噪組合換算開關。下一次儲存 CFG 會寫出三個開關。

所有 CFG key 使用 `raw_temporal_denoise_` 前綴：

| 後綴 | 預設 | 用途／範圍 |
|---|---:|---|
| `spatial_enable` | 0 | 空間均值開關，0／1 |
| `spatial_kernel_size` | 3 | 僅 3／5／9 |
| `legacy_enable` | 0 | Legacy Temporal 開關，0／1 |
| `threshold_dn` | 12 | Legacy 差值門檻，1～16383 DN |
| `history_shift` | 2 | Legacy 歷史權重，1／2／3 |
| `legacy_history_limit_dn` | 0 | Legacy 歷史修正上限，0～16383 DN；0 不限制 |
| `motion_protection_enable` | 0 | 動態保護時間降噪開關，0／1 |
| `motion_history_permille` | 875 | 歷史權重，0～990；875 = 87.5% |
| `motion_strong_threshold_dn` | 8 | 動態 RAW bypass 進入門檻，2～16383 DN |
| `motion_hysteresis_dn` | 1 | 回復遲滯，0～16383 DN；動態保護開啟時須小於進入門檻 |
| `motion_hold_frames` | 3 | 後續保護張數，0～255 |
| `motion_history_limit_dn` | 1 | 動態保護模式歷史修正上限，0～16383 DN；0 不限制 |

門檻沿用 539 的數值及 native DN 單位，沒有依 RAW14／RAW12 自動換算。NT533 原始影像為 RAW12；濾波保留校正後 UINT16 的完整範圍，不裁切至 4095、不位移。Q8 歷史、邊界複製及強動態原像素 bypass 沿用來源實作。讀取 CFG 時整組檢查交叉參數，避免 key 順序影響；不合法組合保留原設定。即時修改保存失敗時回復原設定。

降噪歷史在參數／尺寸變更、時間戳重複或倒退、超過 250 ms 間隔時重建；校正開關、快門／校正事件也會重設。手動校正期間略過降噪，避免將校正影像混入歷史。重新建立降噪歷史時，同步清除 Histogram／Weighted 的時間歷史。

640×480 另配置一個約 600 KiB 的 HDAL DNS output 和一個約 600 KiB 的快照 copy buffer。CPU 工作區按啟用的濾波器配置，空間＋動態保護約 2.35 MiB，兩種時間降噪同時啟用時另需約 1.17 MiB 的 Legacy 歷史。分離 input/output 可直接寫入輸出 buffer。配置失敗時會丟棄該張並記錄錯誤，停止後釋放工作區。

來源為 `Tiffany_thermal/Enhancement/RAW/` (NT533: `Enhancement/Denoise/`) 的 CPU 濾波實作，已列入 Makefile 的三個 C 檔。主機驗證命令：

```text
python tests/test_raw_temporal_denoise.py --simd 0
python tests/test_raw_temporal_denoise.py --simd 1
python tests/test_raw_denoise_config.py
python tests/test_raw_denoise_pipeline.py
```

涵蓋均值參考數值、時間濾波與動態保護、UINT16／stride／輸入保留、記憶體失敗、CFG 保存／重載／回復，以及獨立階段的 snapshot／recording dispatch。主機向量分支測試不等於 ARM 指令或板端效能證明；目標 SDK build、FPS 與動態拖影仍待實機驗證。

## Weighted Mapping AGC（NT533 RAW12）

`7. AGC -> 2. Weighted Mapping` 顯示 runtime 狀態；參數由 `2. CFG Setting -> 6. AGC setting -> 2. Weighted Mapping` 設定：

```text
1. Weighted Mapping on/off
2. Clip Limit
3. Gain Limit High
4. Gain Limit Low
5. Gain Limit High Span
6. Fast Optimize on/off
7. Fast Optimize Strength
8. CDF Band Weight
9. CDF Band Low Percentile
10. CDF Band High Percentile
0. Back
```

| CFG key | 預設 | 範圍／用途 |
|---|---:|---|
| `agc_weighted_enable` | 0 | 與 Histogram 互斥；啟用其中一種會清除另一種的 CFG enable |
| `agc_weighted_clip_limit` | 2.0 | 0 關閉 clipping，或 0.1～100.0；一位小數 |
| `agc_weighted_gain_limit` | 2.0 | High；0 關閉 Gain Limit，或 0.1～4.0 Gray／RAW12 DN |
| `agc_weighted_gain_limit_low` | 0.0 | Low；0.0～4.0 Gray／RAW12 DN |
| `agc_weighted_gain_limit_high_span_dn` | 0 | 0 固定使用 High；1～4095 為達到 High 的 P99-P1 span，單位 RAW12 DN |
| `agc_weighted_fast_optimize_enable` | 1 | Local Contrast 僅提供 Fast Optimize，可選 0／1 |
| `agc_weighted_fast_optimize_strength_percent` | 100 | Fast Optimize 強度，0～200%；在既有 ±32 Gray residual 限制之前調整 |
| `agc_weighted_band_weight` | 1.0 | 1.0 關閉；1.1～4.0 為區間的最高倍率 |
| `agc_weighted_band_low_percentile` | 90 | 下界百分位 0～99 |
| `agc_weighted_band_high_percentile` | 99 | 上界百分位 1～100，須高於下界 |

固定採用 **1024 bins、Redistribution on、Global mapping**，不提供相關切換選項。RAW12 每 bin 包含 4 DN；保留 native histogram 做 Gain Limit／percentile 計算，LUT 插值與輸出均維持 0～4095，不經中間 8-bit 量化。補值沿用參考版策略：只補回原有非空 bins，維持 Clip cap，無容量的剩餘 counts 丟棄。Bright Weight 固定 1、LUT／gain history previous weight 固定 90%，minimum-span 保護固定 64 RAW12 DN（依參考版 RAW14 的 255 DN 約縮至四分之一）。

High Span 非零時，基礎 LUT 的 Gain Limit 隨目前 native P99-P1 span，由 Low 線性插值至 High，達到 High Span 後維持 High。Fast Optimize 在 Gain Limit 後加入局部 residual，並沿用參考版 brightness curve；Gain Limit 不限制這個額外 residual，Gamma 仍走獨立 ISP 路徑。Fast Optimize 關閉時只執行 Weighted 基礎映射，不套用該 brightness curve。

CDF 區間加權以裁切前的 RAW12 直方圖算出上下界，對裁切及重分配後的 `H(i)+H(i+1)` 權重加倍率。區間兩端各在 8 RAW12 DN 內漸變。加權後重新正規化，沿用 Gain Limit 與 RAW12 LUT 查表，全畫面讀寫次數相同。要重現人像試算，選 P90／P99、`CDF Band Weight=1.5`，關閉 Fast Optimize。

參數修改保存 CFG，下一個 Weighted frame 使用新值並重設歷史；Histogram／Weighted／Off 可於完成的 RAW frame 邊界即時切換，不需 Restart。切換會同步 ISP Tone Curve 並清除演算法歷史；ISP 更新失敗時保留原 runtime 模式。預設不自動改選 Weighted，需由選單或 CFG 啟用。輸出接入既有 `AGC output RAW` snapshot／recording，Corrected RAW 仍位於 AGC 之前。校正／快門操作會讓 Weighted 的 LUT／gain 歷史重新建立。每個 workspace 約 56 KiB；640×480 Fast Optimize 另懶配置四個 160×120 float planes，約 300 KiB，停止 worker 後釋放。

參考來源為同層 `Tiffany_thermal/Enhancement/AGC/agc_weighted.c/.h`，僅移植 1024-bin Global／Fast Optimize 所需部分。主機數值測試：`python tests/test_weighted_mapping.py`；CFG／互斥檢查：`python tests/test_removed_features.py`。主機測試不代表 ARM NEON、SDK build、板端 FPS 或實際影像品質驗證。

`python tests/test_weighted_mapping.py --neon-emulated` 會在主機強制啟用 NEON 條件分支，以測試用 lane 模擬檢查編譯相依與數值結果，涵蓋 `local_store_moments` 與 pooling/vector 路徑；這不是 ARM 指令生成或效能驗證，仍需在 VM 執行目標 SDK build。

## Gamma

Gamma 入口整合至 `VideoProc / ISP -> Gamma on/off`。完整 Gamma
參數由 Liveview 啟動時載入的 `/mnt/userdata/isp_atto640_0.cfg` 提供，選單只修改
目前 ISP runtime 的 `enable`，不修改 mode、auto selection 或 LUT：

```text
Gamma
1. Gamma on/off
0. Back
```

選擇 `Gamma on/off` 後必須明確輸入 `0: off` 或 `1: on`，並立即透過
`IQT_ITEM_GAMMA_PARAM` 套用到目前 ISP。程式不會反向寫入 vendor IQ cfg；
Liveview Restart 或重新開機後，Gamma enable 會再次以
`/mnt/userdata/isp_atto640_0.cfg` 的內容為準。原本的 `gamma.bin`、mode 與
auto selection 應用層覆蓋功能已移除。

## Shutter GPIO

Shutter 使用 Linux GPIO character-device API：

```text
gpiochip : /dev/gpiochip0
line     : P_GPIO(0)
low      : open shutter
high     : close shutter
```

GPIO 初始化後輸出為 low，讓 shutter 維持開啟。開啟或關閉 shutter 失敗時都會重新初始化 GPIO，最多嘗試三次。三次仍失敗會設定 `shutter_fault`，並由外部 worker 停止 Liveview。FFC 校正期間會持有 calibration lock，阻擋手動 shutter 指令。

## Runtime 檔案總表

| 路徑 | 用途 | 產生／載入時機 |
|---|---|---|
| `/mnt/userdata/tiffany_thermal.cfg` | 使用者設定 | 設定時立即保存；Liveview Start／Restart 或開機時載入 |
| `/mnt/userdata/isp_atto640_0.cfg` | ISP cfg，包含 Gamma 完整參數與預設 enable | Liveview 啟動時載入；Gamma menu 只暫時修改目前 runtime enable |
| `/mnt/userdata/thermal_op/dpc_table.bin` | BPR/DPC table | Toolkit 上傳完成後載入 ISP。Liveview 啟動、NUC 校正開始或手動 Reload BPR table 時也會載入 |
| `/mnt/userdata/thermal_op/K.bin` | 固定 NUC gain table（Q7） | 兩點校正或 Toolkit 上傳後成對載入。Liveview 啟動或手動 reload 時也會載入 |
| `/mnt/userdata/thermal_op/B.bin` | 固定 NUC additive offset table | 與 K.bin 成對載入 |
| `/mnt/userdata/thermal_op/ffc_shading.bin` | FFC Shading 表 | 校正或 Toolkit 上傳後載入。可用 Toolkit 下載備份 |
| FFC DDR buffer | FFC offset table | shutter frame 更新；不寫檔 |

## 建議上板檢查

1. 啟動後確認 `Liveview: running`。
2. 確認 `/mnt/userdata/tiffany_thermal.cfg` 是否成功載入或建立。
3. 若啟用 NUC，確認 log 出現 `Fixed two-point NUC loaded`；否則 NUC 會保持 off。
4. 若啟用 FFC，確認依序出現 shutter close、`FFC dark frame mean`、`FFC table updated`、shutter open。
5. 驗證 FFC signed offset，至少確認 `2000 + (-10) = 1990`。
6. BPR calibration 後確認 `/mnt/userdata/thermal_op/dpc_table.bin` 為 16384 bytes，並執行 reload BPR table。
7. 停止或離開程式時確認 `raw_pipeline_thread` 正常 join，並檢查 ISP/HDAL cleanup log。

## 已知注意事項

- `Pipeline/liveview.c` 才是目前整合版 liveview owner；不要誤改根目錄舊版 sample。
- NUC 與 FFC 是兩次獨立 GFX pass：`VCAP -> NUC -> FFC -> VideoProc`。
- BPR 的 `dpc_table.bin` 屬於 ISP DPC；NUC/FFC table 屬於 thermal RAW 校正，三者用途不同。
- FFC 的 `Non_uni_correction` signed offset 行為仍應以實機測試確認。
- 命令列 `?` help 的參數順序目前和 source 實際解析順序不一致。
- `hd_gfx_init()`／`hd_gfx_uninit()` 已納入 liveview start/stop；shutter GPIO fd 目前仍沒有公開的 deinit/close 流程。
## USB Virtual COM 控制與 RAW 傳輸

- `Driver/CDC/cdc.c/.h`：CDC class、DMA/cache、RX worker 與序列化 TX；Stop 先 abort/join RX 並等待 TX，再關閉 USB。
- `Pipeline/command/command.c/.h` 使用 CRLF 分行，每行最多 1024 bytes，支援一般文字 echo。
- `Pipeline/command/vcom_protocol.c/.h`：獨立的長度、CRC32 與封包編碼。
- `Pipeline/command/virtual_com.c/.h`：應用程式生命週期的命令 worker，透過既有 CFG／Liveview API 執行操作；獨立於 CDC RX，因此重啟不會讓 RX join 自己。
- `Pipeline/liveview.c`：在 frame 仍有效時複製 RAW，背景傳送，等待 PC 存檔 ACK。
- CDC 與 UVC 同時開啟。Liveview Restart 會讓 COM 重新列舉，須在 PC 重新連線。

Toolkit Serial Terminal 會自動 `HELLO`、`LIST system settings`、`GET system status`。韌體回報 45 個 CFG 設定的群組、範圍、保存值與套用方式，另提供 Gamma／快門兩項 runtime 設定。Gamma 以 `SET gamma enable 0|1` 控制當前狀態。NUC 兩點校正可從 Toolkit 的 **Calibrate NUC (Two-Point)** 操作，PC 端 BPR 與 TDC 校正可用 **Calibrate BPR** 和 **Calibrate TDC**。UART 提供 Bright/Dark BPR、TDC 操作指引、重載與讀溫。

Toolkit **File Transfer** 支援原樣上傳 Application CFG 與 ISP CFG，目的地對應上表。韌體校驗完整檔案後替換並保留上一版 `.bak`。收到 Saved 後執行 Liveview Restart 套用。

指令、設定清單、RAW 格式與測試方式：[docs/virtual_com_protocol.md](docs/virtual_com_protocol.md)。主機檢查不代表完成 SDK build、USB 列舉或板端傳輸驗證。

"# Novatek_539_Thermal_Camera" 
