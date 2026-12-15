# Tiffany Thermal

`Tiffany_thermal` 是 Novatek NS02302 Linux 平台上的 thermal sensor 整合程式，包含：

- Thermal liveview
- BPR／CPU 壞點校正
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
│  ├─ BPR/bpr.c                  DPC 表校正與硬體 DPC 停用
│  ├─ BPR/bpr_cpu.c              壞點表載入與 CPU 補點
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
3. BPR
4. NUC
5. FFC
6. TDC
7. AGC
8. ISP
9. Lynred GSK
q. Quit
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
7. Read current Tone Curve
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

在 `CFG Setting -> Liveview setting` 設定 `fps` 和 `startup_skip_frames`。開機或重啟 Liveview 時，SoC 依 `fps` 選擇 ATTO640 模式，VCAP 輸入和 UVC 宣告使用同一幀率。一般預覽逐張處理收到的影格。實際 USB 預覽速度仍取決於影像處理和傳輸。

| CFG | HDAL 模式索引 | Driver 模式 | MCLK (Hz) | PCLK (Hz) |
|---|---|---|---:|---:|
| `fps=30` | 0 | `CTL_SEN_MODE_1` | 38,383,838 | 9,595,960 |
| `fps=60` | 1 | `CTL_SEN_MODE_2` | 76,767,676 | 19,191,919 |

部署時請同步更新 SDK 的 `code/hdal/ext_devices/sensor/sen_atto640/sen_atto640.c`，重建並載入 `nvt_sen_atto640.ko` 與對應的 APP。舊版單模式驅動不支援這組索引。兩種模式都使用 `0x0040=0x57` 和 GSK `0x167` 初始化。若 CFG 指定 `sensor_gsk`，VCAP 啟動後會再寫入該值。

舊 CFG 的 `runtime_skip_frames` 會被忽略，重新儲存設定時會移除。`startup_skip_frames` 只在啟動時略過不穩定的影格，預設 30 張，在 30／60 FPS 下約為 1／0.5 秒。

Liveview 先等待感測器穩定 2 秒，再確認 JPEG 緩衝區可用。取不到緩衝區資訊或映射失敗時，啟動會失敗。啟動略幀期間，VCAP 首次取幀失敗後若連續約 2 秒仍取不到影格，系統會停止 Liveview。成功取得並釋放一張後會重新計時，整段略幀時間可以超過 2 秒。

自動 FFC 校正期間，`Shutter open` 與 `Shutter close` 指令會立即被拒絕。

`Snapshot RAW` 與 `Recording RAW` 改由背景 sender 經 USB Virtual COM 傳回 Toolkit，不在 SoC 寫入 RAW 檔。先於 PC 的 Serial Terminal 選擇 CDC COM 並連線；Toolkit 自動完成協定握手，UART 選單的 Snapshot／Recording 也使用相同 PC 接收端。

有效影像區為 `640x480`，little-endian UINT16，每檔 `614400 bytes`，保留 16-bit container，沒有額外 shift 或壓成 8-bit：

- Original：`snapshot_NNNN_input_raw16_640x480.raw`，依 BPR 開關補點後、TDC 前的 VCAP RAW。
- Corrected：`snapshot_NNNN_corrected_raw16_640x480.raw`，經過已啟用的 TDC／NUC／FFC，保留 AGC 前的 UINT16 數值。三項皆關閉時等於 Original。
- AGC：`snapshot_NNNN_agc_output_raw16_640x480.raw`，需要 Histogram 或 Weighted Mapping，由 CPU 產生 RAW12。

快照可選單一階段或所有可用階段；錄影選一個階段與目標張數。PC 每個 session 會在 `Thermal_RAW_Results/virtual_com/<timestamp>/` 建立資料夾，包含 RAW、`manifest.json` 與 `frames.jsonl`。Toolkit 會更新 **Open Last Result Folder**。

RAW worker 只在釋放來源 frame 前複製到固定 RAM buffer；USB 傳輸與 PC 磁碟寫入在背景進行。忙碌時跳過影格，不承諾每張或固定 FPS。每張通過長度、sequence、CRC 並由 PC 完成存檔回 ACK 後才增加 saved。Stop 會完成正在傳送的一張；斷線、PC 拒收、逾時或所選階段不可用則停止，不回退成 SoC 存檔。詳細指令與封包格式見 [Virtual COM 協定](docs/virtual_com_protocol.md)。

即時 RAW pipeline：

```text
VCAP RAW -> optional CPU BPR (Original)
  -> optional TDC -> optional NUC -> optional FFC
  -> Corrected RAW
  -> AGC Off (GFX x16) / CPU LUT / ISP Tone Curve
  -> VideoProc RAWCAP
     -> UVC inactive: release YUV
     -> UVC active: optional VPE Mirror -> optional Pseudo Color -> JPEG -> UVC
```

Corrected RAW 直接作為 AGC 或顯示縮放的輸入。RAW worker 在運算前先為錄影預留傳輸緩衝區。上一張仍在傳送時，這一張只處理預覽並增加 `skipped`，省去額外的 AGC output RAW12 寫入。預留後若停止錄影或影格處理失敗，會取消預留。已送出的檔案仍等 PC 回 ACK 才計入 `saved`。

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
8. Show current tiffany_thermal.cfg
9. Generate tiffany_thermal.cfg
0. Back
```

所有手動調整的持久化參數都集中在這裡。目前應用 CFG 路徑為 `/mnt/userdata/tiffany_thermal.cfg`。各項設定依選單提示即時套用或在 Liveview Restart 後生效。舊版 CFG 中未識別的欄位會略過，下次儲存時只寫入目前支援的項目。所有 on/off 項目都會再要求明確輸入 `0: off` 或 `1: on`，不會直接反轉目前設定。

- `Liveview setting` 提供感測器幀率（30 或 60 FPS）與 startup skip frames。
- `BPR setting` 提供 BPR 開關與 Bright/Dark 校正門檻。
- `Shutter / FFC setting` 提供 FFC 開關、週期性 FFC 間隔與關快門等待時間。
- `NUC setting`：固定兩點 NUC enable；開關會立即套用。
- `TDC setting` 提供 Sensor 和 Lens 各自的補償開關與參考溫度，以及共用的更新間隔。
- `AGC setting` 提供 Histogram P1/P99（選項 1）、Weighted Mapping（選項 2）與 Disable all AGC（選項 3）。兩種 AGC 互斥。
- `ISP setting`：Gamma、Horizontal mirror 與 Pseudo color。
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
nuc_correction=1
bpr_correction=1
bpr_threshold=15
ffc_correction=1
ffc_startup_enable=1
shutter_interval_sec=60
shutter_close_wait_ms=200
tdc_sensor_enable=0
tdc_lens_enable=0
tdc_interval_sec=60
tdc_sensor_reference_temperature_c=25.0
tdc_lens_reference_temperature_c=25.0
agc_histogram_p1_p99_enable=0
```

欄位說明：

| Key | 說明 |
|---|---|
| `fps` | ATTO640 及 UVC 幀率，可設 `30` 或 `60`，預設 `30`，開機或重啟 Liveview 時生效。若裝置上的 CFG 寫入無效幀率，會提示並採用 30 FPS |
| `startup_skip_frames` | 每次 Liveview Start／Restart 後先跳過的 frame 數，預設 `30` |
| `nuc_correction` | NUC runtime on/off |
| `bpr_correction` | CPU BPR 即時開關 |
| `bpr_threshold` | BPR calibration threshold，單位為 RAW8 DN，預設 `15` |
| `ffc_correction` | 是否套用 FFC 補償，預設為 `1` |
| `ffc_startup_enable` | 啟動略幀結束後是否先校正一次，預設為 `1`。修改後於下次 Liveview Start／Restart 生效 |
| `shutter_interval_sec` | 週期性 FFC 間隔，單位為秒，預設 `60`。設為 `0` 可關閉週期性 FFC |
| `shutter_close_wait_ms` | 快門關閉後開始 FFC 前的等待時間，預設 `200` ms |
| `tdc_sensor_enable` | Sensor 補償開關，預設 `0`，存檔後於背景更新 |
| `tdc_lens_enable` | Lens 補償開關，預設 `0`，存檔後於背景更新 |
| `tdc_interval_sec` | TDC 更新間隔 |
| `tdc_sensor_reference_temperature_c` | Sensor 參考溫度，預設 25.0°C，範圍 −40.0 至 125.0°C，步進 0.1°C，存檔後在背景更新補償表 |
| `tdc_lens_reference_temperature_c` | Lens 參考溫度，預設 25.0°C，範圍 −40.0 至 125.0°C，步進 0.1°C，存檔後在背景更新補償表 |
| `agc_histogram_p1_p99_enable` | Histogram P1/P99 on/off |
| `agc_histogram_p1_p99_lut_apply_mode` | 0 CPU LUT／1 ISP Tone Curve |
如果檔案不存在，程式會建立預設 CFG。各項設定依選單或 Device Settings 顯示的時機套用。

## BPR／DPC

UART 校正與 Toolkit 均沿用 Novatek 格式的 16,384 byte 壞點表。Liveview 使用 CPU 補點。

固定路徑：

```text
ISP cfg : /mnt/userdata/isp_atto640_0.cfg
DPC bin : /mnt/userdata/thermal_op/dpc_table.bin
```

啟動 Liveview 時，APP 重載 ISP CFG 後關閉硬體 DPC，並於 VideoCapture 和 VideoProc 啟動後再次檢查 IQ 開關。停用失敗時停止啟動，以免重複補點。建議 ISP CFG 的 `[DPC]` 使用 `enable=0`，由 Application CFG 的 `bpr_correction` 控制 CPU 補點。

載表時先排除所有列在表內的壞點。每個壞點優先選左右兩個有效像素，其次選上下或對角。邊界與密集壞點找不到對稱像素時，依曼哈頓距離選最近兩個有效像素。每幀只更新表內座標，取兩個值的平均並四捨五入。缺表、啟動載表失敗、空表或開關關閉時略過補點。

CPU 在取得 VCAP 影格後、TDC 前，以非快取映射直接修補 RAW16，不另複製整幀。一般 Original RAW、NUC 校正與 FFC 取樣使用補點後的輸入。BPR 校正擷取保留未補點影像。可用一般 Snapshot 的 Original RAW 比較開關前後的壞點數值。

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
- `Reload BPR table` 重新讀取壞點表，檢查檔案長度、座標範圍、排序和結尾。驗證成功後替換 CPU 補點座標，失敗則保留目前的表。
- `BPR debug on/off`：控制 DPC library log 與 `/mnt/userdata/` RAW dump。

BPR 開關與 Bright/Dark 校正門檻位於 `CFG Setting -> BPR setting`。

手動 `Bright/Dark BPR calibration` 會先等正在執行的 FFC 完成，再暫停週期性 FFC。校正結束後會按 `shutter_interval_sec` 重新計時。

ATTO640 使用 RAW16 容器存放 12 位元資料。UART 校正會取 bit 11..4 轉成 RAW8 供校正函式庫使用，Liveview 補點保留 RAW16 格式。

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

每份 table 對應 640x480 個 pixel，檔案大小各為 614400 bytes。K 檔使用 UINT16 儲存 Q7 係數（128 代表 1 倍）；載入時驗證每個 K 必須在 1..255，再轉為現有 GFX 所需 UINT8 table。B 檔使用 INT16 的加法 offset，以 UINT16 位元形式儲存。GFX 先以一列 8-bit 乘法設定 Q7 位移，再以 16-bit 乘法處理整張影格，單獨執行 NUC 時依序套用負、正偏移。

串流同時使用 NUC 與有效 FFC 時，若 NUC 負偏移與 FFC 的減法表皆有非零值，GFX 可先套用 NUC 正偏移，接著一次減去兩張減法表的逐點和，最後套用 FFC 加法。NUC 正負偏移在同一像素互斥，兩個減數相加最大為 65535。兩次減法之間的下限飽和等價，最後的加法仍在飽和之後。合併表使用既有緩衝區，初次建立或換表時需一次 GFX 加法，後續每幀少一次全幅讀寫。校正取樣仍使用完整 NUC 輸出。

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
Liveview 啟動時先準備第一張補償表。之後每隔 `tdc_interval_sec`，由低優先權的背景 thread 讀溫並計算新表。計算期間 GFX 繼續使用上一張有效表。新表完成後，RAW worker 在影格間切換。每幀只執行補償表有非零值的 GFX 減法或加法，補償量全零時直接將原 RAW 交給下一級。讀溫或快取同步失敗時沿用原表。

在 Toolkit 的 **Serial Terminal → Device Settings → TDC** 或 UART 的 **TDC setting** 分別調整 Sensor 和 Lens 的參考溫度。當 TDC 啟用時，存檔會立即排程背景重算。影像沿用上一張有效表直到新表完成。`GET tdc status` 顯示補償表的參考溫度及是否等待更新。SoC 各自用實測溫度減去該元件的參考溫度，再和現有係數表計算補償。載入舊 CFG 時，缺少的欄位會先沿用舊共用值，沒有共用值時則使用 25.0°C。

Sensor 與 Lens 的 TDC 預設皆關閉。上傳 Application CFG 後重啟 Liveview 時，SoC 分別讀取 `tdc_sensor_enable` 和 `tdc_lens_enable`。各路以有效的個別設定為優先，缺少有效設定時沿用舊版 `tdc_correction`，若也未提供有效的舊版設定則關閉。開關值只接受 `0` 或 `1`。

同一選單可切換 **Sensor TDC** 和 **Lens TDC**。新的開關狀態於背景更新後在影格間套用，TDC 更新只讀取已啟用元件的溫度。設定變更遇到讀溫或 cache 同步失敗時，先沿用上一張有效表，並在背景重試，兩次排程至少間隔 1 秒。兩路 TDC 都關閉且設定已套用後，RAW worker 跳過 TDC 排程的時鐘讀取與取鎖。

UART 的 TDC 選單提供 **Calibrate TDC (Toolkit)** 操作指引、**Reload TDC tables** 與個別溫度讀取。
Liveview 啟動後，UART 選 `5. Run TDC GFX Diagnostic`，或由 Virtual COM 執行 `GET tdc diagnostic`。
診斷以固定的 25.0°C 參考溫度和 10 組虛擬係數驗證 CPU 漂移與整數補償，再將虛擬 RAW 和校正量送入 TDC 的 GFX 加減流程。
表格並列推算值 `Pred RAW` 和從輸出緩衝區實際讀回的 `GFX RAW`，兩者相等且 CPU 檢查一致時顯示 `PASS`。
Toolkit 的 **Serial Terminal → Sensor & Lens** 也可透過 `GET sensor temperature` 和 `GET lens temperature` 個別讀取溫度。

Virtual COM 只接受 Application Command API 2，指令統一為 GET／SET／EXEC／LIST，直接使用 `weighted_mapping`、`percentile_linear` 等模組。完整指令與 34 項 CFG 設定對照見 [Application Command API 2](docs/application_command_api.md)。CFG、FILE、ACK 與 Framing v1 維持既有格式。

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

RAW worker 管理下次週期校正時間，取得快門鎖後會再次確認排程。等待傳輸或 VideoProc 完成期間若將 `shutter_interval_sec` 改成 `0`，會取消尚未執行的週期校正。改成其他正值則重新計時。啟動校正、手動校正與上游校正表變更所需的更新各自保留。

一般 FFC 直接依行距讀取 4 張 RAW 並累加，平均值捨去小數。Shading 的兩組 32 張平均採四捨五入。只有要求保存 FFC RAW 時才另存每張 Original 與 FFC 輸入。重複設定相同的 Shading 開關會沿用目前補償表，已排定的新表更新仍會執行。

`ffc_shading_enable=0` 為預設。先完成固定兩點 NUC 並開啟 NUC，再將均勻黑體填滿畫面，執行 FFC 選單第 2 項。RAW worker 取得 32 張黑體影像及 32 張快門關閉影像，各自平均後建立補償表。兩組都取自 **TDC／NUC 後、FFC／AGC 前**；期間固定上游校正表。快門每次切換後先清除佇列，再丟棄四張新 frame。完成時會先成功開啟快門，才保存新表；失敗保留原補償表並嘗試恢復開啟快門。

```text
C(x,y) = [Open(x,y) - mean(Open)] - [Shutter(x,y) - mean(Shutter)]
B_base = Shutter(x,y) - mean(Shutter)
B_combined = B_base + C
output = clip_UINT16(input - B_combined)
```

保留未合併的 FFC base，每次都從 base 重建，不重複累加 C。533 使用既有 GFX Minus／Plus 兩步及正負幅值表；若合併超出 signed 16-bit 範圍，整組回退至一般 FFC。開關或模式改變後，下個 FFC frame 更新補償並重設 AGC 歷史。

補償表保存為 `/mnt/userdata/thermal_op/ffc_shading.bin`，包含 32-byte header 與 `640×480` signed 16-bit table，共 `614432 bytes`；header 檢查 NT533 profile、尺寸、NUC Q7、TDC 模式及 checksum。啟動時載入，缺少或不相容時仍可使用一般 FFC。此表屬於 533 目前的校正設定，請在 533 重新校正。更換 NUC／TDC 校正表後也應重新執行此項校正。

可從 Toolkit 的 **File Transfer → FFC Shading (ffc_shading.bin)** 備份及還原。533 驗證表格後保存，新表於運行中的 Liveview 載入，並依既有 FFC Shading 開關及 TDC 條件套用。

Correction 需要 FFC、NUC 開啟，且 TDC 開關與校正時一致；不符合時暫停 shading。CFG 開關保存後於下一個 FFC frame 生效，未保存的新值不會套用。

一般 FFC 仍平均四張；校正平均改用 UINT32 累加，保留校正後 UINT16 範圍。新增的常駐 base 與 correction 各約 600 KiB；32＋32 校正額外使用約 3 MiB 暫存，結束即釋放。一般 FFC base 只在 RAM 更新，僅 shading correction 保存成檔案。

主機回歸：`python tests/test_ffc_shading.py`，涵蓋符號／均值、重複套用、模式限制、儲存失敗／損壞表、實際 worker 的 32＋32 擷取、快門過渡、frame 釋放與失敗回復。未代替目標 SDK build、板端快門與 GFX 驗證。

## VideoProc / ISP

主選單選擇 `8. ISP -> 1. videoproc_isp`，或選擇 `CFG Setting -> 7. ISP setting`：

```text
VideoProc / ISP setting
1. Gamma on/off
2. Horizontal mirror on/off
3. Pseudo color mode
0. Back
```

這組 ISP 設定使用連續編號，編號前不加空白。Gamma 立即套用，Horizontal mirror 需 Liveview Restart，Pseudo color 於下一個顯示 frame 套用。

## 管線同步與 FFC／AGC 管理（NT533）

CPU LUT 模式只建立完整 LUT，不再計算用不到的 ISP Tone Curve。切回 ISP 模式時保留 LUT 時間歷史，但需等到含有匹配曲線的新結果才送出新影格，避免使用 CPU 結果附帶的舊曲線。

ISP 曲線擬合每輪先算好節點上下限，並略過可移動方向無法降低誤差的區段。搜尋從停止門檻起算，並以「梯度平方 ÷ 兩倍曲率」作為區段增益上限，只有可能勝出的區段才做除法；640×480 測試場景每條曲線的雙精度除法減少 72%～99%。節點內插使用固定的二進位倍率，取樣曲線的誤差為零時直接採用該曲線。`python -B tests/test_tone_fit_equivalence.py --benchmark` 以凍結的原始搜尋迴圈比對 527 組完整曲線（含 640×480 場景），並輸出主機耗時。板端 FPS 另以實機量測。

RAW worker 使用兩個最終 RAWALL 輸入 buffer 交替送入 VideoProc。上一張由 RAWALL 讀取時，下一張可在另一個 buffer 完成校正、AGC 與輸入縮放；送出下一張前才等待上一張完成。RAWALL 同時最多一張已提交，沒有增加 SDK queue depth。只登記當前已提交影格的 timestamp。timestamp 為 0 時以非零 count 配對，兩者都為 0 的影格不提交。500 ms 內無法確認完成即停止 pipeline，pending buffer 保留至 VideoProc 成功停止後才清除及釋放。Stop 會喚醒等待並 join worker；AGC 模式切換及 FFC／手動校正先等待前張完成。額外的 RAW16 block 在 640×480 時有效影像為 614400 bytes。

讀取 Tone Curve 與寫入 ISP 曲線、更新曲線版本及切換 AGC 模式共用同一把鎖，讀回的曲線與版本可相互對應。Histogram 與 Weighted 失敗時丟棄當張。RAWALL 前張完成後，先恢復 baseline ISP tone，成功才將 runtime AGC 設為 Off；CFG 不變。若 tone 恢復失敗，保留原 AGC 模式，下一張重試。UVC 只宣告實際可提供的 MJPEG 格式，不再宣告 H.264。

VCAP／RAWALL frame 使用 `Pipeline/frame_lease.h` 保存持有狀態；釋放失敗保留原 descriptor，停止後再重試。UVC 使用兩個 2 MiB 傳輸 buffer。Encoder worker 複製後即可釋放 bitstream，USB worker 依序提交並等待完成。兩個 buffer 都在使用時跳過新到的預覽影格。USB 等待失敗時保留正在傳輸的 buffer 至 UVAC 關閉。Stop 先 join CDC、encoder 與 USB worker，再關閉 USB、釋放記憶體。清理尚未成功時，Start／Restart 會要求先重試 Stop。

PC 沒有開啟 UVC 預覽時，顯示執行緒仍會核對 VideoProc 完成訊號、歸還 YUV 及回收已送入編碼器的 JPEG。新影格略過鏡像、偽彩及 JPEG 編碼。RAW、校正、Virtual COM 和錄影可持續運作。

開啟預覽時，每個影格在鏡像處理前記下目前的 UVC session。JPEG 完成時核對 timestamp，複製和交付 USB 時核對 session。關閉再重開預覽會丟棄尚未交付的舊影格。每次最多一張 YUV 送入 JPEG，等待上限為 500 ms。逾時會停止管線並保留 YUV／VPE output，直到編碼器成功停止。實際 USB 重連、JPEG timestamp 和 FPS 仍需上板驗證。

共用記憶體池配置 21 個 RAW block 與 8 個 YUV block。RAW 配置包含 14 個熱影像處理緩衝區、2 個 RAWALL 輸入位置，並依 SDK 平行擷取範例為 VCAP 預留 `2 + VCAP_OUTPUT_DEPTH` 個 block。輸出佇列深度為 3，因此 VCAP 預留 5 個 block。YUV 配置包含 2 個鏡像輸出位置，避免初始化早於讀取 CFG 時配置不足。

停止時依序釋放資源。若模組、ISP、記憶體池或 HDAL common 釋放失敗，UART 會提示重試 Stop，並保留尚未完成的步驟。後續重試會略過已釋放的資源。

開啟水平鏡像後，SoC 交替使用兩個 VPE 輸出緩衝區。VPE 可以在上一張 JPEG 編碼時準備下一張，同時最多一張 YUV 已送 JPEG。每個緩衝區在對應 JPEG 完成後才重用。Liveview Stop 先停編碼器，再關閉 VPE 並歸還緩衝區。

AGC、快照與錄影共用固定 RAW block 的既有映射。CPU 讀取硬體寫入的校正結果前執行 FROM_DEVICE cache 同步。CPU 寫好 VideoProc 輸入後執行 TO_DEVICE 同步。VCAP RAW 由持有該影格的 RAW worker 暫時映射。偽彩模式下，連續或共用頁面的 Y 與 UV 平面合併映射及快取同步，分離的平面分別處理。

NUC 成功載入 K/B 後增加校正版本。TDC 在第一次建出有效補償表、或後續補償 DN 改變時增加版本。補償值相同時沿用原表。上傳停用元件的 TDC 表只更新係數。上游的有效補償狀態或版本改變後，舊的一般 FFC reference 失效。FFC 開啟時由 RAW worker 重新取得 shutter reference，Histogram／Weighted 的歷史也同步重設。Shading C 與一般 FFC reference 是不同的表，更換 NUC／TDC 校正資料後仍應重新做黑體／快門 shading 校正。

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
6. LUT Apply Mode
0. Back
```

`agc_histogram_p1_p99_percentile_low` 預設為 `1`，`agc_histogram_p1_p99_percentile_high` 預設為 `99`，兩者需符合 `0 <= low < high <= 100`。`agc_histogram_p1_p99_minimum_span_dn` 的範圍為 0～4095 RAW12 DN，預設 `0` 使用線性拉伸。有設定 Minimum Span 時，低對比場景會限制拉伸倍率，並使用平滑亮度參考。曲線參數保存後於下一版 LUT 完成時套用，整份 CFG 載入時會一起驗證高低百分位。

Histogram 的映射範圍為 RAW12。校正後 UINT16 輸入大於 4095 時，先飽和至 4095 再統計及映射。背景執行緒生成 4096 項 LUT，影像流程持續套用最近完成的 LUT。CPU LUT 沿用整數截斷，ISP Tone Curve 以硬體節點近似同一條曲線。AGC output RAW 使用完整的 RAW12 LUT，Corrected RAW 保留 AGC 前的 UINT16 值。

`agc_histogram_p1_p99_lut_apply_mode` 預設 `0`（CPU LUT），`1` 為 ISP Tone Curve。可由 UART 選單、CFG 或 Toolkit 的 Device Settings → Percentile Linear 設定，線上變更時延續當前的直方圖歷史。P1/P99 時間平滑按 LUT 更新計算。

新增主機回歸：

```text
python tests/test_raw_completion.py
python tests/test_raw_capture_pipeline.py
python tests/test_raw_stop_cleanup.py
python tests/test_pipeline_initialization.py
python tests/test_atto640_modes.py --sdk <SDK_ROOT>
python tests/test_thermal_buffers.py
python tests/test_bpr_reload.py
python tests/test_pseudo_color.py
python tests/test_virtual_com_capture.py
python tests/test_uvc_format.py
python tests/test_uvc_failure_cleanup.py
python tests/test_uvc_jpeg_completion.py
python tests/test_ffc_shading.py
python tests/test_histogram_controls.py
python tests/test_app_config.py
python tests/test_tdc_generation.py
```

涵蓋實際同步／控制函式、失敗清理、AGC 切換與 ISP 更新失敗、FFC 上游版本與啟動／週期行為、獨立 Histogram 數值、CFG 保存與 TDC 正負 correction 版本。目標 SDK build、RAWALL timestamp／count 傳遞、USB 拔插、快門與實際 FPS 仍需板端驗證。

## Weighted Mapping AGC（NT533 RAW12）

ATTO640 的 60 FPS 畫質測試設定在 [Config/WeightedMapping](Config/WeightedMapping/)。這組完整 CFG 需透過 Toolkit File Transfer 分別上傳，收到 Saved 後執行 Liveview Restart。編譯韌體不會自動套用。

| 檔案 | 用途 |
|---|---|
| [tiffany_thermal.cfg](Config/WeightedMapping/tiffany_thermal.cfg) | Application CFG。啟用 Weighted Mapping 與 ISP Tone Curve，Clip Limit 1.2、Adaptive Gain 1.4～5.0、LUT Redistribution 開啟。保留 60 FPS、鏡像、BPR、NUC、FFC、啟動 FFC 與兩路 TDC 關閉。 |
| [isp_atto640_0.cfg](Config/WeightedMapping/isp_atto640_0.cfg) | ISP CFG。Gamma 0.7 採 input^(1/0.7)。LCE 中間亮度權重最高 24。Edge 48/48，thin_freq=12、robust_freq=1、平坦區門檻 24/80、str_flat=0、明確邊緣權重 str_edge=112。2DNR 的 filter_lut_b 恢復原曲線以減輕空間濾波，3DNR tnr_str=240,72,20。保留 Post Sharpen 2 的平坦區保護。 |

另提供 [Gamma 0.5](Config/WeightedMapping/isp_atto640_original_gamma_0_5.cfg) 與 [Gamma 1.5](Config/WeightedMapping/isp_atto640_original_gamma_1_5.cfg) 兩份完整 ISP CFG。兩份皆以 2026-12-14 16:41:16 下載的裝置原始設定為基準，只替換 `[GAMMA]` 的 129 點 `manual_lut`，公式為 `round(1023 × (i/128)^(1/Gamma))`。上傳任一份都會覆蓋裝置目前的 ISP 設定。

SoC 初始化同時在 VideoProc 的 ctrl_max.func 與 CTRL.func 設定 HD_VIDEOPROC_FUNC_3DNR，並以 HD_VIDEOPROC_0_OUT_0 為時間降噪參考。此變更需重建與部署 APP。ISP CFG 的開關仍控制 ISP 參數，實際作用、記憶體需求、移動拖影及 60 FPS 穩定性需上板確認。Post Sharpen 2 位於 H.26x 編碼端，MJPEG 預覽主要使用 Edge。匹配 SDK 不解析 NR_M 的 filter_lut 與 filter_blend_w，故本版僅調整有效的 filter_lut_b。

另提供畫質處理全關對照版 [isp_atto640_all_off.cfg](Config/WeightedMapping/isp_atto640_all_off.cfg)，所有 enable 與 *_enable 均設為 0。請搭配 [tiffany_thermal_agc_off.cfg](Config/WeightedMapping/tiffany_thermal_agc_off.cfg) 關閉執行時 AGC，避免 Tone Curve 被重新套用。BPR、NUC、FFC 校正仍保留，CFA 模式與 CST 格式轉換沿用原設定。

這兩份檔案以 ATTO640 裝置下載的 CFG 為基準。上傳會替換整份設定，請先保存裝置現有兩份 CFG。建議先單獨套用 Application CFG，再加入 ISP CFG，比較相同場景下的天空顆粒、屋頂細線、窗框光暈及移動拖影。需要回復時上傳保存的 CFG 並重新啟動 Liveview。

`7. AGC -> 2. Weighted Mapping` 顯示 runtime 狀態；參數由 `2. CFG Setting -> 6. AGC setting -> 2. Weighted Mapping` 設定：

```text
1. Weighted Mapping on/off
2. Clip Limit
3. Gain Limit High
4. Gain Limit Low
5. Gain Limit High Span
6. LUT Apply Mode
7. Gray Distribution (0=Weighted, 1=HE)
8. Adaptive Gain
9. Adaptive Gain Min
10. Adaptive Gain Max
11. LUT Redistribution
0. Back
```

| CFG key | 預設 | 範圍／用途 |
|---|---:|---|
| `agc_weighted_enable` | 0 | 與 Histogram 互斥；啟用其中一種會清除另一種的 CFG enable |
| `agc_weighted_clip_limit` | 2.0 | 0 關閉 clipping，或 0.1～100.0；一位小數 |
| `agc_weighted_gain_limit` | 1.0 | Adaptive 關閉時的 High，單位 Gray／RAW12 DN，步進 0.1。0 關閉 Gain Limit |
| `agc_weighted_gain_limit_low` | 0.0 | Low，單位 Gray／RAW12 DN，步進 0.1 |
| `agc_weighted_gain_limit_high_span_dn` | 0 | 0 固定使用 High；1～4095 為達到 High 的 P99-P1 span，單位 RAW12 DN |
| `agc_weighted_adaptive_gain_enable` | 1 | 0 使用原 High／Low／Span，1 依直方圖密度調整 |
| `agc_weighted_adaptive_gain_min` | 1.4 | 0～255 Gray/DN，步進 0.1，Min ≤ Max |
| `agc_weighted_adaptive_gain_max` | 5.0 | 0～255 Gray/DN，步進 0.1 |
| `agc_weighted_lut_redistribution_enable` | 1 | 0 關、1 開，只在 Adaptive 生效 |
| `agc_weighted_cdf_mode` | 0 | 灰階分配，0 為 Weighted，1 為 HE |
| `agc_weighted_lut_apply_mode` | 1 | 0 為 CPU LUT，1 為 ISP Tone Curve |

在 Toolkit 的 Device Settings → Weighted Mapping → Gray Distribution 或 UART 的 CFG Setting → AGC setting → Weighted Mapping → 7 切換。Serial Terminal 可送出 `SET weighted_mapping cdf_mode 1`，改回 Weighted 用 `SET weighted_mapping cdf_mode 0`。需啟用 Weighted Mapping 才會套用。

**RAW12 全域映射採用 4096 個 bin，每個 DN 對應一個 bin。** 每列的偶數與奇數欄分別累計到兩份直方圖，再逐 DN 相加。合併後的原始計數保留給百分位、動態 Gain Limit 與 ISP 擬合使用。裁切和重新分配使用另一份暫存空間。

Clip Limit 設為 0 時直接使用原始計數。啟用時，令 N 為總像素數、U 為裁切前 4096 個 bin 中的非空數量。上限為 `min(N, max(1, round(N × Clip Limit / U)))`，恰好一半時取最近偶數。超額計數只分配給原本非空且未達上限的 bin，容量不足時捨棄剩餘計數。

令 H 為處理後的直方圖。Weighted 逐 DN 累加相鄰權重 `H[i]+H[i+1]`，HE 使用 `(CDF[i]-CDF_min)/(總數-CDF_min)`。兩者直接建立 4096 點 RAW12 LUT，保留相鄰 DN 的個別分布。若只有一個非空 bin，初始 LUT 全為 0。其餘場景的最低與最高非空 DN 分別映射至 0 和 4095，範圍外沿用端點值。

首筆直接使用本次曲線，後續每次更新取前次平滑曲線的 90% 和新曲線的 10%，再套用 Gain Limit。切換灰階分配方式時會重設平滑歷史，等新 LUT 完成後套用。

### Adaptive Gain Limit 與 LUT 灰階差重新分配

Weighted Mapping 啟用時，內建參數預設採用 Adaptive 和 LUT Redistribution，Weighted Mapping 的總開關仍預設關閉。舊 CFG 若沒有新鍵，冷啟動會採用新預設值。若要保留原本的 High／Low／High Span 行為，請明確設定 `agc_weighted_adaptive_gain_enable=0`。獨立的 Histogram P1/P99 Linear 沿用原算法。

1. 以裁切前的原始直方圖 H 計算 `Havg=N/U`。Hs 是 i 前後各 2 個 bin 的平均值，陣列邊界只計有效的 3 或 4 個 bin。空 bin 在視窗內也算一個樣本。兩份直方圖逐 DN 合併後，原始 H 維持不變，另一份空間依序用於裁切計數及每個 DN 的增益上限。每幀只統計一次影像。
2. 沿用目前由兩端各累計 `max(1, floor(N/100))` 個像素得到的 P1、P99。第 i 個灰階差涵蓋 i−1 到 i，僅在 `P1 < i ≤ P99` 使用 `D=clamp(Hs/Havg,0,1)` 與 `G=Min+(Max−Min)×(1−D)`。其餘使用 Min。兩個百分位相同時，沒有可分配的區間。
3. 先做 LUT 時間平滑，保存限制前的 Q8 曲線。將 G 乘上 `4095×256/255`，取最近偶數捨入至 RAW12 Q8。對每個差值取 `L=min(OriginalStep,G)`，全曲線被限制的總量為 `E=Σ(OriginalStep−L)`。Adaptive 不疊加 High、Low 或 High Span。
4. 選擇 LUT Redistribution 時，計算有效區間內的 `C=G−L`，包含空 bin。令 `R=min(E,ΣC)`。若 R 大於零，逐 DN 分配 `R×C/ΣC`，以 64 位整數保留除法餘數至下一步。分配總量恰為 R，Q8 差值不超過 G。從黑點累加後才取整至 RAW12，沒有末端 MinMax 拉伸。這個選項不控制 Histogram 裁切後的計數重新分配。
5. Adaptive 的 81 點 ISP 曲線依 `x=offset+X/(1<<shift)` 將節點還原至 RAW DN。每段按重疊長度積分各 DN 的 Q8 上限。由於段內只有一個斜率，再以段內最小斜率乘區間寬度限制灰階差，取較小者並向下取整。兩種取樣倍率、擬合過程及最後取整的節點都遵守此限制。對含離群值的場景，若 P1～P99 能用更高展開倍率，另試這組候選。以全直方圖及 P1/P99 權重比較，只有成本較低時才採用。超出候選範圍的極端值可能落在同一端點，失去尾端細節。

在 Toolkit 的 **Device Settings → Weighted Mapping** 設定，或在 Serial Terminal 逐行輸入以下指令。使用新版設定清單時需同步更新 Toolkit。變更演算法參數會重設 LUT 平滑歷史，僅切換 CPU／ISP 套用路徑則保留歷史。

```text
SET weighted_mapping adaptive_gain_min 1.4
SET weighted_mapping adaptive_gain_max 5.0
SET weighted_mapping adaptive_gain_enable 1
SET weighted_mapping lut_redistribution_enable 1
GET weighted_mapping adaptive_gain_enable
GET weighted_mapping adaptive_gain_min
GET weighted_mapping adaptive_gain_max
GET weighted_mapping lut_redistribution_enable
```

單獨測試 Adaptive 可將 `lut_redistribution_enable` 設為 0。回到固定 1.4 時，將 `gain_limit_high_span_dn` 設為 0、`gain_limit` 設為 1.4，再關閉 `adaptive_gain_enable`。若停用 Adaptive 且 High Span 非零，則依原始 P99−P1 跨度從 Low 線性插值至 High。Gamma 走獨立 ISP 路徑。

[主機比較與限制](docs/validation/adaptive_gain.md) 包含 Weighted 和 HE 的七種合成場景及逐幀數據。

Weighted Mapping 與 Percentile Linear 每張處理影格都會嘗試提交 RAW12 LUT 計算。背景空閒時提交當前影格，忙碌時沿用最近完成的 LUT。ISP 模式在影格邊界成對切換 Tone Curve 和對應的 RAW 展開範圍。首次啟用時等到第一份可用結果才輸出 AGC 影格。校正或 LUT 演算法參數變更時，沿用目前的 LUT 到新結果可用。載入舊 CFG 時會略過已移除的兩個更新間隔欄位。

選擇 CPU LUT 時，背景執行緒將 4096 個 LUT 值預先乘以 16。每幀查表後直接寫入 RAWALL buffer；需要截圖或錄影時，同一次讀取輸入即寫出 RAW12 AGC output 與 ×16 RAWALL 輸入，不再重複整張查表。一般預覽時，LUT 背景執行緒直接讀取已完成的 TDC、NUC 或 FFC 固定緩衝區。RAW worker 同步交換這個緩衝區和上一個已讀完的工作緩衝區，避免每次提交時複製 614400 bytes。首次等待 LUT、切換模式或重設歷史都會保留正在讀取的影格。使用暫時映射的 VCAP 或預留 RAW 匯出時，仍複製一份供背景使用。

選擇 ISP Tone Curve 時，Histogram P1/P99 與 Weighted Mapping 共用動態 RAW 輸入展開。背景執行緒依當次直方圖完整範圍選擇偏移與 2 的次方倍率，預留範圍變動空間，並比較該倍率及其一半倍率的擬合誤差。令 `u=clamp((RAW12-offset)*gain,0,4095)`，硬體節點 X 的目標值來自 `CPU_LUT(offset+X/gain)`，小數位置使用線性插值。每幀以 `u*16` 寫入 RAWALL，×16 為固定格式倍率。全範圍或常數輸入可維持 offset=0、gain=1。

背景執行緒在展開座標上以直方圖加權擬合左側 65 點及右側 17 點，並為 P1／P99 黑白端各增加相當於 25% 圖素數的擬合權重。節點以受約束區塊最佳化維持單調性、0～4095 輸出範圍及原始 RAW DN 定義的 Gain Limit。偏移、倍率與曲線作為同一份 LUT 結果發布，RAW worker 等上一張完成後才寫曲線與提交下一張。ARM NEON 可用時一次處理 8 個像素，不增加整張影像搬移或逐像素 CPU LUT 查表。Gamma 控制流程維持原樣。背景結果沿用期間，超出展開範圍的像素會飽和至曲線端點。

VideoProc 改用 `HD_VIDEOPROC_PIPE_RAWCAP`，啟動時印出 `VideoProc pipe: RAWCAP (per-frame synchronous IQ)`。對應 SDK 的 RAWALL 在 `ISP_EVENT_IPP_CFGEND` 排程 `ISP_TRIG_IQ_IPP` 背景工作，API 設定成功不代表下一張已使用新曲線；RAWCAP 的 capture flow 在 `ISP_EVENT_IPP_CFGSTART_IMM` 直接執行 `ISP_TRIG_IQ_IPP_IMM`。此變更用來避免新 RAW 展開配上舊曲線，適用整個 VideoProc session，包含 CPU LUT 與 AGC Off，不在線上切換 pipe。若 RAWCAP 設定失敗，初始化直接回報錯誤，不退回非同步 RAWALL。SDK 事件分支與同步呼叫已有來源及主機測試驗證，板端閃動、對比、實際 FPS 與 capture quality 對其他 ISP 階段的影響仍需更新韌體後確認。

Gain Limit 從黑點開始逐 DN 累加受限的灰階差，結果直接供 CPU 查表與 ISP 擬合使用。若場景僅跨 15 DN，且 Gain Limit 固定為 5 Gray/DN，首次建表時輸出範圍最多約 0～75 Gray，畫面可能偏暗。

在 Toolkit 的 Device Settings → Weighted Mapping → LUT Apply Mode 可切換套用路徑。變更保存至 CFG，並在下一張執行 Weighted Mapping 的影格生效，LUT 歷史會延續。RAW worker 等上張 RAWALL 完成後，才寫入新曲線或切到 CPU 路徑。

在 Serial Terminal 輸入 `GET liveview tone_curve`，或在 UART 使用 **Liveview → 7. Read current Tone Curve**，可透過 ISP API 讀回目前開關、模式、Y/V 混合值及左 65／右 17 組手動節點，並顯示 APP 最近成功提交結果的偏移 `normalization_offset_dn` 與倍率 `normalization_gain`。表格的 X 為展開後、乘以 16 前的 normalized RAW12 座標，Y 為 0～4095。回覆會標示手動曲線是否啟用，詳細欄位與讀回限制見 [Tone Curve 讀回](docs/application_command_api.md#tone-curve-讀回)。

LUT 算法參數修改會保存至 CFG，新一輪背景計算會使用新值並重設歷史。Histogram／Weighted／Off 可於 RAW frame 邊界切換，並同步 ISP Tone Curve 和清除演算法歷史。切換 AGC 時若 ISP 更新失敗，會保留原 runtime 模式。Weighted Mapping 預設關閉，可由選單或 CFG 啟用。`AGC output RAW` 截圖及錄影使用 CPU 完整 LUT 產生 RAW12。Corrected RAW 位於 AGC 之前。校正或快門操作會重設 Weighted 的 LUT 歷史。

用 `python tests/test_weighted_mapping.py` 逐點驗證 Weighted 與 HE 的 4096 點 LUT，用 `python tests/test_removed_features.py` 驗證 CFG 與 AGC 互斥。實際影像和 FPS 需用目標 SDK 建置並上板確認。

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
| `/mnt/userdata/thermal_op/dpc_table.bin` | BPR/DPC table | Toolkit 上傳完成後更新 CPU 補點座標。Liveview 啟動、NUC 校正開始或手動 Reload BPR table 時也會載入 |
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
- NUC 與 FFC 的校正順序維持不變，符合條件時共用一次 GFX 減法。用 `combined_reused` 確認本次量測實際節省的次數。
- BPR 的 `dpc_table.bin` 提供 CPU 補點座標；NUC/FFC table 屬於 thermal RAW 校正，三者用途不同。
- FFC 使用 GFX 的 `MINUS_SHF`、`PLUS_SHF`，需在實機確認 signed offset 與飽和值。
- 命令列 `?` help 的參數順序目前和 source 實際解析順序不一致。
- `hd_gfx_init()`／`hd_gfx_uninit()` 已納入 liveview start/stop；shutter GPIO fd 目前仍沒有公開的 deinit/close 流程。
## USB Virtual COM 控制與 RAW 傳輸

- `Driver/CDC/cdc.c/.h`：CDC class、DMA/cache、RX worker 與序列化 TX；Stop 先 abort/join RX 並等待 TX，再關閉 USB。
- `Pipeline/command/command.c/.h` 使用 CRLF 分行，每行最多 1024 bytes。一般文字 echo 由 Virtual COM 回覆。
- `Pipeline/command/vcom_protocol.c/.h`：獨立的長度、CRC32 與封包編碼。
- `Pipeline/command/virtual_com.c/.h`：應用程式生命週期的命令 worker，透過既有 CFG／Liveview API 執行操作；獨立於 CDC RX，因此重啟不會讓 RX join 自己。
- `Pipeline/liveview.c`：在 frame 仍有效時複製 RAW，背景傳送，等待 PC 存檔 ACK。
- CDC 與 UVC 同時開啟。Liveview Restart 會讓 COM 重新列舉，須在 PC 重新連線。

Toolkit Serial Terminal 會自動 `HELLO`、`LIST system settings`、`GET system status`。韌體回報 34 個 CFG 設定的群組、範圍、保存值與套用方式，另提供 Gamma／快門兩項 runtime 設定。Gamma 以 `SET gamma enable 0|1` 控制當前狀態。NUC 兩點校正可從 Toolkit 的 **Calibrate NUC (Two-Point)** 操作，PC 端 BPR 與 TDC 校正可用 **Calibrate BPR** 和 **Calibrate TDC**。UART 提供 Bright/Dark BPR、TDC 操作指引、重載與讀溫。

Toolkit **File Transfer** 支援原樣上傳 Application CFG 與 ISP CFG，目的地對應上表。韌體校驗完整檔案後替換並保留上一版 `.bak`。收到 Saved 後執行 Liveview Restart 套用。

指令、設定清單、RAW 格式與測試方式：[docs/virtual_com_protocol.md](docs/virtual_com_protocol.md)。主機檢查不代表完成 SDK build、USB 列舉或板端傳輸驗證。

"# Novatek_539_Thermal_Camera" 
