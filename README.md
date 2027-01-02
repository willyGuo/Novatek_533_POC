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

[架構與修改指南](docs/architecture.md) 說明影格流向、資源歸還與設定更新。APP 編譯清單見 `Makefile` 的 `SRC`，Sensor 驅動由 SDK 另行建置。

```text
Novatek_533_POC/
├─ main.c、app.c                  程式入口與服務啟停
├─ Config/                        設定檔讀寫、預設值、驗證與套用
│  └─ Profiles/                   預設範本與 WeightedMapping 測試組合
├─ Control/
│  ├─ Menu/                       UART 主選單、Liveview、Sensor、CFG 與 ISP 選單
│  ├─ API/                        指令對照、Liveview 狀態與硬體操作
│  ├─ VirtualCOM/                 指令分流、封包、JSON 回覆與 CFG 上傳
│  └─ FirmwareUpdate/             DFU 更新
├─ Correction/                    BPR、NUC、FFC 與 TDC 校正
├─ Enhancement/
│  ├─ AGC/                        Histogram、Weighted Mapping、LUT 更新與曲線擬合
│  ├─ Gamma/                      ISP Gamma 設定與 LUT 載入
│  ├─ Noise/                      預覽降噪與雙核心分工
│  │  ├─ Temporal_NR/             Temporal_NR 與歷史影格
│  │  └─ Spatial_NR/              Spatial NR 與 NEON 核心
│  └─ Preview/                    將校正影像打包為預覽輸入，整合兩種降噪
├─ Device/
│  ├─ CPLD/                       MIPI DSI 轉 CSI 的 CPLD Reset 控制
│  ├─ Sensor/ATTO640/             Sensor 暫存器讀寫
│  ├─ SensorTemp/                 VTEMP_D 樣本篩選、平均與溫度換算
│  └─ Shutter/                    快門控制、重試與狀態
├─ Driver/                        GPIO、I2C、CDC 與 Sensor/ATTO640 核心驅動原始碼
├─ ISP/                           VPE 鏡像與偽彩
├─ Pipeline/
│  ├─ liveview.c                  啟停、執行緒與異常清理
│  ├─ Input/                      VCAP 取幀、648 欄輸入與 640 欄有效影像
│  ├─ Buffer/                     記憶體池、RAW 映射、影格取得、歸還與同步
│  ├─ Processing/                 RAW 處理、顯示流程與 Tone Curve 套用
│  ├─ Calibration/                校正排程、快門時序與校正取樣
│  ├─ Export/                     快照、連續錄影與共用 RAW 傳輸
│  ├─ Diagnostics/                各階段耗時取樣
│  └─ Output/                     output_route.c、UVC/ 與 DSI/
└─ tests/                         unit、integration 與 mocks
```

## Build

將目錄放在 Novatek SDK 的 HDAL samples 下，例如：

```sh
cd ~/ns02302_linux_sdk/code/hdal/samples/Tiffany_thermal
make clean
make all
```

`Pipeline/liveview.c` 管理 ISP 啟停，並呼叫 `Correction/BPR/bpr.c` 停用硬體 DPC。

目前 Windows checkout 沒有 SDK `make` 環境，最終編譯與上板測試需在 Novatek SDK Linux 環境執行。

## 執行

手動執行並使用文字選單：

```sh
/usr/bin/Tiffany_thermal_533
```

目前固定 ATTO640、648×480 接收、640×480 影像輸出、pipeline ID 0，不接受 sensor 數字參數。FPS 與略過張數由 `/mnt/userdata/tiffany_thermal.cfg` 載入。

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
       -> cpld_init() 取得 L_GPIO(3) 並輸出 Low
       -> liveview_init()
       -> liveview_start()
            -> 同步初始化 HDAL / ISP / thermal buffer
            -> 啟動 VCAP / VideoProc / UVC，依設定啟動 DSI
            -> 建立 display_pipeline_thread 和 raw_pipeline_thread
            -> 返回 menu thread
  -> app_run()
       -> 顯示 Thermal menu
  -> app_deinit()
       -> 停止 Liveview，取消 CPLD 計時
       -> cpld_deinit() 拉回 Low 後釋放 L_GPIO(3)
       -> 釋放 runtime 資源
```

`Pipeline/liveview.c` 在啟停時協調下列資源，取幀與釋放細節由 `Pipeline/Input` 和 `Pipeline/Buffer` 負責。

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
9. Lynred Sensor (GSK, GFID, TINT, CINT)
q. Quit
```

在選單的 `>>` 提示按 Enter 會重畫目前選單。輸入非法字串時會顯示 `Invalid option` 並留在原選單。輸入 `0` 或 `q` 返回上一層，最外層輸入 `q` 結束程式。

各設定選單會更新 `/mnt/userdata/tiffany_thermal.cfg`，並在存檔後顯示各項設定的套用時機。

## Liveview

### UVC 與 MIPI DSI TX

請先更新 Toolkit 和板上的 APP。舊 CFG 缺少 `output_route` 時使用 UVC Only，已停用的舊鍵 `output_mode` 仍然忽略。

在 Toolkit 的 **Serial Terminal → Device Settings**，將 **Group** 設為 **Liveview**，**Setting** 選 **Video Output**，選好 **Choice** 後按 **Write**。UART 可從 **CFG Setting → Liveview setting → 4. Video output** 操作。兩者使用相同設定。Liveview 運行中切換輸出不用重開機或重啟串流，停止時保存的設定會在下次啟動使用。

| `output_route` | 模式 | 電腦 UVC 預覽 | LCD0 |
|---|---|---|---|
| 0 | UVC Only（預設） | 主機開啟預覽時送 MJPEG | 關閉 |
| 1 | MIPI DSI Only | 暫停送出新影格 | 持續輸出 |
| 2 | UVC + MIPI DSI | 主機開啟預覽時送 MJPEG | 持續輸出 |

NT533 用 `L_GPIO(3)` 控制 CPLD Reset。預設 **Auto** 在 DSI 成功提交第一幀後等 100 ms 拉 High。**Force LOW** 持續重置，**Force HIGH** 立即解除重置。手動模式在 UVC Only、Liveview 停止或重啟後仍有效，直到切回 Auto 或 APP 重新啟動。詳見 [CPLD Reset 時序](docs/mipi_raw.md#cpld-reset-時序)。

三種模式均保留 USB 列舉、Virtual COM、校正和 RAW 傳輸。切到 DSI Only 時，電腦的 UVC 播放器可能停在最後一幀或因逾時關閉預覽。切回 UVC 後若播放器已結束串流，重新開啟預覽即可。`fps` 和鏡像設定仍依原規則重啟 Liveview 後生效。

**一般影像與測試圖**　兩路共用同一張 640×480 NV12。Normal Video 先完成選用的鏡像和偽彩。Test Pattern 使用所選的灰階圖樣。兩者都從第 1 列開始送影像，沒有資訊列。

| 輸出 | 影像處理 | 接收端格式 |
|---|---|---|
| UVC | 原尺寸送 JPEG 編碼 | 640×480 MJPEG |
| MIPI DSI | 每對先送黑色再送原像素。灰階直接寫入黑色，偽彩使用 FB0 遮罩 | 1280×480 RGB888 |

一般影像與測試圖的接收端要取每對的**第二個像素**。以 1 開始編號，位置 1、3、5… 的三個分量都應為零，位置 2、4、6… 依序是 P1、P2、P3…。480 列都採用相同排列。

```text
位置       1            2            3            4        …      1279           1280
RGB   [ 00 00 00 ] [ R1 G1 B1 ] [ 00 00 00 ] [ R2 G2 B2 ] … [ 00 00 00 ] [ R640 G640 B640 ]
```

MIPI 一般灰階（`pseudo_color_mode=0`）與測試圖只讀取來源的 Y 平面，輸出依序寫成 `0 Y1 0 Y2 … 0 Y640`。每次取得新的 NV12 輸出緩衝區都將 UV 填為 128。相同測試圖沿用已準備好的影格。

偽彩模式 1～3 保留 `Y1 Y1 Y2 Y2` 和成對展開的 UV。相鄰像素共用色度，LCD0 透過 FB0 的 ARGB4444 遮罩蓋黑每對的第一個像素。切回灰階、測試圖或 RAW 時關閉遮罩，LCD0 持續運作。

雙輸出時，若板子有獨立供電，拔除 USB 或電腦關閉預覽後 MIPI 會繼續送圖。重新接上 USB 並開啟 UVC 預覽後，韌體等 SDK 確認舊傳輸已結束，再送新的影格。

**雙輸出 60 FPS 量測**

Windows 上關閉佔用相機與 Virtual COM 的程式，連接單台 533。確認目前為雙輸出、一般影像、60 FPS，且沒有錄影或校正作業，再執行 `python -B tools/measure_dual_fps.py --seconds 300`。若 Toolkit 不在同一專案的 `08_Tool`，以 `--toolkit` 指定其根目錄。工具會建立新的 COM 工作階段，記錄接收時間、板端狀態及統計，不保存影像、不改 CFG。

比較兩版時保持同一場景、快門週期與影像設定。UVC 採電腦解碼後取得的影格。DSI 採板端成功提交數，另列拒絕與重啟次數。接收端實收率仍須在接收板量測。整段平均包含自動 FFC 停頓，另列排除有板端校正紀錄之停頓的結果。使用 `--poll 0` 時只讀取首尾狀態，無法將中途停頓歸因於 FFC。

**板端條件**　請用 `Driver/Display/` 的 `panel.c` 和 `dispdev_ifdsi.c` 重建 `disp_ifdsi_lcd1_nt35510.ko`，搭配新版 APP 部署。開機腳本 `Driver/S10_SysInit2` 已列入面板模組及 `nvt_fb.ko`。所有 MIPI 來源都需要新版面板回報 `full_range=Y`，偽彩影像另需可用的 FB0。詳見[板端整合](docs/mipi_raw.md#板端整合)。

**上板檢查**

1. 先讀 `GET liveview output_route` 及 `GET liveview mipi_source`，記錄原設定並選 Normal Video。按 **Read** 或送 `GET liveview status` 核對目前輸出。
2. 送 `SET liveview output_route 2`，開啟 UVC，確認 MIPI 偶數位置還原出的熱影像和 UVC 方向、偽彩一致。切換 Test Pattern 5，依[板端驗收](docs/mipi_raw.md#板端驗收)逐列檢查零值與灰階斜坡。切回 Normal Video，關閉電腦預覽，確認面板仍更新。
3. 切到 `1`，確認只有面板收到新影像，Virtual COM 仍能回應。切回 `0` 檢查 UVC。分別測試 30／60 FPS、鏡像、FFC、重啟後的保存值及連續切換，測完恢復原設定。
4. 用 `GET liveview status` 核對 `output_route_active`，間隔幾秒再讀一次。確認 `dsi_submitted` 持續增加，並在接收端確認畫面有更新。`dsi_dropped` 記錄失敗次數，其中 `dsi_overruns` 是送幀時佇列已滿（`-55`）的次數。`dsi_error` 是最近的 DSI 操作結果。
5. 偶發佇列滿只略過當幀。連續滿 2 秒會在背景重啟 LCD0，成功重啟時 `dsi_restarts` 加 1。若啟動或復原失敗，或其他準備、提交錯誤連續發生 30 次，系統退回 UVC 並保留 CFG。排除原因後再按 **Write** 重試。

### MIPI RAW

在 **Liveview** 將 **Video Output** 設為 **UVC + MIPI DSI** 並按 **Write**，再將 **Image Source** 設為所需的 RAW 階段並按 **Write**。UVC 持續送一般影像，MIPI 固定送 1280×480。第 1 列起全是 RAW16 像素，沒有資訊列。同一列的有效資料依序為 `P1_L P1_H P2_L P2_H … P640_L P640_H`。RAW 同樣啟用 YCbCr → RGB，Cb、Cr 固定為 `0x80`。例如 `0x1234` 的兩個 RGB888 像素預期依序為 `34 34 34`、`12 12 12`。請同步更新接收端，取出單一分量後直接依 little-endian 還原 RAW16。選 **Normal Video** 恢復預覽。

UVC 和 MIPI 共用 **Liveview → FPS**。選擇 RAW 會清除測試圖，回到 Normal Video 時直接顯示熱影像。若封裝或提交端來不及，略過該張 RAW，計入 `mipi_raw_skipped`。用 `GET liveview status` 核對實際輸出。例如雙輸出選 BPR RAW 成功時，`output_route_active=2`、`mipi_source_active=5`、`test_pattern=0`。驅動更新、接收端解碼與上板驗收見 [MIPI RAW 傳輸與接收](docs/mipi_raw.md)。

### Test Pattern

Liveview 運行中，UART 從 **1. Liveview → 6. Test pattern** 輸入 `1`～`10` 選圖樣，輸入 `0` 回到熱影像。Toolkit 的 **Serial Terminal** 可送 `EXEC liveview TEST PATTERN 7`，切回時送 `EXEC liveview TEST PATTERN 0`。

Toolkit 的 **Device Settings → Liveview → Image Source** 可從任一 RAW 階段直接切到 **Test Pattern 1**～**Test Pattern 10**。韌體先準備圖樣，若原本選了 RAW，會把 `mipi_source` 切回 `0` 並保存，再讓所有啟用的輸出共用同一張圖樣。UVC 維持 640×480，MIPI 以 1280×480 送出 `黑、P1、黑、P2…`。圖樣只在本次 Liveview 生效，重啟後回到熱影像。UVC Only 隱藏 RAW 選項。

### 操作選單

Liveview 在程式啟動時已完成初始化，RAW pipeline 在工作 thread 中執行。選單用來查看或控制整條 pipeline：

```text
Liveview menu
1. Status
2. Liveview control
3. Shutter control
4. Snapshot RAW
5. Recording RAW
6. Test pattern
7. Read current Tone Curve
8. CPLD Reset control
0. Back
```

UART 進入 **1. Liveview → 8. CPLD Reset control**，選 `1` 自動、`2` 強制 Low、`3` 強制 High、`0` 返回。在 Toolkit 使用 **Serial Terminal → Device Settings → Liveview → CPLD Reset**。兩個介面共用同一狀態，最後成功的指令生效。用 `GET cpld reset` 查詢目前設定。請同步更新 Toolkit，以支援新增的即時設定。

UART 的 `1. Status` 顯示最近最多 8 筆成功提交樣本的平均與峰值（µs）。RAW 執行緒每 7 次取樣一次，依序列出 pull（等候取像）、correct（校正與提交前準備）、display（AGC 預覽打包，含時間與空間降噪及必要的 RAW 映射）、export（擷取與釋放）、drain（等候校正鎖與前一幀處理完成）、submit（曲線設定與提交）。這些數字不含背景 LUT 執行時間及後續編碼、USB 傳輸，不能直接換算 UVC FPS。重新啟動串流會清除統計。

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

在 `CFG Setting -> Liveview setting` 設定 `fps` 和 `startup_skip_frames`，開機或重啟 Liveview 後生效。ATTO640 和 VCAP 固定使用 60 FPS 的 `CTL_SEN_MODE_2`（HDAL 索引 1，MCLK 76,767,676 Hz、PCLK 19,191,919 Hz）。

| CFG | APP 一般預覽 | UVC 宣告 |
|---|---|---|
| `fps=30` | 依 VCAP 時間戳每約 33.33 ms 取一張，穩定 60 FPS 輸入時約每兩張取一張 | 30 FPS |
| `fps=60` | 逐張處理 | 60 FPS |

APP 在 CPU BPR 和後續校正前釋放略過的影格。當來源低於目標幀率時，APP 保留收到的影格。手動校正、BPR 校正擷取與校正用 RAW 複製可直接取得影格，FFC 也獨立取像。實際 USB 預覽速度仍取決於感測器、影像處理和傳輸。

`Driver/Sensor/ATTO640/sen_atto640.c` 保留 30 FPS 的 `CTL_SEN_MODE_1` 和 60 FPS 的 `CTL_SEN_MODE_2`。板端需使用支援索引 1 的雙模式 `nvt_sen_atto640.ko`。兩種模式都使用 `0x0040=0x57` 和 GSK `0x167` 初始化。VCAP 啟動後、啟動 FFC 前，韌體依 CFG 套用 GSK、GFID、TINT、CINT。設定為 `off` 或未列出的欄位會保留初始化值。

Toolkit 的 **Serial Terminal → Sensor & Lens** 提供各欄位的 **Read** 與 **Write**。Write 會回讀驗證並儲存 CFG。UART 主選單 `9` 可用 `1–4` 切換欄位，`r` 讀取、`w` 試寫、`s` 寫入並儲存。詳細位址與範例見[感測器指令說明](docs/application_command_api.md#atto640-感測器暫存器)。

舊 CFG 的 `runtime_skip_frames` 會被忽略，重新儲存設定時會移除。`startup_skip_frames` 只在啟動時略過不穩定的影格，預設 30 張。兩種輸出設定在 60 FPS 輸入下都約需 0.5 秒。

Liveview 先等待感測器穩定 2 秒，再確認 JPEG 緩衝區可用。取不到緩衝區資訊或映射失敗時，啟動會失敗。啟動略幀期間，VCAP 首次取幀失敗後若連續約 2 秒仍取不到影格，系統會停止 Liveview。成功取得並釋放一張後會重新計時，整段略幀時間可以超過 2 秒。

自動 FFC 校正期間，`Shutter open` 與 `Shutter close` 指令會立即被拒絕。

`Snapshot RAW` 與 `Recording RAW` 改由背景 sender 經 USB Virtual COM 傳回 Toolkit，不在 SoC 寫入 RAW 檔。先於 PC 的 Serial Terminal 選擇 CDC COM 並連線；Toolkit 自動完成協定握手，UART 選單的 Snapshot／Recording 也使用相同 PC 接收端。

有效影像區為 `640x480`，little-endian UINT16，每檔 `614400 bytes`，保留 16-bit container，沒有額外 shift 或壓成 8-bit：

- Original：`snapshot_NNNN_input_raw16_640x480.raw`，保留 TDC 前的 VCAP 數值，依 BPR 開關在 Original 副本補點。
- Corrected 保留各項校正與 BPR 完成後、AGC 前的 UINT16 數值。實際套用 NUC 時為 `snapshot_NNNN_corrected_x8_raw16_640x480.raw`，每 8 格代表 1 DN。略過 NUC 時為 `snapshot_NNNN_corrected_raw16_640x480.raw`，每格 1 DN。
- AGC：`snapshot_NNNN_agc_output_raw16_640x480.raw`，需要 Histogram 或 Weighted Mapping，由 CPU 產生 RAW12。

快照可選單一階段或所有可用階段；錄影選一個階段與目標張數。PC 每個 session 會在 `Thermal_RAW_Results/virtual_com/<timestamp>/` 建立資料夾，包含 RAW、`manifest.json` 與 `frames.jsonl`。Toolkit 會更新 **Open Last Result Folder**。

RAW worker 只在釋放來源 frame 前複製到固定 RAM buffer；USB 傳輸與 PC 磁碟寫入在背景進行。忙碌時跳過影格，不承諾每張或固定 FPS。每張通過長度、sequence、CRC 並由 PC 完成存檔回 ACK 後才增加 saved。Stop 會完成正在傳送的一張；斷線、PC 拒收、逾時或所選階段不可用則停止，不回退成 SoC 存檔。詳細指令與封包格式見 [Virtual COM 協定](docs/virtual_com_protocol.md)。

即時 RAW pipeline：

```text
VCAP RAW
  |-> Original export (optional CPU BPR on the copy)
  -> optional TDC -> optional NUC -> optional FFC (including Shading)
  -> optional CPU BPR -> Corrected RAW
  |-> RAW export and AGC statistics (before display filtering)
  -> display Q4 -> optional Temporal_NR -> optional Spatial NR
  -> AGC Off (identity) / AGC On (ISP Tone Curve)
  -> VideoProc RAWCAP
     -> No active sink: release YUV
     -> Camera (optional VPE mirror and pseudo color) or test pattern -> NV12 640x480
        |-> Gray or pattern -> NV12 1280x480 (0 Y1 0 Y2 ..., UV=128) -> LCD0 -> DSI RGB888
        |-> Palette -> NV12 1280x480 (repeat Y and UV pairs) -> LCD0 + FB0 -> DSI RGB888
        |-> JPEG / UVC 640x480 (if selected and streaming)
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

- `Liveview setting` 提供輸出幀率（30 或 60 FPS）、startup skip frames、Temporal_NR、Video output 和 Spatial NR。
- `BPR setting` 可分別開關 Static BPR 與 Runtime BPR。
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

專案內的預設參考檔位於 `Config/Profiles/tiffany_thermal_default.cfg`，可複製到上述 target 路徑使用。

內容格式範例：

```ini
# Tiffany thermal user settings
fps=30
startup_skip_frames=30
sensor_gsk=off
sensor_gfid=off
sensor_tint=off
sensor_cint=off
nuc_correction=1
bpr_correction=1
runtime_bpr_enable=1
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
| `fps` | UVC 與 MIPI 共用的 Liveview 目標幀率，可設 `30` 或 `60`，預設 `30`，開機或重啟 Liveview 時生效。若裝置上的 CFG 寫入無效幀率，會提示並採用 30 FPS |
| `startup_skip_frames` | 每次 Liveview Start／Restart 後先跳過的 frame 數，預設 `30` |
| `output_route` | 0 UVC Only（預設）、1 MIPI DSI Only、2 UVC + MIPI DSI。運行時可切換 |
| `mipi_source` | 0 Normal Video（預設）、1 Sensor RAW、2 TDC RAW、3 NUC RAW、4 FFC RAW、5 BPR RAW |
| `temporal_nr_strength` | 預覽時間降噪。0 Off、1 Low、2 Medium、3 High（預設），下一幀套用 |
| `spatial_nr_strength` | 預覽空間降噪。0 Off、1 Low、2 Medium、3 High。新建 CFG 預設 Low，既有 CFG 缺少此欄位時為 Off，下一幀套用 |
| `sensor_gsk` | `off` 或 `0x0000–0x03FF` |
| `sensor_gfid` | `off` 或 `0x0018–0x00DD` |
| `sensor_tint` | `off` 或 `0x000A–0x05D6`（兩種輸出幀率相同）。超過 `0x0273` 可能降低實際幀率 |
| `sensor_cint` | `off` 或 `0x0000–0x0005`，對應 1–6 pF |
| `nuc_correction` | NUC runtime on/off |
| `bpr_correction` | Static BPR 控制靜態表補點，預設 `1`，即時套用 |
| `runtime_bpr_enable` | Runtime BPR 控制動態偵測與補點，預設 `1`，即時套用 |
| `ffc_correction` | 是否套用 FFC 補償，預設為 `1` |
| `ffc_startup_enable` | 啟動略幀結束後是否先校正一次，預設為 `1`。修改後於下次 Liveview Start／Restart 生效 |
| `shutter_interval_sec` | 週期性 FFC 間隔，單位為秒，預設 `60`。設為 `0` 可關閉週期性 FFC |
| `shutter_close_wait_ms` | 快門關閉後與重開後的穩定時間，預設各 `200` ms。重開後計算所花的時間計入等待 |
| `tdc_sensor_enable` | Sensor 補償開關，預設 `0`，存檔後於背景更新 |
| `tdc_lens_enable` | Lens 補償開關，預設 `0`，存檔後於背景更新 |
| `tdc_interval_sec` | TDC 更新間隔 |
| `tdc_sensor_reference_temperature_c` | Sensor 參考溫度，預設 25.0°C，範圍 −40.0 至 125.0°C，步進 0.1°C，存檔後在背景更新補償表 |
| `tdc_lens_reference_temperature_c` | Lens 參考溫度，預設 25.0°C，範圍 −40.0 至 125.0°C，步進 0.1°C，存檔後在背景更新補償表 |
| `agc_histogram_p1_p99_enable` | Histogram P1/P99 on/off |
如果檔案不存在，程式會建立預設 CFG。各項設定依選單或 Device Settings 顯示的時機套用。

## BPR／DPC

靜態壞點表由 Toolkit 的 **Calibrate BPR** 或 **Calibrate NUC + BPR** 產生並上傳，沿用 Novatek 格式的 16,384 byte 壞點表。Liveview 使用 CPU 補點。

固定路徑：

```text
ISP cfg : /mnt/userdata/isp_atto640_0.cfg
DPC bin : /mnt/userdata/thermal_op/dpc_table.bin
```

啟動 Liveview 時，APP 重載 ISP CFG 後關閉硬體 DPC，並於 VideoCapture 和 VideoProc 啟動後再次檢查 IQ 開關。停用失敗時停止啟動，以免重複補點。建議 ISP CFG 的 `[DPC]` 使用 `enable=0`，由 Application CFG 的 `bpr_correction` 與 `runtime_bpr_enable` 分別控制兩種 CPU 補點。

韌體分別為靜態表、動態表與兩表聯集選擇補值來源。每組都排除該組內的壞點，優先選左右兩個有效像素，其次選上下或對角。邊界與密集壞點找不到對稱像素時，依曼哈頓距離選最近兩個有效像素。每幀只更新啟用的座標，取兩個值的平均並四捨五入。沒有有效座標時略過補點。啟動時缺表或靜態表為空，仍可透過 FFC 建立動態壞點表。

Liveview 在 TDC、NUC、FFC 與 Shading 完成後，使用已校正的鄰點補值，再交給 AGC 或顯示縮放。NUC 啟用時直接使用 1/8 DN 的數值取平均。FFC 關閉、尚未建表或直接沿用輸入時，BPR 仍在最後一個有效輸出上執行。若所有校正都沿用 VCAP，CPU 以非快取映射直接修補該影格。一般預覽無須為 BPR 另複製整幀。

建表時先算好每個壞點和兩個補值來源相對於影像起點的位置。即使每幀換用不同的緩衝區，只要每列長度相同就能沿用這些位置。切換到每列有額外填充的影像時，會依新的列長重新換算。

在 TDC、NUC 或 FFC 的固定輸出緩衝區上，BPR 先同步整幀，再按建表時排好的列範圍寫回。兩組壞點之間若有至少 64 列未修改的像素，就分段寫回，最多 4 段。超過時合併到最後一段，確保所有補點都會寫回。例如壞點只在第 0 和第 479 列時，寫回這兩列即可。AGC 接著讀取同一幀時可省下一次整幀同步。下一幀或重新映射 VCAP 時仍會同步。

一般 Original 與 TDC 校正擷取在輸出副本上依開關補點，避免改動即時校正的輸入。若 VCAP 已直接補點，匯出 Original 時不再重複修補。NUC 和 BPR 校正擷取都保留未補點的 VCAP。FFC 與 Shading 也從未補點的 VCAP 取樣，經當下啟用的 TDC／NUC 後累加，避免上次補點遮住本次要偵測的異常。

### Static BPR 與 Runtime BPR

在 Toolkit 的 **Serial Terminal → Device Settings → BPR** 選擇 **Static BPR** 或 **Runtime BPR**，設定 **On** 或 **Off** 後按 **Write** 保存至裝置 CFG。切換不會觸發 FFC，也不必重啟 Liveview。

| Static BPR | Runtime BPR | 成功執行 FFC 或 Shading 時 | 即時影像補點 |
|---|---|---|---|
| 開 | 開 | 更新動態表 | 兩表聯集，重疊只補一次 |
| 開 | 關 | 不偵測 | 只補靜態壞點 |
| 關 | 開 | 更新動態表 | 只補動態壞點，包含本次也偵測到的靜態座標 |
| 關 | 關 | 不偵測 | 不補點 |

- `bpr_correction` 只切換靜態表，保留動態表。舊 CFG 缺少 `runtime_bpr_enable` 時預設為 `1`。升級後如欲完全停用補點，兩個開關都要設為 `0`。
- 開啟 Runtime BPR 後，下一次成功的 FFC 或 FFC Shading 才建立動態表。單獨關閉 FFC 補償會停止週期校正，保留現有的動態補點。手動校正成功時仍可更新動態表。
- `runtime_bpr_enable=0` 會立即清除動態表並停止偵測。若 `bpr_correction=1`，仍依靜態表補點。重新開啟後不會沿用舊的動態表。

啟動、週期、手動和上游更新觸發的 FFC 採用 4 張關快門影像。FFC Shading 採用 32 張關快門影像。啟用偵測時，用同一組樣本重建動態遮罩，不另外關快門。判定在 FFC 前的數值域進行，NUC 開啟時為 1/8 DN，關閉時為原始 DN。

1. 以累加值保留平均圖的小數精度。對每個像素取 3×3 視窗中排除中心的 8 點中位數，邊界採鏡射。中位數為排序後第 4、5 個值的平均。
2. 計算各點的 `D = abs(中心值 − 鄰域中位數)`。當 `D > 4.8 × 1.4826 × median(D)` 時列入動態遮罩。這裡的 `median(D)` 取全圖差異的中位數。
3. 依兩個開關選出當次有效遮罩。FFC 和 Shading 的全圖平均會排除有效遮罩內的壞點，Shading 在遮罩位置填 0。若一次新增超過 4,095 個非靜態點，該次捨棄整組動態偵測結果並記錄警告，僅在 Static BPR 開啟時使用靜態表。
4. 只在 FFC 成功並清空佇列後換用新清單。恢復正常的動態點會移除，靜態表不變。靜態表重載後舊動態清單失效。動態點只存 RAM，不寫回 `dpc_table.bin`。

編譯時啟用 ARM NEON 的版本會一次計算 4 個中心點的鄰域中位數與差值。每列左右邊界、尾端不足 4 點的部分，以及未啟用 NEON 的版本，皆逐點計算。兩條路徑使用相同的整數精度與判定門檻。

UART 的 `Runtime BPR` 會列出差異中位數、門檻、靜態點數 `static`、偵測點數 `detected`、扣除重疊後新增的點數 `added`、兩表聯集點數 `total` 與依開關選出的補點數 `active`。`FFC after reopen` 的 `processing` 是重開快門後的處理耗時，`settle` 是設定的穩定等待時間。只有 `result=0` 的校正才會套用成功建出的清單。

驗證即時補點時，請比較 Snapshot 的 **Corrected**。在已知壞點座標檢查輸出值是否等於該點兩個有效鄰點的平均值四捨五入。以同一張 RAW 和同一組校正表比對開關 BPR 的結果時，表外像素應保持不變。

### UART 操作

在 `CFG Setting → 2. BPR setting` 中，`1. Static BPR on/off` 控制靜態補點，`2. Runtime BPR on/off` 控制動態偵測與補點。

在主選單選擇 `3. BPR → 1. Reload BPR table` 可重新載入 `dpc_table.bin`。Liveview 停止、正在擷取或上傳時，韌體會拒絕重載。檔案長度、座標範圍、排序與結尾驗證成功後，韌體會替換靜態表並清除舊動態表。驗證失敗則保留目前的補點表。

## NUC

NUC 使用一組固定的兩點校正表。從 Toolkit 的 **Serial Terminal → Calibration** 選擇 **Calibrate NUC** 或 **Calibrate NUC + BPR**，在 **NUC Parameters** 設定每個溫點的平均張數（預設 32，單獨 NUC 可設 1～64，聯合校正可設 2～64），按 **Start Calibration** 保存並套用，再依序擷取低溫與高溫黑體。533 在 Liveview 運行時暫停週期 FFC，逐張回傳未補點、未經 TDC／NUC／FFC 的 RAW。即使沒有 `dpc_table.bin` 也可校正。

Toolkit 使用本次 Low／High 的逐像素浮點平均值與 **Calibrate BPR** 已保存的門檻。預設遮罩包含 Low ≤ 25 DN、High ≥ 4070 DN、Low 時間標準差超過全圖中位數 4.5 倍，以及 High − Low 低於全圖有效平均反應的 70% 或高於 140% 的像素。零反應和反向反應一律遮罩。單獨 NUC 每點只取 1 張時略過時間雜訊判定。

單獨校正 NUC 時遮罩只留在 PC 記憶體中，聯合校正則將同一份遮罩編成 DPC 表。首次從舊判定方式切換時，建議執行 **Calibrate NUC + BPR**，讓 K/B 和補點座標使用同一份新遮罩。

以下製表公式的 `mean` 僅統計未遮罩的像素。被遮罩的像素直接寫入 `K_q7=128`、`B_x8=0`。全部像素都被遮罩或兩點中位反應為零時，Toolkit 取消校正並保留原表。

```text
NUC menu (fixed two-point)
Calculate two-point K/B in Toolkit -> Serial Terminal -> Calibrate NUC
2. Reload fixed K/B table
0. Back
```

校正資料固定保存於以下路徑。

```text
/mnt/userdata/thermal_op/K_q7.bin
/mnt/userdata/thermal_op/B_x8.bin
```

每份 table 對應 640x480 個 pixel，檔案大小各為 614400 bytes。K 檔使用 UINT16 儲存 Q7 係數（128 代表 1 倍）；載入時驗證每個 K 必須在 1..255，再轉為現有 GFX 所需 UINT8 table。B 檔使用 INT16 有號加法偏移，每格為 1/8 DN。GFX 先以一列 8-bit 乘法設定右移 4 bit，再以 16-bit 乘法處理整張影格，單獨執行 NUC 時依序套用負、正偏移。

串流同時使用 NUC 與有效 FFC 時，若 NUC 負偏移與 FFC 的減法表皆有非零值，GFX 可先套用 NUC 正偏移，接著一次減去兩張減法表的逐點和，最後套用 FFC 加法。NUC 正負偏移在同一像素互斥，兩個減數相加最大為 65535。兩次減法之間的下限飽和等價，最後的加法仍在飽和之後。合併表使用既有緩衝區，初次建立或換表時需一次 GFX 加法，後續每幀少一次全幅讀寫。校正取樣仍使用完整 NUC 輸出。

```text
ideal_K = (mean(High) - mean(Low)) * 128 / (High[i] - Low[i])
K[i] = floor(ideal_K) + (u[i] < frac(ideal_K))
M[i] = (Low[i] + High[i]) / 2
B_x8[i] = round(8 * mean(M)) - floor(M[i] * K[i] / 16)
out_x8[i] = sat_u16(sat_u16((RAW[i] * K[i]) >> 4) + B_x8[i])
```

Toolkit 使用 Float64 保留完整平均差，以 PCG64 固定種子 533 依列產生每個像素的 u，僅製表一次。未遮罩像素若有反應方向不一致、K 超過 255、B 超過 INT16 或乘積位移後超過 UINT16 時拒絕製表。上述截斷模型需以板端 GFX 實測確認。

單獨上傳 K/B 使用 `FILE BEGIN nuc_kb_x8`，聯合校正使用 `FILE BEGIN nuc_kb_bpr`。原本的 `K.bin` 和 `B.bin` 不會自動載入或刪除。升級兩端後請重新執行兩點校正，或上傳由相同感測器的低高溫 RAW 重新計算的表。請重做 FFC，使用 FFC Shading 時也需重做黑體及快門校正。新 shading profile 是 `0x05330003`，拒絕先前的整數 DN 表。

FFC 在當下上游輸入的數值尺度下平均及相減。套用 NUC 時快門參考、FFC 偏移和 shading 都使用 1/8 DN，關閉 NUC 時使用原生 DN。模式變更會更新 FFC 參考並清除 AGC 歷史。Weighted Mapping / Histogram 使用 4096 個 RAW12 統計區間，顯示另將 Q3 轉為 Q4，保留小數供時域濾波和 ISP 映射。AGC 關閉時將 Q3 放大 2 倍或將原生 RAW 放大 16 倍，皆輸出 Q4。

**Calibrate NUC** 只上傳 K/B。533 成對保存及載入後開啟 NUC 並恢復 FFC 排程。整個流程保留 BPR 開關、現有補點座標和 `dpc_table.bin`。若只需更新補點座標，可獨立執行 **Calibrate BPR**。

**Calibrate NUC + BPR** 只擷取一組 Low／High，將 K/B 與同一份遮罩編成的 `dpc_table.bin` 一次上傳。韌體檢查 CRC、長度、K 範圍、DPC 格式和每個壞點的 K/B 值。補點座標上限 4,095 點，0 點會取代原表為空表。通過檢查才存檔及切換新表。完成時開啟 NUC 並保留原本的 BPR 開關。

K/B 與聯合校正使用暫存檔、備份和 `.nuc.pending` 記錄更新進度。若中斷，程式啟動時先復原前一組檔案，再啟動 Virtual COM 和 Liveview。初次啟動沒有有效 K/B 時保持 NUC off。

舊 sensor_temp/point1..point5 與 blackbody_temp 檔案不再使用，也不會自動刪除或轉換。更新後請重新執行兩點校正，或準備與此 Q7／additive-B 格式相符的 K_q7.bin/B_x8.bin。NUC CFG 只保留 nuc_correction，已移除溫度點與切表週期；舊 CFG 的這些 key 會被略過，重新儲存時不再輸出。

## VTEMP_D 數位感測器溫度

`Pipeline/Input/atto640_input.c` 以每列實際的位元組間距定位資料。每列 648 欄中，前 640 欄交給影像流程，略過接下來 4 欄，最後 4 欄交給 `Device/SensorTemp/vtemp_d.c`。溫度模組只保留統計結果，擷取執行緒結束後清空讀值。

在 **Serial Terminal → Sensor & Lens → VTEMP_D (°C)** 按 **Read**，或在 UART 選 **6. TDC → 6. Show Sensor Temperature (VTEMP_D)**。數值為 ATTO640 本身的溫度估計。Sensor ADC、Lens、TDC 校正和補償仍使用原有來源。

### 部署

將 `Driver/Sensor/ATTO640/sen_atto640.c` 同步到 SDK 的 `code/hdal/ext_devices/sensor/sen_atto640/sen_atto640.c`，重建 `nvt_sen_atto640.ko`，和支援 VTEMP_D 的 APP 一起打包到 rootfs。30 與 60 FPS 兩種模式都固定接收 648×480，不需要額外的模組參數。若先前在 `S10_SysInit2` 加過接收寬度參數，請移除該參數並保留其他設定。ATTO640 載入行如下。

```sh
modprobe nvt_sen_atto640 sen_cfg_path=/mnt/app/sensor/sen_atto640_533.cfg
```

更新後重新開機，在驅動模式訊息確認 `RX 648x480`，再於 Liveview 啟動後用 `GET sensor vtemp` 確認讀值。若仍載入舊版 640 欄驅動，APP 可保留影像，但無法取得 VTEMP_D。

### 資料與驗證

- APP 在抽幀前讀取 60 FPS 的 `CTL_SEN_MODE_2`。接收端每行保留 640 個有效像素和 8 個行間時脈。TDC、NUC、FFC 依實際行距讀取，UVC 與 RAW 維持 640×480，每張 RAW16 為 614,400 bytes。
- 每行只採用時脈 5–8。每幀最多 1,920 筆，排除超出 12-bit 的值。有效樣本至少 100 筆，兩端各去掉 10%，捨棄全低與滿刻度的結果。每幀平均值乘 16 後四捨五入為 Q4。
- 依 int13 換算，`°C = 355.65 − 0.00684 × mean(Q4)`。例如 12-bit 均值 2800 對應 Q4 44800，換算 49.2180 °C。此例不代表實測精度。只使用未滿一秒、最近最多 30 個有效幀，至少需要 4 幀。停止 Liveview 會清除讀值。
- 上板分別選 30 和 60 FPS，檢查 `GET sensor vtemp`、ADC 與 Lens，並確認重啟 Liveview、FFC、未開 UVC 預覽時的讀值。比對各校正組合的 Original／Corrected RAW、UVC 畫面行對齊與實際 FPS。通訊格式見[個別溫度](docs/application_command_api.md#個別溫度)。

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
Toolkit 的 **Serial Terminal → Sensor & Lens** 也可透過 `GET sensor temperature`、`GET sensor vtemp` 和 `GET lens temperature` 分別讀取 ADC、VTEMP_D 和鏡頭溫度。

Virtual COM 只接受 Application Command API 2，指令統一為 GET／SET／EXEC／LIST，直接使用 `weighted_mapping`、`percentile_linear` 等模組。完整指令與 36 項 CFG 設定對照見 [Application Command API 2](docs/application_command_api.md)。CFG、FILE、ACK 與 Framing v1 維持既有格式。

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

一般 FFC 關快門後等待 `shutter_close_wait_ms`，以非阻塞方式清空 VCAP 佇列，直接擷取 4 張新影像。最後一張累加並釋放後立即送出開快門指令，利用重開後的穩定時間計算平均圖、Runtime BPR 與 FFC 表。計算較快時只等待剩餘時間，較慢時直接清空佇列。兩次清空後都不額外丟棄新影像。

一般 FFC 直接依行距讀取 4 張 RAW 並累加，建表用的平均值捨去小數。Shading 的兩組 32 張平均採四捨五入。只有要求保存 FFC RAW 時才另存每張 Original 與 FFC 輸入。重複設定相同的 Shading 開關會沿用目前補償表，已排定的新表更新仍會執行。

`ffc_shading_enable=0` 為預設。先完成固定兩點 NUC 並開啟 NUC，再將均勻黑體填滿畫面，執行 FFC 選單第 2 項。RAW worker 取得 32 張黑體影像及 32 張快門關閉影像，各自平均後建立補償表。兩組都取自 **TDC／NUC 後、FFC／AGC 前**；期間固定上游校正表。快門每次切換後都只清空已排隊的影像。完成時會先成功開啟快門，才保存新表；失敗保留原補償表並嘗試恢復開啟快門。

```text
C(x,y) = [Open(x,y) - mean(Open)] - [Shutter(x,y) - mean(Shutter)]
B_base = Shutter(x,y) - mean(Shutter)
B_combined = B_base + C
output = clip_UINT16(input - B_combined)
```

保留未合併的 FFC base，每次都從 base 重建，不重複累加 C。533 使用既有 GFX Minus／Plus 兩步及正負幅值表；若合併超出 signed 16-bit 範圍，整組回退至一般 FFC。開關或模式改變後，下個 FFC frame 更新補償並重設 AGC 歷史。

補償表保存為 `/mnt/userdata/thermal_op/ffc_shading.bin`，包含 32-byte header 與 `640×480` signed 16-bit table，共 `614432 bytes`；header 檢查 NT533 profile、尺寸、NUC Q7、TDC 模式及 checksum。啟動時由獨立執行緒以 16 KiB 分段載入，主流程最多等待約 3 秒。缺少、不相容或逾時時仍可使用一般 FFC，保留檔案與 CFG。UART 的 [BOOT-D2] shading timeout 顯示已讀取的表格位元組數（不含檔頭）。逾時後丟棄遲到的結果，舊讀取尚未返回時不重複建立讀取執行緒。讀取結束後可重新啟動 Liveview 重試。此表屬於 533 目前的校正設定，請在 533 重新校正。更換 NUC／TDC 校正表後也應重新執行此項校正。

可從 Toolkit 的 **File Transfer → FFC Shading (ffc_shading.bin)** 備份及還原。533 驗證表格後保存，新表於運行中的 Liveview 載入，並依既有 FFC Shading 開關及 TDC 條件套用。

Correction 需要 FFC、NUC 開啟，且 TDC 開關與校正時一致；不符合時暫停 shading。CFG 開關保存後於下一個 FFC frame 生效，未保存的新值不會套用。

一般 FFC 仍平均四張；校正平均改用 UINT32 累加，保留校正後 UINT16 範圍。新增的常駐 base 與 correction 各約 600 KiB；32＋32 校正的動態偵測階段含兩張平均圖、累加值、差異圖、遮罩及直方圖，約 3.6 MiB 暫存，結束即釋放。一般 FFC base 只在 RAM 更新，僅 shading correction 保存成檔案。

主機回歸：`python tests/integration/test_ffc_shading.py`，涵蓋符號／均值、重複套用、模式限制、儲存失敗／損壞表、實際 worker 的 32＋32 擷取、快門過渡、frame 釋放與失敗回復。未代替目標 SDK build、板端快門與 GFX 驗證。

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

Weighted Mapping與 Histogram P1/P99 Linear 預覽固定使用 ISP Tone Curve。背景執行緒同步發布 4096 點 LUT、RAW 展開參數與 81 點曲線。首次結果完成前等待，後續沿用最新完成的結果。舊 CFG 的兩個 LUT 套用模式欄位會在載入時忽略，重新保存時移除。

ISP 曲線擬合每輪先算好節點上下限，並略過可移動方向無法降低誤差的區段。搜尋從停止門檻起算，並以「梯度平方 ÷ 兩倍曲率」作為區段增益上限，只有可能勝出的區段才做除法；640×480 測試場景每條曲線的雙精度除法減少 72%～99%。節點內插使用固定的二進位倍率，取樣曲線的誤差為零時直接採用該曲線。`python -B tests/unit/test_tone_fit_equivalence.py --benchmark` 以凍結的原始搜尋迴圈比對 527 組完整曲線（含 640×480 場景），並輸出主機耗時。板端 FPS 另以實機量測。

RAW worker 使用兩個最終 RAWALL 輸入 buffer 交替送入 VideoProc。上一張由 RAWALL 讀取時，下一張可在另一個 buffer 完成校正、AGC 與輸入縮放；送出下一張前才等待上一張完成。RAWALL 同時最多一張已提交，沒有增加 SDK queue depth。只登記當前已提交影格的 timestamp。timestamp 為 0 時以非零 count 配對，兩者都為 0 的影格不提交。500 ms 內無法確認完成即停止 pipeline，pending buffer 保留至 VideoProc 成功停止後才清除及釋放。Stop 會喚醒等待並 join worker；AGC 模式切換及 FFC／手動校正先等待前張完成。額外的 RAW16 block 在 640×480 時有效影像為 614400 bytes。

讀取 Tone Curve 與寫入 ISP 曲線、更新曲線版本及切換 AGC 模式共用同一把鎖，讀回的曲線與版本可相互對應。Histogram 與 Weighted 失敗時丟棄當張。RAWALL 前張完成後，先恢復 baseline ISP tone，成功才將 runtime AGC 設為 Off；CFG 不變。若 tone 恢復失敗，保留原 AGC 模式，下一張重試。UVC 只宣告實際可提供的 MJPEG 格式，不再宣告 H.264。

VCAP、VideoProc 和 VPE 鏡像流程使用 `Pipeline/Buffer/frame_lease.h` 記錄每張借用中的影格。歸還失敗時保留原始影格描述，供停止流程重試。UVC 使用兩個 2 MiB 傳輸 buffer。Encoder worker 複製後即可釋放 bitstream，USB worker 依序提交並等待完成。若顯示執行緒準備影格時兩個 buffer 都在使用，該幀略過 UVC 編碼，DSI 照常更新。已送入 JPEG 的影格仍要等編碼完成，複製前會再次確認傳輸空間。

若 `UVAC_WaitStrmDone` 失敗，USB worker 保留正在傳輸的 buffer，丟棄尚未送出的舊影格，暫停新 UVC 影格並繼續等待同一筆傳輸。SDK 回報完成或同步關閉 UVAC 後，該 buffer 才能重用或釋放。Stop 先 join CDC、encoder 與 USB worker，再關閉 USB、釋放記憶體。清理尚未成功時，Start／Restart 會要求先重試 Stop。

選擇 UVC Only 且 PC 未開啟預覽時，若沒有快照、錄影或校正取像需求，RAW 執行緒會歸還感測器影格，省去逐幀校正、AGC、降噪及 VideoProc 提交。VCAP 仍持續讀取 VTEMP_D，Virtual COM、溫度補償表更新和快門校正照常運作。DSI 啟用時持續輸出至 LCD0。若只有 MIPI RAW 需要影格，取到指定階段後就歸還影格，省去後續校正及預覽處理。

進入閒置時會等上一張 VideoProc 完成，清除 AGC 和 Temporal_NR 歷史。顯示執行緒仍會歸還 YUV 及回收已送入編碼器的 JPEG。閒置期間讀回的 Tone Curve 反映 ISP 目前設定，曲線不隨場景更新。恢復預覽或啟動 RAW 擷取時，若已開啟 AGC，會等到新 LUT 完成才輸出第一張影格。

開啟預覽時，每個影格在鏡像處理前記下目前的 UVC session。JPEG 完成時核對 timestamp，複製和交付 USB 時核對 session。關閉再重開預覽會丟棄尚未交付的舊影格。每次最多一張 YUV 送入 JPEG，等待上限為 500 ms。逾時會停止管線並保留 YUV／VPE output，直到編碼器成功停止。實際 USB 重連、JPEG timestamp 和 FPS 仍需上板驗證。

共用記憶體池配置 21 個 RAW block、11 個 640×480 YUV block，另預留 5 個由影像與 RAW 共用的 1280×480 NV12 block（約 4.39 MiB，未計對齊與 metadata）。RAW 配置包含 14 個熱影像處理緩衝區、2 個 RAWALL 輸入位置，並依 SDK 平行擷取範例為 VCAP 預留 `2 + VCAP_OUTPUT_DEPTH` 個 block。VCAP 的輸出佇列深度為 3，因此 VCAP 預留 5 個 block。YUV 配置包含原有的 6 個 block、2 個鏡像輸出位置與 3 個 Test Pattern block。Test Pattern 新增的 3 個 block 約需 1.32 MiB 影像空間，另計 SDK metadata 與對齊。初始化早於讀取 CFG，因此所有模式均預留。

MIPI 的 VideoOut 輸入佇列最多暫存 3 張，另外 2 個 block 留給掃描輸出與準備下一張影像。送出時不等待，佇列滿時會計入 `dsi_overruns`。MIPI 首次使用偽彩時配置一張 1,200 KiB 的 FB0 遮罩，保留至關閉 MIPI。RAW 額外使用兩張各 600 KiB 的暫存，離開 RAW 時釋放。直接啟動 RAW 時不需要遮罩。UVC Only 不配置這兩類記憶體。

停止時依序釋放資源。若模組、ISP、記憶體池或 HDAL common 釋放失敗，UART 會提示重試 Stop，並保留尚未完成的步驟。後續重試會略過已釋放的資源。

開啟水平鏡像後，SoC 交替使用兩個 VPE 輸出緩衝區。VPE 可以在上一張 JPEG 編碼時準備下一張，同時最多一張 YUV 已送 JPEG。VideoOut 只使用獨立的 1280 像素寬緩衝區。啟用 UVC 時，JPEG 完成後即可重用鏡像緩衝區。Liveview Stop 先停編碼器和 VideoOut，再關閉 VPE 並歸還緩衝區。

AGC、快照與錄影共用固定 RAW block 的既有映射。CPU 讀取硬體寫入的校正結果前執行 FROM_DEVICE cache 同步。CPU 完成 BPR 後先對校正輸出執行 TO_DEVICE 同步，再交給後續處理。寫好 VideoProc 輸入後也會執行 TO_DEVICE 同步。VCAP RAW 由持有該影格的 RAW worker 暫時映射。偽彩模式下，連續或共用頁面的 Y 與 UV 平面合併映射及快取同步，分離的平面分別處理。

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
0. Back
```

`agc_histogram_p1_p99_percentile_low` 預設為 `1`，`agc_histogram_p1_p99_percentile_high` 預設為 `99`，兩者需符合 `0 <= low < high <= 100`。`agc_histogram_p1_p99_minimum_span_dn` 的範圍為 0～4095 RAW12 DN，預設 `0` 使用線性拉伸。有設定 Minimum Span 時，低對比場景會限制拉伸倍率，並使用平滑亮度參考。曲線參數保存後於下一版 LUT 完成時套用，整份 CFG 載入時會一起驗證高低百分位。

Histogram 的映射範圍為 RAW12。NUC 開啟時，32760 格代表 4095 DN。AGC 計算直方圖時才需要四捨五入到 RAW12，顯示分支保留小數到 Tone Curve，匯出 AGC Output 時在相鄰 LUT 點間做線性插值。P1/P99 時間平滑按 LUT 更新計算。預覽以 ISP 節點近似完整曲線，AGC Output RAW 使用完整 4096 點 LUT，Corrected RAW 保留 AGC 前的 UINT16 值。

### 主機回歸

在專案根目錄執行。需要 Python、主機端 GCC 及對應的 Novatek SDK 原始碼。`--sdk` 指向包含 `code/hdal` 的目錄，若使用預設開發目錄則可省略。加上 `--group unit` 或 `--group integration` 可分組執行。

```sh
python -B tests/run_tests.py --sdk <SDK_ROOT> --jobs 4
```

也可單獨執行下列測試。

```text
python tests/integration/test_raw_completion.py
python tests/unit/test_dsi_output.py
python tests/unit/test_temporal_nr.py
python tests/unit/test_spatial_nr.py
python tests/unit/test_lut_worker.py
python tests/integration/test_raw_capture_pipeline.py
python tests/integration/test_raw_stop_cleanup.py
python tests/integration/test_pipeline_initialization.py
python tests/unit/test_atto640_modes.py --sdk <SDK_ROOT>
python tests/integration/test_atto640_input.py
python tests/integration/test_thermal_buffers.py
python tests/integration/test_bpr_reload.py
python tests/unit/test_pseudo_color.py
python tests/integration/test_virtual_com_capture.py
python tests/unit/test_uvc_format.py
python tests/integration/test_uvc_failure_cleanup.py
python tests/integration/test_uvc_jpeg_completion.py
python tests/integration/test_ffc_shading.py
python tests/unit/test_histogram_controls.py
python tests/integration/test_app_config.py
python tests/integration/test_tdc_generation.py
```

涵蓋實際同步／控制函式、失敗清理、AGC 切換與 ISP 更新失敗、FFC 上游版本與啟動／週期行為、獨立 Histogram 數值、CFG 保存與 TDC 正負 correction 版本。目標 SDK build、RAWALL timestamp／count 傳遞、USB 拔插、快門與實際 FPS 仍需板端驗證。

## Weighted Mapping AGC（NT533 RAW12）

ATTO640 的 60 FPS 畫質測試設定在 [Config/Profiles/WeightedMapping](Config/Profiles/WeightedMapping/)。這組完整 CFG 需透過 Toolkit File Transfer 分別上傳，收到 Saved 後執行 Liveview Restart。編譯韌體不會自動套用。

| 檔案 | 用途 |
|---|---|
| [tiffany_thermal.cfg](Config/Profiles/WeightedMapping/tiffany_thermal.cfg) | Application CFG。啟用 Weighted Mapping 與 ISP Tone Curve，Clip Limit 1.2、Adaptive Gain 1.4～5.0、LUT Redistribution 開啟。保留 60 FPS、鏡像、BPR、NUC、FFC、啟動 FFC 與兩路 TDC 關閉。 |
| [isp_atto640_0.cfg](Config/Profiles/WeightedMapping/isp_atto640_0.cfg) | ISP CFG。Gamma 0.7 採 input^(1/0.7)。LCE 中間亮度權重最高 24。Edge 48/48，thin_freq=12、robust_freq=1、平坦區門檻 24/80、str_flat=0、明確邊緣權重 str_edge=112。2DNR 的 filter_lut_b 恢復原曲線以減輕空間濾波，3DNR tnr_str=240,72,20。保留 Post Sharpen 2 的平坦區保護。 |

另提供 [Gamma 0.5](Config/Profiles/WeightedMapping/isp_atto640_original_gamma_0_5.cfg) 與 [Gamma 1.5](Config/Profiles/WeightedMapping/isp_atto640_original_gamma_1_5.cfg) 兩份完整 ISP CFG。兩份皆以 2026-12-14 16:41:16 下載的裝置原始設定為基準，只替換 `[GAMMA]` 的 129 點 `manual_lut`，公式為 `round(1023 × (i/128)^(1/Gamma))`。上傳任一份都會覆蓋裝置目前的 ISP 設定。

SoC 初始化同時在 VideoProc 的 ctrl_max.func 與 CTRL.func 設定 HD_VIDEOPROC_FUNC_3DNR，並以 HD_VIDEOPROC_0_OUT_0 為時間降噪參考。此變更需重建與部署 APP。ISP CFG 的開關仍控制 ISP 參數，實際作用、記憶體需求、移動拖影及 60 FPS 穩定性需上板確認。Post Sharpen 2 位於 H.26x 編碼端，MJPEG 預覽主要使用 Edge。匹配 SDK 不解析 NR_M 的 filter_lut 與 filter_blend_w，故本版僅調整有效的 filter_lut_b。

另提供畫質處理全關對照版 [isp_atto640_all_off.cfg](Config/Profiles/WeightedMapping/isp_atto640_all_off.cfg)，所有 enable 與 *_enable 均設為 0。請搭配 [tiffany_thermal_agc_off.cfg](Config/Profiles/WeightedMapping/tiffany_thermal_agc_off.cfg) 關閉執行時 AGC，避免 Tone Curve 被重新套用。BPR、NUC、FFC 校正仍保留，CFA 模式與 CST 格式轉換沿用原設定。

這兩份檔案以 ATTO640 裝置下載的 CFG 為基準。上傳會替換整份設定，請先保存裝置現有兩份 CFG。建議先單獨套用 Application CFG，再加入 ISP CFG，比較相同場景下的天空顆粒、屋頂細線、窗框光暈及移動拖影。需要回復時上傳保存的 CFG 並重新啟動 Liveview。

`7. AGC -> 2. Weighted Mapping` 顯示 runtime 狀態；參數由 `2. CFG Setting -> 6. AGC setting -> 2. Weighted Mapping` 設定：

```text
1. Weighted Mapping on/off
2. Clip Limit
3. Gain Limit High
4. Gain Limit Low
5. Gain Limit High Span
6. Adaptive Gain
7. Adaptive Gain Min
8. Adaptive Gain Max
9. Hot Memory
10. Adaptive Gain Target Span
0. Back
```

| CFG key | 預設 | 範圍／用途 |
|---|---:|---|
| `agc_weighted_enable` | 0 | 與 Histogram 互斥；啟用其中一種會清除另一種的 CFG enable |
| `agc_weighted_clip_limit` | 2.0 | 0 關閉 clipping，或 0.1～100.0；一位小數 |
| `agc_weighted_gain_limit` | 1.0 | Adaptive 關閉時的 High，單位 Gray／RAW12 DN，步進 0.1。0 關閉 Gain Limit |
| `agc_weighted_gain_limit_low` | 0.0 | Low，單位 Gray／RAW12 DN，步進 0.1 |
| `agc_weighted_gain_limit_high_span_dn` | 0 | 0 固定使用 High；1～4095 為達到 High 的 P99-P1 span，單位 RAW12 DN |
| `agc_weighted_hot_memory_enable` | 1 | 0 關閉，1 記憶實際高溫區分布 |
| `agc_weighted_adaptive_gain_enable` | 1 | 0 使用原 High／Low／Span，1 依 P99−P1 設定基準上限並在低溫端過寬時分段 |
| `agc_weighted_adaptive_gain_min` | 2.0 | 0～255 Gray/DN，步進 0.1，Min ≤ Max |
| `agc_weighted_adaptive_gain_max` | 8.0 | 0～255 Gray/DN，步進 0.1 |
| `agc_weighted_adaptive_gain_target_span` | 160 | 1～255 Gray，整數，為自適應目標跨度的上限 |

灰階分配固定採用 Weighted。Adaptive Gain 開啟時一律進行 LUT Redistribution。舊 CFG 的灰階分配及 LUT Redistribution 開關會在載入時忽略，重新保存時移除。

**RAW12 全域映射採用 4096 個 bin，每個 DN 對應一個 bin。** 每列的偶數與奇數欄分別累計到兩份直方圖，再逐 DN 相加。合併後的原始計數保留給百分位、動態 Gain Limit 與 ISP 擬合使用。裁切和重新分配使用另一份暫存空間。

Clip Limit 設為 0 時直接使用原始計數。啟用時，令 N 為總像素數、U 為裁切前 4096 個 bin 中的非空數量。上限為 `min(N, max(1, round(N × Clip Limit / U)))`，恰好一半時取最近偶數。超額計數只分配給原本非空且未達上限的 bin，容量不足時捨棄剩餘計數。

令 H 為處理後的直方圖。Weighted 逐 DN 累加相鄰權重 `H[i]+H[i+1]`，直接建立 4096 點 RAW12 LUT，保留相鄰 DN 的個別分布。若只有一個非空 bin，初始 LUT 全為 0。其餘場景的最低與最高非空 DN 分別映射至 0 和 4095，範圍外沿用端點值。

每次更新直接使用當次 Weighted CDF 建立曲線並套用 Gain Limit。場景切換時不混入上一張 LUT。

### Weighted Mapping 亮度穩定

Weighted Mapping 在 Gain Limit 後、ISP Tone Curve 擬合前固定執行亮度穩定。背景執行緒使用當前影像的直方圖，排除最暗及最亮各 2% 的像素，計算 RAW 與映射亮度的平均值。映射亮度以 LUT 值除以 16 估算。Hot Memory 補入的計數不參與統計。

首次更新、裁尾後 RAW 平均值與參考相差超過 6 DN，或偵測到換景時，直接採用當次曲線並重建兩個參考值。換景判斷在原始直方圖的 P25、P50、P75 各向兩側取 floor(N/200) 個排名求平均（640×480 時各 3,073 個像素）。至少兩項比上次變動超過 6 DN 時立即換景。若只有四分位距變動超過 12 DN，下一次更新仍相對原參考同方向超過 12 DN 才確認。Hot Memory 共用當次的區間平均值。

單純映射亮度改變不會重設參考。其餘每次 LUT 更新，RAW 參考照常追蹤差值的 1/16。令 d 為當前映射平均亮度與亮度參考的絕對差（Gray）。d ≤ 0.5 時固定亮度參考，仍套用偏移補償。0.5 < d < 2 時以 `(d − 0.5) / 24` 的比例向當前亮度移動，d ≥ 2 時恢復 1/16。持續的小幅變化可留下約 0.5 Gray 的參考偏差。將更新後的亮度參考減去當前平均亮度，換算成整數 LUT 偏移量，限制在 ±128（±8 Gray）。整條 LUT 加上相同偏移並限制在 0～4095。未飽和區間的灰階差維持不變。切換模式或重設 LUT 歷史也會清除參考。

AGC output RAW 與 ISP 擬合共用穩定後的 LUT。Corrected RAW 和 Percentile Linear 不受影響。無獨立 CFG 或選單開關。

### Hot Memory 高溫區記憶

使用 Weighted Mapping 時，Hot Memory 預設開啟。首次看見高溫區之前不補償。以原始 RAW12 直方圖估計門檻 `Q50 + max(8, 3 × (Q50 − Q25))` DN。門檻以上占全畫面 1%～15% 時可建立參考，追蹤期間固定門檻。真實占比達到目前目標時停止補償，可重新記錄符合條件的實際分布。大於 15%、均勻場、少於 100 像素或記憶過期時清除舊參考。若中位數或四分位距相對參考變動超過 `max(8, 參考四分位距)` DN，放棄舊參考並重新判斷。相近直方圖的場景仍可能被當作同一場景。

從最後一次記錄起維持目標 3 秒，再用 10 秒線性衰減。真實高溫計數不足時，僅將差額按各高溫 bin 的正缺口比例補回，並等比例縮小門檻以下的計數。整數餘數跨 bin 傳遞，統計總數維持 N。裁切、計數重新分配及 Weighted CDF 採補償直方圖與其非空數量。原始 RAW、RAW 展開與 81 點擬合權重使用實際資料。非 Adaptive 模式的 Dynamic Gain 上限仍從參考值過渡至實際值。Adaptive Gain 的 P1、P50、P99、P99.9 目標一律取自當前真實直方圖，避免鏡頭回位後仍按先前熱源的跨度限制增益。

開關或有效參數切換及工作區重設會清除記憶。背景執行緒沿用兩份 RAW 統計，工作區新增兩個 4096 格 uint32 陣列（合計 32 KiB）與少量狀態，未新增影像掃描。獨立 Percentile Linear 不受影響。若需恢復原演算法，請設 `agc_weighted_hot_memory_enable=0`。

### Adaptive Gain Limit 與 LUT 灰階差重新分配

Weighted Mapping 啟用時，預設採用 Adaptive Gain，Weighted Mapping 的總開關仍預設關閉。舊 CFG 若沒有新鍵，冷啟動會採用新預設值。若要保留原本的 High／Low／High Span 行為，請明確設定 `agc_weighted_adaptive_gain_enable=0`。獨立的 Histogram P1/P99 Linear 沿用原算法。

1. Hot Memory、Adaptive Gain 和 ISP 擬合共用原始直方圖的一次百分位掃描。Adaptive 的 P1、P99、P99.9 分別以低端第 k、高端第 k、高端第 m 個像素為中心，向兩側各取排名的 10%（向下取整）求平均。k = max(1, floor(N/100))，m = max(1, floor(N/1000))。640×480 時涵蓋 615、615、61 個像素。非 Adaptive 保留單點百分位。
   - N ≥ 100 時，以低端第 2k 個像素同法估計 P2。P1 下限為 P2 − max(6, P50 − P2)，避免孤立冷區佔用過多灰階。Adaptive ISP 擬合共用受保護的低端點，限制在實際最小值至原始 P99 之間。
   - Adaptive Gain 保留端點平滑。在同場景、P99−P1 至少 12 DN 時，P1 每次向目標移動最多 1 + floor((P99 − P1)/64) DN，受當前有效範圍及中位數約束。P99、P99.9 每次向目標移動最多 `1 + floor((上一端點−當前 P1)/64)` DN，端點不得低於前一個百分位。換景、重設或跨度不足時直接使用當次值。
2. 每次更新 LUT 先用整數端點判斷 P99−P1 是否 ≤ 6 DN。此時直接使用 Min，避免除零和放大近均勻畫面的雜訊。其餘情況以 Q14 保留 P99 與 P1 取整前的平均差 S，若仍有端點受移動步長限制，則用當次受限端點的差值。細節目標與除法共用 S，算出基準增益上限 `G=clamp(有效 Target/S,Min,Max)`，再套用低對比保護及變化限制。單位為 Gray/DN。實際輸出跨度取決於 Weighted LUT 和 ISP 擬合。
   - 低對比保護使用當前量測的 Q14 跨度，P1 仍遵守 P2 下限。換景或重設時，以當次測量值初始化參考跨度 R。相同場景中，測量值低於 R 時立即下修 R，高於 R 超過 1 DN 時才將 R 調至測量值減 1 DN。整數跨度 ≤ 6 時 R 重設為 6，此後測量值在 6、7 DN 間反覆變動時，增益維持 Min。
   - R 在 6～12 DN 時使用 `Min+(G−Min)×(R−6)/6`，達 12 DN 時使用完整 G。若整數跨度 ≥ 14 DN，直接離開保護區。這些門檻仍需實機驗證。細節充足、跨度為整數且以預設 2／8／160 初始化時，12～20 DN 使用 8，40 DN 使用 4，80 DN 以上使用 2。
   - 以 Min 1、Max 6、Target 120 且細節充足的畫面為例，當 P1 為 2400，P99 從 2408.5008 變為 2408.4992 時，整數跨度從 9 變為 8。使用小數跨度後，兩次增益上限都接近 3.08 Gray/DN，避免因單一像素變化從 3.50 跳至 2.67。
   - 僅在 6 < S < 48 且可能改變增益時，背景 Worker 每兩次有效更新量一次空間細節。中央寬高各 80% 每 12×12 區域交錯取 8×8，分成四個 4×4 平均值。水平與垂直方向分別比較兩條平行邊，取兩條邊中較小的絕對差，0.75 DN 以下不計，至 1.75 DN 線性增加到 16 分。同向加分、反向扣分。淨分再扣掉 floor(sqrt(32 × 反向分數的平方和)) 作為隨機波動餘量，再除以總滿分。有效票率 ≤4‰ 視為平坦，≥12‰ 保留完整 Target，中間線性內插。少於 96 個取樣區時沿用設定值。
   - 平坦區以 min(設定 Target, 60, 3×S) 為目標，24～48 DN 漸退至設定值。細節權重使用 3/4 歷史，切景或重設後立即重測。Min、Max 及原有增益變化限制仍生效。這只改變映射，不會對 RAW 或顯示像素做時間降噪。
   - 同場景下，基準增益每次更新最多變化前次上限的 1/32（Q8 向上取整，調整步長至少 128 個 Q8 單位，約 0.031 Gray/DN）。整數跨度 ≤ 6 或 S < 12 且新上限較前次下降至少 20% 時立即降低增益。升高增益時仍會限速，對比恢復時間取決於 LUT 更新速率。
   - 冷暖分界以 P50 區間平均值初始化，保留 Q8 精度。分段啟用期間，同一場景的分界變動在 ±0.5 DN 內時維持原值，超出時每次跟隨超出量的 1/4。換景時立即重算。令 C=分界−P1、W=P99−分界，當 C>2W、W>6 DN 且當次 P99−P50>6 DN 時，從冷區移轉部分灰階給暖區。跨越分界的 1 DN 步階依冷暖區各自占比混合斜率，兩側仍受 Min、Max 限制。
   - 移轉量為 `G × min((C−W)/2, C−2W)`，W 在 6～12 DN 之間時乘上 `(W−6)/6`。移轉量不超過 `(G−Min)×C` 或 `(Max−G)×W`。同場景移轉量增加時每次跟隨差額的 1/4，縮減時立即遵守新上限。基準已達 Min 或 Max 時不移轉。此處按全圖直方圖分段，無法區分天空和其他低溫物體。低溫區局部對比會下降。
3. 將當次曲線的相鄰差值轉成 Q8。將各步階適用的 G 乘上 `4095×256/255`，取最近偶數捨入至 RAW12 Q8。對每個差值取 `L=min(OriginalStep,G)`，全曲線被限制的總量為 `E=Σ(OriginalStep−L)`。Adaptive 不疊加 High、Low 或 High Span。
4. Adaptive Gain 固定執行 LUT Redistribution。只在 `P1 < i ≤ P99.9` 分配額外灰階，原本的 Histogram Clipping 與計數重新分配保持獨立。從黑點累加後才取整至 RAW12，不做末端 MinMax 拉伸。
   - 各步階依加權剩餘容量 C 的比例分配，空 bin 也參與。至平滑後的 P99 為止使用 `C=G−L`，超過 P99 至 P99.9 使用 `C=floor((G−L)/2)`（Q8）。只折半額外分配的容量，原始受限步階 L 與後續高灰階補償上限維持不變。分配總量為 `R=min(E,ΣC)`，以 64 位整數傳遞除法餘數。沒有剩餘容量時略過。
5. 中高溫分段增強沿用同一次原始直方圖掃描取得 P85、P90、P97。同場景且跨度至少 12 DN 時，以 Q8 追蹤三個端點差距的 1/4，每次最多移動 1 DN，再按順序限制在 P50～P99。以每個 DN 步階的中點計算額外增益，重疊的百分位略過零寬區間。
   - P85 以下維持原斜率。P85 至 P90 的目標倍率由 1 線性升到 1.25，至 P97 升到 1.75，維持至 P99。其後降至 P99.9 的約 1.35，再用 8 DN 降回 1，避免離群最大值拉長尾端。
   - 額外步階不得超過目前斜率上限至 Adaptive Max 的餘量。P99−P1 ≤ 24 DN 或 P99.9−P50 ≤ 6 DN 時停用，24～34 DN 線性開放。已有空間細節分數時依分數降低平坦場景增強量，36～48 DN 逐步解除這項抑制。
   - 額外總量受 P99.9 距 220 Gray 的餘量和全曲線距 255 Gray 的餘量限制，包含尾端過渡。同場景增加時每次更新補差額的 1/4，減少時立即遵守新上限。換景時直接採用新值。輸出仍會受亮度穩定和 ISP 擬合影響。
6. Adaptive 的 81 點 ISP 曲線依 `x=offset+X/(1<<shift)` 將節點還原至 RAW DN。每段的最大灰階差是有效 RAW12 區間寬度乘該段內最小的 Q8 上限，換回整數時向下取整。Adaptive 展開倍率以 32 倍為上限，此時左側每 1 RAW DN 已有一個節點，可減少細分後的整數捨去誤差。大範圍場景仍會比較全圖與 P1～P99 的候選取樣範圍，極端值可能落在同一端點。
   - 若同場景的候選倍率改變，且上次取樣範圍能涵蓋當次全部輸入，會用最新 LUT 與斜率限制重新擬合上次的倍率及偏移。若加權平方誤差相較新方案多出不超過 `25 × 像素數`（以 RAW12 輸出碼計），沿用原取樣範圍。換景、均勻場或重設時清除倍率歷史。

在 Toolkit 的 **Device Settings → Weighted Mapping** 設定，或在 Serial Terminal 逐行輸入以下指令。使用新版設定清單時需同步更新 Toolkit。變更 Clip Limit、切換 Adaptive Gain 或調整目前模式使用的增益參數會重設亮度參考與高溫區記憶。Adaptive 比對 Min／Max／Target Span。關閉 Adaptive 時，High 為 0 會忽略 Low 和 High Span，High Span 為 0 則忽略 Low。

```text
SET weighted_mapping adaptive_gain_min 2.0
SET weighted_mapping hot_memory_enable 1
GET weighted_mapping hot_memory_enable
SET weighted_mapping adaptive_gain_max 8.0
SET weighted_mapping adaptive_gain_target_span 160
GET weighted_mapping adaptive_gain_target_span
SET weighted_mapping adaptive_gain_enable 1
GET weighted_mapping adaptive_gain_enable
GET weighted_mapping adaptive_gain_min
GET weighted_mapping adaptive_gain_max
```

回到固定 1.4 時，將 `gain_limit_high_span_dn` 設為 0、`gain_limit` 設為 1.4，再關閉 `adaptive_gain_enable`。若停用 Adaptive 且 High Span 非零，則依原始 P99−P1 跨度從 Low 線性插值至 High。Gamma 走獨立 ISP 路徑。

[主機比較與限制](docs/validation/adaptive_gain.md) 保留歷史比較資料。目前測試涵蓋七種場景的 Weighted 固定增益與自適應增益（原表 A、C）。

Weighted Mapping 與 Percentile Linear 每張處理影格都會嘗試提交 RAW12 LUT 計算。背景空閒時提交當前影格，忙碌時沿用最近完成的 LUT。ISP 模式在影格邊界成對切換 Tone Curve 和對應的 RAW 展開範圍。首次啟用時等到第一份可用結果才輸出 AGC 影格。校正或 LUT 演算法參數變更時，沿用目前的 LUT 到新結果可用。載入舊 CFG 時會略過已移除的兩個更新間隔欄位。

Weighted Mapping 與 Percentile Linear 都從預覽降噪前的影像建立直方圖。背景執行緒可直接讀取已完成且連續的原生 DN 或 Q3 校正緩衝區。計算直方圖及 Weighted Mapping 細節時，Q3 樣本會四捨五入並限制在 0～4095，保留原始緩衝區的小數精度。需要匯出、仍持有 VCAP、使用臨時映射或行尾有填充時，改用獨立副本。若預覽打包時已將 Q3 轉為 RAW12，背景執行緒可直接使用該副本。背景執行緒忙碌時仍逐幀更新預覽。

Histogram P1/P99 與 Weighted Mapping 共用動態 RAW 輸入展開。背景執行緒依當次直方圖完整範圍選擇偏移與 2 的次方倍率，預留範圍變動空間，並比較該倍率及其一半倍率的擬合誤差。令 `u=clamp((顯示降噪後的 DN-offset)*gain,0,4095)`，硬體節點 X 的目標值來自 `CPU_LUT(offset+X/gain)`，小數位置使用線性插值。每幀以 `u*16` 寫入 RAWALL，×16 為固定格式倍率。全範圍或常數輸入可維持 offset=0、gain=1。

**Temporal_NR** 在顯示端使用 Mode 4 自適應時間降噪。在 Toolkit 的 **Serial Terminal → Device Settings → Group** 下拉選單中，選取 **Noise** 分類下的 **Temporal_NR**。用 **Setting** 選擇 **Enable** 或 **Strength**，在 **Choice** 選好後按 **Write** 保存。原版 Toolkit v1.9.14 的時間降噪位於 **Display** 分類。UART 在 **CFG Setting → Liveview setting → 3. Temporal_NR**。兩者共用 `temporal_nr_strength`，使用 **Enable → Off** 關閉時間降噪。舊 CFG 未指定時使用 High。

| 選項 | CFG | 內部強度 | 靜止區歷史權重 | 用途 |
|---|---:|---:|---:|---|
| Off | 0 | 0 | 0% | 檢查未經此層處理的預覽 |
| Low | 1 | 30 | 24.22% | 移動或平移時優先跟隨變化 |
| Medium | 2 | 60 | 48.83% | 兼顧動態與靜態畫面 |
| High | 3 | 90 | 73.05% | 延續原有強度，適合固定場景 |

`Enhancement/Noise/Temporal_NR/` 管理一張 640×480 的 Q4 歷史影格（600 KiB）。AGC Off 時使用相同的降噪模組，無需提交 LUT 工作。

**雙核心降噪** 在 Temporal_NR 或 Spatial NR 任一開啟時自動分工。RAW 執行緒和常駐的降噪執行緒起初各處理 240 列，依完成時間調整下一幀的分界，每邊處理 120～360 列。只開一種降噪也適用。兩者都關閉時不喚醒降噪執行緒。若系統只允許一個核心或執行緒建立失敗，RAW 執行緒會自行處理整幀。首次套用此版請在 SDK 的 APP 目錄執行 `make clean && make all`，讓共用影格結構一併重新編譯。

差異不超過 1.5 DN 時使用表中歷史權重，之後逐步減少，達 5.5 DN 時直接使用新值。切換檔位、AGC 模式或校正表後，先用當幀重新建立歷史。手動校正與 BPR 校正擷取期間停用此濾波。

**Spatial NR** 處理同一幀的相鄰像素。請在 Toolkit 的 **Noise → Spatial NR** 選 **Enable** 或 **Strength**，按 **Write** 儲存，下個處理幀生效。UART 對應 **CFG Setting → Liveview setting → 5. Spatial NR**。可用 `GET liveview spatial_nr_strength` 讀取，或用 `SET liveview spatial_nr_strength 2` 設為 Medium。

舊版 CFG 的 `mesh_filter_strength` 仍可載入。如果同一份檔案同時包含新舊欄位，優先使用有效的 `spatial_nr_strength`。下次儲存設定時，只會寫入新欄位。

| 選項 | CFG | 垂直與水平各一次的權重 | 效果 |
|---|---:|---|---|
| Off | 0 | 略過 | 保留未經此層平滑的畫面 |
| Low | 1 | `[1,6,1] / 8` | 輕度平滑，保留較多細節 |
| Medium | 2 | `[1,4,1] / 6` | 兼顧顆粒和細節 |
| High | 3 | `[1,2,1] / 4` | 平滑最強，細節也較柔和 |

Toolkit 中兩種降噪各自使用 **Enable** 開關，**Strength** 只提供 Low、Medium 和 High。關閉後鎖定強度，本次連線再次開啟時沿用上次所選強度。兩者都適用於 Weighted Mapping、Percentile Linear 和 AGC Off。Spatial NR 在時間降噪後、偏移與增益前處理 Q4 像素，邊界複製最外側像素。切換 Spatial NR 不會重設或改寫時間降噪歷史。Spatial NR 每列依強度選擇運算，AGC 關閉或偏移為 0 且增益為 1 時直接輸出降噪後的 Q4。手動校正及 BPR 校正擷取期間會略過兩種降噪。AGC 和兩種降噪都關閉時沿用 GFX 縮放。

UVC 與 MIPI DSI 共用降噪結果。Original、Corrected、AGC Output 匯出及 AGC 統計都保留降噪前的資料。ISP 2D NR、3DNR 和 Percentile Linear 上下限平滑各自控制。比較效果時，固定其餘設定，觀察靜止區的顆粒及邊緣細節。

背景執行緒在展開座標上以直方圖加權擬合左側 65 點及右側 17 點，並為 P1／P99 黑白端各增加相當於 25% 圖素數的擬合權重。節點以受約束區塊最佳化維持單調性、0～4095 輸出範圍及原始 RAW DN 定義的 Gain Limit。偏移、倍率與曲線作為同一份 LUT 結果發布，RAW worker 等上一張完成後才寫曲線與提交下一張。ARM NEON 可用時一次處理 8 個像素，不增加整張影像搬移或逐像素 CPU LUT 查表。Gamma 控制流程維持原樣。背景結果沿用期間，超出展開範圍的像素會飽和至曲線端點。

VideoProc 改用 `HD_VIDEOPROC_PIPE_RAWCAP`，啟動時印出 `VideoProc pipe: RAWCAP (per-frame synchronous IQ)`。對應 SDK 的 RAWALL 在 `ISP_EVENT_IPP_CFGEND` 排程 `ISP_TRIG_IQ_IPP` 背景工作，API 設定成功不代表下一張已使用新曲線；RAWCAP 的 capture flow 在 `ISP_EVENT_IPP_CFGSTART_IMM` 直接執行 `ISP_TRIG_IQ_IPP_IMM`。此變更用來避免新 RAW 展開配上舊曲線，適用整個 VideoProc session，包含 AGC Off，不在線上切換 pipe。若 RAWCAP 設定失敗，初始化直接回報錯誤，不退回非同步 RAWALL。SDK 事件分支與同步呼叫已有來源及主機測試驗證，板端閃動、對比、實際 FPS 與 capture quality 對其他 ISP 階段的影響仍需更新韌體後確認。

Gain Limit 從黑點開始逐 DN 累加受限的灰階差，結果直接供 CPU 查表與 ISP 擬合使用。若場景僅跨 15 DN，且 Gain Limit 固定為 5 Gray/DN，首次建表時輸出範圍最多約 0～75 Gray，畫面可能偏暗。

在 Serial Terminal 輸入 `GET liveview tone_curve`，或在 UART 使用 **Liveview → 7. Read current Tone Curve**，可透過 ISP API 讀回目前開關、模式、Y/V 混合值及左 65／右 17 組手動節點，並顯示 APP 最近成功提交結果的偏移 `normalization_offset_dn` 與倍率 `normalization_gain`。表格的 X 為展開後、乘以 16 前的 normalized RAW12 座標，Y 為 0～4095。回覆會標示手動曲線是否啟用，詳細欄位與讀回限制見 [Tone Curve 讀回](docs/application_command_api.md#tone-curve-讀回)。

LUT 參數修改會保存至 CFG。調整未生效的增益參數時，背景建表會保留亮度參考與高溫區記憶。Histogram／Weighted／Off 可於 RAW frame 邊界切換，並同步 ISP Tone Curve 和清除演算法歷史。切換 AGC 時若 ISP 更新失敗，會保留原 runtime 模式。Weighted Mapping 預設關閉，可由選單或 CFG 啟用。`AGC output RAW` 截圖及錄影使用 CPU 完整 LUT 產生 RAW12。Corrected RAW 位於 AGC 之前。校正或快門操作會重設 Weighted 的亮度參考與高溫區記憶。

用 `python tests/unit/test_weighted_mapping.py` 逐點驗證 Weighted 的 4096 點 LUT，用 `python tests/integration/test_removed_features.py` 驗證 CFG 與 AGC 互斥。實際影像和 FPS 需用目標 SDK 建置並上板確認。

## Gamma

在 Toolkit 的 **Serial Terminal → Device Settings → Gamma** 可調整開關與 Gamma 數值。Liveview 要先成功載入 `/mnt/userdata/isp_atto640_0.cfg`。從 `LIST system settings` 的 Gamma 項目可讀取 `curve`，包含使用中及已保存的設定。

| 操作 | 作用 |
|---|---|
| 調整 Enable、滑桿或數值 | 透過 `IQT_ITEM_GAMMA_PARAM` 即時預覽，不寫檔。數值範圍為 0.10～3.00，間距 0.05 |
| Read | 讀取已儲存的 Gamma 曲線與開關，若與預覽不同，立即套用至 ISP 並同步控制項。保留原有 CFG |
| Write | 同時保存開關與曲線到 ISP CFG 的 `[GAMMA]`，可立即使用，無須重啟 |
| Liveview Restart 或重新開機 | 從 ISP CFG 重新載入，捨棄未保存的預覽 |

選定數值時，SoC 以 `round(1023 × (i/128)^(1/Gamma))` 產生 129 點手動表，RGB 共用一條曲線。僅修改 `[GAMMA]` 內的 `enable`、`mode`、`manual_lut` 和原檔已有的 `manual_separate_enable`。其他區段及註解保留，上一版備份於同一目錄的 `isp_atto640_0.cfg.bak`。`tiffany_thermal.cfg` 不儲存 Gamma。

自動、RGB 分離與不能精確對應數值的 LUT 會顯示 **Custom**。只改開關再按 Write 可保留原曲線。選擇新數值後再次 Write 會以新產生的手動 LUT 取代原設定。上傳整份 ISP CFG 後，須先重啟 Liveview 才能繼續調整，防止舊資料覆蓋新檔案。

UART 的 `VideoProc / ISP → Gamma on/off` 和舊指令 `SET gamma enable` 仍僅影響本次執行。詳見[指令與回覆](docs/application_command_api.md#isp-gamma-曲線)。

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
| `/mnt/userdata/thermal_op/dpc_table.bin` | BPR/DPC table | Toolkit 上傳完成後更新 CPU 補點座標。聯合校正、Liveview 啟動或手動 Reload BPR table 時也會載入 |
| `/mnt/userdata/thermal_op/K_q7.bin` | 固定 NUC gain table（Q7） | 兩點校正或 Toolkit 上傳後成對載入。Liveview 啟動或手動 reload 時也會載入 |
| `/mnt/userdata/thermal_op/B_x8.bin` | 固定 NUC signed additive offset，每格 1/8 DN | 與 K_q7.bin 成對載入 |
| `/mnt/userdata/thermal_op/ffc_shading.bin` | FFC Shading 表 | 校正或 Toolkit 上傳後載入。可用 Toolkit 下載備份 |
| FFC DDR buffer | FFC offset table | shutter frame 更新；不寫檔 |

## 建議上板檢查

1. 啟動後確認 `Liveview: running`。
2. 確認 `/mnt/userdata/tiffany_thermal.cfg` 是否成功載入或建立。
3. 若啟用 NUC，確認 log 出現 `Fixed two-point NUC loaded`；否則 NUC 會保持 off。
4. 執行 FFC，確認關快門取樣後先重開快門，再完成建表。確認 `FFC after reopen` 顯示 `result=0`。正常建表時，只開 Runtime BPR 應看到 `active=detected`，兩者都開則為 `active=total`。若 `added=0` 但 `detected>0`，表示動態點都落在靜態表內，只開 Runtime BPR 仍會補這些點。
5. 驗證 FFC signed offset，至少確認 `2000 + (-10) = 1990`。
6. 在 Toolkit 完成 **Calibrate BPR** 並上傳後，確認 `/mnt/userdata/thermal_op/dpc_table.bin` 為 16,384 bytes。可從 UART 執行 `3. BPR → 1. Reload BPR table` 驗證重載。
7. 停止或離開程式時確認 `raw_pipeline_thread` 正常 join，並檢查 ISP/HDAL cleanup log。

## 已知注意事項

- `Pipeline/liveview.c` 才是目前整合版 liveview owner；不要誤改根目錄舊版 sample。
- NUC 與 FFC 的校正順序維持不變，符合條件時共用一次 GFX 減法。用 `combined_reused` 確認本次量測實際節省的次數。
- BPR 的 `dpc_table.bin` 提供 CPU 補點座標；NUC/FFC table 屬於 thermal RAW 校正，三者用途不同。
- FFC 使用 GFX 的 `MINUS_SHF`、`PLUS_SHF`，需在實機確認 signed offset 與飽和值。
- 命令列 `?` help 的參數順序目前和 source 實際解析順序不一致。
- `hd_gfx_init()`／`hd_gfx_uninit()` 已納入 liveview start/stop；shutter GPIO fd 目前仍沒有公開的 deinit/close 流程。
## USB Virtual COM 控制與 RAW 傳輸

- `GET raw points` 讀取同一張校正後 RAW 的 Min、Max、Center 與原始座標。只在查詢時掃描，`DN = value / counts_per_dn`。詳見 [三點讀值與回覆範例](docs/application_command_api.md#校正後-raw-的-minmaxcenter)。
- `Driver/CDC/cdc.c/.h`：CDC class、DMA/cache、RX worker 與序列化 TX；Stop 先 abort/join RX 並等待 TX，再關閉 USB。
- `Control/VirtualCOM/command.c/.h` 使用 CRLF 分行，每行最多 1024 bytes。一般文字 echo 由 Virtual COM 回覆。
- `Control/VirtualCOM/vcom_protocol.c/.h`：獨立的長度、CRC32 與封包編碼。
- `Control/VirtualCOM/virtual_com.c/.h`：應用程式生命週期的命令 worker，透過既有 CFG／Liveview API 執行操作；獨立於 CDC RX，因此重啟不會讓 RX join 自己。
- `Pipeline/Export/` 在影格有效時複製 RAW，由 `raw_transfer.c` 的背景執行緒送出並等待 PC 保存確認。
- CDC 與 UVC 同時開啟。Liveview Restart 會讓 COM 重新列舉，須在 PC 重新連線。

Toolkit Serial Terminal 會自動 `HELLO`、`LIST system settings`、`GET system status`。韌體回報 36 個 CFG 設定的群組、範圍、保存值與套用方式，另提供 Gamma、快門、CPLD Reset 三項即時設定。Gamma 以 `SET gamma enable 0|1` 控制當前狀態。NUC 兩點校正可從 Toolkit 的 **Calibrate NUC (Two-Point)** 操作，PC 端 BPR 與 TDC 校正可用 **Calibrate BPR** 和 **Calibrate TDC**。UART 提供 BPR 壞點表重載，以及 TDC 操作指引、重載與讀溫。

Toolkit **File Transfer** 支援原樣上傳 Application CFG 與 ISP CFG，目的地對應上表。韌體校驗完整檔案後替換並保留上一版 `.bak`。收到 Saved 後執行 Liveview Restart 套用。

指令、設定清單、RAW 格式與測試方式：[docs/virtual_com_protocol.md](docs/virtual_com_protocol.md)。主機檢查不代表完成 SDK build、USB 列舉或板端傳輸驗證。

"# Novatek_539_Thermal_Camera" 
