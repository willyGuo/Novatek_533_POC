# NT533 MIPI RAW 傳輸與接收

所有 MIPI 來源固定輸出 **1280×480**。RAW 沒有自訂 Header、測試列或列尾填充。每列 640 個 RAW16 像素各佔兩個位置，先送低位元組，再送高位元組（little-endian）。Normal Video 和 Test Pattern 則把每個顯示像素水平重複一次。

## 切換來源

Toolkit 開啟 **Serial Terminal → Device Settings → Liveview**。先用 **Video Output** 選 **UVC + MIPI DSI**，按 **Write**。再用 **Image Source** 選來源並按 **Write**。按 **Read** 可核對目前作用中的輸出。UART 的 **CFG Setting → Liveview setting** 第 4 項設定輸出路徑，第 6 項設定 MIPI 來源。

| mipi_source | Toolkit | 取樣位置 |
|---|---|---|
| 0 | Normal Video | 1280×480 RGB888 熱影像預覽，保留鏡像與偽彩，每個像素水平送兩次 |
| 1 | Sensor RAW | VCAP 有效 640×480 區，排除 VTEMP_D 尾欄，在校正前取樣 |
| 2 | TDC RAW | TDC 之後、NUC 之前 |
| 3 | NUC RAW | NUC 增益和正負偏移都完成後，尚未執行 FFC |
| 4 | FFC RAW | FFC 與適用的 Shading 之後，尚未執行 BPR |
| 5 | BPR RAW | CPU 補點之後、顯示降噪和 AGC 之前 |

選擇取樣位置不會改變校正開關。關閉某一項、FFC 表還沒準備好，或處理階段直接沿用輸入時，該位置仍可送出資料。影格內沒有校正狀態，請另行記錄實際啟用的校正與來源。校正期間會略過手動校正與 BPR 擷取的影格。僅在本幀要取 NUC RAW 時，才會把原可延後到 FFC 的負偏移提前到 NUC 完成。

在 MIPI DSI Only 或雙輸出但電腦未開啟 UVC 預覽時，若也沒有快照、錄影或校正需求，取到指定階段的 RAW 後就歸還影格。例如選 NUC RAW 時，不再為這張影格執行 FFC、BPR、顯示降噪、AGC 或 VideoProc。

**Image Source** 用分隔線區分一般影像、RAW 和測試圖。雙輸出選 RAW 時，UVC 維持 640×480 MJPEG 熱影像。MIPI DSI Only 會暫停 USB 影像。UVC Only 隱藏 RAW 選項。

從 NUC RAW 直接選 **Test Pattern 7** 或送 `EXEC liveview TEST PATTERN 7`，會保存 `mipi_source=0`，啟用的 UVC 送 640×480 測試圖，MIPI 將同一張圖水平展開為 1280×480 RGB888。此時 `test_pattern=7`，重啟 Liveview 後回到 Normal Video。改選 **BPR RAW** 時會清除圖樣，這時 `test_pattern=0`、`mipi_source_active=5`。再選 **Normal Video** 即可恢復一般熱影像。

例如要保留 UVC 一般影像並在 MIPI 送 NUC RAW，可在 Console 逐條送出下列指令。

```text
SET liveview output_route 2
SET liveview mipi_source 3
GET liveview status
```

改送 BPR 用 `SET liveview mipi_source 5`。恢復正常影像用 `SET liveview mipi_source 0`。來源會存入 APP CFG。UVC 和 MIPI 共用 **Liveview → FPS**，可設為 30 或 60，重啟 Liveview 後生效。舊 CFG 的獨立 RAW 幀率會被忽略，下次保存時移除。兩路從同一批影格取樣，校正停頓、封裝忙碌、提交或接收失敗仍會影響實收幀率。這項設定不改變 DSI 掃描時脈。

## 板端整合

- 此專案的 `Driver/Display/panel.c` 和 `Driver/Display/dispdev_ifdsi.c` 是同一組 Linux NT35510 面板驅動原始碼。在對應 SDK 的工作副本，將這兩份檔放入 `code/hdal/ext_devices/panel/display_panel/disp_ifdsi_lcd1_nt35510/`，沿用 SDK 的 Makefile、panel_ver.c 及公共標頭。以該板的 Linux 設定重建並部署 `disp_ifdsi_lcd1_nt35510.ko` 和完整重編的 APP。APP Only 更新不會替換舊面板模組。
- 開機腳本 `Driver/S10_SysInit2` 已載入此名稱的模組。執行 `cat /sys/module/disp_ifdsi_lcd1_nt35510/parameters/raw_mode` 應看到 N 或 Y。由 APP 在 LCD0 關閉時切換，請勿在顯示中手動改寫。
- 四條資料線使用 DSI Video Mode，線上格式為 RGB888。所有來源共用 1280×480 有效區、1538 水平總長與 512 垂直總長。一般影像、測試圖與五種 RAW 都啟用 YCbCr 轉 RGB。RAW 模式保留中性的 Cb、Cr，關閉顯示 Gamma、限幅、抖色和水平低通。請用新版面板模組驗證完整的 0～255 範圍。
- 切換一般影像與 RAW 時，APP 會關閉 LCD0、設定 `raw_mode` 再重開 LCD0，接收端可能短暫失去同步。切換五個 RAW 來源，或在一般影像和測試圖之間切換，均不需重開 LCD0。
- 一般影像、測試圖與 RAW 都需要新版雙模式面板模組及支援各自時序的接收器。若模組參數不存在、HDAL 回報的輸出尺寸或讀回的輸入格式不符，切換會失敗並嘗試恢復前一個模式。開機無法啟動 DSI，或準備、提交影格連續失敗 30 次時，系統退回 UVC，保留 CFG。若當時正在送 RAW，封裝執行緒會退出並釋放兩個私有暫存。已保存來源可用 `GET liveview mipi_source` 查詢。
- 重寫與目前運作中相同的 DSI 設定，會保留正在封裝的影格和錯誤計數。已退回 UVC 時，排除故障後再按 **Write** 即可重試 DSI。

## 確認切換結果

按 **Write** 後，用 **Read** 或 `GET liveview status` 核對裝置。雙輸出選 BPR RAW 成功時，`liveview=true`、`output_route_active=2`、`mipi_source_active=5`、`mipi_raw_mode=1`。只看 `GET liveview mipi_source` 會得到 CFG 的保存值。

`mipi_raw_mode` 直接讀取目前 Linux 模組的 `raw_mode`，0 為一般影像、1 為 RAW、−1 表示參數不存在、−2 表示讀取失敗或值異常。未啟用 MIPI 時，驅動讀值可能保留上次設定。

| SET 失敗代碼 | 檢查方式 |
|---|---|
| `MIPI_PANEL_MISSING` | 板端找不到 `raw_mode`。確認已載入支援 1280×480 RAW 灰階 RGB888 的 NT35510 模組，並核對上方路徑。 |
| `MIPI_PANEL_UNREADABLE`、`MIPI_PANEL_WRITE_FAILED`、`MIPI_PANEL_VERIFY_FAILED` | 核對 APP 對模組參數的讀寫權限，確認寫入後的讀值。 |
| `MIPI_CAPS_FAILED` | VideoOut 無法取得尺寸。確認資料路徑已開啟，再查詢 `HD_VIDEOOUT_PARAM_SYSCAPS`，並檢查板端 HDAL 錯誤。 |
| `MIPI_OUTPUT_SIZE_MISMATCH`、`MIPI_INPUT_SIZE_MISMATCH` | 回覆的 `width`、`height` 是 VideoOut 報告的實際尺寸。所有來源的輸入與輸出都應為 1280×480。 |
| `MIPI_INPUT_FORMAT_MISMATCH` | 檢查輸入是否為 NV12 且沒有旋轉或鏡射。 |
| `OUTPUT_CFG_RESTART_REQUIRED` | 重啟 Liveview 載入剛上傳的 CFG，再重試。 |
| `OUTPUT_CFG_SAVE_FAILED`、`OUTPUT_CFG_RESTORE_FAILED` | 檢查 CFG 寫入及實際路徑。後者代表原輸出也未能還原。 |

遇到 HDAL 失敗時，`error` 指出失敗步驟，`result` 保存該次的錯誤值。若已恢復正常影像，之後的成功送幀會把 `dsi_error` 清為 0，仍應以當次 SET 回覆判定是否切換成功。

## 每幀資料格式

640×480 的 RAW16 原圖共有 307,200 個像素。每個像素有 2 個位元組，所以每列使用 1,280 個位置，480 列共 614,400 個有效位元組。

NT533 的 RAW16 記憶體順序與傳輸順序一致。取樣時先將有效像素複製到獨立暫存區，背景執行緒再以 `memcpy()` 將整幀寫入 NV12 的 Y 平面，保留原始位元組順序。

| RAW 像素 | 位置 1 | 位置 2 | 位置 3 | 位置 4 | … | 位置 1279 | 位置 1280 |
|---|---|---|---|---|---|---|---|
| 第 1 列 | P1 低 | P1 高 | P2 低 | P2 高 | … | P640 低 | P640 高 |
| 第 2 列 | P641 低 | P641 高 | P642 低 | P642 高 | … | P1280 低 | P1280 高 |
| 第 480 列 | P306561 低 | P306561 高 | P306562 低 | P306562 高 | … | P307200 低 | P307200 高 |

例如前兩個像素是 `0x1234` 和 `0xABCD`，第 1 列開頭的有效資料就是 `34 12 CD AB`。NT533 將這些位元組放在 NV12 的 Y 平面，Cb 和 Cr 固定為 `0x80`。VideoOut 啟用 YCbCr → RGB 轉換，每個位元組預期對應一個灰階 RGB888 像素。以下為十六進位範例。

| MIPI 位置 | 內容 | R | G | B |
|---|---|---|---|---|
| 1 | P1 低 | 34 | 34 | 34 |
| 2 | P1 高 | 12 | 12 | 12 |
| 3 | P2 低 | CD | CD | CD |
| 4 | P2 高 | AB | AB | AB |

接收端從每組 RGB 取出一個位元組，例如每組都取 R，再把相鄰兩個位置合回 RAW16。以下位置從 0 計算，`x` 範圍為 0～639，`y` 範圍為 0～479。輸入 `data` 是已取出有效分量的連續資料。

```c
size_t i = y * 1280 + 2 * x;
uint16_t pixel = (uint16_t)data[i] | ((uint16_t)data[i + 1] << 8);
```

| 輸入格式 | 每幀大小 | 有效資料位置 |
|---|---:|---|
| Y | 614,400 B | 全部位元組 |
| NV12 | 921,600 B | 前 614,400 B 為 Y，後 307,200 B 為固定 0x80 的 UV |
| RGB888 | 1,843,200 B | 每個位置預期為灰階 RGB，R、G、B 等值，取其中一個分量 |

取樣時請保留原值，停用接收端的色彩轉換、插值、縮放與裁切。MIPI 影格沒有來源、校正遮罩、倍率、流水號或時間戳。APP 內部的影格編號和時間戳只交給 VideoOut。若取樣資料經過本機的 Q3 NUC，換算 DN 時才除以 8。例如數值 8000 代表 1000 DN。解碼器一律保留原始 16 位元數值。

## Toolkit 解碼

**版本相容性**　請同步更新 NT533 APP 和接收端。新版 Toolkit 直接依序保存每個像素的低、高位元組。影格沒有位元組順序標記，舊 APP 擷取的高位元組在前資料須使用原版解碼器，否則 `0x1234` 會被讀成 `0x3412`。

先移除 DSI 傳輸協定的封包資訊及接收器額外的列尾填充。從完整影格的第一個位置開始擷取，在 Toolkit 根目錄執行。

```text
python -m thermal_toolkit.mipi_raw capture.bin decoded --format rgb888
```

- 新版 RGB888 的預期結果為 `R=G=B`，解碼器預設取 R。若有兩個分量整幀皆為 `0x80`，工具會取出其餘的分量。`--channel 0`、`1`、`2` 可強制取每組的第一、二、三個位元組，會略過分量一致性檢查，位元組順序維持不變。
- 已取出 Y 時使用 `--format y`，直接讀取 VideoOut 的 NV12 緩衝區時使用 `--format nv12`。
- 每個完整影格各存一份 640×480 little-endian RAW16，第一份命名為 `000000_raw16_640x480.raw`。檔名序號代表接收順序。即使連續掃描的像素完全相同也保留兩份。程式不覆寫現有檔案。
- 請分開擷取不同來源的資料。只靠內容無法可靠辨認來源、重複掃描或遺失影格。可用 `GET liveview status` 確認當前輸出。資料長度正確也無法保證像素值正確。

## 板端驗收

1. 分別以 30 和 60 FPS 重啟 Liveview，選擇雙輸出。依序切換 Normal Video、測試圖與五個 RAW 來源，確認接收端的有效尺寸一直是 1280×480，沒有資訊列。
2. 使用已知輸入或同一影格的參照資料，確認新模組輸出 `R=G=B=原始位元組`。涵蓋 `00`、`01`、`10`、`80`、`EB`、`FE`、`FF` 等數值，檢查是否發生範圍縮放或截斷。即使三個分量相同，也要核對每列首尾及全部 307,200 個還原值。以 `0x1234` 確認先收到 `34`、再收到 `12`。`raw_mode=1` 只代表選用了 RAW 設定，無法區分新舊面板模組。
3. 確認 MIPI 選 RAW 時，UVC 持續顯示正常熱影像。改選測試圖時兩路同時顯示該圖，UVC 為 640×480，MIPI 為 1280×480。
4. 比對接收 FPS、`dsi_submitted`、`dsi_dropped` 和 `mipi_raw_skipped`。RAW 複製、準備或提交失敗可同時出現在後兩個計數中，請勿相加。檢查切換來源、結束 Liveview 與重啟時的緩衝區回收。
