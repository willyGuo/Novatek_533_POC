# NT533 MIPI RAW 傳輸與接收

所有 MIPI 來源固定輸出 **1280×480 RGB888**，沒有自訂 Header、測試列或列尾填充。每列的 640 個原始像素各佔兩個傳輸位置，從 1 開始編號。

| 來源 | 位置 1 | 位置 2 | 位置 3 | 位置 4 | … | 位置 1279 | 位置 1280 |
|---|---|---|---|---|---|---|---|
| Normal Video、Test Pattern | 黑 | P1 | 黑 | P2 | … | 黑 | P640 |
| RAW16 | P1 低 | P1 高 | P2 低 | P2 高 | … | P640 低 | P640 高 |

**Normal Video 和 Test Pattern** 每對先送 `00 00 00`，再送完整的 RGB。例如 P1 為紅色、P2 為綠色時，前 12 個位元組為 `00 00 00 FF 00 00 00 00 00 00 FF 00`。接收端每 6 個位元組取後 3 個，可還原 640×480。RAW 需保留兩個位置，依低位元組在前的順序合併。

## 切換來源

Toolkit 開啟 **Serial Terminal → Device Settings → Liveview**。先用 **Video Output** 選 **UVC + MIPI DSI**，按 **Write**。再用 **Image Source** 選來源並按 **Write**。按 **Read** 可核對目前作用中的輸出。UART 的 **CFG Setting → Liveview setting** 第 4 項設定輸出路徑，第 6 項設定 MIPI 來源。

| mipi_source | Toolkit | 取樣位置 |
|---|---|---|
| 0 | Normal Video | 保留鏡像與偽彩，偶數位置依序放入原圖像素 |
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

## CPLD Reset 時序

NT533 透過 `L_GPIO(3)`（`/dev/gpiochip0` 第 163 線）控制 DSI 轉 CSI 的 CPLD。Low 代表重置，High 代表解除重置。

### 自動模式

1. APP 啟動時預設為 AUTO，以 Low 取得 GPIO。UVC Only 或 DSI 尚未成功提交影格時，持續保持 Low。
2. 一般影像、Test Pattern 或 RAW 的第一幀使 `hd_videoout_push_in_buf()` 回傳 `HD_OK` 時，背景計時器開始計時，100 ms 後輸出 High。計時期間照常送幀，佇列滿和提交失敗都不會啟動計時。
3. DSI Only 和雙輸出互切，或切換影像來源，均保留原計時與電位。關閉 DSI、停止 Liveview 或因佇列持續滿載而重啟 LCD0 時，取消計時並拉 Low。重新啟動後，以新一輪首幀成功提交為準。

若 APP 啟動時未取得 GPIO，UVC 仍可使用，啟用 DSI 或設定 Reset 時會重試。若自動拉 High 失敗，後續送幀會回報錯誤，沿用連續 30 次失敗後退回 UVC 的處理。

### 手動測試

可以在 DSI 停止時先由 UART 或 Virtual COM 設定電位。切換模式不會重啟影像串流。手動設定成功會取消待執行的自動切換。DSI 和 Liveview 啟停、LCD0 背景復原、切換來源或重新連接 Virtual COM 都會保留手動電位。正常結束 APP 時會嘗試拉 Low 再釋放 GPIO。手動模式不寫入 CFG。

| UART 的 Liveview → 8 | Virtual COM 指令 | 結果 |
|---|---|---|
| 1. Auto | `SET cpld reset AUTO` | 回到本輪 DSI 的自動時序 |
| 2. Force LOW | `SET cpld reset LOW` | 立即拉 Low 並維持重置 |
| 3. Force HIGH | `SET cpld reset HIGH` | 立即拉 High 並解除重置 |
| 查看選單狀態 | `GET cpld reset` | 查詢模式、軟體記錄的電位和計時狀態 |

例如先設 LOW 再開始送 DSI，第 500 ms 手動設 HIGH，可觀察 NT539 能否開始收幀。此時切回 AUTO 會保持 High。若首幀提交後第 30 ms 就切回 AUTO，腳位會保持或回到 Low，等剩餘約 70 ms 後拉 High。未送出第一幀或已停止 DSI 時切回 AUTO 會拉 Low。

板端請先確認 pinmux，以及 APP 取得 GPIO 前的上電電位。100 ms 從 HDAL 接受影格起算。可用示波器比對 DSI 訊號與 Reset 上升緣，並在 NT539 確認 CSI 收幀，兩端實際時序需以量測為準。

## 板端整合

- 此專案的 `Driver/Display/panel.c` 和 `Driver/Display/dispdev_ifdsi.c` 是同一組 Linux NT35510 面板驅動原始碼。在對應 SDK 的工作副本，將這兩份檔放入 `code/hdal/ext_devices/panel/display_panel/disp_ifdsi_lcd1_nt35510/`，沿用 SDK 的 Makefile、panel_ver.c 及公共標頭。以該板的 Linux 設定重建並部署 `disp_ifdsi_lcd1_nt35510.ko` 和完整重編的 APP。APP Only 更新不會替換舊面板模組。
- 開機腳本 `Driver/S10_SysInit2` 已列入面板及 `nvt_fb.ko`。APP 依 `mipi_source` 選擇資料來源，面板共用一組輸出設定。
- 四條資料線使用 DSI Video Mode。所有來源共用 1280×480 有效區、1538 水平總長與 512 垂直總長。面板啟用 YCbCr 轉 RGB，關閉顯示端 Gamma、限幅、抖色和水平低通。前端 ISP Gamma 和偽彩沿用原設定。啟用 LCD0 後，唯讀參數 `/sys/module/disp_ifdsi_lcd1_nt35510/parameters/full_range` 應為 `Y`，表示色彩轉換、限幅、顯示 Gamma、DSI 時鐘與時序設定和 TX 啟動均已成功。線上數值仍須由接收端核對。
- 一般灰階（`pseudo_color_mode=0`）和測試圖只讀取每列的 640 個 Y 值，依序寫成 `0 Y1 0 Y2 … 0 Y640`。每次取得新的共用緩衝區時，APP 將全部 307,200 個 UV 位元組填為 128。相同測試圖可重用已展開的影格。UVC 繼續使用原本的 640×480 影像。
- 偽彩模式 1～3 重複每個 Y 和每組 UV，使用 FB0 將每對的第一個像素蓋黑。首次準備偽彩時配置 1,228,800 bytes，FB_INIT 後交錯寫入 ARGB4444 的 `0xF000`（不透明黑）與 `0x0000`（透明）。切回灰階、測試圖或 RAW 時停用遮罩，關閉 MIPI 才釋放。
- 選擇 **Image Source** 時 LCD0 持續開啟。APP 在進入 RAW 時啟動封裝執行緒，離開時停止。從 RAW 直接切至測試圖時，儲存 CFG 期間暫停提交一般影像到 MIPI，UVC 可繼續送預覽。來源切換成功後，尚未提交的舊來源影格會被略過。VideoOut 可能仍在掃描已提交的影格，且 FB0 的變更與畫面更新未同步到同一個垂直同步訊號。接收端應等畫面穩定再擷取新來源。
- 若模組參數不存在、切換輸出時 FB0 設定失敗，或 HDAL 回報的尺寸或輸入格式不符，APP 拒絕切換並嘗試保留原來源。預覽中切換偽彩或測試圖時，APP 會在提交影格前調整遮罩。若提交失敗，會嘗試恢復上一幀的遮罩狀態。
- 僅當 `hd_videoout_push_in_buf()` 回傳 `HD_ERR_OVERRUN`（`-55`）時，才計為佇列滿。偶發時略過當幀。連續滿 2 秒，APP 會在背景重啟 LCD0 並沿用目前來源。成功提交、其他錯誤，或兩次嘗試間隔超過 1 秒，都會重新計時。重啟成功會增加 `dsi_restarts`，請再確認 `dsi_submitted` 和接收端畫面持續更新。
- 開機無法啟動 DSI、背景復原失敗，或其他準備、提交錯誤連續發生 30 次時，系統退回 UVC 並保留 CFG。若當時正在送 RAW，封裝執行緒會退出並釋放兩個私有暫存。已保存來源可用 `GET liveview mipi_source` 查詢。
- 重寫與目前運作中相同的 DSI 設定，會保留正在封裝的影格和錯誤計數。已退回 UVC 時，排除故障後再按 **Write** 即可重試 DSI。

## 確認切換結果

按 **Write** 後，用 **Read** 或 `GET liveview status` 核對裝置。雙輸出選 BPR RAW 成功時，`liveview=true`、`output_route_active=2`、`mipi_source_active=5`、`test_pattern=0`。只看 `GET liveview mipi_source` 會得到 CFG 的保存值。

當 `output_route_active=0` 時，MIPI 未啟用。啟用 MIPI 後，若 `mipi_source_active=0`，用 `test_pattern` 區分一般影像（0）與測試圖（1～10）。來源為 1～5 時，依上表判斷 RAW 階段。

| SET 失敗代碼 | 檢查方式 |
|---|---|
| `CPLD_RESET_FAILED` | 確認 `L_GPIO(3)` 的 pinmux、GPIO 使用權限及是否被占用。若已取得 GPIO，檢查計時執行緒是否能啟動。 |
| `MIPI_CAPS_FAILED` | VideoOut 無法取得尺寸。確認資料路徑已開啟，再查詢 `HD_VIDEOOUT_PARAM_SYSCAPS`，並檢查板端 HDAL 錯誤。 |
| `MIPI_OUTPUT_SIZE_MISMATCH`、`MIPI_INPUT_SIZE_MISMATCH` | 回覆的 `width`、`height` 是 VideoOut 報告的實際尺寸。所有來源的輸入與輸出都應為 1280×480。 |
| `MIPI_INPUT_FORMAT_MISMATCH` | 檢查輸入是否為 NV12 且沒有旋轉或鏡射。 |
| `MIPI_FULL_RANGE_REQUIRED` | 啟用或切換 MIPI 時無法確認完整數值範圍。確認新版模組已載入，且 LCD0 開啟時 `cat /sys/module/disp_ifdsi_lcd1_nt35510/parameters/full_range` 回傳 `Y`。關閉 LCD0 後回傳 `N` 屬正常現象。 |
| `MIPI_OSD_FORMAT_FAILED`、`MIPI_OSD_SIZE_FAILED`、`MIPI_OSD_ALPHA_FAILED` | 檢查 LCD0 的 FB0 能否使用 ARGB4444、1280×480 及逐像素透明度。 |
| `MIPI_OSD_READ_FAILED`、`MIPI_OSD_LAYOUT_MISMATCH` | 確認 FB0 讀回格式與尺寸正確，原點為 (0,0)，未縮放。 |
| `MIPI_OSD_ALLOC_FAILED`、`MIPI_OSD_FLUSH_FAILED` | 檢查 DDR0 是否有連續空間及快取操作是否成功。 |
| `MIPI_OSD_INIT_FAILED`、`MIPI_OSD_ENABLE_FAILED`、`MIPI_OSD_DISABLE_FAILED` | 檢查 `nvt_fb.ko` 是否載入、FB0 是否已被占用，以及圖層開關的讀回值。 |
| `MIPI_VIDEO_RELEASE_FAILED` | 切到 RAW 前無法歸還影像緩衝區。檢查 VB 的映射與釋放錯誤，再重試切換。 |
| `DSI_STOP_FAILED` | 關閉失敗，原設定保留。查看 `output_route_active` 確認實際路徑。 |
| `DSI_STOP_RESTORE_FAILED` | MIPI 已停止，清理或重開原路徑失敗。CFG 保留原設定，運行中退回 UVC。檢查板端錯誤後重試。 |
| `OUTPUT_CFG_RESTART_REQUIRED` | 重啟 Liveview 載入剛上傳的 CFG，再重試。 |
| `OUTPUT_CFG_SAVE_FAILED`、`OUTPUT_CFG_RESTORE_FAILED` | 檢查 CFG 寫入及實際路徑。後者代表原輸出也未能還原。 |

遇到 HDAL 失敗時，`error` 指出失敗步驟，`result` 保存該次的錯誤值。若已恢復正常影像，之後的成功送幀會把 `dsi_error` 清為 0，仍應以當次 SET 回覆判定是否切換成功。

## RAW 每幀資料格式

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
2. 使用已知輸入或同一影格的參照資料，確認新模組輸出 `R=G=B=原始位元組`。涵蓋 `00`、`01`、`10`、`80`、`EB`、`FE`、`FF` 等數值，檢查是否發生範圍縮放或截斷。即使三個分量相同，也要核對每列首尾及全部 307,200 個還原值。以 `0x1234` 確認先收到 `34`、再收到 `12`。
3. 送 `EXEC liveview TEST PATTERN 5`。每列取出 640 組資料，每組長度為 6 bytes。第 x 組從 0 開始計算，預期為 `00 00 00 v v v`，其中 `v = x % 256`。例如第 1 組全零，第 2 組為 `00 00 00 01 01 01`，最後一組為 `00 00 00 7F 7F 7F`。核對全部 480 列，特別留意 0、1、254、255 的邊界。
4. 切回 Normal Video 並開啟偽彩，檢查全幀 307,200 個奇數位置的 R、G、B 是否全部為 0。偶數位置應保留色彩和方向。切換 RAW 後用包含非零低位元組的資料確認遮罩已解除，UVC 持續顯示正常熱影像。
5. 在同一次 Liveview 讀兩次 `GET liveview status`，比較接收 FPS 和各計數的增量。`dsi_submitted` 是 HDAL 接受的次數，`dsi_overruns` 是 `dsi_dropped` 中送幀佇列已滿的次數。記錄 `dsi_restarts` 的增量以辨識非預期的重啟。RAW 複製、準備或提交失敗也可能計入 `mipi_raw_skipped`，請勿相加。
6. 反覆切換 Normal Video → BPR RAW → Test Pattern 5 → NUC RAW → Normal Video。再以 RAW 啟動 Liveview，首次切回一般影像。檢查接收端持續同步、遮罩的奇偶位置和停止後的記憶體回收。
7. 使用獨立電源，雙輸出且 UVC 正在預覽時拔掉 USB。用接收端檢查畫面更新及同步，接回後重新開啟預覽。分別以熱影像、測試圖及 RAW 重複測試。靜態測試圖需用接收端的幀計數確認傳輸，重連後核對 `output_route_active=2` 及來源。

### 檢查接收端擷取檔

從 MIPI 接收端匯出連續的 RGB888 有效資料，每幀 1,843,200 bytes，先去除封包和列尾填充。在韌體專案根目錄執行下列指令。第一行檢查 Test Pattern 5 的全部位置，第二行只檢查一般影像的奇數位置，偶數位置的偽彩另以原圖比對。

```sh
python tests/integration/check_mipi_video.py pattern5.rgb --pattern5
python tests/integration/check_mipi_video.py normal.rgb
```

工具會列出第一個不符的影格、列、像素位置（均從 1 開始）和 RGB 值。請使用實際線路擷取檔。一般灰階與測試圖的 NV12 已在 Y 平面交錯寫入零值，偽彩則由 LCD0 疊加遮罩。UVC 和 RAW 保留各自的排列。
