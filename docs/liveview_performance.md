# Liveview 效能量測

## 量測 60 FPS

1. 在 Toolkit 開啟 **UVC → Single UVC Statistic**，選擇 Tiffany Thermal，按 **Start Camera**。先關閉錄影，固定場景、解析度、校正與 Weighted Mapping 設定，等啟動校正結束。
2. 雙擊預覽影像開啟獨立視窗，保持 UVC 接收。到 **Communication → Serial Terminal** 連線到同一台裝置。
3. 輸入 `GET liveview performance`。確認 `configured_fps=60`、`runtime_skip_frames=0`、`agc` 為預期模式。約 10 秒後按 ↑ 再按 Enter 重送。此指令唯讀，不會重設統計或修改 CFG。
4. 第二次有效回覆後，Toolkit 會保留完整 JSON 並顯示 `PERF`，列出區間 FPS、佇列滿、USB 錯誤、校正次數與平均毫秒，無樣本時顯示 `--`。請對照 PC 的 **RX FPS**、**Preview FPS** 與 **GUI skipped**。若期間切換設定、重新開啟相機、校正快門或傳輸 RAW，請另取一段穩定區間比較。另做一次跨越週期校正的長時間測試，以評估實際使用時的暫停。

韌體在 Liveview 啟動時清零計數器，UVC 預覽開關不會清零。只比較同一次啟動、`liveview=true` 且 `started_us` 相同的兩份回覆。`elapsed_ms` 從兩個影像執行緒啟動前開始計時，包含啟動略幀和校正時間。RAW、VideoProc 與 UVC 在不同執行緒執行，讀取邊界可能相差一兩張在途影格。

## 判讀差距

每段 FPS 等於計數差乘以 1000 再除以 `elapsed_ms` 差。例如 10000 ms 內 `processed` 增加 600、`usb_done` 增加 550，代表這段期間 VideoProc 完成 60 FPS，UVAC 完成等待 55 FPS。再查以下欄位區分原因。

| 檢查位置 | 計數與判讀 |
|---|---|
| VCAP | `captured` 是一般預覽流程成功取回的影格數，包含 APP 取樣前的影格。`pull_failed` 是未取到影格的呼叫次數。`capture_gaps` 計算相鄰擷取時間戳超過 25 ms 的次數，不推算遺失幀數。快門校正後重新建立時間戳基準。 |
| RAW | `fps_skipped`、`runtime_skipped` 是兩層主動略幀。`lut_pending` 表示尚無可用 LUT。`submitted` 是成功送入 VideoProc 的張數。剩餘差距也可能來自處理失敗、模式切換或校正。 |
| 校正與 AGC | `combined_reused` 每增加 1 表示該幀重用 NUC／FFC 合併表，省下一次全幅 GFX。`lut_borrowed` 每增加 1 表示一次背景 LUT 工作直接讀取校正輸出，省下 614400 bytes 的輸入複製。這兩個計數都可能包含最終未送出的影格。 |
| VideoProc | `processed` 是已配對的輸出，`unmatched` 是無法和待處理輸入配對的輸出。`no_host` 是未開啟 UVC 預覽而略過顯示處理的張數。`color_failed` 是偽彩處理失敗次數。 |
| JPEG | `jpeg_submitted` 為獲編碼器接受的輸入，`jpeg_completed` 為已配對並歸還碼流的完成數，含未送 USB 的結果。`jpeg_bytes` 是其總位元組數，`jpeg_max_bytes` 為單張最大值。 |
| USB | `queue_full` 是有效預覽期間兩個傳輸緩衝區均忙，因而放棄的 JPEG 張數。`usb_queued` 計算進入佇列的張數。`usb_done` 表示 `UVAC_WaitStrmDone` 成功，`usb_errors` 表示等待失敗。切換主機串流會淘汰舊佇列。實際到達 PC 的張數仍須比對 RX 與 SDK 的 `UVC video TX drop` 訊息。 |

若 `captured` 已偏低，請一起查看 RAW 處理時間與 VCAP 時間戳間隔，因為消費端太慢也會拉低取幀數。若 `queue_full` 持續增加，優先觀察 USB 等待分布與 JPEG 大小。若 RX 達標而 Preview 偏低，再查 PC 端繪圖與額外視窗。

## 耗時欄位

`timing_us` 各段包含累計樣本數 `count`、累計微秒 `total` 和本次啟動後最長微秒 `max`。區間平均毫秒為兩次 `total` 的差除以 `count` 的差，再除以 1000。樣本數未增加時沒有區間平均值。`max` 是累計峰值，無法相減取得區間峰值。

| 欄位 | 範圍 |
|---|---|
| `pull` | 一般預覽取幀，含等待影格和失敗的呼叫 |
| `correction` | 取得校正鎖、TDC、NUC、FFC 到完成校正，含需要時的建表 |
| `agc` | AGC 輸入同步、提交或取回 LUT、準備 RAWALL 和輸出同步。背景執行緒獨立計算 LUT 的時間未計入 |
| `isp_wait` | 送出前等待上一張 VideoProc 完成，含無須等待的快速路徑 |
| `tone` | 檢查與套用 Tone Curve，包含沿用目前設定的情況 |
| `raw` | 成功取幀後直到成功送入 VideoProc，包含上述校正、AGC、等待、曲線與可能的匯出工作 |
| `calibration` | 手動或自動快門校正流程，含 Shading 和失敗的嘗試 |
| `isp` | 登記輸入到配對輸出被取回，包含送入與排程時間 |
| `mirror`、`pseudo` | 鏡像處理與偽彩呼叫，灰階直通也會計入 `pseudo` |
| `jpeg` | 送編碼前到配對碼流歸還，含必要的 JPEG 複製 |
| `usb` | 交給 UVAC 到成功完成等待，不含在傳輸佇列中排隊的時間 |

60 FPS 的平均出幀間隔為 16.67 ms。各段會重疊執行，且 `raw` 已包含多個子項，請分別比較耗時與計數，避免把各段相加當作出幀間隔。
