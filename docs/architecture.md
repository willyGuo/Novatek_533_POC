# 韌體架構與修改指南

## 如何追蹤一張影格

1. `Pipeline/liveview.c` 建立資源、啟動工作執行緒，停止時先讓執行緒結束，再清理設備與記憶體。啟動失敗時也要走相同的清理流程。
2. `Pipeline/Input/video_capture.c` 設定 VCAP 並取幀。`atto640_input.c` 依實際列距處理 648 欄輸入。每列前 640 欄供影像使用，略過 4 欄，末 4 欄交由 `Device/SensorTemp/vtemp_d.c` 處理。影像輸出與匯出維持 640×480。
3. `Pipeline/Processing/raw_pipeline.c` 決定該幀是否需要校正、產生預覽或複製 RAW。校正數學在 `Correction`，快門與取樣順序在 `Pipeline/Calibration`。更換校正表時須同步檢查歷史影格和 LUT 何時清空。
4. `Pipeline/Processing/tone_control.c` 協調 LUT 與 ISP 曲線。`Enhancement/AGC/agc_lut_worker.c` 負責背景更新，`agc_tone_fit.c` 負責曲線擬合。AGC 統計取自降噪前的影像。`Enhancement/Preview/preview_pack.c` 使用當幀的強度設定，依序套用 Temporal_NR、Spatial NR 及顯示增益。Spatial NR 直接讀取當幀剛寫入的 Q4 歷史，時間降噪關閉時每個執行緒改用三列暫存。NEON 路徑將垂直濾波的結果留在暫存器，直接用於水平濾波。關閉 Spatial NR 時，直接在輸入迴圈套用顯示增益。
5. `Pipeline/Processing/display_pipeline.c` 處理 VideoProc 輸出，經 `Pipeline/Output/output_route.c` 選擇 UVC、MIPI DSI 或雙輸出。輸出設備特有的啟停與送幀放在各自的資料夾。

## 影格與匯出

- `Enhancement/Noise/nr_worker.c` 隨串流建立一個降噪執行緒。RAW 執行緒每幀只呼叫一次 `temporal_nr_begin()`。啟用 Spatial NR 時先算出分界兩列的 Q4 輸入，兩邊共用這兩列，讓每個像素的歷史只更新一次。上下區都完成後才設定 `preview.ready`，再同步快取並交給 ISP。停止時先結束 RAW 與降噪執行緒，再釋放歷史影格和預覽緩衝區。
- `Pipeline/Buffer/frame_lease.h` 記錄影格是否仍待歸還。送入硬體後，要等對應的完成訊號才能重用。歸還失敗時保留原描述以便重試。
- `buffer_pool.c` 建立共用記憶體池，`thermal_buffer.c` 管理校正及預覽緩衝區，`raw_buffer.c` 處理 CPU 映射與有效列複製，`frame_sync.c` 處理影格同步。
- `Pipeline/Export/snapshot.c` 與 `recording.c` 分別負責快照及錄影，共用 `raw_transfer.c` 的背景傳輸。先複製仍有效的來源，交給背景執行緒傳送。PC 回覆保存成功後才增加已存張數。
- 控制端用 `raw_export_status()` 一次取得錄影狀態。避免在組合 JSON 或等待 USB 傳輸時長時間持有匯出鎖。`capture_busy` 和 `recording` 是兩個獨立欄位。

## 新增一個可保存的參數

1. 在 `Config/config_settings.def` 加入穩定的指令編號、模組、參數、CFG 鍵值、套用時機與範圍。這份表供 `config_schema.c` 和 `Control/API/application_command.c` 共用。保留現有編號。
2. 在 `Config/config_view.h` 加入欄位，在 `config_defaults.c` 處理舊 CFG 缺少該鍵時的預設值。`config_schema.c` 負責字串解析與限制，`config_apply.c` 負責套用，`app_config.c` 負責讀寫與保存。更新連動欄位時應一次保存，失敗則復原。
3. 同步 `Config/Profiles` 的適用範本、`Control/Menu`、[指令文件](application_command_api.md) 和 Toolkit 的指令對照與控制項。板端主設定檔仍是 `/mnt/userdata/tiffany_thermal.cfg`。
4. 執行 `tests/run_tests.py`，涵蓋命令讀寫、無效輸入、保存失敗與重啟載入。主機測試可用 `tests/mocks` 替代硬體，優先直接編譯模組。部分 HDAL 整合測試仍由 `tests/integration/firmware.py` 選取函式進行模擬。

## 建置與上板

在 Novatek Linux SDK 的 APP 目錄執行 `make clean && make all`。`Driver/Sensor/ATTO640/sen_atto640.c` 由 SDK 感測器驅動專案另行編譯。調整 APP 內的暫存器讀寫時，請先查看 `Device/Sensor/ATTO640/atto640_register.c`。

上板後應檢查啟停、30／60 FPS、VTEMP_D、兩種降噪各自切換及 FFC。分別測試 UVC、DSI 與雙輸出下的快照、錄影、取消和重啟。確認輸出正常，且沒有影格未歸還或重複歸還。
