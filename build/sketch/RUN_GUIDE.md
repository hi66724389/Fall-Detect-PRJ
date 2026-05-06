#line 1 "D:\\code\\temp\\RUN_GUIDE.md"
# ESP32 跌倒監測執行說明

## 目前狀態

- Python 環境已就緒（Python 3.13）。
- YOLO 模型檔已下載完成：
  - models/yolov8n.pt
  - models/yolov8n-pose.pt
- 鏡頭掃描測試已通過，且可列出有效鏡頭索引。

## 安裝相依套件

請在 D:/code/temp 執行：

c:/python313/python.exe -m pip install -r requirements.txt

## 快速檢查

列出可用鏡頭（不會常駐執行）：

c:/python313/python.exe fall_monitor_server.py --list-cameras --scan-limit 10

只要有看到鏡頭索引，代表腳本可正常啟動。

## 一般啟動（互動式選鏡頭）

c:/python313/python.exe fall_monitor_server.py --select-camera --display --bw-display --bw-snapshot --min-confidence 0.45 --min-person-area-ratio 0.025 --nms-threshold 0.3 --confirm-frames 4

執行行為：
- 顯示可用鏡頭列表。
- 提示你輸入要使用的鏡頭索引。
- 啟動 5000 埠的 HTTP 伺服器。
- 啟動鏡頭偵測執行緒。

## ESP32 傳送端點

ESP32 可使用 POST 傳到：

http://<this-pc-ip>:5000/trigger/fall

健康檢查：

http://127.0.0.1:5000/health

狀態查詢：

http://127.0.0.1:5000/status

## 紀錄與輸出位置

- CSV 紀錄：logs/events.csv
- JSONL 紀錄：logs/events.jsonl
- 快照資料夾：captures/

## 實用模式

1) 不開鏡頭，只接收 ESP32 HTTP 事件：

c:/python313/python.exe fall_monitor_server.py --no-camera

2) 指定鏡頭後端：

c:/python313/python.exe fall_monitor_server.py --select-camera --camera-backend msmf --display

或

c:/python313/python.exe fall_monitor_server.py --select-camera --camera-backend dshow --display

3) 如果預覽視窗在你的裝置上會閃退，可先不開預覽：

c:/python313/python.exe fall_monitor_server.py --select-camera --bw-snapshot

## 常見問題

1) 掃描鏡頭時出現 DSHOW 警告
- 通常不是致命錯誤。
- 請優先使用顯示 readable=yes 的鏡頭索引。

2) 選完鏡頭後程式退出
- 改選列表中的其他鏡頭索引。
- 把後端切換成 msmf。
- 去掉 --display 先排除預覽視窗造成的問題。

3) 沒有產生跌倒事件紀錄
- 先確認鏡頭能穩定持續讀取影格。
- 初期測試可把 min-confidence 調低到 0.35，並將 confirm-frames 降到 3。

## 下一步升級（可選）

若要提高人形/跌倒辨識品質，可把 HOG 流程換成 YOLO 推論：
- models/yolov8n.pt：做人形偵測
- models/yolov8n-pose.pt：做姿態型跌倒判斷

## YOLO 版本專用觀景窗模式

只想預覽鏡頭畫面、不做偵測與記錄，可用：

c:/python313/python.exe fall_monitor_server_yolo.py --preview-only --camera-index 0 --camera-backend msmf

- 按 q 離開觀景窗。
- 可用 --camera-index 指定鏡頭（預設 0）。
- 可用 --camera-backend 指定後端（msmf/dshow/default）。

## YOLO 版本一般啟動

c:/python313/python.exe fall_monitor_server_yolo.py --select-camera --display

## Dual-confirmation window

- You can adjust the time window used to consider an ESP32 trigger and a camera-detected fall as the same (dual-confirmation):

```bash
c:/python313/python.exe fall_monitor_server_yolo.py --select-camera --display --dual-window-seconds 5.0
```

- The overlay will show the latest ESP32 trigger timestamp and the "Last dual-confirmed" timestamp when both signals match within the configured window.

## Separate status window

- If you prefer a dedicated status window (text-only) instead of reading overlays on the camera image, start with `--status-window`:

```bash
c:/python313/python.exe fall_monitor_server_yolo.py --select-camera --status-window
```

- You can combine with `--display` to show both annotated camera and the status window.

- 會啟動 HTTP 伺服器與跌倒偵測。
- --display 會顯示偵測畫面。
- 其他參數同上。

## YOLO 版本即時狀態窗

- 啟動時加上 --display 參數，畫面左上角會即時顯示：
  - 狀態（跌倒/正常）
  - 人數
  - 信心分數
  - 姿態分數（如有）
  - 訊息
  - 最後事件ID、最後影格時間
- 跌倒時狀態列會變紅色。
- 其他參數同上。

範例：

c:/python313/python.exe fall_monitor_server_yolo.py --select-camera --display
