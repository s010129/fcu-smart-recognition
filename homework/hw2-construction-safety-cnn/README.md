# 作業 2：工地安全檢查 CNN

把課堂「工地安全檢查 CNN」程式從隨機雜訊改成真實工地照片（Ultralytics Construction-PPE），訓練安全帽分類器，再結合電子圍籬（危險區域多邊形）輸出警報畫面。

**結果：** 測試集準確度 **96.55%**（232 張錯 8 張），「未戴安全帽」與「進入危險區」兩種警報四種情境全部正確觸發。

| 檔案 | 說明 |
| --- | --- |
| [`construction_safety_cnn.ipynb`](construction_safety_cnn.ipynb) | 完整程式：資料前處理、CNN、訓練、電子圍籬判定（執行時會跳出上傳按鈕，上傳 `construction-ppe.zip`） |
| [`report.pdf`](report.pdf) | 實作報告 |

| 混淆矩陣 | 已戴、在危險區外 | 未戴、進入危險區 |
| --- | --- | --- |
| <img src="../../docs/images/hw2-confusion.png" width="260"> | <img src="../../docs/images/hw2-safe.png" width="240"> | <img src="../../docs/images/hw2-alarm.png" width="240"> |

**資料集：** Ultralytics Construction-PPE v1.0.0（2025 年 1 月版，AGPL-3.0），未放在本 repo。
