# 作業 2：工地安全檢查 CNN

把課堂「工地安全檢查 CNN」程式從隨機雜訊改成真實工地照片（Ultralytics Construction-PPE），訓練安全帽分類器，再結合電子圍籬（危險區域多邊形）輸出警報畫面。

**結果：** 測試集準確度 **96.55%**（232 張錯 8 張），「未戴安全帽」與「進入危險區」兩種警報四種情境全部正確觸發。

| 檔案 | 說明 |
| --- | --- |
| [`01_construction_safety_cnn_1000epochs.ipynb`](01_construction_safety_cnn_1000epochs.ipynb) | **報告採用的版本**：1000 epochs、AdamW＋cosine 學習率，依驗證集挑權重（第 580 個 epoch，驗證 92.28%），測試集 96.55%，含執行輸出 |
| [`02_早期版_30epochs.ipynb`](02_早期版_30epochs.ipynb) | 較早的 30 epochs 版本（執行時會跳出上傳按鈕，上傳 `construction-ppe.zip`），未含輸出 |
| [`report.pdf`](report.pdf) | **實作報告**（對應 01 的 1000 epochs 版本） |
| [`report_早期版_30epochs_96.98.pdf`](report_早期版_30epochs_96.98.pdf) | 早期 30 epochs 版本的報告（測試集 96.98%，依測試集挑權重） |

| 混淆矩陣 | 已戴、在危險區外 | 未戴、進入危險區 |
| --- | --- | --- |
| <img src="../../docs/images/hw2-confusion.png" width="260"> | <img src="../../docs/images/hw2-safe.png" width="240"> | <img src="../../docs/images/hw2-alarm.png" width="240"> |

**資料集：** Ultralytics Construction-PPE v1.0.0（2025 年 1 月版，AGPL-3.0），未放在本 repo。

## 課程教材

課堂發的教材，版權屬課程授課教師：

- [工地安全檢查實作範例（投影片）](課程教材/工地安全檢查實作範例.pdf)
- [工地安全檢查 CNN 實作操作手冊（notebook）](課程教材/工地安全檢查_CNN_實作操作手冊.ipynb)

課堂另外提供的「安全帽／背心 dataset」有資料集本身的授權，不放在這裡。
