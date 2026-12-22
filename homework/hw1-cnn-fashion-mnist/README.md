# 作業 1：CNN 參數調整實驗（Fashion-MNIST）

以課堂提供的 CNN 程式（IndustrialCNN）為基礎，逐步調整訓練參數、卷積通道數、正規化方法與網路架構，提高 Fashion-MNIST 測試集準確度。

**結果：** 測試準確度 91.50%（原始程式）→ **95.85%**（Wide ResNet WRN-16-8＋Random Erasing＋label smoothing，80 epochs），錯誤張數 850 → 415。

| 檔案 | 說明 |
| --- | --- |
| [`01_原始程式_baseline.ipynb`](01_原始程式_baseline.ipynb) | 課堂原始程式，5 epochs，91.50% |
| [`02_參數調整版.ipynb`](02_參數調整版.ipynb) | 4 層卷積＋BatchNorm＋資料增強＋OneCycleLR |
| [`03_通道掃描版.ipynb`](03_通道掃描版.ipynb) | 通道 256／512／1024 掃描，再加長訓練 |
| [`04_只改參數版_93.36.ipynb`](04_只改參數版_93.36.ipynb) | 對照組：不改架構只改參數，20 epochs，93.36% |
| [`05_改架構版_WRN_95.85.ipynb`](05_改架構版_WRN_95.85.ipynb) | **最終版**：WRN-16-8＋Random Erasing＋label smoothing，80 epochs，95.85% |
| [`report.pdf`](report.pdf) | 實驗報告 |

<img src="../../docs/images/hw1-accuracy-ladder.png" width="640">
<img src="../../docs/images/hw1-per-class.png" width="640">

**執行環境：** Google Colab，Tesla T4，PyTorch。

## 課程教材

課堂發的教材，版權屬課程授課教師：

- [機器學習與卷積神經網路概論（投影片）](課程教材/機器學習與卷積神經網路概論.pdf)
- [Google Colab CNN 教學操作手冊（notebook）](課程教材/Google_Colab_CNN_教學操作手冊.ipynb)
