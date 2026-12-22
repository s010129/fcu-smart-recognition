<div align="center">

# 智慧辨識檢測與應用 · 課程作品集

**逢甲大學 115 學年度第 1 學期｜電機三甲｜林澤毅**

作業程式、課堂練習、期末專題（跌倒偵測識別）與課程教材

[![Python](https://img.shields.io/badge/Python-3.10+-3776AB?logo=python&logoColor=white)](#)
[![PyTorch](https://img.shields.io/badge/PyTorch-CNN-EE4C2C?logo=pytorch&logoColor=white)](#)
[![Google Colab](https://img.shields.io/badge/Colab-T4%20GPU-F9AB00?logo=googlecolab&logoColor=white)](#)
[![MATLAB](https://img.shields.io/badge/MATLAB-Computer%20Vision-0076A8)](#)
[![YOLO](https://img.shields.io/badge/Ultralytics-YOLO-111F68)](#)
[![JavaScript](https://img.shields.io/badge/JavaScript-Web%20App-F7DF1E?logo=javascript&logoColor=black)](final-project/web)
[![Live Demo](https://img.shields.io/badge/Demo-pose--detector--six.vercel.app-000000?logo=vercel&logoColor=white)](https://pose-detector-six.vercel.app)

<img src="docs/images/fall-detection-og.png" width="720" alt="跌倒偵測系統畫面">

</div>

## 目錄

| 類別 | 內容 | 重點成果 | 連結 |
| --- | --- | --- | --- |
| 作業 1 | CNN 參數調整（Fashion-MNIST） | 測試準確度 91.50% → **95.85%**；附課程教材 | [homework/hw1-cnn-fashion-mnist](homework/hw1-cnn-fashion-mnist) |
| 作業 2 | 工地安全檢查 CNN（安全帽辨識＋電子圍籬） | 測試準確度 **96.55%**，四種警報情境全部正確；附課程教材 | [homework/hw2-construction-safety-cnn](homework/hw2-construction-safety-cnn) |
| 練習 0921 | GPU 環境與 YOLO 物件偵測入門 | Colab T4 跑 YOLO 偵測、OpenCV 影像處理；附課程教材、CUDA／cuDNN 下載連結 | [practice/0921-gpu-yolo-intro](practice/0921-gpu-yolo-intro) |
| 練習 1012 | 影像資料蒐集、標註與 YOLO 資料集 | 自建 coffee_mug 資料集（YOLO 格式）；附課程教材 | [practice/1012-image-dataset-yolo](practice/1012-image-dataset-yolo) |
| 練習 1116 | 相機校正（MATLAB） | 手機棋盤格照片 10 張、校正參數、MATLAB 入門之旅證書；附 testCNN 範例 | [practice/1116-camera-calibration](practice/1116-camera-calibration) |
| 練習 1123 | 3D 視覺：Shape from Shading 與相機投影 | 月球隕石坑與肖像的 3D 重建、花瓶剛體運動投影；附課程教材與範例程式 | [practice/1123-3d-vision-matlab](practice/1123-3d-vision-matlab) |
| 練習 1130 | 3D Structure from 2D Motion | PnP 位姿估計、視覺里程計（課程教材與範例程式） | [practice/1130-3d-structure-from-motion](practice/1130-3d-structure-from-motion) |
| 練習 1130–1214 | 影像定位（黃清輝老師） | 自駕車與 UAV 影像定位、車輛定位系統技術（課程教材） | [practice/1130-1214-image-localization](practice/1130-1214-image-localization) |
| 上課筆記 | 09/21–10/19 課堂操作截圖 | 環境部署、YOLO 推論、perceptron 練習 | [practice/上課筆記_0921-1019.pdf](practice/上課筆記_0921-1019.pdf) |
| 課程教材 | 課程說明、進度與小專題題目、第一堂課 | 各授課教師的開場講義 | [course-materials](course-materials) |
| 期末專題 | 跌倒偵測識別（瀏覽器端姿勢估計） | 9 種模型 × 2,017 部影片評估，F1 最高 77.76% | [final-project](final-project) |

## 期末專題：跌倒偵測識別

用一般鏡頭在瀏覽器裡即時偵測每個人的 17 個關節，用 5 條關鍵點規則判斷跌倒，再用兩段式警報減少誤報。影像都在使用者的裝置上運算，不會上傳。

- **線上成果網頁：** https://pose-detector-six.vercel.app
- **網頁程式：** [final-project/web](final-project/web)
- **成果海報：** [A0 海報](final-project/docs/成果海報_A0.pdf)
- **示範影片：** [示範影片（2 分 30 秒，無聲、有字幕）](final-project/docs/示範影片_跌倒偵測.mp4)
- **報告與簡報：** [期末報告簡報](final-project/docs/期末報告簡報.pdf)、[專題完整報告](final-project/docs/專題完整報告.pdf)、[專題摘要](final-project/docs/專題摘要.pdf)、[程式碼介紹簡報](final-project/docs/程式碼介紹簡報.pdf)、[進度報告簡報 v3](final-project/docs/專題進度報告簡報_v3.pdf)

| 9 種模型的混淆矩陣 | F1-score 比較 |
| --- | --- |
| <img src="docs/images/fp-confusion-9models.png" width="420"> | <img src="docs/images/fp-f1.png" width="420"> |

## 作業成果一覽

| 作業 1：各版本準確度 | 作業 2：警報畫面 |
| --- | --- |
| <img src="docs/images/hw1-accuracy-ladder.png" width="420"> | <img src="docs/images/hw2-alarm.png" width="300"> |

## 資料夾結構

```
fcu-smart-recognition/
├── homework/                          作業
│   ├── hw1-cnn-fashion-mnist/         CNN 參數調整（Fashion-MNIST）
│   │   ├── 01–05_*.ipynb              5 個版本的 notebook
│   │   ├── report.pdf                 實驗報告
│   │   └── 課程教材/                  CNN 投影片、Colab 操作手冊
│   └── hw2-construction-safety-cnn/   工地安全檢查 CNN
│       ├── 01–02_*.ipynb              1000 epochs 版、早期 30 epochs 版
│       ├── report*.pdf                實作報告（正式版、早期版）
│       └── 課程教材/                  工地安全投影片、CNN 操作手冊
├── practice/                          課堂練習
│   ├── 上課筆記_0921-1019.pdf
│   ├── 0921-gpu-yolo-intro/           GPU 與 YOLO 入門、CUDA／cuDNN 連結、課程教材
│   ├── 1012-image-dataset-yolo/       影像蒐集、標註與 YOLO 資料集、課程教材
│   ├── 1116-camera-calibration/       相機校正：棋盤格照片、校正參數、MATLAB 證書、課程教材
│   ├── 1123-3d-vision-matlab/         Shape from Shading 與相機投影截圖、課程教材
│   ├── 1130-3d-structure-from-motion/ 3D Structure from 2D Motion 課程教材
│   └── 1130-1214-image-localization/  影像定位：自駕車與 UAV 課程教材
├── final-project/                     期末專題：跌倒偵測識別
│   ├── web/                           成果網頁程式（純前端）
│   └── docs/                          報告、簡報、摘要、海報
│       └── 示範影片_跌倒偵測.mp4      系統示範影片（無聲、有字幕）
├── course-materials/                  課程說明、進度與小專題題目、第一堂課講義
└── docs/images/                       README 用的圖片
```

## 怎麼執行

- **Notebook（.ipynb）：** 在 GitHub 打開檔案後，把網址的 `github.com` 換成 `githubtocolab.com` 就能直接在 Colab 開啟；執行階段選 **T4 GPU**。
- **成果網頁：** 直接開 [線上網址](https://pose-detector-six.vercel.app)，或在 `final-project/web` 執行 `npx serve .` 本機開啟（模型檔需另外下載，見該資料夾說明）。

## 授權與資料來源

- `final-project/web/` 以 [AGPL-3.0](final-project/web/LICENSE) 授權（內含 AGPL-3.0 的 YOLOv8 模型）。
- 其餘作業與練習程式為課程作業，僅供學習參考。
- 公開的報告、簡報與筆記已拿掉學號；畫面中組員以外的人臉與圖庫照片已打碼。示範影片由組員演出並取得同意。
- [`course-materials/`](course-materials) 與各資料夾中 `課程教材/` 內的投影片、操作手冊與範例程式為課堂發放的教材，版權屬授課教師；其中同學姓名與臉部已遮蓋。
- 資料集：[Fashion-MNIST](https://github.com/zalandoresearch/fashion-mnist)（MIT）、[Ultralytics Construction-PPE](https://docs.ultralytics.com/datasets/detect/construction-ppe/)（AGPL-3.0）、Ivan Ursul (2025) [Video-Based Fall Detection Dataset](https://doi.org/10.6084/m9.figshare.28596332.v2)（CC BY 4.0）。資料集影像不放在本 repo。
