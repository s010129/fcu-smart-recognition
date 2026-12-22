# 09/21 GPU 環境與 YOLO 入門

[`gpu_yolo_intro.ipynb`](gpu_yolo_intro.ipynb)：在 Colab 確認 GPU（`nvidia-smi`）、用 Ultralytics YOLO 做物件偵測，並試做 OpenCV 影像處理。

## 本機 GPU 環境（課堂使用的版本）

安裝檔太大（CUDA 約 3.4 GB、cuDNN 約 700 MB），而且 NVIDIA 授權不允許轉發，所以不放在 repo，請從官網下載同一版本：

| 元件 | 課堂使用的檔案 | 官方下載頁 |
| --- | --- | --- |
| CUDA Toolkit 12.8.0（Windows x86_64） | `cuda_12.8.0_571.96_windows.exe` | [CUDA Toolkit 12.8 Downloads](https://developer.nvidia.com/cuda-12-8-0-download-archive) |
| cuDNN 8.9.7.29 for CUDA 12.x（Windows Zip） | `cudnn-windows-x86_64-8.9.7.29_cuda12-archive.zip` | [cuDNN Archive](https://developer.nvidia.com/rdp/cudnn-archive)，找「v8.9.7 (December 5th, 2023), for CUDA 12.x」→ Local Installer for Windows (Zip)，需登入 NVIDIA 開發者帳號 |

CUDA 下載頁選 Windows → x86_64 → 版本 → exe (local)。
