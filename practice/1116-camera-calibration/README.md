# 11/16 相機校正（MATLAB Camera Calibrator）

用手機（ROG Phone 8）從不同角度拍攝螢幕上的棋盤格，在 MATLAB Camera Calibrator 算出相機內參與鏡頭畸變。

| 檔案 | 說明 |
| --- | --- |
| [`photos/`](photos) | 10 張棋盤格照片（4096×2304，已移除 GPS 等拍攝資訊） |
| [`cameraParams_rog_phone8.mat`](cameraParams_rog_phone8.mat) | 校正結果 `cameraParams`（內參、徑向／切向畸變、各張外參與重投影誤差），用 MATLAB `load` 讀取 |
| [`MATLAB入門之旅_結業證書.pdf`](MATLAB入門之旅_結業證書.pdf) | 同日完成的 MathWorks「MATLAB 入門之旅」線上課程結業證書 |

校正結果用在 [11/23 3D 視覺練習](../1123-3d-vision-matlab) 的相機內參矩陣 K。
